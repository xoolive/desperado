//! Receiving several VORs and ILS localizers from one I/Q source, from a
//! file or live.
//!
//! - [`VorChannels`]: the decoding, independent of the source: N VORs from
//!   one stream, each with the files it keeps ([`DumpOptions`]).
//! - [`MultiVorSource`]: a synchronous iterator over a file or an SDR URI
//!   (the command line).
//! - [`VorReceiver`]: a receiver on its own thread, controlled while it
//!   runs (applications): add or remove VORs, set the gain, retune, change
//!   the sample rate (the source is reopened), stop. Radials, localizer
//!   frames and errors come back through a callback.
//!
//! ```text
//! SDR / file ─▶ I/Q chunks ─▶ VorChannels ─┬─ VOR 1: demodulator ─▶ radials, JSONL, WAV, I/Q
//!                                          └─ VOR 2: demodulator ─▶ …
//! ```

mod channels;
pub mod dump;
mod survey;

use std::io;
use std::path::{Path, PathBuf};
use std::str::FromStr;
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, Sender, TryRecvError, bounded, unbounded};
use desperado::{DeviceConfig, Gain, IqAsyncSource, IqFormat};
use futures::StreamExt;
use num_complex::Complex;

pub use channels::{CHANNEL_HALF_WIDTH, DC_CLEARANCE, VorChannels, covers, plan_center};
pub use desperado::dsp::spectrum::{SpectrumLine, SpectrumTap};
pub use dump::DumpOptions;
pub use survey::{FoundVor, find_vors, vor_channels};

use crate::audio::AudioOutput;
use crate::decoders::{IlsFrame, VorRadial};
use crate::device_uri::{is_device_uri, with_tuning};
use crate::sources::iq::input::IqInput;
use crate::timestamp_helpers::{resolve_file_start_unix, unix_now_seconds};

/// About 0.1 s per chunk, at most 262 144 samples: a window's radial is
/// emitted at the end of the chunk where it completes, so chunks must stay
/// well under a window (5.5 s at 48 kS/s would skip radials).
fn chunk_samples(sample_rate: u32) -> usize {
    ((sample_rate / 10) as usize).clamp(4_096, 262_144)
}

/// Where the samples come from and how they are decoded.
#[derive(Debug, Clone)]
pub struct ReceiverConfig {
    /// A recording (`.raw`, `.iq`, `.sdriq`, optionally `.zst`) or a device
    /// URI (`rtlsdr://…`, `airspy://…`).
    pub input: String,
    pub sample_rate: u32,
    pub center_mhz: f64,
    /// Raw files only; devices and SDRIQ define their own.
    pub format: IqFormat,
    pub window_seconds: f64,
    pub morse_window_seconds: f64,
    pub debug_morse: bool,
    /// Recordings: read at the pace they were captured, as a live source
    /// would deliver them, instead of as fast as possible.
    pub paced: bool,
}

impl ReceiverConfig {
    pub fn new(input: impl Into<String>, sample_rate: u32, center_mhz: f64) -> Self {
        Self {
            input: input.into(),
            sample_rate,
            center_mhz,
            format: IqFormat::Cf32,
            window_seconds: 3.0,
            morse_window_seconds: 15.0,
            debug_morse: false,
            paced: false,
        }
    }

    pub fn is_live(&self) -> bool {
        is_device_uri(&self.input)
    }
}

/// When samples were captured: from the recording's start, or the clock.
enum Clock {
    Recording { start_unix: f64, samples: u64 },
    Live,
}

impl Clock {
    fn open(config: &ReceiverConfig, input: Option<&IqInput>) -> io::Result<Self> {
        if config.is_live() {
            return Ok(Self::Live);
        }
        let start_unix = match input.and_then(IqInput::start_unix) {
            Some(start) => start,
            None => resolve_file_start_unix(Path::new(&config.input))?,
        };
        Ok(Self::Recording {
            start_unix,
            samples: 0,
        })
    }

    /// The times of a chunk's first sample and of its end.
    fn advance(&mut self, count: usize, sample_rate: u32) -> (f64, f64) {
        let duration = count as f64 / sample_rate as f64;
        match self {
            Self::Recording {
                start_unix,
                samples,
            } => {
                let start = *start_unix + *samples as f64 / sample_rate as f64;
                *samples += count as u64;
                (start, start + duration)
            }
            Self::Live => {
                let end = unix_now_seconds();
                (end - duration, end)
            }
        }
    }

    /// The time reached: the end of the last chunk (recordings only).
    fn position(&self, sample_rate: u32) -> Option<f64> {
        match self {
            Self::Recording {
                start_unix,
                samples,
            } => Some(*start_unix + *samples as f64 / sample_rate as f64),
            Self::Live => None,
        }
    }

    /// A reopened source at another rate: keep counting time, not samples.
    fn rebase(&mut self, old_rate: u32) {
        if let Self::Recording {
            start_unix,
            samples,
        } = self
        {
            *start_unix += *samples as f64 / old_rate as f64;
            *samples = 0;
        }
    }
}

// ─── Synchronous ────────────────────────────────────────────────────────────

/// Radials from several VORs of one file or device, in the order decoded.
pub struct MultiVorSource {
    input: IqInput,
    channels: VorChannels,
    clock: Clock,
    pending: std::collections::VecDeque<VorRadial>,
}

impl MultiVorSource {
    pub fn open(config: &ReceiverConfig) -> io::Result<Self> {
        let input = IqInput::open(
            Path::new(&config.input),
            (config.center_mhz * 1e6).round() as u32,
            config.sample_rate,
            chunk_samples(config.sample_rate),
            config.format,
        )?;
        let clock = Clock::open(config, Some(&input))?;
        Ok(Self {
            input,
            channels: VorChannels::new(
                config.sample_rate,
                config.center_mhz,
                config.window_seconds,
                config.morse_window_seconds,
                config.debug_morse,
            ),
            clock,
            pending: Default::default(),
        })
    }

    pub fn add_vor(&mut self, frequency_mhz: f64, dumps: DumpOptions) -> io::Result<()> {
        self.channels
            .add(frequency_mhz, dumps)
            .map_err(io::Error::other)
    }

    /// Decodes an ILS localizer too: see [`take_frames`](Self::take_frames).
    pub fn add_localizer(&mut self, frequency_mhz: f64, window_seconds: f64) -> io::Result<()> {
        self.channels
            .add_localizer(frequency_mhz, window_seconds)
            .map_err(io::Error::other)
    }

    /// The localizers' frames completed by the chunks decoded so far.
    pub fn take_frames(&mut self) -> Vec<IlsFrame> {
        self.channels.take_frames()
    }

    pub fn set_audio_output(&mut self, audio: AudioOutput, frequency_mhz: Option<f64>) {
        self.channels.set_audio(audio, frequency_mhz);
    }

    /// Stops the sound now.
    pub fn stop_audio(&mut self) {
        self.channels.stop_audio();
    }

    /// One chunk decoded: the radials it completed; None at the end.
    pub fn step(&mut self) -> Option<io::Result<Vec<VorRadial>>> {
        let samples = match self.input.next()? {
            Ok(s) if s.is_empty() => return None,
            Ok(s) => s,
            Err(e) => return Some(Err(e)),
        };
        let (start, end) = self
            .clock
            .advance(samples.len(), self.channels.sample_rate());
        Some(self.channels.process(&samples, start, end))
    }

    /// Recordings: decodes up to `unix` (seconds since 1970) without
    /// returning radials, so that what follows starts there.
    pub fn skip_to(&mut self, unix: f64) -> io::Result<()> {
        while self
            .clock
            .position(self.channels.sample_rate())
            .is_some_and(|t| t < unix)
        {
            match self.step() {
                Some(result) => {
                    result?;
                }
                None => break,
            }
        }
        Ok(())
    }

    /// Closes the files; returns those written.
    pub fn finish(self) -> io::Result<Vec<PathBuf>> {
        self.channels.finish()
    }
}

impl Iterator for MultiVorSource {
    type Item = io::Result<VorRadial>;

    fn next(&mut self) -> Option<Self::Item> {
        loop {
            if let Some(radial) = self.pending.pop_front() {
                return Some(Ok(radial));
            }
            match self.step()? {
                Ok(radials) => self.pending.extend(radials),
                Err(e) => return Some(Err(e)),
            }
        }
    }
}

// ─── Threaded, controlled while running ─────────────────────────────────────

/// What a running receiver reports.
#[derive(Debug, Clone)]
pub enum ReceiverEvent {
    Radial(Box<VorRadial>),
    /// One window of an ILS localizer.
    Localizer(Box<IlsFrame>),
    /// The source was retuned; these VORs and localizers are now outside its
    /// band.
    Retuned {
        center_mhz: f64,
        outside: Vec<f64>,
    },
    /// The source was reopened at this sample rate.
    SampleRate(u32),
    /// Files completed (a VOR removed, a sample rate change, the end).
    Files(Vec<PathBuf>),
    /// Something failed; the receiver goes on when it can.
    Error(String),
    /// A line of the captured band's spectrum, while asked for.
    Spectrum(SpectrumLine),
    /// The source ended (end of a recording, device lost) or was stopped.
    Stopped,
}

enum Command {
    /// FFT size and lines per second; None stops the spectrum.
    Spectrum(Option<(usize, f64)>),
    AddVor(f64, DumpOptions, Sender<Result<(), String>>),
    RemoveVor(f64, Sender<Result<(), String>>),
    AddLocalizer(f64, f64, Sender<Result<(), String>>),
    RemoveLocalizer(f64, Sender<Result<(), String>>),
    Gain(Gain, Sender<Result<(), String>>),
    BiasTee(bool, Sender<Result<(), String>>),
    Tune(f64, Sender<Result<(), String>>),
    SampleRate(u32, Sender<Result<(), String>>),
    Stop,
}

/// A receiver decoding VORs on its own thread.
pub struct VorReceiver {
    commands: Sender<Command>,
    worker: Option<JoinHandle<()>>,
}

impl VorReceiver {
    /// Opens the source, starts decoding `vors` from the first sample, and
    /// starts the thread. `on_event` is called from that thread.
    pub fn start(
        config: ReceiverConfig,
        vors: Vec<(f64, DumpOptions)>,
        on_event: impl FnMut(ReceiverEvent) + Send + 'static,
    ) -> io::Result<Self> {
        Self::start_with_localizers(config, vors, Vec::new(), on_event)
    }

    /// The same with ILS localizers: their frequencies (MHz) and windows
    /// (seconds).
    pub fn start_with_localizers(
        config: ReceiverConfig,
        vors: Vec<(f64, DumpOptions)>,
        localizers: Vec<(f64, f64)>,
        on_event: impl FnMut(ReceiverEvent) + Send + 'static,
    ) -> io::Result<Self> {
        let (commands, inbox) = unbounded();
        let (ready_tx, ready_rx) = bounded(1);
        let worker = std::thread::Builder::new()
            .name("voracious-receiver".into())
            .spawn(move || {
                let opened = Worker::open(config).and_then(|mut w| {
                    for (frequency, dumps) in vors {
                        w.channels.add(frequency, dumps).map_err(io::Error::other)?;
                    }
                    for (frequency, window) in localizers {
                        w.channels
                            .add_localizer(frequency, window)
                            .map_err(io::Error::other)?;
                    }
                    Ok(w)
                });
                let mut worker = match opened {
                    Ok(w) => {
                        let _ = ready_tx.send(Ok(()));
                        w
                    }
                    Err(e) => {
                        let _ = ready_tx.send(Err(e));
                        return;
                    }
                };
                worker.run(inbox, on_event);
            })?;
        ready_rx
            .recv()
            .map_err(|_| io::Error::other("receiver thread ended while opening"))??;
        Ok(Self {
            commands,
            worker: Some(worker),
        })
    }

    fn ask(&self, make: impl FnOnce(Sender<Result<(), String>>) -> Command) -> Result<(), String> {
        let (reply, answer) = bounded(1);
        self.commands
            .send(make(reply))
            .map_err(|_| "the receiver has stopped".to_string())?;
        answer
            .recv()
            .map_err(|_| "the receiver has stopped".to_string())?
    }

    /// Starts decoding a VOR, refused when outside the captured band.
    pub fn add_vor(&self, frequency_mhz: f64, dumps: DumpOptions) -> Result<(), String> {
        self.ask(|r| Command::AddVor(frequency_mhz, dumps, r))
    }

    pub fn remove_vor(&self, frequency_mhz: f64) -> Result<(), String> {
        self.ask(|r| Command::RemoveVor(frequency_mhz, r))
    }

    /// Starts decoding an ILS localizer, one frame per `window_seconds`;
    /// refused when outside the captured band.
    pub fn add_localizer(&self, frequency_mhz: f64, window_seconds: f64) -> Result<(), String> {
        self.ask(|r| Command::AddLocalizer(frequency_mhz, window_seconds, r))
    }

    pub fn remove_localizer(&self, frequency_mhz: f64) -> Result<(), String> {
        self.ask(|r| Command::RemoveLocalizer(frequency_mhz, r))
    }

    /// Live sources only; applied without interrupting the samples.
    pub fn set_gain(&self, gain: Gain) -> Result<(), String> {
        self.ask(|r| Command::Gain(gain, r))
    }

    /// RTL-SDR and Airspy only: power on the antenna connector, for an LNA,
    /// without interrupting the samples. Off when the receiver stops.
    pub fn set_bias_tee(&self, on: bool) -> Result<(), String> {
        self.ask(|r| Command::BiasTee(on, r))
    }

    /// Live sources only; the VORs keep decoding at their new offsets.
    pub fn tune(&self, center_mhz: f64) -> Result<(), String> {
        self.ask(|r| Command::Tune(center_mhz, r))
    }

    /// Live sources only: the source is stopped and reopened (about a
    /// second without samples); windows start again, files are reopened.
    pub fn set_sample_rate(&self, sample_rate: u32) -> Result<(), String> {
        self.ask(|r| Command::SampleRate(sample_rate, r))
    }

    /// The captured band's spectrum as `ReceiverEvent::Spectrum` lines:
    /// `size` points, `lines_per_second`; None stops it.
    pub fn set_spectrum(&self, settings: Option<(usize, f64)>) -> Result<(), String> {
        self.commands
            .send(Command::Spectrum(settings))
            .map_err(|_| "the receiver has stopped".to_string())
    }

    /// Stops and waits for the thread (files completed).
    pub fn stop(mut self) {
        self.shutdown();
    }

    fn shutdown(&mut self) {
        let _ = self.commands.send(Command::Stop);
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}

impl Drop for VorReceiver {
    fn drop(&mut self) {
        self.shutdown();
    }
}

enum Feed {
    Recording(Box<IqInput>),
    Live {
        runtime: Box<tokio::runtime::Runtime>,
        source: Box<IqAsyncSource>,
    },
}

struct Worker {
    config: ReceiverConfig,
    feed: Feed,
    channels: VorChannels,
    clock: Clock,
    gain: Option<Gain>,
    /// Recordings read at their pace: when the first sample was read.
    paced_from: Option<(Instant, f64)>,
    spectrum: Option<SpectrumTap>,
}

impl Worker {
    fn open(config: ReceiverConfig) -> io::Result<Self> {
        let feed = Self::open_feed(&config, config.sample_rate, config.center_mhz)?;
        let clock = match &feed {
            Feed::Recording(input) => Clock::open(&config, Some(input.as_ref()))?,
            Feed::Live { .. } => Clock::Live,
        };
        let channels = VorChannels::new(
            config.sample_rate,
            config.center_mhz,
            config.window_seconds,
            config.morse_window_seconds,
            config.debug_morse,
        );
        Ok(Self {
            config,
            feed,
            channels,
            clock,
            gain: None,
            paced_from: None,
            spectrum: None,
        })
    }

    fn open_feed(config: &ReceiverConfig, sample_rate: u32, center_mhz: f64) -> io::Result<Feed> {
        let center_hz = (center_mhz * 1e6).round() as u32;
        if !config.is_live() {
            return IqInput::open(
                Path::new(&config.input),
                center_hz,
                sample_rate,
                chunk_samples(sample_rate),
                config.format,
            )
            .map(|input| Feed::Recording(Box::new(input)));
        }
        // Live: the asynchronous sources take gain and tuning while streaming.
        let uri = with_tuning(&config.input, center_hz, sample_rate);
        let device = DeviceConfig::from_str(&uri).map_err(|e| io::Error::other(e.to_string()))?;
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()?;
        let source = runtime
            .block_on(IqAsyncSource::from_device_config(&device))
            .map_err(|e| io::Error::other(e.to_string()))?;
        Ok(Feed::Live {
            runtime: Box::new(runtime),
            source: Box::new(source),
        })
    }

    fn next_chunk(&mut self) -> Option<io::Result<Vec<Complex<f32>>>> {
        match &mut self.feed {
            Feed::Recording(input) => input.next(),
            Feed::Live { runtime, source } => runtime
                .block_on(source.next())
                .map(|r| r.map_err(|e| io::Error::other(e.to_string()))),
        }
    }

    fn run(
        &mut self,
        inbox: Receiver<Command>,
        mut on_event: impl FnMut(ReceiverEvent) + Send + 'static,
    ) {
        loop {
            // Commands first, between chunks.
            loop {
                match inbox.try_recv() {
                    Ok(Command::Stop) | Err(TryRecvError::Disconnected) => {
                        self.close(&mut on_event);
                        return;
                    }
                    Ok(command) => self.apply(command, &mut on_event),
                    Err(TryRecvError::Empty) => break,
                }
            }
            let samples = match self.next_chunk() {
                Some(Ok(s)) if !s.is_empty() => s,
                Some(Err(e)) => {
                    on_event(ReceiverEvent::Error(e.to_string()));
                    self.close(&mut on_event);
                    return;
                }
                _ => {
                    self.close(&mut on_event);
                    return;
                }
            };
            let rate = self.channels.sample_rate();
            let (start, end) = self.clock.advance(samples.len(), rate);
            if self.config.paced && !self.config.is_live() {
                let (t0, first) = *self.paced_from.get_or_insert((Instant::now(), start));
                let due = t0 + Duration::from_secs_f64((end - first).max(0.0));
                if let Some(wait) = due.checked_duration_since(Instant::now()) {
                    std::thread::sleep(wait);
                }
            }
            if let Some(tap) = self.spectrum.as_mut()
                && let Some(line) = tap.feed(&samples, rate, self.channels.center_mhz())
            {
                on_event(ReceiverEvent::Spectrum(line));
            }
            let processed = self.channels.process(&samples, start, end);
            for frame in self.channels.take_frames() {
                on_event(ReceiverEvent::Localizer(Box::new(frame)));
            }
            match processed {
                Ok(radials) => radials
                    .into_iter()
                    .for_each(|r| on_event(ReceiverEvent::Radial(Box::new(r)))),
                Err(e) => on_event(ReceiverEvent::Error(e.to_string())),
            }
        }
    }

    fn apply(&mut self, command: Command, on_event: &mut impl FnMut(ReceiverEvent)) {
        let live_only = || Err("only for live sources".to_string());
        match command {
            Command::AddVor(frequency, dumps, reply) => {
                let _ = reply.send(self.channels.add(frequency, dumps));
            }
            Command::RemoveVor(frequency, reply) => {
                let result = match self.channels.remove(frequency) {
                    Ok(true) => Ok(()),
                    Ok(false) => Err(format!("{frequency} MHz is not decoded")),
                    Err(e) => Err(e.to_string()),
                };
                let files = self.channels.take_closed();
                if !files.is_empty() {
                    on_event(ReceiverEvent::Files(files));
                }
                let _ = reply.send(result);
            }
            Command::AddLocalizer(frequency, window, reply) => {
                let _ = reply.send(self.channels.add_localizer(frequency, window));
            }
            Command::RemoveLocalizer(frequency, reply) => {
                let removed = self.channels.remove_localizer(frequency);
                let _ = reply.send(
                    removed
                        .then_some(())
                        .ok_or_else(|| format!("{frequency} MHz is not decoded")),
                );
            }
            Command::Gain(gain, reply) => {
                let result = match &self.feed {
                    Feed::Live { source, .. } => {
                        source.set_gain(gain.clone()).map_err(|e| e.to_string())
                    }
                    Feed::Recording(_) => live_only(),
                };
                if result.is_ok() {
                    self.gain = Some(gain);
                }
                let _ = reply.send(result);
            }
            Command::BiasTee(on, reply) => {
                let result = match &self.feed {
                    Feed::Live { source, .. } => source.set_bias_tee(on).map_err(|e| e.to_string()),
                    Feed::Recording(_) => live_only(),
                };
                if result.is_ok() {
                    // Kept when the device is reopened
                    self.config.input = desperado::sdr::with_bias_tee(&self.config.input, on);
                }
                let _ = reply.send(result);
            }
            Command::Tune(center_mhz, reply) => {
                let result = match &self.feed {
                    Feed::Live { source, .. } => source
                        .tune((center_mhz * 1e6).round() as u32)
                        .map_err(|e| e.to_string()),
                    Feed::Recording(_) => live_only(),
                };
                if result.is_ok() {
                    let outside = self.channels.retune(center_mhz);
                    on_event(ReceiverEvent::Retuned {
                        center_mhz,
                        outside,
                    });
                }
                let _ = reply.send(result);
            }
            Command::SampleRate(rate, reply) => {
                let result = self.reopen(rate, on_event);
                let _ = reply.send(result);
            }
            Command::Spectrum(settings) => {
                self.spectrum = settings.map(|(size, lines)| SpectrumTap::new(size, lines));
            }
            Command::Stop => {}
        }
    }

    /// Stops the device, reopens it at `rate`, gain and centre kept.
    fn reopen(
        &mut self,
        rate: u32,
        on_event: &mut impl FnMut(ReceiverEvent),
    ) -> Result<(), String> {
        if !self.config.is_live() {
            return Err("only for live sources".into());
        }
        if let Feed::Live { runtime, source } = &mut self.feed {
            let _ = runtime.block_on(source.stop());
        }
        let center = self.channels.center_mhz();
        self.feed = Self::open_feed(&self.config, rate, center).map_err(|e| e.to_string())?;
        if let (Some(gain), Feed::Live { source, .. }) = (&self.gain, &self.feed) {
            source.set_gain(gain.clone()).map_err(|e| e.to_string())?;
        }
        let old = self.channels.sample_rate();
        self.clock.rebase(old);
        let files = self
            .collect_closed(|c| c.set_sample_rate(rate))
            .map_err(|e| e.to_string())?;
        if !files.is_empty() {
            on_event(ReceiverEvent::Files(files));
        }
        on_event(ReceiverEvent::SampleRate(rate));
        Ok(())
    }

    /// Runs `f`, returning the files it closed.
    fn collect_closed(
        &mut self,
        f: impl FnOnce(&mut VorChannels) -> io::Result<()>,
    ) -> io::Result<Vec<PathBuf>> {
        f(&mut self.channels)?;
        Ok(self.channels.take_closed())
    }

    fn close(&mut self, on_event: &mut impl FnMut(ReceiverEvent)) {
        if let Feed::Live { runtime, source } = &mut self.feed {
            let _ = runtime.block_on(source.stop());
        }
        let channels = std::mem::replace(
            &mut self.channels,
            VorChannels::new(self.config.sample_rate, 0.0, 3.0, 15.0, false),
        );
        match channels.finish() {
            Ok(files) if !files.is_empty() => on_event(ReceiverEvent::Files(files)),
            Ok(_) => {}
            Err(e) => on_event(ReceiverEvent::Error(e.to_string())),
        }
        on_event(ReceiverEvent::Stopped);
    }
}
