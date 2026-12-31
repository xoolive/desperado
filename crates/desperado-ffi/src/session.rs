//! The session's thread: one source, the consumers switched on, commands
//! applied between chunks.

use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};
use std::str::FromStr;
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, Sender, TryRecvError, bounded, unbounded};
use desperado::dsp::spectrum::SpectrumTap;
use desperado::{DeviceConfig, Gain, IqAsyncSource, IqFormat, IqSource};
use fmradio::FmReceiver;
use fmradio::digital::DigitalCompanion;
use futures::StreamExt;
use num_complex::Complex;

use crate::{
    DabEnsemble, DabReception, DabSlide, DigitalReception, GainSetting, RadioError, Rds,
    SessionListener, SourceSettings,
};
use dabradio::DabReceiver;

/// Seconds of samples still from the previous frequency after a retune.
const RETUNE_SETTLE: f64 = 0.3;

enum Command {
    Fm(Option<f64>),
    DigitalService(Option<u16>),
    Dab(Option<f64>, Sender<Result<(), String>>),
    DabService(Option<u32>),
    Stereo(bool),
    Pause(bool),
    Scan(Option<crate::FmScanBand>),
    ScanDab,
    Seek(f64),
    AudioFill(f64),
    Spectrum(Option<(usize, f64)>),
    RecordIq(Option<String>, Sender<Result<Option<String>, String>>),
    Gain(Gain, Sender<Result<(), String>>),
    BiasTee(bool, Sender<Result<(), String>>),
    Tune(f64, Sender<Result<(), String>>),
    SampleRate(u32, Sender<Result<(), String>>),
    Stop,
}

/// A source on its own thread and what it feeds.
#[derive(uniffi::Object)]
pub struct RadioSession {
    commands: Sender<Command>,
    worker: Mutex<Option<JoinHandle<()>>>,
}

impl RadioSession {
    fn send(&self, command: Command) -> Result<(), RadioError> {
        self.commands.send(command).map_err(|_| RadioError::Stopped)
    }

    fn ask<T>(
        &self,
        make: impl FnOnce(Sender<Result<T, String>>) -> Command,
    ) -> Result<T, RadioError> {
        let (reply, answer) = bounded(1);
        self.send(make(reply))?;
        answer
            .recv()
            .map_err(|_| RadioError::Stopped)?
            .map_err(RadioError::Refused)
    }
}

#[uniffi::export]
impl RadioSession {
    /// Opens the source and starts reading it (a recording at its capture
    /// pace). Nothing is decoded until a receiver is switched on.
    #[uniffi::constructor]
    pub fn start(
        settings: SourceSettings,
        listener: Arc<dyn SessionListener>,
    ) -> Result<Arc<Self>, RadioError> {
        let (commands, inbox) = unbounded();
        let (ready_tx, ready_rx) = bounded(1);
        let worker = std::thread::Builder::new()
            .name("desperado-session".into())
            .spawn(move || match Worker::open(settings) {
                Ok(mut worker) => {
                    let _ = ready_tx.send(Ok(()));
                    worker.run(inbox, listener.as_ref());
                }
                Err(e) => {
                    let _ = ready_tx.send(Err(e));
                }
            })
            .map_err(|e| RadioError::Source(e.to_string()))?;
        ready_rx
            .recv()
            .map_err(|_| RadioError::Source("the session ended while opening".into()))?
            .map_err(RadioError::Source)?;
        Ok(Arc::new(Self {
            commands,
            worker: Mutex::new(Some(worker)),
        }))
    }

    /// FM: receive this station (Hz); None stops decoding.
    pub fn set_fm_station(&self, station_hz: Option<f64>) -> Result<(), RadioError> {
        self.send(Command::Fm(station_hz))
    }

    /// FM: play this service of the station's digital signal (see
    /// `on_digital`) in place of the FM sound; None goes back to FM.
    pub fn set_digital_service(&self, service: Option<u16>) -> Result<(), RadioError> {
        self.send(Command::DigitalService(service))
    }

    /// DAB: receive the ensemble on this channel (Hz, see `dab_channels`);
    /// None stops decoding. Refused when outside the band received.
    pub fn set_dab_channel(&self, channel_hz: Option<f64>) -> Result<(), RadioError> {
        self.ask(|r| Command::Dab(channel_hz, r))
    }

    /// DAB: play this service (SId), as soon as the ensemble describes it.
    pub fn set_dab_service(&self, sid: Option<u32>) -> Result<(), RadioError> {
        self.send(Command::DabService(sid))
    }

    pub fn set_stereo(&self, stereo: bool) -> Result<(), RadioError> {
        self.send(Command::Stereo(stereo))
    }

    /// Live sources: the playback buffer's fill (0–1), so that the audio
    /// follows the device's clock.
    pub fn report_audio_fill(&self, fill: f64) -> Result<(), RadioError> {
        self.send(Command::AudioFill(fill))
    }

    /// The band's spectrum through `on_spectrum`, while a waterfall shows.
    pub fn start_spectrum(&self, size: u32, lines_per_second: f64) -> Result<(), RadioError> {
        self.send(Command::Spectrum(Some((size as usize, lines_per_second))))
    }

    pub fn stop_spectrum(&self) -> Result<(), RadioError> {
        self.send(Command::Spectrum(None))
    }

    /// Records the I/Q as received (complex float, GQRX-named) into
    /// `directory`; returns the file's path.
    pub fn start_iq_recording(&self, directory: String) -> Result<String, RadioError> {
        self.ask(|r| Command::RecordIq(Some(directory), r))?
            .ok_or_else(|| RadioError::Refused("not recording".into()))
    }

    /// Ends the I/Q recording (`on_recorded` follows).
    pub fn stop_iq_recording(&self) -> Result<(), RadioError> {
        self.ask(|r| Command::RecordIq(None, r)).map(|_| ())
    }

    /// FM: looks for the band's stations (a device across the band, a
    /// recording within its own), reporting them as found; the station
    /// received before comes back after. None cancels.
    pub fn scan_fm(&self, band: Option<crate::FmScanBand>) -> Result<(), RadioError> {
        self.send(Command::Scan(band))
    }

    /// Looks for the DAB ensembles (devices), channel after channel; then
    /// back to the channel played. `scan_fm(None)` stops it as well.
    pub fn scan_dab(&self) -> Result<(), RadioError> {
        self.send(Command::ScanDab)
    }

    /// Recordings: pauses or resumes the reading.
    pub fn set_paused(&self, paused: bool) -> Result<(), RadioError> {
        self.send(Command::Pause(paused))
    }

    /// Recordings: goes to this position (seconds from the start).
    pub fn seek(&self, seconds: f64) -> Result<(), RadioError> {
        self.send(Command::Seek(seconds))
    }

    /// Devices only, without interrupting the samples.
    pub fn set_gain(&self, gain: GainSetting) -> Result<(), RadioError> {
        self.ask(|r| Command::Gain(gain.into(), r))
    }

    /// RTL-SDR and Airspy only: power on the antenna connector, for an LNA,
    /// without interrupting the samples. Off when the session stops.
    pub fn set_bias_tee(&self, on: bool) -> Result<(), RadioError> {
        self.ask(|r| Command::BiasTee(on, r))
    }

    /// Devices only.
    pub fn tune(&self, center_hz: f64) -> Result<(), RadioError> {
        self.ask(|r| Command::Tune(center_hz, r))
    }

    /// Devices only: reopened at this rate (about a second without samples).
    pub fn set_sample_rate(&self, sample_rate: u32) -> Result<(), RadioError> {
        self.ask(|r| Command::SampleRate(sample_rate, r))
    }

    /// Stops and waits (`on_stopped` called, recordings completed).
    pub fn stop(&self) {
        let _ = self.commands.send(Command::Stop);
        let worker = self.worker.lock().ok().and_then(|mut w| w.take());
        if let Some(worker) = worker {
            let _ = worker.join();
        }
    }
}

impl Drop for RadioSession {
    fn drop(&mut self) {
        self.stop();
    }
}

fn is_device(input: &str) -> bool {
    ["rtlsdr://", "airspy://", "hackrf://", "soapy://"]
        .iter()
        .any(|p| input.starts_with(p))
}

/// The URI with its frequency and rate set, other parameters kept.
fn with_tuning(uri: &str, center_hz: u32, sample_rate: u32) -> String {
    let (base, query) = uri.split_once('?').unwrap_or((uri, ""));
    let kept = query.split('&').filter(|p| {
        let key = p.split('=').next().unwrap_or("");
        !p.is_empty() && !matches!(key, "freq" | "frequency" | "rate" | "sample_rate")
    });
    let mut params = vec![format!("freq={center_hz}"), format!("rate={sample_rate}")];
    params.extend(kept.map(String::from));
    format!("{base}?{}", params.join("&"))
}

enum Feed {
    Recording {
        source: Box<IqSource>,
        /// When the reading (re)started, and the samples read then.
        paced_from: Option<(Instant, u64)>,
        /// The first sample's time (seconds since 1970), 0 when unknown.
        start: f64,
        /// Samples read.
        samples: u64,
    },
    Live {
        runtime: Box<tokio::runtime::Runtime>,
        source: Box<IqAsyncSource>,
    },
}

/// The I/Q as received, complex float.
struct IqRecorder {
    writer: BufWriter<File>,
    path: PathBuf,
}

impl IqRecorder {
    fn create(
        directory: &Path,
        start_unix: f64,
        center_hz: f64,
        sample_rate: u32,
    ) -> std::io::Result<Self> {
        std::fs::create_dir_all(directory)?;
        let time =
            chrono::DateTime::from_timestamp(start_unix.floor() as i64, 0).unwrap_or_default();
        let path = directory.join(format!(
            "gqrx_{}_{}_{}_{}_fc.raw",
            time.format("%Y%m%d"),
            time.format("%H%M%S"),
            center_hz.round() as u64,
            sample_rate
        ));
        Ok(Self {
            writer: BufWriter::with_capacity(1 << 22, File::create(&path)?),
            path,
        })
    }

    fn write(&mut self, samples: &[Complex<f32>]) -> std::io::Result<()> {
        let mut bytes = Vec::with_capacity(samples.len() * 8);
        for x in samples {
            bytes.extend_from_slice(&x.re.to_le_bytes());
            bytes.extend_from_slice(&x.im.to_le_bytes());
        }
        self.writer.write_all(&bytes)
    }

    fn finish(mut self) -> std::io::Result<String> {
        self.writer.flush()?;
        Ok(self.path.to_string_lossy().into_owned())
    }
}

/// Samples, and for a recording the time of their end.
type Chunk = (Vec<Complex<f32>>, Option<f64>);

struct Worker {
    settings: SourceSettings,
    feed: Feed,
    sample_rate: u32,
    center_hz: f64,
    gain: Option<Gain>,
    fm: Option<FmReceiver>,
    digital: Option<DigitalCompanion>,
    last_digital: Option<DigitalReception>,
    dab: Option<DabReceiver>,
    stereo: bool,
    spectrum: Option<SpectrumTap>,
    recorder: Option<IqRecorder>,
    last_status: Instant,
    paused: bool,
    scan: Option<crate::scan::Scan>,
    dab_scan: Option<crate::dab_scan::DabScan>,
    last_rds: Option<fmradio::RdsInfo>,
    /// Samples still from the previous tuning, not decoded.
    settle: usize,
}

impl Worker {
    fn open(settings: SourceSettings) -> Result<Self, String> {
        let feed = Self::open_feed(&settings, settings.sample_rate, settings.center_hz)?;
        Ok(Self {
            sample_rate: settings.sample_rate,
            center_hz: settings.center_hz,
            settings,
            feed,
            gain: None,
            fm: None,
            digital: None,
            last_digital: None,
            dab: None,
            stereo: true,
            spectrum: None,
            recorder: None,
            last_status: Instant::now(),
            paused: false,
            scan: None,
            dab_scan: None,
            last_rds: None,
            settle: 0,
        })
    }

    fn open_feed(
        settings: &SourceSettings,
        sample_rate: u32,
        center_hz: f64,
    ) -> Result<Feed, String> {
        let center = center_hz.round() as u32;
        if !is_device(&settings.input) {
            let meta = desperado::capture::parse_capture_filename(&settings.input);
            let format = match settings.format.as_deref() {
                Some(name) => IqFormat::from_str(name).map_err(|e| e.to_string())?,
                None => meta.and_then(|m| m.format).unwrap_or(IqFormat::Cf32),
            };
            let start = meta
                .and_then(|m| m.start)
                .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
                .map(|d| d.as_secs_f64())
                .unwrap_or(0.0);
            // About 50 ms per chunk.
            let chunk = ((sample_rate / 20) as usize).clamp(4096, 1 << 18);
            let source = IqSource::from_file(&settings.input, center, sample_rate, chunk, format)
                .map_err(|e| e.to_string())?;
            return Ok(Feed::Recording {
                source: Box::new(source),
                paced_from: None,
                start,
                samples: 0,
            });
        }
        let uri = with_tuning(&settings.input, center, sample_rate);
        let device = DeviceConfig::from_str(&uri).map_err(|e| e.to_string())?;
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .map_err(|e| e.to_string())?;
        let source = runtime
            .block_on(IqAsyncSource::from_device_config(&device))
            .map_err(|e| e.to_string())?;
        Ok(Feed::Live {
            runtime: Box::new(runtime),
            source: Box::new(source),
        })
    }

    /// The next chunk, a recording's at its capture pace; and its time.
    fn next_chunk(&mut self) -> Option<Result<Chunk, String>> {
        let rate = self.sample_rate as f64;
        // A scan reads a recording as fast as it can.
        let paced = self.scan.is_none() && self.dab_scan.is_none();
        match &mut self.feed {
            Feed::Recording {
                source,
                paced_from,
                start,
                samples,
            } => {
                let chunk = match source.next()? {
                    Ok(c) => c,
                    Err(e) => return Some(Err(e.to_string())),
                };
                let (t0, base) = *paced_from.get_or_insert_with(|| (Instant::now(), *samples));
                *samples += chunk.len() as u64;
                let due = t0 + Duration::from_secs_f64((*samples - base) as f64 / rate);
                if paced && let Some(wait) = due.checked_duration_since(Instant::now()) {
                    std::thread::sleep(wait);
                }
                let elapsed = *samples as f64 / rate;
                let time = (*start > 0.0).then_some(*start + elapsed);
                Some(Ok((chunk, time)))
            }
            Feed::Live { runtime, source } => runtime
                .block_on(source.next())
                .map(|r| r.map(|c| (c, None)).map_err(|e| e.to_string())),
        }
    }

    fn run(&mut self, inbox: Receiver<Command>, listener: &dyn SessionListener) {
        self.report_sample_rates(listener);
        loop {
            loop {
                // Paused: nothing read until a command comes.
                let next = if self.paused {
                    inbox.recv().map_err(|_| TryRecvError::Disconnected)
                } else {
                    inbox.try_recv()
                };
                match next {
                    Ok(Command::Stop) | Err(TryRecvError::Disconnected) => {
                        return self.close(listener);
                    }
                    Ok(command) => self.apply(command, listener),
                    Err(TryRecvError::Empty) => break,
                }
            }
            let (chunk, time) = match self.next_chunk() {
                Some(Ok(c)) if !c.0.is_empty() => c,
                Some(Err(e)) => {
                    listener.on_error(e);
                    return self.close(listener);
                }
                _ => return self.close(listener),
            };
            if let Some(recorder) = self.recorder.as_mut()
                && let Err(e) = recorder.write(&chunk)
            {
                listener.on_error(format!("I/Q recording: {e}"));
                self.recorder = None;
            }
            if let Some(tap) = self.spectrum.as_mut()
                && let Some(line) = tap.feed(&chunk, self.sample_rate, self.center_hz / 1e6)
            {
                listener.on_spectrum(self.center_hz, line.sample_rate, line.power_db);
            }
            if self.scan.is_some() {
                self.scan_step(&chunk, listener);
                continue;
            }
            if self.dab_scan.is_some() {
                self.dab_scan_step(&chunk, listener);
                continue;
            }
            if self.settle > 0 {
                // Another frequency's samples: another station's RDS.
                self.settle = self.settle.saturating_sub(chunk.len());
                continue;
            }
            let mut level = None;
            let digital = self.digital.as_mut().map(|digital| digital.process(&chunk));
            let digital = digital.unwrap_or_default();
            if digital.absent && self.last_digital.take().is_some() {
                listener.on_digital(None);
            }
            if let Some(fm) = self.fm.as_mut() {
                let out = fm.process(&chunk);
                level = Some(out.level_dbfs);
                let audio = digital.audio.unwrap_or(out.audio);
                if !audio.is_empty() {
                    listener.on_audio(audio);
                }
                if let Some(rds) = out.rds
                    && self.last_rds.as_ref() != Some(&rds)
                {
                    self.last_rds = Some(rds.clone());
                    let mut rds = Rds::from(rds);
                    rds.station_hz = fm.station_hz();
                    listener.on_rds(rds);
                }
            }
            if let Some(dab) = self.dab.as_mut() {
                let out = dab.process(&chunk);
                level = Some(out.level_dbfs);
                if out.ensemble_changed {
                    listener.on_ensemble(DabEnsemble::from(dab.ensemble()));
                }
                if !out.audio.is_empty() {
                    listener.on_audio(out.audio);
                }
                if let Some(text) = out.dls {
                    listener.on_dls(text);
                }
                for slide in out.slides {
                    listener.on_slide(DabSlide {
                        data: slide.data,
                        content_type: slide.content_type,
                        name: slide.name,
                    });
                }
            }
            if self.last_status.elapsed() >= Duration::from_millis(100) {
                self.last_status = Instant::now();
                listener.on_status(level.unwrap_or(-120.0), time, self.position());
                if let Some(fm) = self.fm.as_ref()
                    && let Some(digital) =
                        self.digital.as_ref().and_then(DigitalCompanion::reception)
                    && let digital = DigitalReception::new(fm.station_hz(), digital)
                    && self.last_digital.as_ref() != Some(&digital)
                {
                    self.last_digital = Some(digital.clone());
                    listener.on_digital(Some(digital));
                }
                if let Some(dab) = self.dab.as_ref() {
                    let quality = dab.quality();
                    listener.on_reception(DabReception {
                        fic: quality.fic,
                        audio: quality.audio,
                    });
                }
            }
        }
    }

    fn apply(&mut self, command: Command, listener: &dyn SessionListener) {
        let live = matches!(self.feed, Feed::Live { .. });
        match command {
            Command::Fm(station) => {
                self.last_rds = None;
                self.fm = station.map(|hz| {
                    let mut fm = FmReceiver::new(self.sample_rate, self.center_hz, hz);
                    fm.stereo_enabled = self.stereo;
                    fm
                });
                self.digital = station
                    .and_then(|hz| DigitalCompanion::new(self.sample_rate, self.center_hz, hz));
                self.last_digital = None;
            }
            Command::DigitalService(service) => {
                if let Some(digital) = self.digital.as_mut() {
                    digital.select_service(service);
                }
            }
            Command::Dab(channel, reply) => {
                let result = match channel {
                    Some(hz) => DabReceiver::new(self.sample_rate, self.center_hz, hz).map(|dab| {
                        self.dab = Some(dab);
                    }),
                    None => {
                        self.dab = None;
                        Ok(())
                    }
                };
                let _ = reply.send(result);
            }
            Command::DabService(sid) => {
                if let Some(dab) = self.dab.as_mut() {
                    dab.select_service(sid);
                }
            }
            Command::Scan(band) => match band {
                Some(band) => self.start_scan(band.into(), listener),
                None => {
                    self.finish_scan(listener);
                    self.finish_dab_scan(listener);
                }
            },
            Command::ScanDab => {
                if live {
                    self.start_dab_scan(listener);
                }
            }
            Command::Pause(paused) => {
                if let Feed::Recording { paced_from, .. } = &mut self.feed {
                    self.paused = paused;
                    *paced_from = None;
                }
            }
            Command::Seek(seconds) => {
                if let Err(e) = self.seek(seconds) {
                    listener.on_error(format!("seek: {e}"));
                }
                listener.on_status(-120.0, self.time(), self.position());
            }
            Command::Stereo(stereo) => {
                self.stereo = stereo;
                if let Some(fm) = self.fm.as_mut() {
                    fm.stereo_enabled = stereo;
                }
            }
            Command::AudioFill(fill) => {
                if let Some(fm) = self.fm.as_mut() {
                    fm.adjust_rate(fill);
                }
            }
            Command::Spectrum(settings) => {
                self.spectrum = settings.map(|(size, lines)| SpectrumTap::new(size, lines));
            }
            Command::RecordIq(directory, reply) => {
                let result = match directory {
                    Some(directory) => {
                        self.finish_recording(listener);
                        let start = match &self.feed {
                            Feed::Recording { start, samples, .. } if *start > 0.0 => {
                                *start + *samples as f64 / self.sample_rate as f64
                            }
                            _ => chrono::Utc::now().timestamp_millis() as f64 / 1e3,
                        };
                        IqRecorder::create(
                            Path::new(&directory),
                            start,
                            self.center_hz,
                            self.sample_rate,
                        )
                        .map(|r| {
                            let path = r.path.to_string_lossy().into_owned();
                            self.recorder = Some(r);
                            Some(path)
                        })
                        .map_err(|e| e.to_string())
                    }
                    None => {
                        self.finish_recording(listener);
                        Ok(None)
                    }
                };
                let _ = reply.send(result);
            }
            Command::Gain(gain, reply) => {
                let result = match &self.feed {
                    Feed::Live { source, .. } => {
                        source.set_gain(gain.clone()).map_err(|e| e.to_string())
                    }
                    Feed::Recording { .. } => Err("only for devices".into()),
                };
                if result.is_ok() {
                    self.gain = Some(gain);
                }
                let _ = reply.send(result);
            }
            Command::BiasTee(on, reply) => {
                let result = match &self.feed {
                    Feed::Live { source, .. } => source.set_bias_tee(on).map_err(|e| e.to_string()),
                    Feed::Recording { .. } => Err("only for devices".into()),
                };
                if result.is_ok() {
                    // Kept when the device is reopened
                    self.settings.input = desperado::sdr::with_bias_tee(&self.settings.input, on);
                }
                let _ = reply.send(result);
            }
            Command::Tune(center_hz, reply) => {
                let result = match &self.feed {
                    Feed::Live { source, .. } => source
                        .tune(center_hz.round() as u32)
                        .map_err(|e| e.to_string()),
                    Feed::Recording { .. } => Err("only for devices".into()),
                };
                if result.is_ok() {
                    self.finish_recording(listener);
                    self.center_hz = center_hz;
                    self.settle = (RETUNE_SETTLE * self.sample_rate as f64) as usize;
                    self.restart_fm();
                }
                let _ = reply.send(result);
            }
            Command::SampleRate(rate, reply) => {
                let result = if !live {
                    Err("only for devices".into())
                } else {
                    if let Feed::Live { runtime, source } = &mut self.feed {
                        let _ = runtime.block_on(source.stop());
                    }
                    Self::open_feed(&self.settings, rate, self.center_hz).map(|feed| {
                        self.feed = feed;
                        self.sample_rate = rate;
                        if let (Some(gain), Feed::Live { source, .. }) = (&self.gain, &self.feed) {
                            let _ = source.set_gain(gain.clone());
                        }
                    })
                };
                if result.is_ok() {
                    self.finish_recording(listener);
                    self.restart_fm();
                }
                let _ = reply.send(result);
            }
            Command::Stop => {}
        }
    }

    fn report_sample_rates(&self, listener: &dyn SessionListener) {
        if let Feed::Live { source, .. } = &self.feed
            && let Some(mut rates) = source.supported_sample_rates()
        {
            rates.sort_unstable();
            listener.on_sample_rates(rates);
        }
    }

    fn start_scan(&mut self, band: fmradio::FmBand, listener: &dyn SessionListener) {
        self.finish_scan(listener);
        let live = matches!(self.feed, Feed::Live { .. });
        let scan = crate::scan::Scan::new(
            band,
            self.center_hz,
            self.sample_rate,
            live,
            self.position(),
        );
        if let Some(center) = scan.first_center() {
            self.retune_for_scan(center, listener);
        }
        listener.on_scan_progress(0.0);
        self.scan = Some(scan);
    }

    fn retune_for_scan(&mut self, center_hz: f64, listener: &dyn SessionListener) {
        if let Feed::Live { source, .. } = &self.feed {
            match source.tune(center_hz.round() as u32) {
                Ok(()) => self.center_hz = center_hz,
                Err(e) => listener.on_error(format!("scan: {e}")),
            }
        }
    }

    fn scan_step(&mut self, chunk: &[Complex<f32>], listener: &dyn SessionListener) {
        let (rate, center) = (self.sample_rate, self.center_hz);
        let Some(scan) = self.scan.as_mut() else {
            return;
        };
        let step = scan.feed(chunk, rate, center, &mut |station| {
            listener.on_scan_station(station.clone())
        });
        match step {
            crate::scan::Step::Continue => {}
            crate::scan::Step::Tune(next) => {
                listener.on_scan_progress(scan.progress());
                self.retune_for_scan(next, listener);
            }
            crate::scan::Step::Done => self.finish_scan(listener),
        }
    }

    /// Back to where the session was: the device's centre, the recording's
    /// position, the station's decoder.
    fn finish_scan(&mut self, listener: &dyn SessionListener) {
        let Some(scan) = self.scan.take() else {
            return;
        };
        match scan.restore_position {
            Some(position) => {
                if let Err(e) = self.seek(position) {
                    listener.on_error(format!("scan: {e}"));
                }
            }
            None => {
                self.retune_for_scan(scan.restore_center, listener);
                self.restart_fm();
            }
        }
        listener.on_scan_progress(1.0);
        listener.on_scan_done(scan.found);
    }

    fn start_dab_scan(&mut self, listener: &dyn SessionListener) {
        self.finish_scan(listener);
        self.finish_dab_scan(listener);
        let scan = crate::dab_scan::DabScan::new(self.center_hz, self.sample_rate);
        self.retune_for_scan(scan.first_center(), listener);
        listener.on_scan_progress(0.0);
        self.dab_scan = Some(scan);
    }

    fn dab_scan_step(&mut self, chunk: &[Complex<f32>], listener: &dyn SessionListener) {
        let (rate, center) = (self.sample_rate, self.center_hz);
        let Some(scan) = self.dab_scan.as_mut() else {
            return;
        };
        let step = scan.feed(chunk, rate, center, &mut |ensemble| {
            listener.on_scan_ensemble(ensemble.clone())
        });
        match step {
            crate::dab_scan::Step::Continue => {}
            crate::dab_scan::Step::Tune(next) => {
                listener.on_scan_progress(scan.progress());
                self.retune_for_scan(next, listener);
            }
            crate::dab_scan::Step::Done => self.finish_dab_scan(listener),
        }
    }

    fn finish_dab_scan(&mut self, listener: &dyn SessionListener) {
        let Some(scan) = self.dab_scan.take() else {
            return;
        };
        self.retune_for_scan(scan.restore_center, listener);
        self.restart_fm();
        listener.on_scan_progress(1.0);
        listener.on_scan_dab_done(scan.found);
    }

    /// A recording's position (seconds from its start).
    fn position(&self) -> Option<f64> {
        match &self.feed {
            Feed::Recording { samples, .. } => Some(*samples as f64 / self.sample_rate as f64),
            Feed::Live { .. } => None,
        }
    }

    fn time(&self) -> Option<f64> {
        match &self.feed {
            Feed::Recording { start, samples, .. } if *start > 0.0 => {
                Some(*start + *samples as f64 / self.sample_rate as f64)
            }
            _ => None,
        }
    }

    /// Recordings: to a position, jumping when the file allows, otherwise
    /// skipping forward (from the start when going back).
    fn seek(&mut self, seconds: f64) -> Result<(), String> {
        let target = (seconds.max(0.0) * self.sample_rate as f64) as u64;
        let Feed::Recording {
            source, samples, ..
        } = &mut self.feed
        else {
            return Err("only for recordings".into());
        };
        let jumped = source.seek(target).map_err(|e| e.to_string())?;
        if !jumped {
            if target < *samples {
                self.feed = Self::open_feed(&self.settings, self.sample_rate, self.center_hz)?;
            }
            let Feed::Recording {
                source, samples, ..
            } = &mut self.feed
            else {
                unreachable!()
            };
            source
                .skip_samples(target - *samples)
                .map_err(|e| e.to_string())?;
        }
        if let Feed::Recording {
            samples,
            paced_from,
            ..
        } = &mut self.feed
        {
            *samples = target;
            *paced_from = None;
        }
        self.restart_fm();
        Ok(())
    }

    /// The same station after a retune or a new rate.
    fn restart_fm(&mut self) {
        if let Some(dab) = self.dab.take() {
            let channel = dab.channel_hz();
            let service = dab.selected_service();
            self.dab = DabReceiver::new(self.sample_rate, self.center_hz, channel)
                .ok()
                .map(|mut dab| {
                    dab.select_service(service);
                    dab
                });
        }
        if let Some(station) = self.fm.as_ref().map(FmReceiver::station_hz) {
            let mut fm = FmReceiver::new(self.sample_rate, self.center_hz, station);
            fm.stereo_enabled = self.stereo;
            self.fm = Some(fm);
            self.last_rds = None;
            let service = self.digital.as_ref().and_then(DigitalCompanion::service);
            self.digital = DigitalCompanion::new(self.sample_rate, self.center_hz, station).map(
                |mut digital| {
                    digital.select_service(service);
                    digital
                },
            );
        }
    }

    fn finish_recording(&mut self, listener: &dyn SessionListener) {
        if let Some(recorder) = self.recorder.take() {
            match recorder.finish() {
                Ok(path) => listener.on_recorded(path),
                Err(e) => listener.on_error(format!("I/Q recording: {e}")),
            }
        }
    }

    fn close(&mut self, listener: &dyn SessionListener) {
        self.finish_recording(listener);
        if let Feed::Live { runtime, source } = &mut self.feed {
            let _ = runtime.block_on(source.stop());
        }
        listener.on_stopped();
    }
}
