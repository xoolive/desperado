//! Several VORs and ILS localizers decoded from one I/Q stream, independent
//! of where the samples come from: one demodulator and one processor each;
//! VORs also have the files they keep.

use std::io;
use std::path::PathBuf;

use num_complex::Complex;

use super::dump::{DumpOptions, Dumps};
use crate::audio::AudioOutput;
use crate::decoders::{IlsFrame, IlsProcessor, VorDemodulator, VorProcessor, VorRadial, metrics};

/// Half the band a VOR channel keeps around its frequency (the baseband
/// lowpass), Hz.
pub const CHANNEL_HALF_WIDTH: f64 = 20_000.0;

/// The share of the sample rate usable on each side of the centre, away
/// from the anti-aliasing roll-off at the edges.
const USABLE: f64 = 0.47;

/// Around the centre, an RTL-SDR's DC spike: VORs are kept this far from it
/// when the centre is chosen for them, Hz.
pub const DC_CLEARANCE: f64 = 30_000.0;

/// Whether a VOR at `frequency_hz` lies within what is captured around
/// `center_hz` at `sample_rate`.
pub fn covers(sample_rate: u32, center_hz: f64, frequency_hz: f64) -> bool {
    (frequency_hz - center_hz).abs() + CHANNEL_HALF_WIDTH <= USABLE * sample_rate as f64
}

/// A centre for these VORs at this sample rate: the middle of their span,
/// moved away from any VOR by [`DC_CLEARANCE`] when `avoid_dc` (RTL-SDR);
/// `None` when they do not fit together.
pub fn plan_center(frequencies_hz: &[f64], sample_rate: u32, avoid_dc: bool) -> Option<f64> {
    let low = frequencies_hz.iter().copied().fold(f64::INFINITY, f64::min);
    let high = frequencies_hz
        .iter()
        .copied()
        .fold(f64::NEG_INFINITY, f64::max);
    if !low.is_finite() {
        return None;
    }
    let middle = (low + high) / 2.0;
    let fits = |c: f64| frequencies_hz.iter().all(|&f| covers(sample_rate, c, f));
    let clear = |c: f64| {
        !avoid_dc
            || frequencies_hz
                .iter()
                .all(|&f| (f - c).abs() >= DC_CLEARANCE)
    };
    // The middle, else small steps either side until clear of every VOR.
    let step = DC_CLEARANCE / 3.0;
    (0..40)
        .flat_map(|k| [middle + k as f64 * step, middle - k as f64 * step])
        .find(|&c| fits(c) && clear(c))
}

struct Channel {
    frequency_hz: f64,
    demodulator: VorDemodulator,
    processor: VorProcessor,
    window_iq_count: usize,
    window_clip_count: usize,
    meter: metrics::ChannelMeter,
    options: DumpOptions,
    /// Opened at the first samples, named after their time.
    dumps: Option<Dumps>,
}

/// An ILS localizer decoded from the same stream.
struct Localizer {
    frequency_hz: f64,
    window_seconds: f64,
    processor: IlsProcessor,
}

/// The VORs and localizers decoded from one stream.
pub struct VorChannels {
    sample_rate: u32,
    center_hz: f64,
    window_seconds: f64,
    morse_window_seconds: f64,
    debug_morse: bool,
    channels: Vec<Channel>,
    localizers: Vec<Localizer>,
    /// Frames completed, not taken yet.
    frames: Vec<IlsFrame>,
    /// The channel whose audio is played, and where.
    audio: Option<(f64, AudioOutput)>,
    /// Files closed so far (removed channels, sample rate changes).
    closed: Vec<PathBuf>,
}

impl VorChannels {
    pub fn new(
        sample_rate: u32,
        center_mhz: f64,
        window_seconds: f64,
        morse_window_seconds: f64,
        debug_morse: bool,
    ) -> Self {
        Self {
            sample_rate,
            center_hz: center_mhz * 1e6,
            window_seconds,
            morse_window_seconds,
            debug_morse,
            channels: Vec::new(),
            localizers: Vec::new(),
            frames: Vec::new(),
            audio: None,
            closed: Vec::new(),
        }
    }

    pub fn sample_rate(&self) -> u32 {
        self.sample_rate
    }

    pub fn center_mhz(&self) -> f64 {
        self.center_hz / 1e6
    }

    /// The VORs decoded, MHz.
    pub fn frequencies_mhz(&self) -> Vec<f64> {
        self.channels.iter().map(|c| c.frequency_hz / 1e6).collect()
    }

    /// The localizers decoded, MHz.
    pub fn localizers_mhz(&self) -> Vec<f64> {
        self.localizers
            .iter()
            .map(|l| l.frequency_hz / 1e6)
            .collect()
    }

    pub fn covers(&self, frequency_mhz: f64) -> bool {
        covers(self.sample_rate, self.center_hz, frequency_mhz * 1e6)
    }

    fn channel(&self, frequency_hz: f64) -> Option<usize> {
        self.channels
            .iter()
            .position(|c| (c.frequency_hz - frequency_hz).abs() < 1.0)
    }

    fn new_channel(&self, frequency_hz: f64, options: DumpOptions) -> Channel {
        let demodulator = VorDemodulator::new(self.sample_rate);
        let processor = VorProcessor::new(
            self.window_seconds,
            self.morse_window_seconds,
            demodulator.audio_rate(),
            self.debug_morse,
        );
        Channel {
            frequency_hz,
            demodulator,
            processor,
            window_iq_count: 0,
            window_clip_count: 0,
            meter: metrics::ChannelMeter::default(),
            options,
            dumps: None,
        }
    }

    fn localizer(&self, frequency_hz: f64) -> Option<usize> {
        self.localizers
            .iter()
            .position(|l| (l.frequency_hz - frequency_hz).abs() < 1.0)
    }

    fn new_localizer(&self, frequency_hz: f64, window_seconds: f64) -> Localizer {
        Localizer {
            frequency_hz,
            window_seconds,
            processor: IlsProcessor::new(
                self.sample_rate,
                window_seconds,
                self.morse_window_seconds,
                self.debug_morse,
            ),
        }
    }

    /// Refused when outside the captured band or already decoded.
    fn check(&self, frequency_mhz: f64) -> Result<(), String> {
        let frequency_hz = frequency_mhz * 1e6;
        if self.channel(frequency_hz).is_some() || self.localizer(frequency_hz).is_some() {
            return Err(format!("{frequency_mhz} MHz is already decoded"));
        }
        if !self.covers(frequency_mhz) {
            return Err(format!(
                "{frequency_mhz} MHz is outside what is captured: {:.3} MHz ± {:.0} kHz",
                self.center_mhz(),
                (USABLE * self.sample_rate as f64 - CHANNEL_HALF_WIDTH) / 1e3
            ));
        }
        Ok(())
    }

    /// Starts decoding a VOR. Refused when outside the captured band or
    /// already decoded.
    pub fn add(&mut self, frequency_mhz: f64, dumps: DumpOptions) -> Result<(), String> {
        self.check(frequency_mhz)?;
        let channel = self.new_channel(frequency_mhz * 1e6, dumps);
        self.channels.push(channel);
        Ok(())
    }

    /// Starts decoding an ILS localizer, one frame per `window_seconds`
    /// (longer than the chunks): see [`take_frames`](Self::take_frames).
    /// Refused as a VOR would be.
    pub fn add_localizer(&mut self, frequency_mhz: f64, window_seconds: f64) -> Result<(), String> {
        self.check(frequency_mhz)?;
        let localizer = self.new_localizer(frequency_mhz * 1e6, window_seconds);
        self.localizers.push(localizer);
        Ok(())
    }

    /// Stops decoding a localizer; false if it was not decoded.
    pub fn remove_localizer(&mut self, frequency_mhz: f64) -> bool {
        let Some(k) = self.localizer(frequency_mhz * 1e6) else {
            return false;
        };
        let frequency_hz = self.localizers.remove(k).frequency_hz;
        self.audio.take_if(|(f, _)| (*f - frequency_hz).abs() < 1.0);
        true
    }

    /// The localizers' frames completed since last asked.
    pub fn take_frames(&mut self) -> Vec<IlsFrame> {
        std::mem::take(&mut self.frames)
    }

    /// Stops decoding a VOR and closes its files; false if it was not decoded.
    pub fn remove(&mut self, frequency_mhz: f64) -> io::Result<bool> {
        let Some(k) = self.channel(frequency_mhz * 1e6) else {
            return Ok(false);
        };
        let channel = self.channels.remove(k);
        if let Some(dumps) = channel.dumps {
            self.closed.extend(dumps.paths());
            dumps.finish()?;
        }
        if self
            .audio
            .as_ref()
            .is_some_and(|(f, _)| (f - channel.frequency_hz).abs() < 1.0)
        {
            self.audio = None;
        }
        Ok(true)
    }

    /// Plays one VOR's or localizer's audio (the first VOR's when
    /// `frequency_mhz` is None).
    pub fn set_audio(&mut self, audio: AudioOutput, frequency_mhz: Option<f64>) {
        let frequency_hz = frequency_mhz
            .map(|f| f * 1e6)
            .or_else(|| self.channels.first().map(|c| c.frequency_hz));
        self.audio = frequency_hz.map(|f| (f, audio));
    }

    /// Stops the sound now, without playing out what is queued.
    pub fn stop_audio(&mut self) {
        if let Some((_, mut audio)) = self.audio.take() {
            audio.discard();
        }
    }

    /// Follows a retuned source: the channels keep decoding at their
    /// offsets from the new centre. Returns those now outside the band
    /// (still listed, decoding noise until removed or retuned back).
    pub fn retune(&mut self, center_mhz: f64) -> Vec<f64> {
        self.center_hz = center_mhz * 1e6;
        let vors = self.channels.iter().map(|c| c.frequency_hz);
        vors.chain(self.localizers.iter().map(|l| l.frequency_hz))
            .filter(|&f| !covers(self.sample_rate, self.center_hz, f))
            .map(|f| f / 1e6)
            .collect()
    }

    /// Follows a source reopened at another sample rate: demodulators and
    /// windows start again, files are closed (the next ones are named after
    /// the new rate and time).
    pub fn set_sample_rate(&mut self, sample_rate: u32) -> io::Result<()> {
        self.close_files()?;
        self.sample_rate = sample_rate;
        let specs: Vec<(f64, DumpOptions)> = self
            .channels
            .iter()
            .map(|c| (c.frequency_hz, c.options.clone()))
            .collect();
        self.channels = specs
            .into_iter()
            .map(|(f, o)| self.new_channel(f, o))
            .collect();
        self.localizers = self
            .localizers
            .iter()
            .map(|l| self.new_localizer(l.frequency_hz, l.window_seconds))
            .collect();
        Ok(())
    }

    fn close_files(&mut self) -> io::Result<()> {
        for channel in &mut self.channels {
            if let Some(dumps) = channel.dumps.take() {
                self.closed.extend(dumps.paths());
                dumps.finish()?;
            }
        }
        Ok(())
    }

    /// Decodes a chunk: `start_unix` is the time of its first sample,
    /// `end_unix` of its end (the radials' timestamps). Returns the radials
    /// whose window ended in it; the frames of the localizers are kept for
    /// [`take_frames`](Self::take_frames).
    pub fn process(
        &mut self,
        samples: &[Complex<f32>],
        start_unix: f64,
        end_unix: f64,
    ) -> io::Result<Vec<VorRadial>> {
        if samples.is_empty() {
            return Ok(Vec::new());
        }
        let clipped = samples
            .iter()
            .filter(|s| s.re.abs() >= 0.98 || s.im.abs() >= 0.98)
            .count();
        for localizer in &mut self.localizers {
            let offset = localizer.frequency_hz - self.center_hz;
            let audio = localizer.processor.push(samples, offset);
            if let Some((frequency, output)) = self.audio.as_mut()
                && (*frequency - localizer.frequency_hz).abs() < 1.0
            {
                output.write_morse(&audio, localizer.processor.audio_rate())?;
            }
            self.frames.extend(
                localizer
                    .processor
                    .take_frame(end_unix, localizer.frequency_hz / 1e6),
            );
        }
        let mut radials = Vec::new();
        for channel in &mut self.channels {
            let offset = channel.frequency_hz - self.center_hz;
            let audio_rate = channel.demodulator.audio_rate();
            let (var_30, ref_30, audio, baseband) =
                channel.demodulator.demodulate_channel(samples, offset);
            channel.window_iq_count += samples.len();
            channel.window_clip_count += clipped;
            channel.meter.push(&baseband, audio_rate);

            if channel.dumps.is_none() && !channel.options.is_empty() {
                channel.dumps = Some(Dumps::open(
                    &channel.options,
                    start_unix,
                    channel.frequency_hz.round() as u32,
                    channel.demodulator.channel_rate(),
                )?);
            }
            if let Some(dumps) = channel.dumps.as_mut() {
                if let Some(iq) = dumps.iq.as_mut() {
                    iq.write(&baseband)?;
                }
                if let Some(wav) = dumps.wav.as_mut() {
                    wav.write(&audio)?;
                }
            }
            if let Some((frequency, output)) = self.audio.as_mut()
                && (*frequency - channel.frequency_hz).abs() < 1.0
            {
                output.write_morse(&audio, audio_rate)?;
            }

            if channel.processor.accumulate(&audio, &var_30, &ref_30) {
                let clipping = (channel.window_iq_count > 0)
                    .then(|| channel.window_clip_count as f64 / channel.window_iq_count as f64);
                if let Some(mut output) =
                    channel
                        .processor
                        .emit(end_unix, clipping, channel.window_iq_count, audio_rate)
                {
                    channel.window_iq_count = 0;
                    channel.window_clip_count = 0;
                    let (level, noise_floor) = channel.meter.take();
                    output.signal_quality.level_dbfs = level;
                    output.signal_quality.noise_floor_dbfs = noise_floor;
                    let radial = VorRadial::new(
                        metrics::round_decimals(end_unix, 5),
                        metrics::round_decimals(output.radial, 2),
                        channel.frequency_hz / 1e6,
                    )
                    .with_quality(output.signal_quality)
                    .with_ident(output.ident)
                    .with_morse_debug(output.morse_debug);
                    if let Some(jsonl) = channel.dumps.as_mut().and_then(|d| d.jsonl.as_mut()) {
                        jsonl.write(&radial)?;
                    }
                    radials.push(radial);
                }
            }
        }
        Ok(radials)
    }

    /// The files completed since last asked.
    pub fn take_closed(&mut self) -> Vec<PathBuf> {
        std::mem::take(&mut self.closed)
    }

    /// Closes every file; returns all the files written.
    pub fn finish(mut self) -> io::Result<Vec<PathBuf>> {
        self.close_files()?;
        Ok(std::mem::take(&mut self.closed))
    }
}

impl Drop for VorChannels {
    fn drop(&mut self) {
        // WAV headers are completed on finish; a dropped receiver still
        // leaves readable files.
        let _ = self.close_files();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coverage_keeps_the_channel_inside_the_band() {
        // 1.8 MS/s around 115.2 MHz: BIG 115.1 and OCK 115.3 fit; usable
        // up to 0.47 × 1.8 MHz from the centre, less the channel's 20 kHz.
        assert!(covers(1_800_000, 115.2e6, 115.1e6));
        assert!(covers(1_800_000, 115.2e6, 115.3e6));
        assert!(covers(1_800_000, 115.2e6, 116.0e6));
        assert!(!covers(1_800_000, 115.2e6, 116.1e6));
        // A decimated channel file, centred on its VOR.
        assert!(covers(50_000, 116.0e6, 116.0e6));
    }

    #[test]
    fn centre_between_vors_and_clear_of_them() {
        let c = plan_center(&[115.1e6, 115.3e6], 1_800_000, true).unwrap();
        assert!((c - 115.2e6).abs() < 1.0);
        // One VOR: the centre moves off it for an RTL-SDR.
        let c = plan_center(&[116.0e6], 2_400_000, true).unwrap();
        assert!((c - 116.0e6).abs() >= DC_CLEARANCE);
        assert!(covers(2_400_000, c, 116.0e6));
        // Too far apart for an RTL-SDR, together for an Airspy R2.
        assert!(plan_center(&[108.2e6, 117.7e6], 2_400_000, true).is_none());
        assert!(plan_center(&[108.2e6, 112.7e6], 10_000_000, false).is_some());
    }
}
