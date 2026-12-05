//! An FM broadcast receiver as a library: I/Q chunks in (from any source),
//! stereo audio at 48 kHz and RDS out. The chain of the `fmradio` command:
//! shift to the station, decimation to the multiplex rate (~240 kHz),
//! optional AFC, FM discrimination, stereo decoding on the 19 kHz pilot,
//! de-emphasis (50 µs), RDS on the pilot's third harmonic, resampling.

use std::f32::consts::PI;

use desperado::dsp::{
    DspBlock, afc::SquareFreqOffsetCorrection, decimator::Decimator, rotate::Rotate,
};
use num_complex::Complex;
use rubato::{
    Adjustable, Async, FixedAsync, Resampler, SincInterpolationParameters, SincInterpolationType,
    WindowFunction, audioadapter_buffers::direct::InterleavedSlice,
};

use crate::fm::{DeemphasisFilter, PhaseExtractor};
use crate::rds::{RdsDecoder, RdsResamplerCustom, StereoDecoderPLL};

/// The audio rate, samples per second per channel.
pub const AUDIO_RATE: u32 = 48_000;
/// The multiplex rate aimed at: the I/Q rate over an integer factor.
const MPX_RATE: f32 = 240_000.0;
const RDS_RATE: f32 = 171_000.0;

/// What RDS has decoded so far.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct RdsInfo {
    /// Programme service name (8 characters).
    pub station: Option<String>,
    pub radio_text: Option<String>,
    /// Programme identification; 0 until received.
    pub pi: u16,
    pub program_type: String,
    /// Clock time, as RDS sends it.
    pub clock: Option<String>,
    /// Alternative frequencies, Hz.
    pub alternative_frequencies: Vec<u32>,
    /// Blocks received (valid), blocks checked, groups decoded.
    pub blocks: u32,
    pub blocks_checked: u32,
    pub groups: u32,
}

/// One chunk's output.
#[derive(Debug, Clone, Default)]
pub struct FmOutput {
    /// Stereo audio at [`AUDIO_RATE`], interleaved left/right.
    pub audio: Vec<f32>,
    /// The I/Q level after decimation, dBFS.
    pub level_dbfs: f32,
    /// RDS, when a block came in this chunk.
    pub rds: Option<RdsInfo>,
    /// The multiplex as demodulated (at [`FmReceiver::mpx_rate`]), when
    /// [`FmReceiver::mpx_enabled`]: for an external RDS decoder.
    pub mpx: Vec<f32>,
}

/// An FM receiver for one station within the captured band.
pub struct FmReceiver {
    sample_rate: u32,
    center_hz: f64,
    station_hz: f64,
    mpx_rate: f32,
    rotate: Rotate,
    decimator: Decimator,
    afc: Option<SquareFreqOffsetCorrection>,
    phase: PhaseExtractor,
    stereo: StereoDecoderPLL,
    deemphasis: (DeemphasisFilter, DeemphasisFilter),
    rds_resampler: RdsResamplerCustom,
    rds: RdsDecoder,
    resampler: AudioResampler,
    /// Stereo; false folds to mono (weak stations).
    pub stereo_enabled: bool,
    /// False: RDS only, no audio (a scan listening to several stations).
    pub audio_enabled: bool,
    /// The demodulated multiplex in [`FmOutput::mpx`].
    pub mpx_enabled: bool,
    rds_log: bool,
    gain: f32,
}

impl FmReceiver {
    /// `station_hz` within `center_hz` ± `sample_rate`/2.
    pub fn new(sample_rate: u32, center_hz: f64, station_hz: f64) -> Self {
        let factor = ((sample_rate as f32 / MPX_RATE).round() as usize).max(1);
        let mpx_rate = sample_rate as f32 / factor as f32;
        let mut rds = RdsDecoder::new(RDS_RATE, false);
        rds.set_print_json_output(false);
        Self {
            sample_rate,
            center_hz,
            station_hz,
            mpx_rate,
            rotate: Self::rotation(sample_rate, center_hz, station_hz),
            decimator: Decimator::new(factor),
            afc: None,
            phase: PhaseExtractor::new(),
            stereo: StereoDecoderPLL::new(mpx_rate),
            deemphasis: (
                DeemphasisFilter::new(mpx_rate, 50e-6),
                DeemphasisFilter::new(mpx_rate, 50e-6),
            ),
            rds_resampler: RdsResamplerCustom::new(mpx_rate, RDS_RATE),
            rds,
            resampler: AudioResampler::new(AUDIO_RATE as f64 / mpx_rate as f64),
            stereo_enabled: true,
            audio_enabled: true,
            mpx_enabled: false,
            rds_log: false,
            gain: 0.5,
        }
    }

    fn rotation(sample_rate: u32, center_hz: f64, station_hz: f64) -> Rotate {
        Rotate::new(-2.0 * PI * (station_hz - center_hz) as f32 / sample_rate as f32)
    }

    pub fn station_hz(&self) -> f64 {
        self.station_hz
    }

    pub fn center_hz(&self) -> f64 {
        self.center_hz
    }

    /// The multiplex rate, samples per second.
    pub fn mpx_rate(&self) -> f32 {
        self.mpx_rate
    }

    /// Automatic frequency correction (a station slightly off its nominal
    /// frequency).
    pub fn set_afc(&mut self, enabled: bool) {
        self.afc = enabled.then(|| SquareFreqOffsetCorrection::with_params(2048, 64, false));
    }

    /// Another station: everything starts again (demodulation, stereo, RDS).
    pub fn set_station(&mut self, center_hz: f64, station_hz: f64) {
        let (stereo, audio, mpx) = (self.stereo_enabled, self.audio_enabled, self.mpx_enabled);
        let (afc, rds_log) = (self.afc.is_some(), self.rds_log);
        *self = Self::new(self.sample_rate, center_hz, station_hz);
        self.stereo_enabled = stereo;
        self.audio_enabled = audio;
        self.mpx_enabled = mpx;
        self.set_afc(afc);
        self.set_rds_log(rds_log);
    }

    /// Each RDS group logged as JSON (`tracing`, target `fmradio::rds_json`).
    pub fn set_rds_log(&mut self, enabled: bool) {
        self.rds_log = enabled;
        self.rds.set_print_json_output(enabled);
    }

    /// Live sources: nudges the output rate towards a playback buffer
    /// `fill` (0–1) of about 40 %, against the device's clock drift.
    pub fn adjust_rate(&mut self, fill: f64) {
        self.resampler.adjust(fill);
    }

    pub fn rds(&self) -> RdsInfo {
        let (_, blocks, groups, blocks_checked) = self.rds.stats();
        RdsInfo {
            station: self.rds.station_name().filter(|s| !s.trim().is_empty()),
            radio_text: self.rds.radio_text().filter(|s| !s.trim().is_empty()),
            pi: self.rds.program_id(),
            program_type: self.rds.program_type(),
            clock: self.rds.clock_time().map(|t| format!("{t}")),
            alternative_frequencies: self.rds.alt_frequencies(),
            blocks,
            blocks_checked,
            groups,
        }
    }

    pub fn process(&mut self, iq: &[Complex<f32>]) -> FmOutput {
        if iq.is_empty() {
            return FmOutput::default();
        }
        let shifted = self.rotate.process(iq);
        let decimated = self.decimator.process(&shifted);
        let level_dbfs = level_dbfs(&decimated);
        let decimated = match self.afc.as_mut() {
            Some(afc) => afc.process(&decimated),
            None => decimated,
        };
        let phase = self.phase.process(&decimated);
        let (left, right, pilot) = self.stereo.process(&phase);
        let (rds_i, rds_q) = self.rds_resampler.process_with_pilot(&phase, &pilot);
        let rds = (!rds_i.is_empty()).then(|| {
            self.rds.process_iq(&rds_i, &rds_q);
            // Not logged: kept by the decoder until taken.
            drop(self.rds.take_json_outputs());
            self.rds()
        });
        let mpx = if self.mpx_enabled { phase } else { Vec::new() };
        if !self.audio_enabled {
            return FmOutput {
                level_dbfs,
                rds,
                mpx,
                ..Default::default()
            };
        }
        let left = self.deemphasis.0.process(&left);
        let right = self.deemphasis.1.process(&right);

        let mut interleaved = Vec::with_capacity(left.len() * 2);
        for (l, r) in left.iter().zip(&right) {
            if self.stereo_enabled {
                interleaved.extend([*l, *r]);
            } else {
                let m = 0.5 * (l + r);
                interleaved.extend([m, m]);
            }
        }
        let mut audio = self.resampler.process(&interleaved);
        self.level(&mut audio);
        FmOutput {
            audio,
            level_dbfs,
            rds,
            mpx,
        }
    }

    /// The command's AGC (slow release) and soft limiting.
    fn level(&mut self, audio: &mut [f32]) {
        let peak = audio.iter().fold(0.0f32, |a, &b| a.max(b.abs()));
        if peak > 1e-4 {
            let target = 0.5 / peak;
            let k = if target < self.gain { 0.999 } else { 0.9999 };
            self.gain = (self.gain * k + target * (1.0 - k)).clamp(0.01, 2.0);
        }
        for s in audio.iter_mut() {
            let x = *s * self.gain;
            *s = if x > 1.0 {
                1.0 - (-10.0 * (x - 1.0)).exp()
            } else if x < -1.0 {
                -1.0 + (-10.0 * (-x - 1.0)).exp()
            } else {
                x
            };
        }
    }
}

fn level_dbfs(iq: &[Complex<f32>]) -> f32 {
    if iq.is_empty() {
        return -120.0;
    }
    let power = iq.iter().map(|x| x.norm_sqr()).sum::<f32>() / iq.len() as f32;
    10.0 * power.max(1e-12).log10()
}

/// Stereo sinc resampler to 48 kHz, its ratio nudged to follow a playback
/// buffer (the command's, without its console meter).
struct AudioResampler {
    resampler: Async<f32>,
    leftover: Vec<f32>,
    nominal: f64,
    smoothed: f64,
    integral: f64,
}

impl AudioResampler {
    fn new(ratio: f64) -> Self {
        let params = SincInterpolationParameters {
            sinc_len: 256,
            f_cutoff: Some(0.95),
            interpolation: SincInterpolationType::Cubic,
            oversampling_factor: 160,
            window: WindowFunction::BlackmanHarris2,
        };
        Self {
            resampler: Async::<f32>::new_sinc(ratio, 2.0, &params, 1024, 2, FixedAsync::Output)
                .expect("valid resampler parameters"),
            leftover: Vec::new(),
            nominal: ratio,
            smoothed: 0.0,
            integral: 0.0,
        }
    }

    fn adjust(&mut self, fill: f64) {
        let error = 0.4 - fill;
        self.smoothed = 0.9 * self.smoothed + 0.1 * error;
        let (low, high) = (self.nominal * 0.95, self.nominal * 1.05);
        let unclamped = self.nominal + 0.004 * self.smoothed + 2e-4 * self.integral;
        if !(unclamped > high && self.smoothed > 0.0 || unclamped < low && self.smoothed < 0.0) {
            self.integral = (self.integral + self.smoothed).clamp(-500.0, 500.0);
        }
        let ratio = (self.nominal + 0.004 * self.smoothed + 2e-4 * self.integral).clamp(low, high);
        let _ = self.resampler.set_resample_ratio(ratio, true);
    }

    fn process(&mut self, input: &[f32]) -> Vec<f32> {
        self.leftover.extend_from_slice(input);
        let mut output = Vec::new();
        loop {
            let frames = self.resampler.input_frames_next();
            if self.leftover.len() < frames * 2 {
                break;
            }
            let chunk: Vec<f32> = self.leftover.drain(..frames * 2).collect();
            let Ok(block) = InterleavedSlice::new(&chunk, 2, frames) else {
                break;
            };
            match self.resampler.process(&block, None) {
                Ok(out) => output.extend(out.take_data()),
                Err(_) => break,
            }
        }
        output
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A stereo FM station 200 kHz off the centre: a 1 kHz tone on the left
    /// only, the 19 kHz pilot, ±75 kHz deviation.
    #[test]
    fn a_synthetic_station_gives_stereo_audio_at_48k() {
        let rate = 1_024_000u32;
        let offset = 200_000.0f64;
        let seconds = 1.0;
        let mut phase = 0.0f64;
        let iq: Vec<Complex<f32>> = (0..(rate as f64 * seconds) as usize)
            .map(|i| {
                let t = i as f64 / rate as f64;
                let tone = (std::f64::consts::TAU * 1000.0 * t).sin();
                let pilot = 0.1 * (std::f64::consts::TAU * 19_000.0 * t).sin();
                // L = tone, R = 0: L+R = tone, L−R = tone on 38 kHz.
                let mpx = 0.45 * tone
                    + 0.45 * tone * (std::f64::consts::TAU * 38_000.0 * t).sin()
                    + pilot;
                phase += std::f64::consts::TAU * (offset + 75_000.0 * mpx) / rate as f64;
                Complex::from_polar(0.5, phase as f32)
            })
            .collect();
        let mut receiver = FmReceiver::new(rate, 100.0e6, 100.2e6);
        let audio: Vec<f32> = iq
            .chunks(16_384)
            .flat_map(|c| receiver.process(c).audio)
            .collect();
        // About a second of stereo at 48 kHz (less the filters' delay).
        assert!(audio.len() > 2 * 40_000, "{} samples", audio.len());
        let late = &audio[audio.len() / 2..];
        let rms = |channel: usize| {
            (late
                .iter()
                .skip(channel)
                .step_by(2)
                .map(|x| x * x)
                .sum::<f32>()
                / (late.len() / 2) as f32)
                .sqrt()
        };
        assert!(rms(0) > 0.1, "left {}", rms(0));
    }
}
