//! VOR WAV source with on-the-fly 30 Hz extraction.
//!
//! This module provides VOR decoding from pre-demodulated WAV audio files.
//! Unlike the I/Q path which handles RF samples, the WAV path operates on
//! already-demodulated AM audio at 48 kHz.
//!
//! # Processing Pipeline
//!
//! ```text
//! WAV Audio (48 kHz) → Extract subcarriers → Extract 30 Hz signals (per chunk)
//!                   ├─ Variable subcarrier (9-11 kHz) → envelope → 30 Hz lowpass
//!                   ├─ Reference subcarrier (9.5-10.5 kHz) → phase differences → 30 Hz lowpass
//!                   └─ 1020 Hz bandpass → Hilbert → envelope → Morse decode
//! ```

use std::f64::consts::PI;
use std::io;
use std::path::Path;
use std::time::{SystemTime, UNIX_EPOCH};

use chrono::NaiveDateTime;
use hound::WavReader;
use num_complex::Complex;
use rustfft::FftPlanner;

use crate::audio::AudioOutput;
use crate::decoders::{VorDemodulator, VorProcessor, VorRadial, metrics};

/// Iterator that reads a WAV audio file and emits [`VorRadial`] measurements.
///
/// The WAV must be mono PCM (16-bit) or float (32-bit) containing
/// AM-demodulated VOR audio: GQRX's AM recordings, or the audio voracious
/// keeps for each VOR (`--wav`). It is decoded as the I/Q path decodes its
/// audio, in 0.1 s chunks: the same demodulator (variable 30 Hz from the
/// AM, reference from the 9960 Hz subcarrier), the same radial estimate,
/// metrics and Morse ident, so that a kept WAV gives the radials it was
/// recorded with.
pub struct WavVorSource {
    /// Raw audio samples (bipolar, normalised to −1..+1).
    samples: Vec<f64>,
    sample_rate: f64,
    timestamp_base: f64,
    vor_frequency: f64,
    chunk_samples: usize,

    // Position in the recording for windowed analysis and playback.
    pos: usize,
    demodulator: VorDemodulator,
    processor: VorProcessor,
    audio_output: Option<AudioOutput>,
}

impl WavVorSource {
    /// Open a WAV file for VOR decoding.
    ///
    /// - `vor_freq_mhz`: the VOR frequency (label only, used in JSON output)
    /// - `window_seconds`: Radial averaging window (default 3.0 s)
    /// - `morse_window_seconds`: Morse accumulation window (default 15.0 s)
    /// - `debug_morse`: include candidate list in JSON output
    pub fn new<P: AsRef<Path>>(
        path: P,
        vor_freq_mhz: f64,
        window_seconds: f64,
        morse_window_seconds: f64,
        debug_morse: bool,
    ) -> Result<Self, io::Error> {
        let path_ref = path.as_ref();
        let (raw_samples, sample_rate) = read_wav_mono(path_ref)?;
        if sample_rate < 24_000.0 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("{sample_rate} Hz is too low for the 9960 Hz subcarrier"),
            ));
        }

        // Normalize by maximum amplitude
        let max_amp = raw_samples.iter().map(|x| x.abs()).fold(0.0f64, f64::max);
        let normalized_samples: Vec<f64> = if max_amp > 1e-9 {
            raw_samples.iter().map(|x| x / max_amp).collect()
        } else {
            raw_samples
        };

        let (samples, _carrier) = demod_real_if(&normalized_samples, sample_rate);

        let timestamp_base = parse_wav_start_unix(path_ref).unwrap_or_else(unix_now_seconds);
        let demodulator = VorDemodulator::new(sample_rate.round() as u32);
        let processor = VorProcessor::new(
            window_seconds,
            morse_window_seconds,
            demodulator.audio_rate(),
            debug_morse,
        );

        Ok(Self {
            samples,
            sample_rate,
            timestamp_base,
            vor_frequency: vor_freq_mhz,
            chunk_samples: ((sample_rate / 10.0) as usize).max(1),
            pos: 0,
            demodulator,
            processor,
            audio_output: None,
        })
    }

    /// Set audio output for real-time audio playback.
    pub fn set_audio_output(&mut self, audio: AudioOutput) {
        self.audio_output = Some(audio);
    }
}

impl WavVorSource {
    /// One chunk (0.1 s) decoded: the radial it completed, if any; None at
    /// the end.
    pub fn step(&mut self) -> Option<Result<Option<VorRadial>, io::Error>> {
        if self.pos >= self.samples.len() {
            return None;
        }
        let end = (self.pos + self.chunk_samples).min(self.samples.len());
        let chunk = &self.samples[self.pos..end];
        self.pos = end;

        if let Some(ref mut audio_out) = self.audio_output
            && let Err(e) = audio_out.write_morse(chunk, self.sample_rate)
        {
            return Some(Err(e));
        }

        let (var_30, ref_30, audio) = self.demodulator.demodulate_audio(chunk);
        if !self.processor.accumulate(&audio, &var_30, &ref_30) {
            return Some(Ok(None));
        }
        let timestamp = self.timestamp_base + self.pos as f64 / self.sample_rate;
        let radial = self
            .processor
            .emit(timestamp, None, self.pos, self.demodulator.audio_rate())
            .map(|output| {
                VorRadial::new(
                    metrics::round_decimals(timestamp, 5),
                    metrics::round_decimals(output.radial, 2),
                    self.vor_frequency,
                )
                .with_quality(output.signal_quality)
                .with_ident(output.ident)
                .with_morse_debug(output.morse_debug)
            });
        Some(Ok(radial))
    }

    /// Moves to `unix` (seconds since 1970): what follows starts there.
    pub fn skip_to(&mut self, unix: f64) {
        let target = ((unix - self.timestamp_base) * self.sample_rate).max(0.0) as usize;
        self.pos = self.pos.max(target.min(self.samples.len()));
    }

    /// Stops the sound now.
    pub fn stop_audio(&mut self) {
        if let Some(mut audio) = self.audio_output.take() {
            audio.discard();
        }
    }
}

impl Iterator for WavVorSource {
    type Item = Result<VorRadial, io::Error>;

    fn next(&mut self) -> Option<Self::Item> {
        loop {
            match self.step()? {
                Ok(Some(radial)) => return Some(Ok(radial)),
                Ok(None) => {}
                Err(e) => return Some(Err(e)),
            }
        }
    }
}

// ──────────────────────────────────────────────────────────────────────────────
// WAV file reading utilities
// ──────────────────────────────────────────────────────────────────────────────

/// Read a WAV file and return mono samples normalized to float.
pub(super) fn read_wav_mono<P: AsRef<Path>>(path: P) -> Result<(Vec<f64>, f64), io::Error> {
    let reader = WavReader::open(&path)
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e.to_string()))?;

    let spec = reader.spec();
    if spec.channels != 1 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("Expected mono WAV, got {} channels", spec.channels),
        ));
    }

    let sample_rate = spec.sample_rate as f64;
    let invalid = |e: hound::Error| io::Error::new(io::ErrorKind::InvalidData, e.to_string());
    let samples: Vec<f64> = match (spec.sample_format, spec.bits_per_sample) {
        // voracious' own (`--wav`): 32-bit float.
        (hound::SampleFormat::Float, 32) => reader
            .into_samples::<f32>()
            .map(|s| s.map(f64::from).map_err(invalid))
            .collect::<Result<_, _>>()?,
        (hound::SampleFormat::Int, 16) => reader
            .into_samples::<i16>()
            .map(|s| s.map(|x| x as f64 / 32768.0).map_err(invalid))
            .collect::<Result<_, _>>()?,
        (format, bits) => {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("unsupported WAV: {bits}-bit {format:?}"),
            ));
        }
    };
    Ok((samples, sample_rate))
}

/// Parse UTC timestamp from WAV filename: GQRX's and voracious'
/// `gqrx_20251107_182558_116000000.wav`, `cubic_20241024_103228_111755000.wav`
/// or `114.850_2024-10-24_10-32-28.wav`.
pub(super) fn parse_wav_start_unix<P: AsRef<Path>>(path: P) -> Option<f64> {
    if let Some(start) = crate::timestamp_helpers::parse_gqrx_start_unix(path.as_ref()) {
        return Some(start);
    }
    let filename = path.as_ref().file_name()?.to_string_lossy();
    let name_without_ext = filename.split('.').next()?;
    let parts: Vec<&str> = name_without_ext.split('_').collect();
    if parts.len() < 3 {
        return None;
    }

    let date_part = parts[1];
    let time_part = parts[2];
    let datetime_str = format!("{date_part} {time_part}");
    let dt = ["%Y-%m-%d %H-%M-%S", "%Y%m%d %H%M%S"]
        .iter()
        .find_map(|format| NaiveDateTime::parse_from_str(&datetime_str, format).ok())?;
    Some(dt.and_utc().timestamp() as f64)
}

/// Get current time as Unix timestamp (seconds since epoch).
pub(super) fn unix_now_seconds() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

/// Detect and suppress a residual IF carrier from a WAV recording.
fn demod_real_if(samples: &[f64], sample_rate: f64) -> (Vec<f64>, Option<f64>) {
    // Spectrum analysis for carrier detection
    let fft_len = samples.len().min(1 << 17).next_power_of_two();
    let mut planner = FftPlanner::<f64>::new();
    let fft = planner.plan_fft_forward(fft_len);

    let mut spectrum: Vec<Complex<f64>> = samples[..fft_len]
        .iter()
        .map(|&s| Complex::new(s, 0.0))
        .collect();
    fft.process(&mut spectrum);

    // Power spectrum (one-sided)
    let num_bins = fft_len / 2;
    let power: Vec<f64> = spectrum[..num_bins].iter().map(|c| c.norm_sqr()).collect();
    let bin_hz = sample_rate / fft_len as f64;

    // Find dominant peak above 200 Hz
    let min_bin = (200.0 / bin_hz).ceil() as usize;
    let (peak_bin, &peak_power) = power[min_bin..]
        .iter()
        .enumerate()
        .max_by(|(_, a), (_, b)| a.partial_cmp(b).unwrap())
        .map(|(i, p)| (i + min_bin, p))
        .unwrap_or((min_bin, &0.0));

    // Check if peak is significant
    let mut sorted_power = power.clone();
    sorted_power.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let median_power = sorted_power[sorted_power.len() / 2];

    let threshold_linear = median_power * 100.0; // 20 dB above median
    if peak_power < threshold_linear || median_power == 0.0 {
        return (samples.to_vec(), None);
    }
    // The VOR's own lines are not a carrier: the 1020 Hz ident, the 9960 Hz
    // subcarrier (±480 Hz deviation, ±1 %).
    let peak_hz = peak_bin as f64 * bin_hz;
    if (900.0..=1150.0).contains(&peak_hz) || (9300.0..=10700.0).contains(&peak_hz) {
        return (samples.to_vec(), None);
    }

    // Refine carrier frequency
    let lo = peak_bin.saturating_sub(2);
    let hi = (peak_bin + 3).min(num_bins);
    let (weighted_freq, weight_sum) =
        power[lo..hi]
            .iter()
            .enumerate()
            .fold((0.0_f64, 0.0_f64), |(wf, ws), (i, &p)| {
                let freq = (lo + i) as f64 * bin_hz;
                (wf + freq * p, ws + p)
            });
    let carrier_freq = if weight_sum > 0.0 {
        weighted_freq / weight_sum
    } else {
        peak_bin as f64 * bin_hz
    };

    // Apply notch filter
    let q = 30.0_f64;
    let w0 = 2.0 * PI * carrier_freq / sample_rate;
    let alpha = w0.sin() / (2.0 * q);
    let cos_w0 = w0.cos();

    // Notch biquad coefficients
    let b0 = 1.0;
    let b1 = -2.0 * cos_w0;
    let b2 = 1.0;
    let a1 = -2.0 * cos_w0;
    let a2 = 1.0 - alpha;

    // Forward pass
    let mut filtered = vec![0.0; samples.len()];
    let mut y1 = 0.0;
    let mut y2 = 0.0;
    let mut x1 = 0.0;
    let mut x2 = 0.0;

    for (i, &x) in samples.iter().enumerate() {
        let y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
        filtered[i] = y;
        x2 = x1;
        x1 = x;
        y2 = y1;
        y1 = y;
    }

    // Backward pass (zero-phase)
    let reversed: Vec<f64> = filtered.iter().rev().cloned().collect();
    let mut backward = vec![0.0; samples.len()];
    y1 = 0.0;
    y2 = 0.0;
    x1 = 0.0;
    x2 = 0.0;

    for (i, &x) in reversed.iter().enumerate() {
        let y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
        backward[i] = y;
        x2 = x1;
        x1 = x;
        y2 = y1;
        y1 = y;
    }

    backward.reverse();
    (backward, Some(carrier_freq))
}
