//! Signal quality metrics and analysis for VOR and ILS localizer signals
//!
//! This module provides functions to compute and format various signal quality
//! metrics that characterize the strength, clarity, and stability of VOR reception.
//!
//! # Metrics Computed
//!
//! - **SNR at 9960 Hz:** Signal-to-noise ratio of the reference subcarrier, over its whole band
//! - **SNR at 30 Hz:** Signal-to-noise ratio of the reference/variable 30 Hz subcarrier
//! - **Phase Lock Quality:** Stability and purity of the relative 30 Hz phase
//! - **Radial Variance:** Circular variance of measured radial headings (stability indicator)
//! - **Clipping Ratio:** Percentage of I/Q samples that saturate (overload detector)
//! - **Level and noise floor:** Power in the VOR's channel, in dBFS (see [`ChannelMeter`])
//! - **ILS:** SNR of the 90 and 150 Hz tones, sum of the modulation depths, DDM spread
//!
//! # Algorithm Notes
//!
//! - **Tone Power Measurement:** Uses I/Q correlation at specific frequencies via Goertzel-like algorithm
//! - **Phase Lock:** Circular coherence across subwindows, weighted by 30 Hz purity
//! - **Circular Variance:** Converts degree-based radials to unit vectors, measures spread
//! - **Clipping Detection:** Tracks when |I| ≥ 0.98 or |Q| ≥ 0.98 during sample collection

use super::ils_loc::{ILS_NOMINAL_MODULATION_SUM, IlsSignalQuality};
use super::vor::SignalQualityMetrics;
use num_complex::Complex;
use rustfft::FftPlanner;

/// Compute all signal quality metrics for a VOR measurement window.
///
/// This is the main entry point for quality analysis. It orchestrates measurements
/// of SNR, phase lock, clipping, and radial stability.
///
/// # Arguments
///
/// - `clipping_ratio`: Optional measured clipping ratio (0.0 - 1.0)
/// - `audio`: Full audio output from demodulator (3 kHz sample rate)
/// - `var_30`: Variable 30 Hz subcarrier signal
/// - `ref_30`: Reference 30 Hz subcarrier signal
/// - `sample_rate`: Audio sample rate (Hz)
/// - `window_iq_count`: Total I/Q samples collected in this window (for clipping resolution)
/// - `radial_history`: Recent radial measurements (degrees)
///
/// # Returns
///
/// A `SignalQualityMetrics` struct with formatted strings for display.
pub fn compute_signal_quality(
    clipping_ratio: Option<f64>,
    audio: &[f64],
    var_30: &[f64],
    ref_30: &[f64],
    sample_rate: f64,
    window_iq_count: usize,
    radial_history: &[f64],
) -> SignalQualityMetrics {
    // The 9960 Hz reference subcarrier, over its whole band.
    let snr_9960_db = subcarrier_snr_db(audio, sample_rate);

    // Compare each channel's own tone/noise powers, then report the weaker
    // SNR. Combining one channel's signal with the other's noise was optimistic
    // and depended on their unrelated amplitude scales.
    let noise_frequencies = &[15.0, 20.0, 25.0, 35.0, 40.0, 45.0];
    let snr_30_db = tone_snr_db(var_30, sample_rate, 30.0, noise_frequencies).min(tone_snr_db(
        ref_30,
        sample_rate,
        30.0,
        noise_frequencies,
    ));

    // Relative phase stability, independent of the radial's value.
    let lock_score = phase_lock_score(var_30, ref_30, sample_rate);

    // Circular variance of recent radials (lower = more stable)
    let radial_var = circular_variance(radial_history);

    // Format clipping ratio, showing measurement floor if zero
    let clipping_ratio_raw = clipping_ratio.unwrap_or(0.0).clamp(0.0, 1.0);
    let clipping_ratio_display = if clipping_ratio_raw == 0.0 {
        // If no clipped sample is observed in this output window,
        // report the measurement floor instead of a hard zero.
        let resolution = 1.0 / (window_iq_count.max(1) as f64);
        format!("<{:.2e}", resolution)
    } else {
        format_scientific(clipping_ratio_raw, 2)
    };

    SignalQualityMetrics {
        clipping_ratio: clipping_ratio_display,
        snr_30hz_db: round_decimals(snr_30_db, 2),
        snr_9960hz_db: round_decimals(snr_9960_db, 2),
        lock_quality: format_scientific(lock_score, 2),
        radial_variance: format_scientific(radial_var, 2),
        level_dbfs: None,
        noise_floor_dbfs: None,
    }
}

/// Compute the quality metrics of an ILS localizer window.
///
/// - `audio`: AM envelope (I/Q sources) or demodulated audio (WAV files)
/// - `env_90`, `env_150`: envelopes of the two tones over the same window
/// - `clipping_ratio`: I/Q sources only. The level and the modulation depths
///   refer to the carrier, which demodulated audio no longer has: they are
///   given only along with it.
pub fn compute_ils_quality(
    audio: &[f64],
    env_90: &[f64],
    env_150: &[f64],
    sample_rate: f64,
    clipping_ratio: Option<f64>,
) -> IlsSignalQuality {
    // Between the tones, clear of the multiples of 30 Hz where their
    // intermodulation products fall.
    const NOISE: [(f64, f64); 4] = [(65.0, 80.0), (100.0, 115.0), (125.0, 140.0), (160.0, 175.0)];
    let mean = |x: &[f64]| x.iter().sum::<f64>() / x.len().max(1) as f64;
    let carrier = mean(audio);
    let power = mean(&audio.iter().map(|x| x * x).collect::<Vec<_>>());
    let has_carrier = clipping_ratio.is_some() && carrier > 0.0;
    IlsSignalQuality {
        clipping_ratio,
        level_dbfs: has_carrier.then(|| round_decimals(10.0 * power.log10(), 2)),
        snr_90hz_db: round_decimals(band_snr_db(audio, sample_rate, (85.0, 95.0), &NOISE), 2),
        snr_150hz_db: round_decimals(band_snr_db(audio, sample_rate, (145.0, 155.0), &NOISE), 2),
        modulation_sum_pct: has_carrier
            .then(|| round_decimals((mean(env_90) + mean(env_150)) / carrier * 100.0, 2)),
        ddm_std: ddm_std(env_90, env_150, sample_rate, has_carrier.then_some(carrier))
            .map(|std| round_decimals(std, 4)),
    }
}

/// Standard deviation of the DDM over 0.2 s pieces of a window: noise,
/// multipath and movement together. Without a carrier, for a nominal localizer.
fn ddm_std(env_90: &[f64], env_150: &[f64], sample_rate: f64, carrier: Option<f64>) -> Option<f64> {
    let piece = (sample_rate / 5.0).round().max(1.0) as usize;
    let ddms: Vec<f64> = env_90
        .chunks_exact(piece)
        .zip(env_150.chunks_exact(piece))
        .map(|(a, b)| (a.iter().sum::<f64>(), b.iter().sum::<f64>()))
        .filter(|(a, b)| a + b > 0.0)
        .map(|(a, b)| {
            let carrier =
                carrier.map_or((a + b) / ILS_NOMINAL_MODULATION_SUM, |c| c * piece as f64);
            (a - b) / carrier
        })
        .collect();
    if ddms.len() < 2 {
        return None;
    }
    let mean = ddms.iter().sum::<f64>() / ddms.len() as f64;
    let variance = ddms.iter().map(|d| (d - mean).powi(2)).sum::<f64>() / ddms.len() as f64;
    Some(variance.sqrt()).filter(|std| std.is_finite())
}

/// Level and noise floor of a VOR's channel, from its baseband.
///
/// The level is the mean power of the filtered channel. The noise density is
/// measured 11.5 to 15 kHz either side of the carrier (beyond the VOR's
/// sidebands, before the channel filter's slope) and scaled to the ±11 kHz
/// that a VOR occupies. Both in dBFS: `10 log10(I² + Q²)`, full scale at 1.0.
#[derive(Default)]
pub struct ChannelMeter {
    planner: Option<FftPlanner<f32>>,
    power: f64,
    samples: usize,
    noise: f64,
    noise_samples: usize,
}

impl ChannelMeter {
    const NOISE_BAND: (f64, f64) = (11_500.0, 15_000.0);
    const VOR_HALF_WIDTH: f64 = 11_000.0;

    /// Add a chunk of the channel's baseband, the VOR at 0 Hz.
    pub fn push(&mut self, baseband: &[Complex<f32>], sample_rate: f64) {
        let n = baseband.len();
        self.power += baseband
            .iter()
            .map(|x| f64::from(x.norm_sqr()))
            .sum::<f64>();
        self.samples += n;
        let (low, high) = Self::NOISE_BAND;
        if n < 256 || sample_rate / 2.0 < high {
            return;
        }
        // Hann window: the carrier must not leak into the noise.
        let mut gain = 0.0;
        let mut buffer: Vec<Complex<f32>> = baseband
            .iter()
            .enumerate()
            .map(|(i, x)| {
                let w = 0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / n as f64).cos();
                gain += w * w;
                x * w as f32
            })
            .collect();
        self.planner
            .get_or_insert_with(FftPlanner::new)
            .plan_fft_forward(n)
            .process(&mut buffer);
        let bin = |f: f64| (f * n as f64 / sample_rate).round() as usize;
        let (a, b) = (bin(low), bin(high));
        let sum: f64 = (a..b)
            .flat_map(|k| [buffer[k], buffer[n - k]])
            .map(|x| f64::from(x.norm_sqr()))
            .sum();
        let per_bin = sum / (2 * (b - a)) as f64 / (n as f64 * gain);
        let bins = 2.0 * Self::VOR_HALF_WIDTH * n as f64 / sample_rate;
        self.noise += per_bin * bins * n as f64;
        self.noise_samples += n;
    }

    /// The level and the noise floor since the last call, in dBFS; `None`
    /// without samples or for a null power.
    pub fn take(&mut self) -> (Option<f64>, Option<f64>) {
        let dbfs = |power: f64, samples: usize| {
            let level = 10.0 * (power / samples as f64).log10();
            level.is_finite().then(|| round_decimals(level, 2))
        };
        let levels = (
            dbfs(self.power, self.samples),
            dbfs(self.noise, self.noise_samples),
        );
        *self = Self {
            planner: self.planner.take(),
            ..Self::default()
        };
        levels
    }
}

// ============================================================================
// Formatting Utilities
// ============================================================================

/// Round a floating-point value to a specified number of decimal places.
pub fn round_decimals(value: f64, decimals: u32) -> f64 {
    let factor = 10_f64.powi(decimals as i32);
    (value * factor).round() / factor
}

/// Format a floating-point number in scientific notation with specified precision.
fn format_scientific(value: f64, decimals: usize) -> String {
    format!("{value:.decimals$e}")
}

// ============================================================================
// Power and Tone Measurement
// ============================================================================

/// Compute the power of a specific frequency tone in a signal.
///
/// Uses a Goertzel-like approach: correlates signal with sin/cos at target frequency,
/// returns the magnitude squared of the complex result.
///
/// # Arguments
///
/// - `signal`: Input samples
/// - `sample_rate`: Sample rate in Hz
/// - `freq`: Target frequency in Hz
fn tone_power(signal: &[f64], sample_rate: f64, freq: f64) -> f64 {
    if signal.len() < 4 || sample_rate <= 0.0 {
        return 0.0;
    }

    let n = signal.len() as f64;
    let mut i_sum = 0.0;
    let mut q_sum = 0.0;
    for (k, &x) in signal.iter().enumerate() {
        let phase = 2.0 * std::f64::consts::PI * freq * k as f64 / sample_rate;
        i_sum += x * phase.cos();
        q_sum += x * phase.sin();
    }

    (i_sum * i_sum + q_sum * q_sum) / (n * n)
}

/// Compute average tone power across multiple frequencies.
fn avg_tone_power(signal: &[f64], sample_rate: f64, freqs: &[f64]) -> f64 {
    if freqs.is_empty() {
        return 0.0;
    }
    let sum: f64 = freqs
        .iter()
        .map(|&f| tone_power(signal, sample_rate, f))
        .sum();
    sum / freqs.len() as f64
}

/// SNR of the 9960 Hz reference subcarrier, from its whole band.
///
/// The subcarrier is frequency-modulated by 30 Hz with a ±480 Hz deviation
/// (index 16): its power is spread over lines 30 Hz apart, the centre one
/// holding about 3 %. Its frequency is 9960 Hz ± 1 % (BIG and OCK: about
/// 9970 Hz). A single bin at 9960 Hz against fixed probes therefore read the
/// luck of the line grid (−20 dB on clean BIG/OCK signals). Here: the power
/// in 9360–10560 Hz (deviation, tolerance, a few more lines), less the noise
/// expected there, against that noise, its density measured in 6000–8500 Hz
/// and 11500–14000 Hz (above voice and ident, below the 20 kHz audio filter).
///
/// The result is always finite. The existing −30 dB floor also represents an
/// unavailable estimate (short/unsupported input, zero noise power, or invalid
/// numeric data), keeping the public numeric JSON field round-trippable.
fn subcarrier_snr_db(audio: &[f64], sample_rate: f64) -> f64 {
    const NOISE: [(f64, f64); 2] = [(6000.0, 8500.0), (11500.0, 14000.0)];
    band_snr_db(audio, sample_rate, (9360.0, 10560.0), &NOISE)
}

/// SNR of a band: its power, less the noise expected there, against that
/// noise, whose density is measured in the `noise` bands (in rising order).
/// Finite, −30 dB at least and when unavailable.
fn band_snr_db(
    audio: &[f64],
    sample_rate: f64,
    signal: (f64, f64),
    noise_bands: &[(f64, f64)],
) -> f64 {
    const FLOOR_DB: f64 = -30.0;
    let n = audio.len();
    let highest = noise_bands.last().map_or(0.0, |band| band.1);
    if n < 1024 || !sample_rate.is_finite() || sample_rate / 2.0 < highest {
        return FLOOR_DB;
    }
    let mean = audio.iter().sum::<f64>() / n as f64;
    if !mean.is_finite() {
        return FLOOR_DB;
    }
    let mut buffer: Vec<rustfft::num_complex::Complex<f64>> = audio
        .iter()
        .enumerate()
        .map(|(i, &x)| {
            // Hann window: the strong 30 Hz and ident lines leak less.
            let w = 0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / (n - 1) as f64).cos();
            rustfft::num_complex::Complex::new((x - mean) * w, 0.0)
        })
        .collect();
    rustfft::FftPlanner::new()
        .plan_fft_forward(n)
        .process(&mut buffer);
    let bin = |f: f64| (f * n as f64 / sample_rate).round() as usize;
    let power = |(lo, hi): (f64, f64)| -> (f64, usize) {
        let (a, b) = (bin(lo), bin(hi));
        (buffer[a..b].iter().map(|z| z.norm_sqr()).sum(), b - a)
    };
    let (noise, noise_bins) = noise_bands
        .iter()
        .map(|&band| power(band))
        .fold((0.0, 0), |(p, k), (q, m)| (p + q, k + m));
    let (signal, signal_bins) = power(signal);
    let expected_noise = noise / noise_bins.max(1) as f64 * signal_bins as f64;
    if expected_noise <= 0.0 || !expected_noise.is_finite() || !signal.is_finite() {
        return FLOOR_DB;
    }
    let snr =
        10.0 * ((signal - expected_noise).max(expected_noise * 1e-3) / expected_noise).log10();
    if snr.is_finite() {
        snr.max(FLOOR_DB)
    } else {
        FLOOR_DB
    }
}

/// Compute tone SNR in dB against noise at other frequencies.
fn tone_snr_db(signal: &[f64], sample_rate: f64, tone_freq: f64, noise_freqs: &[f64]) -> f64 {
    let p_sig = tone_power(signal, sample_rate, tone_freq).max(1e-12);
    let p_noise = avg_tone_power(signal, sample_rate, noise_freqs).max(1e-12);
    10.0 * (p_sig / p_noise).log10()
}

// ============================================================================
// Signal Quality Indicators
// ============================================================================

/// Compute phase lock quality between variable and reference 30 Hz signals.
///
/// Measure relative phase coherence across 0.2-second (six-cycle) subwindows.
///
/// The old absolute dot product returned |cos(radial)|, rating perfect 90/270
/// degree signals as unlocked. Here unit relative-phase phasors are averaged,
/// weighted by each channel's fraction of power at 30 Hz so noise and silence
/// cannot obtain a high score merely by having an accidentally stable phase.
/// This is a quality indicator, not a calibrated navigation-validity flag.
fn phase_lock_score(var_30: &[f64], ref_30: &[f64], sample_rate: f64) -> f64 {
    if !sample_rate.is_finite() || sample_rate < 60.0 {
        return 0.0;
    }
    let n = var_30.len().min(ref_30.len());
    let window = (sample_rate / 5.0).round() as usize;
    if n / window < 2 {
        return 0.0;
    }

    let mut sum = num_complex::Complex::new(0.0, 0.0);
    let mut count = 0;
    for (v, r) in var_30[..n]
        .chunks_exact(window)
        .zip(ref_30[..n].chunks_exact(window))
    {
        let (vp, vq) = phase_and_purity(v, sample_rate);
        let (rp, rq) = phase_and_purity(r, sample_rate);
        let relative = vp * rp.conj();
        if relative.norm() > 0.0 {
            sum += relative / relative.norm() * (vq * rq).sqrt();
        }
        count += 1;
    }
    (sum.norm() / count as f64).clamp(0.0, 1.0)
}

fn phase_and_purity(signal: &[f64], sample_rate: f64) -> (num_complex::Complex<f64>, f64) {
    let mean = signal.iter().sum::<f64>() / signal.len() as f64;
    let mut phasor = num_complex::Complex::new(0.0, 0.0);
    let mut power = 0.0;
    for (i, &x) in signal.iter().enumerate() {
        let x = x - mean;
        phasor += num_complex::Complex::from_polar(
            x,
            -2.0 * std::f64::consts::PI * 30.0 * i as f64 / sample_rate,
        );
        power += x * x;
    }
    let purity = if power > 0.0 {
        (2.0 * phasor.norm_sqr() / (signal.len() as f64 * power)).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (phasor, purity)
}

/// Compute circular variance of a set of bearings/radials.
///
/// Converts degrees to unit vectors on the unit circle, measures the
/// spread of the resulting distribution. Returns 0.0 for perfect alignment,
/// 1.0 for completely uniform distribution.
fn circular_variance(radials_deg: &[f64]) -> f64 {
    if radials_deg.len() < 2 {
        return 1.0;
    }
    let mut c = 0.0;
    let mut s = 0.0;
    for &deg in radials_deg {
        let r = deg.to_radians();
        c += r.cos();
        s += r.sin();
    }
    let n = radials_deg.len() as f64;
    let r = (c * c + s * s).sqrt() / n;
    (1.0 - r).clamp(0.0, 1.0)
}

// ============================================================================
// Morse Decoding Utilities
// ============================================================================

/// Estimate the repeat interval of Morse identification sequence.
///
/// Examines inter-hit intervals and attempts to identify the underlying
/// Morse cycle time, accounting for potential overlapping cycles.
///
/// # Algorithm
///
/// 1. Compute all intervals between consecutive hits (≥ 7 seconds)
/// 2. Try "folding" intervals by dividing by 1-5 (for harmonic relationships)
/// 3. Keep candidates in the normal VOR ident range (6-14 seconds)
/// 4. If folding produces good candidates, use median
/// 5. Otherwise, use median of raw deltas
pub fn estimate_repeat_interval_seconds(hits: &[f64]) -> Option<f64> {
    if hits.len() < 2 {
        return None;
    }
    let mut deltas: Vec<f64> = hits
        .windows(2)
        .map(|w| w[1] - w[0])
        .filter(|d| *d >= 7.0)
        .collect();
    if deltas.is_empty() {
        return None;
    }

    let mut folded_candidates = Vec::new();
    for d in &deltas {
        for n in 1..=5 {
            let candidate = *d / n as f64;
            if (6.0..=14.0).contains(&candidate) {
                folded_candidates.push(candidate);
            }
        }
    }

    if !folded_candidates.is_empty() {
        folded_candidates.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        return Some(folded_candidates[folded_candidates.len() / 2]);
    }

    deltas.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    Some(deltas[deltas.len() / 2])
}

#[cfg(test)]
mod tests {
    use super::*;

    /// White noise in ±1, the same at each run
    fn noise() -> impl FnMut() -> f64 {
        let mut seed = 1_u32;
        move || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            f64::from(seed >> 8) / f64::from(1 << 23) - 1.0
        }
    }

    #[test]
    fn channel_meter_separates_the_carrier_from_the_noise() {
        const RATE: f64 = 50_000.0;
        let mut random = noise();
        // Carrier at -20 dBFS, 20 Hz off; noise of power 2/3·1e-6 over 50 kHz
        let baseband: Vec<Complex<f32>> = (0..150_000)
            .map(|i| {
                let phase = 2.0 * std::f64::consts::PI * 20.0 * i as f64 / RATE;
                let x = Complex::from_polar(0.1, phase) + Complex::new(random(), random()) * 1e-3;
                Complex::new(x.re as f32, x.im as f32)
            })
            .collect();
        let mut meter = ChannelMeter::default();
        for chunk in baseband.chunks(7282) {
            meter.push(chunk, RATE);
        }
        let (level, floor) = meter.take();
        assert!((level.unwrap() + 20.0).abs() < 0.1, "{level:?}");
        let expected = 10.0 * (2.0 / 3.0 * 1e-6 * 22_000.0 / RATE).log10();
        assert!(
            (floor.unwrap() - expected).abs() < 0.5,
            "{floor:?} {expected}"
        );
        assert_eq!(meter.take(), (None, None));
    }

    #[test]
    fn ils_quality_measures_tones_and_modulation() {
        const RATE: f64 = 9_000.0;
        let mut random = noise();
        let tone = |f: f64, i: usize| (2.0 * std::f64::consts::PI * f * i as f64 / RATE).cos();
        let n = 27_000;
        let audio: Vec<f64> = (0..n)
            .map(|i| 0.1 * (1.0 + 0.25 * tone(90.0, i) + 0.15 * tone(150.0, i) + 0.1 * random()))
            .collect();
        let (env_90, env_150) = (vec![0.025; n], vec![0.015; n]);
        let quality = compute_ils_quality(&audio, &env_90, &env_150, RATE, Some(0.0));
        assert_eq!(quality.modulation_sum_pct.map(f64::round), Some(40.0));
        assert!((quality.level_dbfs.unwrap() + 20.0).abs() < 0.5);
        assert_eq!(quality.ddm_std, Some(0.0));
        let difference = quality.snr_90hz_db - quality.snr_150hz_db;
        let expected = 20.0 * (0.25_f64 / 0.15).log10();
        assert!((difference - expected).abs() < 0.5, "{quality:?}");
        assert!(quality.is_valid());

        // Demodulated audio has lost its carrier: no level, no depth
        let wav = compute_ils_quality(&audio, &env_90, &env_150, RATE, None);
        assert_eq!((wav.level_dbfs, wav.modulation_sum_pct), (None, None));
        assert!(wav.is_valid());

        // Noise alone, even with plausible envelopes
        let audio: Vec<f64> = (0..n).map(|_| 0.1 + 0.05 * random()).collect();
        assert!(!compute_ils_quality(&audio, &env_90, &env_150, RATE, Some(0.0)).is_valid());
        assert!(!compute_ils_quality(&[], &[], &[], RATE, None).is_valid());
    }
}
