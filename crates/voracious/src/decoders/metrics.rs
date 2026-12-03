//! Signal quality metrics and analysis for VOR signals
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
//!
//! # Algorithm Notes
//!
//! - **Tone Power Measurement:** Uses I/Q correlation at specific frequencies via Goertzel-like algorithm
//! - **Phase Lock:** Circular coherence across subwindows, weighted by 30 Hz purity
//! - **Circular Variance:** Converts degree-based radials to unit vectors, measures spread
//! - **Clipping Detection:** Tracks when |I| ≥ 0.98 or |Q| ≥ 0.98 during sample collection

use super::vor::SignalQualityMetrics;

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
    const FLOOR_DB: f64 = -30.0;
    const SIGNAL: (f64, f64) = (9360.0, 10560.0);
    const NOISE: [(f64, f64); 2] = [(6000.0, 8500.0), (11500.0, 14000.0)];
    let n = audio.len();
    if n < 1024 || !sample_rate.is_finite() || sample_rate / 2.0 < NOISE[1].1 {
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
    let (noise, noise_bins) = NOISE
        .iter()
        .map(|&band| power(band))
        .fold((0.0, 0), |(p, k), (q, m)| (p + q, k + m));
    let (signal, signal_bins) = power(SIGNAL);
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
