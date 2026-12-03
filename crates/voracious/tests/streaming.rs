//! Synthetic regression tests for the VOR RF/audio front end and lock metric.
//! Subcarrier Hilbert transforms remain block-based: only the RF/audio front end
//! is asserted chunk-invariant here, not the complete radial estimator.
use num_complex::Complex;
use std::f64::consts::TAU;
use voracious::decoders::{VorDemodulator, compute_signal_quality, decode_morse_ident};

fn carrier(rate: u32, len: usize, offset: f64, tone: f64) -> Vec<Complex<f32>> {
    (0..len)
        .map(|i| {
            let t = i as f64 / rate as f64;
            let amplitude = 0.5 * (1.0 + 0.3 * (TAU * tone * t).cos());
            Complex::from_polar(amplitude as f32, (TAU * offset * t) as f32)
        })
        .collect()
}

#[test]
fn rf_audio_is_invariant_to_irregular_chunks() {
    for rate in [384_000, 1_800_000] {
        let input = carrier(rate, 40_003, -99_587.25, 1020.0);
        let mut whole = VorDemodulator::new(rate);
        let expected = whole.demodulate(&input, -99_587.25).2;
        let mut streaming = VorDemodulator::new(rate);
        let mut actual = Vec::new();
        let sizes = [1, 7, 37, 4093, 5, 8001, 19];
        let mut start = 0;
        let mut index = 0;
        while start < input.len() {
            // Empty calls must not consume mixer/decimation state.
            assert!(streaming.demodulate(&[], -99_587.25).2.is_empty());
            let end = (start + sizes[index % sizes.len()]).min(input.len());
            actual.extend(streaming.demodulate(&input[start..end], -99_587.25).2);
            start = end;
            index += 1;
        }
        assert_eq!(actual.len(), expected.len(), "rate={rate}");
        for (a, b) in actual.iter().zip(&expected) {
            assert_eq!(a.to_bits(), b.to_bits(), "rate={rate}");
        }
    }
}

fn tone_amplitude(signal: &[f64], rate: f64, frequency: f64) -> f64 {
    signal
        .iter()
        .enumerate()
        .map(|(i, &x)| Complex::from_polar(x, -TAU * frequency * i as f64 / rate))
        .sum::<Complex<f64>>()
        .norm()
        * 2.0
        / signal.len() as f64
}

#[test]
fn native_384k_preserves_ident_and_rejects_neighbour_before_am() {
    let rate = 384_000;
    let mut desired = carrier(rate, rate as usize, -100_000.0, 1020.0);
    let neighbour = carrier(rate, rate as usize, 100_000.0, 2000.0);
    for (x, y) in desired.iter_mut().zip(neighbour) {
        *x += y * 5.0;
    }
    let mut decoder = VorDemodulator::new(rate);
    assert_eq!(decoder.audio_rate(), 48_000.0);
    let audio = decoder.demodulate(&desired, -100_000.0).2;
    let steady = &audio[4800..];
    let ident = tone_amplitude(steady, decoder.audio_rate(), 1020.0);
    let interference = tone_amplitude(steady, decoder.audio_rate(), 2000.0);
    assert!(ident > 0.10, "ident attenuated: {ident}");
    assert!(
        interference < ident * 0.01,
        "neighbour leakage: {interference}/{ident}"
    );
}

#[test]
fn sparse_morse_idents_survive_noise_and_dropouts() {
    let rate = 48_000.0;
    for (name, letters) in [
        ("OCK", ["---", "-.-.", "-.-"]),
        ("BIG", ["-...", "..", "--."]),
        ("KLO", ["-.-", ".-..", "---"]),
    ] {
        let mut keyed = vec![false; (rate * 2.0) as usize];
        let dot = (rate * 0.125) as usize;
        for letter in letters {
            for symbol in letter.chars() {
                keyed.extend(vec![true; dot * if symbol == '-' { 3 } else { 1 }]);
                keyed.extend(vec![false; dot]);
            }
            keyed.extend(vec![false; 2 * dot]);
        }
        keyed.resize((rate * 25.0) as usize, false);
        let mut rng = 42_u32;
        let audio: Vec<_> = keyed
            .iter()
            .enumerate()
            .map(|(i, &on)| {
                rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
                let noise = (rng as f64 / u32::MAX as f64 - 0.5) * 0.01;
                // A short dropout in each pulse must not split a Morse element.
                let on = on && i % dot > 100;
                (if on { 0.3 } else { 0.0 }) * (TAU * 1020.0 * i as f64 / rate).cos() + noise
            })
            .collect();
        assert_eq!(decode_morse_ident(&audio, rate).0.as_deref(), Some(name));
    }
}

#[test]
fn morse_rejects_noise_and_continuous_tone() {
    let rate = 48_000.0;
    let mut state = 987654_u32;
    let noise: Vec<_> = (0..(rate * 15.0) as usize)
        .map(|_| {
            state = state.wrapping_mul(1664525).wrapping_add(1013904223);
            state as f64 / u32::MAX as f64 - 0.5
        })
        .collect();
    let tone: Vec<_> = noise
        .iter()
        .enumerate()
        .map(|(i, &n)| (TAU * 1020.0 * i as f64 / rate).cos() + n * 0.01)
        .collect();
    assert!(decode_morse_ident(&noise, rate).0.is_none());
    assert!(decode_morse_ident(&tone, rate).0.is_none());
}

#[test]
fn snr_reports_the_weaker_channel_not_the_quieter_noise_floor() {
    let clean: Vec<_> = (0..3000)
        .map(|i| (TAU * 30.0 * i as f64 / 1000.0).cos())
        .collect();
    let noisy: Vec<_> = (0..3000)
        .map(|i| {
            (TAU * 30.0 * i as f64 / 1000.0).cos() + 2.0 * (TAU * 20.0 * i as f64 / 1000.0).cos()
        })
        .collect();
    let quality = compute_signal_quality(None, &[], &clean, &noisy, 1000.0, 1, &[]);
    // Noise is averaged over six probe frequencies: 10 log10(1 / (4/6)).
    assert!((quality.snr_30hz_db - 1.76).abs() < 0.02);
    let reversed = compute_signal_quality(None, &[], &noisy, &clean, 1000.0, 1, &[]);
    assert_eq!(quality.snr_30hz_db, reversed.snr_30hz_db);
}

fn lock(v: &[f64], r: &[f64]) -> f64 {
    compute_signal_quality(None, &[], v, r, 1000.0, 1, &[])
        .lock_quality
        .parse()
        .unwrap()
}

#[test]
fn lock_quality_does_not_depend_on_radial() {
    let reference: Vec<_> = (0..3000)
        .map(|i| (TAU * 30.0 * i as f64 / 1000.0).cos())
        .collect();
    for radial in (0..360).step_by(15) {
        let variable: Vec<_> = (0..3000)
            .map(|i| {
                0.1 * (TAU * 30.0 * i as f64 / 1000.0 + (radial as f64).to_radians()).cos() + 0.7
            })
            .collect();
        assert!(lock(&variable, &reference) > 0.99, "radial={radial}");
    }
}

#[test]
fn lock_rejects_silence_noise_and_changing_phase() {
    let reference: Vec<_> = (0..3000)
        .map(|i| (TAU * 30.0 * i as f64 / 1000.0).cos())
        .collect();
    let changing: Vec<_> = (0..3000)
        .map(|i| (TAU * 30.0 * i as f64 / 1000.0 + TAU * (i / 200) as f64 / 15.0).cos())
        .collect();
    let mut state = 1234567_u32;
    let noise: Vec<_> = (0..3000)
        .map(|_| {
            state = state.wrapping_mul(1664525).wrapping_add(1013904223);
            state as f64 / u32::MAX as f64 - 0.5
        })
        .collect();
    assert_eq!(lock(&vec![0.0; 3000], &reference), 0.0);
    assert!(lock(&changing, &reference) < 0.01);
    assert!(lock(&noise, &reference) < 0.1);
    assert!(lock(&noise, &noise) < 0.1);
    assert_eq!(lock(&reference[..100], &reference[..100]), 0.0);
}

/// A synthetic VOR audio: 30 Hz AM, a subcarrier at `subcarrier` Hz
/// frequency-modulated by 30 Hz with a ±480 Hz deviation, white noise.
fn vor_audio(subcarrier: f64, rate: f64, seconds: f64) -> Vec<f64> {
    let mut state = 0x9e37_79b9_7f4a_7c15u64;
    (0..(rate * seconds) as usize)
        .map(|i| {
            let t = i as f64 / rate;
            let fm = (TAU * subcarrier * t + 16.0 * (TAU * 30.0 * t).sin()).cos();
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            let noise = state as f64 / u64::MAX as f64 - 0.5;
            0.3 * (TAU * 30.0 * t).cos() + 0.3 * fm + 0.05 * noise
        })
        .collect()
}

/// The 9960 Hz SNR measures the subcarrier's whole band: the same with the
/// subcarrier at 9960 Hz or 10 Hz off (BIG, OCK), where a single bin at
/// 9960 Hz read −20 dB.
#[test]
fn subcarrier_snr_does_not_depend_on_its_exact_frequency() {
    let rate = 48_000.0;
    let snr = |f: f64| {
        let audio = vor_audio(f, rate, 3.0);
        compute_signal_quality(None, &audio, &audio, &audio, rate, 1, &[]).snr_9960hz_db
    };
    let (centred, off) = (snr(9960.0), snr(9970.0));
    assert!(centred > 20.0, "SNR {centred} dB for a clean subcarrier");
    assert!(
        (centred - off).abs() < 1.0,
        "SNR {centred} dB at 9960 Hz, {off} dB at 9970 Hz"
    );
}
