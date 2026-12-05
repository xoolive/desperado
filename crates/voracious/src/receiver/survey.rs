//! Which VORs a capture holds: a look at its first seconds.
//!
//! A VOR channel (108.00–117.95 MHz, every 50 kHz) is taken as present when
//! its carrier stands above the noise and the 9960 Hz subcarrier shows on
//! both sides of it, as AM sidebands. ILS localizers share the band's odd
//! tenths but carry 90/150 Hz tones, no 9960 Hz: they are left out, and so
//! is an RTL-SDR's DC spike, a line without sidebands.

use std::io;
use std::path::Path;

use num_complex::Complex;
use rustfft::FftPlanner;

use super::channels::covers;
use crate::sources::iq::input::IqInput;
use desperado::IqFormat;

/// A VOR found in a capture.
#[derive(Debug, Clone, PartialEq)]
pub struct FoundVor {
    pub frequency_mhz: f64,
    /// The carrier above the noise floor, dB.
    pub carrier_db: f64,
    /// The 9960 Hz sidebands above the noise floor (the weaker side), dB.
    pub subcarrier_db: f64,
}

/// Seconds of signal per look: averaged, the noise floor is steady.
const SURVEY_SECONDS: f64 = 2.0;
/// Looks at most, one after the other: a VOR heard in any is kept (TOU,
/// from a cable car: noise for the first 11 s).
const LOOKS: usize = 15;
/// Spectral resolution, Hz: lines 1 kHz apart are told apart.
const RESOLUTION: f64 = 500.0;
/// A carrier: this far above the noise floor.
const CARRIER_DB: f64 = 15.0;
/// Its 9960 Hz sidebands, each side, averaged over their ±600 Hz: this far
/// (OCK, decoded with a 0.94 lock: 3 dB; no sidebands: within 0.2 dB).
const SUBCARRIER_DB: f64 = 2.5;
/// Where to look for a carrier around its nominal frequency: tuning errors
/// (an RTL-SDR's 50 ppm is 6 kHz at 116 MHz) and the station's tolerance.
const CARRIER_SEARCH: f64 = 6_000.0;

/// The VOR channels within `sample_rate` around `center_mhz`.
pub fn vor_channels(sample_rate: u32, center_mhz: f64) -> Vec<f64> {
    (0..200)
        .map(|k| (108_000.0 + 50.0 * k as f64) / 1_000.0)
        .filter(|&f| covers(sample_rate, center_mhz * 1e6, f * 1e6))
        .collect()
}

/// The VORs heard in the first seconds of a recording, strongest first.
pub fn find_vors(
    path: &Path,
    sample_rate: u32,
    center_mhz: f64,
    format: IqFormat,
) -> io::Result<Vec<FoundVor>> {
    let size = (sample_rate as f64 / RESOLUTION).round().max(64.0) as usize;
    let input = IqInput::open(
        path,
        (center_mhz * 1e6).round() as u32,
        sample_rate,
        size * 16,
        format,
    )?;
    let fft = FftPlanner::<f32>::new().plan_fft_forward(size);
    let window: Vec<f32> = (0..size)
        .map(|n| 0.5 - 0.5 * (std::f32::consts::TAU * n as f32 / size as f32).cos())
        .collect();
    let bin_hz = sample_rate as f64 / size as f64;
    let wanted = (SURVEY_SECONDS * sample_rate as f64 / size as f64).ceil() as usize;
    let channels = vor_channels(sample_rate, center_mhz);
    let mut found: Vec<FoundVor> = Vec::new();
    let mut power = vec![0.0f64; size];
    let mut frames = 0usize;
    let mut looks = 0usize;
    let mut pending: Vec<Complex<f32>> = Vec::new();
    for chunk in input {
        let chunk = chunk?;
        pending.extend(chunk);
        while pending.len() >= size {
            let mut frame: Vec<Complex<f32>> = pending
                .drain(..size)
                .zip(&window)
                .map(|(x, w)| x * w)
                .collect();
            fft.process(&mut frame);
            for (p, x) in power.iter_mut().zip(&frame) {
                *p += x.norm_sqr() as f64;
            }
            frames += 1;
            if frames == wanted {
                look(&power, frames, bin_hz, center_mhz, &channels, &mut found);
                power.iter_mut().for_each(|p| *p = 0.0);
                frames = 0;
                looks += 1;
            }
        }
        if looks >= LOOKS {
            break;
        }
    }
    if looks == 0 && frames > 0 {
        look(&power, frames, bin_hz, center_mhz, &channels, &mut found);
    }
    found.sort_by(|a, b| b.carrier_db.total_cmp(&a.carrier_db));
    Ok(found)
}

/// One look: the channels whose carrier and sidebands stand out, merged
/// into `found` (best values kept).
fn look(
    power: &[f64],
    frames: usize,
    bin_hz: f64,
    center_mhz: f64,
    channels: &[f64],
    found: &mut Vec<FoundVor>,
) {
    let size = power.len();
    let mean: Vec<f64> = power.iter().map(|p| p / frames as f64).collect();
    let db: Vec<f64> = mean.iter().map(|p| 10.0 * p.max(1e-30).log10()).collect();
    let mut sorted = db.clone();
    sorted.sort_by(f64::total_cmp);
    let floor = sorted[sorted.len() / 2];
    // Bin of a frequency offset from the centre (FFT order: 0, +, −).
    let bin = |offset: f64| (offset / bin_hz).round().rem_euclid(size as f64) as usize;
    let peak = |offset: f64| {
        let span = (CARRIER_SEARCH / bin_hz).ceil() as i64;
        (-span..=span)
            .map(|k| db[bin(offset + k as f64 * bin_hz)])
            .fold(f64::NEG_INFINITY, f64::max)
    };
    // The subcarrier's FM spread, ±480 Hz around 9960 Hz: its mean power.
    let band = |offset: f64| {
        let span = (600.0 / bin_hz).ceil() as i64;
        let total: f64 = (-span..=span)
            .map(|k| mean[bin(offset + k as f64 * bin_hz)])
            .sum();
        10.0 * (total / (2 * span + 1) as f64).max(1e-30).log10()
    };
    for &frequency_mhz in channels {
        let offset = (frequency_mhz - center_mhz) * 1e6;
        let carrier_db = peak(offset) - floor;
        let subcarrier_db = band(offset - 9_960.0).min(band(offset + 9_960.0)) - floor;
        if carrier_db < CARRIER_DB || subcarrier_db < SUBCARRIER_DB {
            continue;
        }
        match found.iter_mut().find(|f| f.frequency_mhz == frequency_mhz) {
            Some(known) => {
                known.carrier_db = known.carrier_db.max(carrier_db);
                known.subcarrier_db = known.subcarrier_db.max(subcarrier_db);
            }
            None => found.push(FoundVor {
                frequency_mhz,
                carrier_db,
                subcarrier_db,
            }),
        }
    }
}
