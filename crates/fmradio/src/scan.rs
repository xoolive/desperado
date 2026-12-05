//! Finding the stations of a band: on an averaged power spectrum, the
//! channels of the band's grid well above the noise floor, strongest
//! first, one per 200 kHz (an FM station's width).

/// The FM band to scan, which depends on the country.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FmBand {
    pub low_hz: f64,
    pub high_hz: f64,
    /// The channel grid: 100 kHz (Europe), 200 kHz (Americas), 50 kHz (Italy).
    pub step_hz: f64,
}

impl FmBand {
    /// Most of the world: 87.5–108 MHz, 100 kHz.
    pub const WORLD: Self = Self {
        low_hz: 87.5e6,
        high_hz: 108.0e6,
        step_hz: 100e3,
    };
    /// The Americas and South Korea: 87.9–107.9 MHz, odd tenths.
    pub const AMERICAS: Self = Self {
        low_hz: 87.9e6,
        high_hz: 107.9e6,
        step_hz: 200e3,
    };
    /// Japan: 76–95 MHz (the wide band since 2014), 100 kHz.
    pub const JAPAN: Self = Self {
        low_hz: 76.0e6,
        high_hz: 95.0e6,
        step_hz: 100e3,
    };

    /// The band of a country (ISO 3166 code).
    pub fn for_region(region: &str) -> Self {
        match region.to_ascii_uppercase().as_str() {
            "JP" => Self::JAPAN,
            "US" | "CA" | "MX" | "KR" | "BR" | "AR" | "CL" | "CO" | "PE" | "VE" | "EC" | "BO"
            | "PY" | "UY" | "PR" | "GT" | "HN" | "SV" | "NI" | "CR" | "PA" | "DO" | "CU" | "JM"
            | "TT" | "BS" | "HT" | "PH" | "TW" => Self::AMERICAS,
            _ => Self::WORLD,
        }
    }

    /// The channels, lowest first.
    pub fn channels(&self) -> impl Iterator<Item = f64> + '_ {
        let n = ((self.high_hz - self.low_hz) / self.step_hz).round() as usize;
        (0..=n).map(move |k| self.low_hz + k as f64 * self.step_hz)
    }
}

/// A station seen on the spectrum.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Candidate {
    pub frequency_hz: f64,
    /// Its power over the noise floor, dB.
    pub snr_db: f32,
}

/// Half the width measured around a channel: most of a station's power.
const HALF_WIDTH_HZ: f64 = 80e3;
/// Above the floor by this much: a station.
const THRESHOLD_DB: f32 = 10.0;

/// The stations of `band` on a power spectrum (dB, from centre − rate/2 to
/// centre + rate/2), within `usable` of the band received (the edges roll
/// off), strongest first.
pub fn find_stations(
    power_db: &[f32],
    center_hz: f64,
    sample_rate: u32,
    band: &FmBand,
    usable: f64,
) -> Vec<Candidate> {
    let n = power_db.len();
    if n < 16 {
        return Vec::new();
    }
    let bin_hz = sample_rate as f64 / n as f64;
    let low = center_hz - sample_rate as f64 / 2.0;
    let bin = |hz: f64| ((hz - low) / bin_hz).floor() as isize;
    let half_span = sample_rate as f64 * usable / 2.0;
    let (first, last) = (
        bin(center_hz - half_span).max(0) as usize,
        bin(center_hz + half_span).min(n as isize - 1) as usize,
    );
    // The floor: a low percentile of the usable bins (stations are peaks).
    let mut sorted: Vec<f32> = power_db[first..=last].to_vec();
    sorted.sort_by(f32::total_cmp);
    let floor = sorted[sorted.len() / 4];

    let channel_db = |hz: f64| -> Option<f32> {
        let (a, b) = (bin(hz - HALF_WIDTH_HZ), bin(hz + HALF_WIDTH_HZ));
        if a < first as isize || b > last as isize {
            return None;
        }
        let mean = power_db[a as usize..=b as usize]
            .iter()
            .map(|db| 10f32.powf(db / 10.0))
            .sum::<f32>()
            / (b - a + 1) as f32;
        Some(10.0 * mean.log10() - floor)
    };

    let mut candidates: Vec<Candidate> = band
        .channels()
        .filter_map(|hz| {
            let snr = channel_db(hz)?;
            (snr >= THRESHOLD_DB).then_some(Candidate {
                frequency_hz: hz,
                snr_db: snr,
            })
        })
        .collect();
    candidates.sort_by(|a, b| b.snr_db.total_cmp(&a.snr_db));

    let mut stations: Vec<Candidate> = Vec::new();
    for c in candidates {
        // Within 150 kHz: the same station seen from the next channel. A
        // strong station's sidebands reach further: a neighbour within
        // 250 kHz must not be far weaker.
        let shadowed = stations.iter().any(|s| {
            let distance = (s.frequency_hz - c.frequency_hz).abs();
            distance < 150e3 || (distance < 250e3 && c.snr_db < s.snr_db - 20.0)
        });
        if !shadowed {
            stations.push(c);
        }
    }
    stations
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A flat floor at −80 dB with stations as 150 kHz wide plateaus.
    fn spectrum(rate: u32, n: usize, center: f64, stations: &[(f64, f32)]) -> Vec<f32> {
        let bin = rate as f64 / n as f64;
        (0..n)
            .map(|k| {
                let f = center - rate as f64 / 2.0 + (k as f64 + 0.5) * bin;
                stations
                    .iter()
                    .filter(|(hz, _)| (f - hz).abs() < 75e3)
                    .map(|&(_, db)| db)
                    .fold(-80.0, f32::max)
            })
            .collect()
    }

    #[test]
    fn finds_the_stations_of_the_grid() {
        let center = 100.0e6;
        let power = spectrum(
            2_400_000,
            1024,
            center,
            &[(99.5e6, -40.0), (100.3e6, -60.0), (100.5e6, -45.0)],
        );
        let found = find_stations(&power, center, 2_400_000, &FmBand::WORLD, 0.8);
        let freqs: Vec<f64> = found.iter().map(|c| c.frequency_hz).collect();
        assert_eq!(freqs, vec![99.5e6, 100.5e6, 100.3e6]);
    }

    #[test]
    fn regions() {
        assert_eq!(FmBand::for_region("jp"), FmBand::JAPAN);
        assert_eq!(FmBand::for_region("US"), FmBand::AMERICAS);
        assert_eq!(FmBand::for_region("NL"), FmBand::WORLD);
        assert_eq!(FmBand::AMERICAS.channels().count(), 101);
    }
}
