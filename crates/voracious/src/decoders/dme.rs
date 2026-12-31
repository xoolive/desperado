//! DME (Distance Measuring Equipment): the pairs of pulses exchanged by
//! aircraft and ground stations.
//!
//! An aircraft sends pairs of pulses (interrogations); the station answers
//! each of them on a frequency 63 MHz away (replies), and fills the silences
//! with random pairs. Every 30 to 40 s, it sends its Morse ident instead, as
//! pairs at a regular 1350 Hz.
//!
//! The two sides never share both a frequency and a spacing of the pulses:
//!
//! | Channel | Side     | Frequency (MHz)          | Spacing |
//! |---------|----------|--------------------------|---------|
//! | X       | aircraft | 1025 to 1150             | 12 µs   |
//! | X       | ground   | 962 to 1024, 1151 to 1213 | 12 µs   |
//! | Y       | aircraft | 1025 to 1150             | 36 µs   |
//! | Y       | ground   | 1025 to 1150             | 30 µs   |
//!
//! Neither side alone gives a distance: that takes the time from an
//! interrogation to its reply.

use std::f64::consts::TAU;
use std::fmt;
use std::str::FromStr;

use desperado::dsp::DspBlock;
use desperado::dsp::decimator::Decimator;
use num_complex::Complex;
use serde::{Deserialize, Serialize};

use super::metrics::round_decimals;
use super::morse;

/// Who sends the pulses.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum DmeSide {
    /// The station: replies, filling pairs and ident
    Ground,
    /// Aircraft: interrogations
    Aircraft,
}

/// Spacing of the channel's pulses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DmeMode {
    X,
    Y,
}

/// A DME or TACAN channel, from 1X to 126Y.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DmeChannel {
    number: u8,
    mode: DmeMode,
}

impl DmeChannel {
    pub fn new(number: u8, mode: DmeMode) -> Option<Self> {
        (1..=126).contains(&number).then_some(Self { number, mode })
    }

    /// The channel paired with a VOR or a localizer.
    pub fn from_vhf(mhz: f64) -> Option<Self> {
        let steps = mhz * 20.0;
        let twentieths = steps.round();
        if (steps - twentieths).abs() > 0.02 {
            return None;
        }
        // 0.1 MHz per channel, the Y channel 0.05 MHz above the X one
        let (first, base) = match twentieths as i64 {
            2160..=2245 => (17, 2160),
            2246..=2359 => (70, 2246),
            _ => return None,
        };
        let steps = twentieths as i64 - base;
        let mode = [DmeMode::X, DmeMode::Y][(steps % 2) as usize];
        Self::new((first + steps / 2) as u8, mode)
    }

    /// The frequency of the VOR or localizer paired with the channel, in MHz.
    /// Channels 1 to 16 and 60 to 69 have none.
    pub fn vhf_mhz(self) -> Option<f64> {
        let twentieths = match self.number {
            17..=59 => 2160 + 2 * (i32::from(self.number) - 17),
            70..=126 => 2246 + 2 * (i32::from(self.number) - 70),
            _ => return None,
        } + i32::from(self.mode == DmeMode::Y);
        Some(f64::from(twentieths) / 20.0)
    }

    /// The frequency sent by one side, in MHz.
    pub fn frequency_mhz(self, side: DmeSide) -> f64 {
        let interrogation = 1024 + i32::from(self.number);
        let above = (self.number > 63) == (self.mode == DmeMode::X);
        f64::from(match side {
            DmeSide::Aircraft => interrogation,
            DmeSide::Ground if above => interrogation + 63,
            DmeSide::Ground => interrogation - 63,
        })
    }

    /// Time between the two pulses of a pair, in µs.
    pub fn spacing_us(self, side: DmeSide) -> f64 {
        match (self.mode, side) {
            (DmeMode::X, _) => 12.0,
            (DmeMode::Y, DmeSide::Ground) => 30.0,
            (DmeMode::Y, DmeSide::Aircraft) => 36.0,
        }
    }

    /// The side whose frequency is received, `half_band_mhz` around a centre.
    /// They are 63 MHz apart: there is at most one.
    pub fn side_within(self, center_mhz: f64, half_band_mhz: f64) -> Option<DmeSide> {
        [DmeSide::Ground, DmeSide::Aircraft]
            .into_iter()
            .find(|&side| (self.frequency_mhz(side) - center_mhz).abs() < half_band_mhz)
    }
}

impl fmt::Display for DmeChannel {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}{:?}", self.number, self.mode)
    }
}

/// `98Y`, `98X`, or the frequency of the VOR or localizer: `115.15`, `115.15M`.
impl FromStr for DmeChannel {
    type Err = String;

    fn from_str(input: &str) -> Result<Self, String> {
        let text = input.trim().to_ascii_uppercase();
        let channel = if let Some(number) = text.strip_suffix('X') {
            number.parse().ok().and_then(|n| Self::new(n, DmeMode::X))
        } else if let Some(number) = text.strip_suffix('Y') {
            number.parse().ok().and_then(|n| Self::new(n, DmeMode::Y))
        } else {
            text.parse::<f64>()
                .ok()
                .or_else(|| {
                    desperado::parse_si_value::<f64>(input)
                        .ok()
                        .map(|f| f / 1e6)
                })
                .and_then(Self::from_vhf)
        };
        channel.ok_or_else(|| {
            format!(
                "{input}: expected a DME channel (98Y) or the frequency \
                 of its VOR or localizer (115.15M)"
            )
        })
    }
}

/// Reception of a DME over one window. Values that need pairs are absent
/// without any.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DmeSignalQuality {
    /// Fraction of I/Q samples hitting the ADC's ceiling.
    pub clipping_ratio: f64,
    /// Noise between the pulses, in dBFS.
    pub noise_floor_dbfs: f64,
    /// Median power of the pulses, at the peak of their filtered shape (1.6 dB
    /// below the actual one), in dBFS.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub level_dbfs: Option<f64>,
    /// `level_dbfs` above the noise, in dB.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub snr_db: Option<f64>,
    /// Power that 10 % and 90 % of the pairs stay below, in dBFS: close to
    /// each other for a DME station, apart for a TACAN (whose power turns
    /// with the bearing) and for several aircraft.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub level_range_dbfs: Option<[f64; 2]>,
    /// Median time between the two pulses of a pair, in µs.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spacing_us: Option<f64>,
    /// Median distance to `spacing_us`: 0.5 µs for chance pairs.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spacing_spread_us: Option<f64>,
    /// Median distance of the carrier to its nominal frequency, in Hz: that
    /// of the sender, plus that of the receiver.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub frequency_offset_hz: Option<f64>,
}

/// One window of a DME channel, from one side.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DmeFrame {
    /// Unix timestamp (seconds) of the end of the window.
    pub timestamp: f64,
    /// `98Y`
    pub channel: String,
    /// The VOR or localizer paired with the channel, in MHz.
    pub vhf_mhz: Option<f64>,
    /// Frequency received, in MHz.
    pub frequency_mhz: f64,
    /// Who sends these pulses.
    pub side: DmeSide,
    /// A station always sends some 700 at least, and 2700 at most. Beyond
    /// the least, it follows the number of aircraft it answers.
    pub pairs_per_second: f64,
    /// The latest Morse ident read (stations only).
    pub ident: Option<String>,
    /// Whether these pairs are those of a DME, not of the noise.
    pub valid: bool,
    pub signal_quality: DmeSignalQuality,
}

/// Values per second of the ident's envelope, see [`DmeProcessor::push`].
pub const DME_ENVELOPE_RATE: f64 = 100.0;
/// The ident is sent as pairs at this rate, Hz.
pub const DME_IDENT_TONE: f64 = 1350.0;

/// Pulses are 3.5 µs wide at half amplitude: one detection per 4 µs
const DEAD_TIME_US: f64 = 4.0;
/// Length, and cutoff at −6 dB in Hz, of the channel's filter. A wider one
/// lets through interference that beats like pulses.
const FILTER_US: f64 = 8.0;
const FILTER_CUTOFF: f64 = 180_000.0;
/// What it leaves of the distance of a pulse to the centre: it also filters
/// the pulse's spectrum
const FILTER_PULL: f64 = 0.67;
const SPACING_TOLERANCE_US: f64 = 1.0;
/// Both pulses of a pair have the same power, within this many dB
const LEVEL_TOLERANCE: f64 = 3.0;
/// A pair weaker than another by this many dB, and later by less than this
/// many µs, is its echo
const ECHO_LEVEL: f64 = 6.0;
const ECHO_US: f64 = 50.0;
/// Detection threshold above the median of the noise, dB
const THRESHOLD: f64 = 10.0;
/// The ident's tone is measured over twice this, seconds
const HALF_TONE: f64 = 0.03;
/// Stations send their ident every 40 s at most: seconds kept to read it
const IDENT_WINDOW: f64 = 45.0;

#[derive(Clone, Copy)]
struct Pulse {
    /// Samples since the start, at the rate of the channel
    position: f64,
    power: f32,
    offset_hz: f64,
    /// Already in a pair
    taken: bool,
}

struct Pair {
    /// Seconds since the start
    time: f64,
    spacing: f64,
    level: f64,
    offset_hz: f64,
}

fn db(power: f64) -> f64 {
    10.0 * power.max(1e-20).log10()
}

/// The value that a fraction `q` of these stay below.
fn quantile(values: impl Iterator<Item = f64>, q: f64) -> Option<f64> {
    let mut values: Vec<f64> = values.collect();
    let index = (q * values.len().checked_sub(1)? as f64).round() as usize;
    Some(*values.select_nth_unstable_by(index, f64::total_cmp).1)
}

/// Finds the pairs of one side of a channel, and measures them window by
/// window.
pub struct DmeProcessor {
    channel: DmeChannel,
    side: DmeSide,
    input_rate: f64,
    window_seconds: f64,
    ident_window: usize,
    oscillator: Complex<f64>,
    decimator: Decimator,
    /// Sample rate of the channel, Hz
    rate: f64,
    /// The last two samples of the previous chunk
    tail: Vec<Complex<f32>>,
    /// Samples of the channel read, the tail excluded
    position: usize,
    /// Pulses whose pair may not have been received entirely
    pulses: Vec<Pulse>,
    pairs: Vec<Pair>,
    /// Time and level of the last pair that is not an echo
    strongest: (f64, f64),
    /// Pairs still needed to measure the tone: their times
    times: Vec<f64>,
    /// Values of the envelope computed since the start
    envelope_count: usize,
    envelope: Vec<f64>,
    ident: Option<String>,
    input_count: usize,
    windows: usize,
    window_input: usize,
    clip_count: usize,
    /// Noise power of the window's chunks: sum, number
    noise: (f64, usize),
}

impl DmeProcessor {
    /// The lowest sample rate at which pulses can be told apart, Hz
    pub const MIN_SAMPLE_RATE: u32 = 1_000_000;
    /// What is kept on each side of the channel's frequency, Hz
    pub const HALF_WIDTH: f64 = 350_000.0;

    /// `ident_window_seconds` is raised to 45 s if it is shorter: a station
    /// sends its ident every 40 s at most.
    pub fn new(
        channel: DmeChannel,
        side: DmeSide,
        sample_rate: u32,
        window_seconds: f64,
        ident_window_seconds: f64,
    ) -> Self {
        let input_rate = f64::from(sample_rate);
        let factor = ((input_rate / 1.8e6) as usize).max(1);
        // About as long as a pulse, and as wide as its spectrum
        let taps = (FILTER_US * input_rate / 1e6) as usize | 1;
        let cutoff = FILTER_CUTOFF / input_rate;
        Self {
            channel,
            side,
            input_rate,
            window_seconds,
            ident_window: (ident_window_seconds.max(IDENT_WINDOW) * DME_ENVELOPE_RATE) as usize,
            oscillator: Complex::new(1.0, 0.0),
            decimator: Decimator::with_params(factor, taps, cutoff as f32),
            rate: input_rate / factor as f64,
            tail: Vec::new(),
            position: 0,
            pulses: Vec::new(),
            pairs: Vec::new(),
            strongest: (f64::NEG_INFINITY, 0.0),
            times: Vec::new(),
            envelope_count: 0,
            envelope: Vec::new(),
            ident: None,
            input_count: 0,
            windows: 0,
            window_input: 0,
            clip_count: 0,
            noise: (0.0, 0),
        }
    }

    /// Seconds received since the start.
    pub fn elapsed(&self) -> f64 {
        self.input_count as f64 / self.input_rate
    }

    /// Reads a chunk, the channel at `offset` Hz from its centre. Returns the
    /// envelope of the ident's tone at [`DME_ENVELOPE_RATE`], for playback:
    /// how regularly the pairs beat, near 1 while it is keyed. Aircraft send
    /// none: it is then empty.
    pub fn push(&mut self, samples: &[Complex<f32>], offset: f64) -> Vec<f64> {
        if samples.is_empty() {
            return Vec::new();
        }
        self.input_count += samples.len();
        self.window_input += samples.len();
        self.clip_count += samples
            .iter()
            .filter(|s| s.re.abs() >= 0.98 || s.im.abs() >= 0.98)
            .count();

        // An RTL-SDR's DC spike may fall on the channel
        let mean = samples.iter().sum::<Complex<f32>>() / samples.len() as f32;
        let step = Complex::from_polar(1.0, -TAU * offset / self.input_rate);
        let mut oscillator = self.oscillator;
        let shifted: Vec<Complex<f32>> = samples
            .iter()
            .map(|&s| {
                let turn = Complex::new(oscillator.re as f32, oscillator.im as f32);
                oscillator *= step;
                (s - mean) * turn
            })
            .collect();
        self.oscillator = oscillator / oscillator.norm();
        let channel = self.decimator.process(&shifted);
        if channel.is_empty() {
            return Vec::new();
        }

        self.find_pulses(&channel);
        self.find_pairs();
        if self.side == DmeSide::Aircraft {
            return Vec::new();
        }
        self.follow_tone()
    }

    fn find_pulses(&mut self, channel: &[Complex<f32>]) {
        // Pulses cover a few percent of the time: the median is the noise
        let mut power: Vec<f32> = channel.iter().map(Complex::norm_sqr).collect();
        let middle = power.len() / 2;
        let noise = *power.select_nth_unstable_by(middle, f32::total_cmp).1;
        self.noise.0 += f64::from(noise);
        self.noise.1 += 1;
        let threshold = noise * 10_f32.powf(THRESHOLD as f32 / 10.0);

        let first = self.position as f64 - self.tail.len() as f64;
        let mut samples = std::mem::take(&mut self.tail);
        samples.extend_from_slice(channel);
        let dead_time = DEAD_TIME_US * self.rate / 1e6;
        for (i, w) in samples.windows(3).enumerate() {
            let (a, b, c) = (w[0].norm_sqr(), w[1].norm_sqr(), w[2].norm_sqr());
            if b <= threshold || b < a || b <= c {
                continue;
            }
            // The peak lies between samples: parabola through the three
            let (x, y, z) = (f64::from(a), f64::from(b), f64::from(c));
            let pulse = Pulse {
                position: first + (i + 1) as f64 + 0.5 * (x - z) / (x - 2.0 * y + z),
                power: b,
                offset_hz: f64::from((w[2] * w[0].conj()).arg()) / 2.0 * self.rate
                    / TAU
                    / FILTER_PULL,
                taken: false,
            };
            match self.pulses.last_mut() {
                Some(last) if !last.taken && pulse.position - last.position < dead_time => {
                    if pulse.power > last.power {
                        *last = pulse;
                    }
                }
                _ => self.pulses.push(pulse),
            }
        }
        self.position += channel.len();
        self.tail = samples.split_off(samples.len().saturating_sub(2));
    }

    /// Time until which pairs are final, in samples of the channel.
    fn settled(&self) -> f64 {
        let longest =
            self.channel.spacing_us(self.side) + SPACING_TOLERANCE_US + 2.0 * DEAD_TIME_US;
        self.position as f64 - longest * self.rate / 1e6
    }

    fn find_pairs(&mut self) {
        let settled = self.settled();
        let nominal = self.channel.spacing_us(self.side);
        let per_us = self.rate / 1e6;
        let ready = self.pulses.partition_point(|p| p.position < settled);
        for i in 0..ready {
            let first = self.pulses[i];
            if first.taken {
                continue;
            }
            // Other pulses may come in between; keep the closest to nominal
            let second = (i + 1..self.pulses.len())
                .map(|j| (j, (self.pulses[j].position - first.position) / per_us))
                .take_while(|&(_, spacing)| spacing <= nominal + SPACING_TOLERANCE_US)
                .filter(|&(j, spacing)| {
                    let second = &self.pulses[j];
                    let ratio = f64::from(second.power / first.power);
                    !second.taken
                        && spacing >= nominal - SPACING_TOLERANCE_US
                        && db(ratio).abs() <= LEVEL_TOLERANCE
                })
                .min_by(|a, b| (a.1 - nominal).abs().total_cmp(&(b.1 - nominal).abs()));
            let Some((j, spacing)) = second else { continue };
            self.pulses[j].taken = true;
            let time = first.position / self.rate;
            let level = db(f64::from(first.power));
            if (time - self.strongest.0) * 1e6 < ECHO_US && level < self.strongest.1 - ECHO_LEVEL {
                continue;
            }
            self.strongest = (time, level);
            self.pairs.push(Pair {
                time,
                spacing,
                level,
                offset_hz: first.offset_hz,
            });
            if self.side == DmeSide::Ground {
                self.times.push(time);
            }
        }
        self.pulses.drain(..ready);
    }

    /// The values of the envelope that the pairs found so far allow.
    fn follow_tone(&mut self) -> Vec<f64> {
        let settled = self.settled() / self.rate;
        let mut values = Vec::new();
        loop {
            let t = self.envelope_count as f64 / DME_ENVELOPE_RATE;
            if t + HALF_TONE >= settled {
                break;
            }
            let start = self.times.partition_point(|&x| x < t - HALF_TONE);
            let end = self.times.partition_point(|&x| x < t + HALF_TONE);
            let sum: Complex<f64> = self.times[start..end]
                .iter()
                .map(|x| Complex::from_polar(1.0, TAU * DME_IDENT_TONE * x))
                .sum();
            // Too few pairs always look regular
            values.push(sum.norm() / (end - start).max(20) as f64);
            self.times.drain(..start);
            self.envelope_count += 1;
        }
        self.envelope.extend(&values);
        let excess = self.envelope.len().saturating_sub(self.ident_window);
        self.envelope.drain(..excess);
        values
    }

    /// The next window, once complete. `start` is the time of the first
    /// sample received.
    pub fn take_frame(&mut self, start: f64) -> Option<DmeFrame> {
        let end = (self.windows + 1) as f64 * self.window_seconds;
        if self.settled() / self.rate < end {
            return None;
        }
        self.windows += 1;
        if let Some(ident) = morse::decode_keyed_ident(&self.envelope, DME_ENVELOPE_RATE) {
            self.ident = Some(ident);
        }
        let count = self.pairs.partition_point(|p| p.time < end);
        let pairs: Vec<Pair> = self.pairs.drain(..count).collect();

        // The mean of the noise is above its median
        let noise = db(self.noise.0 / self.noise.1.max(1) as f64 / std::f64::consts::LN_2);
        let level = |q| quantile(pairs.iter().map(|p| p.level), q);
        let spacing = quantile(pairs.iter().map(|p| p.spacing), 0.5);
        let spread =
            spacing.and_then(|m| quantile(pairs.iter().map(|p| (p.spacing - m).abs()), 0.5));
        let nominal = self.channel.spacing_us(self.side);
        let valid = pairs.len() >= 5
            && spacing.is_some_and(|s| (s - nominal).abs() < 0.5)
            && spread.is_some_and(|s| s < 0.3);
        let round = |x: Option<f64>| x.map(|x| round_decimals(x, 2));
        let frame = DmeFrame {
            timestamp: round_decimals(start + end, 5),
            channel: self.channel.to_string(),
            vhf_mhz: self.channel.vhf_mhz(),
            frequency_mhz: self.channel.frequency_mhz(self.side),
            side: self.side,
            pairs_per_second: round_decimals(pairs.len() as f64 / self.window_seconds, 1),
            ident: self.ident.clone(),
            valid,
            signal_quality: DmeSignalQuality {
                clipping_ratio: round_decimals(
                    self.clip_count as f64 / self.window_input.max(1) as f64,
                    5,
                ),
                noise_floor_dbfs: round_decimals(noise, 2),
                level_dbfs: round(level(0.5)),
                snr_db: round(level(0.5).map(|l| l - noise)),
                level_range_dbfs: level(0.1)
                    .zip(level(0.9))
                    .map(|(a, b)| [round_decimals(a, 2), round_decimals(b, 2)]),
                spacing_us: round(spacing),
                spacing_spread_us: round(spread),
                frequency_offset_hz: quantile(pairs.iter().map(|p| p.offset_hz), 0.5)
                    .map(f64::round),
            },
        };
        self.window_input = 0;
        self.clip_count = 0;
        self.noise = (0.0, 0);
        Some(frame)
    }
}

#[cfg(test)]
#[path = "dme_tests.rs"]
mod tests;
