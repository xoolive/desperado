//! Beacon synchronisation, OFDM demodulation and equalisation, for
//! transmission mode 1 and spectrum mode 9 of GY/T 268.1.

use std::f32::consts::TAU;
use std::sync::Arc;

use num_complex::{Complex, Complex64};
use rustfft::{Fft, FftPlanner};

type C32 = Complex<f32>;

pub const SAMPLE_RATE: u32 = 816_000;
/// Useful symbol and cyclic prefix, samples.
pub const USEFUL: usize = 2048;
pub const PREFIX: usize = 240;
/// A sub-frame (160 ms): a beacon, with its prefix, then the symbols.
pub const SUBFRAME: usize = 130_560;
pub const SYMBOLS: usize = 56;
/// Active carriers, half on each side.
pub const CARRIERS: usize = 242;
const SIDE: usize = CARRIERS / 2;
/// The beacon: a sequence of 1024 samples, twice.
const BEACON: usize = 2048;
/// The FFT window starts this early, within the prefix.
const EARLY: usize = 60;
/// Carriers of the system information, on every symbol without a pilot.
pub const INFORMATION_CARRIERS: [usize; 8] = [10, 54, 74, 102, 143, 163, 191, 227];

/// The frequency of a carrier, in units of the carrier spacing.
pub fn carrier_frequency(carrier: usize) -> i32 {
    if carrier < SIDE {
        carrier as i32 - 497
    } else {
        (carrier - SIDE) as i32 + 377
    }
}

/// One of the two identical halves of the beacon, `oversampling` times 816 kHz.
pub fn beacon_half(oversampling: usize) -> Vec<C32> {
    let size = 1024 * oversampling;
    let mut spectrum = vec![C32::default(); size];
    for n in 0..120usize {
        let bin = if n < 60 { size - 248 + n } else { 189 + n - 60 };
        let turns = (48 * (n * (n + 1) / 2) % 967) as f32 / 967.0;
        let sign = if n % 2 == 0 { -1.0 } else { 1.0 };
        spectrum[bin] = C32::cis(sign * TAU * turns);
    }
    FftPlanner::new()
        .plan_fft_inverse(size)
        .process(&mut spectrum);
    spectrum
}

/// The pilot of each cell; `None` for the cells that carry data.
pub fn pilots() -> Vec<[Option<C32>; CARRIERS]> {
    let mut register = [
        true, false, true, false, false, true, false, true, false, true, false,
    ];
    let level = |bit: bool| if bit { -1.0 } else { 1.0 };
    let mut values = (0..62).map(|_| {
        let value = C32::new(level(register[10]), level(register[2]));
        let feedback = register[8] ^ register[10];
        register.rotate_right(1);
        register[0] = feedback;
        value
    });
    let patterns: Vec<_> = [11usize, 10, 10]
        .into_iter()
        .enumerate()
        .map(|(a, per_side)| {
            let mut positions: Vec<usize> = (0..per_side)
                .flat_map(|m| [121 + 12 * m + 4 * a, 120 - 12 * m - 4 * a])
                .collect();
            positions.sort_unstable();
            let mut row = [None; CARRIERS];
            for position in positions {
                row[position] = values.next();
            }
            row
        })
        .collect();
    (0..SYMBOLS).map(|symbol| patterns[symbol % 3]).collect()
}

/// Whether a cell carries data (service description or main data).
pub fn is_data(pilots: &[[Option<C32>; CARRIERS]], symbol: usize, carrier: usize) -> bool {
    pilots[symbol][carrier].is_none() && !INFORMATION_CARRIERS.contains(&carrier)
}

/// The cells of a sub-frame, on 2 for pilots and 1 for data (mean power).
pub type Cells = Vec<[C32; CARRIERS]>;

/// A demodulated sub-frame.
pub struct Subframe {
    /// It directly follows the previous one, without lost samples.
    pub contiguous: bool,
    pub cells: Cells,
    /// Mean error and power of pilots predicted from their neighbours.
    pub pilot_error: f32,
}

/// Where the receiver stands in the sub-frames.
#[derive(Clone, Copy)]
struct Lock {
    /// Start of the beacon in the buffer.
    beacon: usize,
    contiguous: bool,
}

/// Turns samples at 816 kHz into sub-frames.
pub struct Demodulator {
    buffer: Vec<C32>,
    lock: Option<Lock>,
    offset_hz: f32,
    beacon: Vec<C32>,
    beacon_energy: f32,
    symbol_fft: Arc<dyn Fft<f32>>,
    search: Search,
    equaliser: Equaliser,
}

impl Demodulator {
    /// The beacon may move by this much from one sub-frame to the next.
    const DRIFT: usize = 20;
    /// Normalised correlation that confirms the beacon where it is expected.
    const CONFIRMED: f32 = 0.35;

    pub fn new() -> Self {
        let beacon = beacon_half(1).repeat(2);
        let mut planner = FftPlanner::new();
        Self {
            buffer: Vec::new(),
            lock: None,
            offset_hz: 0.0,
            beacon_energy: beacon.iter().map(C32::norm_sqr).sum(),
            symbol_fft: planner.plan_fft_forward(USEFUL),
            search: Search::new(&mut planner, &beacon),
            beacon,
            equaliser: Equaliser::new(),
        }
    }

    pub fn is_locked(&self) -> bool {
        self.lock.is_some()
    }

    pub fn offset_hz(&self) -> f32 {
        self.offset_hz
    }

    pub fn buffer(&mut self) -> &mut Vec<C32> {
        &mut self.buffer
    }

    /// The next whole sub-frame, once its end is confirmed by the following
    /// beacon; without it when `last`, at the end of a recording.
    pub fn next_subframe(&mut self, last: bool) -> Option<Subframe> {
        loop {
            let Some(lock) = self.lock else {
                if self.buffer.len() < Search::WINDOW {
                    return None;
                }
                if let Some((beacon, offset_hz)) = self.search.run(&self.buffer) {
                    self.offset_hz = offset_hz;
                    self.lock = Some(Lock {
                        beacon,
                        contiguous: false,
                    });
                } else {
                    self.buffer.drain(..SUBFRAME);
                }
                continue;
            };
            let expected = lock.beacon + SUBFRAME;
            if self.buffer.len() < expected + Self::DRIFT + BEACON {
                if !last || self.buffer.len() < expected {
                    return None;
                }
                self.lock = None;
                let subframe = self.demodulate(lock);
                self.buffer.clear();
                return Some(subframe);
            }
            let Some(next) = self.confirm(expected) else {
                // Samples were lost, or the signal: the sub-frame is not
                // usable, but the next beacon may come early.
                tracing::debug!("CDR beacon lost");
                self.lock = None;
                self.buffer.drain(..lock.beacon + BEACON);
                continue;
            };
            let subframe = self.demodulate(lock);
            self.offset_hz += 0.2 * self.residual_offset(next);
            // Keep the prefix of the next beacon: it may move back.
            let used = next - Self::DRIFT;
            self.buffer.drain(..used);
            self.lock = Some(Lock {
                beacon: Self::DRIFT,
                contiguous: true,
            });
            return Some(subframe);
        }
    }

    /// `length` samples without the frequency offset.
    fn corrected(&self, start: usize, length: usize) -> Vec<C32> {
        let step = -f64::from(self.offset_hz) / f64::from(SAMPLE_RATE);
        self.buffer[start..start + length]
            .iter()
            .enumerate()
            .map(|(n, x)| x * C32::cis(TAU * (step * n as f64).fract() as f32))
            .collect()
    }

    /// The beacon near its expected position.
    fn confirm(&self, expected: usize) -> Option<usize> {
        let first = expected - Self::DRIFT;
        let samples = self.corrected(first, 2 * Self::DRIFT + BEACON);
        let (lag, quality) = (0..2 * Self::DRIFT)
            .map(|lag| {
                let part = &samples[lag..lag + BEACON];
                let sum: C32 = part
                    .iter()
                    .zip(&self.beacon)
                    .map(|(x, b)| x * b.conj())
                    .sum();
                let energy: f32 = part.iter().map(C32::norm_sqr).sum();
                (
                    lag,
                    sum.norm_sqr() / (energy * self.beacon_energy).max(f32::MIN_POSITIVE),
                )
            })
            .max_by(|a, b| a.1.total_cmp(&b.1))?;
        (quality > Self::CONFIRMED * Self::CONFIRMED).then_some(first + lag)
    }

    /// The frequency left, from the phase between the halves of the beacon.
    fn residual_offset(&self, beacon: usize) -> f32 {
        let samples = self.corrected(beacon, BEACON);
        let (first, second) = samples.split_at(BEACON / 2);
        let sum: C32 = first.iter().zip(second).map(|(a, b)| a.conj() * b).sum();
        sum.arg() / TAU * SAMPLE_RATE as f32 / (BEACON / 2) as f32
    }

    fn demodulate(&self, lock: Lock) -> Subframe {
        let start = lock.beacon + BEACON + PREFIX - EARLY;
        let length = (SYMBOLS - 1) * (USEFUL + PREFIX) + USEFUL;
        let samples = self.corrected(start, length);
        let mut symbol = vec![C32::default(); USEFUL];
        let mut cells = vec![[C32::default(); CARRIERS]; SYMBOLS];
        for (row, part) in cells.iter_mut().zip(samples.chunks(USEFUL + PREFIX)) {
            symbol.copy_from_slice(&part[..USEFUL]);
            self.symbol_fft.process(&mut symbol);
            for (carrier, cell) in row.iter_mut().enumerate() {
                let frequency = carrier_frequency(carrier);
                let turns = (frequency * EARLY as i32).rem_euclid(USEFUL as i32);
                *cell = symbol[frequency.rem_euclid(USEFUL as i32) as usize]
                    * C32::cis(TAU * turns as f32 / USEFUL as f32);
            }
        }
        let pilot_error = self.equaliser.run(&mut cells);
        Subframe {
            contiguous: lock.contiguous,
            cells,
            pilot_error,
        }
    }
}

/// Search of the beacon at an unknown time and frequency.
struct Search {
    forward: Arc<dyn Fft<f32>>,
    inverse: Arc<dyn Fft<f32>>,
    /// Conjugate spectrum of the beacon.
    beacon: Vec<C32>,
}

impl Search {
    const SIZE: usize = 1 << 18;
    /// Enough for one whole beacon.
    const WINDOW: usize = SUBFRAME + BEACON;
    /// Carrier spacings searched on each side (±4 kHz).
    const RANGE: i32 = 10;
    /// Correlation peak over its median.
    const THRESHOLD: f32 = 10.0;

    fn new(planner: &mut FftPlanner<f32>, beacon: &[C32]) -> Self {
        let forward = planner.plan_fft_forward(Self::SIZE);
        let mut spectrum = beacon.to_vec();
        spectrum.resize(Self::SIZE, C32::default());
        forward.process(&mut spectrum);
        for x in &mut spectrum {
            *x = x.conj();
        }
        Self {
            forward,
            inverse: planner.plan_fft_inverse(Self::SIZE),
            beacon: spectrum,
        }
    }

    /// Position of the beacon and frequency offset.
    fn run(&self, samples: &[C32]) -> Option<(usize, f32)> {
        let samples = &samples[..Self::WINDOW];
        // The fraction of a carrier spacing, from the cyclic prefixes.
        let sum: C32 = samples
            .iter()
            .zip(&samples[USEFUL..])
            .map(|(a, b)| a.conj() * b)
            .sum();
        let fraction = sum.arg() / TAU;
        let mut spectrum: Vec<C32> = samples
            .iter()
            .enumerate()
            .map(|(n, x)| {
                let turns = f64::from(fraction) * n as f64 / USEFUL as f64;
                x * C32::cis(-TAU * turns.fract() as f32)
            })
            .collect();
        spectrum.resize(Self::SIZE, C32::default());
        self.forward.process(&mut spectrum);

        let mut best = (0, 0.0, 0.0);
        let mut sorted = Vec::with_capacity(SUBFRAME);
        for spacing in -Self::RANGE..=Self::RANGE {
            let shift = (spacing * (Self::SIZE / USEFUL) as i32).rem_euclid(Self::SIZE as i32);
            let mut product: Vec<C32> = spectrum
                .iter()
                .cycle()
                .skip(shift as usize)
                .zip(&self.beacon)
                .map(|(x, b)| x * b)
                .collect();
            self.inverse.process(&mut product);
            sorted.clear();
            sorted.extend(product[..SUBFRAME].iter().map(|x| x.norm()));
            let (position, peak) = sorted
                .iter()
                .copied()
                .enumerate()
                .max_by(|a, b| a.1.total_cmp(&b.1))?;
            let (_, median, _) = sorted.select_nth_unstable_by(SUBFRAME / 2, f32::total_cmp);
            let ratio = peak / median.max(f32::MIN_POSITIVE);
            if ratio > best.1 {
                let spacings = spacing as f32 + fraction;
                best = (
                    position,
                    ratio,
                    spacings * SAMPLE_RATE as f32 / USEFUL as f32,
                );
            }
        }
        (best.1 > Self::THRESHOLD).then_some((best.0, best.2))
    }
}

/// Channel estimation from the pilots: smoothed over neighbouring symbols,
/// then interpolated between carriers by a Wiener filter.
struct Equaliser {
    pilots: Vec<[Option<C32>; CARRIERS]>,
    /// Carriers with a pilot in one symbol out of three.
    positions: Vec<usize>,
    /// For each carrier, the weights of the pilots on its side.
    weights: Vec<Vec<C32>>,
}

/// Echoes accepted, samples after the synchronisation point.
const DELAYS: std::ops::RangeInclusive<i32> = -40..=200;

impl Equaliser {
    fn new() -> Self {
        let pilots = pilots();
        let positions: Vec<usize> = (0..CARRIERS)
            .filter(|&k| pilots[..3].iter().any(|row| row[k].is_some()))
            .collect();
        // Mean correlation between carriers for equally likely delays.
        let correlation: Vec<Complex64> = (0..SIDE as i32)
            .map(|distance| {
                DELAYS
                    .map(|d| {
                        let turns = f64::from(distance * d) / USEFUL as f64;
                        Complex64::cis(-std::f64::consts::TAU * turns)
                    })
                    .sum::<Complex64>()
                    / DELAYS.count() as f64
            })
            .collect();
        let between = |a: usize, b: usize| {
            if a >= b {
                correlation[a - b]
            } else {
                correlation[b - a].conj()
            }
        };
        let mut weights = Vec::with_capacity(CARRIERS);
        for side in [0..SIDE, SIDE..CARRIERS] {
            let known: Vec<usize> = positions
                .iter()
                .copied()
                .filter(|k| side.contains(k))
                .collect();
            let inverse = invert(
                known
                    .iter()
                    .map(|&a| {
                        known
                            .iter()
                            .map(|&b| between(a, b) + if a == b { 0.01 } else { 0.0 })
                            .collect()
                    })
                    .collect(),
            );
            for carrier in side {
                weights.push(
                    (0..known.len())
                        .map(|j| {
                            let w: Complex64 = known
                                .iter()
                                .zip(&inverse)
                                .map(|(&k, row)| between(carrier, k) * row[j])
                                .sum();
                            C32::new(w.re as f32, w.im as f32)
                        })
                        .collect(),
                );
            }
        }
        Self {
            pilots,
            positions,
            weights,
        }
    }

    /// The channel on one carrier, from the mean pilots.
    fn channel(&self, carrier: usize, mean: &[C32]) -> C32 {
        let half = self.positions.len() / 2;
        let side = if carrier < SIDE {
            &mean[..half]
        } else {
            &mean[half..]
        };
        self.weights[carrier]
            .iter()
            .zip(side)
            .map(|(w, g)| w * g)
            .sum()
    }

    /// Mean channel at the pilot positions over some symbols.
    fn mean(
        &self,
        gains: &[[C32; CARRIERS]],
        symbols: impl Iterator<Item = usize> + Clone,
    ) -> Vec<C32> {
        self.positions
            .iter()
            .map(|&k| {
                let used = symbols.clone().filter(|&a| self.pilots[a][k].is_some());
                let (sum, count) =
                    used.fold((C32::default(), 0), |(s, n), a| (s + gains[a][k], n + 1));
                sum / count.max(1) as f32
            })
            .collect()
    }

    /// Equalises the cells in place. Returns the mean relative error of the
    /// pilots, each predicted from other symbols only.
    fn run(&self, cells: &mut Cells) -> f32 {
        let mut gains = vec![[C32::default(); CARRIERS]; SYMBOLS];
        for ((gain, row), pilots) in gains.iter_mut().zip(cells.iter()).zip(&self.pilots) {
            for ((g, x), pilot) in gain.iter_mut().zip(row).zip(pilots) {
                if let Some(p) = pilot {
                    *g = x / p;
                }
            }
        }
        // The phase common to a symbol, against the mean of the same pilots.
        let mut reference = [C32::default(); CARRIERS];
        for gain in &gains {
            for (r, g) in reference.iter_mut().zip(gain) {
                *r += g;
            }
        }
        for (gain, row) in gains.iter_mut().zip(cells.iter_mut()) {
            let sum: C32 = gain.iter().zip(&reference).map(|(g, r)| g * r.conj()).sum();
            let turn = C32::cis(-sum.arg());
            gain.iter_mut()
                .chain(row.iter_mut())
                .for_each(|x| *x *= turn);
        }
        let (mut error, mut count) = (0.0, 0);
        for symbol in 9..SYMBOLS - 9 {
            let mean = self.mean(&gains, (symbol - 9..=symbol + 9).filter(|&a| a != symbol));
            for (k, pilot) in self.pilots[symbol].iter().enumerate() {
                if let Some(p) = pilot {
                    error += (cells[symbol][k] / self.channel(k, &mean) - p).norm_sqr() / 2.0;
                    count += 1;
                }
            }
        }
        for (symbol, row) in cells.iter_mut().enumerate() {
            let mean = self.mean(&gains, symbol.saturating_sub(6)..(symbol + 7).min(SYMBOLS));
            for (k, cell) in row.iter_mut().enumerate() {
                *cell /= self.channel(k, &mean);
                if !cell.is_finite() {
                    *cell = C32::default();
                }
            }
        }
        error / count as f32
    }
}

/// Inverse of a positive definite matrix (Gauss-Jordan).
fn invert(mut m: Vec<Vec<Complex64>>) -> Vec<Vec<Complex64>> {
    let n = m.len();
    for (i, row) in m.iter_mut().enumerate() {
        row.extend((0..n).map(|j| Complex64::from(if i == j { 1.0 } else { 0.0 })));
    }
    for i in 0..n {
        let pivot = m[i][i];
        m[i].iter_mut().for_each(|x| *x /= pivot);
        let row = m[i].clone();
        for (j, other) in m.iter_mut().enumerate() {
            if j != i {
                let factor = other[i];
                for (x, y) in other.iter_mut().zip(&row) {
                    *x -= factor * y;
                }
            }
        }
    }
    m.into_iter().map(|row| row[n..].to_vec()).collect()
}
