//! OFDM of the FM hybrid modes (document 1011s): from samples to the soft bits
//! of each block of 32 symbols.

use std::f32::consts::{FRAC_PI_2, TAU};
use std::sync::Arc;

use num_complex::Complex;
use rustfft::{Fft, FftPlanner};

type C32 = Complex<f32>;

/// 744 187.5 Hz.
pub const SAMPLE_RATE: (u32, u32) = (1_488_375, 2);
const RATE_HZ: f32 = 744_187.5;
/// FFT size, cyclic prefix, and whole symbol.
pub const USEFUL: usize = 2048;
pub const PREFIX: usize = 112;
pub const SYMBOL: usize = USEFUL + PREFIX;
/// Symbols of a block.
pub const SYMBOLS: usize = 32;

/// Carriers between two references, that is of a partition.
const PARTITION: usize = 18;
/// References of a main sideband.
const REFERENCES: usize = 11;
/// Data carriers of the main sidebands, and of the extended ones (MP3).
pub const CARRIERS: usize = 2 * (REFERENCES - 1) * PARTITION;
pub const EXTENDED_CARRIERS: usize = 4 * PARTITION;

/// The reference carriers of the main sidebands, lowest frequency first.
pub fn references() -> impl Iterator<Item = i32> {
    let side = |start: i32| (0..REFERENCES as i32).map(move |k| start + 19 * k);
    side(-546).chain(side(356))
}

/// The references around the extended sidebands: the outer one of each side is
/// a main reference.
const EXTENDED_REFERENCES: [i32; 6] = [-356, -337, -318, 318, 337, 356];

/// The identifier of a reference carrier, numbered as in table 11-3.
pub fn identifier(carrier: i32) -> u8 {
    let column = if carrier < 0 {
        (carrier + 546) / 19
    } else {
        (carrier - 356) / 19 + 50
    };
    // 2 1 0 3 on the lower side, 2 3 0 1 on the upper one.
    match (column % 4, column >= 31) {
        (0, _) => 2,
        (2, _) => 0,
        (1, false) | (3, true) => 1,
        _ => 3,
    }
}

/// The bits of a reference carrier that are always the same, by symbol.
pub const SYNCHRONISATION: [(usize, bool); 11] = [
    (0, false),
    (1, true),
    (2, true),
    (3, false),
    (4, false),
    (5, true),
    (6, false),
    (9, true),
    (14, false),
    (21, true),
    (22, true),
];

/// The two bits before differential coding that give a carrier's identifier,
/// and the parity bit that covers them.
const IDENTIFIER_BITS: [usize; 2] = [10, 11];
const UNSHARED_BIT: usize = 12;
const PARITY_BIT: usize = 13;

/// What the references tell of a block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Control {
    /// Rank of the block in its frame, 0 to 15.
    pub block: u8,
    /// Primary service mode: 1 for MP1, and so on.
    pub mode: u8,
}

pub struct Block {
    pub control: Control,
    /// It directly follows the previous one, without lost samples.
    pub contiguous: bool,
    /// Soft bits, two for each data carrier of each symbol, lowest frequency
    /// first; positive for 0.
    pub main: Vec<f32>,
    /// Those of the extended sidebands, in mode MP3.
    pub extended: Vec<f32>,
    /// Mean error of the cells of the lower and upper sidebands, for a power
    /// of 1.
    pub errors: [f32; 2],
}

#[derive(Clone, Copy)]
struct Lock {
    /// Start of the next block in the buffer.
    start: f64,
    contiguous: bool,
    /// Blocks in a row with a control word that makes no sense.
    invalid: u32,
}

/// Turns samples at 744 187.5 Hz into blocks.
pub struct Demodulator {
    buffer: Vec<C32>,
    lock: Option<Lock>,
    /// Frequency offset, in carriers.
    offset: f32,
    fft: Arc<dyn Fft<f32>>,
    /// Rising edge of a symbol.
    edge: Vec<f32>,
    references: Vec<i32>,
    carriers: Vec<i32>,
}

impl Demodulator {
    /// Symbols examined to find the signal: nine blocks and one symbol.
    const SEARCH: usize = 9 * SYMBOLS + 1;
    const WINDOW: usize = (Self::SEARCH + 1) * SYMBOL + USEFUL;
    /// Largest frequency offset searched, in carriers (±11 kHz).
    const RANGE: i32 = 30;
    /// Mean of the synchronisation bits that tells the signal from noise: 1
    /// for a perfect signal, below 0.12 for noise.
    const FOUND: f32 = 0.35;
    /// Correlation of the cyclic prefix that is worth following, and distance
    /// (samples) beyond which samples were lost.
    const PREFIX_SEEN: f32 = 0.2;
    const LOST: i32 = 40;
    /// Blocks without a valid control word before the signal is lost.
    const PATIENCE: u32 = 16;

    pub fn new() -> Self {
        let main = references().collect::<Vec<_>>();
        Self {
            buffer: Vec::new(),
            lock: None,
            offset: 0.0,
            fft: FftPlanner::new().plan_fft_forward(USEFUL),
            edge: (0..PREFIX)
                .map(|n| (FRAC_PI_2 * (n as f32 + 0.5) / PREFIX as f32).sin())
                .collect(),
            carriers: between(&main),
            references: main,
        }
    }

    pub fn is_locked(&self) -> bool {
        self.lock.is_some()
    }

    /// Offset of the transmitter from the tuned frequency, Hz.
    pub fn offset_hz(&self) -> f32 {
        -self.offset * RATE_HZ / USEFUL as f32
    }

    /// Where to add samples, conjugated: on the air, the spectrum is the mirror
    /// of the one the standard writes.
    pub fn buffer(&mut self) -> &mut Vec<C32> {
        &mut self.buffer
    }

    pub fn next_block(&mut self) -> Option<Block> {
        loop {
            let Some(mut lock) = self.lock else {
                if self.buffer.len() < Self::WINDOW {
                    return None;
                }
                match self.search() {
                    Some((start, offset)) => {
                        self.offset = offset;
                        self.lock = Some(Lock {
                            start,
                            contiguous: false,
                            invalid: 0,
                        });
                    }
                    None => {
                        self.buffer.drain(..Self::SEARCH / 2 * SYMBOL);
                    }
                }
                continue;
            };
            let start = lock.start.round() as usize;
            if self.buffer.len() < start + (SYMBOLS + 1) * SYMBOL + USEFUL {
                return None;
            }
            // The references alone leave the position ambiguous by 108
            // samples: the cyclic prefix tells whether some were lost.
            let around = &self.buffer[start - SYMBOL / 2..];
            let (position, _, quality) = self.prefix(around, SYMBOLS);
            let moved = position as i32 - (SYMBOL / 2) as i32;
            if quality > Self::PREFIX_SEEN && moved.abs() > Self::LOST {
                tracing::debug!(moved, "HD Radio: samples lost");
                self.lock = None;
                self.buffer.drain(..start - SYMBOL);
                continue;
            }
            let decoded = self.block(start, &mut lock);
            // One symbol and a half are used before each block.
            let used = (lock.start as usize).saturating_sub(2 * SYMBOL);
            self.buffer.drain(..used);
            lock.start -= used as f64;
            let contiguous = std::mem::replace(&mut lock.contiguous, decoded.is_some());
            lock.invalid = if decoded.is_some() {
                0
            } else {
                lock.invalid + 1
            };
            self.lock = (lock.invalid < Self::PATIENCE).then_some(lock);
            if let Some(block) = decoded {
                return Some(Block {
                    contiguous,
                    ..block
                });
            }
        }
    }

    /// Start of the symbols in `samples` (which hold `symbols` + 1 and a
    /// half), frequency offset in fractions of a carrier, and quality, from 0
    /// to 1.
    fn prefix(&self, samples: &[C32], symbols: usize) -> (usize, f32, f32) {
        let mut products = vec![C32::default(); SYMBOL + PREFIX];
        let mut energies = vec![0.0f32; SYMBOL + PREFIX];
        for symbol in 0..symbols {
            let part = &samples[symbol * SYMBOL..];
            for (n, (product, energy)) in products
                .iter_mut()
                .zip(&mut energies)
                .enumerate()
                .take(SYMBOL)
            {
                let (a, b) = (part[n], part[n + USEFUL]);
                *product += a.conj() * b;
                *energy += 0.5 * (a.norm_sqr() + b.norm_sqr());
            }
        }
        products.copy_within(..PREFIX, SYMBOL);
        energies.copy_within(..PREFIX, SYMBOL);
        // Both edges overlap over the whole prefix.
        let weights: Vec<f32> = self
            .edge
            .iter()
            .zip(self.edge.iter().rev())
            .map(|(rise, fall)| 2.0 * rise * fall)
            .collect();
        let mean = weights.iter().sum::<f32>() / PREFIX as f32;
        let (position, sum) = products
            .windows(PREFIX)
            .take(SYMBOL)
            .map(|part| part.iter().zip(&weights).map(|(x, w)| x * w).sum::<C32>())
            .enumerate()
            .max_by(|a, b| a.1.norm_sqr().total_cmp(&b.1.norm_sqr()))
            .unwrap_or_default();
        let energy = energies[position..position + PREFIX].iter().sum::<f32>() * mean;
        (
            position,
            sum.arg() / TAU,
            sum.norm() / energy.max(f32::MIN_POSITIVE),
        )
    }

    /// The symbol that starts at `start`: both tapered edges folded, then the
    /// FFT.
    fn symbol(&self, start: usize, offset: f32) -> Vec<C32> {
        let samples = &self.buffer[start..start + SYMBOL];
        let step = f64::from(offset) / USEFUL as f64;
        let turn = |n: usize| C32::cis(-TAU * (step * n as f64).fract() as f32);
        let mut symbol: Vec<C32> = (0..USEFUL)
            .map(|n| {
                let sample = samples[n] * turn(n);
                match self.edge.get(n) {
                    Some(rise) => {
                        let end = samples[n + USEFUL] * turn(n + USEFUL);
                        sample * rise + end * self.edge[PREFIX - 1 - n]
                    }
                    None => sample,
                }
            })
            .collect();
        self.fft.process(&mut symbol);
        symbol
    }

    /// Start of a block and frequency offset.
    fn search(&self) -> Option<(f64, f32)> {
        let (position, fraction, _) = self.prefix(&self.buffer, Self::SEARCH - 1);
        let spectra: Vec<Vec<C32>> = (0..Self::SEARCH)
            .map(|k| self.symbol(position + k * SYMBOL, fraction))
            .collect();
        let step = phase_step(fraction);
        let mut best = (0.0, 0, 0);
        for shift in -Self::RANGE..=Self::RANGE {
            let bits = self.shared_bits(&spectra, shift, step);
            for first in 0..SYMBOLS {
                let blocks = (bits.len() - first) / SYMBOLS;
                let sum: f32 = (0..blocks)
                    .flat_map(|block| {
                        let bits = &bits[first + block * SYMBOLS..];
                        SYNCHRONISATION.map(|(n, one)| if one { -bits[n] } else { bits[n] })
                    })
                    .sum();
                let quality = sum / (blocks * SYNCHRONISATION.len()) as f32;
                if quality > best.0 {
                    best = (quality, shift, first);
                }
            }
        }
        let (quality, shift, first) = best;
        if quality < Self::FOUND {
            return None;
        }
        // The first bit is between the first two symbols. Two symbols are
        // needed before a block.
        let start = position + (first + 1) * SYMBOL;
        let start = if start < 2 * SYMBOL {
            start + SYMBOLS * SYMBOL
        } else {
            start
        };
        tracing::debug!(quality, shift, "HD Radio found");
        Some((start as f64, fraction + shift as f32))
    }

    /// The bits all references share, one for each pair of consecutive
    /// symbols: positive for 0, ±1 without noise. `step` is the turn between
    /// symbols of the offset already removed inside them.
    fn shared_bits(&self, spectra: &[Vec<C32>], shift: i32, step: C32) -> Vec<f32> {
        let cell = |symbol: &[C32], carrier: i32| symbol[bin(carrier + shift)];
        // A whole number of carriers also turns over the prefix.
        let step = step * phase_step(shift as f32);
        let mut bits = vec![0.0; spectra.len() - 1];
        for &carrier in &self.references {
            let products: Vec<f32> = spectra
                .windows(2)
                .map(|pair| {
                    (cell(&pair[1], carrier) * cell(&pair[0], carrier).conj() * step.conj()).re
                })
                .collect();
            let level = products.iter().map(|x| x.abs()).sum::<f32>() / products.len() as f32;
            for (bit, product) in bits.iter_mut().zip(&products) {
                *bit += product / (level.max(f32::MIN_POSITIVE) * self.references.len() as f32);
            }
        }
        bits
    }

    /// Demodulates a block, and moves the lock to the next one.
    fn block(&mut self, start: usize, lock: &mut Lock) -> Option<Block> {
        // One symbol before, for the first bit of the references.
        let mut spectra: Vec<Vec<C32>> = (0..=SYMBOLS)
            .map(|k| self.symbol(start + k * SYMBOL - SYMBOL, self.offset))
            .collect();
        let step = phase_step(self.offset);
        let bits: Vec<bool> = self
            .shared_bits(&spectra, 0, step)
            .iter()
            .map(|&bit| bit < 0.0)
            .collect();
        spectra.remove(0);
        for (n, spectrum) in spectra.iter_mut().enumerate() {
            let turn = step.conj().powu(n as u32);
            spectrum.iter_mut().for_each(|x| *x *= turn);
        }
        let control = control(&bits);

        // The channel on the references, then what moves during the block:
        // the phase of all carriers, and their slope (the timing).
        let mut channel = known(&self.references, &bits, &spectra);
        let turn: C32 = channel
            .windows(2)
            .flat_map(|pair| pair[1].iter().zip(&pair[0]).map(|(b, a)| b * a.conj()))
            .sum();
        let drift = turn.arg();
        let slope: C32 = channel
            .iter()
            .flat_map(|row| row.chunks(REFERENCES))
            .flat_map(|side| side.windows(2).map(|pair| pair[1] * pair[0].conj()))
            .sum();
        let late = -slope.arg() / (TAU * 19.0) * USEFUL as f32;
        let middle = (SYMBOLS - 1) as f32 / 2.0;
        for (n, row) in channel.iter_mut().enumerate() {
            let turn = C32::cis(-drift * (n as f32 - middle));
            row.iter_mut().for_each(|x| *x *= turn);
        }
        let mean = average(&channel);
        for (n, (spectrum, row)) in spectra.iter_mut().zip(&channel).enumerate() {
            let common: C32 = row.iter().zip(&mean).map(|(x, m)| x * m.conj()).sum();
            let phase = drift * (n as f32 - middle) + common.arg();
            for (index, x) in spectrum.iter_mut().enumerate() {
                let carrier = if index < USEFUL / 2 {
                    index as f32
                } else {
                    index as f32 - USEFUL as f32
                };
                *x *= C32::cis(late * carrier / USEFUL as f32 * TAU - phase);
            }
        }

        // The next block, wherever this one leads.
        lock.start += (SYMBOLS * SYMBOL) as f64;
        if let Some(control) = control {
            if late.abs() < 30.0 {
                lock.start += f64::from(late);
            }
            if drift.abs() < 1.0 {
                self.offset += 0.5 * drift / TAU * USEFUL as f32 / SYMBOL as f32;
            }
            let (main, errors) = soft_bits(&self.references, &self.carriers, &bits, &spectra);
            let extended = if control.mode == 3 {
                let carriers = between(&EXTENDED_REFERENCES);
                soft_bits(&EXTENDED_REFERENCES, &carriers, &bits, &spectra).0
            } else {
                Vec::new()
            };
            return Some(Block {
                control,
                contiguous: false,
                main,
                extended,
                errors,
            });
        }
        None
    }
}

/// Turn of the phase from one symbol to the next.
fn phase_step(offset: f32) -> C32 {
    C32::cis((TAU * offset * SYMBOL as f32 / USEFUL as f32) % TAU)
}

fn bin(carrier: i32) -> usize {
    carrier.rem_euclid(USEFUL as i32) as usize
}

/// The data carriers between the references of each side.
fn between(references: &[i32]) -> Vec<i32> {
    references
        .windows(2)
        .filter(|pair| pair[1] - pair[0] == PARTITION as i32 + 1)
        .flat_map(|pair| pair[0] + 1..pair[1])
        .collect()
}

/// The block number and the mode, when the fixed bits are right.
fn control(bits: &[bool]) -> Option<Control> {
    let wrong = SYNCHRONISATION
        .iter()
        .filter(|&&(n, one)| bits[n] != one)
        .count();
    let field =
        |from: usize, to: usize| bits[from..=to].iter().fold(0, |v, &b| v << 1 | u8::from(b));
    (wrong == 0).then(|| Control {
        block: field(16, 19),
        mode: field(25, 30),
    })
}

/// The channel on the references, by symbol: what was received over what was
/// sent, known from the shared bits and the identifier of each carrier.
fn known(references: &[i32], bits: &[bool], spectra: &[Vec<C32>]) -> Vec<Vec<C32>> {
    let mut channel = vec![Vec::new(); SYMBOLS];
    for &carrier in references {
        let mut own = bits.to_vec();
        let id = identifier(carrier);
        own[IDENTIFIER_BITS[0]] = id & 2 != 0;
        own[IDENTIFIER_BITS[1]] = id & 1 != 0;
        own[PARITY_BIT] = (id.count_ones() % 2 == 1) ^ own[UNSHARED_BIT];
        let mut sent = false;
        for ((row, spectrum), bit) in channel.iter_mut().zip(spectra).zip(own) {
            sent ^= bit;
            let point = if sent {
                C32::new(1.0, 1.0)
            } else {
                C32::new(-1.0, -1.0)
            };
            row.push(spectrum[bin(carrier)] / point);
        }
    }
    channel
}

fn average(channel: &[Vec<C32>]) -> Vec<C32> {
    let mut mean = vec![C32::default(); channel[0].len()];
    for row in channel {
        for (mean, x) in mean.iter_mut().zip(row) {
            *mean += x / channel.len() as f32;
        }
    }
    mean
}

/// The soft bits of the data carriers and the mean error of each side: the
/// channel is a line between references, the noise that of each partition.
fn soft_bits(
    references: &[i32],
    carriers: &[i32],
    bits: &[bool],
    spectra: &[Vec<C32>],
) -> (Vec<f32>, [f32; 2]) {
    let channel = average(&known(references, bits, spectra));
    let gains: Vec<C32> = references
        .windows(2)
        .zip(channel.windows(2))
        .filter(|(pair, _)| pair[1] - pair[0] == PARTITION as i32 + 1)
        .flat_map(|(_, gain)| {
            (1..=PARTITION).map(|n| {
                let x = n as f32 / (PARTITION + 1) as f32;
                gain[0] * (1.0 - x) + gain[1] * x
            })
        })
        .collect();
    let mut cells = vec![C32::default(); SYMBOLS * carriers.len()];
    let mut errors = vec![0.0f32; carriers.len()];
    for (row, spectrum) in cells.chunks_mut(carriers.len()).zip(spectra) {
        for (((cell, &carrier), gain), error) in
            row.iter_mut().zip(carriers).zip(&gains).zip(&mut errors)
        {
            *cell = spectrum[bin(carrier)] / gain;
            let point = C32::new(1f32.copysign(cell.re), 1f32.copysign(cell.im));
            *error += (*cell - point).norm_sqr() / SYMBOLS as f32;
        }
    }
    let weights: Vec<f32> = errors
        .chunks(PARTITION)
        .zip(gains.chunks(PARTITION))
        .flat_map(|(errors, gains)| {
            let noise: f32 = errors
                .iter()
                .zip(gains)
                .map(|(error, gain)| error * gain.norm_sqr())
                .sum();
            let noise = (noise / PARTITION as f32).max(f32::MIN_POSITIVE);
            gains.iter().map(move |gain| gain.norm_sqr() / noise)
        })
        .collect();
    let soft = cells
        .chunks(carriers.len())
        .flat_map(|row| row.iter().zip(&weights))
        .flat_map(|(cell, weight)| [-cell.re * weight, -cell.im * weight])
        .collect();
    let half = carriers.len() / 2;
    let mean = |errors: &[f32]| errors.iter().sum::<f32>() / (2 * half) as f32;
    (soft, [mean(&errors[..half]), mean(&errors[half..])])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn identifiers_follow_table_11_3() {
        let ids: Vec<u8> = references().map(identifier).collect();
        let lower = [2, 1, 0, 3, 2, 1, 0, 3, 2, 1, 0];
        let upper = [0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2];
        assert_eq!(ids[..11], lower);
        assert_eq!(ids[11..], upper);
        assert_eq!(EXTENDED_REFERENCES.map(identifier), [0, 3, 2, 2, 3, 0]);
        assert_eq!(between(&references().collect::<Vec<_>>()).len(), CARRIERS);
        assert_eq!(between(&EXTENDED_REFERENCES).len(), EXTENDED_CARRIERS);
    }
}
