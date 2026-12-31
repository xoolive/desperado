//! Layer 1 (document 1011s): interleavers, convolutional codes and scrambling,
//! from the soft bits of the blocks to the bits of the logical channels.

use super::ofdm::{CARRIERS, EXTENDED_CARRIERS, SYMBOLS};
use crate::digital::fec::{self, Ends};

/// Blocks of a frame.
pub const BLOCKS: usize = 16;
/// Bits of a frame of P1 (the main programmes), of a block of PIDS (the
/// station information) and of a frame of P3 (the extended sidebands).
pub const P1_BITS: usize = 146_176;
pub const PIDS_BITS: usize = 80;
pub const P3_BITS: usize = 4_608;

const GENERATORS: [u8; 3] = [0o133, 0o171, 0o165];
/// Soft bits of a symbol and of a block.
const ROW: usize = 2 * CARRIERS;
const EXTENDED_ROW: usize = 2 * EXTENDED_CARRIERS;
const BLOCK: usize = SYMBOLS * ROW;
/// Partitions of the main sidebands in interleaving order, and columns in one.
const PARTITIONS: [usize; 20] = [
    10, 2, 18, 6, 14, 8, 16, 0, 12, 4, 11, 3, 19, 7, 15, 9, 17, 1, 13, 5,
];
const COLUMNS: usize = 36;

/// Decodes a tail-biting codeword of which the third generator is sent one time
/// in two (rate 2/5), or the second never (rate 1/2), then descrambles it.
fn decode(soft: &[f32], sent: &[usize]) -> Vec<bool> {
    let mut mother = vec![0.0; soft.len() / sent.len() * sent.len().div_ceil(3) * 3];
    let size = sent.len().div_ceil(3) * 3;
    for (group, values) in mother.chunks_mut(size).zip(soft.chunks(sent.len())) {
        for (&place, &value) in sent.iter().zip(values) {
            group[place] = value;
        }
    }
    let bits = fec::viterbi(GENERATORS, &mother, Ends::Same);
    bits.into_iter()
        .zip(scrambler())
        .map(|(a, b)| a ^ b)
        .collect()
}

const RATE_2_5: [usize; 5] = [0, 1, 2, 3, 4];
const RATE_1_2: [usize; 2] = [0, 2];

/// The scrambling sequence, x^11 + x^2 + 1.
fn scrambler() -> impl Iterator<Item = bool> {
    let mut register = 0b111_1111_1110u16; // bit k: stage k
    std::iter::repeat_with(move || {
        let out = (register >> 1 ^ register >> 10) & 1;
        register = (register << 1 | out) & 0x7FF;
        out == 1
    })
}

/// Row and column in a block, from the rank in the partition.
fn place(partition: usize, k: usize) -> usize {
    (k * 11 % 32) * ROW + partition * COLUMNS + (k * 11 + k / (32 * 9)) % COLUMNS
}

/// Decodes the main sidebands, block after block.
pub struct MainDecoder {
    /// Place of each soft bit of P1 in a frame.
    p1: Vec<u32>,
    frame: Vec<f32>,
}

impl MainDecoder {
    const P1_SOFT: usize = P1_BITS / 2 * 5;
    const PIDS_SOFT: usize = PIDS_BITS / 2 * 5;

    pub fn new() -> Self {
        let p1 = (0..Self::P1_SOFT)
            .map(|i| {
                let partition = PARTITIONS[i % 20];
                let block = (i / 20 + partition * 7) % BLOCKS;
                (block * BLOCK + place(partition, i / (20 * BLOCKS))) as u32
            })
            .collect();
        Self {
            p1,
            frame: Vec::new(),
        }
    }

    /// The station information of a block.
    pub fn station_information(soft: &[f32]) -> Vec<bool> {
        let soft: Vec<f32> = (0..Self::PIDS_SOFT)
            .map(|i| soft[Self::station_place(i)])
            .collect();
        decode(&soft, &RATE_2_5)
    }

    fn station_place(i: usize) -> usize {
        let k = i / 20 + Self::P1_SOFT / (20 * BLOCKS);
        place(PARTITIONS[i % 20], k)
    }

    /// Adds a block, and returns the bits of P1 with the last of a frame.
    pub fn add(&mut self, block: usize, soft: &[f32], contiguous: bool) -> Option<Vec<bool>> {
        if block == 0 || !contiguous {
            self.frame.clear();
        }
        if self.frame.len() != block * BLOCK {
            return None;
        }
        self.frame.extend_from_slice(soft);
        if block + 1 < BLOCKS {
            return None;
        }
        let soft: Vec<f32> = self.p1.iter().map(|&i| self.frame[i as usize]).collect();
        self.frame.clear();
        Some(decode(&soft, &RATE_2_5))
    }
}

/// Decodes the extended sidebands of mode MP3, whose interleaver spreads each
/// bit over up to 32 blocks.
pub struct ExtendedDecoder {
    /// Delay of each soft bit, by its rank in the interleaver's period.
    delays: Vec<u32>,
    /// Soft bits received since `start`, the rank of the first one from a
    /// frame's start.
    received: Vec<f32>,
    start: usize,
    /// Rank of the first soft bit of the next frame of P3; None before the
    /// first frame.
    next: Option<usize>,
}

impl ExtendedDecoder {
    const PERIOD: usize = 32 * EXTENDED_BLOCK;
    const SOFT: usize = 2 * P3_BITS;

    pub fn new() -> Self {
        let delays = (0..Self::PERIOD)
            .map(|i| {
                let size = SYMBOLS * COLUMNS;
                let partition = i / 2 % 4;
                let k = i / 8 * 2 + i % 2;
                let block = (k + partition * 7 + k / size) % 32;
                let place = (11 * k % size) / COLUMNS * EXTENDED_ROW
                    + partition * COLUMNS
                    + k * 11 % COLUMNS;
                let at = block * EXTENDED_BLOCK + place;
                ((at + Self::PERIOD - i) % Self::PERIOD) as u32
            })
            .collect();
        Self {
            delays,
            received: Vec::new(),
            start: 0,
            next: None,
        }
    }

    /// Adds a block, and returns the bits of the frames of P3 it completes.
    pub fn add(&mut self, block: usize, soft: &[f32], contiguous: bool) -> Vec<Vec<bool>> {
        if !contiguous || soft.is_empty() {
            self.next = None;
        }
        if self.next.is_none() {
            if block != 0 || soft.is_empty() {
                return Vec::new();
            }
            self.received.clear();
            self.start = 0;
            self.next = Some(0);
        }
        self.received.extend_from_slice(soft);
        let mut frames = Vec::new();
        while let Some(next) = self.next {
            let places = (next..next + Self::SOFT)
                .map(|i| i + self.delays[i % Self::PERIOD] as usize - self.start);
            let Some(soft) = places
                .map(|i| self.received.get(i).copied())
                .collect::<Option<Vec<f32>>>()
            else {
                break;
            };
            frames.push(decode(&soft, &RATE_1_2));
            let next = next + Self::SOFT;
            self.received.drain(..next - self.start);
            self.start = next;
            self.next = Some(next);
        }
        frames
    }
}

const EXTENDED_BLOCK: usize = SYMBOLS * EXTENDED_ROW;

#[cfg(test)]
pub mod tests {
    use super::*;

    fn encode(bits: &[bool], sent: &[usize]) -> Vec<bool> {
        let bits: Vec<bool> = bits.iter().zip(scrambler()).map(|(&a, b)| a ^ b).collect();
        // Tail-biting: the register starts with the last six bits.
        let last = bits[bits.len() - 6..].iter();
        let mut register = last.fold(0u8, |v, &bit| v >> 1 | u8::from(bit) << 6);
        let mother: Vec<bool> = bits
            .iter()
            .flat_map(|&bit| {
                register = register >> 1 | u8::from(bit) << 6;
                GENERATORS.map(|g| (register & g).count_ones() % 2 == 1)
            })
            .collect();
        mother
            .chunks(sent.len().div_ceil(3) * 3)
            .flat_map(|group| sent.iter().map(|&place| group[place]))
            .collect()
    }

    /// The 16 blocks of a frame, every one with the same station information.
    pub fn interleave_main(p1: &[bool], station: &[bool]) -> Vec<Vec<bool>> {
        let mut blocks = vec![vec![None; BLOCK]; BLOCKS];
        let places = MainDecoder::new().p1;
        for (bit, place) in encode(p1, &RATE_2_5).into_iter().zip(places) {
            let place = place as usize;
            assert_eq!(blocks[place / BLOCK][place % BLOCK].replace(bit), None);
        }
        let station = encode(station, &RATE_2_5);
        for block in &mut blocks {
            for (i, &bit) in station.iter().enumerate() {
                let place = MainDecoder::station_place(i);
                assert_eq!(block[place].replace(bit), None);
            }
        }
        // Every place is used once.
        let whole = |block: Vec<Option<bool>>| block.into_iter().map(Option::unwrap).collect();
        blocks.into_iter().map(whole).collect()
    }

    /// Frames of P3, spread over `count` blocks from the first; zeros around.
    pub fn interleave_extended(frames: &[Vec<bool>], count: usize) -> Vec<Vec<bool>> {
        let mut sent = vec![false; count * EXTENDED_BLOCK];
        let delays = ExtendedDecoder::new().delays;
        let bits = frames.iter().flat_map(|bits| encode(bits, &RATE_1_2));
        for (i, bit) in bits.enumerate() {
            sent[i + delays[i % delays.len()] as usize] = bit;
        }
        sent.chunks(EXTENDED_BLOCK).map(<[bool]>::to_vec).collect()
    }

    #[test]
    fn the_extended_interleaver_uses_every_place_once() {
        let delays = ExtendedDecoder::new().delays;
        let mut places: Vec<usize> = (0..delays.len())
            .map(|i| (i + delays[i] as usize) % delays.len())
            .collect();
        places.sort_unstable();
        assert!(places.into_iter().eq(0..delays.len()));
    }
}
