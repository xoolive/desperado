//! Error correction, interleaving, scrambling and checksums of CDR.
//!
//! Soft values are positive for a 0 bit.

/// Generators of the rate 1/4, constraint length 7 convolutional code.
pub const GENERATORS: [u8; 4] = [0o133, 0o171, 0o145, 0o133];

/// Decodes a terminated (zero start and end) convolutional codeword. The six
/// tail bits are part of the result.
pub fn viterbi(soft: &[f32]) -> Vec<bool> {
    // The state holds the last six bits, the newest on top.
    let previous = |state: usize, branch: usize| ((state << 1) & 63) | branch;
    let mut signs = [[[0.0f32; 4]; 2]; 64];
    for (state, branches) in signs.iter_mut().enumerate() {
        for (branch, outputs) in branches.iter_mut().enumerate() {
            let word = ((state >> 5) << 6 | previous(state, branch)) as u8;
            for (sign, generator) in outputs.iter_mut().zip(GENERATORS) {
                *sign = if (word & generator).count_ones().is_multiple_of(2) {
                    1.0
                } else {
                    -1.0
                };
            }
        }
    }
    let mut metric = [-1e9f32; 64];
    metric[0] = 0.0;
    let mut decisions = Vec::with_capacity(soft.len() / 4);
    for step in soft.as_chunks::<4>().0 {
        let mut next = [0.0f32; 64];
        let mut decision = 0u64;
        for state in 0..64 {
            let score = |branch: usize| {
                metric[previous(state, branch)]
                    + signs[state][branch]
                        .iter()
                        .zip(step)
                        .map(|(s, x)| s * x)
                        .sum::<f32>()
            };
            let (zero, one) = (score(0), score(1));
            if one > zero {
                decision |= 1 << state;
            }
            next[state] = zero.max(one);
        }
        decisions.push(decision);
        metric = next;
    }
    let mut bits = vec![false; decisions.len()];
    let mut state = 0;
    for (bit, decision) in bits.iter_mut().zip(&decisions).rev() {
        *bit = state >> 5 == 1;
        state = previous(state, (decision >> state & 1) as usize);
    }
    bits
}

/// The interleaver of GY/T 268.1: transmitted item `i` is item `result[i]`.
pub fn permutation(n: usize) -> Vec<usize> {
    let size = n.next_power_of_two();
    let mut p = 0;
    (0..size)
        .map(|_| {
            let current = p;
            p = (5 * p + size / 4 - 1) % size;
            current
        })
        .filter(|&p| p < n)
        .collect()
}

pub fn deinterleave(received: &[f32]) -> Vec<f32> {
    let mut result = vec![0.0; received.len()];
    for (&to, &value) in permutation(received.len()).iter().zip(received) {
        result[to] = value;
    }
    result
}

/// The scrambling sequence, of period 4095.
pub fn scrambler() -> impl Iterator<Item = bool> {
    let mut register = 1u16; // bit k: stage k
    std::iter::repeat_with(move || {
        let stage = |k: u16| register >> k & 1;
        let (out, feedback) = (stage(11) == 1, stage(5) ^ stage(7) ^ stage(10) ^ stage(11));
        register = (register << 1 | feedback) & 0xFFF;
        out
    })
}

pub fn pack(bits: impl IntoIterator<Item = bool>) -> Vec<u8> {
    let mut bytes = Vec::new();
    for (i, bit) in bits.into_iter().enumerate() {
        if i % 8 == 0 {
            bytes.push(0);
        }
        if let Some(last) = bytes.last_mut() {
            *last |= u8::from(bit) << (7 - i % 8);
        }
    }
    bytes
}

/// CRC-6 of the system information.
pub fn crc6(bits: &[bool]) -> u8 {
    bits.iter().fold(0x3F, |crc, &bit| {
        let feedback = (crc >> 5 & 1 == 1) ^ bit;
        (crc << 1 & 0x3F) ^ if feedback { 0b10_1111 } else { 0 }
    })
}

/// CRC-8 of the audio data blocks (polynomial 0x31).
pub fn crc8(data: &[u8]) -> u8 {
    !data.iter().fold(0xFF, |crc, &byte| {
        (0..8).fold(crc ^ byte, |c, _| {
            if c & 0x80 != 0 { c << 1 ^ 0x31 } else { c << 1 }
        })
    })
}

/// CRC-32 of the multiplex and service tables (as in bzip2).
pub fn crc32(data: &[u8]) -> u32 {
    !data.iter().fold(!0u32, |crc, &byte| {
        (0..8).fold(crc ^ u32::from(byte) << 24, |c, _| {
            if c >> 31 == 1 {
                c << 1 ^ 0x04C1_1DB7
            } else {
                c << 1
            }
        })
    })
}

/// The rate 3/4 LDPC code of GY/T 268.1, annex D.4: first row of each of the
/// nine blocks of 256 rows; the others are cyclic shifts within blocks of 256
/// columns.
#[rustfmt::skip]
const LDPC_3_4: [&[u16]; 9] = [
    &[406, 735, 1782, 2284, 2796, 2894, 3465, 4400, 4631, 5315, 5975, 6594, 6972, 7168],
    &[500, 1212, 2260, 2762, 3029, 3580, 3990, 4813, 5266, 5610, 6095, 6415, 7168, 7424],
    &[476, 1267, 2033, 2304, 3070, 3345, 4333, 4606, 4626, 5487, 6123, 6425, 7424, 7680],
    &[386, 649, 1523, 2559, 3071, 3538, 3590, 4770, 5107, 5495, 5892, 6661, 7680, 7936],
    &[995, 1165, 2044, 2374, 3491, 3588, 3918, 4594, 4970, 5900, 6356, 6676, 7936, 8192],
    &[240, 993, 1645, 2202, 3456, 3828, 4010, 5012, 5123, 5973, 6327, 7123, 8192, 8448],
    &[242, 759, 1020, 2038, 2274, 3067, 3323, 3550, 4022, 4538, 4867, 5831, 6087, 6855, 8448, 8704],
    &[213, 1530, 1598, 1942, 2718, 3322, 3418, 4099, 4975, 5839, 5927, 6599, 8704, 8960],
    &[168, 305, 1509, 2815, 3326, 3555, 3909, 4194, 5190, 5829, 6096, 6343, 7111, 8960],
];

/// Layered normalised min-sum decoder.
pub struct Ldpc {
    /// The columns of each parity check.
    checks: Vec<Vec<u16>>,
}

impl Ldpc {
    pub const CODEWORD: usize = 9216;
    pub const MESSAGE: usize = 6912;
    const ITERATIONS: usize = 50;

    pub fn new() -> Self {
        let mut checks = Vec::with_capacity(Self::CODEWORD - Self::MESSAGE);
        for first in LDPC_3_4 {
            for shift in 0..256 {
                let mut row: Vec<u16> = first
                    .iter()
                    .map(|c| c / 256 * 256 + (c + shift) % 256)
                    .collect();
                // The published table lacks these 16 ones, and so does the
                // transmitted code: recordings satisfy the checks without
                // them (2 % of errors before decoding), not with them (52 %).
                let missing = checks.len() + 3374 - 1616;
                if (1616..1632).contains(&checks.len()) {
                    row.retain(|&c| usize::from(c) != missing);
                }
                checks.push(row);
            }
        }
        Self { checks }
    }

    #[cfg(test)]
    pub fn checks(&self) -> &[Vec<u16>] {
        &self.checks
    }

    /// The message bits, and whether every parity check holds.
    pub fn decode(&self, soft: &[f32]) -> (Vec<bool>, bool) {
        let mut total = soft.to_vec();
        let mut messages: Vec<Vec<f32>> = self.checks.iter().map(|r| vec![0.0; r.len()]).collect();
        let mut valid = self.is_codeword(&total);
        for _ in 0..Self::ITERATIONS {
            if valid {
                break;
            }
            for (row, old) in self.checks.iter().zip(&mut messages) {
                let (mut least, mut second, mut at, mut negative) = (f32::MAX, f32::MAX, 0, false);
                for (i, (&column, message)) in row.iter().zip(old.iter()).enumerate() {
                    let value = &mut total[usize::from(column)];
                    *value -= message;
                    negative ^= *value < 0.0;
                    let size = value.abs();
                    if size < least {
                        (second, least, at) = (least, size, i);
                    } else if size < second {
                        second = size;
                    }
                }
                for (i, (&column, message)) in row.iter().zip(old.iter_mut()).enumerate() {
                    let value = &mut total[usize::from(column)];
                    let size = 0.75 * if i == at { second } else { least };
                    *message = if negative ^ (*value < 0.0) {
                        -size
                    } else {
                        size
                    };
                    *value += *message;
                }
            }
            valid = self.is_codeword(&total);
        }
        let bits = total[..Self::MESSAGE].iter().map(|&x| x < 0.0).collect();
        (bits, valid)
    }

    fn is_codeword(&self, total: &[f32]) -> bool {
        self.checks.iter().all(|row| {
            row.iter()
                .filter(|&&c| total[usize::from(c)] < 0.0)
                .count()
                .is_multiple_of(2)
        })
    }
}
