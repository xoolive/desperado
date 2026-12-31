//! Error correction and checksums common to the digital systems.
//!
//! Soft values are positive for a 0 bit, and 0 for a bit that was not sent.

/// How a convolutional codeword starts and ends.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Ends {
    /// The state is zero at both ends. The six tail bits are in the result.
    Zero,
    /// The state is the same at both ends (tail-biting).
    Same,
}

/// Decodes a convolutional codeword of constraint length 7. `N` soft values
/// for each bit, one per generator.
pub(crate) fn viterbi<const N: usize>(generators: [u8; N], soft: &[f32], ends: Ends) -> Vec<bool> {
    /// Steps repeated around a tail-biting codeword, for the state to settle.
    const AROUND: usize = 96;
    // The state holds the last six bits, the newest on top.
    let previous = |state: usize, branch: usize| ((state << 1) & 63) | branch;
    // The branches into a state, as the outputs of the encoder.
    let word = |state: usize, branch: usize| {
        let register = ((state >> 5) << 6 | previous(state, branch)) as u8;
        generators.iter().rev().fold(0usize, |word, generator| {
            (word << 1) | ((register & generator).count_ones() as usize % 2)
        })
    };
    let words: [[usize; 2]; 64] =
        std::array::from_fn(|state| std::array::from_fn(|branch| word(state, branch)));

    let steps = soft.as_chunks::<N>().0;
    let around = if ends == Ends::Same {
        AROUND.min(steps.len())
    } else {
        0
    };
    let mut metric = [if ends == Ends::Zero { -1e9f32 } else { 0.0 }; 64];
    metric[0] = 0.0;
    let mut decisions = Vec::with_capacity(steps.len() + 2 * around);
    let extended = steps[steps.len() - around..]
        .iter()
        .chain(steps)
        .chain(&steps[..around]);
    let mut scores = vec![0.0f32; 1 << N];
    for step in extended {
        for (word, score) in scores.iter_mut().enumerate() {
            *score = step
                .iter()
                .enumerate()
                .map(|(i, x)| if word >> i & 1 == 1 { -x } else { *x })
                .sum();
        }
        let mut next = [0.0f32; 64];
        let mut decision = 0u64;
        for state in 0..64 {
            let score =
                |branch: usize| metric[previous(state, branch)] + scores[words[state][branch]];
            let (zero, one) = (score(0), score(1));
            decision |= u64::from(one > zero) << state;
            next[state] = zero.max(one);
        }
        decisions.push(decision);
        // Kept small: a codeword may be long.
        let reference = next.iter().copied().fold(f32::MIN, f32::max);
        metric = next.map(|value| value - reference);
    }
    let mut state = match ends {
        Ends::Zero => 0,
        Ends::Same => (0..64)
            .max_by(|&a, &b| metric[a].total_cmp(&metric[b]))
            .unwrap_or(0),
    };
    let mut bits = vec![false; decisions.len()];
    for (bit, decision) in bits.iter_mut().zip(&decisions).rev() {
        *bit = state >> 5 == 1;
        state = previous(state, (decision >> state & 1) as usize);
    }
    bits.truncate(around + steps.len());
    bits.drain(..around);
    bits
}

/// Bytes, their highest bit first.
pub(crate) fn pack(bits: impl IntoIterator<Item = bool>) -> Vec<u8> {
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

/// CRC-8 of the audio data, polynomial 0x31, starting from 0xFF.
pub(crate) fn crc8(data: &[u8]) -> u8 {
    data.iter().fold(0xFF, |crc, &byte| {
        (0..8).fold(crc ^ byte, |c, _| {
            if c & 0x80 != 0 { c << 1 ^ 0x31 } else { c << 1 }
        })
    })
}
