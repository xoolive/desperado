//! The DRA core: one frame of a mono channel to 1024 samples.

use std::f64::consts::PI;
use std::sync::{Arc, LazyLock};

use num_complex::Complex;
use rustfft::{Fft, FftPlanner};

use super::DraError;
use super::tables::{CODES, LONG_BANDS, RATES, SHORT_BANDS, step};

/// Samples of a frame.
pub(super) const FRAME: usize = 1024;
/// Lines, and samples, of a short block.
const BLOCK: usize = 128;
/// Short blocks of a frame.
const BLOCKS: usize = FRAME / BLOCK;
/// Lengths of the transitions between windows.
const LONG: usize = 1024;
const SHORT: usize = 128;
const BRIEF: usize = 32;
/// Rise and fall of the windows of long blocks, by type.
const LONG_WINDOWS: [(usize, usize); 9] = [
    (LONG, LONG),
    (LONG, SHORT),
    (SHORT, LONG),
    (SHORT, SHORT),
    (LONG, BRIEF),
    (BRIEF, LONG),
    (BRIEF, BRIEF),
    (SHORT, BRIEF),
    (BRIEF, SHORT),
];
/// Quantisation steps are relative to a full scale of 2^23.
const GAIN: f64 = 32_768.0 * std::f64::consts::SQRT_2 / 8_388_608.0;

/// Indices in `CODES`.
const CLUSTER_LENGTHS: usize = 0;
const LONG_EDGES: usize = 1;
const LONG_SELECTIONS: usize = 3;
const LONG_STEPS: usize = 5;
const LONG_QUOTIENTS: usize = 7;
/// Of the code before the first one of the indices: these are selected from 1.
const LONG_INDICES: usize = 8;
const SHORT_INDICES: usize = 17;
/// The selection whose highest value announces a larger index.
const ESCAPE_SELECTION: usize = 9;
const ESCAPE: i64 = 255;

/// Binary trees of the codes: a node holds its two children, `!rank` for a
/// leaf and 0 (the root, never a child) for none.
static TREES: LazyLock<Vec<Vec<[i32; 2]>>> = LazyLock::new(|| {
    CODES
        .iter()
        .map(|code| {
            let mut tree = vec![[0; 2]];
            for (rank, &word) in code.words.iter().enumerate() {
                let mut node = 0;
                for bit in (0..word.ilog2()).rev() {
                    let side = (word >> bit & 1) as usize;
                    if bit == 0 {
                        tree[node][side] = !(rank as i32);
                    } else {
                        if tree[node][side] == 0 {
                            tree[node][side] = tree.len() as i32;
                            tree.push([0; 2]);
                        }
                        node = tree[node][side] as usize;
                    }
                }
            }
            tree
        })
        .collect()
});

struct Bits<'a> {
    data: &'a [u8],
    position: usize,
}

impl Bits<'_> {
    fn bit(&mut self) -> Result<usize, DraError> {
        let byte = self
            .data
            .get(self.position / 8)
            .ok_or(DraError::Truncated)?;
        let bit = byte >> (7 - self.position % 8) & 1;
        self.position += 1;
        Ok(usize::from(bit))
    }

    fn get(&mut self, count: usize) -> Result<usize, DraError> {
        (0..count).try_fold(0, |value, _| Ok(value << 1 | self.bit()?))
    }

    /// The rank of the next code word of code `index`.
    fn rank(&mut self, index: usize) -> Result<usize, DraError> {
        let tree = &TREES[index];
        let mut node = 0;
        loop {
            match tree[node][self.bit()?] {
                0 => return Err(DraError::Invalid("code word")),
                leaf if leaf < 0 => return Ok(!leaf as usize),
                next => node = next as usize,
            }
        }
    }
}

/// The header of a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Header {
    /// Length of the core frame, bytes: an extension may follow.
    pub length: usize,
    /// Index of the sampling rate.
    rate: usize,
    /// Bits of the header.
    bits: usize,
}

impl Header {
    pub fn parse(data: &[u8]) -> Result<Self, DraError> {
        let mut bits = Bits { data, position: 0 };
        if bits.get(16)? != 0x7FFF {
            return Err(DraError::Invalid("synchronisation word"));
        }
        let general = bits.bit()? == 1;
        let length = 4 * bits.get(if general { 13 } else { 10 })?;
        let blocks = 1 << bits.get(2)?;
        let rate = bits.get(4)?;
        let channels = bits.get(if general { 6 } else { 3 })? + 1;
        let low_frequency = bits.get(if general { 2 } else { 1 })?;
        let _auxiliary = bits.bit()?;
        if rate >= RATES.len() {
            return Err(DraError::Invalid("sampling rate"));
        }
        if channels != 1 || low_frequency != 0 || blocks != BLOCKS {
            return Err(DraError::Unsupported);
        }
        if length > data.len() {
            return Err(DraError::Truncated);
        }
        Ok(Self {
            length,
            rate,
            bits: bits.position,
        })
    }

    pub fn sample_rate(&self) -> u32 {
        RATES[self.rate]
    }
}

/// Consecutive short blocks coded together, or the only long block.
struct Cluster {
    /// First line in the frame.
    start: usize,
    blocks: usize,
    /// Ends of the runs of lines that share a code, in groups of four lines
    /// from `start`, and the code each uses (0: all lines are zero).
    edges: Vec<usize>,
    selections: Vec<usize>,
}

/// The spectrum of a frame.
struct Spectrum {
    window: usize,
    clusters: Vec<Cluster>,
    lines: Vec<f64>,
}

impl Spectrum {
    fn parse(data: &[u8], header: &Header) -> Result<Self, DraError> {
        let bits = &mut Bits {
            data: &data[..header.length],
            position: header.bits,
        };
        let window = bits.get(4)?;
        if window > 12 {
            return Err(DraError::Invalid("window type"));
        }
        let short = window >= LONG_WINDOWS.len();
        // The codes for short blocks follow those for long blocks.
        let shift = usize::from(short);

        let mut clusters = Self::clusters(bits, short)?;
        for cluster in &mut clusters {
            let index = LONG_EDGES + shift;
            let highest = CODES[index].values - 1;
            let mut last = 0;
            for _ in 0..bits.get(5)? {
                loop {
                    let value = bits.rank(index)?;
                    last += value;
                    if value != highest {
                        break;
                    }
                }
                last += 1;
                cluster.edges.push(last);
            }
        }
        for cluster in &mut clusters {
            let mut selection = 0;
            for run in 0..cluster.edges.len() {
                selection = if run == 0 {
                    bits.get(4)?
                } else {
                    // Differences from -9 to 8 but 0.
                    let value = bits.rank(LONG_SELECTIONS + shift)?;
                    (selection + value)
                        .checked_sub(if value > 8 { 8 } else { 9 })
                        .ok_or(DraError::Invalid("code selection"))?
                };
                if selection > ESCAPE_SELECTION {
                    return Err(DraError::Invalid("code selection"));
                }
                cluster.selections.push(selection);
            }
        }

        let mut lines = vec![0.0; FRAME];
        let mut width = 0;
        for cluster in &clusters {
            let mut at = cluster.start;
            for (edge, &selection) in cluster.edges.iter().zip(&cluster.selections) {
                let end = cluster.start + 4 * edge;
                let run = lines
                    .get_mut(at..end)
                    .ok_or(DraError::Invalid("run of lines"))?;
                if selection != 0 {
                    read_run(bits, run, short, selection, &mut width)?;
                }
                at = end;
            }
        }

        let bands = if short { SHORT_BANDS } else { LONG_BANDS }[header.rate];
        let index = LONG_STEPS + shift;
        let mut scale = 0;
        for cluster in &clusters {
            let Some(last) = cluster.edges.last() else {
                continue;
            };
            let top = (4 * last).div_ceil(cluster.blocks);
            for band in bands.windows(2) {
                scale = (scale + bits.rank(index)?) % CODES[index].values;
                let (low, high) = (usize::from(band[0]), usize::from(band[1]));
                let line = |edge: usize| cluster.start + cluster.blocks * edge;
                for value in &mut lines[line(low)..line(high)] {
                    *value *= step(scale);
                }
                if high >= top {
                    break;
                }
            }
        }
        Ok(Self {
            window,
            clusters,
            lines,
        })
    }

    fn clusters(bits: &mut Bits, short: bool) -> Result<Vec<Cluster>, DraError> {
        let mut sizes = Vec::new();
        if short {
            let count = bits.get(2)? + 1;
            for _ in 1..count {
                sizes.push(bits.rank(CLUSTER_LENGTHS)? + 1);
            }
            let left = BLOCKS.saturating_sub(sizes.iter().sum());
            if count > 3 || left == 0 {
                return Err(DraError::Invalid("clusters"));
            }
            sizes.push(left);
        } else {
            sizes.push(1);
        }
        let mut start = 0;
        Ok(sizes
            .into_iter()
            .map(|blocks| {
                let cluster = Cluster {
                    start,
                    blocks,
                    edges: Vec::new(),
                    selections: Vec::new(),
                };
                start += BLOCK * blocks;
                cluster
            })
            .collect())
    }
}

/// The quantisation indices of a run of lines. `width` is the size of the
/// large ones, which lasts for the frame.
fn read_run(
    bits: &mut Bits,
    run: &mut [f64],
    short: bool,
    selection: usize,
    width: &mut usize,
) -> Result<(), DraError> {
    let index = selection + if short { SHORT_INDICES } else { LONG_INDICES };
    let code = &CODES[index];
    // The code with 256 values has magnitudes, the sign follows; the others
    // are centred on zero.
    if selection != ESCAPE_SELECTION {
        let centre = (code.values / 2) as f64;
        for group in run.chunks_mut(code.dimension) {
            let mut rank = bits.rank(index)?;
            for line in group {
                *line = (rank % code.values) as f64 - centre;
                rank /= code.values;
            }
        }
        return Ok(());
    }
    let mut magnitudes = run
        .iter()
        .map(|_| Ok(bits.rank(index)? as i64))
        .collect::<Result<Vec<_>, DraError>>()?;
    if magnitudes.contains(&ESCAPE) {
        let quotients = LONG_QUOTIENTS + usize::from(short);
        *width = (*width + bits.rank(quotients)?) % CODES[quotients].values;
        for value in magnitudes.iter_mut().filter(|v| **v == ESCAPE) {
            let quotient = bits.get(*width + 1)? as i64 + 1;
            *value = ESCAPE * quotient + bits.rank(index)? as i64;
        }
    }
    for (line, value) in run.iter_mut().zip(magnitudes) {
        let negative = value != 0 && bits.bit()? == 0;
        *line = if negative { -value } else { value } as f64;
    }
    Ok(())
}

/// Inverse MDCT of `n` lines to `2n` samples, through a complex FFT.
struct Imdct {
    fft: Arc<dyn Fft<f64>>,
    before: Vec<Complex<f64>>,
    after: Vec<Complex<f64>>,
    buffer: Vec<Complex<f64>>,
}

impl Imdct {
    fn new(n: usize) -> Self {
        let origin = 0.5 + n as f64 / 2.0;
        let turn = PI / n as f64;
        Self {
            fft: FftPlanner::new().plan_fft_inverse(2 * n),
            before: (0..n)
                .map(|k| Complex::cis(turn * origin * k as f64))
                .collect(),
            after: (0..2 * n)
                .map(|t| Complex::from_polar(GAIN, turn / 2.0 * (t as f64 + origin)))
                .collect(),
            buffer: vec![Complex::default(); 2 * n],
        }
    }

    fn process(&mut self, lines: impl Iterator<Item = f64>) -> impl Iterator<Item = f64> {
        self.buffer.fill(Complex::default());
        for ((cell, line), turn) in self.buffer.iter_mut().zip(lines).zip(&self.before) {
            *cell = turn * line;
        }
        self.fft.process(&mut self.buffer);
        self.buffer.iter().zip(&self.after).map(|(v, a)| (v * a).re)
    }
}

/// A window over `2n` samples, sine transitions of `rise` and `fall` samples
/// centred in each half.
fn window(n: usize, rise: usize, fall: usize, t: usize) -> f64 {
    let (t, length) = if t < n {
        (t, rise)
    } else {
        (2 * n - 1 - t, fall)
    };
    let flat = (n - length) / 2;
    if t < flat {
        0.0
    } else if t < flat + length {
        (PI / 2.0 / length as f64 * ((t - flat) as f64 + 0.5)).sin()
    } else {
        1.0
    }
}

/// One channel, with what a frame leaves for the next.
pub(super) struct Channel {
    long: Imdct,
    short: Imdct,
    overlap: Vec<f64>,
    /// Fall of the last window.
    fall: usize,
}

impl Channel {
    pub fn new() -> Self {
        Self {
            long: Imdct::new(FRAME),
            short: Imdct::new(BLOCK),
            overlap: vec![0.0; FRAME],
            fall: LONG,
        }
    }

    /// The 1024 samples of a frame, ±32768 at full scale.
    pub fn decode(&mut self, data: &[u8], header: &Header) -> Result<Vec<f64>, DraError> {
        let spectrum = Spectrum::parse(data, header)?;
        let mut samples = std::mem::take(&mut self.overlap);
        samples.resize(2 * FRAME, 0.0);
        if let Some(&(rise, fall)) = LONG_WINDOWS.get(spectrum.window) {
            let block = self.long.process(spectrum.lines.iter().copied());
            for (t, (sample, value)) in samples.iter_mut().zip(block).enumerate() {
                *sample += value * window(FRAME, rise, fall, t);
            }
            self.fall = fall;
        } else {
            self.short_blocks(&spectrum, &mut samples);
        }
        self.overlap = samples.split_off(FRAME);
        Ok(samples)
    }

    /// What is left of the last frame, in place of a lost one.
    pub fn conceal(&mut self) -> Vec<f64> {
        self.fall = LONG;
        std::mem::replace(&mut self.overlap, vec![0.0; FRAME])
    }

    fn short_blocks(&mut self, spectrum: &Spectrum, samples: &mut [f64]) {
        let first = (FRAME - BLOCK) / 2;
        // A transient is in the first block of every cluster but the first,
        // or in the first block for some windows: brief transitions there.
        let mut transitions = [SHORT; BLOCKS + 1];
        if self.fall != LONG {
            transitions[0] = self.fall;
        }
        if matches!(spectrum.window, 11 | 12) {
            transitions[..2].fill(BRIEF);
        }
        for cluster in &spectrum.clusters[1..] {
            let block = cluster.start / BLOCK;
            transitions[block..block + 2].fill(BRIEF);
        }
        if matches!(spectrum.window, 10 | 11) {
            transitions[BLOCKS] = BRIEF;
        }
        for cluster in &spectrum.clusters {
            // The lines of the blocks of a cluster are interleaved.
            let lines = &spectrum.lines[cluster.start..][..BLOCK * cluster.blocks];
            for offset in 0..cluster.blocks {
                let index = cluster.start / BLOCK + offset;
                let (rise, fall) = (transitions[index], transitions[index + 1]);
                let block = self
                    .short
                    .process(lines.iter().skip(offset).step_by(cluster.blocks).copied());
                let at = first + BLOCK * index;
                for (t, (sample, value)) in samples[at..].iter_mut().zip(block).enumerate() {
                    *sample += value * window(BLOCK, rise, fall, t);
                }
            }
        }
        self.fall = transitions[BLOCKS];
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_are_complete_prefix_codes() {
        for code in &CODES {
            assert_eq!(
                code.values.pow(code.dimension as u32),
                code.words.len(),
                "values"
            );
            let kraft: f64 = code
                .words
                .iter()
                .map(|w| (-f64::from(w.ilog2())).exp2())
                .sum();
            assert!(kraft <= 1.0, "{kraft}");
        }
        // Every word is read back as its rank.
        for (index, code) in CODES.iter().enumerate() {
            for (rank, &word) in code.words.iter().enumerate() {
                let length = word.ilog2();
                let aligned = (word << (32 - length)).to_be_bytes();
                let mut bits = Bits {
                    data: &aligned,
                    position: 0,
                };
                assert_eq!(bits.rank(index), Ok(rank));
                assert_eq!(bits.position, length as usize);
            }
        }
    }

    #[test]
    fn imdct_matches_its_definition() {
        let n = 128;
        let lines: Vec<f64> = (0..n).map(|k| f64::from(k * k % 17) - 8.0).collect();
        let mut imdct = Imdct::new(n as usize);
        for (t, value) in imdct.process(lines.iter().copied()).enumerate() {
            let expected: f64 = lines
                .iter()
                .enumerate()
                .map(|(k, x)| {
                    let phase = (t as f64 + 0.5 + f64::from(n) / 2.0) * (k as f64 + 0.5);
                    x * (PI / f64::from(n) * phase).cos()
                })
                .sum();
            assert!((value - GAIN * expected).abs() < 1e-9);
        }
    }
}
