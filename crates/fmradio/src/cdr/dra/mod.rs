//! DRA audio (GB/T 22726) with the DRA+ extension, as CDR carries it.
//!
//! The core is a transform codec at the lower sampling rate. After it comes
//! the extension, whose payload is the one of HE-AAC v2 (spectral band
//! replication and parametric stereo): it doubles the sampling rate and turns
//! the mono core into stereo.
//!
//! Supported: a mono core with frames of 1024 samples.

mod core;
mod tables;

use std::fmt;

use self::core::{Channel, FRAME, Header};
use crate::codec::bits::BitReader;
use crate::codec::raw_data_block::IdSynEle;
use crate::codec::sbr_decoder::SbrDecoder;
use crate::codec::sbr_extension::SbrExtensionData;
use crate::codec::sbr_header::SbrHeader;

/// Why a unit gave no sound.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DraError {
    /// The unit is shorter than what it announces.
    Truncated,
    /// The named part has a forbidden value.
    Invalid(&'static str),
    /// Several channels, or shorter frames.
    Unsupported,
}

impl fmt::Display for DraError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            Self::Truncated => write!(f, "truncated DRA frame"),
            Self::Invalid(part) => write!(f, "invalid DRA frame: {part}"),
            Self::Unsupported => write!(f, "unsupported DRA channels or frame length"),
        }
    }
}

impl std::error::Error for DraError {}

/// Counters of a [`DraDecoder`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DraInfo {
    /// Units given, those with a valid core, and those with a valid extension.
    /// The first ones wait for a header sent about once a second: until then,
    /// the sound is mono and stops at a quarter of the sampling rate.
    pub units: u32,
    pub cores_valid: u32,
    pub extensions_valid: u32,
}

/// Decodes the units of one service into stereo sound.
pub struct DraDecoder {
    channel: Channel,
    /// Rate of the core, and the band replication that depends on it.
    replication: Option<(u32, SbrDecoder)>,
    header: Option<SbrHeader>,
    /// The last unit was in stereo.
    stereo: bool,
    info: DraInfo,
}

impl Default for DraDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl DraDecoder {
    /// Stereo samples per unit.
    pub const SAMPLES: usize = 2 * FRAME;

    #[must_use]
    pub fn new() -> Self {
        Self {
            channel: Channel::new(),
            replication: None,
            header: None,
            stereo: false,
            info: DraInfo::default(),
        }
    }

    #[must_use]
    pub fn info(&self) -> DraInfo {
        self.info
    }

    /// Rate of the sound, known from the first valid unit: 48 kHz for CDR.
    #[must_use]
    pub fn sample_rate(&self) -> Option<u32> {
        self.replication.as_ref().map(|(rate, _)| 2 * rate)
    }

    /// The [`Self::SAMPLES`] samples of a unit, left and right, ±1 at full
    /// scale. After an error, call [`Self::conceal`] to keep the pace.
    pub fn decode(&mut self, unit: &[u8]) -> Result<Vec<[f32; 2]>, DraError> {
        self.info.units += 1;
        let header = Header::parse(unit)?;
        let core = self.channel.decode(unit, &header)?;
        self.info.cores_valid += 1;
        let rate = header.sample_rate();
        if self.replication.as_ref().is_none_or(|(r, _)| *r != rate) {
            let decoder = SbrDecoder::new(2 * rate, 1).map_err(|_| DraError::Unsupported)?;
            self.replication = Some((rate, decoder));
            self.header = None;
            self.stereo = false;
        }
        let extension = self.extension(&unit[header.length..], 2 * rate);
        self.info.extensions_valid += u32::from(extension.is_some());
        Ok(self.replicate(&core, extension.as_ref()))
    }

    /// Sound in place of a lost unit: the end of the last one, then silence.
    pub fn conceal(&mut self) -> Vec<[f32; 2]> {
        let core = self.channel.conceal();
        self.replicate(&core, None)
    }

    /// `8 bits length | 4 bits 0 | 8 bits length | 4 bits 1 | payload`, where
    /// both lengths count the bytes after the first. The payload starts with
    /// the AAC extension type.
    fn extension(&mut self, data: &[u8], sample_rate: u32) -> Option<SbrExtensionData> {
        let (&length, data) = data.split_first()?;
        let data = data.get(..usize::from(length))?;
        let &[high, low, first, ..] = data else {
            return None;
        };
        if [high, low] != [length >> 4, length << 4 | 1] {
            return None;
        }
        let with_checksum = match first >> 4 {
            0b1101 => false,
            0b1110 => true,
            _ => return None,
        };
        let mut reader = BitReader::new(&data[2..]);
        reader.read(4).ok()?;
        let extension = SbrExtensionData::parse(
            &mut reader,
            IdSynEle::Sce,
            with_checksum,
            sample_rate,
            None,
            self.header,
        )
        .ok()?;
        self.header = Some(extension.header);
        Some(extension)
    }

    fn replicate(&mut self, core: &[f64], extension: Option<&SbrExtensionData>) -> Vec<[f32; 2]> {
        let silence = || vec![[0.0; 2]; Self::SAMPLES];
        let Some((_, decoder)) = &mut self.replication else {
            return silence();
        };
        let channels = extension
            .and_then(|extension| decoder.process_frame(extension, &[core]).ok())
            .or_else(|| decoder.upsample_frame(&[core]).ok());
        let Some(channels) = channels else {
            return silence();
        };
        // Mono until the first stereo parameters, and for that unit too: the
        // filter of the right channel is still empty, a click otherwise.
        let warm = std::mem::replace(&mut self.stereo, channels.len() == 2);
        let Some(left) = channels.first() else {
            return silence();
        };
        let right = channels.get(1).filter(|_| warm).unwrap_or(left);
        let scale = |value: f64| (value / 32_768.0) as f32;
        left.iter()
            .zip(right)
            .map(|(&l, &r)| [scale(l), scale(r)])
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Writes a frame bit by bit.
    #[derive(Default)]
    struct Writer(Vec<bool>);

    impl Writer {
        fn put(&mut self, value: u32, count: u32) {
            self.0.extend((0..count).rev().map(|k| value >> k & 1 == 1));
        }

        fn code(&mut self, index: usize, rank: usize) {
            let word = tables::CODES[index].words[rank];
            self.put(word, word.ilog2());
        }

        /// A unit of `length` bytes, the core taking all of it.
        fn unit(mut self, length: usize) -> Vec<u8> {
            assert!(self.0.len() <= 8 * length);
            self.0.resize(8 * length, false);
            self.0
                .chunks(8)
                .map(|byte| byte.iter().fold(0, |v, &b| v << 1 | u8::from(b)))
                .collect()
        }

        fn header(length: usize) -> Self {
            let mut writer = Self::default();
            writer.put(0x7FFF, 16);
            writer.put(0, 1);
            writer.put(length as u32 / 4, 10);
            writer.put(3, 2); // 8 short blocks
            writer.put(5, 4); // 24 kHz
            writer.put(0, 3 + 1 + 1); // mono
            writer
        }
    }

    /// A long block with one line, `line`, below 256.
    fn tone(line: usize) -> Vec<u8> {
        let mut writer = Writer::header(640);
        writer.put(0, 4); // long window
        writer.put(1, 5); // one run, of 64 groups of 4 lines
        writer.code(1, 63);
        writer.code(1, 0);
        writer.put(9, 4);
        for k in 0..256 {
            writer.code(17, usize::from(k == line));
        }
        writer.put(1, 1); // positive
        for band in 0..16 {
            writer.code(5, if band == 0 { 70 } else { 0 });
        }
        writer.unit(640)
    }

    #[test]
    fn a_line_is_a_tone_at_its_frequency() {
        let line = 100;
        let mut decoder = DraDecoder::new();
        let sound: Vec<f32> = (0..8)
            .flat_map(|_| decoder.decode(&tone(line)).unwrap())
            .map(|[left, right]| {
                assert_eq!(left, right);
                left
            })
            .collect();
        assert_eq!(decoder.sample_rate(), Some(48_000));
        assert_eq!(sound.len(), 8 * DraDecoder::SAMPLES);
        let power = |line: f64| {
            let (mut re, mut im) = (0.0, 0.0);
            for (t, &x) in sound.iter().enumerate().skip(2 * DraDecoder::SAMPLES) {
                let phase = std::f64::consts::PI * (line + 0.5) / 2048.0 * t as f64;
                re += f64::from(x) * phase.cos();
                im += f64::from(x) * phase.sin();
            }
            re * re + im * im
        };
        let around = |line: usize| {
            (0..9)
                .map(|k| power(line as f64 - 1.0 + f64::from(k) / 4.0))
                .fold(0.0, f64::max)
        };
        for other in [10, 50, 90, 110, 150, 300, 924] {
            assert!(around(line) > 100.0 * around(other), "line {other}");
        }
    }

    #[test]
    fn a_lost_unit_fades_then_is_silent() {
        let mut decoder = DraDecoder::new();
        assert_eq!(decoder.conceal(), vec![[0.0; 2]; DraDecoder::SAMPLES]);
        decoder.decode(&tone(40)).unwrap();
        assert!(decoder.conceal().iter().any(|s| s[0].abs() > 1e-3));
        decoder.conceal();
        assert!(decoder.conceal().iter().all(|s| s[0].abs() < 1e-6));
    }

    #[test]
    fn broken_units_are_refused() {
        let mut decoder = DraDecoder::new();
        assert_eq!(decoder.decode(&[]), Err(DraError::Truncated));
        assert_eq!(
            decoder.decode(&[0; 160]),
            Err(DraError::Invalid("synchronisation word"))
        );
        assert_eq!(decoder.decode(&tone(3)[..100]), Err(DraError::Truncated));
        assert_eq!(decoder.info().cores_valid, 0);
    }

    /// Whatever follows a valid header, no panic and finite sound: random
    /// cores, then random extensions with a valid envelope.
    #[test]
    fn noise_does_not_panic() {
        let mut state = 1u32;
        let mut random = || {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            (state >> 8) as u8
        };
        let mut decoder = DraDecoder::new();
        let mut extensions = 0;
        for round in 0..4000 {
            let mut unit = Writer::header(if round % 2 == 0 { 160 } else { 100 });
            if round % 2 == 0 {
                unit.0.resize(29, false);
            } else {
                unit.put(0, 4 + 5); // no line
            }
            let mut unit = unit.unit(160);
            let from = if round % 2 == 0 { 5 } else { 100 };
            unit[from..].fill_with(&mut random);
            if from == 100 {
                unit[100..103].copy_from_slice(&[59, 59 >> 4, (59 << 4 | 1) as u8]);
                unit[103] = 0xD0 | unit[103] & 15;
            }
            let before = decoder.info().extensions_valid;
            let sound = decoder.decode(&unit).unwrap_or_else(|_| decoder.conceal());
            extensions += decoder.info().extensions_valid - before;
            assert_eq!(sound.len(), DraDecoder::SAMPLES);
            assert!(sound.iter().flatten().all(|x| x.is_finite()));
        }
        assert!(extensions > 100, "{extensions}");
    }
}
