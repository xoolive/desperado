//! Decoded audio to a WAV file, written as it comes.
//!
//! Distinct from [`crate::wav_iq`], which reads I/Q captures stored as WAV.
//! The header is completed by [`WavWriter::finish`] (or when the writer is
//! dropped), so a file whose writer was never finished still reads back.

use std::fs::File;
use std::io::{self, BufWriter};
use std::path::Path;

/// How the samples are stored.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WavFormat {
    /// Signed 16-bit PCM, samples clamped to [-1, 1].
    Pcm16,
    /// 32-bit float, samples as they are.
    Float32,
}

/// An audio WAV file: interleaved samples (left, right for stereo).
pub struct WavWriter {
    writer: hound::WavWriter<BufWriter<File>>,
    format: WavFormat,
}

impl WavWriter {
    pub fn create<P: AsRef<Path>>(
        path: P,
        sample_rate: u32,
        channels: u16,
        format: WavFormat,
    ) -> io::Result<Self> {
        let spec = hound::WavSpec {
            channels,
            sample_rate,
            bits_per_sample: match format {
                WavFormat::Pcm16 => 16,
                WavFormat::Float32 => 32,
            },
            sample_format: match format {
                WavFormat::Pcm16 => hound::SampleFormat::Int,
                WavFormat::Float32 => hound::SampleFormat::Float,
            },
        };
        let writer = hound::WavWriter::create(path, spec).map_err(io::Error::other)?;
        Ok(Self { writer, format })
    }

    /// Interleaved samples; a stereo file takes them by pairs.
    pub fn write(&mut self, samples: &[f32]) -> io::Result<()> {
        for &x in samples {
            match self.format {
                WavFormat::Pcm16 => self
                    .writer
                    .write_sample((x.clamp(-1.0, 1.0) * i16::MAX as f32).round() as i16),
                WavFormat::Float32 => self.writer.write_sample(x),
            }
            .map_err(io::Error::other)?;
        }
        Ok(())
    }

    /// The samples written per channel so far.
    pub fn duration(&self) -> u32 {
        self.writer.duration()
    }

    /// The header completed with the data's length.
    pub fn finish(self) -> io::Result<()> {
        self.writer.finalize().map_err(io::Error::other)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pcm16_stereo_reads_back() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("a.wav");
        let mut w = WavWriter::create(&path, 48_000, 2, WavFormat::Pcm16).unwrap();
        w.write(&[0.0, 0.5, -1.0, 2.0]).unwrap();
        assert_eq!(w.duration(), 2);
        w.finish().unwrap();
        let mut r = hound::WavReader::open(&path).unwrap();
        let spec = r.spec();
        assert_eq!(
            (spec.channels, spec.sample_rate, spec.bits_per_sample),
            (2, 48_000, 16)
        );
        let samples: Vec<i16> = r.samples().map(Result::unwrap).collect();
        assert_eq!(samples, vec![0, 16384, -32767, 32767]);
    }

    #[test]
    fn float32_keeps_values_and_survives_a_drop() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("b.wav");
        {
            let mut w = WavWriter::create(&path, 47_368, 1, WavFormat::Float32).unwrap();
            w.write(&[0.25, 1.5, -3.0]).unwrap();
        }
        let mut r = hound::WavReader::open(&path).unwrap();
        assert_eq!(r.spec().sample_format, hound::SampleFormat::Float);
        let samples: Vec<f32> = r.samples().map(Result::unwrap).collect();
        assert_eq!(samples, vec![0.25, 1.5, -3.0]);
    }
}
