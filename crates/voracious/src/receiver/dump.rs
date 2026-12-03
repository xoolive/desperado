//! What a VOR channel keeps on disk: its radials (JSONL), its AM audio
//! (WAV) and its I/Q decimated around the VOR. Every file is named so that
//! voracious reads it back:
//!
//! - `gqrx_<YYYYMMDD>_<HHMMSS>_<freq Hz>_<rate>_fc.raw`: the channel's
//!   baseband, complex float (the GQRX convention), at about 50 kS/s;
//! - `gqrx_<YYYYMMDD>_<HHMMSS>_<freq Hz>.wav`: the AM audio, mono 32-bit
//!   float at the demodulator's audio rate (about 48 kHz), carrier level
//!   included (removing it with a highpass would shift the 30 Hz);
//! - `vor_<YYYYMMDD>_<HHMMSS>_<freq Hz>.jsonl`: the radials, one per line.
//!
//! Times are UTC, those of the first sample kept.

use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};

use num_complex::Complex;

use crate::decoders::VorRadial;

/// Which files a channel keeps, and where.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct DumpOptions {
    pub directory: PathBuf,
    pub jsonl: bool,
    pub wav: bool,
    pub iq: bool,
}

impl DumpOptions {
    pub fn none() -> Self {
        Self::default()
    }

    pub fn is_empty(&self) -> bool {
        !(self.jsonl || self.wav || self.iq)
    }
}

/// The lowest rate kept for a channel's I/Q: voracious' VOR passbands need
/// 48 kS/s.
pub const MIN_IQ_RATE: u32 = 48_000;

/// The largest decimation factor dividing `sample_rate` that keeps at least
/// [`MIN_IQ_RATE`]: an integer output rate, as file names need (1.8 MS/s →
/// 36, 50 kS/s; 2.4 MS/s → 50, 48 kS/s; 2.048 MS/s → 40, 51.2 kS/s).
pub fn iq_decimation(sample_rate: u32) -> u32 {
    let most = (sample_rate / MIN_IQ_RATE).max(1);
    (1..=most)
        .rev()
        .find(|&d| sample_rate.is_multiple_of(d))
        .unwrap_or(1)
}

fn stamp(unix: f64) -> (String, String) {
    let time = chrono::DateTime::from_timestamp(unix.floor() as i64, 0).unwrap_or_default();
    (
        time.format("%Y%m%d").to_string(),
        time.format("%H%M%S").to_string(),
    )
}

/// `gqrx_<date>_<time>_<freq>_<rate>_fc.raw`.
pub fn iq_path(directory: &Path, start_unix: f64, frequency_hz: u32, rate: u32) -> PathBuf {
    let (date, time) = stamp(start_unix);
    directory.join(format!("gqrx_{date}_{time}_{frequency_hz}_{rate}_fc.raw"))
}

/// `gqrx_<date>_<time>_<freq>.wav`.
pub fn wav_path(directory: &Path, start_unix: f64, frequency_hz: u32) -> PathBuf {
    let (date, time) = stamp(start_unix);
    directory.join(format!("gqrx_{date}_{time}_{frequency_hz}.wav"))
}

/// `vor_<date>_<time>_<freq>.jsonl`.
pub fn jsonl_path(directory: &Path, start_unix: f64, frequency_hz: u32) -> PathBuf {
    let (date, time) = stamp(start_unix);
    directory.join(format!("vor_{date}_{time}_{frequency_hz}.jsonl"))
}

/// The channel's baseband, decimated, as complex float.
pub struct IqDump {
    writer: BufWriter<File>,
    factor: usize,
    /// Samples to skip before the next one kept, across chunks.
    skip: usize,
    pub path: PathBuf,
}

impl IqDump {
    pub fn create(
        directory: &Path,
        start_unix: f64,
        frequency_hz: u32,
        sample_rate: u32,
    ) -> io::Result<Self> {
        let factor = iq_decimation(sample_rate);
        let path = iq_path(directory, start_unix, frequency_hz, sample_rate / factor);
        Ok(Self {
            writer: BufWriter::with_capacity(1 << 20, File::create(&path)?),
            factor: factor as usize,
            skip: 0,
            path,
        })
    }

    /// `baseband`: lowpass filtered at ±20 kHz, so keeping one sample in
    /// `factor` (≥ 48 kS/s) does not alias.
    pub fn write(&mut self, baseband: &[Complex<f32>]) -> io::Result<()> {
        let mut bytes = Vec::with_capacity(baseband.len() / self.factor * 8 + 8);
        let mut k = self.skip;
        while k < baseband.len() {
            bytes.extend_from_slice(&baseband[k].re.to_le_bytes());
            bytes.extend_from_slice(&baseband[k].im.to_le_bytes());
            k += self.factor;
        }
        self.skip = k - baseband.len();
        self.writer.write_all(&bytes)
    }

    pub fn finish(mut self) -> io::Result<()> {
        self.writer.flush()
    }
}

/// The AM audio as decoded, as 32-bit float. The carrier level stays: a
/// highpass removing it (0.5 s) would advance the variable 30 Hz by 0.6°,
/// and every radial read back with it.
pub struct WavDump {
    writer: hound::WavWriter<BufWriter<File>>,
    pub path: PathBuf,
}

impl WavDump {
    pub fn create(
        directory: &Path,
        start_unix: f64,
        frequency_hz: u32,
        audio_rate: f64,
    ) -> io::Result<Self> {
        let path = wav_path(directory, start_unix, frequency_hz);
        let spec = hound::WavSpec {
            channels: 1,
            // 1.8 MS/s / 38 = 47368.4 Hz: 9 ppm off, 30 Hz becomes 30.0003 Hz.
            sample_rate: audio_rate.round() as u32,
            bits_per_sample: 32,
            sample_format: hound::SampleFormat::Float,
        };
        let writer = hound::WavWriter::create(&path, spec).map_err(io::Error::other)?;
        Ok(Self { writer, path })
    }

    pub fn write(&mut self, audio: &[f64]) -> io::Result<()> {
        for &x in audio {
            self.writer
                .write_sample(x as f32)
                .map_err(io::Error::other)?;
        }
        Ok(())
    }

    pub fn finish(self) -> io::Result<()> {
        self.writer.finalize().map_err(io::Error::other)
    }
}

/// The radials, flushed line by line so that a live file can be followed.
pub struct JsonlDump {
    writer: BufWriter<File>,
    pub path: PathBuf,
}

impl JsonlDump {
    pub fn create(directory: &Path, start_unix: f64, frequency_hz: u32) -> io::Result<Self> {
        let path = jsonl_path(directory, start_unix, frequency_hz);
        Ok(Self {
            writer: BufWriter::new(File::create(&path)?),
            path,
        })
    }

    pub fn write(&mut self, radial: &VorRadial) -> io::Result<()> {
        serde_json::to_writer(&mut self.writer, radial).map_err(io::Error::other)?;
        self.writer.write_all(b"\n")?;
        self.writer.flush()
    }

    pub fn finish(mut self) -> io::Result<()> {
        self.writer.flush()
    }
}

/// A channel's open files.
#[derive(Default)]
pub struct Dumps {
    pub iq: Option<IqDump>,
    pub wav: Option<WavDump>,
    pub jsonl: Option<JsonlDump>,
}

impl Dumps {
    pub fn open(
        options: &DumpOptions,
        start_unix: f64,
        frequency_hz: u32,
        sample_rate: u32,
        audio_rate: f64,
    ) -> io::Result<Self> {
        if options.is_empty() {
            return Ok(Self::default());
        }
        std::fs::create_dir_all(&options.directory)?;
        let dir = &options.directory;
        Ok(Self {
            iq: options
                .iq
                .then(|| IqDump::create(dir, start_unix, frequency_hz, sample_rate))
                .transpose()?,
            wav: options
                .wav
                .then(|| WavDump::create(dir, start_unix, frequency_hz, audio_rate))
                .transpose()?,
            jsonl: options
                .jsonl
                .then(|| JsonlDump::create(dir, start_unix, frequency_hz))
                .transpose()?,
        })
    }

    /// The files written, for reporting.
    pub fn paths(&self) -> Vec<PathBuf> {
        [
            self.iq.as_ref().map(|d| d.path.clone()),
            self.wav.as_ref().map(|d| d.path.clone()),
            self.jsonl.as_ref().map(|d| d.path.clone()),
        ]
        .into_iter()
        .flatten()
        .collect()
    }

    pub fn finish(self) -> io::Result<()> {
        if let Some(d) = self.iq {
            d.finish()?;
        }
        if let Some(d) = self.wav {
            d.finish()?;
        }
        if let Some(d) = self.jsonl {
            d.finish()?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decimation_keeps_an_integer_rate_of_at_least_48k() {
        for (rate, factor) in [
            (1_800_000, 36),
            (2_400_000, 50),
            (2_048_000, 40),
            (1_024_000, 20),
            (384_000, 8),
            (10_000_000, 200),
            (6_000_000, 125),
            (3_000_000, 60),
            (48_000, 1),
        ] {
            assert_eq!(iq_decimation(rate), factor, "{rate}");
            assert!(rate.is_multiple_of(factor));
            assert!(rate / factor >= MIN_IQ_RATE);
        }
    }

    #[test]
    fn names_follow_the_gqrx_convention() {
        // 2025-11-07 18:25:58 UTC
        let t = 1_762_539_958.4;
        let dir = Path::new("/tmp");
        assert_eq!(
            iq_path(dir, t, 116_000_000, 50_000),
            dir.join("gqrx_20251107_182558_116000000_50000_fc.raw")
        );
        assert_eq!(
            wav_path(dir, t, 116_000_000),
            dir.join("gqrx_20251107_182558_116000000.wav")
        );
        let meta = desperado::capture::parse_capture_filename(iq_path(dir, t, 116_000_000, 50_000))
            .expect("voracious reads its own I/Q names");
        assert_eq!(meta.center_freq_hz, Some(116_000_000));
        assert_eq!(meta.sample_rate_hz, Some(50_000));
    }
}
