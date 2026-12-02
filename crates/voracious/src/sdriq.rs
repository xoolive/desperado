//! Streaming reader for the 32-byte SDRangel SDRIQ header and signed 24-bit
//! I/Q samples stored in little-endian 32-bit words. Other layouts are rejected,
//! not guessed. Zstd-compressed containers are also accepted.

use num_complex::Complex;
use std::fs::File;
use std::io::{self, BufReader, Read};
use std::path::Path;

/// Metadata from a checksum-validated SDRIQ header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SdriqHeader {
    /// Complex samples per second.
    pub sample_rate_hz: u32,
    /// RF center frequency in Hz.
    pub center_freq_hz: u32,
    /// Recording start in Unix seconds (UTC).
    pub start_unix: i64,
}

/// Whether a path names an SDRIQ container, optionally compressed with zstd.
#[must_use]
pub fn is_sdriq(path: &Path) -> bool {
    let name = path
        .file_name()
        .unwrap_or_default()
        .to_string_lossy()
        .to_ascii_lowercase();
    name.strip_suffix(".zst")
        .unwrap_or(&name)
        .ends_with(".sdriq")
}

impl SdriqHeader {
    /// Read and validate metadata without interpreting any payload samples.
    pub fn from_path(path: &Path) -> io::Result<Self> {
        Ok(SdriqReader::open(path, 1)?.header)
    }

    fn read_from(reader: &mut impl Read) -> io::Result<Self> {
        let mut bytes = [0; 32];
        reader.read_exact(&mut bytes)?;
        let u32_at = |offset| {
            u32::from_le_bytes(
                bytes[offset..offset + 4]
                    .try_into()
                    .expect("fixed header field"),
            )
        };
        if crc32fast::hash(&bytes[..28]) != u32_at(28) {
            return Err(invalid("SDRIQ header checksum mismatch"));
        }
        if u32_at(20) != 24 || u32_at(24) != 0 {
            return Err(io::Error::new(
                io::ErrorKind::Unsupported,
                "Only SDRIQ 24-bit samples in 32-bit words with the 32-byte header are supported",
            ));
        }
        let rate = u32_at(0);
        let center = u64::from_le_bytes(bytes[4..12].try_into().expect("fixed header field"));
        let start = i64::from_le_bytes(bytes[12..20].try_into().expect("fixed header field"));
        if rate == 0 || center == 0 || center > u32::MAX as u64 || start < 0 {
            return Err(invalid("Invalid SDRIQ rate, center frequency or UTC start"));
        }
        Ok(Self {
            sample_rate_hz: rate,
            center_freq_hz: center as u32,
            start_unix: start,
        })
    }
}

/// Chunked, bounded-memory SDRIQ reader. A malformed tail or read error is
/// emitted once, then the iterator terminates.
pub struct SdriqReader<R> {
    /// Validated metadata; the reader is positioned after this header.
    pub header: SdriqHeader,
    reader: R,
    chunk_bytes: usize,
    finished: bool,
}

impl SdriqReader<Box<dyn Read + Send>> {
    /// Open a container, transparently decompressing a trailing `.zst`.
    pub fn open(path: &Path, chunk_samples: usize) -> io::Result<Self> {
        let file = File::open(path)?;
        let reader: Box<dyn Read + Send> = if path
            .extension()
            .is_some_and(|s| s.eq_ignore_ascii_case("zst"))
        {
            Box::new(zstd::stream::read::Decoder::new(file)?)
        } else {
            Box::new(BufReader::new(file))
        };
        Self::new(reader, chunk_samples)
    }
}

impl<R: Read> SdriqReader<R> {
    /// Read a header and initialize a reader with the given complex chunk size.
    pub fn new(mut reader: R, chunk_samples: usize) -> io::Result<Self> {
        let chunk_bytes = chunk_samples
            .checked_mul(8)
            .filter(|&n| n > 0)
            .ok_or_else(|| {
                io::Error::new(io::ErrorKind::InvalidInput, "Invalid SDRIQ chunk size")
            })?;
        let header = SdriqHeader::read_from(&mut reader)?;
        Ok(Self {
            header,
            reader,
            chunk_bytes,
            finished: false,
        })
    }
}

impl<R: Read> Iterator for SdriqReader<R> {
    type Item = io::Result<Vec<Complex<f32>>>;

    fn next(&mut self) -> Option<Self::Item> {
        if self.finished {
            return None;
        }
        let mut bytes = vec![0; self.chunk_bytes];
        let mut used = 0;
        while used < bytes.len() {
            match self.reader.read(&mut bytes[used..]) {
                Ok(0) => {
                    self.finished = true;
                    break;
                }
                Ok(n) => used += n,
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) => {
                    self.finished = true;
                    return Some(Err(e));
                }
            }
        }
        if used == 0 {
            return None;
        }
        if !used.is_multiple_of(8) {
            self.finished = true;
            return Some(Err(io::Error::new(
                io::ErrorKind::UnexpectedEof,
                "Truncated SDRIQ I/Q pair",
            )));
        }
        let mut samples = Vec::with_capacity(used / 8);
        for pair in bytes[..used].as_chunks::<8>().0 {
            let i = i32::from_le_bytes(pair[..4].try_into().expect("fixed sample field"));
            let q = i32::from_le_bytes(pair[4..].try_into().expect("fixed sample field"));
            if !(-8_388_608..=8_388_607).contains(&i) || !(-8_388_608..=8_388_607).contains(&q) {
                self.finished = true;
                return Some(Err(invalid(
                    "SDRIQ sample exceeds declared signed 24-bit range",
                )));
            }
            samples.push(Complex::new(i as f32 / 8_388_608.0, q as f32 / 8_388_608.0));
        }
        Some(Ok(samples))
    }
}

fn invalid(message: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    fn fixture() -> Vec<u8> {
        let mut bytes = Vec::new();
        bytes.extend(384000_u32.to_le_bytes());
        bytes.extend(115200000_u64.to_le_bytes());
        bytes.extend(1606139016_i64.to_le_bytes());
        bytes.extend(24_u32.to_le_bytes());
        bytes.extend(0_u32.to_le_bytes());
        // Independent known CRC, checked against the real capture and zlib.
        bytes.extend(0xa5562943_u32.to_le_bytes());
        for value in [-8388608_i32, 8388607, -1, 0, 123, -456] {
            bytes.extend(value.to_le_bytes());
        }
        bytes
    }

    #[test]
    fn metadata_normalization_and_short_final_chunk() {
        let mut reader = SdriqReader::new(Cursor::new(fixture()), 2).unwrap();
        assert_eq!(
            reader.header,
            SdriqHeader {
                sample_rate_hz: 384000,
                center_freq_hz: 115200000,
                start_unix: 1606139016
            }
        );
        let first = reader.next().unwrap().unwrap();
        assert_eq!(
            first,
            vec![
                Complex::new(-1.0, 8388607.0 / 8388608.0),
                Complex::new(-1.0 / 8388608.0, 0.0)
            ]
        );
        assert_eq!(reader.next().unwrap().unwrap().len(), 1);
        assert!(reader.next().is_none());
    }

    #[test]
    fn corrupt_unsupported_and_truncated_headers_fail() {
        let mut bytes = fixture();
        bytes[0] ^= 1;
        assert!(SdriqReader::new(Cursor::new(bytes), 1).is_err());
        let mut bytes = fixture();
        bytes[20] = 16;
        let crc = crc32fast::hash(&bytes[..28]);
        bytes[28..32].copy_from_slice(&crc.to_le_bytes());
        assert!(SdriqReader::new(Cursor::new(bytes), 1).is_err());
        assert!(SdriqReader::new(Cursor::new(vec![0; 31]), 1).is_err());
        assert!(SdriqReader::new(Cursor::new(fixture()), 0).is_err());
    }

    #[test]
    fn invalid_header_metadata_is_rejected_even_with_a_valid_checksum() {
        let changes: [(usize, Vec<u8>); 4] = [
            (0, 0_u32.to_le_bytes().to_vec()),
            (4, 0_u64.to_le_bytes().to_vec()),
            (4, (u32::MAX as u64 + 1).to_le_bytes().to_vec()),
            (12, (-1_i64).to_le_bytes().to_vec()),
        ];
        for (offset, value) in changes {
            let mut bytes = fixture();
            bytes[offset..offset + value.len()].copy_from_slice(&value);
            let crc = crc32fast::hash(&bytes[..28]);
            bytes[28..32].copy_from_slice(&crc.to_le_bytes());
            assert!(SdriqReader::new(Cursor::new(bytes), 1).is_err());
        }
        assert!(is_sdriq(Path::new("capture.SDRIQ.ZST")));
        assert!(!is_sdriq(Path::new("capture.raw.zst")));
    }

    #[test]
    fn malformed_payload_fails_once() {
        let mut bytes = fixture();
        bytes.pop();
        let mut reader = SdriqReader::new(Cursor::new(bytes), 8).unwrap();
        assert!(reader.next().unwrap().is_err());
        assert!(reader.next().is_none());
        let mut bytes = fixture();
        bytes[32..36].copy_from_slice(&i32::MAX.to_le_bytes());
        assert!(
            SdriqReader::new(Cursor::new(bytes), 8)
                .unwrap()
                .next()
                .unwrap()
                .is_err()
        );
    }

    #[test]
    fn zstd_and_plain_payload_match() {
        let plain = fixture();
        let compressed = zstd::stream::encode_all(Cursor::new(&plain), 1).unwrap();
        let decompressed = zstd::stream::read::Decoder::new(Cursor::new(compressed)).unwrap();
        let a: Vec<_> = SdriqReader::new(Cursor::new(plain), 2)
            .unwrap()
            .map(Result::unwrap)
            .collect();
        let b: Vec<_> = SdriqReader::new(decompressed, 2)
            .unwrap()
            .map(Result::unwrap)
            .collect();
        assert_eq!(a, b);
    }
}
