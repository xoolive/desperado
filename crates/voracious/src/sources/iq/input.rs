//! Common acquisition adapter for navigation decoders; shared desperado input
//! APIs stay unchanged. SDRIQ payload interpretation is container-driven.

use crate::device_uri::{build_device_source, is_device_uri};
use crate::sdriq::{SdriqReader, is_sdriq};
use desperado::{IqFormat, IqSource};
use num_complex::Complex;
use std::io::{self, Read};
use std::path::Path;

pub(crate) enum IqInput {
    Standard(Box<IqSource>),
    Sdriq(SdriqReader<Box<dyn Read + Send>>),
}

impl IqInput {
    pub(crate) fn open(
        path: &Path,
        center_hz: u32,
        rate: u32,
        chunk: usize,
        format: IqFormat,
    ) -> io::Result<Self> {
        let input = path.to_string_lossy();
        if is_device_uri(&input) {
            Ok(Self::Standard(Box::new(build_device_source(
                &input, center_hz, rate,
            )?)))
        } else if is_sdriq(path) {
            Ok(Self::Sdriq(SdriqReader::open(path, chunk)?))
        } else {
            IqSource::from_file(path, center_hz, rate, chunk, format)
                .map(|s| Self::Standard(Box::new(s)))
                .map_err(|e| io::Error::other(e.to_string()))
        }
    }

    pub(crate) fn start_unix(&self) -> Option<f64> {
        match self {
            Self::Sdriq(reader) => Some(reader.header.start_unix as f64),
            Self::Standard(_) => None,
        }
    }
}

impl Iterator for IqInput {
    type Item = io::Result<Vec<Complex<f32>>>;
    fn next(&mut self) -> Option<Self::Item> {
        match self {
            Self::Sdriq(reader) => reader.next(),
            Self::Standard(reader) => reader
                .next()
                .map(|r| r.map_err(|e| io::Error::other(e.to_string()))),
        }
    }
}
