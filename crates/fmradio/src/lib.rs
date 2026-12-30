//! Radio DSP and FM demodulation library.
//!
//! Provides building blocks for FM (Frequency Modulation) radio reception and decoding:
//! - FM demodulation (phase extraction)
//! - De-emphasis filtering for FM broadcast audio
//! - RDS (Radio Data System) decoding for station name and radiotext
//! - CDR (China Digital Radio) reception up to its compressed audio units
//! - Adaptive audio resampling for real-time streaming

pub mod cdr;
pub mod fm;
pub mod rds;
pub mod receiver;
pub mod resampler;
pub mod scan;

// Re-export main types for convenience
pub use cdr::CdrReceiver;
pub use fm::{DeemphasisFilter, PhaseExtractor};
pub use rds::{RdsDecoder, RdsParser, RdsResamplerCustom, StereoDecoderPLL};
pub use receiver::{FmOutput, FmReceiver, RdsInfo};
pub use resampler::AdaptiveResampler;
pub use scan::{Candidate, FmBand, find_stations};
