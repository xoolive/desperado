//! DAB/DAB+ decoding: OFDM demodulation, FIC (ensemble and services), MSC,
//! DAB+ (HE-AAC) and DAB (MPEG Layer II) audio, and PAD (DLS text, MOT
//! slideshow). [`DabReceiver`] puts the chain together for one channel.

pub mod audio;
pub mod charsets;
pub mod constants;
pub mod dab_resampler;
pub mod fec;
pub mod fic;
pub mod msc;
pub mod ofdm;
pub mod pad;
pub mod receiver;

pub use receiver::{DabOutput, DabQuality, DabReceiver, DabService, Ensemble, Slide};
