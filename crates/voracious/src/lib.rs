//! VOR (VHF Omnidirectional Range) and ILS (Instrument Landing System) signal decoder library
//!
//! This library provides I/Q streaming, signal processing, and decoding for VOR navigation signals
//! and ILS localizer signals.

pub mod audio;
pub mod decoders;
pub mod device_uri;
pub mod dsp_utils;
pub mod receiver;
pub mod sdriq;
pub mod sources;
pub mod timestamp_helpers;

pub use decoders::{
    VorDemodulator, VorRadial,
    error::{Error, Result},
};
pub use desperado::IqFormat;
pub use receiver::{
    DumpOptions, MultiVorSource, ReceiverConfig, ReceiverEvent, VorChannels, VorReceiver,
};
pub use sources::iq::{DmeSource, IlsLocalizerSource, VorSource};
pub use sources::wav::{WavIlsLocalizerSource, WavVorSource};
