//! China Digital Radio (CDR, GY/T 268): from I/Q to sound.
//!
//! CDR puts OFDM sidebands next to an analogue FM station, as HD Radio does,
//! with a different waveform. The chain is
//!
//! 1. front end: the two sidebands at 816 kHz, without the FM host;
//! 2. OFDM: beacon synchronisation, carrier offset, pilot equaliser;
//! 3. error correction: Viterbi, LDPC, interleaving, scrambling, checksums;
//! 4. multiplex: service list and audio units of each 640 ms frame.
//!
//! [`CdrReceiver`] runs it on chunks of any size.
//! [`DigitalCompanion`](crate::digital::DigitalCompanion) adds it to an FM
//! receiver.
//!
//! Supported: transmission mode 1, spectrum mode 9 (digital at ±150 to
//! 200 kHz), sub-frame allocation 1, QPSK, LDPC rate 3/4 without unequal
//! protection. Another configuration is reported in [`CdrInfo`], not decoded.
//!
//! The only text defined by GY/T 268.2 is the network name ([`CdrNetwork`]).
//! Programme names belong to the electronic service guide, which is detected
//! ([`CdrInfo::guide_or_data`]) but not decoded.
//!
//! The units are DRA audio (GB/T 22726) with its DRA+ extension: one
//! [`CdrSound`] per service turns them into sound.

mod dra;
mod fec;
mod multiplex;
mod ofdm;
mod programmes;
mod receiver;
mod sound;
#[cfg(test)]
mod tests;

pub use dra::{DraDecoder, DraError, DraInfo};
pub use multiplex::CdrNetwork;
pub(crate) use programmes::CdrProgrammes;
pub use receiver::{CdrConfiguration, CdrInfo, CdrReceiver, CdrUnit};
pub use sound::CdrSound;

use crate::digital::filter::Band;

/// The digital sidebands, at the rate of the demodulator.
pub(crate) const BAND: Band = Band {
    rate: (ofdm::SAMPLE_RATE, 1),
    center_hz: 174_800.0,
    half_width_hz: 28_000.0,
    length: 161.0,
};
