//! China Digital Radio (CDR, GY/T 268): from I/Q to compressed audio units.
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
//!
//! Supported: transmission mode 1, spectrum mode 9 (digital at ±150 to
//! 200 kHz), sub-frame allocation 1, QPSK, LDPC rate 3/4 without unequal
//! protection. Another configuration is reported in [`CdrInfo`], not decoded.
//!
//! The only text defined by GY/T 268.2 is the network name ([`CdrNetwork`]).
//! Programme names belong to the electronic service guide, which is detected
//! ([`CdrInfo::guide_or_data`]) but not decoded.
//!
//! The units are DRA audio (GB/T 22726). They are not decoded into sound.

mod fec;
mod front_end;
mod multiplex;
mod ofdm;
mod receiver;
#[cfg(test)]
mod tests;

pub use multiplex::CdrNetwork;
pub use receiver::{CdrConfiguration, CdrInfo, CdrReceiver, CdrUnit};
