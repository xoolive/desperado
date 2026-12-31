//! HD Radio (NRSC-5-D, FM hybrid): from I/Q to sound.
//!
//! OFDM sidebands beside an analogue FM station, as CDR has, with a different
//! waveform. Written from the public NRSC-5-D documents. The chain is
//!
//! 1. front end: the two sidebands at 744 187.5 Hz, without the FM host;
//! 2. OFDM (`ofdm`): synchronisation on the cyclic prefix and the reference
//!    carriers, equaliser;
//! 3. layer 1 (`channels`): interleavers, Viterbi, scrambling;
//! 4. layer 2 (`transport`): audio packets of each programme, with the
//!    station information (`station`) and the titles (`titles`).
//!
//! [`HdReceiver`] runs it on chunks of any size.
//! [`DigitalCompanion`](crate::digital::DigitalCompanion) adds it to an FM
//! receiver.
//!
//! Supported: the main programmes of modes MP1, MP2, MP3 and MP11, and the
//! extended sidebands of MP3, which carry HD3 and HD4. Not the all-digital
//! modes.
//!
//! The packets are HDC, a variant of HE-AAC: one [`HdSound`] per programme
//! turns them into sound.

mod channels;
mod ofdm;
mod programmes;
mod receiver;
mod sound;
mod station;
#[cfg(test)]
mod tests;
mod titles;
mod transport;

pub(crate) use programmes::HdProgrammes;
pub use receiver::{HdInfo, HdPacket, HdProgramme, HdReceiver};
pub use sound::HdSound;
pub use station::HdStation;
pub use titles::HdTitle;

use crate::digital::filter::Band;

/// The digital sidebands with their extension (115.6 to 198.4 kHz), at the
/// rate of the demodulator.
pub(crate) const BAND: Band = Band {
    rate: ofdm::SAMPLE_RATE,
    center_hz: 158_000.0,
    half_width_hz: 50_000.0,
    length: 161.0,
};
