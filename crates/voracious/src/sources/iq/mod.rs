//! I/Q source handling for navigation signals
//!
//! This module provides unified input handling for both file and live device sources,
//! with integrated VOR and ILS Localizer demodulation and signal quality analysis.

pub mod dme;
pub mod ils_loc;
pub(crate) mod input;
pub mod vor;

pub use dme::DmeSource;
pub use ils_loc::IlsLocalizerSource;
pub use vor::VorSource;
