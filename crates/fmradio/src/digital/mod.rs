//! Digital radio next to an FM station, in the same channel: CDR in China, HD
//! Radio in the Americas.
//!
//! [`DigitalCompanion`] looks for either beside an FM receiver, and plays one
//! of the services in place of the FM sound when asked.

mod companion;
pub(crate) mod fec;
pub(crate) mod filter;

use std::collections::VecDeque;

use num_complex::Complex;

pub use companion::{DigitalCompanion, DigitalOutput, DigitalReception};
use filter::Band;

/// The sound of HD Radio (44.1 kHz) at the rate of the FM sound.
pub(crate) const SOUND: Band = Band {
    rate: (48_000, 1),
    center_hz: 0.0,
    half_width_hz: 20_600.0,
    length: 128.0,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DigitalSystem {
    /// China Digital Radio.
    Cdr,
    /// HD Radio.
    Hd,
}

impl DigitalSystem {
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Cdr => "CDR",
            Self::Hd => "HD Radio",
        }
    }

    /// How a service is called: `701`, `HD1`.
    #[must_use]
    pub fn service_name(self, id: u16) -> String {
        match self {
            Self::Cdr => id.to_string(),
            Self::Hd => format!("HD{id}"),
        }
    }
}

/// A programme of the digital signal.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct DigitalService {
    /// CDR: the identifier of the service. HD Radio: 1 for HD1, and so on.
    pub id: u16,
    /// The station's name for it, when broadcast (HD Radio only).
    pub label: Option<String>,
    /// What is on air, when broadcast (HD Radio only).
    pub title: Option<String>,
    pub artist: Option<String>,
}

/// What the companion needs from the receiver of each system.
pub(crate) trait DigitalReceiver: Send {
    fn system(&self) -> DigitalSystem;
    /// Adds the 48 kHz sound of the service selected to `queue`.
    fn process(&mut self, chunk: &[Complex<f32>], queue: &mut VecDeque<[f32; 2]>);
    fn select_service(&mut self, service: Option<u16>);
    /// The signal is being followed.
    fn is_locked(&self) -> bool;
    /// Empty until the signal is certain.
    fn services(&self) -> Vec<DigitalService>;
    fn mer_db(&self) -> f32;
    /// Blocks of data received since the start, and those without errors.
    fn blocks(&self) -> (u32, u32);
}
