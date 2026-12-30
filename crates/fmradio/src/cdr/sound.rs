//! The sound of one service, from its units.

use super::{CdrUnit, DraDecoder, DraError, DraInfo};

/// Decodes the units of one service, and fills the gaps between them so that
/// the sound keeps the pace.
#[derive(Default)]
pub struct CdrSound {
    decoder: DraDecoder,
    last_time: Option<u32>,
}

impl CdrSound {
    /// Duration of a unit, in 1/22500 s.
    const UNIT: u32 = 960;
    /// Longest gap filled, in units (2 s).
    const LONGEST_GAP: u32 = 47;

    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    #[must_use]
    pub fn info(&self) -> DraInfo {
        self.decoder.info()
    }

    /// See [`DraDecoder::sample_rate`].
    #[must_use]
    pub fn sample_rate(&self) -> Option<u32> {
        self.decoder.sample_rate()
    }

    /// The samples of a unit, left and right, after those that replace the
    /// units lost since the last one. The error, if any, is that of the unit,
    /// replaced as well.
    pub fn decode(&mut self, unit: &CdrUnit) -> (Vec<[f32; 2]>, Option<DraError>) {
        let last = self.last_time.replace(unit.time);
        let elapsed = last.map_or(1, |last| unit.time.wrapping_sub(last) / Self::UNIT);
        let mut sound = Vec::new();
        if elapsed <= Self::LONGEST_GAP {
            for _ in 1..elapsed {
                sound.extend(self.decoder.conceal());
            }
        }
        let error = match self.decoder.decode(&unit.data) {
            Ok(samples) => {
                sound.extend(samples);
                None
            }
            Err(error) => {
                sound.extend(self.decoder.conceal());
                Some(error)
            }
        };
        (sound, error)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lost_units_are_replaced() {
        let unit = |time| CdrUnit {
            service: 0,
            service_id: None,
            time,
            data: Vec::new(),
        };
        let units = |sound: &mut CdrSound, time| {
            let (samples, error) = sound.decode(&unit(time));
            assert!(error.is_some());
            samples.len() / DraDecoder::SAMPLES
        };
        let mut sound = CdrSound::new();
        let start = u32::MAX - 1000;
        assert_eq!(units(&mut sound, start), 1);
        // The time wraps around.
        assert_eq!(units(&mut sound, start.wrapping_add(960)), 1);
        assert_eq!(units(&mut sound, start.wrapping_add(4 * 960)), 3);
        // Too long a gap, or another time altogether.
        assert_eq!(units(&mut sound, 10_000_000), 1);
        assert_eq!(units(&mut sound, 5_000_000), 1);
    }
}
