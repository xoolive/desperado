//! The sound of one programme, from its packets.

use crate::codec::hdc::HdcDecoder;

/// Level above which peaks are rounded: the sound of some stations goes 3 dB
/// over full scale once decoded.
const KNEE: f32 = 0.8;

/// Decodes the packets of one programme, 44.1 kHz.
#[derive(Default)]
pub struct HdSound {
    decoder: HdcDecoder,
}

impl HdSound {
    pub const SAMPLE_RATE: u32 = HdcDecoder::SAMPLE_RATE;
    /// Samples of a packet.
    pub const SAMPLES: usize = HdcDecoder::SAMPLES;

    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The samples of a packet, left and right; silence when it is damaged.
    pub fn decode(&mut self, packet: Option<&[u8]>) -> Vec<[f32; 2]> {
        let mut sound = match packet.map(|packet| self.decoder.decode(packet)) {
            Some(Ok(sound)) => sound,
            Some(Err(error)) => {
                tracing::debug!(?error, "HD Radio packet refused");
                self.decoder.conceal()
            }
            None => self.decoder.conceal(),
        };
        for sample in sound.as_flattened_mut() {
            *sample = round(*sample);
        }
        sound
    }
}

/// Keeps a sample within full scale, without a corner.
fn round(x: f32) -> f32 {
    let over = x.abs() - KNEE;
    if over <= 0.0 {
        x
    } else {
        (KNEE + (1.0 - KNEE) * (over / (1.0 - KNEE)).tanh()).copysign(x)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn peaks_are_rounded() {
        assert_eq!(round(-0.7), -0.7);
        assert!((round(0.81) - 0.81).abs() < 1e-3);
        assert!(round(1.35) < 1.0 && round(1.35) > round(1.2));
    }

    #[test]
    fn a_damaged_packet_is_silent() {
        let mut sound = HdSound::new();
        for packet in [None, Some(&[0xFF; 40][..]), Some(&[][..])] {
            assert_eq!(sound.decode(packet), vec![[0.0; 2]; HdSound::SAMPLES]);
        }
    }
}
