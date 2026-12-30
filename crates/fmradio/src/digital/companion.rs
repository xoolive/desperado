//! A digital signal next to an FM station: looked for while the station plays,
//! and one of its services in place of the FM sound when asked.

use std::collections::VecDeque;

use num_complex::Complex;

use super::{DigitalReceiver, DigitalService, DigitalSystem};
use crate::cdr::CdrProgrammes;
use crate::hd::HdProgrammes;

const AUDIO_RATE: f64 = 48_000.0;
/// Without a signal, listens this long (seconds), then rests: looking for it
/// all the time would cost as much as receiving it.
const LISTEN: f64 = 5.0;
const REST: f64 = 25.0;
/// The sound comes in bursts, one every 0.64 s (CDR) or 1.49 s (HD Radio): how
/// late (seconds) a burst may be.
const MARGIN: f64 = 0.2;
/// Most sound waiting, samples: more, and the clocks have drifted.
const LONGEST_QUEUE: usize = 4 * 48_000;

/// The digital services next to an FM station, and how they are received.
#[derive(Debug, Clone, PartialEq)]
pub struct DigitalReception {
    pub system: DigitalSystem,
    pub services: Vec<DigitalService>,
    /// Modulation error ratio, dB: about 8 for CDR and 4 for HD Radio are
    /// needed for the sound.
    pub mer_db: f32,
    /// Share of the services' data decoded lately, 0 to 1; None before the
    /// first.
    pub audio: Option<f32>,
    /// The service heard in place of FM.
    pub playing: Option<u16>,
}

impl DigitalReception {
    /// Too much of the data is lost for any sound.
    #[must_use]
    pub fn is_too_weak(&self) -> bool {
        self.audio.is_some_and(|share| share < 0.5)
    }
}

/// What a chunk gave.
#[derive(Debug, Default)]
pub struct DigitalOutput {
    /// 48 kHz stereo, interleaved, in place of the FM sound.
    pub audio: Option<Vec<f32>>,
    /// The signal was not found, or is lost.
    pub absent: bool,
}

/// Looks for CDR and HD Radio next to the FM station received from the same
/// samples, and plays one of the services in place of the FM sound. FM stays
/// until the service chosen has sound, and comes back when it has none.
pub struct DigitalCompanion {
    /// One for each system, then only that of the signal found.
    receivers: Vec<Box<dyn DigitalReceiver>>,
    sample_rate: u32,
    center_hz: f64,
    station_hz: f64,
    /// Seconds listened without a signal, or left to rest.
    unlocked: f64,
    rest: f64,
    service: Option<u16>,
    queue: VecDeque<[f32; 2]>,
    playing: bool,
    /// Seconds since the queue has had something, before playing.
    waited: f64,
    /// Samples due, the fraction kept.
    due: f64,
    blocks: (u32, u32),
    audio: Option<f32>,
}

impl DigitalCompanion {
    /// None when the band received does not hold the station's sidebands.
    #[must_use]
    pub fn new(sample_rate: u32, center_hz: f64, station_hz: f64) -> Option<Self> {
        let cdr = CdrProgrammes::new(sample_rate, center_hz, station_hz).ok()?;
        let hd = HdProgrammes::new(sample_rate, center_hz, station_hz).ok()?;
        Some(Self {
            receivers: vec![Box::new(cdr), Box::new(hd)],
            sample_rate,
            center_hz,
            station_hz,
            unlocked: 0.0,
            rest: 0.0,
            service: None,
            queue: VecDeque::new(),
            playing: false,
            waited: 0.0,
            due: 0.0,
            blocks: (0, 0),
            audio: None,
        })
    }

    /// The service chosen.
    #[must_use]
    pub fn service(&self) -> Option<u16> {
        self.service
    }

    /// Chooses a service; None goes back to FM.
    pub fn select_service(&mut self, service: Option<u16>) {
        self.service = service;
        for receiver in &mut self.receivers {
            receiver.select_service(service);
        }
        self.silence();
    }

    fn silence(&mut self) {
        self.queue.clear();
        self.playing = false;
        self.waited = 0.0;
        self.due = 0.0;
    }

    /// The state, once a signal is found.
    #[must_use]
    pub fn reception(&self) -> Option<DigitalReception> {
        let [receiver] = &self.receivers[..] else {
            return None;
        };
        Some(DigitalReception {
            system: receiver.system(),
            services: receiver.services(),
            mer_db: (receiver.mer_db() * 10.0).round() / 10.0,
            audio: self.audio,
            playing: self.service.filter(|_| self.playing),
        })
    }

    /// The samples given to the FM receiver.
    pub fn process(&mut self, chunk: &[Complex<f32>]) -> DigitalOutput {
        let elapsed = chunk.len() as f64 / f64::from(self.sample_rate);
        if self.rest > 0.0 {
            self.rest -= elapsed;
            return DigitalOutput::default();
        }
        for receiver in &mut self.receivers {
            receiver.process(chunk, &mut self.queue);
        }
        if self.receivers.len() > 1
            && let Some(found) = self.receivers.iter().position(|r| !r.services().is_empty())
        {
            self.receivers = vec![self.receivers.swap_remove(found)];
        }
        if let [receiver] = &self.receivers[..] {
            let (blocks, valid) = receiver.blocks();
            let total = blocks - self.blocks.0;
            if total > 0 {
                let now = (valid - self.blocks.1) as f32 / total as f32;
                self.blocks = (blocks, valid);
                self.audio = Some(self.audio.map_or(now, |last| 0.5 * (last + now)));
            }
        }
        self.unlocked = if self.receivers.iter().any(|r| r.is_locked()) {
            0.0
        } else {
            self.unlocked + elapsed
        };
        if self.unlocked > LISTEN {
            let service = self.service;
            if let Some(new) = Self::new(self.sample_rate, self.center_hz, self.station_hz) {
                *self = new;
            }
            self.select_service(service);
            self.rest = REST;
            return DigitalOutput {
                audio: None,
                absent: true,
            };
        }
        DigitalOutput {
            audio: self.play(elapsed),
            absent: false,
        }
    }

    /// The sound of this duration, at a steady pace; None when there is not
    /// enough, which leaves the FM sound.
    fn play(&mut self, elapsed: f64) -> Option<Vec<f32>> {
        if !self.playing {
            if self.queue.is_empty() {
                return None;
            }
            self.waited += elapsed;
            self.playing = self.waited >= MARGIN;
            if !self.playing {
                return None;
            }
        }
        self.due += elapsed * AUDIO_RATE;
        let count = self.due as usize;
        self.due -= count as f64;
        if self.queue.len() < count {
            self.silence();
            return None;
        }
        let excess = self.queue.len().saturating_sub(LONGEST_QUEUE);
        self.queue.drain(..excess);
        Some(self.queue.drain(..count).flatten().collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const RATE: u32 = 1_024_000;

    fn companion() -> DigitalCompanion {
        DigitalCompanion::new(RATE, 100e6, 100e6).unwrap()
    }

    #[test]
    fn a_band_without_the_sidebands_has_no_companion() {
        assert!(DigitalCompanion::new(256_000, 100e6, 100e6).is_none());
        assert!(DigitalCompanion::new(RATE, 100e6, 100.4e6).is_none());
    }

    /// Bursts of 640 ms come out steadily, and FM is back when they stop.
    #[test]
    fn bursts_are_played_at_a_steady_pace() {
        let mut companion = companion();
        companion.select_service(Some(701));
        let mut played = 0;
        let mut silent = Vec::new();
        for step in 0..100 {
            if step % 13 == 0 && step < 60 {
                companion
                    .queue
                    .extend(std::iter::repeat_n([0.5; 2], 13 * 2400));
            }
            match companion.play(0.05) {
                Some(audio) => {
                    assert_eq!(audio.len(), 2 * 2400);
                    played += 1;
                }
                None => silent.push(step),
            }
        }
        assert_eq!(played, 5 * 13);
        // The margin at the start, then nothing once the bursts are over.
        assert_eq!(silent[..3], [0, 1, 2]);
        assert!(silent[3..].iter().all(|&step| step >= 5 * 13 + 3));
    }

    #[test]
    fn without_a_signal_the_search_rests_and_the_choice_stays() {
        let mut companion = companion();
        companion.select_service(Some(703));
        let chunk = vec![Complex::default(); RATE as usize / 10];
        // Near the end of the search, not to receive five seconds here.
        companion.unlocked = LISTEN - 0.45;
        let absent = (0..15)
            .filter(|_| {
                let output = companion.process(&chunk);
                assert!(output.audio.is_none());
                output.absent
            })
            .count();
        assert_eq!(absent, 1);
        assert_eq!(companion.reception(), None);
        assert_eq!(companion.service(), Some(703));
    }
}
