//! China Digital Radio next to an FM station: looked for while the station
//! plays, and one of its services in place of the FM sound when asked.

use std::collections::VecDeque;

use fmradio::cdr::{CdrReceiver, CdrSound};
use num_complex::Complex;

use crate::CdrReception;

const AUDIO_RATE: f64 = 48_000.0;
/// Without a signal, listens this long (seconds), then rests: looking for it
/// all the time would cost as much as receiving it.
const LISTEN: f64 = 5.0;
const REST: f64 = 25.0;
/// Units come in bursts, one every 640 ms: how late (seconds) a burst may be.
const MARGIN: f64 = 0.2;
/// Most sound waiting, samples: more, and the clocks have drifted.
const LONGEST_QUEUE: usize = 3 * 48_000;

/// What a chunk gave.
#[derive(Default)]
pub(crate) struct Output {
    /// 48 kHz stereo, interleaved, in place of the FM sound.
    pub audio: Option<Vec<f32>>,
    /// The signal was not found, or is lost.
    pub absent: bool,
}

pub(crate) struct Cdr {
    receiver: CdrReceiver,
    sample_rate: f64,
    center_hz: f64,
    station_hz: f64,
    /// Seconds listened without a signal, or left to rest.
    unlocked: f64,
    rest: f64,
    service: Option<u16>,
    sound: CdrSound,
    queue: VecDeque<[f32; 2]>,
    playing: bool,
    /// Seconds since the queue has had something, before playing.
    waited: f64,
    /// Samples due, the fraction kept.
    due: f64,
    codewords: (u32, u32),
    audio: Option<f32>,
}

impl Cdr {
    /// None when the band received does not hold the station's sidebands.
    pub fn new(sample_rate: u32, center_hz: f64, station_hz: f64) -> Option<Self> {
        Some(Self {
            receiver: CdrReceiver::new(sample_rate, center_hz, station_hz).ok()?,
            sample_rate: f64::from(sample_rate),
            center_hz,
            station_hz,
            unlocked: 0.0,
            rest: 0.0,
            service: None,
            sound: CdrSound::new(),
            queue: VecDeque::new(),
            playing: false,
            waited: 0.0,
            due: 0.0,
            codewords: (0, 0),
            audio: None,
        })
    }

    pub fn service(&self) -> Option<u16> {
        self.service
    }

    /// None: back to FM.
    pub fn select_service(&mut self, service: Option<u16>) {
        self.service = service;
        self.sound = CdrSound::new();
        self.silence();
    }

    fn silence(&mut self) {
        self.queue.clear();
        self.playing = false;
        self.waited = 0.0;
        self.due = 0.0;
    }

    /// The state, once a signal is found.
    pub fn reception(&self) -> Option<CdrReception> {
        let info = self.receiver.info();
        (!info.services.is_empty()).then(|| CdrReception {
            station_hz: self.station_hz,
            services: info.services.clone(),
            mer_db: (info.mer_db * 10.0).round() / 10.0,
            audio: self.audio,
            playing: self.service.filter(|_| self.playing),
        })
    }

    pub fn process(&mut self, chunk: &[Complex<f32>]) -> Output {
        let elapsed = chunk.len() as f64 / self.sample_rate;
        if self.rest > 0.0 {
            self.rest -= elapsed;
            return Output::default();
        }
        for unit in self.receiver.process(chunk) {
            if self.service.is_some() && unit.service_id == self.service {
                self.queue.extend(self.sound.decode(&unit).0);
            }
        }
        let info = self.receiver.info();
        let (total, valid) = (
            info.codewords - self.codewords.0,
            info.codewords_valid - self.codewords.1,
        );
        if total > 0 {
            self.codewords = (info.codewords, info.codewords_valid);
            let now = valid as f32 / total as f32;
            self.audio = Some(self.audio.map_or(now, |last| 0.5 * (last + now)));
        }
        self.unlocked = if info.locked {
            0.0
        } else {
            self.unlocked + elapsed
        };
        if self.unlocked > LISTEN {
            let service = self.service;
            if let Some(new) = Self::new(self.sample_rate as u32, self.center_hz, self.station_hz) {
                *self = new;
            }
            self.service = service;
            self.rest = REST;
            return Output {
                audio: None,
                absent: true,
            };
        }
        Output {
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
