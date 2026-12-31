//! CDR as a digital companion of an FM station.

use std::collections::VecDeque;

use num_complex::Complex;

use super::{CdrReceiver, CdrSound};
use crate::digital::{DigitalReceiver, DigitalService, DigitalSystem};

pub(crate) struct CdrProgrammes {
    receiver: CdrReceiver,
    service: Option<u16>,
    sound: CdrSound,
}

impl CdrProgrammes {
    pub fn new(sample_rate: u32, center_hz: f64, station_hz: f64) -> Result<Self, String> {
        Ok(Self {
            receiver: CdrReceiver::new(sample_rate, center_hz, station_hz)?,
            service: None,
            sound: CdrSound::new(),
        })
    }
}

impl DigitalReceiver for CdrProgrammes {
    fn system(&self) -> DigitalSystem {
        DigitalSystem::Cdr
    }

    fn process(&mut self, chunk: &[Complex<f32>], queue: &mut VecDeque<[f32; 2]>) {
        for unit in self.receiver.process(chunk) {
            if self.service.is_some() && unit.service_id == self.service {
                queue.extend(self.sound.decode(&unit).0);
            }
        }
    }

    fn select_service(&mut self, service: Option<u16>) {
        self.service = service;
        self.sound = CdrSound::new();
    }

    fn is_locked(&self) -> bool {
        self.receiver.info().locked
    }

    fn services(&self) -> Vec<DigitalService> {
        let service = |&id| DigitalService {
            id,
            ..DigitalService::default()
        };
        self.receiver.info().services.iter().map(service).collect()
    }

    fn mer_db(&self) -> f32 {
        self.receiver.info().mer_db
    }

    fn blocks(&self) -> (u32, u32) {
        let info = self.receiver.info();
        (info.codewords, info.codewords_valid)
    }
}
