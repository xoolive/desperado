//! HD Radio as a digital companion of an FM station.

use std::collections::VecDeque;

use num_complex::Complex;

use super::{HdPacket, HdReceiver, HdSound};
use crate::digital::filter::Resampler;
use crate::digital::{DigitalReceiver, DigitalService, DigitalSystem, SOUND};

/// Packets kept for the service that may be chosen: those of a frame, 1.5 s.
const KEPT: usize = 32;

pub(crate) struct HdProgrammes {
    receiver: HdReceiver,
    service: Option<u16>,
    sound: HdSound,
    resampler: Resampler,
    /// The last packets of all programmes. A frame brings 1.5 s of sound at
    /// once: starting with the last one avoids waiting for the next.
    recent: VecDeque<HdPacket>,
    /// The service was just chosen.
    starting: bool,
}

impl HdProgrammes {
    pub fn new(sample_rate: u32, center_hz: f64, station_hz: f64) -> Result<Self, String> {
        Ok(Self {
            receiver: HdReceiver::new(sample_rate, center_hz, station_hz)?,
            service: None,
            sound: HdSound::new(),
            resampler: Resampler::new(HdSound::SAMPLE_RATE, &SOUND),
            recent: VecDeque::new(),
            starting: false,
        })
    }

    fn play(&mut self, packet: &HdPacket, queue: &mut VecDeque<[f32; 2]>) {
        if self.service != Some(u16::from(packet.programme)) {
            return;
        }
        // Left and right go through the filter as one complex signal.
        let sound = self.sound.decode(packet.data.as_deref());
        let sound: Vec<_> = sound.iter().map(|&[l, r]| Complex::new(l, r)).collect();
        let mut output = Vec::new();
        self.resampler.process(&sound, &mut output);
        queue.extend(output.iter().map(|x| [x.re, x.im]));
    }
}

impl DigitalReceiver for HdProgrammes {
    fn system(&self) -> DigitalSystem {
        DigitalSystem::Hd
    }

    fn process(&mut self, chunk: &[Complex<f32>], queue: &mut VecDeque<[f32; 2]>) {
        if std::mem::take(&mut self.starting) {
            let recent = std::mem::take(&mut self.recent);
            for packet in &recent {
                self.play(packet, queue);
            }
            self.recent = recent;
        }
        for packet in self.receiver.process(chunk) {
            self.play(&packet, queue);
            let same = |other: &&HdPacket| other.programme == packet.programme;
            if self.recent.iter().filter(same).count() >= KEPT
                && let Some(oldest) = self
                    .recent
                    .iter()
                    .position(|other| other.programme == packet.programme)
            {
                self.recent.remove(oldest);
            }
            self.recent.push_back(packet);
        }
        if !self.receiver.info().locked {
            self.recent.clear();
        }
    }

    fn select_service(&mut self, service: Option<u16>) {
        self.service = service;
        self.sound = HdSound::new();
        self.resampler = Resampler::new(HdSound::SAMPLE_RATE, &SOUND);
        self.starting = true;
    }

    fn is_locked(&self) -> bool {
        self.receiver.info().locked
    }

    fn services(&self) -> Vec<DigitalService> {
        let info = self.receiver.info();
        if info.blocks_valid == 0 || !info.is_supported() {
            return Vec::new();
        }
        // HD1 always exists; the others are announced, or heard.
        let mut numbers: Vec<u8> = std::iter::once(1)
            .chain(info.station.programmes.keys().copied())
            .chain(info.programmes.keys().copied())
            .collect();
        numbers.sort_unstable();
        numbers.dedup();
        numbers
            .into_iter()
            .map(|number| {
                let title = info.programmes.get(&number).map(|p| p.title.clone());
                let title = title.unwrap_or_default();
                let station = &info.station;
                let label = title.genre.filter(|genre| !genre.starts_with('('));
                DigitalService {
                    id: u16::from(number),
                    label: label.or_else(|| {
                        let name = station.name.clone().or_else(|| station.slogan.clone());
                        name.filter(|_| number == 1)
                    }),
                    title: title.title,
                    artist: title.artist,
                }
            })
            .collect()
    }

    fn mer_db(&self) -> f32 {
        self.receiver.info().mer_db
    }

    fn blocks(&self) -> (u32, u32) {
        let programmes = &self.receiver.info().programmes;
        programmes.values().fold((0, 0), |(all, valid), p| {
            (all + p.packets, valid + p.packets_valid)
        })
    }
}
