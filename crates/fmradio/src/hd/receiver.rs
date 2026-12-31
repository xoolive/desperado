//! The whole HD Radio chain, independent of the I/Q source.

use std::collections::BTreeMap;
use std::f32::consts::TAU;

use desperado::dsp::{DspBlock, rotate::Rotate};
use num_complex::Complex;

use super::BAND;
use super::channels::{ExtendedDecoder, MainDecoder};
use super::ofdm::Demodulator;
use super::station::{HdStation, StationReader};
use super::titles::{HdTitle, TitleReader};
use super::transport::{Assembler, audio_units, payload};
use crate::digital::filter::Resampler;

/// Edge of the digital sidebands, Hz from the station.
const BAND_EDGE_HZ: f64 = 200_000.0;

/// A programme, and how it is received.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct HdProgramme {
    /// What is on air.
    pub title: HdTitle,
    pub packets: u32,
    pub packets_valid: u32,
}

/// State and quality of the reception since the start.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct HdInfo {
    pub locked: bool,
    /// Offset of the transmitter from the tuned frequency, Hz.
    pub offset_hz: f32,
    /// Modulation error ratio of the last block, on both main sidebands, dB.
    pub mer_db: f32,
    /// Primary service mode: 3 for MP3.
    pub mode: Option<u8>,
    /// Blocks (93 ms), and those with valid station information.
    pub blocks: u32,
    pub blocks_valid: u32,
    pub station: HdStation,
    /// By number: 1 for HD1.
    pub programmes: BTreeMap<u8, HdProgramme>,
}

impl HdInfo {
    /// The programmes of this mode can be received.
    #[must_use]
    pub fn is_supported(&self) -> bool {
        matches!(self.mode, Some(1 | 2 | 3 | 11))
    }
}

/// A compressed packet: 2048 samples at 44.1 kHz.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HdPacket {
    /// 1 for HD1.
    pub programme: u8,
    /// None when it was damaged.
    pub data: Option<Vec<u8>>,
}

/// An HD Radio receiver for one station within the captured band.
pub struct HdReceiver {
    rotate: Rotate,
    front_end: Resampler,
    demodulator: Demodulator,
    main: MainDecoder,
    extended: ExtendedDecoder,
    station: StationReader,
    /// What each programme keeps between two units, for each logical channel.
    programmes: BTreeMap<(Channel, u8), Programme>,
    info: HdInfo,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Channel {
    Main,
    Extended,
}

#[derive(Default)]
struct Programme {
    assembler: Assembler,
    titles: TitleReader,
}

impl HdReceiver {
    /// `station_hz` and its sidebands (±200 kHz) must be within `center_hz` ±
    /// `sample_rate`/2.
    pub fn new(sample_rate: u32, center_hz: f64, station_hz: f64) -> Result<Self, String> {
        let offset = station_hz - center_hz;
        let needed = 2.0 * (offset.abs() + BAND_EDGE_HZ);
        if f64::from(sample_rate) < needed {
            return Err(format!(
                "HD Radio needs {needed:.0} samples per second for a station {offset:+.0} Hz from the centre, not {sample_rate}"
            ));
        }
        Ok(Self {
            rotate: Rotate::new((-f64::from(TAU) * offset / f64::from(sample_rate)) as f32),
            front_end: Resampler::new(sample_rate, &BAND),
            demodulator: Demodulator::new(),
            main: MainDecoder::new(),
            extended: ExtendedDecoder::new(),
            station: StationReader::default(),
            programmes: BTreeMap::new(),
            info: HdInfo::default(),
        })
    }

    #[must_use]
    pub fn info(&self) -> &HdInfo {
        &self.info
    }

    /// The packets completed by these samples.
    pub fn process(&mut self, iq: &[Complex<f32>]) -> Vec<HdPacket> {
        let shifted = self.rotate.process(iq);
        let buffer = self.demodulator.buffer();
        let before = buffer.len();
        self.front_end.process(&shifted, buffer);
        for sample in &mut buffer[before..] {
            *sample = sample.conj();
        }
        let mut packets = Vec::new();
        while let Some(block) = self.demodulator.next_block() {
            let number = usize::from(block.control.block);
            let mode = block.control.mode;
            let error = (block.errors[0] + block.errors[1]) / 2.0;
            self.info.mer_db = -10.0 * error.max(1e-9).log10();
            if self.info.mode != Some(mode) {
                self.info.mode = Some(mode);
                tracing::info!(
                    supported = self.info.is_supported(),
                    "HD Radio, mode MP{mode}"
                );
            }
            self.info.blocks += 1;
            let information = MainDecoder::station_information(&block.main);
            if self.station.read(&information) {
                self.info.blocks_valid += 1;
                self.info.station.clone_from(&self.station.station);
            }
            if let Some(bits) = self.main.add(number, &block.main, block.contiguous) {
                self.frame(Channel::Main, &bits, &mut packets);
            }
            for bits in self.extended.add(number, &block.extended, block.contiguous) {
                self.frame(Channel::Extended, &bits, &mut packets);
            }
            if !block.contiguous {
                self.interrupt(|_| true);
            }
        }
        self.info.locked = self.demodulator.is_locked();
        self.info.offset_hz = self.demodulator.offset_hz();
        packets
    }

    /// The packets of a frame of a logical channel.
    fn frame(&mut self, channel: Channel, bits: &[bool], packets: &mut Vec<HdPacket>) {
        let units = audio_units(payload(bits));
        let seen: Vec<u8> = units.iter().map(|unit| unit.programme).collect();
        self.interrupt(|&(of, programme)| of == channel && !seen.contains(&programme));
        for unit in units {
            let state = self
                .programmes
                .entry((channel, unit.programme))
                .or_default();
            let number = unit.programme + 1;
            let programme = self.info.programmes.entry(number).or_default();
            if let Some(title) = state.titles.add(&unit.data) {
                programme.title = title;
            }
            for data in state.assembler.add(unit) {
                programme.packets += 1;
                programme.packets_valid += u32::from(data.is_some());
                packets.push(HdPacket {
                    programme: number,
                    data,
                });
            }
        }
    }

    /// Units of these programmes were lost.
    fn interrupt(&mut self, lost: impl Fn(&(Channel, u8)) -> bool) {
        for (key, programme) in &mut self.programmes {
            if lost(key) {
                programme.assembler.interrupt();
                programme.titles.interrupt();
            }
        }
    }
}
