//! The whole CDR chain, independent of the I/Q source.

use std::f32::consts::TAU;

use desperado::dsp::{DspBlock, rotate::Rotate};
use num_complex::Complex;

use super::BAND;
use super::fec::{Ldpc, crc6, deinterleave, pack, permutation, scrambler, viterbi};
use super::multiplex::{self, CdrNetwork};
use super::ofdm::{Cells, Demodulator, INFORMATION_CARRIERS, SYMBOLS, is_data, pilots};
use crate::digital::filter::Resampler;

/// Codewords in a 640 ms frame.
const CODEWORDS: usize = 10;
/// Symbols at the start of a sub-frame that carry the service description.
const DESCRIPTION_SYMBOLS: usize = 2;
/// Symbols that carry the system information.
const INFORMATION_SYMBOLS: usize = 54;
/// Edge of the digital sidebands, Hz from the station.
const BAND_EDGE_HZ: f64 = 200_000.0;

/// What a transmitter announces in its system information.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CdrConfiguration {
    pub spectrum_mode: u8,
    /// Arrangement of the sub-frames in time.
    pub allocation: u8,
    /// Bits per cell of the service description and of the main data: 2
    /// (QPSK), 4 (16QAM), 6 (64QAM) or 0 (reserved).
    pub description_bits: u8,
    pub data_bits: u8,
    /// LDPC rate of the main data, numerator and denominator.
    pub code_rate: (u8, u8),
    pub unequal_protection: bool,
}

impl CdrConfiguration {
    fn parse(bits: &[bool]) -> Self {
        let field = |from: usize, to: usize| {
            bits[from..to]
                .iter()
                .fold(0u8, |v, &b| v << 1 | u8::from(b))
        };
        let constellation = |index: u8| [2, 4, 6, 0][usize::from(index)];
        Self {
            spectrum_mode: field(13, 19),
            allocation: field(23, 25),
            description_bits: constellation(field(25, 27)),
            data_bits: constellation(field(27, 29)),
            code_rate: [(1, 4), (1, 3), (1, 2), (3, 4)][usize::from(field(32, 34))],
            unequal_protection: !bits[31],
        }
    }

    /// Whether this receiver can decode the services.
    #[must_use]
    pub fn is_supported(&self) -> bool {
        *self
            == Self {
                spectrum_mode: 9,
                allocation: 1,
                description_bits: 2,
                data_bits: 2,
                code_rate: (3, 4),
                unequal_protection: false,
            }
    }
}

/// State and quality of the reception since the start.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CdrInfo {
    /// The beacon is being followed.
    pub locked: bool,
    /// Offset of the transmitter from the tuned frequency, Hz.
    pub offset_hz: f32,
    /// Modulation error ratio on the pilots of the last sub-frame, dB.
    pub mer_db: f32,
    /// Sub-frames (160 ms) received, and with valid system information.
    pub subframes: u32,
    pub subframes_valid: u32,
    pub configuration: Option<CdrConfiguration>,
    /// Identifiers of the services, in the order of the multiplex.
    pub services: Vec<u16>,
    pub network: Option<CdrNetwork>,
    /// A service guide or data was seen, where programme names would be. Not
    /// decoded.
    pub guide_or_data: bool,
    /// Whole frames (640 ms), with a valid service description, and with a
    /// valid multiplex header.
    pub frames: u32,
    pub descriptions_valid: u32,
    pub multiplexes_valid: u32,
    /// LDPC codewords of the main data.
    pub codewords: u32,
    pub codewords_valid: u32,
}

/// A compressed audio unit (a DRA frame with its extension).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CdrUnit {
    /// Rank of the service in the multiplex, and its identifier once known.
    pub service: usize,
    pub service_id: Option<u16>,
    /// Presentation time, in 1/22500 s.
    pub time: u32,
    pub data: Vec<u8>,
}

/// A CDR receiver for one station within the captured band.
pub struct CdrReceiver {
    rotate: Rotate,
    front_end: Resampler,
    demodulator: Demodulator,
    decoder: FrameDecoder,
    /// Sub-frames of the current frame.
    frame: Vec<Cells>,
    /// Number of the current frame within its super-frame.
    frame_number: u8,
    info: CdrInfo,
}

impl CdrReceiver {
    /// `station_hz` and its sidebands (±200 kHz) must be within `center_hz` ±
    /// `sample_rate`/2.
    pub fn new(sample_rate: u32, center_hz: f64, station_hz: f64) -> Result<Self, String> {
        let offset = station_hz - center_hz;
        let needed = 2.0 * (offset.abs() + BAND_EDGE_HZ);
        if f64::from(sample_rate) < needed {
            return Err(format!(
                "CDR needs {needed:.0} samples per second for a station {offset:+.0} Hz from the centre, not {sample_rate}"
            ));
        }
        Ok(Self {
            rotate: Rotate::new((-f64::from(TAU) * offset / f64::from(sample_rate)) as f32),
            front_end: Resampler::new(sample_rate, &BAND),
            demodulator: Demodulator::new(),
            decoder: FrameDecoder::new(),
            frame: Vec::new(),
            frame_number: 0,
            info: CdrInfo::default(),
        })
    }

    #[must_use]
    pub fn info(&self) -> &CdrInfo {
        &self.info
    }

    /// The audio units completed by these samples.
    pub fn process(&mut self, iq: &[Complex<f32>]) -> Vec<CdrUnit> {
        let shifted = self.rotate.process(iq);
        self.front_end.process(&shifted, self.demodulator.buffer());
        self.decode(false)
    }

    /// The units left at the end of a recording.
    pub fn finish(&mut self) -> Vec<CdrUnit> {
        let silence = vec![Complex::default(); self.front_end.delay()];
        self.front_end.process(&silence, self.demodulator.buffer());
        self.decode(true)
    }

    fn decode(&mut self, last: bool) -> Vec<CdrUnit> {
        let mut units = Vec::new();
        while let Some(subframe) = self.demodulator.next_subframe(last) {
            self.info.subframes += 1;
            self.info.mer_db = -10.0 * subframe.pilot_error.max(1e-9).log10();
            if !subframe.contiguous {
                self.frame.clear();
            }
            let Some(bits) = system_information(&subframe.cells) else {
                self.frame.clear();
                continue;
            };
            self.info.subframes_valid += 1;
            let configuration = CdrConfiguration::parse(&bits);
            if self.info.configuration != Some(configuration) {
                tracing::info!(?configuration, "CDR configuration");
                if !configuration.is_supported() {
                    tracing::warn!("this CDR configuration is not supported");
                }
                self.info.configuration = Some(configuration);
                self.frame.clear();
            }
            if !configuration.is_supported() {
                continue;
            }
            let number = u8::from(bits[19]) << 1 | u8::from(bits[20]);
            let index = usize::from(bits[21]) << 1 | usize::from(bits[22]);
            if index == 0 {
                self.frame.clear();
                self.frame_number = number;
            } else if index != self.frame.len() || number != self.frame_number {
                self.frame.clear();
                continue;
            }
            self.frame.push(subframe.cells);
            if self.frame.len() == 4 {
                units.extend(self.decoder.run(&self.frame, &mut self.info));
                self.frame.clear();
            }
        }
        self.info.locked = self.demodulator.is_locked();
        self.info.offset_hz = self.demodulator.offset_hz();
        units
    }
}

/// The 48 bits of system information, when their checksum is right. They are
/// sent four times: in two halves of the sub-frame, on both sides.
fn system_information(cells: &Cells) -> Option<Vec<bool>> {
    let rows = INFORMATION_SYMBOLS / 2;
    let columns = INFORMATION_CARRIERS.len() / 2;
    let mut soft = Vec::with_capacity(4 * rows * columns);
    for row in 0..rows {
        for column in 0..columns {
            let sum: Complex<f32> = [row, row + rows]
                .iter()
                .flat_map(|&symbol| {
                    [column, column + columns].map(|c| cells[symbol][INFORMATION_CARRIERS[c]])
                })
                .sum();
            soft.extend([sum.re, sum.im]);
        }
    }
    let mut bits = viterbi(&deinterleave(&soft));
    bits.truncate(48);
    let (body, crc) = bits.split_at(42);
    let crc = crc.iter().fold(0, |v, &b| v << 1 | u8::from(b));
    (crc6(body) == crc).then_some(bits)
}

/// Decodes the services of whole 640 ms frames.
struct FrameDecoder {
    ldpc: Ldpc,
    /// Interleaver of the main data, by cell.
    permutation: Vec<usize>,
    /// Data carriers of each symbol.
    carriers: Vec<Vec<usize>>,
}

impl FrameDecoder {
    fn new() -> Self {
        let pilots = pilots();
        Self {
            ldpc: Ldpc::new(),
            permutation: permutation(CODEWORDS * Ldpc::CODEWORD / 2),
            carriers: (0..SYMBOLS)
                .map(|symbol| {
                    (0..pilots[symbol].len())
                        .filter(|&k| is_data(&pilots, symbol, k))
                        .collect()
                })
                .collect(),
        }
    }

    fn run(&self, frame: &[Cells], info: &mut CdrInfo) -> Vec<CdrUnit> {
        info.frames += 1;
        let description = self.description(frame);
        let (tables, complete) = multiplex::tables(&description);
        info.descriptions_valid += u32::from(complete);
        if let Some(services) = tables.iter().find_map(|t| multiplex::service_ids(t)) {
            info.services = services;
        }
        if let Some(network) = tables.iter().find_map(|t| multiplex::network(t)) {
            info.network = Some(network);
        }
        info.guide_or_data |= tables.iter().any(|t| multiplex::is_guide(t));
        let (data, valid) = self.main_data(frame);
        info.codewords += CODEWORDS as u32;
        info.codewords_valid += valid;
        let Some(content) = multiplex::content(&data) else {
            return Vec::new();
        };
        info.multiplexes_valid += 1;
        info.guide_or_data |= content.has_data;
        content
            .units
            .into_iter()
            .map(|unit| CdrUnit {
                service: unit.service,
                service_id: info.services.get(unit.service).copied(),
                time: unit.time,
                data: unit.data,
            })
            .collect()
    }

    /// The service description bytes, from the first symbols of each sub-frame.
    fn description(&self, frame: &[Cells]) -> Vec<u8> {
        let soft: Vec<f32> = frame
            .iter()
            .flat_map(|cells| cells.iter().zip(&self.carriers).take(DESCRIPTION_SYMBOLS))
            .flat_map(|(row, carriers)| carriers.iter().flat_map(|&k| [row[k].re, row[k].im]))
            .collect();
        let mut bits = viterbi(&deinterleave(&soft));
        bits.truncate(bits.len() - 6);
        pack(bits.into_iter().zip(scrambler()).map(|(a, b)| a ^ b))
    }

    /// The multiplex frame, and how many of its codewords are valid.
    fn main_data(&self, frame: &[Cells]) -> (Vec<u8>, u32) {
        let clip = |x: Complex<f32>| Complex::new(x.re.clamp(-3.0, 3.0), x.im.clamp(-3.0, 3.0));
        let cells = || {
            frame.iter().flat_map(|cells| {
                cells
                    .iter()
                    .zip(&self.carriers)
                    .skip(DESCRIPTION_SYMBOLS)
                    .flat_map(|(row, carriers)| carriers.iter().map(|&k| (k, clip(row[k]))))
            })
        };
        // Noise of each carrier, from the distance to the nearest point.
        let level = std::f32::consts::FRAC_1_SQRT_2;
        let mut noise = [(0.0f32, 0u32); super::ofdm::CARRIERS];
        for (k, x) in cells() {
            let point = Complex::new(level.copysign(x.re), level.copysign(x.im));
            noise[k].0 += (x - point).norm_sqr();
            noise[k].1 += 1;
        }
        let mut soft = vec![0.0; CODEWORDS * Ldpc::CODEWORD];
        for ((k, x), &to) in cells().zip(&self.permutation) {
            let weight = noise[k].1 as f32 / noise[k].0.max(1e-9);
            soft[2 * to] = weight * x.re;
            soft[2 * to + 1] = weight * x.im;
        }
        let mut valid = 0;
        let mut bits = Vec::with_capacity(CODEWORDS * Ldpc::MESSAGE);
        for codeword in soft.as_chunks::<{ Ldpc::CODEWORD }>().0 {
            let (message, ok) = self.ldpc.decode(codeword);
            bits.extend(message);
            valid += u32::from(ok);
        }
        let data = pack(bits.into_iter().zip(scrambler()).map(|(a, b)| a ^ b));
        (data, valid)
    }
}
