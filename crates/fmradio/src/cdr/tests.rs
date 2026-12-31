//! A transmitter written from the standard, to test the receiver without a
//! recording: it shares the tables of the receiver, not its algorithms.

use std::f32::consts::{FRAC_1_SQRT_2, TAU};

use num_complex::Complex;
use rustfft::FftPlanner;

use super::fec::*;
use super::ofdm::*;
use super::{CdrReceiver, CdrUnit};

type C32 = Complex<f32>;

/// Deterministic noise.
struct Random(u32);

impl Random {
    fn uniform(&mut self) -> f32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        (self.0 >> 8) as f32 / (1u32 << 24) as f32
    }

    fn bit(&mut self) -> bool {
        self.uniform() < 0.5
    }

    fn gaussian(&mut self) -> f32 {
        let radius = (-2.0 * (1.0 - self.uniform()).ln()).sqrt();
        radius * (TAU * self.uniform()).cos()
    }
}

fn unpack(bytes: &[u8]) -> Vec<bool> {
    bytes
        .iter()
        .flat_map(|b| (0..8).rev().map(move |k| b >> k & 1 == 1))
        .collect()
}

fn scramble(bits: Vec<bool>) -> Vec<bool> {
    bits.into_iter()
        .zip(scrambler())
        .map(|(a, b)| a ^ b)
        .collect()
}

fn convolve(bits: &[bool]) -> Vec<bool> {
    let mut register = 0u8;
    bits.iter()
        .copied()
        .chain([false; 6])
        .flat_map(|bit| {
            register = register >> 1 | u8::from(bit) << 6;
            GENERATORS.map(|g| (register & g).count_ones() % 2 == 1)
        })
        .collect()
}

fn interleave(bits: &[bool]) -> Vec<bool> {
    permutation(bits.len()).iter().map(|&p| bits[p]).collect()
}

fn cells(bits: &[bool]) -> Vec<C32> {
    let level = |b: bool| if b { -FRAC_1_SQRT_2 } else { FRAC_1_SQRT_2 };
    bits.as_chunks::<2>()
        .0
        .iter()
        .map(|b| C32::new(level(b[0]), level(b[1])))
        .collect()
}

/// Appends the parity bits that satisfy the checks (Gaussian elimination).
fn ldpc_encode(messages: &[Vec<bool>]) -> Vec<Vec<bool>> {
    let size = Ldpc::CODEWORD - Ldpc::MESSAGE;
    let ldpc = Ldpc::new();
    // One row per check: parity columns, then the parity of each message.
    let mut rows: Vec<Vec<u64>> = ldpc
        .checks()
        .iter()
        .map(|check| {
            let mut row = vec![0u64; (size + messages.len()).div_ceil(64)];
            for &c in check {
                let c = usize::from(c);
                if c >= Ldpc::MESSAGE {
                    row[(c - Ldpc::MESSAGE) / 64] ^= 1 << ((c - Ldpc::MESSAGE) % 64);
                } else {
                    for (m, message) in messages.iter().enumerate() {
                        row[(size + m) / 64] ^= u64::from(message[c]) << ((size + m) % 64);
                    }
                }
            }
            row
        })
        .collect();
    for i in 0..size {
        let one = |row: &Vec<u64>| row[i / 64] >> (i % 64) & 1 == 1;
        let pivot = (i..size).find(|&r| one(&rows[r])).expect("invertible");
        rows.swap(i, pivot);
        let row = rows[i].clone();
        for (r, other) in rows.iter_mut().enumerate() {
            if r != i && one(other) {
                other.iter_mut().zip(&row).for_each(|(x, y)| *x ^= y);
            }
        }
    }
    messages
        .iter()
        .enumerate()
        .map(|(m, message)| {
            let parity = rows
                .iter()
                .map(|row| row[(size + m) / 64] >> ((size + m) % 64) & 1 == 1);
            message.iter().copied().chain(parity).collect()
        })
        .collect()
}

fn with_crc(mut data: Vec<u8>) -> Vec<u8> {
    let crc = crc32(&data);
    data.extend(crc.to_be_bytes());
    data
}

/// Two services, 701 and 703, on network "essai".
fn description() -> Vec<u8> {
    let services = with_crc(vec![1, 0, 14, 1, 16, 1, 4, 2, 2, 0xBD, 2, 0xBF, 0, 0]);
    let mut network = b"\x02\0\0\x01\x10CHN\0\0\0\x02\0\x01\0\xA1\xE5\x50\x05essai\0".to_vec();
    network[2] = network.len() as u8;
    let network = with_crc(network);
    let mut data = vec![0, 0x82];
    for table in [&services, &network] {
        data.extend((table.len() as u16).to_be_bytes());
    }
    data.push(crc8(&data));
    data.extend(services);
    data.extend(network);
    data.resize(106, 0xFF);
    data
}

fn multiplex_frame(units: &[Vec<CdrUnit>; 2]) -> Vec<u8> {
    let services = units.each_ref().map(|units| {
        let mut index = vec![units.len() as u8];
        for unit in units {
            index.extend((unit.data.len() as u16 + 4).to_be_bytes());
            index.push(0);
            index.extend((unit.time as u16 - 1000).to_be_bytes());
        }
        let mut audio = with_crc(index);
        for unit in units {
            let mut header = vec![0x55, 0xC0, unit.data.len() as u8];
            header.push(crc8(&header));
            audio.extend(header);
            audio.extend(&unit.data);
        }
        let mut header = vec![9, 0b1100_0000];
        header.extend(1000u32.to_be_bytes());
        header.extend(&((audio.len() as u32) << 11 | 1 << 8).to_be_bytes()[..3]);
        let mut service = with_crc(header);
        service.extend(audio);
        service
    });
    let mut header = vec![12, 16, 4, 1, 16, 2];
    for service in &services {
        header.extend(&(service.len() as u32).to_be_bytes()[1..]);
    }
    let mut frame = with_crc(header);
    frame.extend(services.concat());
    frame.resize(8640, 0xFF);
    frame
}

/// A 640 ms frame at 1632 kHz, and the next beacon.
fn transmit(units: &[Vec<CdrUnit>; 2]) -> Vec<C32> {
    const OVERSAMPLING: usize = 2;
    let pilots = pilots();
    let mut description = unpack(&description());
    description.truncate(846);
    let mut description = cells(&interleave(&convolve(&scramble(description)))).into_iter();
    let data = scramble(unpack(&multiplex_frame(units)));
    let messages: Vec<Vec<bool>> = data.chunks(Ldpc::MESSAGE).map(<[bool]>::to_vec).collect();
    let coded = cells(&ldpc_encode(&messages).concat());
    let mut data = permutation(coded.len()).into_iter().map(|p| coded[p]);

    let half = beacon_half(OVERSAMPLING);
    let mut beacon = half[(1024 - 384) * OVERSAMPLING..].to_vec();
    beacon.extend(half.repeat(2));
    let size = USEFUL * OVERSAMPLING;
    let inverse = FftPlanner::new().plan_fft_inverse(size);
    let mut signal = Vec::new();
    for index in 0..4 {
        signal.extend(&beacon);
        // Spectrum mode 9, allocation 1, QPSK, QPSK, even protection, 3/4.
        let mut information = vec![true; 42];
        for (at, length, value) in [
            (13, 6, 9),
            (19, 2, 2),
            (21, 2, index),
            (23, 2, 1),
            (25, 4, 0),
            (32, 2, 3),
        ] {
            for k in 0..length {
                information[at + k] = value >> (length - 1 - k) & 1 == 1;
            }
        }
        let crc = crc6(&information);
        information.extend((0..6).rev().map(|k| crc >> k & 1 == 1));
        let information = cells(&interleave(&convolve(&information)));
        for (symbol, pilots) in pilots.iter().enumerate() {
            let mut spectrum = vec![C32::default(); size];
            for (carrier, pilot) in pilots.iter().enumerate() {
                let cell = if let Some(pilot) = pilot {
                    *pilot
                } else if let Some(c) = INFORMATION_CARRIERS.iter().position(|&c| c == carrier) {
                    information
                        .get(symbol % 27 * 4 + c % 4)
                        .copied()
                        .unwrap_or_default()
                } else if symbol < 2 {
                    description.next().unwrap()
                } else {
                    data.next().unwrap()
                };
                let bin = carrier_frequency(carrier).rem_euclid(size as i32) as usize;
                spectrum[bin] = cell;
            }
            inverse.process(&mut spectrum);
            signal.extend(&spectrum[(USEFUL - PREFIX) * OVERSAMPLING..]);
            signal.extend(&spectrum);
        }
    }
    assert!(description.next().is_none() && data.next().is_none());
    assert_eq!(signal.len(), 4 * SUBFRAME * OVERSAMPLING);
    signal.extend(&beacon);
    signal
}

#[test]
fn a_synthetic_transmitter_gives_its_audio_units() {
    let mut random = Random(1);
    let units = [(0, 701), (1, 703)].map(|(service, id)| {
        (0..15)
            .map(|k| CdrUnit {
                service,
                service_id: Some(id),
                time: 1000 + 960 * k,
                data: (0..160).map(|_| (random.uniform() * 256.0) as u8).collect(),
            })
            .collect::<Vec<_>>()
    });
    let rate = 1_632_000.0;
    let signal = transmit(&units);
    // 100 kHz above the centre and 1144 Hz off, with an echo and noise, in
    // the middle of silence.
    let echo = C32::new(0.2, -0.3);
    let mut iq: Vec<C32> = (0..50_000).map(|_| C32::default()).collect();
    iq.extend((0..signal.len()).map(|n| {
        let x = signal[n]
            + if n < 30 {
                C32::default()
            } else {
                echo * signal[n - 30]
            };
        x * C32::cis((f64::from(TAU) * (101_144.0 * n as f64 / rate).fract()) as f32)
    }));
    iq.extend([C32::default(); 5000]);
    let power = iq.iter().map(C32::norm_sqr).sum::<f32>() / signal.len() as f32;
    // 10 dB in the 100 kHz of the signal.
    let sigma = (power / 10.0 * rate as f32 / 96_000.0 / 2.0).sqrt();
    for x in &mut iq {
        *x += C32::new(random.gaussian(), random.gaussian()) * sigma;
    }

    let mut receiver = CdrReceiver::new(1_632_000, 100.0e6, 100.1e6).unwrap();
    let mut received = Vec::new();
    for chunk in iq.chunks(16_384) {
        received.extend(receiver.process(chunk));
    }
    received.extend(receiver.finish());
    let info = receiver.info();
    assert_eq!((info.subframes, info.subframes_valid), (4, 4), "{info:?}");
    assert_eq!((info.codewords, info.codewords_valid), (10, 10));
    assert!((info.offset_hz - 1144.0).abs() < 20.0, "{info:?}");
    assert!((info.mer_db - 10.0).abs() < 2.0, "{info:?}");
    assert_eq!(info.services, [701, 703]);
    assert_eq!(info.network.as_ref().unwrap().name, "essai");
    assert_eq!(info.network.as_ref().unwrap().frequencies_hz, [106_100_000]);
    assert!(!info.guide_or_data);
    assert_eq!(received, units.concat());
}

#[test]
fn noise_is_not_a_station() {
    let mut random = Random(7);
    let iq: Vec<C32> = (0..300_000)
        .map(|_| C32::new(random.gaussian(), random.gaussian()))
        .collect();
    let mut receiver = CdrReceiver::new(816_000, 0.0, 0.0).unwrap();
    assert!(receiver.process(&iq).is_empty());
    assert_eq!(receiver.info().subframes, 0);
}

#[test]
fn a_band_too_narrow_is_refused() {
    assert!(CdrReceiver::new(1_024_000, 100.0e6, 100.4e6).is_err());
    assert!(CdrReceiver::new(1_024_000, 100.0e6, 100.3e6).is_ok());
}

#[test]
fn viterbi_corrects_noise() {
    let mut random = Random(3);
    let bits: Vec<bool> = (0..200).map(|_| random.bit()).collect();
    let soft: Vec<f32> = convolve(&bits)
        .iter()
        .map(|&b| if b { -1.0 } else { 1.0 } + 0.8 * random.gaussian())
        .collect();
    assert_eq!(viterbi(&soft)[..200], bits);
}

#[test]
fn checksums_match_their_published_check_values() {
    assert_eq!(crc32(b"123456789"), 0xFC89_1918);
    // CRC-8/NRSC-5, here inverted.
    assert_eq!(crc8(b"123456789"), !0xF7);
}
