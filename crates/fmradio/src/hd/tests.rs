//! A transmitter written from the standard, to test the receiver without a
//! recording: it shares the tables of the receiver, not its algorithms.

use std::f32::consts::{FRAC_PI_2, TAU};

use num_complex::Complex;
use rustfft::FftPlanner;

use super::channels::tests::{interleave_extended, interleave_main};
use super::channels::{BLOCKS, P1_BITS, P3_BITS, PIDS_BITS};
use super::ofdm::*;
use super::transport::tests::frame_bits;
use super::{HdPacket, HdReceiver};

type C32 = Complex<f32>;

/// Deterministic noise.
struct Random(u32);

impl Random {
    fn next(&mut self) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        self.0 >> 8
    }

    fn uniform(&mut self) -> f32 {
        self.next() as f32 / (1u32 << 24) as f32
    }

    fn gaussian(&mut self) -> f32 {
        let radius = (-2.0 * (1.0 - self.uniform()).ln()).sqrt();
        radius * (TAU * self.uniform()).cos()
    }

    fn packets(&mut self, count: usize, size: usize) -> Vec<Vec<u8>> {
        (0..count)
            .map(|_| (0..size).map(|_| self.next() as u8).collect())
            .collect()
    }
}

/// The 32 bits of the references of a block, before differential coding.
fn reference_bits(carrier: i32, block: usize, mode: u8) -> [bool; SYMBOLS] {
    let mut bits = [false; SYMBOLS];
    for (n, bit) in SYNCHRONISATION {
        bits[n] = bit;
    }
    let mut field = |from: usize, size: usize, value: usize| {
        for k in 0..size {
            bits[from + k] = value >> (size - 1 - k) & 1 == 1;
        }
        value.count_ones() % 2 == 1
    };
    let id = usize::from(identifier(carrier));
    let odd = field(10, 2, id);
    field(13, 1, usize::from(odd));
    let odd = field(16, 4, block);
    field(20, 1, usize::from(odd));
    let odd = field(25, 6, usize::from(mode));
    field(31, 1, usize::from(odd));
    bits
}

/// The sidebands of blocks of soft bits, as on the air, at the rate of the
/// demodulator. `main` and `extended`: one line for each block.
fn modulate(main: &[Vec<bool>], extended: &[Vec<bool>], mode: u8) -> Vec<C32> {
    let ifft = FftPlanner::new().plan_fft_inverse(USEFUL);
    let mut references: Vec<i32> = references().collect();
    references.extend([-337, -318, 318, 337]);
    references.sort_unstable();
    let carriers = |outside: bool| {
        references
            .windows(2)
            .filter(|pair| pair[1] - pair[0] == 19)
            .flat_map(|pair| pair[0] + 1..pair[1])
            .filter(|carrier| (carrier.abs() > 356) == outside)
            .collect::<Vec<i32>>()
    };
    let (carriers, inner) = (carriers(true), carriers(false));
    let point = |re: bool, im: bool| {
        let level = |bit: bool| if bit { 1.0 } else { -1.0 };
        C32::new(level(re), level(im))
    };
    let mut samples = vec![C32::default(); main.len() * SYMBOLS * SYMBOL + PREFIX];
    for (number, block) in main.iter().enumerate() {
        let control: Vec<_> = references
            .iter()
            .map(|&c| (c, reference_bits(c, number % BLOCKS, mode)))
            .collect();
        for n in 0..SYMBOLS {
            let mut cells = vec![C32::default(); USEFUL];
            let mut put = |carrier: i32, cell: C32| {
                cells[carrier.rem_euclid(USEFUL as i32) as usize] = cell;
            };
            for (carrier, bits) in &control {
                let sent = bits[..=n].iter().filter(|&&b| b).count() % 2 == 1;
                if mode == 3 || carrier.abs() >= 356 {
                    put(*carrier, point(sent, sent));
                }
            }
            let row = &block[n * 2 * CARRIERS..];
            for (&carrier, bits) in carriers.iter().zip(row.chunks(2)) {
                put(carrier, point(bits[0], bits[1]));
            }
            if let Some(block) = extended.get(number) {
                let row = &block[n * 2 * EXTENDED_CARRIERS..];
                for (&carrier, bits) in inner.iter().zip(row.chunks(2)) {
                    put(carrier, point(bits[0], bits[1]));
                }
            }
            ifft.process(&mut cells);
            let start = (number * SYMBOLS + n) * SYMBOL;
            for (k, sample) in samples[start..start + SYMBOL].iter_mut().enumerate() {
                let edge = |k: usize| (FRAC_PI_2 * (k as f32 + 0.5) / PREFIX as f32).sin();
                let level = match k {
                    _ if k < PREFIX => edge(k),
                    _ if k >= USEFUL => edge(SYMBOL - 1 - k),
                    _ => 1.0,
                };
                *sample += cells[k % USEFUL] * level / (USEFUL as f32).sqrt();
            }
        }
    }
    samples.iter().map(|x| x.conj()).collect()
}

/// `modulate`, offset by `offset_hz`, with noise and leading silence.
fn receive(samples: &[C32], offset_hz: f32, noise: f32) -> (HdReceiver, Vec<HdPacket>) {
    const RATE: u32 = 1_488_375;
    let mut random = Random(77);
    // Twice the rate, by a straight line: the images are out of the band.
    let ahead = samples.iter().copied().skip(1).chain([C32::default()]);
    let doubled = samples
        .iter()
        .zip(ahead)
        .flat_map(|(&a, b)| [a, (a + b) * 0.5]);
    let silence = std::iter::repeat_n(C32::default(), 12_345);
    let iq: Vec<C32> = silence
        .clone()
        .chain(doubled)
        .chain(silence)
        .enumerate()
        .map(|(n, x)| {
            let turn = f64::from(offset_hz) * n as f64 / f64::from(RATE);
            x * C32::cis(TAU * turn.fract() as f32)
                + C32::new(random.gaussian(), random.gaussian()) * noise
        })
        .collect();
    let mut receiver = HdReceiver::new(RATE, 100e6, 100e6).unwrap();
    let packets = iq
        .chunks(50_000)
        .flat_map(|chunk| receiver.process(chunk))
        .collect();
    (receiver, packets)
}

/// One frame of HD1 and HD2, and HD3 on the extended sidebands.
#[test]
fn a_synthetic_transmitter_gives_its_packets_and_texts() {
    let mut random = Random(1);
    let (hd1, hd2) = (random.packets(32, 330), random.packets(32, 180));
    let title = super::titles::tests::frame(&[(b"TIT2", "Title"), (b"TPE1", "Artist")]);
    let title = [title, vec![0x7E]].concat();
    let p1 = frame_bits(P1_BITS, &[(0, &hd1, &title), (1, &hd2, &[])]);
    // One frame of P3 every two blocks, spread over the 32 that follow.
    let hd3: Vec<_> = (0..8).map(|_| random.packets(4, 110)).collect();
    let p3: Vec<_> = hd3
        .iter()
        .map(|packets| frame_bits(P3_BITS, &[(2, packets, &[])]))
        .collect();
    let station = super::station::tests::block(1, &[(22, 5), (14, 5), (2, 5), (11, 5), (0, 2)]);
    assert_eq!(station.len(), PIDS_BITS);
    let main = [
        interleave_main(&p1, &station),
        interleave_main(&p1, &station),
        interleave_main(&p1, &station),
    ]
    .concat();
    let extended = interleave_extended(&p3, main.len());

    let samples = modulate(&main, &extended, 3);
    let (receiver, packets) = receive(&samples, -1_234.0, 0.35);
    let info = receiver.info();
    assert!(info.locked && info.mode == Some(3), "{info:?}");
    assert!((info.offset_hz + 1_234.0).abs() < 3.0, "{info:?}");
    assert!((6.0..14.0).contains(&info.mer_db), "{info:?}");
    assert_eq!(info.blocks, info.blocks_valid);
    assert_eq!(info.station.name.as_deref(), Some("WOCL"));
    assert_eq!(info.programmes[&1].title.title.as_deref(), Some("Title"));
    assert_eq!(info.programmes[&1].title.artist.as_deref(), Some("Artist"));

    let of = |programme: u8| -> Vec<&Vec<u8>> {
        packets
            .iter()
            .filter(|packet| packet.programme == programme)
            .map(|packet| packet.data.as_ref().unwrap())
            .collect()
    };
    // The first blocks went to the search: the first frame may be lost.
    for (programme, sent) in [(1, &hd1), (2, &hd2)] {
        let received = of(programme);
        assert!(received.len() >= 32, "{}", received.len());
        assert!(
            received
                .iter()
                .zip(sent.iter().cycle())
                .all(|(a, b)| *a == b)
        );
    }
    let hd3: Vec<&Vec<u8>> = hd3.iter().flatten().collect();
    assert_eq!(of(3), hd3);
}

#[test]
fn a_mode_without_extended_sidebands_is_received() {
    let mut random = Random(9);
    let packets = random.packets(32, 500);
    let p1 = frame_bits(P1_BITS, &[(0, &packets, &[])]);
    let station = super::station::tests::block(1, &[]);
    let main = [
        interleave_main(&p1, &station),
        interleave_main(&p1, &station),
    ]
    .concat();
    let samples = modulate(&main, &[], 1);
    let (receiver, received) = receive(&samples, 800.0, 0.1);
    assert_eq!(receiver.info().mode, Some(1));
    let received: Vec<_> = received.into_iter().map(|p| p.data.unwrap()).collect();
    assert!(received == packets || received == [&packets[..], &packets[..]].concat());
}

#[test]
fn noise_is_not_a_station() {
    let (receiver, packets) = receive(&vec![C32::default(); 1_500_000], 0.0, 1.0);
    assert_eq!(packets, []);
    assert_eq!(receiver.info().blocks, 0);
}

#[test]
fn a_band_too_narrow_is_refused() {
    assert!(HdReceiver::new(300_000, 100e6, 100e6).is_err());
    assert!(HdReceiver::new(1_024_000, 100e6, 100.4e6).is_err());
}
