use super::*;

const RATE: u32 = 2_000_000;

/// xorshift, uniform in 0..1
struct Random(u64);

impl Random {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    fn gauss(&mut self) -> f64 {
        (-2.0 * (1.0 - self.next()).ln()).sqrt() * (TAU * self.next()).cos()
    }
}

/// Pulses (time in seconds, amplitude) over noise, `offset` Hz from the centre.
fn signal(pulses: &[(f64, f64)], seconds: f64, offset: f64) -> Vec<Complex<f32>> {
    let mut random = Random(0x9e37_79b9_7f4a_7c15);
    let mut iq: Vec<Complex<f32>> = (0..(seconds * f64::from(RATE)) as usize)
        .map(|_| Complex::new(random.gauss() as f32, random.gauss() as f32) * 0.002)
        .collect();
    for &(time, amplitude) in pulses {
        let center = time * f64::from(RATE);
        for i in (center - 12.0).max(0.0) as usize..((center + 12.0) as usize).min(iq.len()) {
            let us = (i as f64 - center) / f64::from(RATE) * 1e6;
            let shape = amplitude * (-4.0 * 2_f64.ln() * (us / 3.5).powi(2)).exp();
            let phase = TAU * offset * i as f64 / f64::from(RATE);
            let pulse = Complex::from_polar(shape, phase);
            iq[i] += Complex::new(pulse.re as f32, pulse.im as f32);
        }
    }
    iq
}

/// Whether an ident in Morse, letters apart by a space, is keyed `t` seconds
/// after its start. A dot lasts 0.1 s.
fn keyed(ident: &str, t: f64) -> bool {
    let mut start = 0.0;
    for symbol in ident.chars() {
        let units = match symbol {
            '.' => 1.0,
            '-' => 3.0,
            _ => {
                start += 0.2;
                continue;
            }
        };
        if (start..start + units * 0.1).contains(&t) {
            return true;
        }
        start += (units + 1.0) * 0.1;
    }
    false
}

/// A station: random pairs, or pairs at 1350 Hz while its ident is keyed.
fn station(channel: DmeChannel, seconds: f64, ident: &str, ident_at: f64) -> Vec<(f64, f64)> {
    let spacing = channel.spacing_us(DmeSide::Ground) * 1e-6;
    let mut random = Random(42);
    let mut pulses = Vec::new();
    let mut t = 0.001;
    while t < seconds {
        pulses.extend([(t, 0.3), (t + spacing, 0.3)]);
        let next = t + 100e-6;
        t = if keyed(ident, next - ident_at) {
            (next * DME_IDENT_TONE).ceil() / DME_IDENT_TONE
        } else {
            next - (1.0 - random.next()).ln() / 900.0
        };
    }
    pulses
}

fn run(processor: &mut DmeProcessor, iq: &[Complex<f32>], chunk: usize) -> Vec<DmeFrame> {
    let mut frames = Vec::new();
    for samples in iq.chunks(chunk) {
        processor.push(samples, 300_000.0);
        frames.extend(std::iter::from_fn(|| processor.take_frame(1000.0)));
    }
    frames
}

fn channel(name: &str) -> DmeChannel {
    name.parse().unwrap()
}

#[test]
fn channels_follow_the_frequency_plan() {
    use DmeSide::{Aircraft, Ground};
    // Channel, VHF, interrogation, reply
    for (name, vhf, aircraft, ground) in [
        ("1X", None, 1025.0, 962.0),
        ("17X", Some(108.0), 1041.0, 978.0),
        ("17Y", Some(108.05), 1041.0, 1104.0),
        ("59Y", Some(112.25), 1083.0, 1146.0),
        ("63X", None, 1087.0, 1024.0),
        ("64X", None, 1088.0, 1151.0),
        ("64Y", None, 1088.0, 1025.0),
        ("70X", Some(112.3), 1094.0, 1157.0),
        ("98Y", Some(115.15), 1122.0, 1059.0),
        ("107X", Some(116.0), 1131.0, 1194.0),
        ("126Y", Some(117.95), 1150.0, 1087.0),
    ] {
        let c = channel(name);
        assert_eq!(c.to_string(), name);
        assert_eq!(c.vhf_mhz(), vhf, "{name}");
        assert_eq!(c.frequency_mhz(Aircraft), aircraft, "{name}");
        assert_eq!(c.frequency_mhz(Ground), ground, "{name}");
        if let Some(vhf) = vhf {
            assert_eq!(DmeChannel::from_vhf(vhf), Some(c));
        }
    }
    assert_eq!(channel("115.15M"), channel("98y"));
    assert_eq!(channel("115.15"), channel("98Y"));
    for bad in ["0X", "127X", "98", "98Z", "118.0", "115.17M", "", "Y"] {
        assert!(bad.parse::<DmeChannel>().is_err(), "{bad}");
    }
    assert_eq!(channel("98Y").side_within(1059.5, 0.8), Some(Ground));
    assert_eq!(channel("98Y").side_within(1121.5, 0.8), Some(Aircraft));
    assert_eq!(channel("98Y").side_within(1090.0, 0.8), None);
}

#[test]
fn a_station_is_measured_and_its_ident_read() {
    for (name, other) in [("107X", "98Y"), ("98Y", "107X")] {
        // ARL
        let pulses = station(channel(name), 8.0, ".- .-. .-..", 2.0);
        let iq = signal(&pulses, 8.0, 310_000.0);
        let mut processor = DmeProcessor::new(channel(name), DmeSide::Ground, RATE, 1.0, 45.0);
        let frames = run(&mut processor, &iq, 262_144);
        assert_eq!(frames.len(), 7, "{name}");
        assert_eq!(frames[0].timestamp, 1001.0);
        assert_eq!(frames[0].ident, None);
        assert_eq!(frames[6].ident.as_deref(), Some("ARL"), "{name}");
        for frame in &frames {
            let q = &frame.signal_quality;
            assert!(frame.valid, "{frame:?}");
            assert!(
                (700.0..1400.0).contains(&frame.pairs_per_second),
                "{frame:?}"
            );
            assert!(q.spacing_spread_us.unwrap() < 0.1, "{frame:?}");
            // 0.3 of the full scale, some of which the filter takes
            assert!((-14.0..-10.0).contains(&q.level_dbfs.unwrap()), "{frame:?}");
            assert!((q.frequency_offset_hz.unwrap() - 10_000.0).abs() < 1000.0);
        }
        // The other kind of channel has another spacing
        let mut processor = DmeProcessor::new(channel(other), DmeSide::Ground, RATE, 1.0, 45.0);
        for frame in run(&mut processor, &iq[..4_200_000], 262_144) {
            assert!(!frame.valid && frame.ident.is_none(), "{frame:?}");
        }
    }
}

/// The bearing of a TACAN is in its power, which turns at 15 Hz with nine
/// lobes, and in bursts: they must hide neither its pairs nor its ident.
#[test]
fn a_tacan_is_read_like_a_dme() {
    let y = channel("98Y");
    // SAL
    let mut pulses = station(y, 8.0, "... .- .-..", 2.0);
    for burst in 0..8 * 135 {
        let start = f64::from(burst) / 135.0;
        let gap = if burst % 9 == 0 { 30e-6 } else { 15e-6 };
        pulses.retain(|p| !(start - 60e-6..start + 13.0 * gap + 60e-6).contains(&p.0));
        pulses.extend((0..13).map(|i| (start + f64::from(i) * gap, 0.3)));
    }
    for (t, amplitude) in &mut pulses {
        *amplitude *= 1.0 + 0.2 * (TAU * 15.0 * *t).sin() + 0.2 * (TAU * 135.0 * *t).sin();
    }
    let iq = signal(&pulses, 8.0, 300_000.0);
    let mut processor = DmeProcessor::new(y, DmeSide::Ground, RATE, 1.0, 45.0);
    let frames = run(&mut processor, &iq, 262_144);
    assert_eq!(frames[6].ident.as_deref(), Some("SAL"), "{:?}", frames[6]);
    let [low, high] = frames[0].signal_quality.level_range_dbfs.unwrap();
    assert!(frames[0].valid && high - low > 3.0, "{:?}", frames[0]);
}

#[test]
fn aircraft_are_told_from_the_station_and_from_the_noise() {
    let y = channel("98Y");
    let mut random = Random(7);
    let mut pulses = Vec::new();
    // Two aircraft, 20 dB apart, 25 interrogations per second each
    for amplitude in [0.3, 0.03] {
        for i in 0..102 {
            let t = 0.02 + f64::from(i) * 0.04 + 0.01 * random.next();
            pulses.extend([(t, amplitude), (t + 36e-6, amplitude)]);
        }
    }
    let iq = signal(&pulses, 4.1, 300_000.0);
    let mut processor = DmeProcessor::new(y, DmeSide::Aircraft, RATE, 1.0, 45.0);
    assert!(processor.push(&iq[..1_000_000], 300_000.0).is_empty());
    let mut processor = DmeProcessor::new(y, DmeSide::Aircraft, RATE, 1.0, 45.0);
    let frames = run(&mut processor, &iq, 262_144);
    assert_eq!(frames.len(), 4);
    for frame in &frames {
        assert!(frame.valid && frame.ident.is_none(), "{frame:?}");
        assert!((47.0..56.0).contains(&frame.pairs_per_second), "{frame:?}");
        let [low, high] = frame.signal_quality.level_range_dbfs.unwrap();
        assert!((high - low - 20.0).abs() < 1.5, "{frame:?}");
    }
    let mut ground = DmeProcessor::new(y, DmeSide::Ground, RATE, 1.0, 45.0);
    assert!(run(&mut ground, &iq, 262_144).iter().all(|f| !f.valid));
}

#[test]
fn echoes_are_not_counted() {
    let x = channel("107X");
    let direct = station(x, 2.1, "", 0.0);
    let echoes = direct.iter().map(|&(t, a)| (t + 30e-6, 0.2 * a));
    let echoed: Vec<_> = direct.iter().copied().chain(echoes).collect();
    let count = |pulses: &[(f64, f64)]| {
        let mut processor = DmeProcessor::new(x, DmeSide::Ground, RATE, 2.0, 45.0);
        run(&mut processor, &signal(pulses, 2.1, 300_000.0), 262_144)[0].pairs_per_second
    };
    let (alone, echoed) = (count(&direct), count(&echoed));
    assert!((alone - echoed).abs() < 5.0, "{alone} {echoed}");
}

#[test]
fn chunks_do_not_change_the_pairs() {
    let x = channel("107X");
    let iq = signal(&station(x, 3.1, "", 0.0), 3.1, 300_000.0);
    let counts = |chunk| -> Vec<f64> {
        let mut processor = DmeProcessor::new(x, DmeSide::Ground, RATE, 0.5, 45.0);
        run(&mut processor, &iq, chunk)
            .iter()
            .map(|f| f.pairs_per_second)
            .collect()
    };
    let whole = counts(iq.len());
    assert_eq!(whole.len(), 6);
    for chunk in [4_099, 262_144] {
        let parts = counts(chunk);
        assert_eq!(parts.len(), 6);
        for (a, b) in whole.iter().zip(parts) {
            assert!((a - b).abs() <= 6.0, "{chunk}: {a} {b}");
        }
    }
}
