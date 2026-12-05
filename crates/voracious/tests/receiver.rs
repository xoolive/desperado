//! Several VORs from one I/Q recording, and the files kept for each read
//! back: a synthetic capture holding two VORs 200 kHz apart.

use std::f64::consts::TAU;
use std::io::Write;
use std::path::{Path, PathBuf};

use voracious::receiver::{DumpOptions, MultiVorSource, ReceiverConfig};
use voracious::{VorRadial, WavVorSource};

const RATE: u32 = 384_000;
const CENTER: f64 = 115.2e6;
const SECONDS: f64 = 4.0;

/// One VOR's complex baseband at `offset` Hz: AM by the variable 30 Hz,
/// delayed by `radial`, and by the 9960 Hz subcarrier frequency-modulated
/// by the reference 30 Hz (±480 Hz).
fn vor(t: f64, offset: f64, radial_deg: f64) -> (f64, f64) {
    let w = TAU * 30.0 * t;
    let envelope = 1.0
        + 0.3 * (w - radial_deg.to_radians()).cos()
        + 0.3 * (TAU * 9960.0 * t + 16.0 * w.sin()).cos();
    let phase = TAU * offset * t;
    (envelope * phase.cos(), envelope * phase.sin())
}

fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("voracious-{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

/// A GQRX-named cf32 capture centred on 115.2 MHz: 115.1 MHz at 40°,
/// 115.3 MHz at 220°, a little noise.
fn capture(dir: &Path) -> PathBuf {
    let path = dir.join("gqrx_20250101_120000_115200000_384000_fc.raw");
    let mut out = std::io::BufWriter::new(std::fs::File::create(&path).unwrap());
    let mut state = 0x2545_f491_4f6c_dd1du64;
    let mut noise = || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        (state as f64 / u64::MAX as f64 - 0.5) * 0.02
    };
    for i in 0..(RATE as f64 * SECONDS) as usize {
        let t = i as f64 / RATE as f64;
        let (a, b) = vor(t, 115.1e6 - CENTER, 40.0);
        let (c, d) = vor(t, 115.3e6 - CENTER, 220.0);
        let re = (0.2 * (a + c) + noise()) as f32;
        let im = (0.2 * (b + d) + noise()) as f32;
        out.write_all(&re.to_le_bytes()).unwrap();
        out.write_all(&im.to_le_bytes()).unwrap();
    }
    path
}

fn decode(path: &Path, frequencies: &[f64], dumps: DumpOptions) -> (Vec<VorRadial>, Vec<PathBuf>) {
    let config = ReceiverConfig {
        window_seconds: 1.0,
        ..ReceiverConfig::new(path.to_string_lossy(), RATE, CENTER / 1e6)
    };
    let mut source = MultiVorSource::open(&config).unwrap();
    for &f in frequencies {
        source.add_vor(f, dumps.clone()).unwrap();
    }
    let radials: Vec<VorRadial> = source.by_ref().map(Result::unwrap).collect();
    (radials, source.finish().unwrap())
}

fn of(radials: &[VorRadial], frequency: f64) -> Vec<f64> {
    radials
        .iter()
        .filter(|r| (r.frequency_mhz - frequency).abs() < 1e-6)
        .map(|r| r.radial_deg)
        .collect()
}

fn angle(a: f64, b: f64) -> f64 {
    ((a - b + 540.0) % 360.0 - 180.0).abs()
}

#[test]
fn two_vors_from_one_capture_and_their_files_read_back() {
    let dir = scratch("two-vors");
    let input = capture(&dir);
    let dumps = DumpOptions {
        directory: dir.join("kept"),
        jsonl: true,
        wav: true,
        iq: true,
    };
    let (radials, files) = decode(&input, &[115.1, 115.3], dumps);
    let (low, high) = (of(&radials, 115.1), of(&radials, 115.3));
    assert!(low.len() >= 3 && high.len() >= 3, "{low:?} {high:?}");
    // Each VOR on its own radial, 180° apart as synthesised.
    for (a, b) in low.iter().zip(&high).skip(1) {
        assert!((angle(*a, *b) - 180.0).abs() < 1.0, "{a} and {b}");
    }
    // Decoded together as alone.
    let (alone, _) = decode(&input, &[115.1], DumpOptions::none());
    for (a, b) in of(&alone, 115.1).iter().zip(&low) {
        assert!(angle(*a, *b) < 1e-6);
    }

    // Three files per VOR, readable again.
    assert_eq!(files.len(), 6, "{files:?}");
    let find = |suffix: &str| {
        files
            .iter()
            .find(|f| f.to_string_lossy().ends_with(suffix))
            .unwrap_or_else(|| panic!("no file ending in {suffix}: {files:?}"))
            .clone()
    };
    let wav = WavVorSource::new(find("_115100000.wav"), 115.1, 1.0, 15.0, false).unwrap();
    for (a, b) in wav.map(Result::unwrap).zip(
        &radials
            .iter()
            .filter(|r| r.frequency_mhz == 115.1)
            .collect::<Vec<_>>(),
    ) {
        assert!(
            angle(a.radial_deg, b.radial_deg) < 0.05,
            "{} {}",
            a.radial_deg,
            b.radial_deg
        );
        assert!((a.timestamp - b.timestamp).abs() < 0.01);
    }
    let iq = find("_115300000_48000_fc.raw");
    let config = ReceiverConfig {
        window_seconds: 1.0,
        ..ReceiverConfig::new(iq.to_string_lossy(), 48_000, 115.3)
    };
    let mut again = MultiVorSource::open(&config).unwrap();
    again.add_vor(115.3, DumpOptions::none()).unwrap();
    let again: Vec<f64> = again.map(|r| r.unwrap().radial_deg).collect();
    assert_eq!(again.len(), high.len());
    for (a, b) in again.iter().zip(&high).skip(1) {
        assert!(angle(*a, *b) < 0.5, "{a} {b}");
    }
    let jsonl = std::fs::read_to_string(find("_115300000.jsonl")).unwrap();
    assert_eq!(jsonl.lines().count(), high.len());

    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn a_vor_outside_the_band_is_refused() {
    let dir = scratch("outside");
    let input = capture(&dir);
    let config = ReceiverConfig::new(input.to_string_lossy(), RATE, CENTER / 1e6);
    let mut source = MultiVorSource::open(&config).unwrap();
    assert!(source.add_vor(116.0, DumpOptions::none()).is_err());
    assert!(source.add_vor(115.3, DumpOptions::none()).is_ok());
    assert!(source.add_vor(115.3, DumpOptions::none()).is_err());
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn a_running_receiver_reports_radials_and_refuses_live_controls_on_a_recording() {
    use std::sync::{Arc, Mutex};
    use voracious::receiver::{ReceiverEvent, VorReceiver};

    let dir = scratch("receiver");
    let input = capture(&dir);
    let config = ReceiverConfig {
        window_seconds: 1.0,
        paced: true,
        ..ReceiverConfig::new(input.to_string_lossy(), RATE, CENTER / 1e6)
    };
    let events = Arc::new(Mutex::new(Vec::new()));
    let sink = events.clone();
    let receiver = VorReceiver::start(config, vec![(115.1, DumpOptions::none())], move |event| {
        sink.lock().unwrap().push(event)
    })
    .unwrap();
    // Paced at the capture's rate: there is time to change things.
    assert!(receiver.add_vor(115.3, DumpOptions::none()).is_ok());
    assert!(receiver.add_vor(116.5, DumpOptions::none()).is_err());
    assert!(receiver.set_gain(desperado::Gain::Auto).is_err());
    assert!(receiver.set_sample_rate(1_000_000).is_err());
    std::thread::sleep(std::time::Duration::from_secs_f64(SECONDS + 1.0));
    receiver.stop();

    let events = events.lock().unwrap();
    let radials: Vec<&VorRadial> = events
        .iter()
        .filter_map(|e| match e {
            ReceiverEvent::Radial(r) => Some(r.as_ref()),
            _ => None,
        })
        .collect();
    assert!(radials.iter().filter(|r| r.frequency_mhz == 115.1).count() >= 3);
    assert!(radials.iter().any(|r| r.frequency_mhz == 115.3));
    assert!(matches!(events.last(), Some(ReceiverEvent::Stopped)));
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn the_vors_of_a_capture_are_found() {
    let dir = scratch("survey");
    let input = capture(&dir);
    let found =
        voracious::receiver::find_vors(&input, RATE, CENTER / 1e6, voracious::IqFormat::Cf32)
            .unwrap();
    let mut frequencies: Vec<f64> = found.iter().map(|f| f.frequency_mhz).collect();
    frequencies.sort_by(f64::total_cmp);
    assert_eq!(frequencies, vec![115.1, 115.3]);
    let _ = std::fs::remove_dir_all(dir);
}
