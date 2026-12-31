//! ILS localizers through the bindings: from I/Q, from a WAV, and from
//! Arlanda's 19R.

use std::f64::consts::TAU;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, mpsc};
use std::time::Duration;

use voracious_ffi::{
    IlsObservation, IlsRequest, LocalizerSide, Receiver, ReceiverListener, ReceiverSettings,
    VorObservation, WavDecoding,
};

struct Collector {
    frames: Mutex<Vec<IlsObservation>>,
    errors: Mutex<Vec<String>>,
    stopped: Mutex<mpsc::Sender<()>>,
}

impl ReceiverListener for Collector {
    fn on_radial(&self, _: VorObservation) {}
    fn on_localizer(&self, observation: IlsObservation) {
        self.frames.lock().unwrap().push(observation);
    }
    fn on_retuned(&self, _: f64, _: Vec<f64>) {}
    fn on_sample_rate(&self, _: u32) {}
    fn on_files(&self, _: Vec<String>) {}
    fn on_error(&self, message: String) {
        self.errors.lock().unwrap().push(message);
    }
    fn on_spectrum(&self, _: f64, _: u32, _: Vec<f32>) {}
    fn on_stopped(&self) {
        let _ = self.stopped.lock().unwrap().send(());
    }
}

fn collector() -> (Arc<Collector>, mpsc::Receiver<()>) {
    let (stopped, done) = mpsc::channel();
    let collector = Collector {
        frames: Mutex::default(),
        errors: Mutex::default(),
        stopped: Mutex::new(stopped),
    };
    (Arc::new(collector), done)
}

/// What was observed once the source has ended.
fn wait(collector: &Collector, done: &mpsc::Receiver<()>) -> Vec<IlsObservation> {
    done.recv_timeout(Duration::from_secs(60)).expect("the end");
    assert!(collector.errors.lock().unwrap().is_empty());
    std::mem::take(&mut collector.frames.lock().unwrap())
}

fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("voracious-ffi-{name}-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

/// The envelope of a localizer: 40 % in all, `ddm` between the tones.
fn envelope(t: f64, ddm: f64) -> f64 {
    let (m90, m150) = (0.2 + ddm / 2.0, 0.2 - ddm / 2.0);
    1.0 + m90 * (TAU * 90.0 * t).sin() + m150 * (TAU * 150.0 * t).sin()
}

/// 1 while IKL is keyed: dots of 0.1 s, every 8 s.
fn ident(t: f64) -> f64 {
    // .. / -.- / .-..
    const KEY: &[u8] = b"1010001110101110001011101010000";
    let k = ((t % 8.0) / 0.1) as usize;
    f64::from(u8::from(KEY.get(k) == Some(&b'1')))
}

const RATE: u32 = 90_000;

/// A GQRX-named cf32 capture centred on 110.700 MHz, 90 kS/s.
fn write_iq(dir: &Path, samples: impl Iterator<Item = (f64, f64)>) -> String {
    let path = dir.join("gqrx_20251107_215806_110700000_90000_fc.raw");
    let mut out = std::io::BufWriter::new(std::fs::File::create(&path).unwrap());
    for (re, im) in samples {
        out.write_all(&(re as f32).to_le_bytes()).unwrap();
        out.write_all(&(im as f32).to_le_bytes()).unwrap();
    }
    out.flush().unwrap();
    path.to_string_lossy().into_owned()
}

fn settings(input: String) -> ReceiverSettings {
    ReceiverSettings {
        input,
        sample_rate: RATE,
        center_mhz: 110.7,
        format: None,
        window_seconds: 3.0,
        paced: false,
    }
}

fn request(frequency_mhz: f64) -> IlsRequest {
    IlsRequest {
        frequency_mhz,
        window_seconds: 1.0,
    }
}

#[test]
fn localizer_from_iq() {
    let dir = scratch("iq");
    // Right of the centreline, half scale; 1.2 kHz off its frequency
    let samples = (0..RATE * 4).map(|i| {
        let t = f64::from(i) / f64::from(RATE);
        let (sin, cos) = (TAU * 1_200.0 * t).sin_cos();
        let a = 0.3 * envelope(t, -0.0775);
        (a * cos, a * sin)
    });
    let input = write_iq(&dir, samples);
    let (listener, done) = collector();
    let receiver = Receiver::start(
        settings(input),
        Vec::new(),
        listener.clone(),
        vec![request(110.7)],
    )
    .unwrap();
    let frames = wait(&listener, &done);
    receiver.stop();
    std::fs::remove_dir_all(&dir).unwrap();

    assert!(frames.len() >= 3, "{frames:?}");
    // 2025-11-07 21:58:06 UTC, and the first window
    assert!((frames[0].timestamp - 1_762_552_687.0).abs() < 0.2);
    // Without the first second, where the filters settle
    for frame in &frames[1..] {
        assert!((frame.ddm + 0.0775).abs() < 0.003, "{frame:?}");
        assert!(frame.valid && !frame.ddm_estimated, "{frame:?}");
        assert_eq!(frame.side, LocalizerSide::Right);
        assert!(frame.level_dbfs.is_some() && frame.ddm_std.unwrap() < 0.005);
        assert!(frame.json.contains("\"side\":\"Right\""), "{}", frame.json);
    }
}

#[test]
fn localizers_refused() {
    let dir = scratch("refused");
    let input = write_iq(&dir, (0..RATE * 2).map(|_| (0.1, 0.0)));
    let start = |frequencies: &[f64]| {
        let (listener, _done) = collector();
        let localizers = frequencies.iter().map(|&f| request(f)).collect();
        Receiver::start(settings(input.clone()), Vec::new(), listener, localizers).is_ok()
    };
    assert!(start(&[110.7]));
    assert!(!start(&[110.7, 110.7]), "twice the same");
    assert!(!start(&[111.1]), "outside the band");
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn localizer_from_wav() {
    let dir = scratch("wav");
    let path = dir.join("cubic_20241024_103228_111755000.wav");
    let rate = 48_000;
    let format = desperado::wav::WavFormat::Float32;
    let mut wav = desperado::wav::WavWriter::create(&path, rate, 1, format).unwrap();
    let audio: Vec<f32> = (0..rate * 24)
        .map(|i| {
            let t = f64::from(i) / f64::from(rate);
            let ident = 0.1 * ident(t) * (TAU * 1020.0 * t).sin();
            (0.5 * (envelope(t, 0.05) - 1.0 + ident)) as f32
        })
        .collect();
    wav.write(&audio).unwrap();
    wav.finish().unwrap();

    let (listener, done) = collector();
    let input = path.to_string_lossy().into_owned();
    let decoding = WavDecoding::start_localizer(input, request(111.75), listener.clone()).unwrap();
    let frames = wait(&listener, &done);
    decoding.stop();
    std::fs::remove_dir_all(&dir).unwrap();

    assert_eq!(frames.len(), 24);
    assert_eq!(frames[23].ident.as_deref(), Some("IKL"));
    // 2024-10-24 10:32:28 UTC, from the name of the file
    assert!((frames[0].timestamp - 1_729_765_949.0).abs() < 1e-3);
    for frame in &frames[1..23] {
        assert!((frame.ddm - 0.05).abs() < 0.005, "{frame:?}");
        assert!(frame.valid && frame.ddm_estimated, "{frame:?}");
        assert_eq!(frame.side, LocalizerSide::Left);
        assert_eq!(frame.level_dbfs, None);
    }
}

/// Arlanda's 19R (NSA): the envelope kept from a recording, put back on a
/// carrier 5 kHz below its frequency, as received.
#[test]
fn arlanda() {
    let name = "gqrx_20251107_215806_110700000_1800000_fc_ils_envelope.f32";
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../voracious/tests/data")
        .join(name);
    let bytes = std::fs::read(path).unwrap();
    let envelope: Vec<f64> = bytes
        .as_chunks::<4>()
        .0
        .iter()
        .map(|&b| f64::from(f32::from_le_bytes(b)))
        .collect();
    let peak = envelope.iter().fold(0.0_f64, |a, x| a.max(x.abs()));
    let ratio = RATE as usize / 9_000;
    let samples = (0..(envelope.len() - 1) * ratio).map(|i| {
        let (k, part) = (i / ratio, (i % ratio) as f64 / ratio as f64);
        let a = 0.5 / peak * (envelope[k] * (1.0 - part) + envelope[k + 1] * part);
        let (sin, cos) = (TAU * -5_000.0 * i as f64 / f64::from(RATE)).sin_cos();
        (a * cos, a * sin)
    });
    let dir = scratch("arlanda");
    let input = write_iq(&dir, samples);
    let (listener, done) = collector();
    let localizers = vec![request(110.7)];
    let receiver =
        Receiver::start(settings(input), Vec::new(), listener.clone(), localizers).unwrap();
    let frames = wait(&listener, &done);
    receiver.stop();
    // For an application to read the same recording
    if let Some(kept) = std::env::var_os("ARLANDA_IQ") {
        std::fs::create_dir_all(&kept).unwrap();
        for file in std::fs::read_dir(&dir).unwrap() {
            let file = file.unwrap();
            std::fs::copy(file.path(), Path::new(&kept).join(file.file_name())).unwrap();
        }
    }
    std::fs::remove_dir_all(&dir).unwrap();

    assert!(frames.len() >= 4, "{frames:?}");
    for frame in &frames[1..] {
        println!("{}", frame.json);
        assert!(frame.valid, "{frame:?}");
        assert_eq!(frame.side, LocalizerSide::Left);
        assert!((0.09..0.17).contains(&frame.ddm), "{frame:?}");
    }
}
