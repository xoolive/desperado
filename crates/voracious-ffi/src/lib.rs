//! Swift bindings (UniFFI) for voracious' receiver: several VORs and ILS
//! localizers from one SDR or recording, decoded on a thread of their own,
//! controlled while running (VORs and localizers added or removed, gain,
//! tuning, sample rate), with radials, localizer frames and other events
//! coming back through a listener the application implements.
//!
//! Both carry their numbers and the JSON line the `voracious` command
//! prints, so that readers of its output read these unchanged.

use std::sync::{Arc, Mutex};

use voracious::decoders::{IlsFrame, IlsSide};
use voracious::receiver::{self, DumpOptions, ReceiverConfig, ReceiverEvent, VorReceiver};
use voracious::{IqFormat, VorRadial};

uniffi::setup_scaffolding!();

/// Why a call failed.
#[derive(Debug, thiserror::Error, uniffi::Error)]
pub enum VoraciousError {
    /// The source could not be opened or read (missing file, device busy
    /// or unplugged…).
    #[error("{0}")]
    Source(String),
    /// Refused: a VOR outside the captured band, a live control on a
    /// recording, an unknown format…
    #[error("{0}")]
    Refused(String),
    /// The receiver has stopped.
    #[error("the receiver has stopped")]
    Stopped,
}

/// The library version.
#[uniffi::export]
pub fn version() -> String {
    env!("CARGO_PKG_VERSION").to_string()
}

/// Where the samples come from and how they are decoded.
#[derive(Debug, Clone, uniffi::Record)]
pub struct ReceiverSettings {
    /// A recording (`.raw`, `.iq`, `.sdriq`, optionally `.zst`) or a device
    /// URI: `rtlsdr://[index][?gain=…]`, `airspy://[index][?lna=…&mixer=…&vga=…]`.
    pub input: String,
    pub sample_rate: u32,
    pub center_mhz: f64,
    /// Raw recordings: `cu8`, `cs8`, `cs16`, `cf32`; none for devices,
    /// SDRIQ and GQRX names (inferred).
    pub format: Option<String>,
    /// Radial window, seconds (3 by default in the command).
    pub window_seconds: f64,
    /// Recordings: read at their capture pace, as a device would deliver.
    pub paced: bool,
}

/// What a VOR keeps on disk, in one directory.
#[derive(Debug, Clone, uniffi::Record)]
pub struct Recording {
    pub directory: String,
    /// `vor_<date>_<time>_<freq>.jsonl`, the radials.
    pub jsonl: bool,
    /// `gqrx_<date>_<time>_<freq>.wav`, the AM audio (decodable again).
    pub wav: bool,
    /// `gqrx_<date>_<time>_<freq>_<rate>_fc.raw`, the I/Q around the VOR.
    pub iq: bool,
}

fn dumps(recording: Option<Recording>) -> DumpOptions {
    recording.map_or_else(DumpOptions::none, |r| DumpOptions {
        directory: r.directory.into(),
        jsonl: r.jsonl,
        wav: r.wav,
        iq: r.iq,
    })
}

/// A VOR to decode, and what to keep of it.
#[derive(Debug, Clone, uniffi::Record)]
pub struct VorRequest {
    pub frequency_mhz: f64,
    pub recording: Option<Recording>,
}

/// An ILS localizer to decode.
#[derive(Debug, Clone, uniffi::Record)]
pub struct IlsRequest {
    pub frequency_mhz: f64,
    /// One observation per window, seconds: at least 0.5, 1 when zero. Longer
    /// windows are steadier, and take noise for a localizer less often.
    #[uniffi(default = 1.0)]
    pub window_seconds: f64,
}

/// A window in seconds: 1 by default, long enough for the spread of the DDM.
fn ils_window(seconds: f64) -> f64 {
    if seconds > 0.0 { seconds.max(0.5) } else { 1.0 }
}

/// Tuner gain.
#[derive(Debug, Clone, uniffi::Enum)]
pub enum GainSetting {
    /// The device's automatic gain.
    Auto,
    /// One value, dB (RTL-SDR tuner gain; Airspy's overall gain).
    Manual { db: f64 },
    /// Airspy's stages, dB: LNA, mixer, VGA.
    Stages { lna: f64, mixer: f64, vga: f64 },
}

impl From<GainSetting> for desperado::Gain {
    fn from(gain: GainSetting) -> Self {
        use desperado::{GainElement, GainElementName};
        match gain {
            GainSetting::Auto => Self::Auto,
            GainSetting::Manual { db } => Self::Manual(db),
            GainSetting::Stages { lna, mixer, vga } => Self::Elements(vec![
                GainElement {
                    name: GainElementName::Lna,
                    value_db: lna,
                },
                GainElement {
                    name: GainElementName::Mix,
                    value_db: mixer,
                },
                GainElement {
                    name: GainElementName::Vga,
                    value_db: vga,
                },
            ]),
        }
    }
}

/// One radial window of one VOR.
#[derive(Debug, Clone, uniffi::Record)]
pub struct VorObservation {
    /// The window's end, seconds since 1970 (UTC).
    pub timestamp: f64,
    /// Magnetic radial, degrees.
    pub radial_deg: f64,
    pub frequency_mhz: f64,
    /// The Morse identifier, when decoded in this window.
    pub ident: Option<String>,
    pub snr_30hz_db: Option<f64>,
    pub snr_9960hz_db: Option<f64>,
    pub lock_quality: Option<f64>,
    /// Power in the channel, and noise over the VOR's band, dBFS.
    #[uniffi(default = None)]
    pub level_dbfs: Option<f64>,
    #[uniffi(default = None)]
    pub noise_floor_dbfs: Option<f64>,
    /// The line `voracious` prints for it.
    pub json: String,
}

/// Where the aircraft is from the localizer's centreline, on approach.
#[derive(Debug, Clone, Copy, PartialEq, Eq, uniffi::Enum)]
pub enum LocalizerSide {
    /// Left of the centreline (fly right).
    Left,
    /// Within a tenth of the needle's full scale.
    OnCourse,
    /// Right of the centreline (fly left).
    Right,
    /// No usable signal.
    Unknown,
}

/// One window of one ILS localizer.
#[derive(Debug, Clone, uniffi::Record)]
pub struct IlsObservation {
    /// The window's end, seconds since 1970 (UTC).
    pub timestamp: f64,
    pub frequency_mhz: f64,
    /// Difference in depth of modulation (ICAO): positive on the left of the
    /// centreline on approach, 0.155 at the needle's full scale. It means
    /// nothing when not `valid`.
    pub ddm: f64,
    /// The input had no carrier (WAV): side and centreline are reliable, the
    /// scale of `ddm` is approximate.
    pub ddm_estimated: bool,
    /// Spread of the DDM within the window, same unit: noise, multipath and
    /// the aircraft's movement.
    pub ddm_std: Option<f64>,
    pub side: LocalizerSide,
    /// The localizer was received. Not a navigation flag.
    pub valid: bool,
    /// The latest Morse identifier read, kept from window to window.
    pub ident: Option<String>,
    pub snr_90hz_db: Option<f64>,
    pub snr_150hz_db: Option<f64>,
    /// Sum of the modulation depths, 40 % for a localizer (I/Q only).
    pub modulation_sum_pct: Option<f64>,
    /// Power in the channel, dBFS (I/Q only).
    pub level_dbfs: Option<f64>,
    /// The line `voracious` prints for it.
    pub json: String,
}

impl From<&IlsFrame> for IlsObservation {
    fn from(frame: &IlsFrame) -> Self {
        let quality = frame.signal_quality.as_ref();
        Self {
            timestamp: frame.timestamp,
            frequency_mhz: frame.frequency_mhz,
            ddm: frame.ddm,
            ddm_estimated: frame.ddm_estimated,
            ddm_std: quality.and_then(|q| q.ddm_std),
            side: match frame.side {
                IlsSide::Left => LocalizerSide::Left,
                IlsSide::OnCourse => LocalizerSide::OnCourse,
                IlsSide::Right => LocalizerSide::Right,
                IlsSide::Unknown => LocalizerSide::Unknown,
            },
            valid: frame.valid,
            ident: frame.ident.clone(),
            snr_90hz_db: quality.map(|q| q.snr_90hz_db),
            snr_150hz_db: quality.map(|q| q.snr_150hz_db),
            modulation_sum_pct: quality.and_then(|q| q.modulation_sum_pct),
            level_dbfs: quality.and_then(|q| q.level_dbfs),
            json: serde_json::to_string(frame).unwrap_or_default(),
        }
    }
}

fn number(value: &str) -> Option<f64> {
    value.trim_start_matches(['<', '>']).parse().ok()
}

impl From<&VorRadial> for VorObservation {
    fn from(radial: &VorRadial) -> Self {
        let quality = radial.signal_quality.as_ref();
        Self {
            timestamp: radial.timestamp,
            radial_deg: radial.radial_deg,
            frequency_mhz: radial.frequency_mhz,
            ident: radial.ident.clone(),
            snr_30hz_db: quality.map(|q| q.snr_30hz_db),
            snr_9960hz_db: quality.map(|q| q.snr_9960hz_db),
            lock_quality: quality.and_then(|q| number(&q.lock_quality)),
            level_dbfs: quality.and_then(|q| q.level_dbfs),
            noise_floor_dbfs: quality.and_then(|q| q.noise_floor_dbfs),
            json: serde_json::to_string(radial).unwrap_or_default(),
        }
    }
}

/// What a running receiver reports, called from its thread.
#[uniffi::export(with_foreign)]
pub trait ReceiverListener: Send + Sync {
    fn on_radial(&self, observation: VorObservation);
    fn on_localizer(&self, observation: IlsObservation);
    /// The device was retuned; these VORs and localizers are now outside its
    /// band.
    fn on_retuned(&self, center_mhz: f64, outside_mhz: Vec<f64>);
    /// The device was reopened at this sample rate.
    fn on_sample_rate(&self, sample_rate: u32);
    /// Files completed: a VOR removed, a sample-rate change, the end.
    fn on_files(&self, paths: Vec<String>);
    /// Something failed; the receiver goes on when it can.
    fn on_error(&self, message: String);
    /// A line of the captured band's spectrum (while asked for): power in
    /// dB from centre − rate/2 to centre + rate/2.
    fn on_spectrum(&self, center_mhz: f64, sample_rate: u32, power_db: Vec<f32>);
    /// The source ended or the receiver was stopped. Nothing follows.
    fn on_stopped(&self);
}

/// A receiver decoding VORs and ILS localizers from one source on its own
/// thread.
#[derive(uniffi::Object)]
pub struct Receiver {
    inner: Mutex<Option<VorReceiver>>,
}

fn format(name: Option<&str>) -> Result<IqFormat, VoraciousError> {
    name.map_or(Ok(IqFormat::Cf32), |n| {
        n.parse()
            .map_err(|_| VoraciousError::Refused(format!("unknown I/Q format {n}")))
    })
}

impl Receiver {
    fn with(
        &self,
        f: impl FnOnce(&VorReceiver) -> Result<(), String>,
    ) -> Result<(), VoraciousError> {
        let guard = self.inner.lock().map_err(|_| VoraciousError::Stopped)?;
        let receiver = guard.as_ref().ok_or(VoraciousError::Stopped)?;
        f(receiver).map_err(|message| {
            if message.contains("stopped") {
                VoraciousError::Stopped
            } else {
                VoraciousError::Refused(message)
            }
        })
    }
}

#[uniffi::export]
impl Receiver {
    /// Opens the source and starts decoding `vors` and `localizers` from its
    /// first sample.
    #[uniffi::constructor(default(localizers = []))]
    pub fn start(
        settings: ReceiverSettings,
        vors: Vec<VorRequest>,
        listener: Arc<dyn ReceiverListener>,
        localizers: Vec<IlsRequest>,
    ) -> Result<Arc<Self>, VoraciousError> {
        let mut config =
            ReceiverConfig::new(settings.input, settings.sample_rate, settings.center_mhz);
        let inferred =
            desperado::capture::parse_capture_filename(&config.input).and_then(|m| m.format);
        config.format = match settings.format.as_deref() {
            Some(name) => format(Some(name))?,
            _ => inferred.unwrap_or(IqFormat::Cf32),
        };
        if settings.window_seconds > 0.0 {
            config.window_seconds = settings.window_seconds;
        }
        config.paced = settings.paced;
        let vors = vors
            .into_iter()
            .map(|v| (v.frequency_mhz, dumps(v.recording)))
            .collect();
        let localizers = localizers
            .into_iter()
            .map(|l| (l.frequency_mhz, ils_window(l.window_seconds)))
            .collect();
        let on_event = move |event| match event {
            ReceiverEvent::Radial(radial) => {
                listener.on_radial(VorObservation::from(radial.as_ref()))
            }
            ReceiverEvent::Localizer(frame) => {
                listener.on_localizer(IlsObservation::from(frame.as_ref()))
            }
            ReceiverEvent::Retuned {
                center_mhz,
                outside,
            } => listener.on_retuned(center_mhz, outside),
            ReceiverEvent::SampleRate(rate) => listener.on_sample_rate(rate),
            ReceiverEvent::Files(files) => listener.on_files(
                files
                    .iter()
                    .map(|f| f.to_string_lossy().into_owned())
                    .collect(),
            ),
            ReceiverEvent::Error(message) => listener.on_error(message),
            ReceiverEvent::Spectrum(line) => {
                listener.on_spectrum(line.center_mhz, line.sample_rate, line.power_db)
            }
            ReceiverEvent::Stopped => listener.on_stopped(),
        };
        let receiver = VorReceiver::start_with_localizers(config, vors, localizers, on_event)
            .map_err(|e| VoraciousError::Source(e.to_string()))?;
        Ok(Arc::new(Self {
            inner: Mutex::new(Some(receiver)),
        }))
    }

    /// Starts decoding a VOR; refused when outside the captured band.
    pub fn add_vor(&self, vor: VorRequest) -> Result<(), VoraciousError> {
        self.with(|r| r.add_vor(vor.frequency_mhz, dumps(vor.recording)))
    }

    pub fn remove_vor(&self, frequency_mhz: f64) -> Result<(), VoraciousError> {
        self.with(|r| r.remove_vor(frequency_mhz))
    }

    /// Starts decoding an ILS localizer; refused when outside the captured
    /// band.
    pub fn add_localizer(&self, localizer: IlsRequest) -> Result<(), VoraciousError> {
        let window = ils_window(localizer.window_seconds);
        self.with(|r| r.add_localizer(localizer.frequency_mhz, window))
    }

    pub fn remove_localizer(&self, frequency_mhz: f64) -> Result<(), VoraciousError> {
        self.with(|r| r.remove_localizer(frequency_mhz))
    }

    /// Devices only, without interrupting the samples.
    pub fn set_gain(&self, gain: GainSetting) -> Result<(), VoraciousError> {
        self.with(|r| r.set_gain(gain.into()))
    }

    /// RTL-SDR and Airspy only: power on the antenna connector, for an LNA,
    /// without interrupting the samples. Off when the receiver stops.
    pub fn set_bias_tee(&self, on: bool) -> Result<(), VoraciousError> {
        self.with(|r| r.set_bias_tee(on))
    }

    /// Devices only; the VORs keep decoding at their new offsets.
    pub fn tune(&self, center_mhz: f64) -> Result<(), VoraciousError> {
        self.with(|r| r.tune(center_mhz))
    }

    /// Devices only: reopened at this rate (about a second without samples).
    pub fn set_sample_rate(&self, sample_rate: u32) -> Result<(), VoraciousError> {
        self.with(|r| r.set_sample_rate(sample_rate))
    }

    /// The captured band's spectrum through `on_spectrum`: `size` points,
    /// `lines_per_second` (for a waterfall shown); `stop_spectrum` when hidden.
    pub fn start_spectrum(&self, size: u32, lines_per_second: f64) -> Result<(), VoraciousError> {
        self.with(|r| r.set_spectrum(Some((size as usize, lines_per_second))))
    }

    pub fn stop_spectrum(&self) -> Result<(), VoraciousError> {
        self.with(|r| r.set_spectrum(None))
    }

    /// Stops and waits for the thread: files completed, `on_stopped` called.
    pub fn stop(&self) {
        let receiver = self.inner.lock().ok().and_then(|mut g| g.take());
        if let Some(receiver) = receiver {
            receiver.stop();
        }
    }
}

/// Whether a VOR or localizer lies within what a device captures around `center_mhz`.
#[uniffi::export]
pub fn covers(sample_rate: u32, center_mhz: f64, frequency_mhz: f64) -> bool {
    receiver::covers(sample_rate, center_mhz * 1e6, frequency_mhz * 1e6)
}

/// A centre for these VORs at this sample rate (between them; for an
/// RTL-SDR, `avoid_dc`, clear of each); none when they do not fit together.
#[uniffi::export]
pub fn plan_center(frequencies_mhz: Vec<f64>, sample_rate: u32, avoid_dc: bool) -> Option<f64> {
    let hz: Vec<f64> = frequencies_mhz.iter().map(|f| f * 1e6).collect();
    receiver::plan_center(&hz, sample_rate, avoid_dc).map(|c| c / 1e6)
}

/// What a recording says of itself.
#[derive(Debug, Clone, uniffi::Record)]
pub struct CaptureSettings {
    pub sample_rate: u32,
    pub center_mhz: f64,
    /// `cu8`, `cs16`, `cf32`…; none for SDRIQ (its header defines it).
    pub format: Option<String>,
    /// The first sample, seconds since 1970, when the name or header says.
    pub start: Option<f64>,
}

/// Sample rate, centre and format of a recording, from its SDRIQ header or
/// its name (GQRX, RTL-SDR, Airspy, SDRuno conventions); none when unknown.
#[uniffi::export]
pub fn capture_settings(path: String) -> Option<CaptureSettings> {
    let path = std::path::Path::new(&path);
    if voracious::sdriq::is_sdriq(path) {
        let header = voracious::sdriq::SdriqHeader::from_path(path).ok()?;
        return Some(CaptureSettings {
            sample_rate: header.sample_rate_hz,
            center_mhz: header.center_freq_hz as f64 / 1e6,
            format: None,
            start: Some(header.start_unix as f64),
        });
    }
    let meta = desperado::capture::parse_capture_filename(path)?;
    Some(CaptureSettings {
        sample_rate: meta.sample_rate_hz?,
        center_mhz: meta.center_freq_hz? as f64 / 1e6,
        format: meta.format.map(|f| f.to_string()),
        start: meta
            .start
            .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
            .map(|d| d.as_secs_f64()),
    })
}

/// A VOR heard in a recording.
#[derive(Debug, Clone, uniffi::Record)]
pub struct FoundVor {
    pub frequency_mhz: f64,
    /// Carrier above the noise floor, dB.
    pub carrier_db: f64,
    /// 9960 Hz sidebands above the noise floor, dB.
    pub subcarrier_db: f64,
}

/// The VORs heard in a recording's first 30 seconds (a carrier on the VOR
/// grid with the 9960 Hz subcarrier on both sides), strongest first. Rate,
/// centre and format come from the recording ([`capture_settings`]).
#[uniffi::export]
pub fn find_vors(path: String) -> Result<Vec<FoundVor>, VoraciousError> {
    let settings = capture_settings(path.clone()).ok_or_else(|| {
        VoraciousError::Refused(format!("{path}: sample rate and centre unknown"))
    })?;
    let format = format(settings.format.as_deref())?;
    voracious::receiver::find_vors(
        std::path::Path::new(&path),
        settings.sample_rate,
        settings.center_mhz,
        format,
    )
    .map(|found| {
        found
            .into_iter()
            .map(|f| FoundVor {
                frequency_mhz: f.frequency_mhz,
                carrier_db: f.carrier_db,
                subcarrier_db: f.subcarrier_db,
            })
            .collect()
    })
    .map_err(|e| VoraciousError::Source(e.to_string()))
}

/// A WAV of the AM audio of one VOR (GQRX's, or kept by voracious) or of one
/// ILS localizer, decoded on a thread of its own, as fast as it can be read.
#[derive(uniffi::Object)]
pub struct WavDecoding {
    cancelled: Arc<std::sync::atomic::AtomicBool>,
    worker: Mutex<Option<std::thread::JoinHandle<()>>>,
}

impl WavDecoding {
    /// `open` runs on the thread: the sources hold a sound output, not Send.
    fn spawn<T, S, O>(
        open: O,
        observed: fn(&dyn ReceiverListener, &T),
        listener: Arc<dyn ReceiverListener>,
    ) -> Result<Arc<Self>, VoraciousError>
    where
        T: 'static,
        S: Iterator<Item = std::io::Result<T>>,
        O: FnOnce() -> std::io::Result<S> + Send + 'static,
    {
        let cancelled = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let stop = cancelled.clone();
        let (ready_tx, ready_rx) = std::sync::mpsc::sync_channel(1);
        let worker = std::thread::Builder::new()
            .name("voracious-wav".into())
            .spawn(move || {
                let source = match open() {
                    Ok(source) => {
                        let _ = ready_tx.send(Ok(()));
                        source
                    }
                    Err(e) => {
                        let _ = ready_tx.send(Err(e.to_string()));
                        return;
                    }
                };
                for item in source {
                    if stop.load(std::sync::atomic::Ordering::Relaxed) {
                        break;
                    }
                    match item {
                        Ok(item) => observed(listener.as_ref(), &item),
                        Err(e) => {
                            listener.on_error(e.to_string());
                            break;
                        }
                    }
                }
                listener.on_stopped();
            })
            .map_err(|e| VoraciousError::Source(e.to_string()))?;
        ready_rx
            .recv()
            .map_err(|_| VoraciousError::Source("the WAV thread ended while opening".into()))?
            .map_err(VoraciousError::Source)?;
        Ok(Arc::new(Self {
            cancelled,
            worker: Mutex::new(Some(worker)),
        }))
    }
}

#[uniffi::export]
impl WavDecoding {
    /// A VOR: observations through `on_radial`.
    #[uniffi::constructor]
    pub fn start(
        path: String,
        frequency_mhz: f64,
        listener: Arc<dyn ReceiverListener>,
    ) -> Result<Arc<Self>, VoraciousError> {
        Self::spawn(
            move || voracious::WavVorSource::new(&path, frequency_mhz, 3.0, 15.0, false),
            |listener, radial| listener.on_radial(VorObservation::from(radial)),
            listener,
        )
    }

    /// An ILS localizer: observations through `on_localizer`.
    #[uniffi::constructor]
    pub fn start_localizer(
        path: String,
        localizer: IlsRequest,
        listener: Arc<dyn ReceiverListener>,
    ) -> Result<Arc<Self>, VoraciousError> {
        let window = ils_window(localizer.window_seconds);
        Self::spawn(
            move || {
                voracious::WavIlsLocalizerSource::new(
                    &path,
                    localizer.frequency_mhz,
                    window,
                    15.0,
                    false,
                )
            },
            |listener, frame| listener.on_localizer(IlsObservation::from(frame)),
            listener,
        )
    }

    /// Stops and waits for the thread (`on_stopped` called).
    pub fn stop(&self) {
        self.cancelled
            .store(true, std::sync::atomic::Ordering::Relaxed);
        let worker = self.worker.lock().ok().and_then(|mut w| w.take());
        if let Some(worker) = worker {
            let _ = worker.join();
        }
    }
}

/// The Morse ident of a VOR or of an ILS localizer played on the sound output, as `voracious --audio`
/// does (1020 Hz band, normalised), from an I/Q recording or a WAV, at the
/// pace of the sound: from `from_unix` (seconds since 1970) when given.
#[derive(uniffi::Object)]
pub struct AudioPlayback {
    cancelled: Arc<std::sync::atomic::AtomicBool>,
    worker: Mutex<Option<std::thread::JoinHandle<()>>>,
}

/// Either source, one chunk at a time.
enum Playing {
    Iq(Box<voracious::MultiVorSource>),
    Wav(Box<voracious::WavVorSource>),
    LocalizerWav(Box<voracious::WavIlsLocalizerSource>),
}

impl Playing {
    fn open(path: &str, frequency_mhz: f64, localizer: bool) -> Result<Self, String> {
        if path.to_ascii_lowercase().ends_with(".wav") {
            if localizer {
                // Windows of 0.1 s, to stop quickly; the ident is not read.
                return voracious::WavIlsLocalizerSource::new(
                    path,
                    frequency_mhz,
                    0.1,
                    f64::INFINITY,
                    false,
                )
                .map(|s| Self::LocalizerWav(Box::new(s)))
                .map_err(|e| e.to_string());
            }
            return voracious::WavVorSource::new(path, frequency_mhz, 3.0, 15.0, false)
                .map(|s| Self::Wav(Box::new(s)))
                .map_err(|e| e.to_string());
        }
        let settings = capture_settings(path.to_string())
            .ok_or_else(|| format!("{path}: sample rate and centre unknown"))?;
        let mut config = ReceiverConfig::new(path, settings.sample_rate, settings.center_mhz);
        config.format = format(settings.format.as_deref()).map_err(|e| e.to_string())?;
        let mut source = voracious::MultiVorSource::open(&config).map_err(|e| e.to_string())?;
        if localizer {
            source.add_localizer(frequency_mhz, 1.0)
        } else {
            source.add_vor(frequency_mhz, DumpOptions::none())
        }
        .map_err(|e| e.to_string())?;
        Ok(Self::Iq(Box::new(source)))
    }

    fn skip_to(&mut self, unix: f64) -> Result<(), String> {
        match self {
            Self::Iq(s) => s.skip_to(unix).map_err(|e| e.to_string()),
            Self::Wav(s) => {
                s.skip_to(unix);
                Ok(())
            }
            Self::LocalizerWav(s) => {
                s.skip_to(unix);
                Ok(())
            }
        }
    }

    fn play(&mut self, audio: voracious::audio::AudioOutput, frequency_mhz: f64) {
        match self {
            Self::Iq(s) => s.set_audio_output(audio, Some(frequency_mhz)),
            Self::Wav(s) => s.set_audio_output(audio),
            Self::LocalizerWav(s) => s.set_audio_output(audio),
        }
    }

    /// One chunk; false at the end.
    fn step(&mut self) -> Result<bool, String> {
        match self {
            Self::Iq(s) => {
                let step = s.step().transpose();
                // Not shown, only played
                s.take_frames();
                step.map(|r| r.is_some()).map_err(|e| e.to_string())
            }
            Self::LocalizerWav(s) => s
                .next()
                .transpose()
                .map(|r| r.is_some())
                .map_err(|e| e.to_string()),
            Self::Wav(s) => s
                .step()
                .transpose()
                .map(|r| r.is_some())
                .map_err(|e| e.to_string()),
        }
    }

    fn silence(&mut self) {
        match self {
            Self::Iq(s) => s.stop_audio(),
            Self::Wav(s) => s.stop_audio(),
            Self::LocalizerWav(s) => s.stop_audio(),
        }
    }
}

impl AudioPlayback {
    fn play(
        path: String,
        frequency_mhz: f64,
        localizer: bool,
        from_unix: Option<f64>,
        listener: Arc<dyn ReceiverListener>,
    ) -> Result<Arc<Self>, VoraciousError> {
        let cancelled = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let stop = cancelled.clone();
        let (ready_tx, ready_rx) = std::sync::mpsc::sync_channel(1);
        let worker = std::thread::Builder::new()
            .name("voracious-audio".into())
            .spawn(move || {
                // Opened here: the sound output is not Send.
                let opened =
                    Playing::open(&path, frequency_mhz, localizer).and_then(|mut playing| {
                        if let Some(t) = from_unix {
                            playing.skip_to(t)?;
                        }
                        // Half a second queued: paced by the sound, stopped quickly.
                        let audio = voracious::audio::AudioOutput::open(
                            voracious::audio::AUDIO_RATE / 2,
                            true,
                        )
                        .map_err(|e| e.to_string())?;
                        playing.play(audio, frequency_mhz);
                        Ok(playing)
                    });
                let mut playing = match opened {
                    Ok(p) => {
                        let _ = ready_tx.send(Ok(()));
                        p
                    }
                    Err(e) => {
                        let _ = ready_tx.send(Err(e));
                        return;
                    }
                };
                loop {
                    if stop.load(std::sync::atomic::Ordering::Relaxed) {
                        playing.silence();
                        break;
                    }
                    match playing.step() {
                        Ok(true) => {}
                        Ok(false) => break,
                        Err(e) => {
                            listener.on_error(e);
                            break;
                        }
                    }
                }
                drop(playing);
                listener.on_stopped();
            })
            .map_err(|e| VoraciousError::Source(e.to_string()))?;
        ready_rx
            .recv()
            .map_err(|_| VoraciousError::Source("the playback thread ended while opening".into()))?
            .map_err(VoraciousError::Source)?;
        Ok(Arc::new(Self {
            cancelled,
            worker: Mutex::new(Some(worker)),
        }))
    }
}

#[uniffi::export]
impl AudioPlayback {
    /// Starts playing a VOR; `listener.on_stopped` when the recording ends or
    /// the playback is stopped, `on_error` before when it fails.
    #[uniffi::constructor]
    pub fn start(
        path: String,
        frequency_mhz: f64,
        from_unix: Option<f64>,
        listener: Arc<dyn ReceiverListener>,
    ) -> Result<Arc<Self>, VoraciousError> {
        Self::play(path, frequency_mhz, false, from_unix, listener)
    }

    /// The same for an ILS localizer.
    #[uniffi::constructor]
    pub fn start_localizer(
        path: String,
        frequency_mhz: f64,
        from_unix: Option<f64>,
        listener: Arc<dyn ReceiverListener>,
    ) -> Result<Arc<Self>, VoraciousError> {
        Self::play(path, frequency_mhz, true, from_unix, listener)
    }

    /// Silence now; waits for the thread (`on_stopped` called).
    pub fn stop(&self) {
        self.cancelled
            .store(true, std::sync::atomic::Ordering::Relaxed);
        let worker = self.worker.lock().ok().and_then(|mut w| w.take());
        if let Some(worker) = worker {
            let _ = worker.join();
        }
    }
}

/// The RTL-SDR's tuner gains (R820T/R828D), dB, lowest first: the values
/// a manual gain can take.
#[uniffi::export]
pub fn rtlsdr_gains() -> Vec<f64> {
    rs_rtl::GAIN_VALUES
        .iter()
        .map(|&g| g as f64 / 10.0)
        .collect()
}
