//! Swift bindings (UniFFI) for desperado's radio receivers.
//!
//! A [`RadioSession`] owns one source, a recording (read at its capture
//! pace) or an SDR, on a thread of its own, and hands the same samples to
//! what is switched on: an FM receiver (stereo audio and RDS), the band's
//! spectrum (a waterfall), an I/Q recording, a DAB receiver (an
//! ensemble's services, audio, text and pictures). Controls apply while it runs
//! (station, gain, tuning, sample rate); everything comes back through a
//! [`SessionListener`] the application implements.

mod dab_scan;
mod scan;
mod session;

pub use session::RadioSession;

uniffi::setup_scaffolding!();

/// Why a call failed.
#[derive(Debug, thiserror::Error, uniffi::Error)]
pub enum RadioError {
    /// The source could not be opened or read.
    #[error("{0}")]
    Source(String),
    /// Refused: a live control on a recording, a station outside the band…
    #[error("{0}")]
    Refused(String),
    #[error("the session has stopped")]
    Stopped,
}

#[uniffi::export]
pub fn version() -> String {
    env!("CARGO_PKG_VERSION").to_string()
}

/// What a recording says of itself (its name, GQRX/RTL-SDR/Airspy/`iq_`).
#[derive(Debug, Clone, uniffi::Record)]
pub struct CaptureInfo {
    pub sample_rate: u32,
    pub center_hz: f64,
    /// `cu8`, `cs8`, `cs16`, `cf32`.
    pub format: String,
    /// The first sample, seconds since 1970, when the name says.
    pub start: Option<f64>,
}

#[uniffi::export]
pub fn capture_info(path: String) -> Option<CaptureInfo> {
    let meta = desperado::capture::parse_capture_filename(&path)?;
    Some(CaptureInfo {
        sample_rate: meta.sample_rate_hz?,
        center_hz: meta.center_freq_hz? as f64,
        format: meta.format.unwrap_or(desperado::IqFormat::Cf32).to_string(),
        start: meta
            .start
            .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
            .map(|d| d.as_secs_f64()),
    })
}

/// A recording's length (seconds): from its size, its WAV header, or its
/// zstd frame header (when the compressor wrote the size there).
#[uniffi::export]
pub fn recording_duration(path: String, sample_rate: u32, format: String) -> Option<f64> {
    use std::io::Read;
    use std::str::FromStr;
    let format = desperado::IqFormat::from_str(&format).ok()?;
    let lower = path.to_lowercase();
    let samples = if lower.ends_with(".zst") {
        let mut header = [0u8; 18];
        let mut file = std::fs::File::open(&path).ok()?;
        let n = file.read(&mut header).ok()?;
        let size = zstd::zstd_safe::get_frame_content_size(&header[..n]).ok()??;
        size / format.bytes_per_sample() as u64
    } else if lower.ends_with(".wav") {
        hound::WavReader::open(&path).ok()?.duration() as u64
    } else {
        std::fs::metadata(&path).ok()?.len() / format.bytes_per_sample() as u64
    };
    (sample_rate > 0).then(|| samples as f64 / sample_rate as f64)
}

/// The RTL-SDR tuner's gains (R820T/R828D), dB, lowest first.
#[uniffi::export]
pub fn rtlsdr_gains() -> Vec<f64> {
    rs_rtl::GAIN_VALUES
        .iter()
        .map(|&g| g as f64 / 10.0)
        .collect()
}

/// An Airspy plugged in.
#[derive(Debug, Clone, uniffi::Record)]
pub struct AirspyInfo {
    /// Its index in `airspy://<index>`.
    pub index: u32,
    pub serial: u64,
    /// "AIRSPY", "AIRSPY MINI"…
    pub board: String,
    /// The I/Q sample rates it supports (Hz), highest first.
    pub sample_rates: Vec<u32>,
}

/// The Airspys plugged in and not in use (each is opened to ask).
#[uniffi::export]
pub fn airspy_devices() -> Vec<AirspyInfo> {
    desperado::airspy::list_devices()
        .unwrap_or_default()
        .into_iter()
        .map(|d| {
            let mut sample_rates = d.supported_sample_rates.clone();
            sample_rates.sort_unstable_by(|a, b| b.cmp(a));
            AirspyInfo {
                index: d.index as u32,
                serial: d.serial_number,
                board: d.board_name().to_string(),
                sample_rates,
            }
        })
        .collect()
}

/// Where the samples come from.
#[derive(Debug, Clone, uniffi::Record)]
pub struct SourceSettings {
    /// A recording path, or a device URI (`rtlsdr://?serial=…`, `airspy://0`).
    pub input: String,
    pub sample_rate: u32,
    pub center_hz: f64,
    /// Recordings: `cu8`, `cs16`, `cf32`… (from the name when none).
    pub format: Option<String>,
}

/// Tuner gain.
#[derive(Debug, Clone, uniffi::Enum)]
pub enum GainSetting {
    Auto,
    Manual {
        db: f64,
    },
    /// Airspy stages, dB.
    Stages {
        lna: f64,
        mixer: f64,
        vga: f64,
    },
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

/// RDS, as decoded so far.
#[derive(Debug, Clone, uniffi::Record)]
pub struct Rds {
    /// The station it was decoded from.
    pub station_hz: f64,
    pub station: Option<String>,
    pub radio_text: Option<String>,
    pub pi: u16,
    pub program_type: String,
    pub clock: Option<String>,
    pub alternative_frequencies_hz: Vec<u32>,
    pub blocks: u32,
    pub groups: u32,
}

impl From<fmradio::RdsInfo> for Rds {
    fn from(r: fmradio::RdsInfo) -> Self {
        Self {
            station_hz: 0.0,
            station: r.station,
            radio_text: r.radio_text,
            pi: r.pi,
            program_type: r.program_type,
            clock: r.clock,
            alternative_frequencies_hz: r.alternative_frequencies,
            blocks: r.blocks,
            groups: r.groups,
        }
    }
}

/// A Band III channel.
#[derive(Debug, Clone, uniffi::Record)]
pub struct DabChannel {
    pub name: String,
    pub frequency_hz: f64,
}

/// The DAB channels (5A–13F).
#[uniffi::export]
pub fn dab_channels() -> Vec<DabChannel> {
    dabradio::receiver::channels()
        .into_iter()
        .map(|(name, hz)| DabChannel {
            name: name.to_string(),
            frequency_hz: hz,
        })
        .collect()
}

/// A service of a DAB ensemble.
#[derive(Debug, Clone, uniffi::Record)]
pub struct DabService {
    pub sid: u32,
    pub label: String,
    /// kb/s.
    pub bitrate: Option<u16>,
    /// "DAB+" or "DAB"; None for a data service.
    pub coding: Option<String>,
    pub protection: Option<String>,
}

/// A DAB ensemble (multiplex) as far as decoded.
#[derive(Debug, Clone, uniffi::Record)]
pub struct DabEnsemble {
    pub id: Option<u16>,
    pub label: Option<String>,
    pub services: Vec<DabService>,
}

impl From<&dabradio::Ensemble> for DabEnsemble {
    fn from(e: &dabradio::Ensemble) -> Self {
        Self {
            id: e.id,
            label: e.label.clone(),
            services: e
                .services
                .iter()
                .map(|s| DabService {
                    sid: s.sid,
                    label: s.label.clone(),
                    bitrate: s.bitrate,
                    coding: s.coding.clone(),
                    protection: s.protection.clone(),
                })
                .collect(),
        }
    }
}

/// How well a DAB channel is received, 0–1.
#[derive(Debug, Clone, uniffi::Record)]
pub struct DabReception {
    /// The ensemble's description (FIC) decoded lately.
    pub fic: f32,
    /// The service's audio decoded lately (DAB+ superframes, or DAB MPEG
    /// Layer II frames); None before its audio starts.
    pub audio: Option<f32>,
}

/// A slideshow picture (MOT).
#[derive(Debug, Clone, uniffi::Record)]
pub struct DabSlide {
    pub data: Vec<u8>,
    /// `image/jpeg`, `image/png`.
    pub content_type: String,
    pub name: Option<String>,
}

/// The digital radio next to an FM station, in its channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, uniffi::Enum)]
pub enum DigitalSystem {
    /// China Digital Radio.
    Cdr,
    HdRadio,
}

#[derive(Debug, Clone, PartialEq, uniffi::Record)]
pub struct DigitalService {
    pub id: u16,
    /// How to call it: `701` (CDR), `HD1` (HD Radio).
    pub name: String,
    /// The station's own name for it, when broadcast (HD Radio only).
    pub label: Option<String>,
    /// What is on air, when broadcast (HD Radio only).
    pub title: Option<String>,
    pub artist: Option<String>,
}

/// The digital services next to an FM station, and how they are received.
#[derive(Debug, Clone, PartialEq, uniffi::Record)]
pub struct DigitalReception {
    pub station_hz: f64,
    pub system: DigitalSystem,
    pub services: Vec<DigitalService>,
    /// Modulation error ratio, dB: about 8 for CDR and 4 for HD Radio are
    /// needed for the sound.
    pub mer_db: f32,
    /// The services' data decoded lately, 0–1; None before the first.
    pub audio: Option<f32>,
    /// The service heard in place of FM. FM stays until the service chosen
    /// has sound, and comes back when it has none.
    pub playing: Option<u16>,
}

impl DigitalReception {
    pub(crate) fn new(station_hz: f64, reception: fmradio::digital::DigitalReception) -> Self {
        let services = reception
            .services
            .into_iter()
            .map(|service| DigitalService {
                id: service.id,
                name: reception.system.service_name(service.id),
                label: service.label,
                title: service.title,
                artist: service.artist,
            });
        Self {
            station_hz,
            system: match reception.system {
                fmradio::digital::DigitalSystem::Cdr => DigitalSystem::Cdr,
                fmradio::digital::DigitalSystem::Hd => DigitalSystem::HdRadio,
            },
            services: services.collect(),
            mer_db: reception.mer_db,
            audio: reception.audio,
            playing: reception.playing,
        }
    }
}

/// The FM band to scan, which depends on the country.
#[derive(Debug, Clone, Copy, uniffi::Record)]
pub struct FmScanBand {
    pub low_hz: f64,
    pub high_hz: f64,
    /// The channel grid: 100 kHz, 200 kHz in the Americas.
    pub step_hz: f64,
}

/// The FM band of a country (ISO 3166 code): 76–95 MHz in Japan,
/// 87.9–107.9 MHz by 200 kHz in the Americas, 87.5–108 MHz elsewhere.
#[uniffi::export]
pub fn fm_band_for_region(region: String) -> FmScanBand {
    let band = fmradio::FmBand::for_region(&region);
    FmScanBand {
        low_hz: band.low_hz,
        high_hz: band.high_hz,
        step_hz: band.step_hz,
    }
}

/// A station a scan found.
#[derive(Debug, Clone, uniffi::Record)]
pub struct ScanStation {
    pub frequency_hz: f64,
    /// Over the noise floor, dB.
    pub snr_db: f32,
    /// RDS, when heard during the scan.
    pub name: Option<String>,
    pub pi: Option<u16>,
    pub program_type: Option<String>,
}

/// An ensemble a DAB scan found.
#[derive(Debug, Clone, uniffi::Record)]
pub struct ScanEnsemble {
    /// The Band III channel: "11C".
    pub channel: String,
    pub frequency_hz: f64,
    pub id: Option<u16>,
    pub label: Option<String>,
    pub services: Vec<DabService>,
}

/// What a running session reports, from its thread.
#[uniffi::export(with_foreign)]
pub trait SessionListener: Send + Sync {
    /// Decoded audio: 48 kHz stereo, interleaved left/right.
    fn on_audio(&self, samples: Vec<f32>);
    /// RDS changed.
    fn on_rds(&self, rds: Rds);
    /// FM: the digital services next to the station changed (or their
    /// reception); None when there is no such signal.
    fn on_digital(&self, reception: Option<DigitalReception>);
    /// DAB: the ensemble changed (label, services).
    fn on_ensemble(&self, ensemble: DabEnsemble);
    /// DAB: the reception's quality (with the status).
    fn on_reception(&self, reception: DabReception);
    /// DAB: the service's dynamic label (DLS).
    fn on_dls(&self, text: String);
    /// DAB: a slideshow picture of the service.
    fn on_slide(&self, slide: DabSlide);
    /// The station's level after channel filtering (dBFS); for recordings
    /// the time reached (seconds since 1970, when the name tells) and the
    /// position (seconds from the start).
    fn on_status(&self, level_dbfs: f32, time: Option<f64>, position: Option<f64>);
    /// A line of the band's spectrum (while asked for), dB, from the
    /// lowest frequency (centre − rate/2) to the highest.
    fn on_spectrum(&self, center_hz: f64, sample_rate: u32, power_db: Vec<f32>);
    /// The device's sample rates (Hz), when it lists them (Airspy), on
    /// opening it.
    fn on_sample_rates(&self, sample_rates: Vec<u32>);
    /// FM scan: the share of the band done, 0–1.
    fn on_scan_progress(&self, fraction: f32);
    /// FM scan: a station found (and listened to).
    fn on_scan_station(&self, station: ScanStation);
    /// FM scan: ended (or cancelled), every station found, by frequency.
    fn on_scan_done(&self, stations: Vec<ScanStation>);
    /// A DAB scan: an ensemble found, then all of them.
    fn on_scan_ensemble(&self, ensemble: ScanEnsemble);
    fn on_scan_dab_done(&self, ensembles: Vec<ScanEnsemble>);
    /// An I/Q recording completed.
    fn on_recorded(&self, path: String);
    fn on_error(&self, message: String);
    /// The source ended or the session stopped. Nothing follows.
    fn on_stopped(&self);
}
