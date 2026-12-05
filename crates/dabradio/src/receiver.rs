//! One DAB channel, from I/Q samples to the selected service's audio, text
//! and pictures.
//!
//! The chain is the one of the `dabradio` binary: DC removal and frequency
//! shift when the capture is not centred on the channel, resampling to
//! 2.048 MS/s, OFDM, the FIC for the ensemble and its services, then the MSC
//! of the selected service through the DAB+ or the MPEG Layer II decoder.

use crate::audio::{DabPlusDecoder, mp2::Mp2Decoder};
use crate::constants;
use crate::dab_resampler::DabResampler;
use crate::fic::{self, fib::AudioCoding, fib::EnsembleInfo};
use crate::msc::MscHandler;
use crate::ofdm::{self, processor::OfdmProcessor};
use crate::pad::PadData;
use desperado::dsp::DspBlock;
use desperado::dsp::rotate::Rotate;
use num_complex::Complex;
use tracing::{info, warn};

/// The decoded audio's rate: stereo, interleaved.
pub const AUDIO_RATE: u32 = 48_000;

/// A service of the ensemble.
#[derive(Debug, Clone, PartialEq)]
pub struct DabService {
    pub sid: u32,
    pub label: String,
    /// kb/s, when the subchannel is known.
    pub bitrate: Option<u16>,
    /// "DAB+", "DAB" or None for a data service.
    pub coding: Option<String>,
    pub protection: Option<String>,
}

/// The ensemble (the multiplex) as far as the FIC told so far.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Ensemble {
    pub id: Option<u16>,
    pub label: Option<String>,
    /// Audio services first, then by label.
    pub services: Vec<DabService>,
}

/// A MOT slideshow picture.
#[derive(Debug, Clone)]
pub struct Slide {
    pub data: Vec<u8>,
    pub content_type: String,
    pub name: Option<String>,
}

/// What a call to [`DabReceiver::process`] gave.
#[derive(Debug, Default)]
pub struct DabOutput {
    /// Interleaved stereo at [`AUDIO_RATE`].
    pub audio: Vec<f32>,
    /// The ensemble changed (labels, services).
    pub ensemble_changed: bool,
    /// The dynamic label (DLS) changed.
    pub dls: Option<String>,
    pub slides: Vec<Slide>,
    /// Mean input power, dBFS.
    pub level_dbfs: f32,
    /// The service's MSC logical frames as decoded (before the audio
    /// decoder), when [`DabReceiver::keep_logical_frames`].
    pub logical_frames: Vec<Vec<u8>>,
}

/// How well the channel is received.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct DabQuality {
    /// FIBs decoded in the last frames, 0–1 (smoothed).
    pub fic: f32,
    /// Audio decoded lately, 0–1 (smoothed): DAB+ superframes, or DAB
    /// (MPEG Layer II) frames; None before the service's audio starts.
    pub audio: Option<f32>,
    /// DAB+: superframes since the service started, and those that passed
    /// the Fire code and the Reed-Solomon correction.
    pub superframes: usize,
    pub superframes_ok: usize,
    pub fire_code_failures: usize,
    pub rs_failures: usize,
    pub rs_corrections: usize,
    pub au_crc_errors: usize,
    /// DAB (MPEG Layer II): frames decoded, and those that failed.
    pub mp2_frames: usize,
    pub mp2_errors: usize,
    /// MSC logical frames of the service (24 ms each).
    pub logical_frames: u64,
}

enum AudioDecoder {
    DabPlus(Box<DabPlusDecoder>),
    Mp2(Mp2Decoder),
}

pub struct DabReceiver {
    channel_hz: f64,
    shift: Option<Rotate>,
    resampler: Option<DabResampler>,
    ofdm: OfdmProcessor,
    ensemble: EnsembleInfo,
    published: Ensemble,
    wanted: Option<u32>,
    /// A service asked for by its label, until the FIC names it.
    wanted_label: Option<String>,
    playing: Option<u32>,
    msc: Option<MscHandler>,
    decoder: Option<AudioDecoder>,
    last_dls: Option<String>,
    sync: bool,
    frames: u64,
    fibs: u64,
    /// Logical frames in [`DabOutput::logical_frames`].
    pub keep_logical_frames: bool,
    /// An MPEG Layer II format the 48 kHz output cannot take, reported once.
    mp2_unsupported: bool,
    fic_quality: f32,
    audio_quality: Option<f32>,
    /// Audio frames (expected, decoded) at the last quality update.
    audio_seen: (f64, f64),
    /// MSC logical frames fed to the audio decoder.
    logical_frames: u64,
}

impl DabReceiver {
    /// Samples at `sample_rate` centred on `center_hz`; the channel at
    /// `channel_hz` (a Band III frequency).
    pub fn new(sample_rate: u32, center_hz: f64, channel_hz: f64) -> Result<Self, String> {
        let shift_hz = channel_hz - center_hz;
        if shift_hz.abs() + 768_000.0 > sample_rate as f64 / 2.0 {
            return Err(format!(
                "the channel at {:.3} MHz is outside the captured band",
                channel_hz / 1e6
            ));
        }
        let shift = (shift_hz.abs() >= 1.0).then(|| {
            Rotate::new(-2.0 * std::f32::consts::PI * shift_hz as f32 / sample_rate as f32)
        });
        let resampler = if sample_rate != constants::SAMPLE_RATE {
            Some(DabResampler::new(sample_rate)?)
        } else {
            None
        };
        Ok(Self {
            channel_hz,
            shift,
            resampler,
            ofdm: OfdmProcessor::new(),
            ensemble: EnsembleInfo::new(),
            published: Ensemble::default(),
            wanted: None,
            wanted_label: None,
            playing: None,
            msc: None,
            decoder: None,
            last_dls: None,
            sync: false,
            frames: 0,
            fibs: 0,
            keep_logical_frames: false,
            mp2_unsupported: false,
            fic_quality: 0.0,
            audio_quality: None,
            audio_seen: (0.0, 0.0),
            logical_frames: 0,
        })
    }

    /// The service to play (its SId), applied as soon as the FIC describes
    /// its subchannel. None stops the audio.
    pub fn select_service(&mut self, sid: Option<u32>) {
        self.wanted_label = None;
        if sid != self.wanted {
            self.wanted = sid;
            self.playing = None;
            self.msc = None;
            self.decoder = None;
            self.last_dls = None;
            self.audio_quality = None;
            self.audio_seen = (0.0, 0.0);
            self.logical_frames = 0;
            self.mp2_unsupported = false;
        }
    }

    /// OFDM frames (96 ms) and FIBs decoded so far.
    pub fn frames(&self) -> u64 {
        self.frames
    }

    pub fn fibs(&self) -> u64 {
        self.fibs
    }

    /// The FIC's whole description (subchannels, protection, unlabelled
    /// services), for listings.
    pub fn ensemble_info(&mut self) -> &EnsembleInfo {
        self.ensemble.resolve_services();
        &self.ensemble
    }

    /// The service to play by its label (case-insensitive), selected in
    /// the frame where the FIC first names it.
    pub fn select_service_label(&mut self, label: &str) {
        self.select_service(None);
        self.wanted_label = Some(label.trim().to_lowercase());
    }

    pub fn channel_hz(&self) -> f64 {
        self.channel_hz
    }

    pub fn selected_service(&self) -> Option<u32> {
        self.wanted
    }

    /// The service being decoded, once its subchannel is known.
    pub fn playing_service(&self) -> Option<u32> {
        self.playing
    }

    pub fn ensemble(&self) -> &Ensemble {
        &self.published
    }

    pub fn quality(&self) -> DabQuality {
        let mut quality = DabQuality {
            fic: self.fic_quality.clamp(0.0, 1.0),
            audio: self.audio_quality,
            logical_frames: self.logical_frames,
            ..Default::default()
        };
        match &self.decoder {
            Some(AudioDecoder::DabPlus(decoder)) => {
                let sf = &decoder.superframe;
                quality.superframes = sf.superframes_attempted;
                quality.superframes_ok = sf.superframes_decoded;
                quality.fire_code_failures = sf.fire_code_failures;
                quality.rs_failures = sf.rs_errors;
                quality.rs_corrections = sf.rs_corrections;
                quality.au_crc_errors = sf.au_crc_errors;
            }
            Some(AudioDecoder::Mp2(decoder)) => {
                quality.mp2_frames = decoder.frames_decoded;
                quality.mp2_errors = decoder.decode_errors;
            }
            None => {}
        }
        quality
    }

    /// FIBs were decoded in the last frame.
    pub fn has_sync(&self) -> bool {
        self.sync
    }

    pub fn process(&mut self, samples: &[Complex<f32>]) -> DabOutput {
        let mut out = DabOutput {
            level_dbfs: level_dbfs(samples),
            ..Default::default()
        };
        if samples.is_empty() {
            return out;
        }
        let mut samples = samples.to_vec();
        if let Some(rotate) = self.shift.as_mut() {
            // The capture's DC, once shifted, would land near the channel.
            let mean = samples.iter().sum::<Complex<f32>>() / samples.len() as f32;
            samples.iter_mut().for_each(|s| *s -= mean);
            samples = rotate.process(&samples);
        }
        if let Some(resampler) = self.resampler.as_mut() {
            samples = resampler.process(&samples);
        }
        if samples.is_empty() {
            return out;
        }

        for frame in self.ofdm.process(&samples) {
            self.frames += 1;
            let soft_bits = ofdm::decoder::dqpsk_decode(&frame.symbols);
            if soft_bits.len() < constants::FIC_SYMBOLS {
                continue;
            }
            let fibs = fic::handler::process_fic(&soft_bits[..constants::FIC_SYMBOLS]);
            let ratio = ((fibs.len() as f32 / 12.0) * 100.0).round().min(100.0) as u8;
            self.ofdm.set_fic_decode_ratio(ratio);
            self.sync = !fibs.is_empty();
            self.fic_quality += 0.1 * (fibs.len() as f32 / 12.0 - self.fic_quality);
            self.fibs += fibs.len() as u64;
            for fib in &fibs {
                self.ensemble.parse_fib(fib);
            }
            if !fibs.is_empty() && (self.frames < 20 || self.frames.is_multiple_of(10)) {
                out.ensemble_changed |= self.publish();
            }
            if let Some(label) = &self.wanted_label
                && let Some(service) = self.ensemble.services.values().find(|s| {
                    s.label.as_deref().map(|l| l.trim().to_lowercase()).as_ref() == Some(label)
                })
            {
                self.wanted = Some(service.service_id);
                self.wanted_label = None;
            }
            if self.msc.is_none() && self.wanted.is_some() && self.ensemble.has_services() {
                self.start_service();
            }
            let Some(msc) = self.msc.as_mut() else {
                continue;
            };
            let end = soft_bits.len().min(75);
            for symbol in &soft_bits[constants::FIC_SYMBOLS..end] {
                let Some(logical) = msc.feed_symbol(symbol) else {
                    continue;
                };
                self.logical_frames += 1;
                if self.keep_logical_frames {
                    out.logical_frames.push(logical.clone());
                }
                match self.decoder.as_mut() {
                    Some(AudioDecoder::DabPlus(decoder)) => {
                        let decoded = decoder.feed_frame_with_metadata(&logical);
                        out.audio.extend_from_slice(&decoded.pcm);
                        for item in decoded.metadata {
                            match item {
                                PadData::Dls(dls) => {
                                    let text = dls.text.trim().to_string();
                                    if self.last_dls.as_deref() != Some(&text) {
                                        self.last_dls = Some(text.clone());
                                        out.dls = Some(text);
                                    }
                                }
                                PadData::Mot(mot) => out.slides.push(Slide {
                                    data: mot.data,
                                    content_type: mot.content_type,
                                    name: mot.content_name,
                                }),
                            }
                        }
                    }
                    Some(AudioDecoder::Mp2(decoder)) => {
                        let decoded = decoder.feed_frame(&logical);
                        let (rate, channels) = (decoded.sample_rate, decoded.channels);
                        match decoded.into_stereo_48k() {
                            Some(pcm) => out.audio.extend_from_slice(&pcm),
                            None if !self.mp2_unsupported => {
                                self.mp2_unsupported = true;
                                warn!(
                                    sample_rate = rate,
                                    channels, "DAB (MPEG Layer II) format not supported at 48 kHz"
                                );
                            }
                            None => {}
                        }
                    }
                    None => {}
                }
            }
        }
        self.update_audio_quality();
        out
    }

    /// The share of audio decoded lately: DAB+ superframes that passed,
    /// or MPEG Layer II frames decoded for the 24 ms logical frames fed.
    fn update_audio_quality(&mut self) {
        let (expected, decoded) = match &self.decoder {
            Some(AudioDecoder::DabPlus(decoder)) => (
                decoder.superframe.superframes_attempted as f64,
                decoder.superframe.superframes_decoded as f64,
            ),
            // One Layer II frame is 1152 samples: one logical frame at
            // 48 kHz, two at 24 kHz.
            Some(AudioDecoder::Mp2(decoder)) if decoder.sample_rate > 0 => (
                self.logical_frames as f64 * 0.024 * decoder.sample_rate as f64 / 1152.0,
                decoder.frames_decoded as f64,
            ),
            _ => return,
        };
        let (new_expected, new_decoded) =
            (expected - self.audio_seen.0, decoded - self.audio_seen.1);
        if new_expected < 1.0 {
            return;
        }
        self.audio_seen = (expected, decoded);
        let ratio = (new_decoded / new_expected).clamp(0.0, 1.0) as f32;
        let quality = self.audio_quality.get_or_insert(ratio);
        *quality += 0.2 * (ratio - *quality);
    }

    fn start_service(&mut self) {
        let Some(sid) = self.wanted else { return };
        self.ensemble.resolve_services();
        let Some(service) = self.ensemble.services.get(&sid) else {
            return;
        };
        let Some(subch) = service
            .subchannel_id
            .and_then(|id| self.ensemble.subchannels.get(&id))
        else {
            return;
        };
        let decoder = match service.audio_coding {
            Some(AudioCoding::DabPlus) => {
                AudioDecoder::DabPlus(Box::new(DabPlusDecoder::new(subch.bitrate)))
            }
            Some(AudioCoding::MpegLayer2) => AudioDecoder::Mp2(Mp2Decoder::new()),
            Some(coding @ AudioCoding::Other(_)) => {
                warn!(?coding, "Unsupported DAB audio component type");
                self.wanted = None;
                return;
            }
            None => return,
        };
        let Some(msc) = MscHandler::new(subch) else {
            warn!(subchannel_id = subch.id, "Failed to initialize MSC handler");
            self.wanted = None;
            return;
        };
        info!(
            label = %service.label.as_deref().unwrap_or("(label pending)").trim(),
            service_id = format_args!("0x{:04X}", sid),
            subchannel_id = subch.id,
            subchannel_size_cu = subch.sub_size,
            uep_table_index = ?subch.uep_table_index,
            bitrate_kbps = subch.bitrate,
            protection = %if subch.is_eep {
                let opt = if subch.eep_option == 0 { "A" } else { "B" };
                format!("EEP {}-{}", subch.protection_level + 1, opt)
            } else {
                format!("UEP {}", subch.protection_level)
            },
            coding = ?service.audio_coding,
            "Decoding service"
        );
        self.msc = Some(msc);
        self.decoder = Some(decoder);
        self.playing = Some(sid);
    }

    /// Refreshes the published ensemble; true when it changed.
    fn publish(&mut self) -> bool {
        self.ensemble.resolve_services();
        let info = &self.ensemble;
        let mut services: Vec<DabService> = info
            .services
            .values()
            .filter_map(|s| {
                let label = s.label.as_deref()?.trim().to_string();
                let subch = s.subchannel_id.and_then(|id| info.subchannels.get(&id));
                Some(DabService {
                    sid: s.service_id,
                    label,
                    bitrate: subch.map(|c| c.bitrate).or(s.bitrate),
                    coding: match s.audio_coding {
                        Some(AudioCoding::DabPlus) => Some("DAB+".into()),
                        Some(AudioCoding::MpegLayer2) => Some("DAB".into()),
                        _ => None,
                    },
                    protection: s.protection.clone(),
                })
            })
            .collect();
        services.sort_by(|a, b| {
            (a.coding.is_none(), a.label.to_lowercase())
                .cmp(&(b.coding.is_none(), b.label.to_lowercase()))
        });
        let ensemble = Ensemble {
            id: info.ensemble_id,
            label: info.ensemble_label.as_deref().map(|l| l.trim().to_string()),
            services,
        };
        let changed = ensemble != self.published;
        self.published = ensemble;
        changed
    }
}

fn level_dbfs(samples: &[Complex<f32>]) -> f32 {
    if samples.is_empty() {
        return -120.0;
    }
    let power = samples.iter().map(|s| s.norm_sqr()).sum::<f32>() / samples.len() as f32;
    if power > 0.0 {
        10.0 * power.log10()
    } else {
        -120.0
    }
}

/// The Band III channel nearest to a frequency, with its centre (Hz).
pub fn nearest_channel(freq_hz: f64) -> (&'static str, f64) {
    let (name, freq, _) = constants::nearest_channel(freq_hz.max(0.0) as u32);
    (name, freq as f64)
}

/// The Band III channels: name and centre (Hz).
pub fn channels() -> Vec<(&'static str, f64)> {
    constants::band_iii_channels()
        .iter()
        .map(|&(name, freq)| (name, freq as f64))
        .collect()
}
