//! ILS (Instrument Landing System) localizer decoder.
//!
//! The ILS localizer provides lateral (left-right) guidance for precision aircraft landings.
//! This module demodulates ILS localizer signals to extract:
//! - **90 Hz tone**: Amplitude modulation deeper on left side of centreline
//! - **150 Hz tone**: Amplitude modulation deeper on right side of centreline
//! - **DDM (Difference in Depth of Modulation)**: Lateral deviation indicator (±0.155 at full scale)
//! - **Morse ident**: 4-letter station identifier on 1020 Hz tone
//!
//! ## Demodulation Process
//!
//! The `IlsDemodulator` processes raw I/Q samples or WAV audio through these steps:
//!
//! 1. **Channel filtering** (I/Q path): the localizer's channel, at about 45 kS/s
//! 2. **Carrier search**: the strongest line within ±8 kHz of the nominal frequency, where the
//!    receiver's error (−46 ppm are −5 kHz) or the carrier of a two-frequency localizer puts it
//! 3. **Narrow filtering**: ±1.5 kHz around that carrier, at 9 kHz
//! 4. **Synchronous AM detection**: the part of the signal in phase with the carrier. Unlike the
//!    magnitude, it keeps the tones of a carrier weaker than the noise of its channel
//! 5. **Dual bandpass filtering**:
//!    - 90 Hz tone: 80–100 Hz bandpass filter
//!    - 150 Hz tone: 140–160 Hz bandpass filter
//! 6. **Envelope extraction**: Hilbert transform → magnitude → envelope
//!
//! ## DDM Calculation
//!
//! The [`compute_ddm`] function computes:
//!
//! ```text
//! DDM = depth_90 - depth_150
//! ```
//!
//! Where `depth_90` and `depth_150` are the mean envelope amplitudes of the respective tones,
//! divided by the carrier: ICAO's definition. The needle's full scale is 0.155.
//!
//! Demodulated audio has lost the carrier. [`estimate_ddm`] then assumes the nominal sum of the
//! depths, 40 %: its sign and its zero are right, its scale is approximate.
//!
//! **Interpretation:**
//! - **DDM > +0.015**: 90 Hz dominant → left of centreline → fly right
//! - **|DDM| ≤ 0.015**: on centreline (a tenth of the full scale) → maintain
//! - **DDM < −0.015**: 150 Hz dominant → right of centreline → fly left
//!
//! ## Filter Design
//!
//! All filter parameters (cutoff frequencies, orders, thresholds) are centralized in
//! the filter configuration. Key design choices:
//! - **90/150 Hz BPF (order 4)**: Narrow passband (20 Hz wide) for tone isolation
//! - **Morse envelope LPF (16 Hz stated, ~8 Hz effective)**: Suppresses ~36 Hz Hilbert ripple
//!   while resolving 100 ms dots at 9 kHz audio rate
//! - **DDM sum threshold (1e-9)**: Prevents division by near-zero when both tones are at noise floor
//!
//! ## WAV File Processing
//!
//! For pre-recorded audio files, use `IlsDemodulator::new_at_audio_rate` to skip the I/Q
//! decimation path. For Morse ident extraction over long files, use
//! [`ident_envelope`] to apply zero-phase filtering across the
//! entire file at once, avoiding edge artifacts from rolling windowed filtering.
//!
//! Morse ident decoding is handled by the generic [`super::morse`] module.

use biquad::{Biquad, Coefficients, DirectForm2Transposed, ToHertz, Type};
use num_complex::Complex;
use serde::{Deserialize, Serialize};

// ── ILS Filter & Processing Constants ────────────────────────────────────────

/// ILS 90 Hz tone bandpass filter low cutoff (Hz).
///
/// ILS 90 Hz localizer tone: deeper on the left of runway centreline.
/// Bandpass range: 80–100 Hz captures the tone with sidebands.
pub const ILS_90HZ_BPF_LOW: f64 = 80.0;

/// ILS 90 Hz tone bandpass filter high cutoff (Hz).
pub const ILS_90HZ_BPF_HIGH: f64 = 100.0;

/// ILS 90 Hz tone bandpass filter order.
pub const ILS_90HZ_BPF_ORDER: usize = 4;

/// ILS 150 Hz tone bandpass filter low cutoff (Hz).
///
/// ILS 150 Hz localizer tone: deeper on the right of runway centreline.
/// Bandpass range: 140–160 Hz captures the tone with sidebands.
pub const ILS_150HZ_BPF_LOW: f64 = 140.0;

/// ILS 150 Hz tone bandpass filter high cutoff (Hz).
pub const ILS_150HZ_BPF_HIGH: f64 = 160.0;

/// ILS 150 Hz tone bandpass filter order.
pub const ILS_150HZ_BPF_ORDER: usize = 4;

/// ILS Morse ident bandpass filter low cutoff (Hz).
///
/// Isolates the 1020 Hz Morse ident tone from the AM-modulated carrier.
/// Bandpass range: 900–1100 Hz.
pub const ILS_MORSE_BPF_LOW: f64 = 900.0;

/// ILS Morse ident bandpass filter high cutoff (Hz).
pub const ILS_MORSE_BPF_HIGH: f64 = 1_100.0;

/// ILS Morse ident bandpass filter order (IIR).
///
/// ILS uses zero-phase IIR filtfilt for sharper, better-normalized
/// bandpass response compared to FIR. Order 2 with filtfilt (4 biquads total,
/// 2 forward + 2 backward) provides Q ≈ 5 at 1020 Hz center.
pub const ILS_MORSE_BPF_ORDER: usize = 2;

/// ILS Morse audio output bandpass filter low cutoff (Hz).
///
/// Matches analysis filter band (980-1060 Hz) for consistent audio output.
/// Uses stateful FIR implementation for streaming audio compatibility.
pub const ILS_MORSE_AUDIO_BPF_LOW: f64 = 980.0;

/// ILS Morse audio output bandpass filter high cutoff (Hz).
pub const ILS_MORSE_AUDIO_BPF_HIGH: f64 = 1_060.0;

/// ILS Morse audio output bandpass filter order.
///
/// Order 4 (65 taps FIR) provides smooth passband for audio output.
/// Applied to audio output only, not to signal measurements.
pub const ILS_MORSE_AUDIO_BPF_ORDER: usize = 4;

/// ILS Morse ident lowpass filter cutoff frequency (Hz).
///
/// Applied to the envelope of the 1020 Hz Morse tone.
/// The Hilbert envelope of a narrow-band 1020 Hz tone has residual
/// oscillation at ~36 Hz (from noise beating). 16 Hz stated cutoff
/// applied via cascaded-biquad filtfilt with order=4 has an effective
/// -3 dB at ~0.5 × stated = ~8 Hz, which suppresses the 36 Hz ripple
/// while resolving 100 ms dots at 9 kHz audio rate.
pub const ILS_MORSE_ENV_LPF_CUTOFF: f64 = 16.0;

/// ILS Morse ident lowpass filter order (IIR).
///
/// Applied via cascaded-biquad filtfilt; order 4 means 2 biquads
/// each direction (4 total) for sharper roll-off.
pub const ILS_MORSE_ENV_LPF_ORDER: usize = 4;

/// ILS DDM threshold for on-course: a tenth of the needle's full scale.
///
/// |DDM| ≤ 0.015 → on centreline
/// |DDM| > 0.015 → off centreline (left or right)
pub const ILS_DDM_ON_COURSE_THRESHOLD: f64 = 0.015;

/// Nominal sum of the 90 and 150 Hz modulation depths of a localizer.
pub const ILS_NOMINAL_MODULATION_SUM: f64 = 0.4;

/// ILS DDM computation threshold (minimum sum of 90 + 150 Hz).
///
/// If (mean_90 + mean_150) < this value, both tones are near zero
/// (noise floor) and DDM computation is unreliable. Fail gracefully.
pub const ILS_DDM_SUM_MIN: f64 = 1e-9;

/// ILS signal strength normalization factor.
///
/// Carrier strength = mean_envelope / this factor, clamped to [0, 1].
/// Typical normalized envelope magnitude is ~0.5, so dividing by 0.5
/// maps 0.5 → 1.0 (nominal), <0.1 → <0.2 (weak), >1.0 → 1.0 (clipped).
pub const ILS_CARRIER_NORMALIZATION: f64 = 0.5;

/// Minimum RMS value before signal is considered noise.
///
/// Used in signal normalization across both VOR and ILS.
/// Below this threshold, RMS-based normalization is skipped
/// to avoid amplifying noise floor.
pub const SIGNAL_RMS_MIN: f64 = 1e-10;

/// Minimum sum of modulation depths for ILS DDM calculation.
///
/// If both 90 Hz and 150 Hz tones are below noise floor,
/// DDM is undefined. This threshold gates the calculation.
pub const MODULATION_DEPTH_MIN: f64 = 1e-9;
use rustfft::{Fft, FftPlanner};
use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::Arc;

use super::error::{Error, IlsDdmResult, Result};
use super::morse;
use super::vor::DecimatingFir;
use crate::dsp_utils::{envelope, hilbert_transform};
use desperado::dsp::iir::{filtfilt_bandpass, filtfilt_lowpass};

/// Sample rate constants for ILS decoding
pub const ILS_SAMPLE_RATE_1_8M: u32 = 1_800_000;
pub const ILS_AUDIO_RATE: f64 = 9_000.0;

/// ILS side-of-centreline indication derived from DDM.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum IlsSide {
    /// DDM > +0.015: 90 Hz dominant, aircraft is left of centreline → fly right
    Left,
    /// |DDM| ≤ 0.015: on centreline
    OnCourse,
    /// DDM < −0.015: 150 Hz dominant, aircraft is right of centreline → fly left
    Right,
    /// No usable signal: the DDM means nothing (see [`IlsFrame::valid`])
    Unknown,
}

impl IlsSide {
    /// Classify lateral position from a DDM value.
    ///
    /// - `|ddm| ≤ 0.015` → [`OnCourse`](Self::OnCourse)
    /// - `ddm > 0.015`  → [`Left`](Self::Left) (90 Hz dominant, fly right)
    /// - `ddm < −0.015` → [`Right`](Self::Right) (150 Hz dominant, fly left)
    pub fn from_ddm(ddm: f64) -> Self {
        if ddm > ILS_DDM_ON_COURSE_THRESHOLD {
            IlsSide::Left
        } else if ddm < -ILS_DDM_ON_COURSE_THRESHOLD {
            IlsSide::Right
        } else {
            IlsSide::OnCourse
        }
    }
}

/// One decoded ILS localizer measurement covering approximately one second of audio.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct IlsFrame {
    /// Unix timestamp (seconds) of the end of this measurement window.
    pub timestamp: f64,
    /// Localizer centre frequency in MHz (derived from carrier offset + centre freq).
    pub frequency_mhz: f64,
    /// Difference in Depth of Modulation, as ICAO defines it: 90 Hz depth −
    /// 150 Hz depth, as a fraction of the carrier. Positive = left of
    /// centreline; the needle's full scale is 0.155.
    pub ddm: f64,
    /// The input had no carrier (demodulated audio): `ddm` and the depths
    /// assume a nominal localizer, see [`estimate_ddm`].
    #[serde(default)]
    pub ddm_estimated: bool,
    /// 90 Hz modulation depth as a percentage of total signal (0–100).
    pub mod_90_pct: f64,
    /// 150 Hz modulation depth as a percentage of total signal (0–100).
    pub mod_150_pct: f64,
    /// Mean signal strength (normalised 0–1), derived from the AM envelope.
    pub signal_strength: f64,
    /// Decoded Morse ident if present (e.g. `"IKLO"`).
    pub ident: Option<String>,
    /// Optional debug details about Morse decoding attempts and candidates.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub morse_debug: Option<IlsMorseDebugInfo>,
    /// Lateral position interpretation derived from DDM, `Unknown` if not valid.
    pub side: IlsSide,
    /// Whether the localizer's tones were received: see
    /// [`IlsSignalQuality::is_valid`].
    #[serde(default = "default_valid")]
    pub valid: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub signal_quality: Option<IlsSignalQuality>,
}

fn default_valid() -> bool {
    true
}

/// Reception of a localizer over one window
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct IlsSignalQuality {
    /// Fraction of I/Q samples hitting the ADC's ceiling (I/Q sources only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clipping_ratio: Option<f64>,
    /// Mean power in the channel, in dBFS (I/Q sources only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub level_dbfs: Option<f64>,
    /// SNR of each tone, over the 10 Hz around it. −30 dB at least, also
    /// when unavailable.
    pub snr_90hz_db: f64,
    pub snr_150hz_db: f64,
    /// Sum of the two modulation depths, in percent of the carrier: 40 % for
    /// a localizer (I/Q sources only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub modulation_sum_pct: Option<f64>,
    /// Spread of the DDM within the window (0.2 s pieces).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ddm_std: Option<f64>,
}

impl IlsSignalQuality {
    /// SNR required of the stronger tone, in dB
    const MIN_SNR_DB: f64 = 6.0;
    /// A quarter of the nominal sum of the modulation depths, in percent
    const MIN_MODULATION_SUM: f64 = 10.0;
    /// ICAO's maximum is 60 %, noise adds some. Beyond, the "carrier" is
    /// noise or a spurious line
    const MAX_MODULATION_SUM: f64 = 70.0;

    /// The stronger tone stands out of the noise and, where the carrier is
    /// known, modulates it as a localizer's would. An indicator of reception,
    /// not a navigation flag.
    pub fn is_valid(&self) -> bool {
        self.snr_90hz_db.max(self.snr_150hz_db) >= Self::MIN_SNR_DB
            && self.modulation_sum_pct.is_none_or(|sum| {
                (Self::MIN_MODULATION_SUM..=Self::MAX_MODULATION_SUM).contains(&sum)
            })
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct IlsMorseDebugInfo {
    pub candidates: Vec<IlsMorseCandidate>,
    pub total_tokens: usize,
    pub decode_attempts: Vec<morse::MorseDecodeAttempt>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct IlsMorseCandidate {
    pub token: String,
    pub count: usize,
    pub confidence: f64,
}

/// 4th order Butterworth lowpass of a complex signal, stateful.
struct ComplexLowpass([[DirectForm2Transposed<f64>; 2]; 2]);

impl ComplexLowpass {
    fn new(cutoff: f64, sample_rate: f64) -> Self {
        // Poles of a 4th order Butterworth filter
        const Q: [f64; 2] = [0.541_196_1, 1.306_563];
        let sections = Q.map(|q| {
            let coefficients =
                Coefficients::from_params(Type::LowPass, sample_rate.hz(), cutoff.hz(), q)
                    .expect("the cutoff is far below the audio rate");
            DirectForm2Transposed::new(coefficients)
        });
        Self([sections, sections])
    }

    /// Delay of the low frequencies, in seconds
    fn delay(cutoff: f64) -> f64 {
        2.613 / (2.0 * PI * cutoff)
    }

    fn run(&mut self, z: Complex<f64>) -> Complex<f64> {
        let [re, im] = &mut self.0;
        Complex::new(
            re.iter_mut().fold(z.re, |x, section| section.run(x)),
            im.iter_mut().fold(z.im, |x, section| section.run(x)),
        )
    }
}

/// Amplitude of a tone, sample by sample: the band around it is brought down
/// to 0 Hz, then lowpass filtered. The state goes on from chunk to chunk.
struct ToneDetector {
    oscillator: Complex<f64>,
    step: Complex<f64>,
    lowpass: ComplexLowpass,
}

impl ToneDetector {
    fn new(low: f64, high: f64, sample_rate: f64) -> Self {
        let center = (low + high) / 2.0;
        Self {
            oscillator: Complex::new(1.0, 0.0),
            step: Complex::from_polar(1.0, -2.0 * PI * center / sample_rate),
            lowpass: ComplexLowpass::new((high - low) / 2.0, sample_rate),
        }
    }

    fn envelope(&mut self, audio: &[f64]) -> Vec<f64> {
        let mut z = self.oscillator;
        let envelope = audio
            .iter()
            .map(|&x| {
                let shifted = z * x;
                z *= self.step;
                2.0 * self.lowpass.run(shifted).norm()
            })
            .collect();
        self.oscillator = z / z.norm();
        envelope
    }
}

/// From the I/Q to the AM audio of the localizer: channel filter, carrier
/// search and synchronous detection. The output does not depend on how the
/// input is cut in chunks.
struct Channel {
    /// Shifts the nominal frequency to 0 Hz, at the I/Q rate
    oscillator: Complex<f64>,
    /// Lowpass and decimation to about 45 kS/s
    wide: DecimatingFir,
    rate: f64,
    /// Channel samples not demodulated yet
    pending: Vec<Complex<f32>>,
    /// The latest `SEARCH` channel samples, where the carrier is searched
    recent: Vec<Complex<f32>>,
    fft: Arc<dyn Fft<f32>>,
    /// Frequency of the carrier from the nominal one, in Hz
    carrier: f64,
    /// Shifts the carrier to 0 Hz, at the channel's rate
    carrier_oscillator: Complex<f64>,
    /// Lowpass and decimation to the audio rate
    narrow: DecimatingFir,
    carrier_filter: ComplexLowpass,
    /// Samples waiting for the carrier's phase, delayed by its filter
    delayed: VecDeque<Complex<f64>>,
}

impl Channel {
    /// Channel samples demodulated at once: 0.09 s
    const BLOCK: usize = 4096;
    /// Channel samples where the carrier is searched: 0.36 s, bins of 2.7 Hz
    const SEARCH: usize = 16_384;
    /// The carrier is searched this far from the nominal frequency, in Hz.
    /// The next localizers are 50 kHz away.
    const RANGE: f64 = 8_000.0;
    /// Bandwidth on each side for the carrier alone, in Hz: far below its
    /// 90 Hz sidebands, above the error of the search
    const CARRIER_CUTOFF: f64 = 25.0;

    /// The channel, and the audio rate.
    fn new(sample_rate: f64) -> (Self, f64) {
        let wide = ((sample_rate / 45_000.0).round() as usize).max(1);
        let rate = sample_rate / wide as f64;
        let narrow = ((rate / ILS_AUDIO_RATE).round() as usize).max(1);
        let audio_rate = rate / narrow as f64;
        let delay = (ComplexLowpass::delay(Self::CARRIER_CUTOFF) * audio_rate).round() as usize;
        let channel = Self {
            oscillator: Complex::new(1.0, 0.0),
            // Flat over ±9 kHz, nothing folds there
            wide: DecimatingFir::with_band(sample_rate, wide, 20_000.0, 22_000.0),
            rate,
            pending: Vec::new(),
            recent: Vec::new(),
            fft: FftPlanner::new().plan_fft_forward(Self::SEARCH),
            carrier: 0.0,
            carrier_oscillator: Complex::new(1.0, 0.0),
            // Flat over ±1.5 kHz, nothing folds there
            narrow: DecimatingFir::with_band(rate, narrow, 3_000.0, 3_000.0),
            carrier_filter: ComplexLowpass::new(Self::CARRIER_CUTOFF, audio_rate),
            delayed: VecDeque::from(vec![Complex::new(0.0, 0.0); delay]),
        };
        (channel, audio_rate)
    }

    fn process(&mut self, iq: &[Complex<f32>], freq_offset: f64, sample_rate: f64) -> Vec<f64> {
        let shifted = shift(iq, freq_offset / sample_rate, &mut self.oscillator);
        self.pending.extend(self.wide.process(&shifted));
        let mut audio = Vec::new();
        while self.pending.len() >= Self::BLOCK {
            let block: Vec<_> = self.pending.drain(..Self::BLOCK).collect();
            self.recent.extend_from_slice(&block);
            let excess = self.recent.len().saturating_sub(Self::SEARCH);
            self.recent.drain(..excess);
            if let Some(carrier) = self.find_carrier() {
                self.carrier = carrier;
            }
            let shifted = shift(
                &block,
                self.carrier / self.rate,
                &mut self.carrier_oscillator,
            );
            for z in self.narrow.process(&shifted) {
                let z = Complex::new(f64::from(z.re), f64::from(z.im));
                let carrier = self.carrier_filter.run(z);
                self.delayed.push_back(z);
                let z = self.delayed.pop_front().unwrap_or(z);
                let level = carrier.norm();
                audio.push(if level > 0.0 {
                    (z * carrier.conj()).re / level
                } else {
                    0.0
                });
            }
        }
        audio
    }

    /// The strongest line of the channel, if it stands out of the noise.
    fn find_carrier(&self) -> Option<f64> {
        /// Power over the median of the spectrum. Noise exceeds the median
        /// 20 times once in 10⁶ bins; its strongest bin must not pull the
        /// frequency.
        const MIN_RATIO: f32 = 30.0;
        let n = self.recent.len() as f64;
        let mut spectrum: Vec<_> = self
            .recent
            .iter()
            .enumerate()
            .map(|(i, z)| z * (0.5 - 0.5 * (2.0 * PI * i as f64 / n).cos()) as f32)
            .collect();
        spectrum.resize(Self::SEARCH, Complex::new(0.0, 0.0));
        self.fft.process(&mut spectrum);
        let bin = self.rate / Self::SEARCH as f64;
        let range = ((Self::RANGE / bin) as isize).min(Self::SEARCH as isize / 2 - 1);
        let power = |k: isize| spectrum[k.rem_euclid(Self::SEARCH as isize) as usize].norm_sqr();
        let mut powers: Vec<f32> = (-range..=range).map(power).collect();
        let best = (-range..=range).max_by(|&a, &b| power(a).total_cmp(&power(b)))?;
        let (_, median, _) = powers.select_nth_unstable_by(range as usize, f32::total_cmp);
        if power(best) <= MIN_RATIO * *median {
            return None;
        }
        // Between the bins: the centre of the line
        let line = (best - 2..=best + 2).map(|k| (k as f64, f64::from(power(k))));
        let (sum, total) = line.fold((0.0, 0.0), |(s, t), (k, p)| (s + k * p, t + p));
        Some(sum / total * bin)
    }
}

/// Shift down by `frequency`, in cycles per sample. The oscillator goes on
/// from call to call.
fn shift(
    samples: &[Complex<f32>],
    frequency: f64,
    oscillator: &mut Complex<f64>,
) -> Vec<Complex<f32>> {
    let step = Complex::from_polar(1.0, -2.0 * PI * frequency);
    let mut z = *oscillator;
    let shifted = samples
        .iter()
        .map(|&s| {
            let shifted = s * Complex::new(z.re as f32, z.im as f32);
            z *= step;
            shifted
        })
        .collect();
    *oscillator = z / z.norm();
    shifted
}

/// ILS localizer demodulator.
///
/// Processes raw cf32 I/Q samples at 1.8 MSps and extracts 90 Hz / 150 Hz
/// tone envelopes needed to compute DDM.
pub struct IlsLocalizerDemodulator {
    /// Input I/Q sample rate in Hz.
    pub sample_rate: f64,
    /// Audio sample rate in Hz, about 9 kHz.
    pub audio_rate: f64,
    /// None for demodulated audio
    channel: Option<Channel>,

    // Filters applied at the decimated audio rate
    tone_90: ToneDetector,
    tone_150: ToneDetector,
}

impl IlsLocalizerDemodulator {
    /// Create a new demodulator for the given I/Q sample rate.
    ///
    /// 1.8 MSps yield a 9 kHz audio rate; other rates, the nearest one an
    /// integer decimation gives.
    pub fn new(sample_rate: u32) -> Self {
        let sample_rate = f64::from(sample_rate);
        let (channel, audio_rate) = Channel::new(sample_rate);
        Self {
            sample_rate,
            channel: Some(channel),
            ..Self::new_at_audio_rate(audio_rate)
        }
    }

    /// Create a demodulator that operates directly on audio-rate samples (e.g. from a WAV file).
    ///
    /// It has no channel filter: [`demodulate`](Self::demodulate) gives nothing, use
    /// [`demodulate_audio`](Self::demodulate_audio).
    pub fn new_at_audio_rate(audio_rate: f64) -> Self {
        Self {
            sample_rate: audio_rate,
            audio_rate,
            channel: None,
            tone_90: ToneDetector::new(ILS_90HZ_BPF_LOW, ILS_90HZ_BPF_HIGH, audio_rate),
            tone_150: ToneDetector::new(ILS_150HZ_BPF_LOW, ILS_150HZ_BPF_HIGH, audio_rate),
        }
    }

    /// Expose the audio (post-decimation) sample rate.
    pub fn audio_rate(&self) -> f64 {
        self.audio_rate
    }

    /// Process pre-demodulated audio samples (e.g. from a WAV file) and return the
    /// 90 Hz and 150 Hz tone envelopes, bypassing the I/Q decimation path.
    ///
    /// The input is the raw signed AM audio (bipolar signal).
    /// Returns `(env_90, env_150)`.
    pub fn filter_audio_envelopes(&mut self, audio: &[f64]) -> (Vec<f64>, Vec<f64>) {
        // Use IIR filtfilt bandpass instead of the broken ButterworthFilter::bandpass.
        //
        // The FIR bandpass (ButterworthFilter::bandpass) has only ~65 taps at 48 kHz;
        // it subtracts two independently-normalised lowpass filters, producing near-zero
        // response (~0.0001 instead of 0.04–0.10) due to normalization mismatch.
        // The IIR filtfilt_bandpass correctly extracts the 90/150 Hz tones.
        let tone_90 = filtfilt_bandpass(
            audio,
            ILS_90HZ_BPF_LOW,
            ILS_90HZ_BPF_HIGH,
            self.audio_rate,
            ILS_90HZ_BPF_ORDER,
        );
        let analytic_90 = hilbert_transform(&tone_90);
        let env_90 = envelope(&analytic_90);

        let tone_150 = filtfilt_bandpass(
            audio,
            ILS_150HZ_BPF_LOW,
            ILS_150HZ_BPF_HIGH,
            self.audio_rate,
            ILS_150HZ_BPF_ORDER,
        );
        let analytic_150 = hilbert_transform(&tone_150);
        let env_150 = envelope(&analytic_150);

        (env_90, env_150)
    }

    /// Decode Morse ident from pre-demodulated audio samples (WAV path).
    pub fn decode_ident_audio(
        &mut self,
        audio: &[f64],
    ) -> (Option<String>, Vec<String>, Vec<morse::MorseDecodeAttempt>) {
        self.decode_ident(audio)
    }

    /// Demodulate a chunk of I/Q samples.
    ///
    /// Performs the full demodulation pipeline on I/Q samples:
    /// channel filtering → carrier search → synchronous AM detection →
    /// envelopes of the two tones. The samples are demodulated by blocks of
    /// 0.09 s: what is left of a chunk comes with the next one.
    ///
    /// # Arguments
    ///
    /// - `iq_samples`: Raw I/Q samples at the configured input sample rate
    /// - `freq_offset`: Nominal frequency of the localizer from the centre of the I/Q (Hz); its
    ///   carrier is searched within 8 kHz
    ///
    /// # Returns
    ///
    /// A tuple of three vectors, all at the audio rate (see [`audio_rate`](Self::audio_rate)):
    ///
    /// - `env_90`: Instantaneous envelope of the 90 Hz tone (Hilbert magnitude)
    /// - `env_150`: Instantaneous envelope of the 150 Hz tone (Hilbert magnitude)
    /// - `audio_envelope`: AM audio with its carrier level, at audio rate (used for signal strength + ident)
    ///
    /// Returns empty vectors as long as no block is complete.
    pub fn demodulate(
        &mut self,
        iq_samples: &[Complex<f32>],
        freq_offset: f64,
    ) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
        let audio = self.channel.as_mut().map_or_else(Vec::new, |channel| {
            channel.process(iq_samples, freq_offset, self.sample_rate)
        });

        if audio.is_empty() {
            return (Vec::new(), Vec::new(), Vec::new());
        }

        // Extract 90 Hz and 150 Hz tone envelopes
        let (env_90, env_150) = self.extract_tones_and_audio(&audio);

        (env_90, env_150, audio)
    }

    /// Extract 90 Hz and 150 Hz tone envelopes from audio samples.
    ///
    /// This is the core tone extraction logic, factored out so it can be
    /// reused by both I/Q demodulation and direct audio processing paths.
    ///
    /// # Arguments
    ///
    /// - `audio`: Audio samples already at the target audio rate (e.g., 48 kHz)
    ///
    /// # Returns
    ///
    /// A tuple of:
    /// - `env_90`: Envelope of the 90 Hz modulation tone
    /// - `env_150`: Envelope of the 150 Hz modulation tone
    ///
    /// Both outputs are at the audio rate. Returns empty vectors if input is empty.
    pub fn extract_tones_and_audio(&mut self, audio: &[f64]) -> (Vec<f64>, Vec<f64>) {
        if audio.is_empty() {
            return (Vec::new(), Vec::new());
        }

        (self.tone_90.envelope(audio), self.tone_150.envelope(audio))
    }

    /// Demodulate pre-decimated audio to extract ILS 90/150 Hz tone envelopes.
    ///
    /// This method is used when audio is already available (e.g., from a WAV file)
    /// and doesn't need frequency shifting or the full I/Q demodulation pipeline.
    ///
    /// # Arguments
    ///
    /// - `audio_samples`: Audio samples at the configured audio rate
    ///
    /// # Returns
    ///
    /// A tuple of:
    /// - `env_90`: Envelope of the 90 Hz modulation tone
    /// - `env_150`: Envelope of the 150 Hz modulation tone
    /// - `audio_out`: The input audio (returned unchanged for pipeline compatibility)
    ///
    /// All outputs are at the audio rate. Returns empty vectors if input is empty.
    pub fn demodulate_audio(&mut self, audio_samples: &[f64]) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
        if audio_samples.is_empty() {
            return (Vec::new(), Vec::new(), Vec::new());
        }

        let (env_90, env_150) = self.extract_tones_and_audio(audio_samples);
        (env_90, env_150, audio_samples.to_vec())
    }

    /// Decode the 1020 Hz Morse ident from audio-rate samples.
    ///
    /// See [`ident_envelope`] and [`morse::decode_ils_ident`].
    pub fn decode_ident(
        &mut self,
        audio: &[f64],
    ) -> (Option<String>, Vec<String>, Vec<morse::MorseDecodeAttempt>) {
        if audio.len() < (self.audio_rate as usize / 2) {
            return (None, Vec::new(), Vec::new());
        }

        morse::decode_ils_ident(&ident_envelope(audio, self.audio_rate), self.audio_rate)
    }
}

/// Envelope of the 1020 Hz ident tone: zero-phase 900–1100 Hz bandpass, then
/// zero-phase lowpass of its magnitude.
///
/// Best computed at once over a whole recording, then sliced: the filters
/// need context on both sides.
pub fn ident_envelope(audio: &[f64], sample_rate: f64) -> Vec<f64> {
    let tone = filtfilt_bandpass(
        audio,
        ILS_MORSE_BPF_LOW,
        ILS_MORSE_BPF_HIGH,
        sample_rate,
        ILS_MORSE_BPF_ORDER,
    );
    filtfilt_lowpass(
        &envelope(&hilbert_transform(&tone)),
        ILS_MORSE_ENV_LPF_CUTOFF,
        sample_rate,
        ILS_MORSE_ENV_LPF_ORDER,
    )
}

/// Compute the ILS Difference in Depth of Modulation (DDM), as ICAO defines
/// it, from the envelopes of the tones and of the carrier over a window.
///
/// Fails if the window is empty, not finite, or without tones or carrier.
pub fn compute_ddm(
    env_90: &[f64],
    env_150: &[f64],
    audio_envelope: &[f64],
) -> Result<IlsDdmResult> {
    let (mean_90, mean_150, carrier) = mean_envelopes(env_90, env_150, audio_envelope)?;
    if carrier <= MODULATION_DEPTH_MIN {
        return Err(Error::DdmComputationFailed {
            reason: "no carrier".to_string(),
        });
    }
    Ok(IlsDdmResult::new(mean_90, mean_150, carrier, carrier))
}

/// Estimate the DDM from demodulated audio, which has lost its carrier: the
/// two depths are scaled to their nominal sum,
/// [`ILS_NOMINAL_MODULATION_SUM`].
///
/// The sign and the zero do not depend on this assumption, the scale does.
/// `audio_level` is only used for the signal strength.
pub fn estimate_ddm(env_90: &[f64], env_150: &[f64], audio_level: &[f64]) -> Result<IlsDdmResult> {
    let (mean_90, mean_150, level) = mean_envelopes(env_90, env_150, audio_level)?;
    let carrier = (mean_90 + mean_150) / ILS_NOMINAL_MODULATION_SUM;
    Ok(IlsDdmResult::new(mean_90, mean_150, carrier, level))
}

/// Means of the three envelopes, once checked.
fn mean_envelopes(env_90: &[f64], env_150: &[f64], audio: &[f64]) -> Result<(f64, f64, f64)> {
    let n = env_90.len().min(env_150.len()).min(audio.len());
    if n == 0 {
        return Err(Error::EmptyInput);
    }
    let [mean_90, mean_150, mean_audio] =
        [env_90, env_150, audio].map(|x| x[..n].iter().sum::<f64>() / n as f64);
    // A NaN or an infinity in the input ends up in its mean
    if ![mean_90, mean_150, mean_audio]
        .iter()
        .all(|x| x.is_finite())
    {
        return Err(Error::NonFiniteSignal);
    }
    if mean_90 + mean_150 < ILS_DDM_SUM_MIN {
        return Err(Error::DdmComputationFailed {
            reason: "both 90 Hz and 150 Hz modulation depths are near zero".to_string(),
        });
    }
    Ok((mean_90, mean_150, mean_audio))
}

impl IlsDdmResult {
    fn new(mean_90: f64, mean_150: f64, carrier: f64, level: f64) -> Self {
        Self {
            ddm: (mean_90 - mean_150) / carrier,
            mod_90_hz: (mean_90 / carrier * 100.0).min(100.0),
            mod_150_hz: (mean_150 / carrier * 100.0).min(100.0),
            carrier_strength: (level / ILS_CARRIER_NORMALIZATION).clamp(0.0, 1.0),
        }
    }
}

// ── Internal DSP helpers ──────────────────────────────────────────────────────

// ── Public constructor for IlsFrame ──────────────────────────────────────────

impl IlsFrame {
    /// Build an `IlsFrame` from pre-computed DDM components.
    pub fn new(
        timestamp: f64,
        frequency_mhz: f64,
        ddm: f64,
        mod_90_pct: f64,
        mod_150_pct: f64,
        signal_strength: f64,
        ident: Option<String>,
    ) -> Self {
        let side = IlsSide::from_ddm(ddm);
        Self {
            timestamp,
            frequency_mhz,
            ddm,
            ddm_estimated: false,
            mod_90_pct,
            mod_150_pct,
            signal_strength,
            ident,
            morse_debug: None,
            side,
            valid: true,
            signal_quality: None,
        }
    }

    /// Attach the quality metrics: they decide whether the frame is valid.
    pub fn with_quality(mut self, quality: IlsSignalQuality) -> Self {
        self.valid = quality.is_valid();
        if !self.valid {
            self.side = IlsSide::Unknown;
        }
        self.signal_quality = Some(quality);
        self
    }

    pub fn with_morse_debug(mut self, debug: Option<IlsMorseDebugInfo>) -> Self {
        self.morse_debug = debug;
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ddm_follows_icao() {
        // Half scale: 24 % and 16.25 %, with a carrier of 0.2
        let (env_90, env_150) = ([0.048; 100], [0.0325; 100]);
        let exact = compute_ddm(&env_90, &env_150, &[0.2; 100]).unwrap();
        assert!((exact.ddm - 0.0775).abs() < 1e-9, "{exact:?}");
        assert!((exact.mod_90_hz - 24.0).abs() < 1e-9, "{exact:?}");
        // Without carrier: from the nominal sum, 40 % instead of 40.25 %
        let estimate = estimate_ddm(&env_90, &env_150, &[0.5; 100]).unwrap();
        assert!((estimate.ddm - 0.0775 / 40.25 * 40.0).abs() < 1e-9);
        assert!((estimate.mod_90_hz + estimate.mod_150_hz - 40.0).abs() < 1e-9);
        // No carrier in I/Q
        assert!(compute_ddm(&env_90, &env_150, &[0.0; 100]).is_err());
    }

    /// White noise, uniform, of unit power
    fn noise(seed: u32) -> impl FnMut() -> f64 {
        let mut state = seed;
        move || {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            (f64::from(state) / f64::from(u32::MAX) - 0.5) * 12_f64.sqrt()
        }
    }

    /// A localizer 5091 Hz below its frequency, or noise alone; its carrier
    /// is `density` times the noise in 1 Hz.
    fn received(localizer: bool, density: f64, seconds: usize, seed: u32) -> Vec<Complex<f32>> {
        const RATE: usize = 240_000;
        let mut random = noise(seed);
        let sigma = 0.01 * (RATE as f64 / density / 2.0).sqrt();
        (0..RATE * seconds)
            .map(|i| {
                let phase = |f: f64| 2.0 * PI * (f * i as f64 / RATE as f64).fract();
                let am = 1.0 + 0.05 * phase(90.0).cos() + 0.27 * phase(150.0).cos();
                let level = if localizer { 0.01 * am } else { 0.0 };
                let z = Complex::from_polar(level, phase(-5_091.0));
                Complex::new(
                    (z.re + sigma * random()) as f32,
                    (z.im + sigma * random()) as f32,
                )
            })
            .collect()
    }

    /// Quality and DDM of each second, but the first
    fn measures(iq: &[Complex<f32>]) -> Vec<(bool, f64)> {
        let mut demodulator = IlsLocalizerDemodulator::new(240_000);
        let (env_90, env_150, audio) = demodulator.demodulate(iq, 0.0);
        let rate = demodulator.audio_rate();
        let n = rate as usize;
        (n..=audio.len() - n)
            .step_by(n)
            .map(|i| {
                let w = i..i + n;
                let (e90, e150, a) = (&env_90[w.clone()], &env_150[w.clone()], &audio[w]);
                let quality = crate::decoders::compute_ils_quality(a, e90, e150, rate, Some(0.0));
                (quality.is_valid(), compute_ddm(e90, e150, a).unwrap().ddm)
            })
            .collect()
    }

    #[test]
    fn weak_carrier_off_its_frequency() {
        // 33 dBHz: 3 dB below the noise of a 4 kHz channel
        let measures = measures(&received(true, 2_000.0, 5, 1));
        assert!(measures.len() >= 3);
        for (valid, ddm) in &measures {
            assert!(valid, "{measures:?}");
            assert!((ddm + 0.22).abs() < 0.06, "{measures:?}");
        }
    }

    #[test]
    fn noise_is_not_a_localizer() {
        let valid = (1..=4)
            .flat_map(|seed| measures(&received(false, 2_000.0, 5, seed)))
            .filter(|(valid, _)| *valid)
            .count();
        assert_eq!(valid, 0);
    }

    #[test]
    fn chunks_do_not_break_the_carrier() {
        // Off-tune carrier: its shift must go on from chunk to chunk
        let carrier: Vec<Complex<f32>> = (0..1_800_000)
            .map(|i| {
                let phase = 2.0 * PI * 5_091.0 * f64::from(i) / 1.8e6;
                Complex::new((0.1 * phase.cos()) as f32, (0.1 * phase.sin()) as f32)
            })
            .collect();
        let whole = IlsLocalizerDemodulator::new(1_800_000).demodulate(&carrier, 5_091.0);
        let mut demodulator = IlsLocalizerDemodulator::new(1_800_000);
        let chunked: Vec<f64> = carrier
            .chunks(100_200)
            .flat_map(|chunk| demodulator.demodulate(chunk, 5_091.0).2)
            .collect();
        assert_eq!(whole.2.len(), chunked.len());
        for (a, b) in whole.2.iter().zip(&chunked) {
            assert!((a - b).abs() < 1e-5, "{a} {b}");
        }
    }
}
