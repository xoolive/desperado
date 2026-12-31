//! From the I/Q of a localizer to its frames: one [`IlsFrame`] per window,
//! with the ident read over the last seconds. Shared by the command line and
//! the receiver.

use std::collections::HashMap;

use num_complex::Complex;

use super::ils_loc::{
    IlsFrame, IlsLocalizerDemodulator, IlsMorseCandidate, IlsMorseDebugInfo, compute_ddm,
};
use super::metrics;
use super::morse::MorseDecodeAttempt;

/// Demodulates one localizer and measures it window by window.
pub struct IlsProcessor {
    demodulator: IlsLocalizerDemodulator,
    /// Samples per window, at the audio rate
    window_samples: usize,
    /// Samples the ident is read from, at the audio rate
    morse_window_samples: usize,
    iq_count: usize,
    clip_count: usize,
    env_90: Vec<f64>,
    env_150: Vec<f64>,
    audio: Vec<f64>,
    morse_audio: Vec<f64>,
    /// The latest ident read, kept from window to window
    ident: Option<String>,
    tokens: Option<TokenHistory>,
}

impl IlsProcessor {
    pub fn new(
        sample_rate: u32,
        window_seconds: f64,
        morse_window_seconds: f64,
        debug_morse: bool,
    ) -> Self {
        let demodulator = IlsLocalizerDemodulator::new(sample_rate);
        let audio_rate = demodulator.audio_rate();
        Self {
            demodulator,
            window_samples: ((window_seconds * audio_rate).round() as usize).max(1),
            morse_window_samples: (morse_window_seconds * audio_rate).round() as usize,
            iq_count: 0,
            clip_count: 0,
            env_90: Vec::new(),
            env_150: Vec::new(),
            audio: Vec::new(),
            morse_audio: Vec::new(),
            ident: None,
            tokens: debug_morse.then(TokenHistory::default),
        }
    }

    pub fn audio_rate(&self) -> f64 {
        self.demodulator.audio_rate()
    }

    /// Demodulates a chunk, the localizer at `offset` Hz from its centre.
    /// Returns the audio (at [`audio_rate`](Self::audio_rate)), for playback.
    pub fn push(&mut self, samples: &[Complex<f32>], offset: f64) -> Vec<f64> {
        self.iq_count += samples.len();
        self.clip_count += samples
            .iter()
            .filter(|s| s.re.abs() >= 0.98 || s.im.abs() >= 0.98)
            .count();
        let (env_90, env_150, audio) = self.demodulator.demodulate(samples, offset);
        self.env_90.extend(env_90);
        self.env_150.extend(env_150);
        self.audio.extend(&audio);
        self.morse_audio.extend(&audio);
        audio
    }

    /// The next window, once complete. `timestamp` is that of its end.
    pub fn take_frame(&mut self, timestamp: f64, frequency_mhz: f64) -> Option<IlsFrame> {
        let n = self.window_samples;
        if self.audio.len() < n {
            return None;
        }
        let (env_90, env_150) = (&self.env_90[..n], &self.env_150[..n]);
        let audio = &self.audio[..n];
        let (ddm, mod_90, mod_150, strength) = compute_ddm(env_90, env_150, audio)
            .map_or((0.0, 0.0, 0.0, 0.0), |r| {
                (r.ddm, r.mod_90_hz, r.mod_150_hz, r.carrier_strength)
            });
        let quality = metrics::compute_ils_quality(
            audio,
            env_90,
            env_150,
            self.audio_rate(),
            Some(self.clip_count as f64 / self.iq_count.max(1) as f64),
        );
        self.iq_count = 0;
        self.clip_count = 0;
        let morse_debug = self.read_ident();
        self.audio.drain(..n);
        self.env_90.drain(..n);
        self.env_150.drain(..n);

        Some(
            IlsFrame::new(
                metrics::round_decimals(timestamp, 5),
                frequency_mhz,
                metrics::round_decimals(ddm, 4),
                metrics::round_decimals(mod_90, 2),
                metrics::round_decimals(mod_150, 2),
                metrics::round_decimals(strength, 4),
                self.ident.clone(),
            )
            .with_quality(quality)
            .with_morse_debug(morse_debug),
        )
    }

    fn read_ident(&mut self) -> Option<IlsMorseDebugInfo> {
        if self.morse_audio.len() < self.morse_window_samples {
            return None;
        }
        let (ident, tokens, attempts) = self.demodulator.decode_ident(&self.morse_audio);
        if ident.is_some() {
            self.ident = ident;
        }
        // Slide by half a window
        let keep = self.morse_window_samples / 2;
        if self.morse_audio.len() > self.morse_window_samples + keep {
            self.morse_audio.drain(..keep);
        }
        self.tokens.as_mut().map(|t| t.debug(tokens, attempts))
    }
}

/// Every word read so far, for `--debug-morse`.
#[derive(Default)]
pub(crate) struct TokenHistory(Vec<String>);

impl TokenHistory {
    /// Adds the words of a window: the candidates of three letters among all
    /// those read, most frequent first.
    pub(crate) fn debug(
        &mut self,
        tokens: Vec<String>,
        decode_attempts: Vec<MorseDecodeAttempt>,
    ) -> IlsMorseDebugInfo {
        self.0.extend(tokens);
        let mut counts: HashMap<String, usize> = HashMap::new();
        for token in &self.0 {
            let token = token.to_uppercase();
            if token.len() == 3 && token.chars().all(|c| c.is_ascii_alphabetic()) {
                *counts.entry(token).or_insert(0) += 1;
            }
        }
        let total: usize = counts.values().sum();
        let mut candidates: Vec<IlsMorseCandidate> = counts
            .into_iter()
            .map(|(token, count)| IlsMorseCandidate {
                token,
                count,
                confidence: count as f64 / total as f64,
            })
            .collect();
        candidates.sort_by(|a, b| b.count.cmp(&a.count).then_with(|| a.token.cmp(&b.token)));
        IlsMorseDebugInfo {
            candidates,
            total_tokens: self.0.len(),
            decode_attempts,
        }
    }
}
