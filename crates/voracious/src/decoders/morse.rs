//! Generic Morse code parsing for radio navigation identifiers.
//!
//! This module provides reusable Morse code decoding functionality for extracting
//! 3-letter identifiers (VOR, NDB, ILS, DME, etc.) from modulated audio signals.
//!
//! The algorithm:
//! 1. Converts envelope signal to bit stream (threshold-based detection)
//! 2. Extracts run lengths to identify dots (short) vs dashes (long)
//! 3. Decodes Morse symbols to characters
//! 4. Extracts 3-letter sliding windows with minimum complexity
//! 5. Clusters near-matches (Hamming distance ≤ 1) and votes for consensus
//!
//! This approach handles noisy conditions by trying multiple thresholds and
//! clustering similar results rather than relying on a single decoding.

use serde::{Deserialize, Serialize};
use std::collections::HashMap;

/// Decode Morse ident from an audio signal envelope.
///
/// # Arguments
///
/// * `env` - Signal envelope (magnitude over time)
/// * `sample_rate` - Sample rate in Hz
///
/// # Returns
///
/// Tuple of (best_ident, all_tokens, decode_attempts)
/// - `best_ident`: Most likely 3-letter identifier (or None if no valid result)
/// - `all_tokens`: All extracted 3-letter tokens from all thresholds
/// - `decode_attempts`: Metadata about each threshold attempt (for debugging)
pub fn decode_morse_ident(
    env: &[f64],
    sample_rate: f64,
) -> (Option<String>, Vec<String>, Vec<MorseDecodeAttempt>) {
    if env.is_empty() {
        return (None, Vec::new(), Vec::new());
    }

    let (all_tokens, attempts) = decode_tokens_from_env(env, sample_rate);
    let ident = pick_best_ident(&all_tokens);
    (ident, all_tokens, attempts)
}

/// Decode the ident of an ILS from its envelope.
///
/// Unlike [`decode_morse_ident`], made for the three letters of a VOR, it
/// takes whole idents only, from 2 to 4 letters, with a silence on each
/// side, and rejects those whose elements do not keep to the Morse timing.
/// The same ident must come out of several thresholds.
pub fn decode_ils_ident(
    env: &[f64],
    sample_rate: f64,
) -> (Option<String>, Vec<String>, Vec<MorseDecodeAttempt>) {
    /// Thresholds, between the levels of the silence and of the tone
    const FRACTIONS: [f64; 5] = [0.3, 0.4, 0.5, 0.6, 0.7];
    let mut sorted = env.to_vec();
    sorted.sort_unstable_by(f64::total_cmp);
    let Some(last) = sorted.len().checked_sub(1) else {
        return (None, Vec::new(), Vec::new());
    };
    let level = |q: f64| sorted[(q * last as f64) as usize];
    let (silence, tone) = (level(0.1), level(0.95));

    let mut words = Vec::new();
    let mut attempts = Vec::new();
    for fraction in FRACTIONS {
        let threshold = silence + fraction * (tone - silence);
        let mut bits: Vec<bool> = env.iter().map(|&x| x > threshold).collect();
        suppress_short_runs(&mut bits, (sample_rate * 0.03).round().max(1.0) as usize);
        let runs = run_lengths(&bits);
        let on: Vec<usize> = runs.iter().filter(|r| r.0).map(|r| r.1).collect();
        let dot = estimate_dot_len(&on).filter(|dot| (0.05..=0.25).contains(&(dot / sample_rate)));
        let found = dot.map_or_else(Vec::new, |dot| whole_words(&runs, dot));
        attempts.push(MorseDecodeAttempt {
            threshold_k: fraction,
            on_ratio: on.iter().sum::<usize>() as f64 / bits.len() as f64,
            dot_ms: dot.map(|dot| dot * 1000.0 / sample_rate),
            tokens_found: found.len(),
            sample_tokens: found.iter().take(5).cloned().collect(),
        });
        words.extend(found);
    }

    let mut counts: HashMap<&str, usize> = HashMap::new();
    for word in &words {
        *counts.entry(word).or_insert(0) += 1;
    }
    let ident = counts
        .into_iter()
        .max_by_key(|&(word, n)| (n, std::cmp::Reverse(word)))
        // Most of the thresholds, and of what was read
        .filter(|&(_, n)| 2 * n > FRACTIONS.len() && 2 * n > words.len())
        .map(|(word, _)| word.to_string());
    (ident, words, attempts)
}

/// Decode the ident of a DME from the envelope of its tone, which is near 1
/// while it is keyed. Idents take up a few percent of the time, too few to
/// find their level; between them, a TACAN's envelope is not near 0. The
/// latest ident on which most thresholds agree is returned.
pub(crate) fn decode_keyed_ident(env: &[f64], sample_rate: f64) -> Option<String> {
    const FRACTIONS: [f64; 5] = [0.3, 0.4, 0.5, 0.6, 0.7];
    let mut sorted = env.to_vec();
    sorted.sort_unstable_by(f64::total_cmp);
    let silence = *sorted.get(sorted.len() / 2)?;
    let mut counts: HashMap<String, usize> = HashMap::new();
    for fraction in FRACTIONS {
        let threshold = silence + fraction * (0.95 - silence);
        let mut bits: Vec<bool> = env.iter().map(|&x| x > threshold).collect();
        suppress_short_runs(&mut bits, (sample_rate * 0.04).round().max(1.0) as usize);
        let runs = run_lengths(&bits);
        let on: Vec<usize> = runs.iter().filter(|r| r.0).map(|r| r.1).collect();
        let dot = estimate_dot_len(&on).filter(|dot| (0.05..=0.25).contains(&(dot / sample_rate)));
        if let Some(word) = dot.and_then(|dot| whole_words(&runs, dot).pop()) {
            *counts.entry(word).or_insert(0) += 1;
        }
    }
    counts
        .into_iter()
        .find(|&(_, n)| 2 * n > FRACTIONS.len())
        .map(|(word, _)| word)
}

/// The words of 2 to 4 letters between two silences, in regular Morse.
fn whole_words(runs: &[(bool, usize)], dot: f64) -> Vec<String> {
    // Silences between idents last seconds, those between letters 3 dots
    let is_silence = |&(on, n): &(bool, usize)| !on && n as f64 >= 5.0 * dot;
    let mut parts: Vec<_> = runs.split(is_silence).collect();
    // The first and the last may be cut by the window
    parts.pop();
    parts
        .into_iter()
        .skip(1)
        .filter_map(|part| {
            let word = regular_word(part, dot)?;
            (2..=4).contains(&word.len()).then_some(word)
        })
        .collect()
}

/// The letters of a word; None if an element, a gap or a letter is not valid.
fn regular_word(runs: &[(bool, usize)], dot: f64) -> Option<String> {
    let mut word = String::new();
    let mut code = String::new();
    for &(on, n) in runs {
        let dots = n as f64 / dot;
        match (on, dots) {
            (true, 0.5..1.8) => code.push('.'),
            (true, 2.2..4.0) => code.push('-'),
            (false, ..2.0) => {}
            (false, _) => word.push(morse_to_char(&std::mem::take(&mut code))?),
            _ => return None,
        }
    }
    word.push(morse_to_char(&code)?);
    word.chars()
        .all(|c| c.is_ascii_alphabetic())
        .then_some(word)
}

fn decode_tokens_from_env(env: &[f64], sample_rate: f64) -> (Vec<String>, Vec<MorseDecodeAttempt>) {
    let mean = env.iter().sum::<f64>() / env.len() as f64;
    let var = env
        .iter()
        .map(|x| {
            let d = x - mean;
            d * d
        })
        .sum::<f64>()
        / env.len() as f64;
    let std = var.sqrt();

    let mut out = Vec::new();
    let mut attempts = Vec::new();

    for k in [0.10, 0.20, 0.30, 0.40] {
        let thr = mean + k * std;
        let mut bits: Vec<bool> = env.iter().map(|&x| x > thr).collect();
        // Morse keying lasts tens/hundreds of milliseconds. Remove brief
        // threshold excursions before estimating dot length; otherwise a few
        // noise spikes can make the inferred clock arbitrarily fast.
        suppress_short_runs(&mut bits, (sample_rate * 0.02).round().max(1.0) as usize);

        let on_ratio = bits.iter().filter(|&&b| b).count() as f64 / bits.len() as f64;

        if let Some(tokens) = decode_tokens_from_bits(&bits, sample_rate) {
            let runs = run_lengths(&bits);
            let on_durations: Vec<usize> = runs
                .iter()
                .filter_map(|(on, n)| if *on { Some(*n) } else { None })
                .collect();

            let dot_samples = estimate_dot_len(&on_durations);
            let dot_ms = dot_samples.map(|d| d * 1000.0 / sample_rate);

            attempts.push(MorseDecodeAttempt {
                threshold_k: k,
                on_ratio,
                dot_ms,
                tokens_found: tokens.len(),
                sample_tokens: tokens.iter().take(5).cloned().collect(),
            });

            out.extend(tokens);
        } else {
            attempts.push(MorseDecodeAttempt {
                threshold_k: k,
                on_ratio,
                dot_ms: None,
                tokens_found: 0,
                sample_tokens: Vec::new(),
            });
        }
    }
    (out, attempts)
}

fn decode_tokens_from_bits(bits: &[bool], sample_rate: f64) -> Option<Vec<String>> {
    let on_ratio = bits.iter().filter(|&&b| b).count() as f64 / bits.len() as f64;
    // Idents are intermittent: a valid burst in a long window may have a
    // duty cycle far below 25%. Silence/continuous tone still fail this gate.
    if !(0.01..0.85).contains(&on_ratio) {
        return None;
    }

    let runs = run_lengths(bits);
    if runs.is_empty() {
        return None;
    }

    let on_durations: Vec<usize> = runs
        .iter()
        .filter_map(|(on, n)| if *on { Some(*n) } else { None })
        .collect();
    if on_durations.is_empty() {
        return None;
    }

    let dot = estimate_dot_len(&on_durations)?;
    // VOR/ILS identification is slow Morse, not arbitrary high-speed keying.
    // Band-limited noise can otherwise resemble very short dots and dashes.
    if !(0.05..=0.25).contains(&(dot / sample_rate)) {
        return None;
    }
    let mut symbols = Vec::<String>::new();
    let mut cur = String::new();

    for (on, n) in runs {
        if on {
            if (n as f64) <= 2.2 * dot {
                cur.push('.');
            } else {
                cur.push('-');
            }
        } else {
            let nf = n as f64;
            if nf >= 6.0 * dot {
                if !cur.is_empty() {
                    symbols.push(cur.clone());
                    cur.clear();
                }
                symbols.push("/".to_string());
            } else if nf >= 2.5 * dot && !cur.is_empty() {
                symbols.push(cur.clone());
                cur.clear();
            }
        }
    }
    if !cur.is_empty() {
        symbols.push(cur);
    }

    let has_dash = symbols.iter().any(|s| s.contains('-'));
    if !has_dash {
        return None;
    }

    // Build contiguous letter spans split by word boundaries.
    let mut spans: Vec<Vec<(char, bool)>> = Vec::new();
    let mut current: Vec<(char, bool)> = Vec::new();
    for s in symbols {
        if s == "/" {
            if !current.is_empty() {
                spans.push(current);
                current = Vec::new();
            }
            continue;
        }

        if let Some(ch) = morse_to_char(&s) {
            current.push((ch, s.len() >= 3));
        }
    }
    if !current.is_empty() {
        spans.push(current);
    }

    // Extract 3-letter sliding windows with at least two "complex" letters.
    let mut tokens = Vec::<String>::new();
    for span in spans {
        if span.len() < 3 {
            continue;
        }
        for i in 0..=(span.len() - 3) {
            let win = &span[i..i + 3];
            let complex_letters = win.iter().filter(|(_, c)| *c).count();
            let last_is_complex = win[2].1;
            if complex_letters < 2 || !last_is_complex {
                continue;
            }
            let mut t = String::with_capacity(3);
            for (ch, _) in win {
                t.push(*ch);
            }
            tokens.push(t);
        }
    }

    if tokens.is_empty() {
        None
    } else {
        Some(tokens)
    }
}

fn suppress_short_runs(bits: &mut [bool], min_samples: usize) {
    // First bridge short internal dropouts, then remove short on-pulses.
    // Never invent a pulse by filling a leading/trailing off-run.
    for value in [false, true] {
        let runs = run_lengths(bits);
        let mut start = 0;
        for (on, len) in runs {
            let end = start + len;
            if on == value && len < min_samples && (value || (start > 0 && end < bits.len())) {
                bits[start..end].fill(!value);
            }
            start = end;
        }
    }
}

pub fn run_lengths(bits: &[bool]) -> Vec<(bool, usize)> {
    if bits.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::new();
    let mut cur = bits[0];
    let mut n = 1usize;
    for &b in &bits[1..] {
        if b == cur {
            n += 1;
        } else {
            out.push((cur, n));
            cur = b;
            n = 1;
        }
    }
    out.push((cur, n));
    out
}

fn estimate_dot_len(on_durations: &[usize]) -> Option<f64> {
    let mut v: Vec<usize> = on_durations.iter().copied().filter(|&x| x > 1).collect();
    if v.is_empty() {
        return None;
    }
    v.sort_unstable();
    // A dash-heavy ident such as OCK has fewer than 50% dots. Averaging the
    // lower half mixes dashes into the dot estimate and can classify every
    // element as a dot. Anchor on the lower quartile, then average only the
    // nearby short-element cluster.
    let anchor = v[v.len() / 4] as f64;
    let short: Vec<_> = v
        .iter()
        .copied()
        .filter(|&n| (0.7 * anchor..=1.4 * anchor).contains(&(n as f64)))
        .collect();
    Some(short.iter().sum::<usize>() as f64 / short.len() as f64)
}

fn pick_best_ident(tokens: &[String]) -> Option<String> {
    let mut counts: HashMap<String, usize> = HashMap::new();
    for token in tokens {
        let t = token.to_uppercase();
        // Only accept 3-letter tokens with alphabetic characters (A-Z)
        if t.len() == 3 && t.chars().all(|c| c.is_ascii_alphabetic()) {
            *counts.entry(t).or_insert(0) += 1;
        }
    }

    if counts.is_empty() {
        return None;
    }

    // Cluster near-matches (Hamming distance <= 1), e.g. KLO vs KLT.
    let tokens: Vec<String> = counts.keys().cloned().collect();
    let mut best_center: Option<String> = None;
    let mut best_score = 0usize;
    for center in &tokens {
        let mut score = 0usize;
        for t in &tokens {
            if hamming3(center, t) <= 1 {
                score += counts.get(t).copied().unwrap_or(0);
            }
        }
        if score > best_score {
            best_score = score;
            best_center = Some(center.clone());
        }
    }

    let center = best_center?;
    let cluster: Vec<(String, usize)> = tokens
        .into_iter()
        .filter_map(|t| {
            if hamming3(&center, &t) <= 1 {
                Some((t.clone(), counts.get(&t).copied().unwrap_or(0)))
            } else {
                None
            }
        })
        .collect();

    consensus3(&cluster)
}

fn hamming3(a: &str, b: &str) -> usize {
    a.chars().zip(b.chars()).filter(|(x, y)| x != y).count()
}

fn consensus3(cluster: &[(String, usize)]) -> Option<String> {
    if cluster.is_empty() {
        return None;
    }

    let mut out = String::with_capacity(3);
    for pos in 0..3 {
        let mut hist: HashMap<char, usize> = HashMap::new();
        for (token, w) in cluster {
            if let Some(ch) = token.chars().nth(pos) {
                *hist.entry(ch).or_insert(0) += *w;
            }
        }
        let best = hist
            .into_iter()
            .max_by_key(|(ch, w)| (*w, std::cmp::Reverse(*ch)))
            .map(|(ch, _)| ch)?;
        out.push(best);
    }

    Some(out)
}

fn morse_to_char(code: &str) -> Option<char> {
    Some(match code {
        ".-" => 'A',
        "-..." => 'B',
        "-.-." => 'C',
        "-.." => 'D',
        "." => 'E',
        "..-." => 'F',
        "--." => 'G',
        "...." => 'H',
        ".." => 'I',
        ".---" => 'J',
        "-.-" => 'K',
        ".-.." => 'L',
        "--" => 'M',
        "-." => 'N',
        "---" => 'O',
        ".--." => 'P',
        "--.-" => 'Q',
        ".-." => 'R',
        "..." => 'S',
        "-" => 'T',
        "..-" => 'U',
        "...-" => 'V',
        ".--" => 'W',
        "-..-" => 'X',
        "-.--" => 'Y',
        "--.." => 'Z',
        "-----" => '0',
        ".----" => '1',
        "..---" => '2',
        "...--" => '3',
        "....-" => '4',
        "....." => '5',
        "-...." => '6',
        "--..." => '7',
        "---.." => '8',
        "----." => '9',
        _ => return None,
    })
}

/// Metadata about a single Morse decode attempt.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MorseDecodeAttempt {
    pub threshold_k: f64,
    pub on_ratio: f64,
    pub dot_ms: Option<f64>,
    pub tokens_found: usize,
    pub sample_tokens: Vec<String>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::decoders::ils_loc::ident_envelope;

    const RATE: f64 = 9_000.0;

    /// 15 s of audio: the ident every 6 s, 90 and 150 Hz tones, noise
    fn audio(codes: &[&str], tone: f64, noise: f64, seed: u32) -> Vec<f64> {
        const DOT: usize = 1_080; // 0.12 s
        let mut keyed = vec![false; 9_000];
        while keyed.len() < 135_000 {
            let start = keyed.len();
            for code in codes {
                for element in code.chars() {
                    keyed.extend(vec![true; DOT * if element == '-' { 3 } else { 1 }]);
                    keyed.extend(vec![false; DOT]);
                }
                keyed.extend(vec![false; 2 * DOT]);
            }
            keyed.resize((start + 54_000).max(keyed.len() + 5 * DOT), false);
        }
        keyed.truncate(135_000);
        let mut state = seed;
        keyed
            .iter()
            .enumerate()
            .map(|(i, &on)| {
                state ^= state << 13;
                state ^= state >> 17;
                state ^= state << 5;
                let random = f64::from(state) / f64::from(u32::MAX) * 2.0 - 1.0;
                let sine = |f: f64| (2.0 * std::f64::consts::PI * f * i as f64 / RATE).sin();
                let ident = if on { tone * sine(1020.0) } else { 0.0 };
                0.2 * sine(90.0) + 0.2 * sine(150.0) + ident + noise * random
            })
            .collect()
    }

    #[test]
    fn ils_idents_of_two_to_four_letters() {
        for (ident, codes) in [
            ("IKL", &["..", "-.-", ".-.."][..]),
            // The last letters are too short for the VOR's decoder
            ("NSA", &["-.", "...", ".-"]),
            ("TBN", &["-", "-...", "-."]),
            ("DF", &["-..", "..-."]),
            ("IMSE", &["..", "--", "...", "."]),
        ] {
            for seed in 1..=3 {
                let env = ident_envelope(&audio(codes, 0.1, 0.1, seed), RATE);
                assert_eq!(
                    decode_ils_ident(&env, RATE).0.as_deref(),
                    Some(ident),
                    "{seed}"
                );
            }
        }
    }

    #[test]
    fn no_ils_ident_in_noise() {
        for seed in 1..=15 {
            let env = ident_envelope(&audio(&[".."], 0.0, 0.1, seed), RATE);
            let (ident, words, _) = decode_ils_ident(&env, RATE);
            assert_eq!(ident, None, "{seed} {words:?}");
        }
        assert_eq!(decode_ils_ident(&[], RATE).0, None);
    }
}
