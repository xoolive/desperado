//! Morse monitoring through the system's default sound output. Playback gain,
//! filtering and resampling are independent of navigation measurements.

use biquad::{Biquad, Coefficients, DirectForm1, ToHertz, Type};
use crossbeam_channel::{Sender, TrySendError, bounded};
use num_complex::Complex;
use std::collections::VecDeque;
use std::io;
use std::time::{Duration, Instant};
use tinyaudio::prelude::*;

/// Playback sample rate in Hz.
pub const AUDIO_RATE: usize = 48_000;

/// Center of the ident band, in Hz.
const TONE: f64 = 1020.0;
/// Quality factor of the ident band, 80 Hz wide.
const BAND_Q: f64 = TONE / 80.0;

/// Stateful Morse monitor with peak normalization and a continuous linear
/// resampling grid. Does not access a sound device.
///
/// The ident's tone is followed within the 80 Hz around 1020 Hz, isolated by
/// a much narrower filter, and what does not stand out of the noise measured
/// beside it for as long as a dot is turned down: nothing is heard between
/// the idents.
pub struct MorseMonitor {
    rate: f64,
    /// The first sample: starting from the carrier's level avoids a transient
    offset: Option<f64>,
    band: [DirectForm1<f64>; 2],
    /// Brings `TONE` to 0 Hz
    oscillator: Complex<f64>,
    step: Complex<f64>,
    baseband: ComplexLowpass<1>,
    last: Complex<f64>,
    /// Rotation of the tone per sample, averaged: its argument is the
    /// distance from `TONE`
    rotation: Complex<f64>,
    /// Phase of the followed tone, from that of `TONE`
    phasor: Complex<f64>,
    narrow: ComplexLowpass<2>,
    /// Brings the bands on each side of the tone to 0 Hz
    sides: [Shifter; 2],
    /// Mean power of the noise there, and the weight of what it averages
    noise: (f64, f64),
    peak: f64,
    gate: Gate,
    previous: Option<f32>,
    phase: f64,
    processed: usize,
}

/// A band brought to 0 Hz, as wide as the one kept around the tone.
struct Shifter {
    oscillator: Complex<f64>,
    step: Complex<f64>,
    lowpass: ComplexLowpass<2>,
}

impl Shifter {
    fn new(center: f64, rate: f64) -> io::Result<Self> {
        Ok(Self {
            oscillator: Complex::new(1.0, 0.0),
            step: Complex::from_polar(1.0, -std::f64::consts::TAU * center / rate),
            lowpass: ComplexLowpass::new(MorseMonitor::HALF_WIDTH, rate)?,
        })
    }

    fn run(&mut self, x: f64) -> Complex<f64> {
        let z = self.lowpass.run(self.oscillator * x);
        self.oscillator *= self.step;
        z
    }
}

/// Lets through what stays open for the length of a short dot, from its very
/// beginning: the sound is delayed by as much.
struct Gate {
    /// Samples per block: the opening is decided once per block
    block: usize,
    count: usize,
    delayed: VecDeque<f64>,
    /// Openings asked for the latest blocks
    asked: VecDeque<f64>,
    /// Their least over `BLOCKS` blocks
    kept: VecDeque<f64>,
    /// Gains at the ends of the block being played
    ramp: (f64, f64),
}

impl Gate {
    /// Length of the shortest sound let through, in blocks of 5 ms
    const BLOCKS: usize = 13;

    fn new(rate: f64) -> Self {
        let block = (rate * 0.005).round().max(1.0) as usize;
        Self {
            block,
            count: 0,
            delayed: VecDeque::from(vec![0.0; block * Self::BLOCKS]),
            asked: VecDeque::from(vec![0.0; Self::BLOCKS]),
            kept: VecDeque::from(vec![0.0; Self::BLOCKS]),
            ramp: (0.0, 0.0),
        }
    }

    fn run(&mut self, x: f64, opening: impl FnOnce() -> f64) -> f64 {
        self.delayed.push_back(x);
        let x = self.delayed.pop_front().unwrap_or(0.0);
        let position = self.count as f64 / self.block as f64;
        let gain = self.ramp.0 + (self.ramp.1 - self.ramp.0) * position;
        self.count += 1;
        if self.count == self.block {
            self.count = 0;
            let push = |values: &mut VecDeque<f64>, value| {
                values.pop_front();
                values.push_back(value);
            };
            push(&mut self.asked, opening());
            push(
                &mut self.kept,
                self.asked.iter().copied().fold(1.0, f64::min),
            );
            self.ramp = (self.ramp.1, self.kept.iter().copied().fold(0.0, f64::max));
        }
        x * gain
    }
}

/// Butterworth lowpass of a complex signal, of order 2 `N`.
struct ComplexLowpass<const N: usize>([[DirectForm1<f64>; N]; 2]);

impl<const N: usize> ComplexLowpass<N> {
    fn new(cutoff: f64, rate: f64) -> io::Result<Self> {
        let mut sections = Vec::with_capacity(N);
        for k in 0..N {
            let angle = std::f64::consts::PI * (2 * k + 1) as f64 / (4 * N) as f64;
            let coefficients =
                Coefficients::from_params(Type::LowPass, rate.hz(), cutoff.hz(), 0.5 / angle.cos())
                    .map_err(|e| io::Error::other(format!("Morse playback filter: {e:?}")))?;
            sections.push(coefficients);
        }
        let sections: [_; N] = std::array::from_fn(|k| DirectForm1::new(sections[k]));
        Ok(Self([sections, sections]))
    }

    fn run(&mut self, z: Complex<f64>) -> Complex<f64> {
        let [re, im] = &mut self.0;
        Complex::new(
            re.iter_mut().fold(z.re, |x, section| section.run(x)),
            im.iter_mut().fold(z.im, |x, section| section.run(x)),
        )
    }
}

impl MorseMonitor {
    /// Half-width of the band kept around the tone, in Hz. A dot lasts some
    /// 0.1 s: narrower, it would lose its shape.
    const HALF_WIDTH: f64 = 18.0;
    /// Nothing is heard or measured before: the demodulator and the filters
    /// settle, in seconds
    const SETTLING: f64 = 0.15;
    /// Averaging time of the tone's frequency, in seconds
    const TRACKING: f64 = 3.0;
    /// Release time of the peak level, in seconds
    const RELEASE: f64 = 4.0;
    /// The noise is measured this far from 1020 Hz, on each side
    const SIDE: f64 = 75.0;
    /// Averaging time of the noise, in seconds
    const NOISE: f64 = 1.0;
    /// Levels between which the sound opens: as fractions of the peak, and
    /// as multiples of the noise (which exceeds them 3 % and 0.1 % of the time)
    const OPEN_PEAK: (f64, f64) = (0.25, 0.5);
    const OPEN_NOISE: (f64, f64) = (1.85, 2.6);
    /// Gain in the silences: −40 dB
    const SILENCE: f64 = 0.01;

    /// Configure monitoring for the demodulator's actual audio rate.
    pub fn new(input_rate: f64) -> io::Result<Self> {
        if !input_rate.is_finite() || input_rate <= 2200.0 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "Invalid Morse audio rate",
            ));
        }
        // Unlike a 65-tap FIR at 48 kHz, these biquads can isolate the 80 Hz
        // ident band without attenuating its center into PCM16 quantization.
        let coefficients =
            Coefficients::from_params(Type::BandPass, input_rate.hz(), TONE.hz(), BAND_Q)
                .map_err(|e| io::Error::other(format!("Morse playback filter: {e:?}")))?;
        Ok(Self {
            rate: input_rate,
            offset: None,
            band: [
                DirectForm1::new(coefficients),
                DirectForm1::new(coefficients),
            ],
            oscillator: Complex::new(1.0, 0.0),
            step: Complex::from_polar(1.0, -std::f64::consts::TAU * TONE / input_rate),
            baseband: ComplexLowpass::new(60.0, input_rate)?,
            last: Complex::new(0.0, 0.0),
            rotation: Complex::new(0.0, 0.0),
            phasor: Complex::new(1.0, 0.0),
            narrow: ComplexLowpass::new(Self::HALF_WIDTH, input_rate)?,
            sides: [
                Shifter::new(TONE - Self::SIDE, input_rate)?,
                Shifter::new(TONE + Self::SIDE, input_rate)?,
            ],
            noise: (0.0, 0.0),
            peak: 0.0,
            gate: Gate::new(input_rate),
            previous: None,
            phase: 0.0,
            processed: 0,
        })
    }

    /// One input sample to one output sample, at the input rate.
    fn filter(&mut self, sample: f64) -> f32 {
        let sample = if sample.is_finite() { sample } else { 0.0 };
        let mut x = sample - *self.offset.get_or_insert(sample);
        let [below, above] = &mut self.sides;
        let noise = (below.run(x).norm_sqr() + above.run(x).norm_sqr()) / 2.0;
        for filter in &mut self.band {
            // Its gain at the centre is Q: back to 1, to compare with the noise
            x = filter.run(x) / BAND_Q;
        }
        let z = self.baseband.run(self.oscillator * x);
        self.oscillator *= self.step;
        self.processed = self.processed.saturating_add(1);
        let elapsed = self.processed as f64 / self.rate - Self::SETTLING;
        if elapsed < 0.0 {
            return 0.0;
        }

        // Follow the tone. Weighted by the power: the noise of the silences
        // counts little, and it is centred.
        let weight = 1.0 / (Self::TRACKING * self.rate);
        self.rotation += (z * self.last.conj() * z.norm_sqr() - self.rotation) * weight;
        self.last = z;
        let limit = std::f64::consts::TAU * 50.0 / self.rate;
        let turn = Complex::from_polar(1.0, self.rotation.arg().clamp(-limit, limit));
        self.phasor *= turn;

        let tone = self.narrow.run(z * self.phasor.conj());
        let level = tone.norm();
        self.peak = level.max(self.peak * (-1.0 / (Self::RELEASE * self.rate)).exp());
        // Back to the tone's own pitch
        let heard = (tone * self.phasor * self.oscillator.conj()).re;
        if self.processed.is_multiple_of(1024) {
            self.oscillator /= self.oscillator.norm();
            self.phasor /= self.phasor.norm();
            for side in &mut self.sides {
                side.oscillator /= side.oscillator.norm();
            }
        }

        let weight = 1.0 / (Self::NOISE * self.rate);
        self.noise.0 += (noise - self.noise.0) * weight;
        self.noise.1 += (1.0 - self.noise.1) * weight;
        let noise = (self.noise.0 / self.noise.1).sqrt();

        let peak = self.peak.max(1e-12);
        let opening = || {
            let low = (Self::OPEN_PEAK.0 * peak).max(Self::OPEN_NOISE.0 * noise);
            let high = (Self::OPEN_PEAK.1 * peak).max(Self::OPEN_NOISE.1 * noise);
            let open = ((level - low) / (high - low)).clamp(0.0, 1.0);
            Self::SILENCE + (1.0 - Self::SILENCE) * open * open * (3.0 - 2.0 * open)
        };
        let gain = (0.2 / peak).min(100_000.0);
        let heard = self.gate.run(heard * gain, opening);
        heard.clamp(-0.2, 0.2) as f32
    }

    /// Render normalized mono PCM at [`AUDIO_RATE`], preserving state across
    /// chunks. It lags by about 0.1 s, and starts by a short silence while filters settle.
    pub fn process(&mut self, input: &[f64]) -> Vec<f32> {
        let mut output = Vec::new();
        let step = self.rate / AUDIO_RATE as f64;
        for &sample in input {
            let current = self.filter(sample);
            match self.previous {
                None => {
                    output.push(current);
                    self.phase = step;
                }
                Some(previous) => {
                    while self.phase <= 1.0 {
                        output.push(previous + (current - previous) * self.phase as f32);
                        self.phase += step;
                    }
                    self.phase -= 1.0;
                }
            }
            self.previous = Some(current);
        }
        output
    }
}

/// The ident of a DME, made anew from the envelope of its tone: pulses are
/// not a sound. Nothing is heard between the idents.
#[derive(Default)]
pub struct DmeTone {
    previous: f64,
    phase: f64,
}

impl DmeTone {
    /// Renders values of the envelope as mono PCM at [`AUDIO_RATE`], see
    /// [`DmeProcessor::push`](crate::decoders::DmeProcessor::push).
    pub fn process(&mut self, envelope: &[f64]) -> Vec<f32> {
        use crate::decoders::dme::{DME_ENVELOPE_RATE, DME_IDENT_TONE};
        let count = (f64::from(AUDIO_RATE as u32) / DME_ENVELOPE_RATE) as usize;
        let step = std::f64::consts::TAU * DME_IDENT_TONE / AUDIO_RATE as f64;
        let mut output = Vec::with_capacity(envelope.len() * count);
        for &value in envelope {
            // Replies are regular by chance up to about one half
            let gain = ((value - 0.5) / 0.25).clamp(0.0, 1.0);
            for i in 0..count {
                let gain = self.previous + (gain - self.previous) * i as f64 / count as f64;
                output.push((0.2 * gain * self.phase.sin()) as f32);
                self.phase = (self.phase + step) % std::f64::consts::TAU;
            }
            self.previous = gain;
        }
        output
    }
}

/// Sound device guard and bounded mono playback queue.
pub struct AudioOutput {
    /// Non-blocking sample sender, retained for existing callers.
    pub tx: Sender<f32>,
    _device: Option<Box<dyn std::any::Any>>,
    file_playback: bool,
    failed: bool,
    monitor: Option<MorseMonitor>,
}

impl AudioOutput {
    /// Open non-blocking playback. Returns `None` if device initialization fails.
    pub fn new(buffer_size: usize) -> Option<Self> {
        Self::open(buffer_size, false).ok()
    }

    /// Open the default output device. File playback uses bounded backpressure
    /// and drains the tail on normal drop; live playback stays non-blocking so
    /// an audio consumer cannot stall acquisition. No system volume is changed.
    pub fn open(buffer_size: usize, file_playback: bool) -> io::Result<Self> {
        if buffer_size == 0 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "Audio buffer must be positive",
            ));
        }
        let (tx, rx) = bounded::<f32>(buffer_size);
        let config = OutputDeviceParameters {
            channels_count: 1,
            sample_rate: AUDIO_RATE,
            channel_sample_count: 1024,
        };
        let device = run_output_device(config, move |output| {
            for sample in output.iter_mut() {
                *sample = rx.try_recv().unwrap_or(0.0);
            }
        })
        .map_err(|e| io::Error::other(format!("Cannot open default audio output: {e}")))?;
        Ok(Self {
            tx,
            _device: Some(Box::new(device)),
            file_playback,
            failed: false,
            monitor: None,
        })
    }

    /// Monitor demodulated audio without modifying decoder buffers. File sends
    /// wait for consumption rather than silently dropping most of a fast file.
    pub fn write_morse(&mut self, samples: &[f64], input_rate: f64) -> io::Result<()> {
        if self.monitor.as_ref().is_none_or(|m| m.rate != input_rate) {
            self.monitor = Some(MorseMonitor::new(input_rate)?);
        }
        let rendered = self
            .monitor
            .as_mut()
            .expect("monitor initialized above")
            .process(samples);
        self.write(&rendered)
    }

    /// Queue samples at [`AUDIO_RATE`]: files wait for their consumption,
    /// live sources drop what does not fit.
    pub fn write(&mut self, samples: &[f32]) -> io::Result<()> {
        for &sample in samples {
            if self.file_playback {
                if let Err(e) = self.tx.send_timeout(sample, Duration::from_secs(2)) {
                    self.failed = true;
                    return Err(io::Error::other(format!(
                        "Audio output stopped consuming samples: {e}"
                    )));
                }
            } else {
                match self.send(sample) {
                    Ok(()) | Err(TrySendError::Full(_)) => {}
                    Err(TrySendError::Disconnected(_)) => {
                        self.failed = true;
                        return Err(io::Error::other("Audio output disconnected"));
                    }
                }
            }
        }
        Ok(())
    }

    /// Send a clamped sample without blocking (full buffers return an error).
    pub fn send(&self, sample: f32) -> Result<(), TrySendError<f32>> {
        self.tx.try_send(sample.clamp(-1.0, 1.0))
    }

    /// Send as many samples as the current queue can accept without blocking.
    pub fn send_batch(&self, samples: &[f32]) -> usize {
        let mut sent = 0;
        for &sample in samples {
            if self.send(sample).is_err() {
                break;
            }
            sent += 1;
        }
        sent
    }

    /// Silence now: what is queued is not played out on drop (stopping a
    /// playback, rather than ending a file).
    pub fn discard(&mut self) {
        self.failed = true;
    }

    /// Number of queued samples.
    pub fn buffer_fill(&self) -> usize {
        self.tx.len()
    }

    /// Whether more than 80% of the bounded queue is occupied.
    pub fn is_buffer_full(&self) -> bool {
        self.buffer_fill() > self.tx.capacity().unwrap_or(1) * 4 / 5
    }
}

impl Drop for AudioOutput {
    fn drop(&mut self) {
        if !self.file_playback || self.failed {
            return;
        }
        let max_wait = Duration::from_secs_f64(
            self.tx.capacity().unwrap_or(0) as f64 / AUDIO_RATE as f64 + 1.0,
        );
        let start = Instant::now();
        while !self.tx.is_empty() && start.elapsed() < max_wait {
            std::thread::sleep(Duration::from_millis(10));
        }
        // CoreAudio has two queued 1024-frame buffers beyond the channel.
        std::thread::sleep(Duration::from_millis(50));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    #[test]
    fn a_dme_ident_is_a_tone_between_silences() {
        let mut envelope = vec![0.3; 50];
        envelope.extend([0.9; 30]);
        envelope.extend([0.3; 50]);
        let mut whole = DmeTone::default();
        let output = whole.process(&envelope);
        assert_eq!(output.len(), 130 * AUDIO_RATE / 100);
        let peak = |x: &[f32]| x.iter().fold(0.0_f32, |m, v| m.max(v.abs()));
        assert_eq!(peak(&output[..50 * 480]), 0.0);
        assert!((peak(&output[52 * 480..78 * 480]) - 0.2).abs() < 1e-3);
        assert_eq!(peak(&output[82 * 480..]), 0.0);
        // Same sound whatever the chunks
        let mut parts = DmeTone::default();
        let pieces: Vec<f32> = envelope.chunks(7).flat_map(|c| parts.process(c)).collect();
        assert_eq!(pieces, output);
    }

    #[test]
    fn faint_morse_is_audible_finite_and_limited() {
        let input: Vec<_> = (0..48000)
            .map(|i| 1e-5 * (TAU * 1020.0 * i as f64 / 48000.0).sin())
            .collect();
        let output = MorseMonitor::new(48000.0).unwrap().process(&input);
        let rms = (output[24000..]
            .iter()
            .map(|&x| (x as f64).powi(2))
            .sum::<f64>()
            / 24000.0)
            .sqrt();
        assert!(rms > 0.05, "rms={rms}");
        assert!(output.iter().all(|x| x.is_finite() && x.abs() <= 0.20001));
        assert_eq!(
            MorseMonitor::new(48000.0)
                .unwrap()
                .process(&vec![0.0; 48000]),
            vec![0.0; 48000]
        );
    }

    #[test]
    fn weak_morse_stands_out_of_the_noise() {
        // Tones at the ends of the usual tolerance, on a carrier, in noise
        // 6 dB below the ident over 80 Hz; dots and dashes of 0.12 s
        let rate = 9_000.0;
        for tone in [1000.0, 1020.0, 1040.0] {
            let mut state = 1_u32;
            let on = |i: usize| i % 9720 < 3240 && i / 9720 % 5 < 4;
            let input: Vec<_> = (0..180_000)
                .map(|i| {
                    state ^= state << 13;
                    state ^= state >> 17;
                    state ^= state << 5;
                    let noise = f64::from(state) / f64::from(u32::MAX) * 2.0 - 1.0;
                    let ident = if on(i) { 0.05 } else { 0.0 };
                    1.0 + ident * (TAU * tone * i as f64 / rate).sin() + 0.22 * noise
                })
                .collect();
            let mut monitor = MorseMonitor::new(rate).unwrap();
            let output: Vec<f32> = input.iter().map(|&x| monitor.filter(x)).collect();
            let mut power = [(0.0, 0); 2];
            for (i, &x) in output.iter().enumerate().skip(90_000) {
                // Middles of the elements, past the delay of the filters
                let position = (i % 9720) as f64 / 3240.0;
                let slot = match position {
                    0.6..1.0 => 1,
                    1.7..2.9 => 0,
                    _ => continue,
                };
                if slot == 1 && !on(i) {
                    continue;
                }
                power[slot].0 += f64::from(x).powi(2);
                power[slot].1 += 1;
            }
            let [silence, ident] = power.map(|(sum, n)| sum / f64::from(n));
            let contrast = 10.0 * (ident / silence).log10();
            assert!(contrast > 25.0, "{tone} Hz: {contrast:.1} dB");
        }
    }

    #[test]
    fn noise_alone_is_silent() {
        let mut state = 7_u32;
        let input: Vec<_> = (0..540_000)
            .map(|_| {
                state ^= state << 13;
                state ^= state >> 17;
                state ^= state << 5;
                1.0 + f64::from(state) / f64::from(u32::MAX)
            })
            .collect();
        let output = MorseMonitor::new(9_000.0).unwrap().process(&input);
        let heard = output.iter().filter(|x| x.abs() > 0.02).count();
        assert!(heard * 100 < output.len(), "{heard} of {}", output.len());
    }

    #[test]
    fn rendering_and_resampling_are_chunk_invariant() {
        let rate = 1800000.0 / 38.0;
        let input: Vec<_> = (0..47000)
            .map(|i| 0.1 * (TAU * 1020.0 * i as f64 / rate).cos())
            .collect();
        let expected = MorseMonitor::new(rate).unwrap().process(&input);
        let mut monitor = MorseMonitor::new(rate).unwrap();
        let actual: Vec<_> = input.chunks(137).flat_map(|x| monitor.process(x)).collect();
        assert_eq!(actual, expected);
        let ideal = (input.len() - 1) as f64 * AUDIO_RATE as f64 / rate + 1.0;
        assert!((actual.len() as f64 - ideal).abs() <= 1.0);
    }

    #[test]
    fn invalid_rate_and_disconnected_output_fail_clearly() {
        assert!(MorseMonitor::new(f64::NAN).is_err());
        assert!(MorseMonitor::new(0.0).is_err());
        assert!(AudioOutput::open(0, false).is_err());
        let (tx, rx) = bounded(1);
        drop(rx);
        let mut output = AudioOutput {
            tx,
            _device: None,
            file_playback: true,
            failed: false,
            monitor: None,
        };
        assert!(output.write_morse(&[0.0], 48000.0).is_err());
        assert!(output.failed);
    }

    #[test]
    fn file_queue_uses_backpressure_without_losing_samples() {
        let (tx, rx) = bounded(4);
        let sink = std::thread::spawn(move || rx.into_iter().collect::<Vec<_>>());
        let mut output = AudioOutput {
            tx,
            _device: None,
            file_playback: true,
            failed: false,
            monitor: None,
        };
        output.write_morse(&vec![0.0; 128], 48000.0).unwrap();
        drop(output);
        assert_eq!(sink.join().unwrap().len(), 128);
    }
}
