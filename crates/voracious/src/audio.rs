//! Morse monitoring through the system's default sound output. Playback gain,
//! filtering and resampling are independent of navigation measurements.

use biquad::{Biquad, Coefficients, DirectForm1, ToHertz, Type};
use crossbeam_channel::{Sender, TrySendError, bounded};
use std::io;
use std::time::{Duration, Instant};
use tinyaudio::prelude::*;

/// Playback sample rate in Hz.
pub const AUDIO_RATE: usize = 48_000;

/// Stateful narrowband Morse monitor with peak normalization and a continuous
/// linear resampling grid. Does not access a sound device.
pub struct MorseMonitor {
    rate: f64,
    filters: [DirectForm1<f64>; 2],
    peak: f64,
    release: f64,
    previous: Option<f32>,
    phase: f64,
    processed: usize,
}

impl MorseMonitor {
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
            Coefficients::from_params(Type::BandPass, input_rate.hz(), 1020.0.hz(), 1020.0 / 80.0)
                .map_err(|e| io::Error::other(format!("Morse playback filter: {e:?}")))?;
        Ok(Self {
            rate: input_rate,
            filters: [
                DirectForm1::new(coefficients),
                DirectForm1::new(coefficients),
            ],
            peak: 0.0,
            release: (-1.0 / (3.0 * input_rate)).exp(),
            previous: None,
            phase: 0.0,
            processed: 0,
        })
    }

    /// Render normalized mono PCM at [`AUDIO_RATE`], preserving state across
    /// chunks. A 20 ms fade-in avoids amplifying the initial filter transient.
    pub fn process(&mut self, input: &[f64]) -> Vec<f32> {
        let mut output = Vec::new();
        let step = self.rate / AUDIO_RATE as f64;
        for &sample in input {
            let mut x = if sample.is_finite() { sample } else { 0.0 };
            for filter in &mut self.filters {
                x = filter.run(x);
            }
            self.peak = x.abs().max(self.peak * self.release);
            let gain = (0.2 / self.peak.max(1e-12)).min(100_000.0);
            let fade = (self.processed as f64 / (self.rate * 0.02)).min(1.0);
            let current = (x * gain * fade).clamp(-0.2, 0.2) as f32;
            self.processed = self.processed.saturating_add(1);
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
        for sample in rendered {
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
