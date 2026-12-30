//! Resampling to 816 kHz and rejection of the FM host, in one polyphase filter.

use std::f64::consts::PI;

use num_complex::Complex;

use super::ofdm::SAMPLE_RATE;

/// Centre and half width of each digital sideband, Hz from the station.
const SIDEBAND_HZ: f64 = 174_800.0;
const HALF_WIDTH_HZ: f64 = 28_000.0;
/// Filter length, in samples at 816 kHz.
const LENGTH: f64 = 161.0;

pub struct FrontEnd {
    up: usize,
    down: usize,
    /// One time-reversed filter per phase of the output clock.
    phases: Vec<Vec<f32>>,
    /// Input still needed, oldest first.
    history: Vec<Complex<f32>>,
    /// Next output, in 1/`up` input samples from the start of `history`.
    position: usize,
}

impl FrontEnd {
    pub fn new(sample_rate: u32) -> Self {
        let divisor = gcd(SAMPLE_RATE, sample_rate);
        let up = (SAMPLE_RATE / divisor) as usize;
        let down = (sample_rate / divisor) as usize;
        let taps = (LENGTH * f64::from(sample_rate) / f64::from(SAMPLE_RATE)).ceil() as usize;
        let length = up * taps;
        let rate = f64::from(sample_rate) * up as f64;
        let middle = (length - 1) as f64 / 2.0;
        // Hamming-windowed low pass, then moved onto both sidebands.
        let low_pass: Vec<f64> = (0..length)
            .map(|n| {
                let t = n as f64 - middle;
                let x = 2.0 * HALF_WIDTH_HZ / rate * t;
                let sinc = if x.abs() < 1e-12 {
                    1.0
                } else {
                    (PI * x).sin() / (PI * x)
                };
                let window = 0.54 - 0.46 * (2.0 * PI * n as f64 / (length - 1) as f64).cos();
                sinc * window
            })
            .collect();
        let gain = 2.0 * up as f64 / low_pass.iter().sum::<f64>();
        let phases = (0..up)
            .map(|phase| {
                (0..taps)
                    .rev()
                    .map(|k| {
                        let n = phase + k * up;
                        let carrier = (2.0 * PI * SIDEBAND_HZ / rate * (n as f64 - middle)).cos();
                        (gain * low_pass[n] * carrier) as f32
                    })
                    .collect()
            })
            .collect();
        Self {
            up,
            down,
            phases,
            history: vec![Complex::default(); taps - 1],
            position: 0,
        }
    }

    /// Input samples to add after the end for the last real one to come out.
    pub fn delay(&self) -> usize {
        self.phases[0].len() / 2
    }

    pub fn process(&mut self, input: &[Complex<f32>], output: &mut Vec<Complex<f32>>) {
        self.history.extend_from_slice(input);
        let taps = self.phases[0].len();
        loop {
            let start = self.position / self.up;
            let Some(samples) = self.history.get(start..start + taps) else {
                break;
            };
            let filter = &self.phases[self.position % self.up];
            let (re, im) = samples
                .iter()
                .zip(filter)
                .fold((0.0, 0.0), |(re, im), (x, h)| {
                    (re + x.re * h, im + x.im * h)
                });
            output.push(Complex::new(re, im));
            self.position += self.down;
        }
        let used = (self.position / self.up).min(self.history.len());
        self.history.drain(..used);
        self.position -= used * self.up;
    }
}

fn gcd(a: u32, b: u32) -> u32 {
    if b == 0 { a } else { gcd(b, a % b) }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn level(sample_rate: u32, hz: f64) -> f32 {
        let input: Vec<Complex<f32>> = (0..sample_rate / 50)
            .map(|n| {
                let phase = 2.0 * PI * hz * f64::from(n) / f64::from(sample_rate);
                Complex::new(phase.cos() as f32, phase.sin() as f32)
            })
            .collect();
        let (mut whole, mut output) = (Vec::new(), Vec::new());
        FrontEnd::new(sample_rate).process(&input, &mut whole);
        // The same output, whatever the size of the chunks.
        let mut front_end = FrontEnd::new(sample_rate);
        for chunk in input.chunks(777) {
            front_end.process(chunk, &mut output);
        }
        assert_eq!(whole, output);
        assert!(output.len().abs_diff(816_000 / 50) < 3);
        let late = &output[output.len() / 2..];
        (late.iter().map(|x| x.norm_sqr()).sum::<f32>() / late.len() as f32).sqrt()
    }

    #[test]
    fn sidebands_pass_and_the_fm_host_does_not() {
        for rate in [816_000, 1_024_000, 2_400_000] {
            for hz in [-175_000.0, 160_000.0, 190_000.0] {
                assert!((level(rate, hz) - 1.0).abs() < 0.05, "{rate} {hz}");
            }
            for hz in [-75_000.0, 0.0, 100_000.0] {
                assert!(level(rate, hz) < 0.01, "{rate} {hz}");
            }
        }
        // What would fold onto a sideband at 816 kHz.
        assert!(level(2_400_000, 640_000.0) < 0.01);
    }
}
