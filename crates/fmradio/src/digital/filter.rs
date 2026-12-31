//! Polyphase resampling: one filter selects a band and changes the rate.

use std::f64::consts::PI;

use num_complex::Complex;

/// Most phases computed. With more, the nearest is used: at 1/2048 of an input
/// sample at worst, the error stays 60 dB below the digital sidebands.
const MOST_PHASES: usize = 1024;

/// The band kept, and the rate it comes out at.
pub(crate) struct Band {
    /// Output rate, as a fraction.
    pub rate: (u32, u32),
    /// Centre, Hz: 0, or a pair of sidebands on both sides.
    pub center_hz: f64,
    pub half_width_hz: f64,
    /// Filter length, in output samples: transitions are 3.3 times the output
    /// rate over it.
    pub length: f64,
}

pub(crate) struct Resampler {
    up: usize,
    down: usize,
    /// One time-reversed filter per phase of the output clock.
    phases: Vec<Vec<f32>>,
    /// Input still needed, oldest first.
    history: Vec<Complex<f32>>,
    /// Next output, in 1/`up` input samples from the start of `history`.
    position: usize,
}

impl Resampler {
    pub fn new(sample_rate: u32, band: &Band) -> Self {
        let denominator = u64::from(sample_rate) * u64::from(band.rate.1);
        let divisor = gcd(u64::from(band.rate.0), denominator);
        let up = (u64::from(band.rate.0) / divisor) as usize;
        let down = (denominator / divisor) as usize;
        let output_rate = f64::from(band.rate.0) / f64::from(band.rate.1);
        let taps = (band.length * f64::from(sample_rate) / output_rate).ceil() as usize;
        let count = up.min(MOST_PHASES);
        let length = count * taps;
        let rate = f64::from(sample_rate) * count as f64;
        let middle = (length - 1) as f64 / 2.0;
        // Hamming-windowed low pass, then moved onto the band.
        let low_pass: Vec<f64> = (0..length)
            .map(|n| {
                let t = n as f64 - middle;
                let x = 2.0 * band.half_width_hz / rate * t;
                let sinc = if x.abs() < 1e-12 {
                    1.0
                } else {
                    (PI * x).sin() / (PI * x)
                };
                let window = 0.54 - 0.46 * (2.0 * PI * n as f64 / (length - 1) as f64).cos();
                sinc * window
            })
            .collect();
        let sides = if band.center_hz == 0.0 { 1.0 } else { 2.0 };
        let gain = sides * count as f64 / low_pass.iter().sum::<f64>();
        let phases = (0..count)
            .map(|phase| {
                (0..taps)
                    .rev()
                    .map(|k| {
                        let n = phase + k * count;
                        let carrier =
                            (2.0 * PI * band.center_hz / rate * (n as f64 - middle)).cos();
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
            // The nearest phase, which may be the first of the next sample.
            let position = self.position % self.up;
            let phase = (position * self.phases.len() + self.up / 2) / self.up;
            let start = self.position / self.up + phase / self.phases.len();
            let Some(samples) = self.history.get(start..start + taps) else {
                break;
            };
            let filter = &self.phases[phase % self.phases.len()];
            output.push(convolve(samples, filter));
            self.position += self.down;
        }
        let used = (self.position / self.up).min(self.history.len());
        self.history.drain(..used);
        self.position -= used * self.up;
    }
}

/// In blocks of eight, which the compiler turns into vector instructions.
fn convolve(samples: &[Complex<f32>], filter: &[f32]) -> Complex<f32> {
    let (blocks, rest) = samples.as_chunks::<8>();
    let (filter_blocks, filter_rest) = filter.as_chunks::<8>();
    let (mut re, mut im) = ([0.0f32; 8], [0.0f32; 8]);
    for (x, h) in blocks.iter().zip(filter_blocks) {
        for i in 0..8 {
            re[i] += x[i].re * h[i];
            im[i] += x[i].im * h[i];
        }
    }
    let rest: Complex<f32> = rest.iter().zip(filter_rest).map(|(x, h)| x * h).sum();
    Complex::new(re.iter().sum::<f32>(), im.iter().sum::<f32>()) + rest
}

fn gcd(a: u64, b: u64) -> u64 {
    if b == 0 { a } else { gcd(b, a % b) }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn level(band: &Band, sample_rate: u32, hz: f64) -> f32 {
        let input: Vec<Complex<f32>> = (0..sample_rate / 50)
            .map(|n| {
                let phase = 2.0 * PI * hz * f64::from(n) / f64::from(sample_rate);
                Complex::new(phase.cos() as f32, phase.sin() as f32)
            })
            .collect();
        let (mut whole, mut output) = (Vec::new(), Vec::new());
        Resampler::new(sample_rate, band).process(&input, &mut whole);
        // The same output, whatever the size of the chunks.
        let mut resampler = Resampler::new(sample_rate, band);
        for chunk in input.chunks(777) {
            resampler.process(chunk, &mut output);
        }
        assert_eq!(whole, output);
        assert!(
            output
                .len()
                .abs_diff((band.rate.0 / band.rate.1 / 50) as usize)
                < 3
        );
        let late = &output[output.len() / 2..];
        (late.iter().map(|x| x.norm_sqr()).sum::<f32>() / late.len() as f32).sqrt()
    }

    #[test]
    fn sidebands_pass_and_the_fm_host_does_not() {
        for (band, inside) in [
            (&crate::cdr::BAND, [-175_000.0, 160_000.0, 190_000.0]),
            (&crate::hd::BAND, [-117_000.0, 150_000.0, 198_000.0]),
        ] {
            for rate in [816_000, 1_024_000, 2_400_000] {
                for hz in inside {
                    let level = level(band, rate, hz);
                    assert!((level - 1.0).abs() < 0.05, "{rate} {hz} {level}");
                }
                for hz in [-75_000.0, 0.0, 95_000.0] {
                    assert!(level(band, rate, hz) < 0.01, "{rate} {hz}");
                }
            }
            // What would fold onto a sideband.
            assert!(level(band, 2_400_000, 640_000.0) < 0.01);
        }
    }

    #[test]
    fn sound_goes_from_44_1_to_48_khz() {
        let band = &crate::digital::SOUND;
        for hz in [100.0, 10_000.0, 19_000.0] {
            let level = level(band, 44_100, hz);
            assert!((level - 1.0).abs() < 0.01, "{hz} {level}");
        }
    }
}
