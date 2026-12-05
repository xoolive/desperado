//! A captured band's power spectrum, line after line, for a waterfall:
//! a few averaged FFTs per line, taken from the samples a decoder already
//! reads (negligible beside decoding). Feature `spectrum`.

use num_complex::Complex;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

/// One line of the waterfall.
#[derive(Debug, Clone, PartialEq)]
pub struct SpectrumLine {
    pub center_mhz: f64,
    pub sample_rate: u32,
    /// Power, dB (relative), from the lowest frequency to the highest:
    /// centre − rate/2 … centre + rate/2.
    pub power_db: Vec<f32>,
}

/// Averages FFTs of the incoming samples and emits a line at a steady pace.
pub struct SpectrumTap {
    size: usize,
    lines_per_second: f64,
    /// FFTs averaged per line at most (the rest of the samples skipped).
    blocks: usize,
    fft: Arc<dyn Fft<f32>>,
    window: Vec<f32>,
    sum: Vec<f32>,
    summed: usize,
    since: usize,
}

impl SpectrumTap {
    pub fn new(size: usize, lines_per_second: f64) -> Self {
        let size = size.clamp(64, 1 << 15);
        let window = (0..size)
            .map(|n| 0.5 - 0.5 * (std::f32::consts::TAU * n as f32 / size as f32).cos())
            .collect();
        Self {
            size,
            lines_per_second: lines_per_second.clamp(1.0, 50.0),
            blocks: 8,
            fft: FftPlanner::new().plan_fft_forward(size),
            window,
            sum: vec![0.0; size],
            summed: 0,
            since: 0,
        }
    }

    /// Takes a chunk; returns a line when one is due.
    pub fn feed(
        &mut self,
        samples: &[Complex<f32>],
        sample_rate: u32,
        center_mhz: f64,
    ) -> Option<SpectrumLine> {
        let interval = (sample_rate as f64 / self.lines_per_second) as usize;
        for block in samples.chunks_exact(self.size) {
            if self.summed >= self.blocks {
                break;
            }
            let mut frame: Vec<Complex<f32>> =
                block.iter().zip(&self.window).map(|(x, w)| x * w).collect();
            self.fft.process(&mut frame);
            for (s, x) in self.sum.iter_mut().zip(&frame) {
                *s += x.norm_sqr();
            }
            self.summed += 1;
        }
        self.since += samples.len();
        if self.since < interval || self.summed == 0 {
            return None;
        }
        let n = self.size;
        let half = n / 2;
        // FFT order 0…+, −…: reordered from the lowest frequency.
        let power_db = (0..n)
            .map(|k| {
                let p = self.sum[(k + half) % n] / self.summed as f32;
                10.0 * (p.max(1e-20)).log10()
            })
            .collect();
        self.sum.iter_mut().for_each(|s| *s = 0.0);
        self.summed = 0;
        self.since = 0;
        Some(SpectrumLine {
            center_mhz,
            sample_rate,
            power_db,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_tone_shows_where_it_is() {
        let rate = 1_024_000;
        let offset = 256_000.0; // a quarter of the band above the centre
        let samples: Vec<Complex<f32>> = (0..rate as usize / 5)
            .map(|i| {
                Complex::from_polar(
                    1.0,
                    (std::f64::consts::TAU * offset * i as f64 / rate as f64) as f32,
                )
            })
            .collect();
        let mut tap = SpectrumTap::new(1024, 10.0);
        let line = samples
            .chunks(10_000)
            .find_map(|c| tap.feed(c, rate, 116.0))
            .expect("a line within 0.2 s");
        let peak = line
            .power_db
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .unwrap()
            .0;
        // Lowest frequency at 0: the tone at 3/4 of the line.
        assert_eq!(peak, 768);
    }
}
