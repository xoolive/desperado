//! An FM scan within a session: window after window of the band (a
//! device retuned, a recording's band as it is), the stations found on the
//! spectrum, then all of a window's stations listened to at once for their
//! RDS names.

use desperado::dsp::spectrum::SpectrumTap;
use fmradio::{FmBand, FmReceiver, find_stations};
use num_complex::Complex;

use crate::{FmScanBand, ScanStation};

/// Seconds: samples still in flight from the previous frequency after a
/// retune; the spectrum's averaging; listening, at least and at most.
const SETTLE: f64 = 0.3;
const MEASURE_LINES_PER_SECOND: f64 = 3.0;
const LISTEN_MIN: f64 = 1.5;
/// Without any RDS by then, a station has none (or too weak to tell).
const LISTEN_NO_RDS: f64 = 4.0;
/// RDS heard (a PI) but the name incomplete: its 4 segments take longer.
const LISTEN_MAX: f64 = 12.0;
/// The share of the received band where stations are looked for (the edges
/// roll off), and the overlap between windows.
const USABLE: f64 = 0.8;
const WINDOW_STEP: f64 = 0.6;

enum Stage {
    Settle(usize),
    Measure(SpectrumTap),
    Listen {
        receivers: Vec<(f64, f32, FmReceiver)>,
        samples: usize,
    },
}

/// What the session does next.
pub(crate) enum Step {
    Continue,
    /// Retune the device to this centre.
    Tune(f64),
    Done,
}

pub(crate) struct Scan {
    band: FmBand,
    windows: Vec<f64>,
    index: usize,
    stage: Stage,
    live: bool,
    pub found: Vec<ScanStation>,
    /// Where the session was: its centre, and a recording's position.
    pub restore_center: f64,
    pub restore_position: Option<f64>,
}

impl From<FmScanBand> for FmBand {
    fn from(b: FmScanBand) -> Self {
        Self {
            low_hz: b.low_hz,
            high_hz: b.high_hz,
            step_hz: b.step_hz,
        }
    }
}

impl Scan {
    /// A device: windows across the band. A recording: its own band.
    pub fn new(
        band: FmBand,
        center_hz: f64,
        sample_rate: u32,
        live: bool,
        position: Option<f64>,
    ) -> Self {
        let windows = if live {
            let step = sample_rate as f64 * WINDOW_STEP;
            let first = band.low_hz + step / 2.0 - 100e3;
            let count = ((band.high_hz - band.low_hz + 200e3) / step)
                .ceil()
                .max(1.0) as usize;
            (0..count).map(|k| first + k as f64 * step).collect()
        } else {
            vec![center_hz]
        };
        Self {
            band,
            windows,
            index: 0,
            stage: if live {
                Stage::Settle(0)
            } else {
                Stage::Measure(Self::tap(sample_rate))
            },
            live,
            found: Vec::new(),
            restore_center: center_hz,
            restore_position: position,
        }
    }

    /// The first window's centre (devices).
    pub fn first_center(&self) -> Option<f64> {
        self.live.then(|| self.windows[0])
    }

    pub fn progress(&self) -> f32 {
        self.index as f32 / self.windows.len() as f32
    }

    /// Bins of about 2 kHz.
    fn tap(sample_rate: u32) -> SpectrumTap {
        let size = (sample_rate as usize / 2000)
            .next_power_of_two()
            .clamp(256, 4096);
        SpectrumTap::new(size, MEASURE_LINES_PER_SECOND)
    }

    /// Takes a chunk (centred on `center_hz`); the stations of a window
    /// listened to go to `found` and to `report`.
    pub fn feed(
        &mut self,
        chunk: &[Complex<f32>],
        sample_rate: u32,
        center_hz: f64,
        report: &mut dyn FnMut(&ScanStation),
    ) -> Step {
        let rate = sample_rate as f64;
        match &mut self.stage {
            Stage::Settle(seen) => {
                *seen += chunk.len();
                if *seen as f64 >= SETTLE * rate {
                    self.stage = Stage::Measure(Self::tap(sample_rate));
                }
                Step::Continue
            }
            Stage::Measure(tap) => {
                let Some(line) = tap.feed(&without_dc(chunk), sample_rate, center_hz / 1e6) else {
                    return Step::Continue;
                };
                let known = &self.found;
                let half = rate * WINDOW_STEP / 2.0;
                let receivers: Vec<_> =
                    find_stations(&line.power_db, center_hz, sample_rate, &self.band, USABLE)
                        .into_iter()
                        // Devices: this window's share; the others have theirs.
                        .filter(|c| !self.live || (c.frequency_hz - center_hz).abs() <= half)
                        .filter(|c| {
                            known
                                .iter()
                                .all(|s| (s.frequency_hz - c.frequency_hz).abs() >= 150e3)
                        })
                        .map(|c| {
                            let mut fm = FmReceiver::new(sample_rate, center_hz, c.frequency_hz);
                            fm.audio_enabled = false;
                            fm.stereo_enabled = false;
                            (c.frequency_hz, c.snr_db, fm)
                        })
                        .collect();
                if receivers.is_empty() {
                    return self.next_window();
                }
                self.stage = Stage::Listen {
                    receivers,
                    samples: 0,
                };
                Step::Continue
            }
            Stage::Listen { receivers, samples } => {
                let chunk = without_dc(chunk);
                // One core per station: together they would not keep up with
                // a device (and dropped samples lose RDS).
                std::thread::scope(|scope| {
                    for (_, _, fm) in receivers.iter_mut() {
                        let chunk = &chunk;
                        scope.spawn(move || {
                            fm.process(chunk);
                        });
                    }
                });
                *samples += chunk.len();
                let heard = *samples as f64 / rate;
                // Listening on while a station with RDS lacks its name.
                let waiting = receivers.iter().any(|(_, _, fm)| {
                    let rds = fm.rds();
                    rds.station.is_none() && (rds.pi != 0 || heard < LISTEN_NO_RDS)
                });
                if heard < LISTEN_MAX && (heard < LISTEN_MIN || waiting) {
                    return Step::Continue;
                }
                for (frequency_hz, snr_db, fm) in receivers.iter() {
                    let rds = fm.rds();
                    let station = ScanStation {
                        frequency_hz: *frequency_hz,
                        snr_db: *snr_db,
                        name: rds.station.map(|s| s.trim().to_string()),
                        pi: (rds.pi != 0).then_some(rds.pi),
                        program_type: Some(rds.program_type)
                            .filter(|t| !t.is_empty() && t != "None"),
                    };
                    report(&station);
                    self.found.push(station);
                }
                self.next_window()
            }
        }
    }

    fn next_window(&mut self) -> Step {
        self.index += 1;
        if !self.live || self.index >= self.windows.len() {
            self.found
                .sort_by(|a, b| a.frequency_hz.total_cmp(&b.frequency_hz));
            return Step::Done;
        }
        self.stage = Stage::Settle(0);
        Step::Tune(self.windows[self.index])
    }
}

/// The capture's DC removed: it would sit on a station near the centre.
fn without_dc(chunk: &[Complex<f32>]) -> Vec<Complex<f32>> {
    let mean = chunk.iter().sum::<Complex<f32>>() / chunk.len().max(1) as f32;
    chunk.iter().map(|x| x - mean).collect()
}
