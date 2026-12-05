//! A DAB scan within a session (devices): the Band III channels, as many
//! at a time as the sample rate holds, each one's ensemble decoded until its
//! description (label, services and their labels) stops changing.

use dabradio::DabReceiver;
use num_complex::Complex;

use crate::{DabEnsemble, ScanEnsemble};

/// Seconds: samples still in flight after a retune; without any FIC by
/// then, nothing on the channel; the description unchanged that long is
/// complete; at most.
const SETTLE: f64 = 0.3;
const NO_SYNC: f64 = 2.0;
const STABLE: f64 = 2.0;
const LISTEN_MAX: f64 = 12.0;
/// Half a DAB channel (1.536 MHz wide), and the share of the band used.
const HALF_CHANNEL: f64 = 768_000.0;
const USABLE: f64 = 0.9;

struct Listener {
    channel: String,
    frequency_hz: f64,
    dab: DabReceiver,
    synced: bool,
    /// Seconds heard when the description last changed.
    changed: f64,
}

impl Listener {
    fn done(&self, heard: f64) -> bool {
        if !self.synced {
            return heard >= NO_SYNC;
        }
        let e = self.dab.ensemble();
        let complete = e.label.is_some()
            && !e.services.is_empty()
            && e.services.iter().all(|s| !s.label.trim().is_empty());
        complete && heard - self.changed >= STABLE
    }
}

enum Stage {
    Settle(usize),
    Listen {
        listeners: Vec<Listener>,
        samples: usize,
    },
}

pub(crate) enum Step {
    Continue,
    Tune(f64),
    Done,
}

pub(crate) struct DabScan {
    /// Each window: its centre and its channels.
    windows: Vec<(f64, Vec<(String, f64)>)>,
    index: usize,
    stage: Stage,
    pub found: Vec<ScanEnsemble>,
    pub restore_center: f64,
}

impl DabScan {
    pub fn new(center_hz: f64, sample_rate: u32) -> Self {
        let reach = (sample_rate as f64 / 2.0 * USABLE - HALF_CHANNEL).max(0.0);
        let mut windows: Vec<(f64, Vec<(String, f64)>)> = Vec::new();
        for (name, hz) in dabradio::receiver::channels() {
            match windows.last_mut() {
                // The window's centre between its first and last channels.
                Some((center, channels)) if hz - channels[0].1 <= 2.0 * reach => {
                    channels.push((name.to_string(), hz));
                    *center = (channels[0].1 + hz) / 2.0;
                }
                _ => windows.push((hz, vec![(name.to_string(), hz)])),
            }
        }
        Self {
            windows,
            index: 0,
            stage: Stage::Settle(0),
            found: Vec::new(),
            restore_center: center_hz,
        }
    }

    pub fn first_center(&self) -> f64 {
        self.windows[0].0
    }

    pub fn progress(&self) -> f32 {
        self.index as f32 / self.windows.len() as f32
    }

    pub fn feed(
        &mut self,
        chunk: &[Complex<f32>],
        sample_rate: u32,
        center_hz: f64,
        report: &mut dyn FnMut(&ScanEnsemble),
    ) -> Step {
        let rate = sample_rate as f64;
        match &mut self.stage {
            Stage::Settle(seen) => {
                *seen += chunk.len();
                if (*seen as f64) < SETTLE * rate {
                    return Step::Continue;
                }
                let listeners = self.windows[self.index]
                    .1
                    .iter()
                    .filter_map(|(channel, hz)| {
                        let dab = DabReceiver::new(sample_rate, center_hz, *hz).ok()?;
                        Some(Listener {
                            channel: channel.clone(),
                            frequency_hz: *hz,
                            dab,
                            synced: false,
                            changed: 0.0,
                        })
                    })
                    .collect::<Vec<_>>();
                if listeners.is_empty() {
                    return self.next_window();
                }
                self.stage = Stage::Listen {
                    listeners,
                    samples: 0,
                };
                Step::Continue
            }
            Stage::Listen { listeners, samples } => {
                let heard = (*samples + chunk.len()) as f64 / rate;
                // One core per channel, the device keeping its pace.
                std::thread::scope(|scope| {
                    for l in listeners.iter_mut().filter(|l| !l.done(heard)) {
                        scope.spawn(move || {
                            if l.dab.process(chunk).ensemble_changed {
                                l.changed = heard;
                            }
                            l.synced |= l.dab.has_sync();
                        });
                    }
                });
                *samples += chunk.len();
                if heard < LISTEN_MAX && listeners.iter().any(|l| !l.done(heard)) {
                    return Step::Continue;
                }
                for l in listeners.iter().filter(|l| l.synced) {
                    let e = DabEnsemble::from(l.dab.ensemble());
                    if e.label.is_none() && e.services.is_empty() {
                        continue;
                    }
                    let ensemble = ScanEnsemble {
                        channel: l.channel.clone(),
                        frequency_hz: l.frequency_hz,
                        id: e.id,
                        label: e.label.map(|s| s.trim().to_string()),
                        services: e.services,
                    };
                    report(&ensemble);
                    self.found.push(ensemble);
                }
                self.next_window()
            }
        }
    }

    fn next_window(&mut self) -> Step {
        self.index += 1;
        if self.index >= self.windows.len() {
            return Step::Done;
        }
        self.stage = Stage::Settle(0);
        Step::Tune(self.windows[self.index].0)
    }
}
