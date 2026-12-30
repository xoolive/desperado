//! `scan_session <recording or device URI> [region]`: a session's FM scan,
//! its events printed (what an application receives).
use std::sync::{Arc, mpsc};

use desperado_ffi::*;

struct Printer(mpsc::Sender<()>);

impl SessionListener for Printer {
    fn on_audio(&self, _: Vec<f32>) {}
    fn on_rds(&self, _: Rds) {}
    fn on_digital(&self, _: Option<DigitalReception>) {}
    fn on_ensemble(&self, _: DabEnsemble) {}
    fn on_reception(&self, _: DabReception) {}
    fn on_dls(&self, _: String) {}
    fn on_slide(&self, _: DabSlide) {}
    fn on_status(&self, _: f32, _: Option<f64>, position: Option<f64>) {
        if let Some(p) = position {
            eprint!("\rposition {p:.1} s ");
        }
    }
    fn on_spectrum(&self, _: f64, _: u32, _: Vec<f32>) {}
    fn on_sample_rates(&self, _: Vec<u32>) {}
    fn on_scan_progress(&self, fraction: f32) {
        println!("progress {:.0} %", fraction * 100.0);
    }
    fn on_scan_station(&self, s: ScanStation) {
        println!(
            "  {:6.1} MHz {:5.1} dB {:?} {:?}",
            s.frequency_hz / 1e6,
            s.snr_db,
            s.name,
            s.pi
        );
    }
    fn on_scan_done(&self, stations: Vec<ScanStation>) {
        println!("done: {} stations", stations.len());
        let _ = self.0.send(());
    }
    fn on_scan_ensemble(&self, e: ScanEnsemble) {
        println!(
            "  {} {:?} {:?}",
            e.channel,
            e.label,
            e.services
                .iter()
                .map(|s| s.label.as_str())
                .collect::<Vec<_>>()
        );
    }
    fn on_scan_dab_done(&self, ensembles: Vec<ScanEnsemble>) {
        println!("done: {} ensembles", ensembles.len());
        let _ = self.0.send(());
    }
    fn on_recorded(&self, _: String) {}
    fn on_error(&self, message: String) {
        println!("error: {message}");
    }
    fn on_stopped(&self) {}
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let live = args[1].contains("://");
    let dab = args.get(2).is_some_and(|a| a == "dab");
    let info = if live {
        let (rate, center) = if dab {
            (2_048_000, 225_648_000.0)
        } else {
            (2_400_000, 98_000_000.0)
        };
        CaptureInfo {
            sample_rate: rate,
            center_hz: center,
            format: "cu8".into(),
            start: None,
        }
    } else {
        capture_info(args[1].clone()).expect("a recognised name")
    };
    let (done, finished) = mpsc::channel();
    let session = RadioSession::start(
        SourceSettings {
            input: args[1].clone(),
            sample_rate: info.sample_rate,
            center_hz: info.center_hz,
            format: None,
        },
        Arc::new(Printer(done)),
    )
    .expect("opened");
    let dab = args.get(2).is_some_and(|a| a == "dab");
    if dab {
        session.set_dab_channel(Some(info.center_hz)).unwrap();
    } else {
        session.set_fm_station(Some(info.center_hz)).unwrap();
    }
    std::thread::sleep(std::time::Duration::from_secs(2));
    let started = std::time::Instant::now();
    if dab {
        session.scan_dab().unwrap();
    } else {
        session
            .scan_fm(Some(fm_band_for_region(
                args.get(2).cloned().unwrap_or("FR".into()),
            )))
            .unwrap();
    }
    finished.recv().unwrap();
    println!("scan in {:.1} s", started.elapsed().as_secs_f64());
    std::thread::sleep(std::time::Duration::from_secs(1));
    session.stop();
}
