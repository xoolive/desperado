//! Exercises a live receiver's controls on a device:
//! `live_receiver [uri]` (default `rtlsdr://0`): starts on 116.0 MHz at
//! 2.4 MS/s, then sets the gain, retunes, changes the sample rate, adds a
//! second VOR and stops, printing every event with its time.
use std::time::{Duration, Instant};
use voracious::receiver::{DumpOptions, ReceiverConfig, ReceiverEvent, VorReceiver};

fn main() {
    let uri = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "rtlsdr://0".into());
    let t0 = Instant::now();
    let stamp = move || format!("{:5.1} s", t0.elapsed().as_secs_f64());
    let config = ReceiverConfig::new(uri, 2_400_000, 116.05);
    let receiver =
        VorReceiver::start(
            config,
            vec![(116.0, DumpOptions::none())],
            move |event| match event {
                ReceiverEvent::Radial(r) => println!(
                    "{} radial {:.2} MHz {:6.1}° lock {}",
                    stamp(),
                    r.frequency_mhz,
                    r.radial_deg,
                    r.signal_quality.map(|q| q.lock_quality).unwrap_or_default()
                ),
                other => println!("{} {other:?}", stamp()),
            },
        )
        .expect("device opens");
    let step = |s: u64, what: &str, result: Result<(), String>| {
        std::thread::sleep(Duration::from_secs(s));
        println!("        {what}: {result:?}");
    };
    step(
        4,
        "gain 30 dB",
        receiver.set_gain(desperado::Gain::Manual(30.0)),
    );
    step(3, "tune 116.10", receiver.tune(116.1));
    step(
        3,
        "sample rate 2.048 MS/s",
        receiver.set_sample_rate(2_048_000),
    );
    step(
        4,
        "add 115.30 (outside: refused)",
        receiver.add_vor(115.3, DumpOptions::none()),
    );
    step(
        0,
        "add 116.50",
        receiver.add_vor(116.5, DumpOptions::none()),
    );
    std::thread::sleep(Duration::from_secs(7));
    receiver.stop();
}
