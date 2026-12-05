//! `dab_file <recording> <channel> [service SId hex]`: a recording through
//! the library receiver; prints the ensemble, then decodes the first audio
//! service (or the given one) and reports audio, DLS and slides.
use dabradio::{DabReceiver, constants};
use desperado::IqSource;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let meta = desperado::capture::parse_capture_filename(&args[1]).expect("a recognised name");
    let rate = meta.sample_rate_hz.expect("rate");
    let channel = constants::channel_frequency(&args[2]).expect("a Band III channel") as f64;
    let center = meta.center_freq_hz.map(|c| c as f64).unwrap_or(channel);
    let wanted = args
        .get(3)
        .map(|s| u32::from_str_radix(s.trim_start_matches("0x"), 16).expect("hex SId"));
    let mut source = IqSource::from_file(
        &args[1],
        center as u32,
        rate,
        65_536,
        meta.format.unwrap_or(desperado::IqFormat::Cu8),
    )
    .expect("readable");
    // SKIP=<seconds>: start later in the recording.
    let skip = std::env::var("SKIP")
        .ok()
        .and_then(|s| s.parse::<f64>().ok())
        .unwrap_or(0.0);
    source
        .skip_samples((skip * rate as f64) as u64)
        .expect("skip");
    let mut receiver = DabReceiver::new(rate, center, channel).expect("receiver");
    let started = std::time::Instant::now();
    let (mut samples, mut audio, mut slides) = (0usize, 0usize, 0usize);
    for chunk in source {
        let chunk = chunk.expect("chunk");
        samples += chunk.len();
        let out = receiver.process(&chunk);
        if out.ensemble_changed {
            let e = receiver.ensemble();
            println!("{:?} {:?}: {} services", e.label, e.id, e.services.len());
            if receiver.selected_service().is_none() {
                let first = e
                    .services
                    .iter()
                    .find(|s| s.coding.is_some())
                    .map(|s| s.sid);
                receiver.select_service(wanted.or(first));
            }
        }
        if let Some(dls) = out.dls {
            println!("DLS: {dls}");
        }
        for slide in &out.slides {
            slides += 1;
            println!(
                "slide {} {} bytes {:?}",
                slide.content_type,
                slide.data.len(),
                slide.name
            );
        }
        audio += out.audio.len();
        if std::env::var("TRACE").is_ok()
            && (samples / rate as usize) != ((samples - chunk.len()) / rate as usize)
        {
            let q = receiver.quality();
            println!(
                "t={:4.0}s fic={:.2} ok={} level={:.1}",
                samples as f64 / rate as f64,
                q.fic,
                q.superframes_ok,
                out.level_dbfs
            );
        }
    }
    println!("{:?}", receiver.quality());
    for s in &receiver.ensemble().services {
        println!(
            "  0x{:04X} {:16} {:?} {:?} {:?}",
            s.sid, s.label, s.coding, s.bitrate, s.protection
        );
    }
    println!(
        "{:.1} s of I/Q in {:.1} s; playing {:?}: {:.1} s of audio, {slides} slides",
        samples as f64 / rate as f64,
        started.elapsed().as_secs_f64(),
        receiver.playing_service().map(|s| format!("0x{s:04X}")),
        audio as f64 / 96_000.0
    );
}
