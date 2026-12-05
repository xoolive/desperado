//! `fm_file <recording> <station Hz> [out.wav]`: a recording through the
//! library receiver, its RDS printed, its audio written (48 kHz stereo).
use desperado::IqSource;
use fmradio::FmReceiver;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let meta = desperado::capture::parse_capture_filename(&args[1]).expect("a recognised name");
    let rate = meta.sample_rate_hz.expect("rate");
    let center = meta.center_freq_hz.expect("centre") as f64;
    let station: f64 = args[2].parse().expect("station Hz");
    let source = IqSource::from_file(
        &args[1],
        center as u32,
        rate,
        65_536,
        meta.format.unwrap_or(desperado::IqFormat::Cf32),
    )
    .expect("readable");
    let mut receiver = FmReceiver::new(rate, center, station);
    let mut audio = Vec::new();
    let mut last = None;
    for chunk in source {
        let out = receiver.process(&chunk.expect("chunk"));
        audio.extend(out.audio);
        if out.rds.is_some() {
            last = out.rds;
        }
    }
    println!(
        "{:.1} s of audio; RDS: {:?}",
        audio.len() as f64 / 96_000.0,
        last
    );
    if let Some(path) = args.get(3) {
        let spec = hound::WavSpec {
            channels: 2,
            sample_rate: 48_000,
            bits_per_sample: 16,
            sample_format: hound::SampleFormat::Int,
        };
        let mut w = hound::WavWriter::create(path, spec).unwrap();
        for s in audio {
            w.write_sample((s.clamp(-1.0, 1.0) * 32767.0) as i16)
                .unwrap();
        }
        w.finalize().unwrap();
    }
}
