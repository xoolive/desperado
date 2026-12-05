//! `fm_scan <recording> [region]`: the FM stations of a recording's band,
//! found on its spectrum, then their RDS names (all listened to at once).
use desperado::IqSource;
use desperado::dsp::spectrum::SpectrumTap;
use fmradio::{FmBand, FmReceiver, find_stations};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let meta = desperado::capture::parse_capture_filename(&args[1]).expect("a recognised name");
    let rate = meta.sample_rate_hz.expect("rate");
    let center = meta.center_freq_hz.expect("centre") as f64;
    let band = FmBand::for_region(args.get(2).map_or("FR", String::as_str));
    let source = IqSource::from_file(
        &args[1],
        center as u32,
        rate,
        65_536,
        meta.format.unwrap_or(desperado::IqFormat::Cf32),
    )
    .expect("readable");
    let started = std::time::Instant::now();
    // About half a second of spectrum, averaged.
    let mut tap = SpectrumTap::new(2048, 2.0);
    let mut receivers: Vec<(f64, f32, FmReceiver)> = Vec::new();
    let mut listened = 0usize;
    for chunk in source {
        let mut chunk = chunk.expect("chunk");
        let mean = chunk.iter().sum::<num_complex::Complex<f32>>() / chunk.len() as f32;
        chunk.iter_mut().for_each(|x| *x -= mean);
        if receivers.is_empty() {
            if let Some(line) = tap.feed(&chunk, rate, center / 1e6) {
                let found = find_stations(&line.power_db, center, rate, &band, 0.8);
                println!(
                    "{} candidates in {:.2} s",
                    found.len(),
                    started.elapsed().as_secs_f64()
                );
                receivers = found
                    .iter()
                    .map(|c| {
                        let mut fm = FmReceiver::new(rate, center, c.frequency_hz);
                        fm.audio_enabled = false;
                        (c.frequency_hz, c.snr_db, fm)
                    })
                    .collect();
                if receivers.is_empty() {
                    break;
                }
            }
            continue;
        }
        for (_, _, fm) in receivers.iter_mut() {
            fm.process(&chunk);
        }
        listened += chunk.len();
        let named = receivers
            .iter()
            .filter(|(_, _, fm)| fm.rds().station.is_some())
            .count();
        if listened as f64 > 6.0 * rate as f64
            || (listened as f64 > 2.0 * rate as f64 && named == receivers.len())
        {
            break;
        }
    }
    let mut stations: Vec<_> = receivers
        .iter()
        .map(|(f, snr, fm)| (*f, *snr, fm.rds()))
        .collect();
    stations.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (f, snr, rds) in stations {
        println!(
            "{:7.2} MHz {:5.1} dB  {:8} {:04X} {}",
            f / 1e6,
            snr,
            rds.station.unwrap_or_default(),
            rds.pi,
            rds.program_type
        );
    }
    println!(
        "{:.1} s of signal in {:.1} s",
        listened as f64 / rate as f64,
        started.elapsed().as_secs_f64()
    );
}
