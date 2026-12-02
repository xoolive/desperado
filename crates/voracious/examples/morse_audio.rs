//! Headless SDRIQ audio probe. No sound device is opened.
//! Usage: morse_audio INPUT.sdriq FREQUENCY_MHZ [SECONDS] [OUTPUT.wav]
use desperado::dsp::filters::ButterworthFilter;
use std::path::Path;
use voracious::{VorDemodulator, audio::MorseMonitor, sdriq::SdriqReader};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args().collect();
    let input = args
        .get(1)
        .ok_or("Usage: morse_audio INPUT.sdriq FREQUENCY_MHZ [SECONDS]")?;
    let frequency = args.get(2).ok_or("Missing frequency (e.g. 115.1M)")?;
    let frequency_mhz = match frequency.parse::<f64>() {
        Ok(mhz) => mhz,
        Err(_) => desperado::parse_si_value::<f64>(frequency)? / 1e6,
    };
    let seconds: f64 = args.get(3).map(|s| s.parse()).transpose()?.unwrap_or(20.0);
    let mut source = SdriqReader::open(Path::new(input), 262144)?;
    let header = source.header;
    let mut demod = VorDemodulator::new(header.sample_rate_hz);
    let mut old = ButterworthFilter::bandpass(980.0, 1060.0, demod.audio_rate(), 4);
    let mut monitor = MorseMonitor::new(demod.audio_rate())?;
    let mut writer = args
        .get(4)
        .map(|path| {
            hound::WavWriter::create(
                path,
                hound::WavSpec {
                    channels: 1,
                    sample_rate: 48000,
                    bits_per_sample: 16,
                    sample_format: hound::SampleFormat::Int,
                },
            )
        })
        .transpose()?;
    let mut new_peak = 0.0_f32;
    let mut new_power = 0.0_f64;
    let mut new_count = 0_usize;
    let mut new_nonzero = 0_usize;
    let mut peak = 0.0_f64;
    let mut power = 0.0_f64;
    let mut count = 0_usize;
    let mut nonzero_pcm16 = 0_usize;
    let mut read = 0;
    for chunk in &mut source {
        let chunk = chunk?;
        let audio = demod
            .demodulate(&chunk, frequency_mhz * 1e6 - header.center_freq_hz as f64)
            .2;
        for x in monitor.process(&audio) {
            new_peak = new_peak.max(x.abs());
            new_power += (x as f64).powi(2);
            new_count += 1;
            let pcm = (x * i16::MAX as f32) as i16;
            if pcm != 0 {
                new_nonzero += 1;
            }
            if let Some(ref mut writer) = writer {
                writer.write_sample(pcm)?;
            }
        }
        for x in old.filter(&audio) {
            let x = (x * 2.0).clamp(-1.0, 1.0);
            peak = peak.max(x.abs());
            power += x * x;
            count += 1;
            if (x * i16::MAX as f64) as i16 != 0 {
                nonzero_pcm16 += 1;
            }
        }
        read += chunk.len();
        if read as f64 >= seconds * header.sample_rate_hz as f64 {
            break;
        }
    }
    println!(
        "old peak={peak:.9} ({:.1} dBFS), rms={:.9}, nonzero PCM16={nonzero_pcm16}/{count}",
        20.0 * peak.log10(),
        (power / count as f64).sqrt()
    );
    println!(
        "new peak={new_peak:.9} ({:.1} dBFS), rms={:.9}, nonzero PCM16={new_nonzero}/{new_count}",
        20.0 * new_peak.log10(),
        (new_power / new_count as f64).sqrt()
    );
    if let Some(writer) = writer {
        writer.finalize()?;
    }
    Ok(())
}
