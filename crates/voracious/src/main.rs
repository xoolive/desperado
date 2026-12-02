//! VOR/ILS signal decoder CLI

use clap::Parser;
use std::path::PathBuf;
use voracious::{IqFormat, VorSource, WavIlsLocalizerSource, WavVorSource};

#[derive(Parser)]
#[command(name = "voracious")]
#[command(about = "VOR/ILS signal decoder for aviation navigation", long_about = None)]
struct Cli {
    /// Recording (.raw/.iq/.sdriq, optionally .zst), WAV audio, or SDR URI
    input: PathBuf,

    /// Sample rate in Hz (e.g. 384k); inferred from recording metadata/URI
    #[arg(short, long, value_parser = parse_sample_rate)]
    sample_rate: Option<u32>,

    /// Raw I/Q format override (otherwise inferred; cf32 for unknown raw files)
    #[arg(short, long)]
    format: Option<IqFormat>,

    /// VOR frequency: 116M, 116MHz, or legacy bare MHz (116)
    #[arg(short, long, value_parser = parse_frequency_mhz)]
    vor_freq: Option<f64>,

    /// ILS frequency: e.g. 108.8M (legacy bare MHz also accepted)
    #[arg(long, value_parser = parse_frequency_mhz)]
    ils_freq: Option<f64>,

    /// RF center override: e.g. 114.647M; inferred from metadata/URI otherwise
    #[arg(short, long, value_parser = parse_frequency_mhz)]
    center_freq: Option<f64>,

    /// Window size in seconds for radial calculation (VOR only)
    #[arg(short, long, default_value = "3.0")]
    window: f64,

    /// Window size in seconds for Morse decoding (should be longer to capture full ident cycle)
    #[arg(long, default_value = "15.0")]
    morse_window: f64,

    /// Enable debug output for Morse decoding
    #[arg(long)]
    debug_morse: bool,

    /// Enable audio output to soundcard (streams demodulated audio)
    #[arg(long)]
    audio: bool,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let cli = Cli::parse();

    // Validate that exactly one of --vor-freq or --ils-freq is specified
    match (cli.vor_freq, cli.ils_freq) {
        (Some(_), Some(_)) => {
            eprintln!("Error: specify either --vor-freq or --ils-freq, not both");
            std::process::exit(1);
        }
        (None, None) => {
            eprintln!("Error: specify either --vor-freq or --ils-freq");
            std::process::exit(1);
        }
        _ => {}
    }

    let input_str = cli.input.to_string_lossy();
    let is_wav = input_str.ends_with(".wav") || input_str.ends_with(".WAV");
    let is_device_uri = voracious::device_uri::is_device_uri(&input_str);

    if cli.audio && is_wav && cli.ils_freq.is_some() {
        return Err("--audio is not supported for ILS WAV inputs".into());
    }

    // Setup audio output if enabled via --audio flag
    let audio_output = if cli.audio {
        let is_file_source = !is_device_uri;
        let buffer_size = if is_file_source {
            voracious::audio::AUDIO_RATE * 4 // 4 seconds for file playback
        } else {
            voracious::audio::AUDIO_RATE * 2 // 2 seconds for live sources
        };

        let audio = voracious::audio::AudioOutput::open(buffer_size, is_file_source)?;
        eprintln!(
            "Morse audio enabled on default output at {} Hz (mono)",
            voracious::audio::AUDIO_RATE
        );
        Some(audio)
    } else {
        None
    };

    // Handle WAV files separately (no need for sample-rate or center-freq)
    if is_wav {
        if let Some(ils_freq) = cli.ils_freq {
            let source = WavIlsLocalizerSource::new(
                &cli.input,
                ils_freq,
                cli.window,
                cli.morse_window,
                cli.debug_morse,
            )?;

            for result in source {
                println!("{}", serde_json::to_string(&result?)?);
            }
            return Ok(());
        } else if let Some(vor_freq) = cli.vor_freq {
            let mut source = WavVorSource::new(
                &cli.input,
                vor_freq,
                cli.window,
                cli.morse_window,
                cli.debug_morse,
            )?;
            if let Some(audio) = audio_output {
                source.set_audio_output(audio);
            }

            for result in source {
                println!("{}", serde_json::to_string(&result?)?);
            }
            return Ok(());
        }
    }

    let (sample_rate, center_freq, iq_format) = resolve_iq_settings(&cli)?;

    // Route to VOR or ILS decoder
    if let Some(vor_freq) = cli.vor_freq {
        // VOR I/Q mode
        let mut source = VorSource::new(
            cli.input,
            sample_rate,
            iq_format,
            vor_freq,
            center_freq,
            cli.window,
            cli.morse_window,
            cli.debug_morse,
        )?;

        // Pass audio output to source for streaming
        if let Some(audio) = audio_output {
            source.set_audio_output(audio);
        }

        for result in source {
            println!("{}", serde_json::to_string(&result?)?);
        }
    } else {
        // ILS Localizer I/Q mode
        let ils_freq = cli.ils_freq.unwrap(); // Already validated above
        use voracious::IlsLocalizerSource;
        let mut source = IlsLocalizerSource::new(
            cli.input,
            sample_rate,
            iq_format,
            ils_freq,
            center_freq,
            cli.window,
            cli.morse_window,
            cli.debug_morse,
        )?;

        // Pass audio output to source for streaming
        if let Some(audio) = audio_output {
            source.set_audio_output(audio);
        }

        for result in source {
            println!("{}", serde_json::to_string(&result?)?);
        }
    }

    Ok(())
}

fn infer_uri_param<'a>(uri: &'a str, keys: &[&str]) -> Option<&'a str> {
    let query = uri.split_once('?')?.1;
    for param in query.split('&') {
        let (k, v) = param.split_once('=')?;
        if keys.contains(&k) {
            return Some(v);
        }
    }
    None
}

fn infer_uri_u32_param(uri: &str, keys: &[&str]) -> Option<u32> {
    let raw = infer_uri_param(uri, keys)?;
    desperado::parse_si_value::<u32>(raw).ok()
}

fn infer_uri_f64_param(uri: &str, keys: &[&str]) -> Option<f64> {
    let raw = infer_uri_param(uri, keys)?;
    desperado::parse_si_value::<f64>(raw)
        .ok()
        .map(|hz| hz / 1e6)
}

/// Normalize explicit SI/Hz values to the library's MHz API. Bare numbers keep
/// the historical MHz meaning; suffixes never use a magnitude heuristic.
fn parse_frequency_mhz(input: &str) -> Result<f64, String> {
    let value = match input.trim().parse::<f64>() {
        Ok(mhz) => mhz,
        Err(_) => desperado::parse_si_value::<f64>(input).map_err(|e| e.to_string())? / 1e6,
    };
    if !value.is_finite() || value <= 0.0 || value * 1e6 > u32::MAX as f64 {
        return Err("Frequency must be positive, finite, and fit in u32 Hz".into());
    }
    Ok(value)
}

fn parse_sample_rate(input: &str) -> Result<u32, String> {
    let rate = desperado::parse_si_value::<u32>(input).map_err(|e| e.to_string())?;
    if rate == 0 {
        return Err("Sample rate must be positive".into());
    }
    Ok(rate)
}

fn resolve_iq_settings(cli: &Cli) -> Result<(u32, f64, IqFormat), Box<dyn std::error::Error>> {
    let input = cli.input.to_string_lossy();
    let live = voracious::device_uri::is_device_uri(&input);
    let native = voracious::sdriq::is_sdriq(&cli.input);
    let header = if native {
        Some(voracious::sdriq::SdriqHeader::from_path(&cli.input)?)
    } else {
        None
    };
    if native && cli.format.is_some() {
        return Err(
            "--format applies only to raw files; SDRIQ format is defined by its header".into(),
        );
    }
    let meta = desperado::capture::parse_capture_filename(&cli.input);
    let rate = cli
        .sample_rate
        .or_else(|| {
            live.then(|| infer_uri_u32_param(&input, &["rate", "sample_rate"]))
                .flatten()
        })
        .or_else(|| header.map(|h| h.sample_rate_hz))
        .or_else(|| meta.and_then(|m| m.sample_rate_hz))
        .unwrap_or(1_800_000);
    // Guard the existing fixed filter passbands instead of letting malformed
    // metadata trigger a cutoff assertion deep inside the DSP.
    if cli.vor_freq.is_some() && rate < 48_000 {
        return Err("I/Q sample rate must be at least 48k for the navigation passbands".into());
    }
    let nav = cli
        .vor_freq
        .or(cli.ils_freq)
        .ok_or("Select a VOR or ILS frequency")?;
    let center = cli.center_freq
        .or_else(|| live.then(|| infer_uri_f64_param(&input, &["freq", "frequency"])).flatten())
        .or_else(|| header.map(|h| h.center_freq_hz as f64 / 1e6))
        .or_else(|| meta.and_then(|m| m.center_freq_hz).map(|hz| hz as f64 / 1e6))
        .or_else(|| live.then_some(nav))
        .ok_or("Missing RF center: use --center-freq (e.g. 116M) or a recognized recording name/header")?;
    let format = cli
        .format
        .or_else(|| meta.and_then(|m| m.format))
        .unwrap_or(IqFormat::Cf32);
    Ok((rate, center, format))
}

#[cfg(test)]
#[path = "cli_tests.rs"]
mod tests;
