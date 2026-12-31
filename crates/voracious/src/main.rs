//! VOR/ILS/DME signal decoder CLI

use clap::Parser;
use std::path::PathBuf;
use voracious::decoders::{DmeChannel, DmeProcessor, DmeSide};
use voracious::receiver::{DumpOptions, MultiVorSource, ReceiverConfig, plan_center};
use voracious::{DmeSource, IqFormat, WavIlsLocalizerSource, WavVorSource};

#[derive(Parser)]
#[command(name = "voracious")]
#[command(about = "VOR/ILS/DME signal decoder for aviation navigation", long_about = None)]
struct Cli {
    /// Recording (.raw/.iq/.sdriq, optionally .zst), WAV audio, or SDR URI
    input: PathBuf,

    /// Sample rate in Hz (e.g. 384k); inferred from recording metadata/URI
    #[arg(short, long, value_parser = parse_sample_rate)]
    sample_rate: Option<u32>,

    /// Raw I/Q format override (otherwise inferred; cf32 for unknown raw files)
    #[arg(short, long)]
    format: Option<IqFormat>,

    /// VOR frequency: 116M, 116MHz, or legacy bare MHz (116). Repeat for
    /// several VORs in the captured band (`-v 115.1M -v 115.3M`): one line
    /// per radial, each with its `frequency_mhz`, all on standard output.
    #[arg(short, long, value_parser = parse_frequency_mhz)]
    vor_freq: Vec<f64>,

    /// ILS frequency: e.g. 108.8M (legacy bare MHz also accepted)
    #[arg(long, value_parser = parse_frequency_mhz)]
    ils_freq: Option<f64>,

    /// DME or TACAN: its channel (98Y) or the frequency of its VOR or
    /// localizer (115.15M). From I/Q recordings or SDRs only.
    #[arg(long, value_name = "CHANNEL|FREQ")]
    dme: Option<DmeChannel>,

    /// Whose pulses to receive: ground (the station: ident, replies) or
    /// aircraft (interrogations), 63 MHz apart. Taken from the RF center if
    /// it is known, else ground
    #[arg(long, value_name = "SIDE", value_parser = parse_side, requires = "dme")]
    dme_side: Option<DmeSide>,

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

    /// Play the Morse ident on the soundcard: the ILS's, the first VOR's, or
    /// DME's, or that of the VOR given (`--audio 115.3M`)
    #[arg(long, num_args = 0..=1, value_parser = parse_frequency_mhz)]
    audio: Option<Option<f64>>,

    /// Keep each VOR's radials in DIR (`vor_<date>_<time>_<freq>.jsonl`)
    #[arg(long, value_name = "DIR")]
    jsonl: Option<PathBuf>,

    /// Keep each VOR's AM audio in DIR (`gqrx_<date>_<time>_<freq>.wav`,
    /// readable again with `-v`)
    #[arg(long, value_name = "DIR")]
    wav: Option<PathBuf>,

    /// Keep each VOR's I/Q, decimated to about 50 kS/s around it, in DIR
    /// (`gqrx_<date>_<time>_<freq>_<rate>_fc.raw`, readable again)
    #[arg(long, value_name = "DIR")]
    iq: Option<PathBuf>,
}

impl Cli {
    /// The dump directories, per kind; one directory if they agree.
    fn dumps(&self) -> Result<DumpOptions, String> {
        let dirs: Vec<&PathBuf> = [&self.jsonl, &self.wav, &self.iq]
            .into_iter()
            .flatten()
            .collect();
        let Some(first) = dirs.first() else {
            return Ok(DumpOptions::none());
        };
        if dirs.iter().any(|d| d != first) {
            return Err("--jsonl, --wav and --iq must name the same directory".into());
        }
        Ok(DumpOptions {
            directory: (*first).clone(),
            jsonl: self.jsonl.is_some(),
            wav: self.wav.is_some(),
            iq: self.iq.is_some(),
        })
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let cli = Cli::parse();

    let kinds = [
        !cli.vor_freq.is_empty(),
        cli.ils_freq.is_some(),
        cli.dme.is_some(),
    ];
    if kinds.iter().filter(|&&given| given).count() != 1 {
        eprintln!("Error: specify one of --vor-freq, --ils-freq and --dme");
        std::process::exit(1);
    }
    let dumps = cli.dumps()?;

    let input_str = cli.input.to_string_lossy();
    let is_wav = input_str.ends_with(".wav") || input_str.ends_with(".WAV");
    let is_device_uri = voracious::device_uri::is_device_uri(&input_str);

    if is_wav && cli.vor_freq.len() > 1 {
        return Err("a WAV holds one VOR's audio: give one -v".into());
    }
    if (is_wav || cli.ils_freq.is_some() || cli.dme.is_some()) && !dumps.is_empty() {
        return Err("--jsonl, --wav and --iq apply to VORs from I/Q recordings or SDRs".into());
    }

    if is_wav && cli.dme.is_some() {
        return Err("a DME sends pulses, not a sound: give an I/Q recording".into());
    }
    if cli.dme.is_some() && !(cli.window.is_finite() && cli.window >= 0.1) {
        return Err("--window must be at least 0.1 s".into());
    }

    // Setup audio output if enabled via --audio flag
    let audio_output = if cli.audio.is_some() {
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
            let mut source = WavIlsLocalizerSource::new(
                &cli.input,
                ils_freq,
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
        } else if let Some(&vor_freq) = cli.vor_freq.first() {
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

    if let Some(channel) = cli.dme {
        let side = dme_side(&cli, channel, sample_rate, center_freq)?;
        let mut source = DmeSource::new(
            &cli.input,
            sample_rate,
            iq_format,
            channel,
            side,
            center_freq,
            cli.window,
            cli.morse_window,
        )?;
        if let Some(audio) = audio_output {
            if side == DmeSide::Aircraft {
                return Err("aircraft send no ident: --audio takes --dme-side ground".into());
            }
            source.set_audio_output(audio);
        }
        for result in source {
            println!("{}", serde_json::to_string(&result?)?);
        }
        return Ok(());
    }

    // Route to VOR or ILS decoder
    if !cli.vor_freq.is_empty() {
        let config = ReceiverConfig {
            format: iq_format,
            window_seconds: cli.window,
            morse_window_seconds: cli.morse_window,
            debug_morse: cli.debug_morse,
            ..ReceiverConfig::new(input_str.to_string(), sample_rate, center_freq)
        };
        let mut source = MultiVorSource::open(&config)?;
        for &vor_freq in &cli.vor_freq {
            source.add_vor(vor_freq, dumps.clone())?;
        }
        if let Some(audio) = audio_output {
            source.set_audio_output(audio, cli.audio.flatten());
        }
        for result in source.by_ref() {
            println!("{}", serde_json::to_string(&result?)?);
        }
        for file in source.finish()? {
            eprintln!("Wrote {}", file.display());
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

/// `up` and `down` are said of the pulses' way, as for 1030 and 1090 MHz.
fn parse_side(input: &str) -> Result<DmeSide, String> {
    match input.to_ascii_lowercase().as_str() {
        "ground" | "up" => Ok(DmeSide::Ground),
        "aircraft" | "down" => Ok(DmeSide::Aircraft),
        _ => Err("expected ground (or up), or aircraft (or down)".into()),
    }
}

/// The side asked for, or the only one that the captured band holds.
fn dme_side(cli: &Cli, channel: DmeChannel, rate: u32, center: f64) -> Result<DmeSide, String> {
    let half_band = f64::from(rate) / 2e6 - DmeProcessor::HALF_WIDTH / 1e6;
    let received = channel.side_within(center, half_band);
    match (received, cli.dme_side) {
        (Some(side), None) => Ok(side),
        (Some(side), Some(asked)) if side == asked => Ok(side),
        _ => Err(format!(
            "channel {channel}: the station sends on {} MHz and aircraft on {} MHz, \
             but {} MHz around {center} MHz are received",
            channel.frequency_mhz(DmeSide::Ground),
            channel.frequency_mhz(DmeSide::Aircraft),
            f64::from(rate) / 1e6,
        )),
    }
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
    if !cli.vor_freq.is_empty() && rate < 48_000 {
        return Err("I/Q sample rate must be at least 48k for the navigation passbands".into());
    }
    if cli.dme.is_some() && rate < DmeProcessor::MIN_SAMPLE_RATE {
        return Err("I/Q sample rate must be at least 1M for the pulses of a DME".into());
    }
    let dme = cli
        .dme
        .map(|channel| channel.frequency_mhz(cli.dme_side.unwrap_or(DmeSide::Ground)));
    let navs: Vec<f64> = (cli.vor_freq.iter().copied())
        .chain(cli.ils_freq)
        .chain(dme)
        .collect();
    if navs.is_empty() {
        return Err("Select a VOR, ILS or DME".into());
    }
    // Live, no centre given: between the VORs, clear of an RTL-SDR's DC spike.
    let planned = || {
        let hz: Vec<f64> = navs.iter().map(|f| f * 1e6).collect();
        plan_center(&hz, rate, input.starts_with("rtlsdr://")).map(|c| c / 1e6)
    };
    let center = cli.center_freq
        .or_else(|| live.then(|| infer_uri_f64_param(&input, &["freq", "frequency"])).flatten())
        .or_else(|| header.map(|h| h.center_freq_hz as f64 / 1e6))
        .or_else(|| meta.and_then(|m| m.center_freq_hz).map(|hz| hz as f64 / 1e6))
        .or_else(|| live.then(planned).flatten())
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
