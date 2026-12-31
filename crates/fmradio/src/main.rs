//! FM Demodulator for various IQ sources (mono or stereo with RDS)
//!
//! This application demonstrates FM demodulation with support for:
//! - RTL-SDR devices
//! - Airspy devices
//! - SoapySDR-compatible devices
//! - IQ file playback
//! - Mono or stereo decoding
//! - RDS (Radio Data System) decoding
//!
//! # Usage Examples
//!
//! ## RTL-SDR (mono)
//! ```bash
//! fmradio rtlsdr:// -c 105.1M
//! ```
//!
//! ## Airspy (mono)
//! ```bash
//! fmradio airspy:// -c 105.1M
//! ```
//!
//! ## RTL-SDR (stereo with RDS)
//! ```bash
//! fmradio rtlsdr:// -c 105.1M -v
//! ```
//!
//! ## SoapySDR
//! ```bash
//! fmradio 'soapy://?driver=hackrf' -c 105.1M
//! ```
//!
//! ## IQ File Playback
//! ```bash
//! fmradio samples.iq -c 105.1M --format cu8
//! ```
//!
//! ## China Digital Radio (compressed audio of each service)
//! ```bash
//! fmradio gqrx_20260728_230507_106100000_1024000_fc.raw.zst --cdr out
//! ```

use crossbeam::channel;
use desperado::wav::{WavFormat, WavWriter};
use fmradio::cdr::{CdrCompanion, CdrReceiver, CdrReception, CdrSound, CdrUnit};
use fmradio::{FmReceiver, RdsInfo};
use futures::StreamExt;
use ratatui::style::{Color, Modifier, Style};
use std::collections::{BTreeMap, btree_map::Entry};
use std::fs::File;
use std::io::{BufWriter, Write, stderr};
use std::str::FromStr;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};
use tracing::{Level, info, warn};
use tracing_subscriber::prelude::*;

use clap::{ArgAction, Parser};
use crossterm::event::{self, Event, KeyCode, KeyEventKind};
use crossterm::terminal::{disable_raw_mode, enable_raw_mode};
use desperado::rtlsdr::RtlSdrMessage;
use desperado::sdr::{gain_steps_for_source, is_device_uri};
use desperado::{DeviceConfig, Gain, IqAsyncSource, IqFormat};

use ratatui::{
    Terminal, TerminalOptions, Viewport,
    backend::CrosstermBackend,
    layout::{Constraint, Layout},
    text::{Line, Span},
    widgets::{Block, Borders, Paragraph},
};
use rubato::{
    Async, FixedAsync, Resampler, SincInterpolationParameters, SincInterpolationType,
    WindowFunction, audioadapter_buffers::direct::InterleavedSlice,
};
use tinyaudio::prelude::*;

#[derive(Debug, Clone, Copy)]
struct Frequency(u32);

#[derive(Parser, Debug)]
#[command(author, version, about = "FM demodulator from various IQ sources (mono or stereo)", long_about = None)]
struct Args {
    /// Source: file path, "-" (stdin), or SDR URI (rtlsdr://, airspy://, soapy://)
    source: String,

    /// Station frequency in Hz; auto-detected for recognized recording names
    #[arg(short, long, value_parser = Frequency::from_str)]
    center_freq: Option<Frequency>,

    /// Input sample rate; auto-detected for recognized recording names
    #[arg(short, long)]
    sample_rate: Option<u32>,

    /// Tuner gain (None for AGC, Some(gain) for manual)
    #[arg(short, long, default_value = None)]
    gain: Option<i32>,

    /// Capture/tuner offset from the station; inferred for recognized files
    #[arg(short, long, allow_hyphen_values = true)]
    offset_freq: Option<i32>,

    /// Enable automatic frequency correction
    #[arg(short, long, default_value_t = false)]
    afc: bool,

    /// Force mono decoding (default is stereo)
    #[arg(short = 'm', long, default_value_t = false)]
    mono: bool,

    /// Verbosity level (-v=info, -vv=debug, -vvv=trace)
    #[arg(short, long, action = ArgAction::Count)]
    verbose: u8,

    /// Disable audio output (for SSH/headless operation)
    #[arg(long, default_value_t = false)]
    no_audio: bool,

    /// Show inline text UI (non-fullscreen) with live FM/RDS stats
    #[arg(long, default_value_t = false)]
    tui: bool,

    /// IQ format for file input; auto-detected for recognized recording names
    #[arg(long)]
    format: Option<String>,

    /// Output raw FM-demodulated MPX signal to stdout (for piping to redsea)
    /// Format: signed 16-bit PCM at native MPX rate (use --resample-out for redsea)
    #[arg(long, default_value_t = false)]
    raw_out: bool,

    /// Resample raw output to this rate. Recommended: 171000 (3×57kHz) or 228000 (4×57kHz)
    /// for optimal RDS decoding with redsea
    #[arg(long)]
    resample_out: Option<u32>,

    /// Write demodulated audio to a 48 kHz 16-bit WAV file.
    #[arg(long)]
    wav: Option<std::path::PathBuf>,

    /// Receive China Digital Radio (CDR) instead of FM: write the sound of
    /// each service to PREFIX-<service>.wav, and as received (DRA) to .dra.
    #[arg(long, value_name = "PREFIX", conflicts_with_all = ["afc", "mono", "tui", "raw_out", "resample_out", "wav"])]
    cdr: Option<String>,

    /// Play this CDR service (for example 701) as it is received.
    #[arg(long, value_name = "SERVICE", requires = "cdr")]
    cdr_play: Option<u16>,
}

impl Args {
    fn center_freq_hz(&self) -> u32 {
        self.center_freq.expect("input arguments resolved").0
    }

    fn sample_rate_hz(&self) -> u32 {
        self.sample_rate.expect("input arguments resolved")
    }

    fn offset_freq_hz(&self) -> i32 {
        self.offset_freq.expect("input arguments resolved")
    }

    fn format_name(&self) -> &str {
        self.format.as_deref().expect("input arguments resolved")
    }
}

fn default_sample_rate_for_source(source: &str) -> u32 {
    if source.starts_with("airspy://") {
        3_000_000
    } else {
        2_000_000
    }
}

/// Capture parameters fmradio can take from a recording's file name.
#[derive(Debug, Clone, Copy)]
struct FileMeta {
    center_freq_hz: u32,
    sample_rate_hz: u32,
    format: IqFormat,
}

/// Recognise raw I/Q capture names (GQRX and rtl_sdr conventions, including
/// `.zst`) via [`desperado::capture`]. Names that do not encode center
/// frequency, sample rate and format, such as SDRuno WAV files, are ignored.
fn capture_file_metadata(path: &str) -> Option<FileMeta> {
    use desperado::capture::{CaptureConvention, parse_capture_filename};

    let meta = parse_capture_filename(path)?;
    if !matches!(
        meta.convention,
        CaptureConvention::Gqrx | CaptureConvention::RtlSdr
    ) {
        return None;
    }
    Some(FileMeta {
        center_freq_hz: meta.center_freq_hz?,
        sample_rate_hz: meta.sample_rate_hz?,
        format: meta.format?,
    })
}

fn resolve_input_args(args: &mut Args) -> desperado::Result<()> {
    let is_file = args.source != "-" && !is_device_uri(&args.source);
    let metadata = is_file
        .then(|| capture_file_metadata(&args.source))
        .flatten();

    let target_center = args
        .center_freq
        .map(|frequency| frequency.0)
        .or_else(|| metadata.map(|meta| meta.center_freq_hz))
        .ok_or_else(|| {
            std::io::Error::other(
                "--center-freq is required unless it can be detected from the file name",
            )
        })?;
    let sample_rate = args
        .sample_rate
        .or_else(|| metadata.map(|meta| meta.sample_rate_hz))
        .unwrap_or_else(|| default_sample_rate_for_source(&args.source));
    let format = args
        .format
        .clone()
        .or_else(|| metadata.map(|meta| meta.format.to_string()))
        .unwrap_or_else(|| "cu8".to_string());
    IqFormat::from_str(&format)
        .map_err(|error| std::io::Error::other(format!("Invalid format: {error}")))?;

    // The offset is the station frequency relative to the capture center.
    // Positive values shift an above-center station down; negative values
    // shift a below-center station up. A filename-aware file therefore uses
    // target minus capture center, while an on-center recording uses 0.
    let offset = if let Some(offset) = args.offset_freq {
        offset
    } else if let Some(meta) = metadata {
        i32::try_from(i64::from(target_center) - i64::from(meta.center_freq_hz)).map_err(|_| {
            std::io::Error::other("capture/target frequency difference exceeds i32 range")
        })?
    } else {
        200_000
    };

    args.center_freq = Some(Frequency(target_center));
    args.sample_rate = Some(sample_rate);
    args.format = Some(format.clone());
    args.offset_freq = Some(offset);

    if let Some(meta) = metadata {
        info!(
            capture_center_hz = meta.center_freq_hz,
            target_center_hz = target_center,
            sample_rate_hz = sample_rate,
            format,
            offset_hz = offset,
            "Auto-detected IQ capture parameters from file name"
        );
    }
    Ok(())
}

const AUDIO_RATE: usize = 48_000;

#[derive(Default, Clone)]
struct TuiState {
    mode: &'static str,
    source: String,
    center_freq_hz: u32,
    sample_rate_hz: u32,
    mpx_rate_hz: f32,
    iq_level_dbfs: f32,
    audio_buf_fill: usize,
    rds_ps: String,
    rds_rt: String,
    rds_pi: u16,
    rds_af_list: Vec<u32>,
    rds_total_blocks: u64,
    rds_valid_blocks: u64,
    rds_groups: u64,
    rds_ct: String,
    /// The digital services next to the station (CDR), and the one chosen.
    cdr: Option<CdrReception>,
    cdr_service: Option<u16>,
    /// None = auto gain, Some(db) = manual gain in dB
    gain: Option<f64>,
}

impl TuiState {
    fn show_rds(&mut self, rds: &RdsInfo) {
        self.rds_total_blocks = u64::from(rds.blocks_checked);
        self.rds_valid_blocks = u64::from(rds.blocks);
        self.rds_groups = u64::from(rds.groups);
        self.rds_ps = rds.station.clone().unwrap_or_default();
        self.rds_rt = rds.radio_text.clone().unwrap_or_default();
        self.rds_pi = rds.pi;
        self.rds_af_list = rds.alternative_frequencies.clone();
        self.rds_ct = rds.clock.clone().unwrap_or_default();
    }
}

fn spawn_inline_tui(
    state: Arc<Mutex<TuiState>>,
    running: Arc<AtomicBool>,
    stereo_enabled: Arc<AtomicBool>,
    adjust_tx: tokio::sync::mpsc::UnboundedSender<RtlSdrMessage>,
    can_hard_retune: bool,
    gain_steps: Vec<f64>,
) -> thread::JoinHandle<()> {
    thread::spawn(move || {
        let _ = enable_raw_mode();
        let backend = CrosstermBackend::new(stderr());
        let mut terminal = match Terminal::with_options(
            backend,
            TerminalOptions {
                viewport: Viewport::Inline(17),
            },
        ) {
            Ok(t) => t,
            Err(_) => {
                let _ = disable_raw_mode();
                return;
            }
        };

        while running.load(Ordering::Relaxed) {
            if let Ok(s) = state.lock() {
                let rds_bler = if s.rds_total_blocks > 0 {
                    100.0 * (1.0 - s.rds_valid_blocks as f64 / s.rds_total_blocks as f64)
                } else {
                    0.0
                };

                let bar = level_bar(s.iq_level_dbfs);
                let title = format!(
                    " fmradio, tuned on {} MHz: {} ",
                    s.center_freq_hz as f32 / 1_000_000.0,
                    s.rds_ps
                );
                let _ = terminal.draw(|f| {
                    let area = f.area();
                    // One line more when the station has digital services.
                    let height = 15 + u16::from(s.cdr.is_some());
                    let chunks =
                        Layout::vertical([Constraint::Length(height), Constraint::Length(1)])
                            .split(area);

                    let body = chunks[0];
                    let footer = chunks[1];
                    let stats_area = body;
                    let inner = stats_area.width.saturating_sub(4) as usize;
                    let src = one_line(&s.source, inner.saturating_sub(9));
                    let ps = one_line(&s.rds_ps, inner.saturating_sub(10));
                    let rt = one_line(&s.rds_rt, inner.saturating_sub(10));
                    let time = one_line(&s.rds_ct, inner.saturating_sub(10));
                    let pi_str = if s.rds_pi > 0 {
                        format!("0x{:04X}", s.rds_pi)
                    } else {
                        "—".to_string()
                    };
                    let af_list_str = if s.rds_af_list.is_empty() {
                        "—".to_string()
                    } else {
                        let mut sorted_af = s.rds_af_list.clone();
                        sorted_af.sort_unstable();
                        sorted_af
                            .iter()
                            .map(|&f| format!("{:.1}", f as f64 / 1_000_000.0))
                            .collect::<Vec<_>>()
                            .join(", ")
                    };
                    let gain_str = match s.gain {
                        None => "auto".to_string(),
                        Some(db) => format!("{:.1} dB", db),
                    };
                    let mut lines = vec![
                        Line::from(Span::styled(
                            format!(" Source: {}", src),
                            Style::default().add_modifier(Modifier::DIM),
                        )),
                        Line::from(Span::styled(
                            format!(
                                " In: {} Hz   MPX: {:.0} Hz   ({})   Gain: {}",
                                s.sample_rate_hz, s.mpx_rate_hz, s.mode, gain_str
                            ),
                            Style::default().add_modifier(Modifier::DIM),
                        )),
                        Line::from(Span::styled(
                            " ─────────────────────────────",
                            Style::default().add_modifier(Modifier::DIM),
                        )),
                        Line::from(format!(" RDS PS: {}", ps)),
                        Line::from(format!(" RDS RT: {}", rt)),
                        Line::from(format!(" RDS PI: {}", pi_str)),
                        Line::from(format!(" RDS Clock: {}", time)),
                        Line::from(format!(" RDS AF List: {}", af_list_str)),
                        Line::from(Span::styled(
                            " ─────────────────────────────",
                            Style::default().add_modifier(Modifier::DIM),
                        )),
                        Line::from(vec![
                            Span::styled(
                                format!(" IQ Level: {:+6.1} dBFS  ", s.iq_level_dbfs),
                                if s.iq_level_dbfs > -10.0 {
                                    Style::default().fg(Color::Red)
                                } else if s.iq_level_dbfs > -30.0 {
                                    Style::default().fg(Color::Green)
                                } else {
                                    Style::default().fg(Color::Yellow)
                                },
                            ),
                            Span::raw(bar.clone()),
                        ]),
                        Line::from(format!(" Audio Buffer: {} samples", s.audio_buf_fill)),
                        Line::from(format!(
                            " RDS Blocks: valid={} total={}  BLER={:5.1}%",
                            s.rds_valid_blocks, s.rds_total_blocks, rds_bler
                        )),
                        Line::from(format!(" RDS Groups: {}", s.rds_groups)),
                    ];
                    if let Some(cdr) = &s.cdr {
                        // Below the RDS, above the second rule.
                        lines.insert(8, cdr_line(cdr, s.cdr_service));
                    }
                    let p = Paragraph::new(lines).block(
                        Block::default()
                            .title(title)
                            .title_style(Style::new().fg(Color::Blue).add_modifier(Modifier::BOLD))
                            .borders(Borders::ALL),
                    );
                    f.render_widget(p, stats_area);

                    let mut controls = vec!["(Esc/Q) quit"];
                    if can_hard_retune {
                        controls.extend(["(←/→) 100kHz", "(↑/↓) 1MHz"]);
                    }
                    controls.push("(S) stereo");
                    if s.cdr.is_some() {
                        controls.push("(C) CDR");
                    }
                    if can_hard_retune {
                        controls.push("(+/-) gain");
                    }
                    let footer_widget = Paragraph::new(Line::from(Span::styled(
                        controls.join(" | "),
                        Style::default().add_modifier(Modifier::DIM),
                    )))
                    .centered();
                    f.render_widget(footer_widget, footer);
                });
            }

            if event::poll(Duration::from_millis(1)).unwrap_or(false) {
                match event::read() {
                    Ok(Event::Resize(_, _)) => {
                        let _ = terminal.autoresize();
                        let _ = terminal.clear();
                    }
                    Ok(Event::Key(key)) if key.kind == KeyEventKind::Press => match key.code {
                        KeyCode::Esc | KeyCode::Char('q') => {
                            running.store(false, Ordering::Relaxed);
                            break;
                        }
                        KeyCode::Char('s') | KeyCode::Char('S') => {
                            let now = stereo_enabled.load(Ordering::Relaxed);
                            stereo_enabled.store(!now, Ordering::Relaxed);
                        }
                        KeyCode::Char('c') | KeyCode::Char('C') => {
                            if let Ok(mut s) = state.lock() {
                                s.cdr_service = next_service(s.cdr.as_ref(), s.cdr_service);
                            }
                        }
                        KeyCode::Char('+') if can_hard_retune => {
                            if let Ok(mut s) = state.lock() {
                                let new_db = next_gain_up(s.gain.unwrap_or(30.0), &gain_steps);
                                s.gain = Some(new_db);
                                let _ = adjust_tx.send(RtlSdrMessage::Gain(Gain::Manual(new_db)));
                            }
                        }
                        KeyCode::Char('-') if can_hard_retune => {
                            if let Ok(mut s) = state.lock() {
                                let new_db = next_gain_down(s.gain.unwrap_or(30.0), &gain_steps);
                                s.gain = Some(new_db);
                                let _ = adjust_tx.send(RtlSdrMessage::Gain(Gain::Manual(new_db)));
                            }
                        }
                        KeyCode::Char('=') if can_hard_retune => {
                            if let Ok(mut s) = state.lock() {
                                s.gain = None;
                            }
                            let _ = adjust_tx.send(RtlSdrMessage::Gain(Gain::Auto));
                        }
                        KeyCode::Left if can_hard_retune => {
                            if let Ok(s) = state.lock() {
                                let next = s.center_freq_hz.saturating_sub(100_000).max(100_000);
                                drop(s);
                                if let Ok(mut s) = state.lock() {
                                    s.center_freq_hz = next;
                                }
                                let _ = adjust_tx.send(RtlSdrMessage::Frequency(next));
                            }
                        }
                        KeyCode::Right if can_hard_retune => {
                            if let Ok(s) = state.lock() {
                                let next = s.center_freq_hz.saturating_add(100_000);
                                drop(s);
                                if let Ok(mut s) = state.lock() {
                                    s.center_freq_hz = next;
                                }
                                let _ = adjust_tx.send(RtlSdrMessage::Frequency(next));
                            }
                        }
                        KeyCode::Up if can_hard_retune => {
                            if let Ok(s) = state.lock() {
                                let next = s.center_freq_hz.saturating_add(1_000_000);
                                drop(s);
                                if let Ok(mut s) = state.lock() {
                                    s.center_freq_hz = next;
                                }
                                let _ = adjust_tx.send(RtlSdrMessage::Frequency(next));
                            }
                        }
                        KeyCode::Down if can_hard_retune => {
                            if let Ok(s) = state.lock() {
                                let next = s.center_freq_hz.saturating_sub(1_000_000).max(100_000);
                                drop(s);
                                if let Ok(mut s) = state.lock() {
                                    s.center_freq_hz = next;
                                }
                                let _ = adjust_tx.send(RtlSdrMessage::Frequency(next));
                            }
                        }
                        _ => {}
                    },
                    _ => {}
                }
            }

            thread::sleep(Duration::from_millis(250));
        }

        let _ = terminal.clear();
        let _ = terminal.show_cursor();
        let _ = disable_raw_mode();
    })
}

/// The digital services next to the station: the one chosen reversed, and why
/// it is not heard.
fn cdr_line(cdr: &CdrReception, chosen: Option<u16>) -> Line<'static> {
    let mut spans = vec![Span::raw(" CDR: ")];
    for service in std::iter::once(None).chain(cdr.services.iter().copied().map(Some)) {
        let name = service.map_or_else(|| "FM".to_string(), |id| id.to_string());
        let style = if service == chosen {
            Style::default().add_modifier(Modifier::REVERSED)
        } else {
            Style::default()
        };
        spans.push(Span::styled(format!(" {name} "), style));
    }
    spans.push(Span::raw(format!("  MER {:.1} dB", cdr.mer_db)));
    if cdr.is_too_weak() {
        spans.push(Span::styled(
            "  too weak to be heard",
            Style::default().fg(Color::Yellow),
        ));
    } else if chosen != cdr.playing {
        spans.push(Span::raw("  waiting…"));
    }
    Line::from(spans)
}

/// FM, then each digital service, then FM again.
fn next_service(cdr: Option<&CdrReception>, chosen: Option<u16>) -> Option<u16> {
    let services = &cdr?.services;
    let Some(chosen) = chosen else {
        return services.first().copied();
    };
    let rank = services.iter().position(|&service| service == chosen)?;
    services.get(rank + 1).copied()
}

fn one_line(input: &str, max_len: usize) -> String {
    let mut s = input.replace(['\n', '\r', '\t'], " ");
    if s.len() > max_len {
        s.truncate(max_len.saturating_sub(3));
        s.push_str("...");
    }
    s
}

fn level_bar(dbfs: f32) -> String {
    let n = (((dbfs + 60.0) / 3.0).clamp(0.0, 20.0)) as usize;
    let mut s = String::from("[");
    s.push_str(&"#".repeat(n));
    s.push_str(&".".repeat(20usize.saturating_sub(n)));
    s.push(']');
    s
}

fn tuning_freq_from_center(center_freq_hz: u32, offset_freq_hz: i32) -> u32 {
    if offset_freq_hz >= 0 {
        center_freq_hz.saturating_sub(offset_freq_hz as u32)
    } else {
        center_freq_hz.saturating_add((-offset_freq_hz) as u32)
    }
}

#[tokio::main]
async fn main() -> desperado::Result<()> {
    let mut args = Args::parse();

    // Initialize tracing with verbosity level
    // 0 = WARN (quiet), 1 = INFO, 2 = DEBUG, 3+ = TRACE
    let app_level = if args.tui {
        // Keep inline dashboard stable (avoid interleaved logs).
        Level::WARN
    } else {
        match args.verbose {
            0 => Level::WARN,
            1 => Level::INFO,
            2 => Level::DEBUG,
            _ => Level::TRACE,
        }
    };

    let log_filter = tracing_subscriber::filter::Targets::new()
        .with_target("fmradio", app_level)
        .with_target("desperado", app_level)
        .with_target("rtl_sdr_rs", Level::WARN)
        .with_default(Level::WARN);
    let _ = tracing_subscriber::registry()
        .with(log_filter)
        .with(
            tracing_subscriber::fmt::layer()
                .with_writer(std::io::stderr)
                .with_target(false),
        )
        .try_init();

    resolve_input_args(&mut args)?;

    // Create IQ source based on selected type
    let mut current_center_hz = args.center_freq_hz();
    let (mut iq_source, effective_gain) = build_iq_source(
        &args,
        tuning_freq_from_center(current_center_hz, args.offset_freq_hz()),
    )
    .await?;

    if let Some(prefix) = &args.cdr {
        let result = run_cdr(&mut iq_source, &args, prefix).await;
        if is_device_uri(&args.source)
            && let Err(error) = iq_source.stop().await
        {
            warn!(%error, "Unable to stop IQ source cleanly");
        }
        return result;
    }

    let initial_stereo = !args.mono;
    let stereo_enabled = Arc::new(AtomicBool::new(initial_stereo));
    let (adjust_tx, mut adjust_rx) = tokio::sync::mpsc::unbounded_channel::<RtlSdrMessage>();

    info!(
        "FM demodulator: {} mode, source: {}",
        if initial_stereo { "stereo" } else { "mono" },
        args.source
    );

    let channels = if args.tui || initial_stereo { 2 } else { 1 };
    let mut wav_writer = args
        .wav
        .as_deref()
        .map(|path| WavWriter::create(path, AUDIO_RATE as u32, channels as u16, WavFormat::Pcm16))
        .transpose()?;

    // Setup audio output - larger buffer for file playback to prevent underruns
    let is_file_source = is_file_like_source(&args.source);
    let buffer_size = if is_file_source {
        AUDIO_RATE * 4 // 4 seconds for file playback
    } else {
        AUDIO_RATE * 2 // 2 seconds for live sources
    };
    let (tx, rx) = channel::bounded::<f32>(buffer_size);
    let queue = rx.clone();

    let _device = if !args.no_audio {
        let config = OutputDeviceParameters {
            channels_count: channels,
            sample_rate: AUDIO_RATE,
            channel_sample_count: 1024,
        };
        Some(
            run_output_device(config, move |data| {
                for sample in data.iter_mut() {
                    *sample = rx.try_recv().unwrap_or(0.0);
                }
            })
            .unwrap(),
        )
    } else {
        info!("Audio output disabled (--no-audio)");
        None
    };

    let tui_state = Arc::new(Mutex::new(TuiState {
        mode: if initial_stereo { "stereo" } else { "mono" },
        source: args.source.clone(),
        center_freq_hz: args.center_freq_hz(),
        sample_rate_hz: args.sample_rate_hz(),
        mpx_rate_hz: 0.0,
        iq_level_dbfs: -120.0,
        audio_buf_fill: 0,
        rds_ps: String::new(),
        rds_rt: String::new(),
        rds_pi: 0,
        rds_af_list: Vec::new(),
        rds_total_blocks: 0,
        rds_valid_blocks: 0,
        rds_groups: 0,
        rds_ct: String::new(),
        cdr: None,
        cdr_service: None,
        gain: effective_gain,
    }));
    let app_running = Arc::new(AtomicBool::new(true));
    let tui_thread = if args.tui {
        let can_hard_retune = args.source.starts_with("rtlsdr://")
            || args.source.starts_with("airspy://")
            || args.source.starts_with("hackrf://");
        let gain_steps = gain_steps_for_source(&args.source);
        Some(spawn_inline_tui(
            tui_state.clone(),
            app_running.clone(),
            stereo_enabled.clone(),
            adjust_tx.clone(),
            can_hard_retune,
            gain_steps,
        ))
    } else {
        None
    };

    let sig_running = app_running.clone();
    tokio::spawn(async move {
        if tokio::signal::ctrl_c().await.is_ok() {
            sig_running.store(false, Ordering::Relaxed);
        }
    });

    // The device is tuned `offset` below the station.
    let tuning_hz = tuning_freq_from_center(current_center_hz, args.offset_freq_hz());
    let mut fm = FmReceiver::new(
        args.sample_rate_hz(),
        tuning_hz as f64,
        current_center_hz as f64,
    );
    fm.set_afc(args.afc);
    fm.stereo_enabled = initial_stereo;
    // Outside the dashboard, RDS groups go to the log as JSON (-v).
    fm.set_rds_log(!args.tui);
    if args.raw_out {
        fm.audio_enabled = false;
        fm.mpx_enabled = true;
    }
    info!("[DSP] MPX rate: {} Hz", fm.mpx_rate());
    if let Ok(mut s) = tui_state.lock() {
        s.mpx_rate_hz = fm.mpx_rate();
    }

    let run_result = run(
        &mut iq_source,
        &args,
        &mut fm,
        channels,
        tx.clone(),
        &queue,
        wav_writer.as_mut(),
        args.tui.then(|| tui_state.clone()),
        stereo_enabled.clone(),
        &mut adjust_rx,
        &mut current_center_hz,
        app_running.clone(),
    )
    .await;

    if is_file_source && !args.no_audio && app_running.load(Ordering::Relaxed) {
        let drain_start = Instant::now();
        let max_drain = Duration::from_secs(10);
        while !tx.is_empty() && drain_start.elapsed() < max_drain {
            thread::sleep(Duration::from_millis(20));
        }
    }

    // Always restore TUI terminal state, including on I/O errors.
    app_running.store(false, Ordering::Relaxed);
    if let Some(handle) = tui_thread {
        let _ = handle.join();
    }

    // Join the SDR workers before returning, even if decoding failed.
    if is_device_uri(&args.source)
        && let Err(error) = iq_source.stop().await
    {
        warn!(%error, "Unable to stop IQ source cleanly");
    }

    if let Some(writer) = wav_writer.take() {
        writer.finish()?;
    }
    run_result
}

/// Periodically observe quit requests even when an IQ stream stops delivering samples.
async fn next_while_running<S: futures::Stream + Unpin>(
    source: &mut S,
    running: &AtomicBool,
) -> Option<S::Item> {
    while running.load(Ordering::Relaxed) {
        if let Ok(chunk) = tokio::time::timeout(Duration::from_millis(100), source.next()).await {
            return chunk;
        }
    }
    None
}

/// Build the IQ source and return `(source, effective_gain_db)`.
/// `effective_gain_db` is `Some(db)` when a manual gain is in effect (either
/// from the CLI or from a backend-specific default), or `None` for auto-gain.
async fn build_iq_source(
    args: &Args,
    tuning_freq: u32,
) -> desperado::Result<(IqAsyncSource, Option<f64>)> {
    if args.source == "-" {
        let format = IqFormat::from_str(args.format_name())
            .map_err(|e| std::io::Error::other(format!("Invalid format: {}", e)))?;
        let gain = args.gain.map(|g| g as f64 / 10.0);
        return Ok((
            IqAsyncSource::from_stdin(tuning_freq, args.sample_rate_hz(), 16384, format),
            gain,
        ));
    }

    if !is_device_uri(&args.source) {
        let format = IqFormat::from_str(args.format_name())
            .map_err(|e| std::io::Error::other(format!("Invalid format: {}", e)))?;
        let gain = args.gain.map(|g| g as f64 / 10.0);
        return Ok((
            IqAsyncSource::from_file(
                &args.source,
                tuning_freq,
                args.sample_rate_hz(),
                16384,
                format,
            )
            .await?,
            gain,
        ));
    }

    let (configured_uri, effective_gain) =
        ensure_tuning_query(&args.source, tuning_freq, args.sample_rate_hz(), args.gain);
    let config = DeviceConfig::from_str(&configured_uri)
        .map_err(|e| std::io::Error::other(format!("Invalid SDR URI: {}", e)))?;

    Ok((
        IqAsyncSource::from_device_config(&config).await?,
        effective_gain,
    ))
}

fn is_file_like_source(input: &str) -> bool {
    input == "-" || !is_device_uri(input)
}

/// Build the full URI with tuning parameters.
/// Returns `(configured_uri, effective_gain_db)` so the TUI can display the
/// actual gain even when a backend-specific default was injected.
fn ensure_tuning_query(
    uri: &str,
    center_freq_hz: u32,
    sample_rate: u32,
    gain: Option<i32>,
) -> (String, Option<f64>) {
    let has_query = uri.contains('?');
    let has_freq = uri.contains("freq=") || uri.contains("frequency=");
    let has_rate = uri.contains("rate=") || uri.contains("sample_rate=");
    let has_gain = uri.contains("gain=");
    let has_amp = uri.contains("amp=") || uri.contains("amp_enable=");

    let mut out = uri.to_string();
    if !has_query {
        out.push('?');
    }
    if !has_freq {
        if !out.ends_with('?') && !out.ends_with('&') {
            out.push('&');
        }
        out.push_str(&format!("freq={center_freq_hz}"));
    }
    if !has_rate {
        if !out.ends_with('?') && !out.ends_with('&') {
            out.push('&');
        }
        out.push_str(&format!("rate={sample_rate}"));
    }

    let mut effective_gain: Option<f64> = gain.map(|g| {
        if uri.starts_with("rtlsdr://") {
            f64::from(g) / 10.0
        } else {
            f64::from(g)
        }
    });

    if !has_gain {
        if !out.ends_with('?') && !out.ends_with('&') {
            out.push('&');
        }
        if let Some(g) = gain {
            // Backward compatibility: fmradio historically treated RTL-SDR gain
            // CLI values as tenths of dB (e.g. -g 300 => 30.0 dB).
            // Keep that behavior for rtlsdr:// while preserving raw values for
            // other backends.
            if uri.starts_with("rtlsdr://") {
                out.push_str(&format!("gain={:.1}", f64::from(g) / 10.0));
            } else {
                out.push_str(&format!("gain={g}"));
            }
        } else if uri.starts_with("rtlsdr://") {
            // RTL-SDR hardware AGC clips strong FM signals. Default to 29.7 dB
            // manual gain which works well for FM broadcast reception.
            out.push_str("gain=29.7");
            effective_gain = Some(29.7);
        } else if uri.starts_with("airspy://") {
            out.push_str("gain=40");
            effective_gain = Some(40.0);
        } else if uri.starts_with("hackrf://") {
            out.push_str("gain=72");
            effective_gain = Some(72.0);
        }
    }

    if uri.starts_with("hackrf://") && !has_amp {
        if !out.ends_with('?') && !out.ends_with('&') {
            out.push('&');
        }
        out.push_str("amp=true");
    }

    (out, effective_gain)
}

/// The demodulation loop: chunks to the receiver, its audio to the sound
/// card (a file's pace set by the audio queue) and the WAV file, its RDS to
/// the dashboard; retuning and gain from the dashboard.
#[allow(clippy::too_many_arguments)]
async fn run(
    iq_source: &mut IqAsyncSource,
    args: &Args,
    fm: &mut FmReceiver,
    channels: usize,
    tx: channel::Sender<f32>,
    queue: &channel::Receiver<f32>,
    mut wav_writer: Option<&mut WavWriter>,
    tui_state: Option<Arc<Mutex<TuiState>>>,
    stereo_enabled: Arc<AtomicBool>,
    adjust_rx: &mut tokio::sync::mpsc::UnboundedReceiver<RtlSdrMessage>,
    current_center_hz: &mut u32,
    running: Arc<AtomicBool>,
) -> desperado::Result<()> {
    let is_file_source = is_file_like_source(&args.source);
    let mut settle_drop_chunks = 0usize;
    let mut raw_out = args
        .raw_out
        .then(|| RawOut::new(fm.mpx_rate(), args.resample_out));

    // The digital services of the station, on the dashboard only.
    let companion = |station_hz: u32| {
        let tuning_hz = tuning_freq_from_center(station_hz, args.offset_freq_hz());
        CdrCompanion::new(
            args.sample_rate_hz(),
            f64::from(tuning_hz),
            f64::from(station_hz),
        )
    };
    let mut cdr = tui_state
        .is_some()
        .then(|| companion(*current_center_hz))
        .flatten();

    while let Some(chunk) = next_while_running(iq_source, &running).await {
        if !running.load(Ordering::Relaxed) {
            break;
        }

        // Check for control messages (non-blocking)
        while let Ok(msg) = adjust_rx.try_recv() {
            match msg {
                RtlSdrMessage::Frequency(desired_center)
                    if desired_center != *current_center_hz =>
                {
                    let tuning_freq =
                        tuning_freq_from_center(desired_center, args.offset_freq_hz());
                    match iq_source.tune(tuning_freq) {
                        Ok(()) => {
                            *current_center_hz = desired_center;
                            // Demodulation, stereo and RDS start again.
                            fm.set_station(tuning_freq as f64, desired_center as f64);
                            if let Some(state) = &tui_state
                                && let Ok(mut s) = state.lock()
                            {
                                s.center_freq_hz = desired_center;
                                s.show_rds(&RdsInfo::default());
                                s.cdr = None;
                                s.cdr_service = None;
                                cdr = companion(desired_center);
                            }
                            // Samples still in flight from the previous frequency.
                            settle_drop_chunks = 12;
                        }
                        Err(e) => {
                            warn!("Retune failed: {}", e);
                        }
                    }
                }
                RtlSdrMessage::Gain(gain) => {
                    if let Err(e) = iq_source.set_gain(gain) {
                        warn!("Gain change failed: {}", e);
                    }
                }
                _ => {}
            }
        }

        let chunk = chunk.map_err(|e| std::io::Error::other(format!("{}", e)))?;

        if settle_drop_chunks > 0 {
            settle_drop_chunks -= 1;
            continue;
        }

        fm.stereo_enabled = stereo_enabled.load(Ordering::Relaxed);
        let mut out = fm.process(&chunk);
        if let (Some(cdr), Some(state)) = (cdr.as_mut(), &tui_state) {
            let chosen = state.lock().ok().and_then(|s| s.cdr_service);
            if chosen != cdr.service() {
                cdr.select_service(chosen);
                // Heard now, not after the seconds already waiting.
                while queue.try_recv().is_ok() {}
            }
            let digital = cdr.process(&chunk);
            if let Some(audio) = digital.audio {
                out.audio = audio;
            }
            if let Ok(mut s) = state.lock() {
                if digital.absent {
                    s.cdr = None;
                } else if let Some(reception) = cdr.reception() {
                    s.cdr = Some(reception);
                }
            }
        }
        if let Some(state) = &tui_state
            && let Ok(mut s) = state.lock()
        {
            s.iq_level_dbfs = out.level_dbfs;
            s.audio_buf_fill = tx.len();
            s.mode = if fm.stereo_enabled { "stereo" } else { "mono" };
            if let Some(rds) = &out.rds {
                s.show_rds(rds);
            }
        }

        if let Some(raw) = raw_out.as_mut() {
            raw.write(&out.mpx);
            continue;
        }

        // Stereo from the receiver; mono keeps one of its (equal) channels.
        let audio = if channels == 1 {
            out.audio.iter().step_by(2).copied().collect()
        } else {
            out.audio
        };
        if let Some(writer) = wav_writer.as_deref_mut() {
            writer.write(&audio)?;
        }

        if !args.no_audio {
            if is_file_source {
                // Blocking: the audio queue paces the file.
                for sample in audio {
                    if tx.send(sample).is_err() {
                        break;
                    }
                }
            } else {
                // The output rate follows the queue (the device's clock drifts).
                fm.adjust_rate(tx.len() as f64 / (AUDIO_RATE * 2) as f64);
                for sample in audio {
                    if tx.try_send(sample).is_err() {
                        break;
                    }
                }
            }
        }
    }

    let rds = fm.rds();
    let bler = if rds.blocks_checked > 0 {
        (100.0 * (1.0 - rds.blocks as f64 / rds.blocks_checked as f64)).max(0.0)
    } else {
        0.0
    };
    tracing::info!(
        rds_blocks_received = rds.blocks,
        rds_blocks_checked = rds.blocks_checked,
        rds_groups = rds.groups,
        rds_bler_pct = format!("{:.1}", bler),
        "RDS decode summary"
    );

    Ok(())
}

/// The files of a CDR service, `<path>.dra` and `<path>.wav`.
struct CdrFiles {
    path: String,
    dra: BufWriter<File>,
    /// Created with the first sound, which gives its rate.
    wav: Option<WavWriter>,
    sound: CdrSound,
}

impl CdrFiles {
    fn create(path: String) -> std::io::Result<Self> {
        Ok(Self {
            dra: BufWriter::new(File::create(format!("{path}.dra"))?),
            path,
            wav: None,
            sound: CdrSound::new(),
        })
    }

    /// Writes a unit, and returns its sound (with that of the units lost since
    /// the last one, so that the time is kept).
    fn write(&mut self, unit: &CdrUnit) -> std::io::Result<Vec<f32>> {
        self.dra.write_all(&unit.data)?;
        let (sound, error) = self.sound.decode(unit);
        if let Some(error) = error {
            warn!("CDR {}: {error}", self.path);
        }
        let samples = sound.into_flattened();
        if self.wav.is_none()
            && let Some(rate) = self.sound.sample_rate()
        {
            let path = format!("{}.wav", self.path);
            self.wav = Some(WavWriter::create(path, rate, 2, WavFormat::Pcm16)?);
        }
        if let Some(wav) = &mut self.wav {
            wav.write(&samples)?;
        }
        Ok(samples)
    }

    fn finish(mut self) -> std::io::Result<()> {
        self.dra.flush()?;
        let info = self.sound.info();
        println!(
            "{}.dra, .wav: {} units, {} decoded, {} with DRA+",
            self.path, info.units, info.cores_valid, info.extensions_valid
        );
        self.wav.map_or(Ok(()), WavWriter::finish)
    }
}

/// The sound card for a CDR service, and where to send its samples.
fn cdr_player() -> std::io::Result<(Box<dyn BaseAudioOutputDevice>, channel::Sender<f32>)> {
    let (tx, rx) = channel::bounded::<f32>(AUDIO_RATE * 2 * 4);
    // Units come by frames of 640 ms: start one frame late.
    for _ in 0..AUDIO_RATE * 2 * 2 / 3 {
        let _ = tx.try_send(0.0);
    }
    let config = OutputDeviceParameters {
        channels_count: 2,
        sample_rate: AUDIO_RATE,
        channel_sample_count: 1024,
    };
    let device = run_output_device(config, move |data| {
        for sample in data.iter_mut() {
            *sample = rx.try_recv().unwrap_or(0.0);
        }
    })
    .map_err(|e| std::io::Error::other(e.to_string()))?;
    Ok((device, tx))
}

/// `--cdr`: the sound of each service to its own files, and one of them to
/// the sound card, until the end of the recording or Ctrl-C, then a summary.
async fn run_cdr(
    iq_source: &mut IqAsyncSource,
    args: &Args,
    prefix: &str,
) -> desperado::Result<()> {
    let station_hz = args.center_freq_hz();
    let tuning_hz = tuning_freq_from_center(station_hz, args.offset_freq_hz());
    let mut receiver = CdrReceiver::new(
        args.sample_rate_hz(),
        f64::from(tuning_hz),
        f64::from(station_hz),
    )
    .map_err(std::io::Error::other)?;
    let running = Arc::new(AtomicBool::new(true));
    let stop = running.clone();
    tokio::spawn(async move {
        if tokio::signal::ctrl_c().await.is_ok() {
            stop.store(false, Ordering::Relaxed);
        }
    });

    let player = args.cdr_play.map(|_| cdr_player()).transpose()?;
    let live = is_device_uri(&args.source);
    let mut files = BTreeMap::new();
    let mut save = |units: Vec<CdrUnit>| -> std::io::Result<()> {
        for unit in units {
            // Until its identifier is known, a service goes by its rank.
            let name = unit
                .service_id
                .map_or_else(|| format!("rank{}", unit.service), |id| id.to_string());
            let service = match files.entry(name) {
                Entry::Occupied(entry) => entry.into_mut(),
                Entry::Vacant(entry) => {
                    let path = format!("{prefix}-{}", entry.key());
                    info!("CDR service {}: writing {path}.wav", entry.key());
                    entry.insert(CdrFiles::create(path)?)
                }
            };
            let samples = service.write(&unit)?;
            if let Some((_, tx)) = &player
                && args.cdr_play == unit.service_id
            {
                for sample in samples {
                    // A recording is read at the pace of the sound card.
                    let _ = if live {
                        tx.try_send(sample).is_ok()
                    } else {
                        tx.send(sample).is_ok()
                    };
                }
            }
        }
        Ok(())
    };
    while let Some(chunk) = next_while_running(iq_source, &running).await {
        let chunk = chunk.map_err(|e| std::io::Error::other(format!("{e}")))?;
        save(receiver.process(&chunk))?;
    }
    save(receiver.finish())?;

    let info = receiver.info();
    if info.subframes == 0 {
        println!("No CDR signal");
        return Ok(());
    }
    println!(
        "CDR: offset {:+.0} Hz, MER {:.1} dB, system information {}/{}",
        info.offset_hz, info.mer_db, info.subframes_valid, info.subframes
    );
    if let Some(configuration) = info.configuration.filter(|c| !c.is_supported()) {
        println!("Unsupported configuration: {configuration:?}");
    }
    println!(
        "Frames {}, service descriptions {}, multiplexes {}, LDPC codewords {}/{}",
        info.frames,
        info.descriptions_valid,
        info.multiplexes_valid,
        info.codewords_valid,
        info.codewords
    );
    if let Some(network) = &info.network {
        let frequencies: Vec<String> = network
            .frequencies_hz
            .iter()
            .map(|&f| format!("{} MHz", f as f64 / 1e6))
            .collect();
        println!(
            "Network: {:?}, {}, {}",
            network.name,
            network.country,
            frequencies.join(", ")
        );
    }
    println!("Services: {:?}", info.services);
    if info.guide_or_data {
        println!("A service guide or data is present (not decoded)");
    }
    if let Some(service) = args.cdr_play
        && !info.services.contains(&service)
    {
        println!("No service {service} to play");
    }
    for service in files.into_values() {
        service.finish()?;
    }
    if let Some((_, tx)) = &player {
        while !live && !tx.is_empty() && running.load(Ordering::Relaxed) {
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
    }
    Ok(())
}

/// `--raw-out`: the multiplex to stdout as signed 16-bit PCM (for redsea),
/// resampled if asked.
struct RawOut {
    resampler: Option<Async<f32>>,
    leftover: Vec<f32>,
}

impl RawOut {
    fn new(mpx_rate: f32, target_rate: Option<u32>) -> Self {
        let resampler = match target_rate {
            Some(target) if target != mpx_rate as u32 => {
                let params = SincInterpolationParameters {
                    sinc_len: 128,
                    f_cutoff: Some(0.9),
                    interpolation: SincInterpolationType::Cubic,
                    oversampling_factor: 128,
                    window: WindowFunction::BlackmanHarris2,
                };
                info!("[RAW-OUT] Resampling from {mpx_rate} Hz to {target} Hz");
                Some(
                    Async::<f32>::new_sinc(
                        target as f64 / mpx_rate as f64,
                        1.1,
                        &params,
                        1024,
                        1,
                        FixedAsync::Output,
                    )
                    .expect("valid resampler parameters"),
                )
            }
            _ => {
                info!("[RAW-OUT] Outputting at {mpx_rate} Hz (use --resample-out to change)");
                None
            }
        };
        Self {
            resampler,
            leftover: Vec::new(),
        }
    }

    fn write(&mut self, mpx: &[f32]) {
        let samples = match self.resampler.as_mut() {
            Some(resampler) => {
                self.leftover.extend_from_slice(mpx);
                let mut output = Vec::new();
                loop {
                    let needed = resampler.input_frames_next();
                    if self.leftover.len() < needed {
                        break;
                    }
                    let input = InterleavedSlice::new(&self.leftover[..needed], 1, needed)
                        .expect("validated raw input length");
                    if let Ok(resampled) = resampler.process(&input, None) {
                        output.extend(resampled.take_data());
                    }
                    self.leftover.drain(..needed);
                }
                output
            }
            None => mpx.to_vec(),
        };
        // The discriminator gives about ±π at full deviation: ~25000 leaves
        // headroom.
        let mut stdout = std::io::stdout().lock();
        for sample in samples {
            let scaled = (sample * 5000.0).clamp(-32768.0, 32767.0) as i16;
            let _ = stdout.write_all(&scaled.to_le_bytes());
        }
        let _ = stdout.flush();
    }
}

impl FromStr for Frequency {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let s = s.trim();
        if let Some(stripped) = s.strip_suffix('M') {
            let val: f32 = stripped.trim().parse().map_err(|_| "Invalid MHz value")?;
            Ok(Frequency((val * 1_000_000.0) as u32))
        } else if let Some(stripped) = s.strip_suffix('k') {
            let val: f32 = stripped.trim().parse().map_err(|_| "Invalid kHz value")?;
            Ok(Frequency((val * 1_000.0) as u32))
        } else {
            let val: u32 = s.parse().map_err(|_| "Invalid Hz value")?;
            Ok(Frequency(val))
        }
    }
}

/// Find the next gain step above `current` (or the max if already at/above the top).
fn next_gain_up(current: f64, steps: &[f64]) -> f64 {
    const EPS: f64 = 0.05;
    for &s in steps {
        if s > current + EPS {
            return s;
        }
    }
    steps.last().copied().unwrap_or(current)
}

/// Find the next gain step below `current` (or the min if already at/below the bottom).
fn next_gain_down(current: f64, steps: &[f64]) -> f64 {
    const EPS: f64 = 0.05;
    for &s in steps.iter().rev() {
        if s < current - EPS {
            return s;
        }
    }
    steps.first().copied().unwrap_or(current)
}

#[cfg(test)]
mod tests {
    #[tokio::test]
    async fn quit_wakes_an_idle_iq_stream() {
        let running = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(true));
        let quit = running.clone();
        tokio::spawn(async move {
            tokio::time::sleep(std::time::Duration::from_millis(10)).await;
            quit.store(false, std::sync::atomic::Ordering::Relaxed);
        });
        let mut source = futures::stream::pending::<()>();
        let result = tokio::time::timeout(
            std::time::Duration::from_secs(1),
            super::next_while_running(&mut source, &running),
        )
        .await
        .expect("quit must not wait for another IQ chunk");
        assert!(result.is_none());
    }

    use super::*;

    #[test]
    fn the_cdr_key_goes_round_the_services() {
        let cdr = CdrReception {
            services: vec![701, 703],
            mer_db: 14.0,
            audio: Some(1.0),
            playing: None,
        };
        let next = |chosen| next_service(Some(&cdr), chosen);
        assert_eq!(next(None), Some(701));
        assert_eq!(next(Some(701)), Some(703));
        assert_eq!(next(Some(703)), None);
        assert_eq!(next(Some(9)), None);
        assert_eq!(next_service(None, Some(701)), None);
        let text = |line: Line| -> String { line.spans.iter().map(|s| &*s.content).collect() };
        assert_eq!(
            text(cdr_line(&cdr, Some(703))),
            " CDR:  FM  701  703   MER 14.0 dB  waiting…"
        );
    }

    fn file_args(source: &str) -> Args {
        Args {
            source: source.to_string(),
            center_freq: None,
            sample_rate: None,
            gain: None,
            offset_freq: None,
            afc: false,
            mono: false,
            verbose: 0,
            no_audio: true,
            tui: false,
            format: None,
            raw_out: false,
            resample_out: None,
            wav: None,
            cdr: None,
            cdr_play: None,
        }
    }

    #[test]
    fn resolves_gqrx_file_metadata_without_flags() {
        let mut args = file_args("gqrx_20260728_225737_94500000_1024000_fc.raw");
        resolve_input_args(&mut args).unwrap();
        assert_eq!(args.center_freq_hz(), 94_500_000);
        assert_eq!(args.sample_rate_hz(), 1_024_000);
        assert_eq!(args.format_name(), "cf32");
        assert_eq!(args.offset_freq_hz(), 0);
    }

    #[test]
    fn resolves_rtlsdr_file_metadata_and_compression_suffix() {
        let mut args = file_args("rtlsdr_20210215_103300000_1102500_cu8.bin.zst");
        resolve_input_args(&mut args).unwrap();
        assert_eq!(args.center_freq_hz(), 103_300_000);
        assert_eq!(args.sample_rate_hz(), 1_102_500);
        assert_eq!(args.format_name(), "cu8");
        assert_eq!(args.offset_freq_hz(), 0);
    }

    #[test]
    fn resolves_undated_rtlsdr_file_metadata() {
        let mut args = file_args("rtlsdr_94500000_1024000_paris.cu8");
        resolve_input_args(&mut args).unwrap();
        assert_eq!(args.center_freq_hz(), 94_500_000);
        assert_eq!(args.sample_rate_hz(), 1_024_000);
        assert_eq!(args.format_name(), "cu8");
    }

    #[test]
    fn sdruno_wav_names_are_not_raw_capture_metadata() {
        assert!(capture_file_metadata("SDRuno_20200908_152020Z_94500kHz.wav").is_none());
    }

    #[test]
    fn explicit_station_uses_capture_center_delta() {
        let mut args = file_args("gqrx_20260728_225737_94500000_1024000_fc.raw");
        args.center_freq = Some(Frequency(94_700_000));
        resolve_input_args(&mut args).unwrap();
        assert_eq!(args.offset_freq_hz(), 200_000);
    }

    #[test]
    fn explicit_file_parameters_override_filename() {
        let mut args = file_args("gqrx_20260728_225737_94500000_1024000_fc.raw");
        args.center_freq = Some(Frequency(95_000_000));
        args.sample_rate = Some(2_400_000);
        args.format = Some("cs16".to_string());
        args.offset_freq = Some(123_000);
        resolve_input_args(&mut args).unwrap();
        assert_eq!(args.center_freq_hz(), 95_000_000);
        assert_eq!(args.sample_rate_hz(), 2_400_000);
        assert_eq!(args.format_name(), "cs16");
        assert_eq!(args.offset_freq_hz(), 123_000);
    }

    #[test]
    fn hackrf_default_uri_enables_rf_amp() {
        let (uri, effective_gain) = ensure_tuning_query("hackrf://", 101_000_000, 2_000_000, None);

        assert_eq!(
            uri,
            "hackrf://?freq=101000000&rate=2000000&gain=72&amp=true"
        );
        assert_eq!(effective_gain, Some(72.0));
    }

    #[test]
    fn hackrf_explicit_amp_is_preserved() {
        let (uri, effective_gain) =
            ensure_tuning_query("hackrf://?amp=false", 101_000_000, 2_000_000, None);

        assert_eq!(
            uri,
            "hackrf://?amp=false&freq=101000000&rate=2000000&gain=72"
        );
        assert_eq!(effective_gain, Some(72.0));
    }
}
