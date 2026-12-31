//! dabradio — DAB/DAB+ digital radio decoder.
//!
//! This crate receives raw I/Q samples (via [`desperado`]) from an SDR device or
//! file and decodes a DAB Mode I ensemble, extracting services, labels,
//! programme-associated data (Dynamic Label, MOT slide-show images), and
//! DAB+ HE-AAC audio.
//!
//! # Architecture
//!
//! The processing pipeline is split into the following stages:
//!
//! ```text
//! IQ stream ─► OFDM sync & FFT ─► DQPSK decode ─┬─► FIC ─► ensemble metadata
//!                                               └─► MSC ─► subchannel frames
//!                                                              │
//!                                                     FEC (Viterbi + RS)
//!                                                              │
//!                                                     AAC decode ─► audio
//!                                                              │
//!                                                     PAD ─► DLS / MOT
//! ```
//!
//! # Modules
//!
//! | Module | Purpose |
//! |---|---|
//! | `ofdm` | Frame synchronisation, FFT, DQPSK differential decoding |
//! | `fic` | Fast Information Channel — ensemble & service metadata |
//! | `msc` | Main Service Channel — subchannel extraction |
//! | `fec` | Forward Error Correction (EEP depuncturing, Viterbi, energy dispersal) |
//! | `audio` | DAB+ super-frame assembly, Reed-Solomon, AAC decoding |
//! | `pad` | Programme Associated Data (Dynamic Label Segment, MOT slide-show) |
//! | `constants` | DAB Mode I parameters and Band III channel table |
//! | `charsets` | EBU Latin → UTF-8 conversion for service labels |
//!

use dabradio::{DabReceiver, Ensemble, constants, fic};

use clap::Parser;
use crossbeam_channel as channel;
use crossterm::event::{
    self, DisableMouseCapture, EnableMouseCapture, Event, KeyCode, KeyEventKind, MouseButton,
    MouseEventKind,
};
use crossterm::execute;
use crossterm::terminal::{disable_raw_mode, enable_raw_mode};
use desperado::DeviceConfig;
use desperado::Gain;
use desperado::IqAsyncSource;
use desperado::sdr::{gain_steps_for_source, is_device_uri};
use desperado::waterfall::{self, Waterfall, WaterfallView};
use desperado::wav::{WavFormat, WavWriter};
use desperado::{IqFormat, IqSource};
use futures::StreamExt;
use num_complex::Complex;
use ratatui::{
    Terminal, TerminalOptions, Viewport,
    backend::CrosstermBackend,
    layout::{Constraint, Direction, Layout, Rect},
    style::{Color, Modifier, Style},
    text::{Line, Span},
    widgets::{Block, Borders, Paragraph},
};
use std::collections::hash_map::DefaultHasher;
use std::hash::{Hash, Hasher};
use std::io::{IsTerminal, Write};
use std::path::Path;
use std::str::FromStr;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};
use tinyaudio::prelude::*;
use tracing::Level;
use tracing::{debug, error, info, warn};
use tracing_subscriber::prelude::*;

/// Unified IQ chunk iterator that works with both sync and async sources.
///
/// For file/stdin sources, uses synchronous `IqSource` (simple, no threading).
/// For live SDR sources, uses `IqAsyncSource` directly.
enum IqChunkSource {
    Sync(Box<IqSource>),
    Async {
        source: Box<IqAsyncSource>,
        chunk_size: usize,
        pending: Vec<Complex<f32>>,
    },
}

impl IqChunkSource {
    /// Get the next chunk of IQ samples.
    /// For sync sources, this blocks until data is available.
    /// For async sources, this awaits the background reader thread.
    async fn next_chunk(&mut self) -> Option<desperado::error::Result<Vec<Complex<f32>>>> {
        match self {
            IqChunkSource::Sync(source) => source.next(),
            IqChunkSource::Async {
                source,
                chunk_size,
                pending,
            } => {
                while pending.len() < *chunk_size {
                    match source.next().await {
                        Some(Ok(mut samples)) => pending.append(&mut samples),
                        Some(Err(e)) => return Some(Err(e)),
                        None => {
                            if pending.is_empty() {
                                return None;
                            }
                            return Some(Ok(std::mem::take(pending)));
                        }
                    }
                }

                let out: Vec<Complex<f32>> = pending.drain(..*chunk_size).collect();
                Some(Ok(out))
            }
        }
    }

    /// Stop and join live SDR workers. No-op for synchronous file sources.
    async fn stop(&mut self) -> desperado::error::Result<()> {
        match self {
            Self::Sync(_) => Ok(()),
            Self::Async { source, .. } => source.stop().await,
        }
    }

    /// Tune live SDR sources, the samples waiting dropped. No-op for
    /// file/stdin sources.
    fn tune(&mut self, center_freq: u32) -> desperado::error::Result<()> {
        match self {
            Self::Sync(_) => Ok(()),
            Self::Async {
                source, pending, ..
            } => {
                source.tune(center_freq)?;
                pending.clear();
                Ok(())
            }
        }
    }

    /// Adjust tuner gain on live SDR sources. No-op for file/stdin sources.
    fn set_gain(&self, gain: Gain) -> desperado::error::Result<()> {
        match self {
            IqChunkSource::Sync(_) => Ok(()),
            IqChunkSource::Async { source, .. } => source.set_gain(gain),
        }
    }
}

const AUDIO_RATE: usize = 48_000;
const AUDIO_QUEUE_SECONDS: usize = 4;
const AUDIO_QUEUE_MAX: usize = AUDIO_RATE * 2 * AUDIO_QUEUE_SECONDS; // stereo buffer in samples

/// Playback state shared by service selection and the PCM producer.
struct AudioControl {
    switch_pending: Arc<AtomicBool>,
    primed: Arc<AtomicBool>,
    rx: channel::Receiver<f32>,
}

impl AudioControl {
    fn flush_for_switch(&self) {
        self.primed.store(false, Ordering::Relaxed);
        while self.rx.try_recv().is_ok() {}
        self.primed.store(false, Ordering::Relaxed);
    }
}

/// Keep playback lossless, but interrupt a full/stalled queue on quit/switch.
fn enqueue_audio(
    tx: &channel::Sender<f32>,
    pcm: &[f32],
    running: &AtomicBool,
    switch_pending: &AtomicBool,
) {
    for &sample in pcm {
        loop {
            if !running.load(Ordering::Relaxed) || switch_pending.load(Ordering::Relaxed) {
                return;
            }
            match tx.send_timeout(sample, Duration::from_millis(20)) {
                Ok(()) => break,
                Err(channel::SendTimeoutError::Timeout(_)) => continue,
                Err(channel::SendTimeoutError::Disconnected(_)) => return,
            }
        }
    }
}

#[derive(Default, Clone)]
struct TuiState {
    // Header
    ensemble_name: String,
    channel: String,
    center_freq_hz: u32,
    // Signal
    input_rate_hz: u32,
    output_rate_hz: u32,
    iq_level_dbfs: f32,
    // Services panel
    services: Vec<(String, Option<u16>)>, // (label, bitrate_kbps)
    selected_service_idx: usize,
    // Decode info
    service_switch_request: Option<String>, // written by TUI, consumed by main loop
    service_switch_pending: Arc<AtomicBool>, // interrupts blocked PCM enqueue
    service: String,
    dls: String,
    mot_count: usize,
    mot_info: String,
    mot_filename: Option<String>, // content name for the current preview image
    mot_preview_path: Option<String>,
    clear_mot_image: bool, // request Kitty image erase on next TUI tick
    save_message: String,  // transient feedback after (S) save
    audio_q_fill: usize,
    status: String,
    // Gain
    gain: Option<f64>,                // current gain in dB; None = auto/unknown
    gain_change_request: Option<f64>, // written by TUI thread, consumed by main loop
    channel_request: Option<(&'static str, u32)>, // likewise: another channel
}

impl TuiState {
    fn take_render_snapshot(&mut self) -> Self {
        let snapshot = self.clone();
        // Acknowledge only the clear request captured in this snapshot. A new
        // service switch during terminal I/O must remain pending for next time.
        self.clear_mot_image = false;
        snapshot
    }

    fn request_channel(&mut self, (name, hz): (&'static str, u32)) {
        if hz != self.center_freq_hz {
            self.channel_request = Some((name, hz));
            // Playback does not hold the main loop.
            self.service_switch_pending.store(true, Ordering::Relaxed);
        }
    }

    /// On another channel: nothing known yet of its ensemble.
    fn show_channel(&mut self, (name, hz): (&str, u32)) {
        self.service_switch_pending.store(false, Ordering::Relaxed);
        *self = Self {
            channel: name.to_string(),
            center_freq_hz: hz,
            input_rate_hz: self.input_rate_hz,
            output_rate_hz: self.output_rate_hz,
            iq_level_dbfs: self.iq_level_dbfs,
            gain: self.gain,
            gain_change_request: self.gain_change_request,
            service_switch_pending: Arc::clone(&self.service_switch_pending),
            status: "tuning".to_string(),
            clear_mot_image: true,
            ..Self::default()
        };
    }

    /// The service at a row of the list; below the last one, nothing.
    fn click_service(&mut self, row: usize) {
        if let Some((label, _)) = self.services.get(row).cloned() {
            self.selected_service_idx = row;
            self.request_service(label);
        }
    }

    fn request_service(&mut self, label: String) {
        // Enter on the active station is a no-op, not an audio interruption.
        if label.trim().eq_ignore_ascii_case(self.service.trim()) {
            return;
        }
        self.service_switch_request = Some(label);
        self.service_switch_pending.store(true, Ordering::Relaxed);
    }
}

fn should_pause_for_tui_selection(
    tui_enabled: bool,
    is_file_source: bool,
    has_cli_service: bool,
    msc_initialized: bool,
    frame_count: usize,
    has_selectable_service: bool,
) -> bool {
    tui_enabled
        && is_file_source
        && !has_cli_service
        && !msc_initialized
        && frame_count >= 50
        && has_selectable_service
}

struct TuiGuard {
    running: Arc<AtomicBool>,
    handle: Option<thread::JoinHandle<()>>,
}

impl Drop for TuiGuard {
    fn drop(&mut self) {
        self.running.store(false, Ordering::Relaxed);
        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
    }
}

fn spawn_dab_tui(
    state: Arc<Mutex<TuiState>>,
    waterfall: Arc<Mutex<Waterfall>>,
    running: Arc<AtomicBool>,
    keyboard_available: bool,
    inline_image_support: bool,
    can_adjust_gain: bool,
    gain_steps: Vec<f64>,
) -> thread::JoinHandle<()> {
    thread::spawn(move || {
        let _ = enable_raw_mode();
        let backend = CrosstermBackend::new(std::io::stdout());
        let mut terminal = match Terminal::with_options(
            backend,
            TerminalOptions {
                // Less in a small terminal.
                viewport: Viewport::Inline(20 + waterfall::ROWS),
            },
        ) {
            Ok(t) => t,
            Err(_) => {
                let _ = disable_raw_mode();
                error!("failed to initialize TUI terminal backend");
                return;
            }
        };

        let mut save_message_until: Option<Instant> = None;
        let mut last_image: Option<(String, Rect, usize)> = None;
        if keyboard_available {
            let _ = execute!(std::io::stdout(), EnableMouseCapture);
        }
        let mut view = WaterfallView::new(&std::io::stdout());
        // The rows of the services on the screen, for clicks.
        let mut services_area = Rect::default();

        while running.load(Ordering::Relaxed) {
            // Auto-clear feedback (also the main loop's) after a few seconds
            if save_message_until.is_none()
                && state.lock().is_ok_and(|s| !s.save_message.is_empty())
            {
                save_message_until = Some(Instant::now() + Duration::from_secs(4));
            }
            if let Some(until) = save_message_until
                && Instant::now() >= until
            {
                save_message_until = None;
                if let Ok(mut s) = state.lock() {
                    s.save_message.clear();
                }
            }

            // Never hold decoder/control state across slow terminal/image I/O.
            let snapshot = state.lock().ok().map(|mut s| s.take_render_snapshot());
            if let Some(s) = snapshot {
                if inline_image_support && s.clear_mot_image {
                    // Clear before drawing: the snapshot may already contain
                    // the new station's first image. Invalidate its cache too.
                    // All images go, the waterfall's too.
                    let _ = view.clear(&mut std::io::stdout());
                    let _ = std::io::stdout().write_all(b"\x1b_Ga=d\x1b\\");
                    let _ = std::io::stdout().flush();
                    last_image = None;
                }
                let mut image_to_draw = None;
                let _ = terminal.draw(|f| {
                    let area = f.area();

                    // The waterfall has what the rest leaves.
                    let band_rows = area.height.saturating_sub(20).min(waterfall::ROWS);
                    // Outer vertical split: header (1) / waterfall / body / footer (1)
                    let rows = Layout::default()
                        .direction(Direction::Vertical)
                        .constraints([
                            Constraint::Length(1),
                            Constraint::Length(band_rows),
                            Constraint::Min(0),
                            Constraint::Length(1),
                        ])
                        .split(area);
                    let header_area = rows[0];
                    let band_area = rows[1];
                    let body_area = rows[2];
                    let footer_area = rows[3];

                    // ── Header ──
                    let ensemble_display = if s.ensemble_name.is_empty() {
                        "Scanning…".to_string()
                    } else {
                        s.ensemble_name.clone()
                    };
                    let freq_str = format!("{:.3} MHz", s.center_freq_hz as f64 / 1_000_000.0);
                    let (status_color, status_dot) = if s.status.contains("decoding") {
                        (Color::Green, "●")
                    } else if s.status.contains("sync") || s.status.contains("FIC") {
                        (Color::Yellow, "●")
                    } else {
                        (Color::DarkGray, "○")
                    };
                    let header = Paragraph::new(Line::from(vec![
                        Span::raw("  "),
                        Span::styled(
                            ensemble_display,
                            Style::default()
                                .fg(Color::Blue)
                                .add_modifier(Modifier::BOLD),
                        ),
                        Span::styled("  ·  ", Style::default().add_modifier(Modifier::DIM)),
                        Span::styled(s.channel.clone(), Style::default().fg(Color::Blue)),
                        Span::styled("  ·  ", Style::default().add_modifier(Modifier::DIM)),
                        Span::styled(freq_str, Style::default().fg(Color::Blue)),
                        Span::raw("   "),
                        Span::styled(status_dot, Style::default().fg(status_color)),
                        Span::styled(
                            format!("  {}", s.status),
                            Style::default().add_modifier(Modifier::DIM),
                        ),
                    ]));
                    f.render_widget(header, header_area);

                    // ── Footer ──
                    let controls = if keyboard_available {
                        if can_adjust_gain {
                            "  (↑↓) navigate   (↵) select   (+/-) gain   (S) save image   (q/Esc) quit"
                        } else {
                            "  (↑↓) navigate   (↵) select   (S) save image   (q/Esc) quit"
                        }
                    } else {
                        "  Ctrl-C to quit  (stdin piped)"
                    };
                    let footer = Paragraph::new(Line::from(Span::styled(
                        controls,
                        Style::default().add_modifier(Modifier::DIM),
                    )));
                    f.render_widget(footer, footer_area);

                    // Body: services panel (28%) | info+MOT panel (72%)
                    let cols = Layout::default()
                        .direction(Direction::Horizontal)
                        .constraints([Constraint::Percentage(28), Constraint::Percentage(72)])
                        .split(body_area);
                    let left = cols[0];
                    let right = cols[1];

                    // ── Services panel ──
                    let svc_inner = left.width.saturating_sub(4) as usize;
                    let svc_title = format!(" Services ({}) ", s.services.len());
                    let services_lines: Vec<Line> = if s.services.is_empty() {
                        vec![Line::from("  Scanning…")]
                    } else {
                        s.services
                            .iter()
                            .enumerate()
                            .map(|(i, (label, bitrate))| {
                                let is_active = !s.service.is_empty()
                                    && label.trim().eq_ignore_ascii_case(s.service.trim());
                                let is_cursor = i == s.selected_service_idx;
                                let prefix = if is_active || is_cursor { "► " } else { "  " };
                                let br_str =
                                    bitrate.map(|br| format!(" {}k", br)).unwrap_or_default();
                                let max_label = svc_inner.saturating_sub(2 + br_str.len());
                                let text =
                                    format!("{}{}{}", prefix, one_line(label, max_label), br_str);
                                if is_active {
                                    Line::from(Span::styled(
                                        text,
                                        Style::default()
                                            .fg(Color::Cyan)
                                            .add_modifier(Modifier::BOLD),
                                    ))
                                } else if is_cursor {
                                    Line::from(Span::styled(
                                        text,
                                        Style::default().add_modifier(Modifier::BOLD),
                                    ))
                                } else {
                                    Line::from(text)
                                }
                            })
                            .collect()
                    };
                    let services_panel = Paragraph::new(services_lines)
                        .block(Block::default().title(svc_title).borders(Borders::ALL));
                    f.render_widget(services_panel, left);
                    services_area = Block::default().borders(Borders::ALL).inner(left);

                    // ── Info + MOT panel ──
                    let right_inner = right.width.saturating_sub(4) as usize;
                    let gain_str = match s.gain {
                        None => "auto".to_string(),
                        Some(db) => format!("{:.1} dB", db),
                    };
                    let iq_color = if s.iq_level_dbfs > -10.0 {
                        Style::default().fg(Color::Red)
                    } else if s.iq_level_dbfs > -30.0 {
                        Style::default().fg(Color::Green)
                    } else {
                        Style::default().fg(Color::Yellow)
                    };
                    let right_lines = vec![
                        Line::from(vec![
                            Span::raw(format!(
                                " IQ: {}  ",
                                level_bar(s.iq_level_dbfs, -60.0, 0.0, 14),
                            )),
                            Span::styled(format!("{:.1} dBFS", s.iq_level_dbfs), iq_color),
                            Span::raw(format!(
                                "   Audio buffer: {} {}",
                                level_bar(s.audio_q_fill as f32, 0.0, AUDIO_QUEUE_MAX as f32, 14),
                                s.audio_q_fill,
                            )),
                        ]),
                        Line::from(format!(
                            " In: {:.3} MHz  →  {} Hz   Gain: {}",
                            s.input_rate_hz as f64 / 1_000_000.0,
                            s.output_rate_hz,
                            gain_str,
                        )),
                        Line::from(""),
                        Line::from(format!(
                            " DLS: {}",
                            one_line(&s.dls, right_inner.saturating_sub(6))
                        )),
                        Line::from(format!(
                            " MOT: {}  ·  {}",
                            s.mot_count,
                            one_line(&s.mot_info, right_inner.saturating_sub(12))
                        )),
                        if s.save_message.is_empty() {
                            Line::from("")
                        } else {
                            Line::from(Span::styled(
                                format!(" {}", s.save_message),
                                Style::default().fg(Color::Green),
                            ))
                        },
                    ];
                    let right_panel = Paragraph::new(right_lines)
                        .block(Block::default().title(" DAB+ ").borders(Borders::ALL));
                    f.render_widget(right_panel, right);

                    if inline_image_support && let Some(path) = &s.mot_preview_path {
                        image_to_draw = Some((path.clone(), right, s.mot_count));
                    }

                    if let Ok(waterfall) = waterfall.lock() {
                        let channel_hz = f64::from(s.center_freq_hz);
                        view.render(f, band_area, &waterfall, channel_hz, &s.channel);
                    }
                });
                let _ = view.flush(&mut std::io::stdout());
                // Decode/transmit MOT only when its content or layout changes.
                if image_to_draw != last_image {
                    if let Some((path, area, _)) = &image_to_draw {
                        draw_tui_image(path, *area);
                    }
                    last_image = image_to_draw;
                }
            }

            // Drain keys rather than postponing Enter/q one tick per key.
            while keyboard_available && event::poll(Duration::ZERO).unwrap_or(false) {
                match event::read() {
                    Ok(Event::Mouse(mouse))
                        if mouse.kind == MouseEventKind::Down(MouseButton::Left) =>
                    {
                        if services_area.contains((mouse.column, mouse.row).into()) {
                            if let Ok(mut s) = state.lock() {
                                s.click_service(usize::from(mouse.row - services_area.y));
                            }
                        } else if let Some(hz) = view.frequency_at(mouse.column, mouse.row)
                            && let Ok(mut s) = state.lock()
                        {
                            let (name, hz, _) = constants::nearest_channel(hz as u32);
                            s.request_channel((name, hz));
                        }
                    }
                    Ok(Event::Resize(_, _)) => {
                        // Clear Kitty graphics layer images before resize;
                        // they persist at old absolute coordinates otherwise,
                        // creating a "patchwork" of ghost images.
                        let _ = view.clear(&mut std::io::stdout());
                        if inline_image_support {
                            let _ = std::io::stdout().write_all(b"\x1b_Ga=d\x1b\\");
                            let _ = std::io::stdout().flush();
                        }
                        let _ = terminal.autoresize();
                        let _ = terminal.clear();
                        last_image = None;
                    }
                    Ok(Event::Key(key)) if key.kind == KeyEventKind::Press => match key.code {
                        KeyCode::Esc | KeyCode::Char('q') => {
                            running.store(false, Ordering::Relaxed);
                            break;
                        }
                        KeyCode::Up => {
                            if let Ok(mut s) = state.lock() {
                                s.selected_service_idx = s.selected_service_idx.saturating_sub(1);
                            }
                        }
                        KeyCode::Down => {
                            if let Ok(mut s) = state.lock() {
                                let max = s.services.len().saturating_sub(1);
                                s.selected_service_idx = (s.selected_service_idx + 1).min(max);
                            }
                        }
                        KeyCode::Enter => {
                            if let Ok(mut s) = state.lock()
                                && let Some((label, _)) =
                                    s.services.get(s.selected_service_idx).cloned()
                            {
                                s.request_service(label);
                            }
                        }
                        KeyCode::Char('s') | KeyCode::Char('S') => {
                            if let Ok(mut s) = state.lock() {
                                if let Some(ref src) = s.mot_preview_path.clone() {
                                    let ext = if src.ends_with(".png") { "png" } else { "jpg" };
                                    let dest = s
                                        .mot_filename
                                        .clone()
                                        .unwrap_or_else(|| format!("mot_{}.{}", s.mot_count, ext));
                                    s.save_message = match std::fs::copy(src, &dest) {
                                        Ok(_) => format!("Saved: {}", dest),
                                        Err(e) => format!("Save failed: {}", e),
                                    };
                                } else {
                                    s.save_message = "No image available".to_string();
                                }
                                save_message_until = Some(Instant::now() + Duration::from_secs(4));
                            }
                        }
                        KeyCode::Char('+') if can_adjust_gain => {
                            if let Ok(mut s) = state.lock() {
                                let new_db = next_gain_up(s.gain.unwrap_or(30.0), &gain_steps);
                                s.gain = Some(new_db);
                                s.gain_change_request = Some(new_db);
                            }
                        }
                        KeyCode::Char('-') if can_adjust_gain => {
                            if let Ok(mut s) = state.lock() {
                                let new_db = next_gain_down(s.gain.unwrap_or(30.0), &gain_steps);
                                s.gain = Some(new_db);
                                s.gain_change_request = Some(new_db);
                            }
                        }
                        _ => {}
                    },
                    _ => {}
                }
            }

            thread::sleep(Duration::from_millis(50));
        }

        if keyboard_available {
            let _ = execute!(std::io::stdout(), DisableMouseCapture);
        }
        let _ = view.clear(&mut std::io::stdout());
        let _ = terminal.clear();
        let _ = terminal.show_cursor();
        let _ = disable_raw_mode();

        // Clear Kitty graphics protocol images before exiting
        if inline_image_support {
            let _ = std::io::stdout().write_all(b"\x1b_Ga=d\x1b\\");
            let _ = std::io::stdout().flush();
        }
    })
}

fn draw_tui_image(path: &str, area: Rect) {
    // Layout inside right panel (with border):
    //   row 0: top border
    //   row 1: IQ bar
    //   row 2: rates + gain
    //   row 3: blank
    //   row 4: DLS
    //   row 5: blank
    //   row 6: MOT info
    //   row 7+: image area
    //   row last: bottom border
    let image_y_offset = 7u16;
    let overhead = image_y_offset + 1; // +1 for bottom border
    let cfg = viuer::Config {
        absolute_offset: true,
        x: area.x.saturating_add(1),
        y: area.y.saturating_add(image_y_offset) as i16,
        restore_cursor: false,
        width: None, // let viuer calculate width to preserve aspect ratio
        height: Some(area.height.saturating_sub(overhead) as u32),
        transparent: true,
        premultiplied_alpha: false,
        truecolor: true,
        use_kitty: true,
        use_iterm: false,
        ..Default::default()
    };
    let _ = viuer::print_from_file(path, &cfg);
}

fn level_bar(value: f32, min_val: f32, max_val: f32, width: usize) -> String {
    let clamped = value.clamp(min_val, max_val);
    let filled = ((clamped - min_val) / (max_val - min_val) * width as f32) as usize;
    let filled = filled.min(width);
    format!("{}{}", "█".repeat(filled), "░".repeat(width - filled))
}

fn one_line(input: &str, max_len: usize) -> String {
    let mut s = input.replace(['\n', '\r', '\t'], " ");
    if s.len() > max_len {
        s.truncate(max_len.saturating_sub(3));
        s.push_str("...");
    }
    s
}

#[derive(Parser)]
#[command(name = "dabradio", about = "DAB/DAB+ digital radio decoder")]
struct Cli {
    /// Source: file path or SDR URI (rtlsdr://, soapy://, airspy://)
    source: Option<String>,

    /// DAB channel (e.g. "12A", "12C")
    #[arg(short = 'c', long)]
    channel: Option<String>,

    /// Center frequency in Hz (alternative to --channel)
    #[arg(short = 'f', long)]
    freq: Option<u32>,

    /// IQ format for file sources: cu8, cs8, cs16, cf32 (auto-detected from GQRX
    /// and rtl_sdr file names; defaults to cu8)
    #[arg(long)]
    format: Option<String>,

    /// Input sample rate in samples/s (needed for non-2.048MS/s file/stdin sources)
    #[arg(long)]
    sample_rate: Option<u32>,

    /// RF center frequency of the captured signal, in Hz (auto-detected from
    /// GQRX and rtl_sdr file names; defaults to the selected multiplex, i.e. no downconversion
    /// shift). For live SDR, sets the device tune center when the URI does not
    /// specify one — meaningful for wideband/high-rate sources such as HACKRF
    /// (to dodge a DC spike), not useful for RTL-SDR where bandwidth == sample
    /// rate.
    #[arg(long)]
    center_freq: Option<u32>,

    /// List services and exit (no audio)
    #[arg(long)]
    list: bool,

    /// List all standard DAB Band III channels and exit
    #[arg(long)]
    list_channels: bool,

    /// Output as JSON
    #[arg(long)]
    json: bool,

    /// Maximum number of frames to process (0 = unlimited)
    #[arg(long, default_value = "0")]
    max_frames: usize,

    /// Service to decode (label or hex SId like "0xF201")
    #[arg(long)]
    service: Option<String>,

    /// Output file for decoded MSC logical frames (DAB+ or legacy DAB)
    #[arg(short, long)]
    output: Option<String>,

    /// Output decoded PCM audio to WAV file
    #[arg(long)]
    wav: Option<String>,

    /// Disable audio output
    #[arg(long)]
    no_audio: bool,

    /// Save MOT slideshow images to directory (e.g. --slideshow ./images)
    #[arg(long)]
    slideshow: Option<String>,

    /// MOT inline image width in terminal cells (0 = auto)
    #[arg(long, default_value = "40")]
    mot_width: u32,

    /// MOT inline image height in terminal cells (0 = auto)
    #[arg(long, default_value = "0")]
    mot_height: u32,

    /// Show inline TUI dashboard (non-fullscreen)
    #[arg(long, default_value_t = false)]
    tui: bool,

    /// Enable debug logs for audio pipeline queue/underrun tracking
    #[arg(long, default_value_t = false)]
    debug_audio: bool,
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let cli = Cli::parse();

    let source_is_stdin = cli.source.as_deref() == Some("-");
    let tui_enabled = cli.tui && !source_is_stdin;

    let app_level = if tui_enabled {
        Level::WARN
    } else {
        Level::INFO
    };
    let mut log_filter = tracing_subscriber::filter::Targets::new()
        .with_target("dabradio", app_level)
        .with_target("desperado", app_level)
        .with_target("rtl_sdr_rs", Level::WARN)
        .with_default(Level::WARN);
    if cli.debug_audio {
        log_filter = log_filter
            .with_target("dabradio::audio", Level::DEBUG)
            .with_target("dabradio::audio_pipeline", Level::DEBUG);
    }
    tracing_subscriber::registry()
        .with(log_filter)
        // The standard output is for the listings, JSON included
        .with(tracing_subscriber::fmt::layer().with_writer(std::io::stderr))
        .init();

    if cli.list_channels {
        print_channels(cli.json);
        return Ok(());
    }

    if cli.channel.is_some() && cli.freq.is_some() {
        warn!("Both --channel and --freq were provided; using --channel");
    }

    let source = cli
        .source
        .as_ref()
        .ok_or("Source path or SDR URI is required unless --list-channels is used")?;

    if cli.tui && source_is_stdin {
        warn!("Ignoring --tui because input is piped stdin ('-')");
    }

    if cfg!(debug_assertions) && is_device_uri(source) && !cli.no_audio {
        warn!(
            "Debug build is not real-time for live SDR; use --release for valid audio underrun/hiccup checks"
        );
    }

    // Resolve center frequency
    let center_freq = if let Some(channel) = &cli.channel {
        constants::channel_frequency(channel)
            .ok_or_else(|| format!("Unknown DAB channel: {}", channel))?
    } else if let Some(freq) = cli.freq {
        freq
    } else {
        return Err("Either --channel or --freq must be specified".into());
    };

    if cli.channel.is_none() {
        if constants::is_band_iii_frequency(center_freq) {
            let (nearest_name, nearest_hz, delta_hz) = constants::nearest_channel(center_freq);
            if delta_hz > 0 {
                warn!(
                    "Frequency {} Hz is in Band III but not on a standard DAB channel center; nearest is {} ({} Hz, delta {} Hz)",
                    center_freq, nearest_name, nearest_hz, delta_hz,
                );
            }
        } else {
            let (nearest_name, nearest_hz, delta_hz) = constants::nearest_channel(center_freq);
            warn!(
                "Frequency {} Hz is outside DAB Band III ({}..={} Hz); nearest channel is {} ({} Hz, delta {} Hz)",
                center_freq,
                constants::BAND_III_MIN_HZ,
                constants::BAND_III_MAX_HZ,
                nearest_name,
                nearest_hz,
                delta_hz,
            );
        }
    }

    // Open IQ source (file or live SDR URI).
    //
    // Parameter resolution for file/stdin sources, with precedence:
    //   explicit CLI flag  >  capture filename auto-detect  >  existing default
    // For live SDR, filename detection is skipped (the source is a device URI).
    //
    // - stdin/file: use --sample-rate / --format when provided
    // - airspy://: 4.096 MS/s IQ (matching welle.io's approach).
    //   4096000 is not in firmware's supported list [6M, 3M], so the kHz fallback
    //   sends 4096000*2/1000 = 8192 kHz to firmware. ADC runs at 8.192 MHz real,
    //   IqConverter decimates 2:1 → 4.096M complex IQ.
    //   DabResampler::Half then does 2:1 pair-averaging → 2.048M (DAB native rate).
    //   This avoids fractional resampling, giving clean OFDM sync.
    // - others default: 2.048 MS/s
    let is_device = is_device_uri(source);
    let file_meta = if !is_device {
        capture_file_metadata(source)
    } else {
        None
    };

    // Resolve the actual RF center of the captured signal:
    //   explicit --center-freq  >  capture filename  >  selected multiplex (no shift)
    // The default (== multiplex frequency) yields a zero downconversion shift,
    // preserving behavior for narrowband captures centred on the channel. For
    // live SDR the device is tuned to this resolved center; a non-default value
    // (e.g. an off-channel HACKRF tune to dodge a DC spike) is compensated by
    // the rotator below. (Meaningful for wideband/high-rate sources; not useful
    // for RTL-SDR where bandwidth == sample rate.)
    let mut input_center = if let Some(hz) = cli.center_freq {
        hz
    } else if let Some(meta) = file_meta {
        meta.center_freq_hz
    } else {
        center_freq
    };
    let shift_hz: i32 = center_freq as i32 - input_center as i32;

    let iq_format = if let Some(fmt) = &cli.format {
        fmt.parse::<IqFormat>()
            .map_err(|err| format!("Unknown IQ format: {err}"))?
    } else if let Some(meta) = file_meta {
        meta.format
    } else {
        IqFormat::Cu8
    };

    let default_input_rate = if source.starts_with("airspy://") {
        4_096_000
    } else {
        constants::SAMPLE_RATE
    };
    let input_rate = if let Some(r) = cli.sample_rate {
        r
    } else if let Some(meta) = file_meta {
        meta.sample_rate_hz
    } else {
        default_input_rate
    };

    if let Some(meta) = file_meta {
        info!(
            center_freq_hz = meta.center_freq_hz,
            sample_rate_hz = meta.sample_rate_hz,
            format = %meta.format,
            "Auto-detected capture parameters from file name"
        );
    }
    info!(
        "Opening {} (multiplex={} Hz, input_center={} Hz, shift={} Hz, rate={} Hz, format={})",
        source, center_freq, input_center, shift_hz, input_rate, iq_format
    );

    let is_rtlsdr_uri = source.starts_with("rtlsdr://");
    let source_uri = source.to_string();

    let chunk_size = constants::T_F; // One frame's worth of samples
    let (mut source, is_file_source, input_sample_rate, effective_gain) =
        open_iq_source(source, input_center, input_rate, chunk_size, iq_format).await?;
    // Keep ownership outside the receiver future so errors also join SDR workers.
    let run_result = async {
    // Round startup discard to the nearest whole T_F so the OFDM processor
    // always receives its first chunk on a frame boundary. A non-multiple of
    // T_F causes a partial first chunk that forces the null-symbol detector
    // to search at an off-boundary position, which can degrade initial sync.
    let mut startup_discard_samples = if is_rtlsdr_uri {
        let t_f = constants::T_F;
        let raw = input_sample_rate as usize;
        raw.div_ceil(t_f) * t_f // round up to next whole T_F
    } else {
        0usize
    };

    // The channel's chain (DC removal and shift off-centre, resampling to
    // 2.048 MS/s, OFDM, FIC, MSC, audio decoders).
    let mut dab = DabReceiver::new(input_sample_rate, input_center as f64, center_freq as f64)
        .map_err(std::io::Error::other)?;
    if input_sample_rate != constants::SAMPLE_RATE {
        info!(
            input_rate = input_sample_rate,
            output_rate = constants::SAMPLE_RATE,
            "Enabling DAB-optimized I/Q resampler"
        );
    }
    if shift_hz != 0 {
        info!(shift_hz, "Applying input frequency shift");
    }
    dab.keep_logical_frames = cli.output.is_some();
    let mut msc_output: Vec<Vec<u8>> = Vec::new();
    let mut decoding_service = cli.service.is_some();
    let selected_service_sid = cli.service.as_deref().and_then(parse_service_id_arg);
    match (&cli.service, selected_service_sid) {
        (_, Some(sid)) => dab.select_service(Some(sid)),
        (Some(label), None) => dab.select_service_label(label),
        _ => {}
    }
    let mut announced_service_label = false;
    let mut announced_playing: Option<u32> = None;
    let mut mot_image_count = 0usize;
    let mut last_mot_hash: Option<u64> = None;
    let keyboard_available = std::io::stdin().is_terminal();
    let inline_image_support = terminal_supports_inline_images();
    let term_image_support = inline_image_support && !tui_enabled;

    let app_running = Arc::new(AtomicBool::new(true));
    let service_switch_pending = Arc::new(AtomicBool::new(false));
    let tui_state = Arc::new(Mutex::new(TuiState {
        channel: cli
            .channel
            .clone()
            .unwrap_or_else(|| "(custom)".to_string()),
        center_freq_hz: center_freq,
        input_rate_hz: input_sample_rate,
        output_rate_hz: constants::SAMPLE_RATE,
        iq_level_dbfs: -60.0,
        gain: effective_gain,
        service_switch_pending: Arc::clone(&service_switch_pending),
        status: "starting".to_string(),
        ..Default::default()
    }));
    let waterfall = Arc::new(Mutex::new(Waterfall::new()));
    let _tui_guard = if tui_enabled {
        let gain_steps = gain_steps_for_source(&source_uri);
        Some(TuiGuard {
            running: app_running.clone(),
            handle: Some(spawn_dab_tui(
                tui_state.clone(),
                waterfall.clone(),
                app_running.clone(),
                keyboard_available,
                inline_image_support,
                !is_file_source,
                gain_steps,
            )),
        })
    } else {
        None
    };

    let sig_running = app_running.clone();
    tokio::spawn(async move {
        // First Ctrl-C: graceful shutdown
        if tokio::signal::ctrl_c().await.is_ok() {
            sig_running.store(false, Ordering::Relaxed);
        }
        // Second Ctrl-C: force exit (audio device drop can hang on stuck ALSA)
        if tokio::signal::ctrl_c().await.is_ok() {
            eprintln!("\nForce exit (second Ctrl-C)");
            restart_audio_server();
            std::process::exit(1);
        }
    });

    // Audio output setup (tinyaudio + crossbeam channel)
    // Queue is 4 seconds deep — enough to absorb decode bursts.
    // Prebuffer is small (0.25 s for live, 1 s for file) so audio starts quickly.
    // PCM enqueue is blocking for both paths: no samples are ever silently dropped.
    // The IQ bridge chain (sync_channel(15) + tokio mpsc(4) ≈ 1.2 s deep) absorbs
    // any stall while the audio queue drains to make room.
    let (tx, rx) = channel::bounded::<f32>(AUDIO_QUEUE_MAX);
    let audio_underruns = Arc::new(AtomicU64::new(0));
    let audio_primed = Arc::new(AtomicBool::new(false));
    let audio_control = AudioControl {
        switch_pending: service_switch_pending,
        primed: Arc::clone(&audio_primed),
        rx: rx.clone(),
    };
    let audio_measure_active = Arc::new(AtomicBool::new(true));
    // 1 s stereo for both sources. DAB+ decodes audio in superframe bursts (~46k samples
    // every 480 ms); the prebuffer must hold at least 2 bursts so the audio callback
    // doesn't underrun between them. The bounded IQ queue keeps the decoder at hardware
    // rate, so this fills in ~1 s of wall-clock time for live sources.
    let audio_prebuffer_samples = AUDIO_RATE * 2;
    let mut audio_last_dbg = Instant::now();
    let mut audio_last_underruns = 0u64;
    let mut first_pcm_logged = false;
    let mut audio_primed_logged = false;

    let _device = if !cli.no_audio {
        let config = OutputDeviceParameters {
            channels_count: 2, // DAB+ HE-AAC v2 typically outputs stereo
            sample_rate: AUDIO_RATE,
            channel_sample_count: 1024,
        };
        let make_callback = |rx: channel::Receiver<f32>,
                             audio_underruns_cb: Arc<AtomicU64>,
                             audio_primed_cb: Arc<AtomicBool>,
                             audio_measure_active_cb: Arc<AtomicBool>| {
            move |data: &mut [f32]| {
                if !audio_measure_active_cb.load(Ordering::Relaxed) {
                    data.fill(0.0);
                    return;
                }

                if !audio_primed_cb.load(Ordering::Relaxed) {
                    if rx.len() < audio_prebuffer_samples {
                        data.fill(0.0);
                        return;
                    }
                    audio_primed_cb.store(true, Ordering::Relaxed);
                }

                let mut all_empty = true;
                for sample in data.iter_mut() {
                    match rx.try_recv() {
                        Ok(v) => {
                            *sample = v;
                            all_empty = false;
                        }
                        Err(_) => {
                            *sample = 0.0;
                            audio_underruns_cb.fetch_add(1, Ordering::Relaxed);
                        }
                    }
                }
                // Full underrun: queue drained completely. Un-prime so we wait
                // for the buffer to refill before playing again, preventing
                // permanent stutter from a single missed superframe burst.
                if all_empty {
                    audio_primed_cb.store(false, Ordering::Relaxed);
                }
            }
        };
        match run_output_device(
            config,
            make_callback(
                rx.clone(),
                Arc::clone(&audio_underruns),
                Arc::clone(&audio_primed),
                Arc::clone(&audio_measure_active),
            ),
        ) {
            Ok(device) => Some(device),
            Err(e) => {
                error!("Failed to open audio output device: {}.", e);
                warn!("Attempting to restart audio server to recover sound card...");
                restart_audio_server();
                // Give the audio server time to reinitialize.
                thread::sleep(Duration::from_millis(500));
                // Retry once after recovery.
                match run_output_device(
                    config,
                    make_callback(
                        rx.clone(),
                        Arc::clone(&audio_underruns),
                        Arc::clone(&audio_primed),
                        Arc::clone(&audio_measure_active),
                    ),
                ) {
                    Ok(device) => {
                        info!("Audio device opened after server restart");
                        Some(device)
                    }
                    Err(e2) => {
                        error!(
                            "Still cannot open audio device after restart: {}. Continuing without audio.",
                            e2
                        );
                        None
                    }
                }
            }
        }
    } else {
        None
    };

    let mut wav_writer = if decoding_service || tui_enabled {
        if let Some(path) = &cli.wav {
            Some(WavWriter::create(
                path,
                AUDIO_RATE as u32,
                2,
                WavFormat::Pcm16,
            )?)
        } else {
            None
        }
    } else {
        None
    };

    // The service asked for is of the first channel only.
    let mut channel_changed = false;
    let mut main_loop_iter = 0usize;
    while app_running.load(Ordering::Relaxed) {
        let channel_request = tui_state
            .lock()
            .ok()
            .and_then(|mut s| s.channel_request.take());
        if let Some((name, hz)) = channel_request {
            // A device follows, a recording keeps its band.
            let center = if is_file_source {
                input_center
            } else {
                hz.saturating_add_signed(-shift_hz)
            };
            let tuned = DabReceiver::new(input_sample_rate, f64::from(center), f64::from(hz))
                .and_then(|receiver| {
                    source.tune(center).map_err(|e| e.to_string())?;
                    Ok(receiver)
                });
            match tuned {
                Ok(receiver) => {
                    dab = receiver;
                    dab.keep_logical_frames = cli.output.is_some();
                    input_center = center;
                    channel_changed = true;
                    decoding_service = false;
                    first_pcm_logged = false;
                    audio_primed_logged = false;
                    announced_service_label = true;
                    announced_playing = None;
                    if !is_file_source {
                        // Samples still in flight from the previous channel.
                        startup_discard_samples = 5 * constants::T_F;
                    }
                    audio_control.flush_for_switch();
                    if let Ok(mut s) = tui_state.lock() {
                        s.show_channel((name, hz));
                    }
                }
                Err(error) => {
                    if let Ok(mut s) = tui_state.lock() {
                        s.service_switch_pending.store(false, Ordering::Relaxed);
                        s.save_message = format!("{name}: {error}");
                    }
                }
            }
        }

        // For file playback, stop consuming the recording once the TUI has a
        // selectable service list. Without this pause the decoder races to EOF
        // before the user can press Enter, making the TUI appear to crash.
        // This control-flow decision must not use try_lock: the TUI redraw
        // thread can otherwise win the mutex on every fast file-input loop and
        // let the main thread race all the way to EOF.
        let has_selectable_service = tui_state
            .lock()
            .ok()
            .is_some_and(|s| !s.services.is_empty());
        // Let several FIG label cycles pass before pausing; stopping as soon
        // as the first labels arrive leaves an incomplete menu.
        if should_pause_for_tui_selection(
            tui_enabled,
            is_file_source,
            cli.service.is_some() && !channel_changed,
            dab.selected_service().is_some(),
            dab.frames() as usize,
            has_selectable_service,
        ) {
            if let Ok(mut s) = tui_state.lock() {
                s.status = "select a service".to_string();
            }
            let another_channel =
                || tui_state.lock().is_ok_and(|s| s.channel_request.is_some());
            while app_running.load(Ordering::Relaxed)
                && dab.selected_service().is_none()
                && !another_channel()
            {
                if let Some(sid) = apply_tui_service_switch(
                    dab.ensemble(),
                    dab.selected_service().is_some(),
                    &tui_state,
                    &audio_control,
                    &mut announced_service_label,
                ) {
                    dab.select_service(Some(sid));
                    decoding_service = true;
                    first_pcm_logged = false;
                    audio_primed_logged = false;
                    break;
                }
                tokio::time::sleep(Duration::from_millis(25)).await;
            }
            if !app_running.load(Ordering::Relaxed) {
                break;
            }
            if another_channel() {
                continue;
            }
        }

        // Use a timeout so we periodically re-check app_running even if the
        // SDR source blocks (device error, USB stall, etc.).
        let chunk_result = loop {
            match tokio::time::timeout(Duration::from_millis(500), source.next_chunk()).await {
                Ok(result) => break result,
                Err(_timeout) => {
                    if !app_running.load(Ordering::Relaxed) {
                        break None;
                    }
                    // Timeout — retry
                    continue;
                }
            }
        };
        let Some(chunk) = chunk_result else {
            info!("stream ended");
            break;
        };
        main_loop_iter += 1;
        if main_loop_iter <= 10 {
            debug!(
                iter = main_loop_iter,
                samples = chunk.as_ref().map(|c| c.len()).unwrap_or(0),
                "got chunk"
            );
        }
        let mut samples = chunk?;
        if startup_discard_samples > 0 {
            if samples.len() <= startup_discard_samples {
                startup_discard_samples -= samples.len();
                continue;
            }
            let keep_from = startup_discard_samples;
            startup_discard_samples = 0;
            samples = samples.split_off(keep_from);
        }
        if tui_enabled && let Ok(mut waterfall) = waterfall.lock() {
            waterfall.feed(&samples, input_sample_rate, f64::from(input_center));
        }
        let out = dab.process(&samples);

        // Input level (smoothed)
        if tui_enabled && !samples.is_empty()
            && let Ok(mut s) = tui_state.try_lock()
        {
            s.iq_level_dbfs = s.iq_level_dbfs * 0.7 + out.level_dbfs * 0.3;
        }

        if let Ok(mut s) = tui_state.try_lock() {
            if s.service.is_empty() {
                s.status = if dab.fibs() > 0 {
                    "sync + FIC OK".to_string()
                } else {
                    "OFDM sync only".to_string()
                };
            }
            if out.ensemble_changed {
                show_ensemble(&mut s, dab.ensemble());
            }
        }

        // Enough to list the services: complete, or (recordings) after
        // 50 frames even with labels missing. Live sources wait for the
        // labels.
        if cli.list {
            let frames = dab.frames();
            let info = dab.ensemble_info();
            if info.is_complete() || (is_file_source && frames >= 50 && info.has_services()) {
                print_services(info, cli.json);
                return Ok(());
            }
        }

        // The service's audio starts.
        if dab.playing_service() != announced_playing {
            announced_playing = dab.playing_service();
            if let Some(sid) = announced_playing
                && let Ok(mut s) = tui_state.try_lock()
            {
                let service = dab.ensemble().services.iter().find(|svc| svc.sid == sid);
                s.status = format!(
                    "decoding @ {} kbps",
                    service.and_then(|svc| svc.bitrate).unwrap_or(0)
                );
                if s.service.is_empty() {
                    s.service = service
                        .map(|svc| svc.label.clone())
                        .or_else(|| cli.service.clone())
                        .unwrap_or_default();
                }
            }
        }

        if dab.playing_service().is_some()
            && !announced_service_label
            && let Some(sid) = selected_service_sid
            && let Some(label) = dab
                .ensemble()
                .services
                .iter()
                .find(|svc| svc.sid == sid)
                .map(|svc| svc.label.clone())
            && !label.is_empty()
        {
            info!(label = %label, "Resolved service label");
            announced_service_label = true;
            if let Ok(mut s) = tui_state.try_lock() {
                if let Some(idx) = s
                    .services
                    .iter()
                    .position(|(l, _)| l.eq_ignore_ascii_case(&label))
                {
                    s.selected_service_idx = idx;
                }
                s.service = label;
            }
        }

        // Service switch request from TUI Enter key
        if tui_enabled
            && !dab.ensemble().services.is_empty()
            && let Some(sid) = apply_tui_service_switch(
                dab.ensemble(),
                dab.selected_service().is_some(),
                &tui_state,
                &audio_control,
                &mut announced_service_label,
            )
        {
            dab.select_service(Some(sid));
            decoding_service = true;
            first_pcm_logged = false;
            audio_primed_logged = false;
        }

        // Gain change request from TUI +/- keys
        if tui_enabled {
            let gain_req = tui_state
                .try_lock()
                .ok()
                .and_then(|mut s| s.gain_change_request.take());
            if let Some(db) = gain_req
                && let Err(e) = source.set_gain(Gain::Manual(db))
            {
                warn!(gain = db, error = %e, "Failed to set gain");
            }
        }

        if let Some(text) = &out.dls {
            info!(text = %text, "DLS");
            if let Ok(mut s) = tui_state.try_lock() {
                s.dls = text.clone();
            }
        }

        for slide in &out.slides {
            mot_image_count += 1;
            let ext = if slide.content_type.contains("png") {
                "png"
            } else {
                "jpg"
            };
            info!(
                bytes = slide.data.len(),
                content_type = %slide.content_type,
                content_name = ?slide.name,
                "MOT"
            );
            if let Ok(mut s) = tui_state.try_lock() {
                s.mot_count = mot_image_count;
                s.mot_info = slide
                    .name
                    .clone()
                    .unwrap_or_else(|| format!("{} bytes", slide.data.len()));
                s.mot_filename = Some({
                    let name = slide
                        .name
                        .clone()
                        .unwrap_or_else(|| format!("mot_{}", mot_image_count));
                    if name.contains('.') {
                        name
                    } else {
                        format!("{}.{}", name, ext)
                    }
                });
                if tui_enabled {
                    let mut path = std::env::temp_dir();
                    path.push(format!("dabradio_tui_mot_preview.{}", ext));
                    if std::fs::write(&path, &slide.data).is_ok() {
                        s.mot_preview_path = Some(path.to_string_lossy().to_string());
                    }
                }
            }
            // Save to slideshow directory if specified
            if let Some(ref dir) = cli.slideshow {
                let filename = format!("{}/slide_{:03}.{}", dir, mot_image_count, ext);
                if let Err(e) = std::fs::write(&filename, &slide.data) {
                    warn!("Failed to write {}: {}", filename, e);
                } else {
                    info!("Saved slideshow image: {}", filename);
                }
            }

            let mot_hash = hash_bytes(&slide.data);
            if term_image_support && Some(mot_hash) != last_mot_hash {
                match show_image_in_terminal(&slide.data, ext, cli.mot_width, cli.mot_height) {
                    Ok(()) => {
                        info!(
                            bytes = slide.data.len(),
                            content_type = %slide.content_type,
                            "Displayed MOT image in terminal"
                        );
                    }
                    Err(e) => {
                        warn!(error = %e, "Failed to display MOT image in terminal");
                    }
                }
            }
            last_mot_hash = Some(mot_hash);
        }

        if !out.audio.is_empty() && _device.is_some() {
            if !first_pcm_logged {
                first_pcm_logged = true;
                info!(target: "dabradio::audio_pipeline",
                    prebuffer_samples = audio_prebuffer_samples,
                    "First PCM samples from the decoder — filling prebuffer"
                );
            }

            // Send with timeout so we can check app_running and avoid
            // blocking forever if the audio callback stops consuming
            // (device error, etc.). The IQ bridge chain (~1.2 s deep)
            // absorbs any stall while the audio callback drains the queue.
            // block_in_place lets tokio know this thread will block briefly.
            tokio::task::block_in_place(|| {
                enqueue_audio(
                    &tx,
                    &out.audio,
                    &app_running,
                    &audio_control.switch_pending,
                );
            });

            if !audio_primed_logged && audio_primed.load(Ordering::Relaxed) {
                audio_primed_logged = true;
                info!(queue_fill = tx.len(), "Audio primed — playback started");
            }

            if let Ok(mut s) = tui_state.try_lock() {
                s.audio_q_fill = tx.len();
            }
            if audio_last_dbg.elapsed() >= Duration::from_secs(1) {
                let underruns = audio_underruns.load(Ordering::Relaxed);
                let delta_underruns = underruns.saturating_sub(audio_last_underruns);
                let q = dab.quality();
                let sf_ok_pct = q
                    .superframes_ok
                    .saturating_mul(100)
                    .checked_div(q.superframes)
                    .unwrap_or(0);
                debug!(target: "dabradio::audio_pipeline",
                    queue_fill = tx.len(),
                    queue_capacity = tx.capacity().unwrap_or(0),
                    primed = audio_primed.load(Ordering::Relaxed),
                    underruns_total = underruns,
                    underruns_delta = delta_underruns,
                    superframes_attempted = q.superframes,
                    superframes_decoded = q.superframes_ok,
                    superframe_success_pct = sf_ok_pct,
                    fire_code_failures = q.fire_code_failures,
                    rs_errors = q.rs_failures,
                    rs_corrections = q.rs_corrections,
                    au_crc_errors = q.au_crc_errors,
                    "Audio pipeline status"
                );
                audio_last_dbg = Instant::now();
                audio_last_underruns = underruns;

                // Warn at info level if superframe success rate is poor,
                // so it's visible without RUST_LOG=debug.
                if q.superframes >= 5 && sf_ok_pct < 80 {
                    tracing::info!(
                        superframes_attempted = q.superframes,
                        superframes_decoded = q.superframes_ok,
                        fire_code_failures = q.fire_code_failures,
                        rs_errors = q.rs_failures,
                        success_pct = sf_ok_pct,
                        "Poor superframe decode rate — \
                         high fire_code_failures = OFDM/IQ data quality; \
                         high rs_errors = RF/SNR"
                    );
                }
            }
        }

        if let Some(writer) = wav_writer.as_mut()
            && !out.audio.is_empty()
        {
            writer.write(&out.audio)?;
        }

        msc_output.extend(out.logical_frames);

        if cli.max_frames > 0 && dab.frames() as usize >= cli.max_frames {
            break;
        }
    }

    audio_measure_active.store(false, Ordering::Relaxed);

    // Stop hardware before audio teardown can force process::exit.
    if let Err(error) = source.stop().await {
        warn!(%error, "Unable to stop IQ source cleanly");
    }

    // Drop the audio device with a timeout. tinyaudio's ALSA backend calls
    // thread::join() inside Drop, which hangs if snd_pcm_writei is blocked.
    // If the drop doesn't complete in 2 seconds, force-exit to avoid
    // leaving a zombie process that locks the sound card.
    if _device.is_some() {
        let drop_done = Arc::new(AtomicBool::new(false));
        let drop_done2 = drop_done.clone();
        let drop_handle = thread::spawn(move || {
            drop(_device);
            drop_done2.store(true, Ordering::Relaxed);
        });
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline && !drop_done.load(Ordering::Relaxed) {
            thread::sleep(Duration::from_millis(50));
        }
        if drop_done.load(Ordering::Relaxed) {
            let _ = drop_handle.join();
        } else {
            warn!("Audio device drop timed out (ALSA likely stuck) — forcing exit");
            // Try to restart PipeWire so the sound card isn't left locked.
            // This is best-effort; process::exit below will run regardless.
            restart_audio_server();
            std::process::exit(1);
        }
    }

    if decoding_service {
        let q = dab.quality();
        if q.superframes > 0 {
            info!(
                superframes = q.superframes_ok,
                rs_corrections = q.rs_corrections,
                rs_errors = q.rs_failures,
                au_crc_errors = q.au_crc_errors,
                "DAB+ decode summary"
            );
        }
        if q.mp2_frames > 0 || q.mp2_errors > 0 {
            info!(
                frames = q.mp2_frames,
                decode_errors = q.mp2_errors,
                "Legacy DAB MP2 decode summary"
            );
        }

        if dab.playing_service().is_some() {
            info!(
                logical_frames = q.logical_frames,
                ofdm_frames = dab.frames(),
                fibs = dab.fibs(),
                "MSC summary"
            );
        } else {
            info!(
                ofdm_frames = dab.frames(),
                fibs = dab.fibs(),
                "No MSC frames decoded"
            );
            info!("MSC handler never initialized (service not found?)");
        }

        let underruns = audio_underruns.load(Ordering::Relaxed);
        if underruns > 0 {
            warn!(underruns, "Audio callback underruns detected");
        }

        // Write raw frames to output file if specified
        if let Some(ref output_path) = cli.output
            && !msc_output.is_empty()
        {
            let all_bytes = msc_output.concat();
            std::fs::write(output_path, &all_bytes)?;
            info!(bytes = all_bytes.len(), path = %output_path, "Wrote decoded MSC output");
        }

        if let Some(writer) = wav_writer.take() {
            writer.finish()?;
            if let Some(path) = &cli.wav {
                info!(path = %path, "Wrote decoded WAV audio");
            }
        }
    } else {
        let (frames, fibs) = (dab.frames(), dab.fibs());
        let info = dab.ensemble_info();
        if cli.json {
            println!("{}", serde_json::to_string_pretty(&info.to_output())?);
        } else {
            info!(frames, fibs, "Processed OFDM/FIC frames");
            print_services(info, false);
        }

        if frames == 0 {
            warn!("No OFDM frames decoded -- check input file and frequency");
        } else if fibs == 0 {
            warn!(
                "Decoded {} OFDM frames but no valid FIBs -- sync or FEC issue",
                frames
            );
        }
    }

    Ok(())
    }.await;
    if let Err(error) = source.stop().await {
        warn!(%error, "Unable to stop IQ source cleanly");
    }
    run_result
}

async fn open_iq_source(
    input: &str,
    center_freq: u32,
    sample_rate: u32,
    chunk_size: usize,
    iq_format: IqFormat,
) -> Result<(IqChunkSource, bool, u32, Option<f64>), Box<dyn std::error::Error>> {
    // File and stdin: use synchronous IqSource (simple, reliable)
    if input == "-" {
        let source = IqSource::from_stdin(center_freq, sample_rate, chunk_size, iq_format)?;
        return Ok((
            IqChunkSource::Sync(Box::new(source)),
            true,
            sample_rate,
            None,
        ));
    }

    if !is_device_uri(input) {
        if Path::new(input)
            .extension()
            .and_then(|extension| extension.to_str())
            .is_some_and(|extension| extension.eq_ignore_ascii_case("wav"))
        {
            let source = IqSource::from_wav_iq_file(input, chunk_size)?;
            let wav_sample_rate = source
                .wav_iq_sample_rate()
                .expect("WAV-IQ source must expose its header sample rate");
            info!(
                path = input,
                sample_rate = wav_sample_rate,
                "Opening stereo PCM16 WAV-IQ capture"
            );
            return Ok((
                IqChunkSource::Sync(Box::new(source)),
                true,
                wav_sample_rate,
                None,
            ));
        }

        let source = IqSource::from_file(input, center_freq, sample_rate, chunk_size, iq_format)?;
        return Ok((
            IqChunkSource::Sync(Box::new(source)),
            true,
            sample_rate,
            None,
        ));
    }

    // Live SDR: use sync IqSource in a dedicated reader thread.
    // This architecture was historically smoother for DAB under heavy OFDM load.
    if input.starts_with("soapy://") {
        #[cfg(not(feature = "soapy"))]
        {
            return Err("soapy:// is not enabled. Rebuild with --features soapy".into());
        }
    }

    let (configured_uri, effective_gain) = ensure_tuning_query(input, center_freq, sample_rate);
    info!("Opening live SDR source: {}", configured_uri);
    let input_rate = detect_device_sample_rate(&configured_uri)?;

    let config = DeviceConfig::from_str(&configured_uri)?;
    let source = IqAsyncSource::from_device_config(&config).await?;
    Ok((
        IqChunkSource::Async {
            source: Box::new(source),
            chunk_size,
            pending: Vec::with_capacity(chunk_size * 2),
        },
        false,
        input_rate,
        effective_gain,
    ))
}

fn detect_device_sample_rate(configured_uri: &str) -> Result<u32, Box<dyn std::error::Error>> {
    let config = DeviceConfig::from_str(configured_uri)?;
    if let DeviceConfig::RtlSdr(cfg) = &config {
        return Ok(cfg.sample_rate);
    }
    #[cfg(feature = "soapy")]
    if let DeviceConfig::Soapy(cfg) = &config {
        return Ok(cfg.sample_rate as u32);
    }
    if let DeviceConfig::Airspy(cfg) = &config {
        return Ok(cfg.sample_rate);
    }
    if let DeviceConfig::HackRf(cfg) = &config {
        return Ok(cfg.sample_rate);
    }

    Err(std::io::Error::other(format!(
        "Unsupported SDR backend for sample-rate detection: {configured_uri}"
    ))
    .into())
}

fn ensure_tuning_query(uri: &str, center_freq_hz: u32, sample_rate: u32) -> (String, Option<f64>) {
    let has_query = uri.contains('?');
    let has_freq = uri.contains("freq=") || uri.contains("frequency=");
    let has_rate = uri.contains("rate=") || uri.contains("sample_rate=");
    let has_gain = uri.contains("gain=");
    let has_gain_mode = uri.contains("gain_mode=") || uri.contains("gain-mode=");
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

    // For Airspy devices doing DAB, default to linearity gain mode with gain=40
    // Linearity mode is critical for OFDM: it optimizes for low intermodulation
    // distortion across all sub-carriers, whereas sensitivity mode optimizes for
    // weak-signal reception and can cause OFDM sync failures.
    if uri.starts_with("airspy://") {
        if !has_gain_mode {
            if !out.ends_with('?') && !out.ends_with('&') {
                out.push('&');
            }
            out.push_str("gain_mode=linearity");
        }
        if !has_gain {
            if !out.ends_with('?') && !out.ends_with('&') {
                out.push('&');
            }
            out.push_str("gain=40");
        }
    }

    // For RTL-SDR devices, default to gain=29.7 for balanced reception
    if uri.starts_with("rtlsdr://") && !has_gain {
        if !out.ends_with('?') && !out.ends_with('&') {
            out.push('&');
        }
        out.push_str("gain=29.7");
    }

    // For HackRF devices, default to gain=72 and enable the RF amp for reception.
    if uri.starts_with("hackrf://") {
        if !has_gain {
            if !out.ends_with('?') && !out.ends_with('&') {
                out.push('&');
            }
            out.push_str("gain=72");
        }
        if !has_amp {
            if !out.ends_with('?') && !out.ends_with('&') {
                out.push('&');
            }
            out.push_str("amp=true");
        }
    }

    // Extract effective gain from the final URI
    let effective_gain = out.split('?').nth(1).and_then(|qs| {
        qs.split('&')
            .find(|p| p.starts_with("gain="))
            .and_then(|p| p.strip_prefix("gain="))
            .and_then(|v| v.parse::<f64>().ok())
    });

    (out, effective_gain)
}

fn print_channels(json: bool) {
    let channels = constants::band_iii_channels();

    if json {
        let rows: Vec<serde_json::Value> = channels
            .iter()
            .map(|(name, hz)| {
                serde_json::json!({
                    "channel": name,
                    "frequency_hz": hz,
                    "frequency_mhz": (*hz as f64) / 1_000_000.0,
                })
            })
            .collect();
        if let Ok(s) = serde_json::to_string_pretty(&rows) {
            println!("{}", s);
        }
        return;
    }

    println!("DAB Band III channels:");
    println!("{:<8} {:<12} Frequency", "Channel", "Hz");
    println!("{}", "-".repeat(40));
    for (name, hz) in channels {
        println!(
            "{:<8} {:<12} {:.3} MHz",
            name,
            hz,
            (*hz as f64) / 1_000_000.0
        );
    }
}

fn parse_service_id_arg(service_arg: &str) -> Option<u32> {
    let hex = service_arg
        .strip_prefix("0x")
        .or_else(|| service_arg.strip_prefix("0X"))?;
    u32::from_str_radix(hex, 16).ok()
}

fn hash_bytes(data: &[u8]) -> u64 {
    let mut hasher = DefaultHasher::new();
    data.hash(&mut hasher);
    hasher.finish()
}

fn terminal_supports_inline_images() -> bool {
    std::io::stdout().is_terminal() && waterfall::supports_images()
}

fn show_image_in_terminal(
    data: &[u8],
    ext: &str,
    mot_width: u32,
    mot_height: u32,
) -> Result<(), Box<dyn std::error::Error>> {
    let mut path = std::env::temp_dir();
    path.push(format!("dabradio_terminal_mot.{}", ext));
    std::fs::write(&path, data)?;

    let cfg = viuer::Config {
        absolute_offset: false,
        x: 0,
        y: 0,
        restore_cursor: false,
        width: (mot_width > 0).then_some(mot_width),
        height: (mot_height > 0).then_some(mot_height),
        transparent: true,
        premultiplied_alpha: false,
        truecolor: true,
        use_kitty: true,
        use_iterm: false,
        ..Default::default()
    };

    viuer::print_from_file(&path, &cfg)?;
    std::io::stdout().flush()?;

    Ok(())
}

/// Try to find the requested service and initialize an MSC handler for it.
/// Returns the handler and the service bitrate.
/// A service by its hex SId ("0xF201") or its label (case-insensitive).
fn find_service(ensemble: &Ensemble, service_arg: &str) -> Option<u32> {
    if let Some(sid) = parse_service_id_arg(service_arg) {
        return Some(sid);
    }
    let wanted = service_arg.trim().to_lowercase();
    ensemble
        .services
        .iter()
        .find(|s| s.label.to_lowercase() == wanted)
        .map(|s| s.sid)
}

/// The dashboard's service list: labelled services by label, the cursor
/// kept on the service playing.
fn show_ensemble(s: &mut TuiState, ensemble: &Ensemble) {
    if s.ensemble_name.is_empty()
        && let Some(name) = &ensemble.label
    {
        s.ensemble_name = name.clone();
    }
    let mut list: Vec<(String, Option<u16>)> = ensemble
        .services
        .iter()
        .map(|svc| (svc.label.clone(), svc.bitrate))
        .collect();
    list.sort_by(|a, b| a.0.cmp(&b.0));
    if list != s.services {
        s.services = list;
        if !s.service.is_empty()
            && let Some(idx) = s
                .services
                .iter()
                .position(|(l, _)| l.eq_ignore_ascii_case(&s.service))
        {
            s.selected_service_idx = idx;
        }
    }
}

/// Consume and apply one pending TUI service selection.
/// The service to select, when the dashboard asks for another one (the
/// queued audio of the previous one discarded).
fn apply_tui_service_switch(
    ensemble: &Ensemble,
    decoding: bool,
    tui_state: &Arc<Mutex<TuiState>>,
    audio_control: &AudioControl,
    announced_service_label: &mut bool,
) -> Option<u32> {
    let switch_to = tui_state.lock().ok().and_then(|mut state| {
        let request = state.service_switch_request.take();
        if request.is_some() {
            state.service_switch_pending.store(false, Ordering::Relaxed);
        }
        request
            .filter(|label| !decoding || !label.trim().eq_ignore_ascii_case(state.service.trim()))
    });
    let label = switch_to?;

    let Some(sid) = find_service(ensemble, &label) else {
        warn!(service = %label, "Service switch failed: service not described yet");
        return None;
    };
    let bitrate = ensemble
        .services
        .iter()
        .find(|svc| svc.sid == sid)
        .and_then(|svc| svc.bitrate)
        .unwrap_or(0);
    // Discard old-station PCM instead of replaying/priming it after switching.
    audio_control.flush_for_switch();
    *announced_service_label = true;
    info!(target: "dabradio::audio_pipeline", service = %label, bitrate, "Switching service");
    if let Ok(mut state) = tui_state.lock() {
        state.service = label;
        state.status = format!("decoding @ {} kbps", bitrate);
        state.audio_q_fill = 0;
        state.dls.clear();
        state.mot_count = 0;
        state.mot_info.clear();
        state.mot_filename = None;
        state.mot_preview_path = None;
        state.clear_mot_image = true;
    }
    Some(sid)
}

fn print_services(ensemble: &fic::fib::EnsembleInfo, json: bool) {
    let output = ensemble.to_output();

    if json {
        if let Ok(s) = serde_json::to_string_pretty(&output) {
            println!("{}", s);
        }
        return;
    }

    if let Some(label) = &output.ensemble_label {
        println!(
            "Ensemble: {} (EId: 0x{:04X})",
            label,
            output.ensemble_id.unwrap_or(0)
        );
    } else if let Some(eid) = output.ensemble_id {
        println!("Ensemble: EId 0x{:04X}", eid);
    }

    if output.services.is_empty() {
        println!("No services found.");
        return;
    }

    println!("\nServices:");
    println!(
        "{:<8} {:<20} {:<6} {:<10} Protection",
        "SId", "Label", "SubCh", "Bitrate"
    );
    println!("{}", "-".repeat(60));
    for svc in &output.services {
        println!(
            "{:<8} {:<20} {:<6} {:<10} {}",
            svc.service_id,
            svc.label.as_deref().unwrap_or("(unknown)"),
            svc.subchannel_id
                .map(|id| format!("{}", id))
                .unwrap_or_default(),
            svc.bitrate
                .map(|br| format!("{} kbps", br))
                .unwrap_or_default(),
            svc.protection.as_deref().unwrap_or(""),
        );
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

/// Restart the PipeWire/PulseAudio audio server to release a stuck sound card.
///
/// tinyaudio opens ALSA directly, which can grab the hardware device exclusively.
/// When the process is force-killed (or Drop hangs and we call process::exit),
/// the ALSA handle is never closed and the sound card stays locked until the
/// audio server reclaims it. This function does that automatically.
fn restart_audio_server() {
    // Try PipeWire first (modern distros), then PulseAudio as fallback.
    let commands: &[&[&str]] = &[
        &[
            "systemctl",
            "--user",
            "restart",
            "pipewire",
            "wireplumber",
            "pipewire-pulse",
        ],
        &["systemctl", "--user", "restart", "pulseaudio"],
    ];
    for cmd in commands {
        match std::process::Command::new(cmd[0])
            .args(&cmd[1..])
            .stdout(std::process::Stdio::null())
            .stderr(std::process::Stdio::null())
            .status()
        {
            Ok(status) if status.success() => {
                eprintln!("Audio server restarted ({})", cmd.join(" "));
                return;
            }
            _ => continue,
        }
    }
    eprintln!(
        "Could not restart audio server automatically. Try: systemctl --user restart pipewire wireplumber pipewire-pulse"
    );
}

/// Capture parameters dabradio can take from a recording's file name.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_click_chooses_the_service_of_its_row() {
        let mut state = TuiState {
            services: vec![("FIP".into(), Some(88)), ("NOVA".into(), Some(88))],
            ..Default::default()
        };
        state.click_service(2);
        assert_eq!(state.service_switch_request, None);
        state.click_service(1);
        assert_eq!(state.selected_service_idx, 1);
        assert_eq!(state.service_switch_request.as_deref(), Some("NOVA"));
    }

    #[test]
    fn another_channel_forgets_the_ensemble_and_keeps_the_gain() {
        let mut state = TuiState {
            ensemble_name: "BORDEAUX 8C".into(),
            channel: "8C".into(),
            center_freq_hz: 199_360_000,
            service: "NOVA".into(),
            services: vec![("NOVA".into(), Some(88))],
            gain: Some(30.0),
            ..Default::default()
        };
        let pending = Arc::clone(&state.service_switch_pending);
        state.request_channel(("8C", 199_360_000));
        assert!(state.channel_request.is_none() && !pending.load(Ordering::Relaxed));
        state.request_channel(("8D", 201_072_000));
        assert!(pending.load(Ordering::Relaxed));
        let request = state.channel_request.take().unwrap();
        state.show_channel(request);
        assert!(!pending.load(Ordering::Relaxed));
        assert!(Arc::ptr_eq(&pending, &state.service_switch_pending));
        assert_eq!(
            (state.channel.as_str(), state.center_freq_hz),
            ("8D", 201_072_000)
        );
        assert!(state.ensemble_name.is_empty() && state.services.is_empty());
        assert!(state.service.is_empty() && state.clear_mot_image);
        assert_eq!(state.gain, Some(30.0));
    }

    #[test]
    fn detects_gqrx_and_rtlsdr_capture_names() {
        assert_eq!(
            capture_file_metadata("gqrx_20260314_131130_223936000_2048000_fc.raw.zst"),
            Some(FileMeta {
                center_freq_hz: 223_936_000,
                sample_rate_hz: 2_048_000,
                format: IqFormat::Cf32,
            })
        );
        assert_eq!(
            capture_file_metadata("rtlsdr_199360000_2048000_dabradio_8C.cu8"),
            Some(FileMeta {
                center_freq_hz: 199_360_000,
                sample_rate_hz: 2_048_000,
                format: IqFormat::Cu8,
            })
        );
        assert_eq!(capture_file_metadata("dab_12A_2min.iq"), None);
        assert_eq!(
            capture_file_metadata("SDRuno_20200908_152020Z_223936kHz.wav"),
            None
        );
    }

    #[tokio::test]
    async fn stopping_a_sync_source_is_a_noop() {
        let source = IqSource::from_stdin(223_936_000, 2_048_000, 1024, IqFormat::Cu8)
            .expect("stdin source should open");
        let mut source = IqChunkSource::Sync(Box::new(source));
        source.stop().await.expect("non-hardware stop must succeed");
    }

    #[test]
    fn render_snapshot_preserves_new_image_and_consumes_only_its_clear_request() {
        let mut state = TuiState {
            clear_mot_image: true,
            mot_preview_path: Some("new-station.jpg".into()),
            mot_count: 1,
            ..Default::default()
        };
        // The first new image may arrive before rendering the switch's clear.
        let snapshot = state.take_render_snapshot();
        assert!(snapshot.clear_mot_image);
        assert_eq!(
            snapshot.mot_preview_path.as_deref(),
            Some("new-station.jpg")
        );
        assert_eq!(snapshot.mot_count, 1);
        assert!(!state.clear_mot_image);

        // A switch during slow terminal/image I/O must not be acknowledged by
        // the old render pass. The following snapshot still requests a clear.
        state.clear_mot_image = true;
        state.mot_preview_path = None;
        let next = state.take_render_snapshot();
        assert!(next.clear_mot_image);
        assert!(next.mot_preview_path.is_none());
        assert!(!state.take_render_snapshot().clear_mot_image);
    }

    #[test]
    fn enter_on_active_service_does_not_interrupt_audio() {
        let mut state = TuiState {
            service: "FIP".into(),
            ..Default::default()
        };
        state.request_service(" fip ".into());
        assert!(state.service_switch_request.is_none());
        assert!(!state.service_switch_pending.load(Ordering::Relaxed));
        state.request_service("FRANCE CULTURE".into());
        assert_eq!(
            state.service_switch_request.as_deref(),
            Some("FRANCE CULTURE")
        );
        assert!(state.service_switch_pending.load(Ordering::Relaxed));
    }

    #[test]
    fn audio_enqueue_observes_quit_and_switch_on_a_full_queue() {
        for switching in [false, true] {
            let (tx, rx) = channel::bounded(1);
            tx.send(1.0).unwrap();
            let running = Arc::new(AtomicBool::new(true));
            let pending = Arc::new(AtomicBool::new(false));
            let worker_running = Arc::clone(&running);
            let worker_pending = Arc::clone(&pending);
            let (done_tx, done_rx) = channel::bounded(1);
            let worker = thread::spawn(move || {
                enqueue_audio(&tx, &[2.0, 3.0], &worker_running, &worker_pending);
                done_tx.send(()).unwrap();
            });
            assert!(done_rx.recv_timeout(Duration::from_millis(10)).is_err());
            if switching {
                pending.store(true, Ordering::Relaxed);
            } else {
                running.store(false, Ordering::Relaxed);
            }
            done_rx.recv_timeout(Duration::from_secs(1)).unwrap();
            worker.join().unwrap();
            assert_eq!(rx.try_recv().unwrap(), 1.0);
            assert!(rx.try_recv().is_err());
        }
    }

    #[test]
    fn audio_enqueue_preserves_backpressure_and_sample_order() {
        let (tx, rx) = channel::bounded(1);
        let worker = thread::spawn(move || {
            enqueue_audio(
                &tx,
                &[1.0, 2.0, 3.0],
                &AtomicBool::new(true),
                &AtomicBool::new(false),
            );
        });
        for expected in [1.0, 2.0, 3.0] {
            assert_eq!(rx.recv_timeout(Duration::from_secs(1)).unwrap(), expected);
        }
        worker.join().unwrap();
    }

    #[test]
    fn switching_discards_old_audio_without_restarting_same_service() {
        for coding in ["DAB+", "DAB"] {
            let ensemble = Ensemble {
                id: Some(0xF000),
                label: Some("Test".into()),
                services: vec![dabradio::DabService {
                    sid: 1,
                    label: "New".into(),
                    bitrate: Some(128),
                    coding: Some(coding.into()),
                    protection: None,
                }],
            };
            let pending = Arc::new(AtomicBool::new(true));
            let state = Arc::new(Mutex::new(TuiState {
                service: "Old".into(),
                service_switch_request: Some("New".into()),
                service_switch_pending: Arc::clone(&pending),
                ..Default::default()
            }));
            let (tx, rx) = channel::bounded(2);
            tx.send(1.0).unwrap();
            tx.send(2.0).unwrap();
            let control = AudioControl {
                switch_pending: pending,
                primed: Arc::new(AtomicBool::new(true)),
                rx,
            };
            let mut announced = false;
            assert_eq!(
                apply_tui_service_switch(&ensemble, true, &state, &control, &mut announced),
                Some(1)
            );
            assert!(control.rx.is_empty());
            assert!(!control.primed.load(Ordering::Relaxed));
            assert!(!control.switch_pending.load(Ordering::Relaxed));
            assert_eq!(state.lock().unwrap().service, "New");
            assert!(announced);

            // Repeated Enter on the active station must not reselect it (its
            // decoder would restart) nor discard newly buffered audio.
            tx.send(3.0).unwrap();
            control.primed.store(true, Ordering::Relaxed);
            state.lock().unwrap().service_switch_request = Some("New".into());
            control.switch_pending.store(true, Ordering::Relaxed);
            assert_eq!(
                apply_tui_service_switch(&ensemble, true, &state, &control, &mut announced),
                None
            );
            assert!(control.primed.load(Ordering::Relaxed));
            assert_eq!(control.rx.try_recv().unwrap(), 3.0);
        }
    }

    #[test]
    fn hackrf_default_uri_enables_rf_amp() {
        let (uri, effective_gain) = ensure_tuning_query("hackrf://", 223_936_000, 2_048_000);

        assert_eq!(
            uri,
            "hackrf://?freq=223936000&rate=2048000&gain=72&amp=true"
        );
        assert_eq!(effective_gain, Some(72.0));
    }

    #[test]
    fn hackrf_explicit_amp_is_preserved() {
        let (uri, effective_gain) =
            ensure_tuning_query("hackrf://?amp=false", 223_936_000, 2_048_000);

        assert_eq!(
            uri,
            "hackrf://?amp=false&freq=223936000&rate=2048000&gain=72"
        );
        assert_eq!(effective_gain, Some(72.0));
    }

    #[test]
    fn file_tui_pauses_for_service_selection_after_label_cycles() {
        assert!(!should_pause_for_tui_selection(
            true, true, false, false, 49, true
        ));
        assert!(should_pause_for_tui_selection(
            true, true, false, false, 50, true
        ));
    }

    #[test]
    fn tui_does_not_pause_live_or_preselected_decoding() {
        assert!(!should_pause_for_tui_selection(
            true, false, false, false, 50, true
        ));
        assert!(!should_pause_for_tui_selection(
            true, true, true, false, 50, true
        ));
        assert!(!should_pause_for_tui_selection(
            true, true, false, true, 50, true
        ));
    }
}
