//! The captured band as a waterfall in a terminal dashboard (ratatui): a real
//! image where the terminal has the Kitty graphics protocol (Ghostty, Kitty),
//! coloured half blocks elsewhere. Feature `tui`.
//!
//! The receiver's thread fills a [`Waterfall`]; the dashboard's thread shows
//! it with a [`WaterfallView`]: `render` within a frame, then `flush` once the
//! frame is drawn.

use std::collections::VecDeque;
use std::io::{self, IsTerminal, Write};
use std::time::{Duration, Instant};

use base64::Engine;
use flate2::Compression;
use flate2::write::ZlibEncoder;
use num_complex::Complex;
use ratatui::Frame;
use ratatui::layout::{Constraint, Layout, Rect};
use ratatui::style::{Color, Modifier, Style};
use ratatui::text::Span;

use crate::dsp::spectrum::SpectrumTap;

/// Rows to ask for in a dashboard: the band, and its frequencies below.
pub const ROWS: u16 = 11;
/// Fewer are not worth showing.
const FEWEST_ROWS: u16 = 3;

/// Points of a line.
const BINS: usize = 1024;
const LINES_PER_SECOND: usize = 10;
/// Lines for each row of text: an image has one row of pixels for each line.
const LINES_PER_ROW: usize = 12;
const LINES: usize = 40 * LINES_PER_ROW;

/// The colour scale, dBFS: fixed, so that levels compare from one moment or
/// band to the next.
const LOWEST: f32 = -85.0;
const HIGHEST: f32 = -15.0;
/// Few colours, which an image compresses better.
const SHADES: usize = 64;
const MARK: [u8; 3] = [255, 214, 10];

/// The last lines of the band's spectrum.
pub struct Waterfall {
    tap: SpectrumTap,
    center_hz: f64,
    sample_rate: u32,
    /// dBFS, newest first.
    lines: VecDeque<Vec<f32>>,
    /// Lines since the start.
    count: usize,
}

impl Default for Waterfall {
    fn default() -> Self {
        Self::new()
    }
}

impl Waterfall {
    #[must_use]
    pub fn new() -> Self {
        Self {
            tap: SpectrumTap::new(BINS, LINES_PER_SECOND as f64),
            center_hz: 0.0,
            sample_rate: 0,
            lines: VecDeque::new(),
            count: 0,
        }
    }

    /// Adds samples; another band starts again.
    pub fn feed(&mut self, samples: &[Complex<f32>], sample_rate: u32, center_hz: f64) {
        if sample_rate != self.sample_rate || center_hz != self.center_hz {
            *self = Self {
                center_hz,
                sample_rate,
                count: self.count,
                ..Self::new()
            };
        }
        // A sine at full scale through the window of the spectrum.
        let full_scale = 20.0 * (BINS as f32 / 2.0).log10();
        // At most one line comes out at a time.
        let step = (sample_rate as usize / LINES_PER_SECOND / 2).max(BINS);
        for part in samples.chunks(step) {
            if let Some(line) = self.tap.feed(part, sample_rate, center_hz / 1e6) {
                let line = line.power_db.iter().map(|db| db - full_scale).collect();
                self.lines.push_front(line);
                self.lines.truncate(LINES);
                self.count += 1;
            }
        }
    }

    /// Place of a frequency across the band, 0 to 1.
    fn place(&self, hz: f64) -> Option<f64> {
        let place = (hz - self.center_hz) / f64::from(self.sample_rate) + 0.5;
        (0.0..1.0).contains(&place).then_some(place)
    }

    /// The band in colours, row after row, newest first, `group` lines in each
    /// row; a dashed line at `mark_hz`.
    fn pixels(&self, width: usize, height: usize, group: usize, mark_hz: f64) -> Vec<[u8; 3]> {
        let shades: Vec<[u8; 3]> = (0..SHADES)
            .map(|n| shade(n as f32 / (SHADES - 1) as f32))
            .collect();
        let mut pixels = vec![shades[0]; width * height];
        // Rows hold the same lines until they leave, not to flicker: the first
        // one may not be full.
        let newest = (self.count + group - 1) % group + 1;
        for (y, row) in pixels.chunks_mut(width).enumerate() {
            let start = if y == 0 { 0 } else { newest + (y - 1) * group };
            let end = (newest + y * group).min(self.lines.len());
            if start >= end {
                break;
            }
            for (x, pixel) in row.iter_mut().enumerate() {
                // The strongest point: a carrier is narrow.
                let bins = x * BINS / width..((x + 1) * BINS / width).max(x * BINS / width + 1);
                let level = (start..end)
                    .map(|n| {
                        self.lines[n][bins.clone()]
                            .iter()
                            .copied()
                            .fold(f32::MIN, f32::max)
                    })
                    .sum::<f32>()
                    / (end - start) as f32;
                let t = ((level - LOWEST) / (HIGHEST - LOWEST)).clamp(0.0, 1.0);
                *pixel = shades[(t * (SHADES - 1) as f32).round() as usize];
            }
        }
        if let Some(place) = self.place(mark_hz) {
            let x = (place * width as f64) as usize;
            for y in (0..height).filter(|y| y % 4 == 0) {
                pixels[y * width + x] = MARK;
            }
        }
        pixels
    }
}

/// Dark blue, blue, cyan, yellow, red.
fn shade(t: f32) -> [u8; 3] {
    const STOPS: [[f32; 3]; 5] = [
        [0.02, 0.02, 0.12],
        [0.05, 0.15, 0.55],
        [0.0, 0.7, 0.9],
        [0.95, 0.9, 0.2],
        [0.95, 0.2, 0.1],
    ];
    let x = t * (STOPS.len() - 1) as f32;
    let i = (x as usize).min(STOPS.len() - 2);
    let f = x - i as f32;
    std::array::from_fn(|c| {
        ((STOPS[i][c] + (STOPS[i + 1][c] - STOPS[i][c]) * f) * 255.0).round() as u8
    })
}

/// The nearest of the 216 colours of a terminal without 24-bit colours.
fn indexed([r, g, b]: [u8; 3]) -> Color {
    let level = |v: u8| match v {
        0..48 => 0,
        48..115 => 1,
        _ => (v - 35) / 40,
    };
    Color::Indexed(16 + 36 * level(r) + 6 * level(g) + level(b))
}

/// The terminal shows images (Kitty graphics protocol).
#[must_use]
pub fn supports_images() -> bool {
    images_from(|name| std::env::var(name).ok())
}

fn images_from(variable: impl Fn(&str) -> Option<String>) -> bool {
    // tmux keeps the variables of the terminal, but not its images.
    if variable("TMUX").is_some() {
        return false;
    }
    let names = ["TERM", "TERM_PROGRAM"]
        .map(|name| variable(name).unwrap_or_default().to_lowercase())
        .join(" ");
    variable("KITTY_WINDOW_ID").is_some() || names.contains("kitty") || names.contains("ghostty")
}

/// How to show a waterfall on a terminal.
pub struct WaterfallView {
    images: bool,
    true_color: bool,
    /// Over a network: smaller images, less often.
    remote: bool,
    shown: Option<Image>,
    pending: Option<(Image, Vec<[u8; 3]>, usize)>,
    /// Where the band is, its centre and its width, Hz.
    drawn: Option<(Rect, f64, f64)>,
}

/// An image on the screen. Two take turns: the new one covers the old one
/// before it goes.
#[derive(Clone, Copy)]
struct Image {
    id: u32,
    area: Rect,
    /// Lines of the waterfall when it was made, its mark, and when.
    count: usize,
    mark_hz: f64,
    time: Instant,
}

const IDS: [u32; 2] = [0x5D51, 0x5D52];

impl WaterfallView {
    /// For the dashboard on `output`, by the variables of the environment.
    #[must_use]
    pub fn new(output: &impl IsTerminal) -> Self {
        let images = output.is_terminal() && supports_images();
        let colors = std::env::var("COLORTERM").unwrap_or_default();
        Self {
            images,
            true_color: images || colors.contains("truecolor") || colors.contains("24bit"),
            remote: std::env::var_os("SSH_CONNECTION").is_some(),
            shown: None,
            pending: None,
            drawn: None,
        }
    }

    /// Draws the waterfall, with a mark and its label; nothing in an area too
    /// small.
    pub fn render(
        &mut self,
        frame: &mut Frame,
        area: Rect,
        waterfall: &Waterfall,
        mark_hz: f64,
        label: &str,
    ) {
        self.pending = None;
        self.drawn = None;
        let area = area.intersection(frame.area());
        if area.height < FEWEST_ROWS || area.width < 20 || waterfall.lines.is_empty() {
            return;
        }
        let [band, scale] =
            Layout::vertical([Constraint::Fill(1), Constraint::Length(1)]).areas(area);
        render_scale(frame, scale, waterfall, mark_hz, label);
        self.drawn = Some((area, waterfall.center_hz, f64::from(waterfall.sample_rate)));
        let (width, height) = (usize::from(band.width), usize::from(band.height));
        if self.images {
            let pause = Duration::from_millis(if self.remote { 500 } else { 100 });
            let current = self.shown.is_some_and(|shown| {
                shown.area == band
                    && shown.mark_hz == mark_hz
                    && (shown.count == waterfall.count || shown.time.elapsed() < pause)
            });
            if !current {
                let id = if self.shown.is_some_and(|shown| shown.id == IDS[0]) {
                    IDS[1]
                } else {
                    IDS[0]
                };
                let image = Image {
                    id,
                    area: band,
                    count: waterfall.count,
                    mark_hz,
                    time: Instant::now(),
                };
                let reduction = if self.remote { 2 } else { 1 };
                let columns = BINS / reduction;
                let rows = height * LINES_PER_ROW / reduction;
                let pixels = waterfall.pixels(columns, rows, reduction, mark_hz);
                self.pending = Some((image, pixels, columns));
            }
            return;
        }
        // Two pixels in each character, one above the other.
        let group = LINES_PER_ROW / 2;
        let pixels = waterfall.pixels(width, 2 * height, group, mark_hz);
        let color = |[r, g, b]: [u8; 3]| {
            if self.true_color {
                Color::Rgb(r, g, b)
            } else {
                indexed([r, g, b])
            }
        };
        for (y, rows) in pixels.chunks(2 * width).enumerate() {
            let (upper, lower) = rows.split_at(width);
            for (x, (&upper, &lower)) in upper.iter().zip(lower).enumerate() {
                let position = (band.x + x as u16, band.y + y as u16);
                frame.buffer_mut()[position]
                    .set_char('▀')
                    .set_fg(color(upper))
                    .set_bg(color(lower));
            }
        }
    }

    /// The frequency, Hz, at a cell of the terminal, for a click; None outside
    /// the waterfall.
    #[must_use]
    pub fn frequency_at(&self, column: u16, row: u16) -> Option<f64> {
        let (area, center_hz, width_hz) = self.drawn?;
        if !area.contains((column, row).into()) {
            return None;
        }
        let place = (f64::from(column - area.x) + 0.5) / f64::from(area.width);
        Some(center_hz + (place - 0.5) * width_hz)
    }

    /// Sends the image of the frame just drawn, if any.
    ///
    /// # Errors
    /// Those of the output.
    pub fn flush(&mut self, output: &mut impl Write) -> io::Result<()> {
        let Some((image, pixels, columns)) = self.pending.take() else {
            return Ok(());
        };
        let mut bytes = Vec::new();
        // Shown at once, the cursor put back after.
        bytes.extend(b"\x1b[?2026h\x1b7");
        write!(bytes, "\x1b[{};{}H", image.area.y + 1, image.area.x + 1)?;
        let mut encoder = ZlibEncoder::new(Vec::new(), Compression::fast());
        encoder.write_all(pixels.as_flattened())?;
        let data = base64::engine::general_purpose::STANDARD.encode(encoder.finish()?);
        let mut parts = data.as_bytes().chunks(4096).peekable();
        let mut first = true;
        while let Some(part) = parts.next() {
            bytes.extend(b"\x1b_G");
            if std::mem::take(&mut first) {
                write!(
                    bytes,
                    "a=T,f=24,o=z,q=2,C=1,i={},s={columns},v={},c={},r={},",
                    image.id,
                    pixels.len() / columns,
                    image.area.width,
                    image.area.height,
                )?;
            }
            write!(bytes, "m={};", u8::from(parts.peek().is_some()))?;
            bytes.extend(part);
            bytes.extend(b"\x1b\\");
        }
        if let Some(old) = self.shown {
            delete(&mut bytes, old.id)?;
        }
        bytes.extend(b"\x1b8\x1b[?2026l");
        self.shown = Some(image);
        output.write_all(&bytes)?;
        output.flush()
    }

    /// Takes the image away: before the dashboard moves, and at the end. The
    /// next frame brings it back.
    ///
    /// # Errors
    /// Those of the output.
    pub fn clear(&mut self, output: &mut impl Write) -> io::Result<()> {
        self.pending = None;
        let Some(old) = self.shown.take() else {
            return Ok(());
        };
        let mut bytes = Vec::new();
        delete(&mut bytes, old.id)?;
        output.write_all(&bytes)?;
        output.flush()
    }
}

/// Deletes an image and its data.
fn delete(bytes: &mut Vec<u8>, id: u32) -> io::Result<()> {
    write!(bytes, "\x1b_Ga=d,d=I,i={id},q=2;\x1b\\")
}

/// The ends and the centre of the band, MHz, and the mark, which comes first
/// where they meet.
fn render_scale(frame: &mut Frame, area: Rect, waterfall: &Waterfall, mark_hz: f64, label: &str) {
    let width = usize::from(area.width);
    let half = f64::from(waterfall.sample_rate) / 2.0;
    let text = |hz: f64| format!("{:.3}", hz / 1e6);
    let dim = Style::default().add_modifier(Modifier::DIM);
    let bold = Style::default()
        .fg(Color::Yellow)
        .add_modifier(Modifier::BOLD);
    let centred = |place: f64, text: &str| {
        let size = text.chars().count();
        ((place * width as f64) as usize)
            .saturating_sub(size / 2)
            .min(width.saturating_sub(size))
    };
    let (low, high) = (
        text(waterfall.center_hz - half),
        text(waterfall.center_hz + half),
    );
    let center = format!("{} MHz", text(waterfall.center_hz));
    let mark = format!("▲ {label}");
    let mut texts = Vec::new();
    if let Some(place) = waterfall.place(mark_hz) {
        // The arrow, not the text, is under the frequency.
        let size = mark.chars().count();
        let at = ((place * width as f64) as usize).min(width.saturating_sub(size));
        texts.push((at, mark, bold));
    }
    texts.push((0, low, dim));
    texts.push((width.saturating_sub(high.len()), high, dim));
    texts.push((centred(0.5, &center), center, dim));
    let mut taken: Vec<(usize, usize)> = Vec::new();
    for (at, text, style) in texts {
        let end = at + text.chars().count();
        if end > width || taken.iter().any(|&(a, b)| at <= b && a <= end) {
            continue;
        }
        taken.push((at, end));
        let place = Rect::new(area.x + at as u16, area.y, (end - at) as u16, 1);
        frame.render_widget(Span::styled(text, style), place);
    }
}

#[cfg(test)]
mod tests {
    use std::io::Read;

    use ratatui::Terminal;
    use ratatui::backend::TestBackend;

    use super::*;

    const RATE: u32 = 1_024_000;

    /// A second of a tone at half of full scale, a quarter of the band above
    /// the centre.
    fn waterfall() -> Waterfall {
        let samples: Vec<_> = (0..RATE as usize)
            .map(|n| Complex::from_polar(0.5, std::f32::consts::FRAC_PI_2 * (n % 4) as f32))
            .collect();
        let mut waterfall = Waterfall::new();
        waterfall.feed(&samples, RATE, 100e6);
        waterfall
    }

    fn view(images: bool, true_color: bool) -> WaterfallView {
        WaterfallView {
            images,
            true_color,
            remote: false,
            shown: None,
            pending: None,
            drawn: None,
        }
    }

    fn terminal() -> Terminal<TestBackend> {
        Terminal::new(TestBackend::new(64, 11)).unwrap()
    }

    #[test]
    fn levels_are_in_dbfs_and_another_band_starts_again() {
        let mut waterfall = waterfall();
        assert!((9..=10).contains(&waterfall.lines.len()));
        let peak = waterfall.lines[0][768];
        assert!((peak + 6.0).abs() < 0.5, "{peak}");
        assert!(waterfall.lines[0][200] < -100.0);
        waterfall.feed(&[Complex::default(); 100], RATE, 101e6);
        assert!(waterfall.lines.is_empty());
    }

    #[test]
    fn half_blocks_show_the_tone_and_the_scale() {
        for true_color in [true, false] {
            let mut terminal = terminal();
            let mut view = view(false, true_color);
            terminal
                .draw(|frame| view.render(frame, frame.area(), &waterfall(), 99.8e6, "99.8"))
                .unwrap();
            let buffer = terminal.backend().buffer();
            let color = |t: f32| match shade(t) {
                [r, g, b] if true_color => Color::Rgb(r, g, b),
                rgb => indexed(rgb),
            };
            assert_eq!(buffer[(48, 0)].symbol(), "▀");
            assert_eq!(buffer[(48, 0)].bg, color(1.0));
            assert_eq!(buffer[(10, 0)].bg, color(0.0));
            let scale: String = (0..64).map(|x| buffer[(x, 10)].symbol()).collect();
            assert_eq!(scale.find('▲'), Some(19), "{scale}");
            assert!(scale.starts_with("99.488") && scale.ends_with("100.512"));
            // It would touch the mark's.
            assert!(scale.contains("▲ 99.8") && scale.contains("100.000 MHz"));
            // The tone is found where it shows.
            let tone = view.frequency_at(48, 0).unwrap();
            assert!((tone - 100.256e6).abs() <= 8e3, "{tone}");
            assert!(view.frequency_at(48, 11).is_none());
            // Nothing is sent beside the frame.
            let mut sent = Vec::new();
            view.flush(&mut sent).unwrap();
            assert!(sent.is_empty());
        }
    }

    /// The control data and the pixels of the image in `sent`.
    fn image(sent: &[u8]) -> (String, Vec<u8>) {
        let text = String::from_utf8(sent.to_vec()).unwrap();
        let mut control = String::new();
        let mut data = String::new();
        for part in text.split("\x1b_G").skip(1) {
            let part = part.split("\x1b\\").next().unwrap();
            let (keys, content) = part.split_once(';').unwrap();
            if keys.starts_with("a=T") {
                control = keys.to_string();
            }
            data += content;
        }
        let data = base64::engine::general_purpose::STANDARD
            .decode(data)
            .unwrap();
        let mut pixels = Vec::new();
        flate2::read::ZlibDecoder::new(&data[..])
            .read_to_end(&mut pixels)
            .unwrap();
        (control, pixels)
    }

    #[test]
    fn an_image_replaces_the_previous_one_and_goes_at_the_end() {
        let mut waterfall = waterfall();
        let mut view = view(true, true);
        let mut terminal = terminal();
        let mut show = |waterfall: &Waterfall, view: &mut WaterfallView| {
            let area = Rect::new(2, 1, 60, 10);
            terminal
                .draw(|frame| view.render(frame, area, waterfall, 100e6, "100"))
                .unwrap();
            let mut sent = Vec::new();
            view.flush(&mut sent).unwrap();
            sent
        };
        let sent = show(&waterfall, &mut view);
        let (control, pixels) = image(&sent);
        assert!(control.contains(&format!("i={},s=1024,v=108,c=60,r=9", IDS[0])));
        assert_eq!(pixels.len(), 1024 * 108 * 3);
        assert_eq!(pixels[(1024 + 768) * 3..][..3], shade(1.0));
        assert!(String::from_utf8_lossy(&sent).contains("\x1b[2;3H"));
        assert!(!String::from_utf8_lossy(&sent).contains("a=d"));

        // Nothing new, nothing sent.
        assert!(show(&waterfall, &mut view).is_empty());
        waterfall.feed(&vec![Complex::default(); RATE as usize / 5], RATE, 100e6);
        view.shown.as_mut().unwrap().time -= Duration::from_secs(1);
        let sent = String::from_utf8(show(&waterfall, &mut view)).unwrap();
        assert!(sent.contains(&format!("i={},s=1024", IDS[1])));
        assert!(sent.contains(&format!("a=d,d=I,i={}", IDS[0])));

        let mut sent = Vec::new();
        view.clear(&mut sent).unwrap();
        assert!(String::from_utf8_lossy(&sent).contains(&format!("i={}", IDS[1])));
        assert!(!show(&waterfall, &mut view).is_empty());
    }

    #[test]
    fn an_area_too_small_stays_empty() {
        let mut terminal = terminal();
        for images in [true, false] {
            let mut view = view(images, true);
            let area = Rect::new(0, 0, 64, 2);
            terminal
                .draw(|frame| view.render(frame, area, &waterfall(), 100e6, ""))
                .unwrap();
            assert_eq!(terminal.backend().buffer()[(48, 0)].symbol(), " ");
            assert!(view.pending.is_none());
        }
    }

    #[test]
    fn a_terminal_with_images_is_known_by_its_variables() {
        let with = |set: &[(&str, &str)]| {
            images_from(|name| {
                let value = set.iter().find(|(n, _)| *n == name);
                value.map(|(_, value)| value.to_string())
            })
        };
        assert!(with(&[("TERM", "xterm-ghostty")]));
        assert!(with(&[("TERM_PROGRAM", "ghostty")]));
        assert!(with(&[("KITTY_WINDOW_ID", "1")]));
        assert!(!with(&[("TERM", "xterm-256color")]));
        assert!(!with(&[
            ("TERM", "tmux-256color"),
            ("TMUX", "/tmp/x"),
            ("KITTY_WINDOW_ID", "1")
        ]));
    }
}
