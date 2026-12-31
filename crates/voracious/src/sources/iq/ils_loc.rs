//! I/Q source handling for ILS localizer signal processing.
//!
//! Mirrors the structure of the VOR module but drives [`IlsProcessor`]
//! and emits [`IlsFrame`] values instead of `VorRadial`.
//!
//! # Processing Pipeline
//!
//! ```text
//! cf32 IQ file / device
//!   → freq-shift (carrier offset)
//!   → channel filter → carrier search (±8 kHz) → ±1.5 kHz filter
//!   → synchronous AM detection → 9 kHz audio rate
//!   ├─ BPF 80–100 Hz  → Hilbert envelope → env_90  ┐
//!   └─ BPF 140–160 Hz → Hilbert envelope → env_150 ┘→ DDM per window
//!   └─ BPF 900–1100 Hz → envelope → Morse ident (every 15 s)
//! ```
//!
//! # Output
//!
//! One [`IlsFrame`] per 1-second audio window (9000 samples at 9 kHz).

use std::io;
use std::path::Path;

use super::input::IqInput;
use desperado::IqFormat;

use crate::audio::AudioOutput;
use crate::decoders::{IlsFrame, IlsProcessor};
use crate::device_uri::is_device_uri;
use crate::timestamp_helpers::{resolve_file_start_unix, unix_now_seconds};

const DEFAULT_CHUNK_SAMPLES: usize = 262_144;

enum TimestampBase {
    FileStartUnix(f64),
    LiveWallClock,
}

/// Iterator that reads raw I/Q data and emits decoded [`IlsFrame`] measurements.
/// See [an example](crate#ils-the-deviation-from-the-axis).
pub struct IlsLocalizerSource {
    source: IqInput,
    processor: IlsProcessor,
    sample_rate: f64,
    ils_frequency: f64,
    center_frequency: f64,
    sample_count: usize,
    timestamp_base: TimestampBase,
    audio_output: Option<AudioOutput>,
}

impl IlsLocalizerSource {
    /// Open an ILS source from a file path or device URI.
    ///
    /// # Parameters
    /// - `path`: path to a gqrx `.raw` file **or** a device URI
    ///   (`rtlsdr://`, `soapy://`, `airspy://`)
    /// - `sample_rate`: I/Q sample rate in Hz (e.g. `1_800_000`)
    /// - `format`: I/Q sample format (use [`IqFormat::Cf32`] for gqrx files)
    /// - `ils_freq_mhz`: ILS localizer frequency in MHz (e.g. `110.695`)
    /// - `center_freq_mhz`: SDR centre frequency in MHz (e.g. `110.7`)
    /// - `window_seconds`: DDM integration window length (default: `1.0`)
    /// - `morse_window_seconds`: Morse accumulation window (default: `15.0`)
    #[allow(clippy::too_many_arguments)]
    pub fn new<P: AsRef<Path>>(
        path: P,
        sample_rate: u32,
        format: IqFormat,
        ils_freq_mhz: f64,
        center_freq_mhz: f64,
        window_seconds: f64,
        morse_window_seconds: f64,
        debug_morse: bool,
    ) -> Result<Self, io::Error> {
        let path_ref = path.as_ref();
        let input = path_ref.to_string_lossy().to_string();
        let center_freq_hz = (center_freq_mhz * 1e6).round() as u32;
        let is_live = is_device_uri(&input);

        let source = IqInput::open(
            path_ref,
            center_freq_hz,
            sample_rate,
            DEFAULT_CHUNK_SAMPLES,
            format,
        )?;
        let timestamp_base = if is_live {
            TimestampBase::LiveWallClock
        } else {
            TimestampBase::FileStartUnix(match source.start_unix() {
                Some(start) => start,
                None => resolve_file_start_unix(path_ref)?,
            })
        };

        Ok(Self {
            source,
            processor: IlsProcessor::new(
                sample_rate,
                window_seconds,
                morse_window_seconds,
                debug_morse,
            ),
            sample_rate: f64::from(sample_rate),
            ils_frequency: ils_freq_mhz * 1e6,
            center_frequency: center_freq_mhz * 1e6,
            sample_count: 0,
            timestamp_base,
            audio_output: None,
        })
    }

    /// Set audio output for morse ident playback.
    pub fn set_audio_output(&mut self, audio: AudioOutput) {
        self.audio_output = Some(audio);
    }
}

impl Iterator for IlsLocalizerSource {
    type Item = Result<IlsFrame, io::Error>;

    fn next(&mut self) -> Option<Self::Item> {
        loop {
            let samples = match self.source.next() {
                Some(Ok(s)) if s.is_empty() => return None,
                Some(Ok(s)) => s,
                Some(Err(e)) => return Some(Err(e)),
                None => return None,
            };

            self.sample_count += samples.len();
            let offset = self.ils_frequency - self.center_frequency;
            let audio = self.processor.push(&samples, offset);
            if let Some(output) = self.audio_output.as_mut()
                && let Err(e) = output.write_morse(&audio, self.processor.audio_rate())
            {
                return Some(Err(e));
            }

            let timestamp = match self.timestamp_base {
                TimestampBase::FileStartUnix(t0) => {
                    t0 + self.sample_count as f64 / self.sample_rate
                }
                TimestampBase::LiveWallClock => unix_now_seconds(),
            };
            if let Some(frame) = self
                .processor
                .take_frame(timestamp, self.ils_frequency / 1e6)
            {
                return Some(Ok(frame));
            }
        }
    }
}
