//! I/Q source handling for DME: the pulses of a station or of aircraft, one
//! [`DmeFrame`] per window.

use std::io;
use std::path::Path;

use desperado::IqFormat;

use super::input::IqInput;
use crate::audio::{AudioOutput, DmeTone};
use crate::decoders::{DmeChannel, DmeFrame, DmeProcessor, DmeSide};
use crate::device_uri::is_device_uri;
use crate::timestamp_helpers::{resolve_file_start_unix, unix_now_seconds};

const DEFAULT_CHUNK_SAMPLES: usize = 262_144;

/// Iterator over the windows of one side of a DME channel. See the examples
/// for [a station](crate#dme-the-station) and [aircraft](crate#dme-the-aircraft).
pub struct DmeSource {
    source: IqInput,
    processor: DmeProcessor,
    /// Distance of the channel to the centre, Hz
    offset: f64,
    /// Time of the first sample; `None` for a device
    start: Option<f64>,
    audio: Option<(AudioOutput, DmeTone)>,
}

impl DmeSource {
    /// Open a recording or a device URI. The frequency of the `side` wanted,
    /// [`DmeChannel::frequency_mhz`], must be within the band received.
    #[allow(clippy::too_many_arguments)]
    pub fn new<P: AsRef<Path>>(
        path: P,
        sample_rate: u32,
        format: IqFormat,
        channel: DmeChannel,
        side: DmeSide,
        center_freq_mhz: f64,
        window_seconds: f64,
        morse_window_seconds: f64,
    ) -> io::Result<Self> {
        let path = path.as_ref();
        let source = IqInput::open(
            path,
            (center_freq_mhz * 1e6).round() as u32,
            sample_rate,
            DEFAULT_CHUNK_SAMPLES,
            format,
        )?;
        let start = if is_device_uri(&path.to_string_lossy()) {
            None
        } else {
            Some(match source.start_unix() {
                Some(start) => start,
                None => resolve_file_start_unix(path)?,
            })
        };
        Ok(Self {
            source,
            processor: DmeProcessor::new(
                channel,
                side,
                sample_rate,
                window_seconds,
                morse_window_seconds,
            ),
            offset: (channel.frequency_mhz(side) - center_freq_mhz) * 1e6,
            start,
            audio: None,
        })
    }

    /// Play the station's ident.
    pub fn set_audio_output(&mut self, audio: AudioOutput) {
        self.audio = Some((audio, DmeTone::default()));
    }
}

impl Iterator for DmeSource {
    type Item = io::Result<DmeFrame>;

    fn next(&mut self) -> Option<Self::Item> {
        loop {
            // A chunk may hold several windows
            let start = self
                .start
                .unwrap_or_else(|| unix_now_seconds() - self.processor.elapsed());
            if let Some(frame) = self.processor.take_frame(start) {
                return Some(Ok(frame));
            }
            let samples = match self.source.next()? {
                Ok(samples) if samples.is_empty() => return None,
                Ok(samples) => samples,
                Err(e) => return Some(Err(e)),
            };
            let envelope = self.processor.push(&samples, self.offset);
            if let Some((output, tone)) = &mut self.audio
                && let Err(e) = output.write(&tone.process(&envelope))
            {
                return Some(Err(e));
            }
        }
    }
}
