//! FM broadcast receiver: stereo sound, RDS, and the digital services next to
//! a station (CDR in China, HD Radio in the Americas).
//!
//! It is both a library and a command, `fmradio`. They read recordings (gqrx
//! `.raw`, raw I/Q, `.zst`) and SDRs (`rtlsdr://`, `airspy://`, `soapy://`…).
//!
//! | I want | Command | Library |
//! |--------|---------|---------|
//! | [to listen to a station](#listening-to-a-station) | `-c 103.5M` | [`FmReceiver`] |
//! | [its name and what it plays](#rds) | `-v` | [`RdsInfo`] |
//! | [a dashboard](#the-dashboard) | `--tui` | |
//! | [to keep the sound](#keeping-the-sound) | `--wav out.wav` | [`FmOutput::audio`] |
//! | [another program to decode the RDS](#the-multiplex-for-another-decoder) | `--raw-out` | [`FmOutput::mpx`] |
//! | [the digital services](#digital-services-cdr-hd-radio) | `--digital out` | [`DigitalCompanion`] |
//! | [the stations of the band](#finding-the-stations) | | [`find_stations`] |
//!
//! The sample rate, the centre and the format come from the names of gqrx and
//! `rtl_sdr` recordings; for other files, give them. `--offset-freq` is the
//! distance of the station to the centre, in Hz:
//!
//! ```bash
//! fmradio samples.iq -c 105.1M -s 1024000 --format cu8 --offset-freq 0
//! ```
//!
//! # Listening to a station
//!
//! ```bash
//! fmradio rtlsdr:// -c 103.5M
//! fmradio airspy:// -c 103.5M
//! # A recording: the station at its centre, then another one in its band
//! fmradio gqrx_20260728_230507_106100000_1024000_fc.raw.zst
//! fmradio gqrx_20260728_230507_106100000_1024000_fc.raw.zst -c 106.4M
//! ```
//!
//! `--mono` helps with a weak station, and `-g 30` sets the gain.
//!
//! The library takes chunks of I/Q from any source, and returns the sound at
//! 48 kHz, left and right interleaved:
//!
//! ```no_run
//! use desperado::{IqFormat, IqSource};
//! use fmradio::FmReceiver;
//! # fn play(_: &[f32]) {}
//!
//! let (center, rate) = (106_100_000, 1_024_000);
//! let source = IqSource::from_file(
//!     "gqrx_20260728_230507_106100000_1024000_fc.raw.zst",
//!     center,
//!     rate,
//!     65_536, // samples per chunk
//!     IqFormat::Cf32,
//! )?;
//! let mut receiver = FmReceiver::new(rate, f64::from(center), 106.4e6);
//! for chunk in source {
//!     let output = receiver.process(&chunk?);
//!     play(&output.audio);
//! }
//! # Ok::<(), desperado::Error>(())
//! ```
//!
//! For an SDR, only the source changes; it is tuned next to the station, whose
//! spectrum would otherwise hold the receiver's DC spike:
//!
//! ```no_run
//! use desperado::{DeviceConfig, IqSource};
//!
//! let config: DeviceConfig = "rtlsdr://0?freq=103.7M&rate=1.024M&gain=auto".parse()?;
//! let source = IqSource::from_device_config(config)?;
//! # Ok::<(), desperado::Error>(())
//! ```
//!
//! # RDS
//!
//! With `-v`, the groups received are printed as JSON among the messages of
//! the standard error:
//!
//! ```bash
//! fmradio rtlsdr:// -c 103.5M -v --no-audio
//! ```
//!
//! ```no_run
//! # let mut receiver = fmradio::FmReceiver::new(1_024_000, 106.1e6, 106.1e6);
//! # let chunk = Vec::new();
//! let output = receiver.process(&chunk);
//! if let Some(rds) = output.rds {
//!     println!("{:?}: {:?}", rds.station, rds.radio_text);
//! }
//! ```
//!
//! # The dashboard
//!
//! The station, its RDS and a waterfall of the band, in which a click goes to
//! the station there:
//!
//! ```bash
//! fmradio rtlsdr:// -c 103.5M --tui
//! ```
//!
//! # Keeping the sound
//!
//! ```bash
//! fmradio gqrx_20260728_230507_106100000_1024000_fc.raw.zst --wav out.wav --no-audio
//! ```
//!
//! # The multiplex, for another decoder
//!
//! `--raw-out` writes the demodulated signal, 16 bits per sample, on the
//! standard output, for example for [redsea](https://github.com/windytan/redsea):
//!
//! ```bash
//! fmradio rtlsdr:// -c 103.5M --raw-out --resample-out 171000 | redsea -r 171000
//! ```
//!
//! In the library, set [`FmReceiver::mpx_enabled`].
//!
//! # Digital services: CDR, HD Radio
//!
//! `--digital` writes the sound of each service next to the station to a file
//! of its own (`beijing-701.wav`, `orlando-HD1.wav`…), and `--digital-play`
//! plays one. At least 400 kS/s are needed around the station:
//!
//! ```bash
//! fmradio gqrx_20260728_230507_106100000_1024000_fc.raw.zst --digital beijing --digital-play 703
//! fmradio rtlsdr:// -c 106.7M --digital orlando --digital-play HD2
//! ```
//!
//! [`DigitalCompanion`] looks for either system beside an [`FmReceiver`], with
//! the same samples:
//!
//! ```no_run
//! use fmradio::DigitalCompanion;
//! # let source: Vec<Vec<num_complex::Complex<f32>>> = Vec::new();
//! # fn play(_: &[f32]) {}
//!
//! let mut companion = DigitalCompanion::new(1_024_000, 106.1e6, 106.1e6)
//!     .expect("the band holds what is around the station");
//! for chunk in source {
//!     let output = companion.process(&chunk);
//!     if let Some(reception) = companion.reception() {
//!         for service in &reception.services {
//!             println!("{}", reception.system.service_name(service.id));
//!         }
//!         // The first one, in place of FM
//!         companion.select_service(reception.services.first().map(|s| s.id));
//!     }
//!     if let Some(audio) = output.audio {
//!         play(&audio);
//!     }
//! }
//! ```
//!
//! [`CdrReceiver`] and [`HdReceiver`] give access to one system alone.
//!
//! # Finding the stations
//!
//! From the spectrum of a recording or of a tuned SDR. The `fm_scan` example
//! also waits for their RDS names:
//!
//! ```bash
//! cargo run --release -p fmradio --example fm_scan -- gqrx_20260730_053648_106800000_1800000_fc.raw.zst
//! ```
//!
//! ```
//! use fmradio::{FmBand, find_stations};
//!
//! // Power in dB, from the lowest frequency to the highest: 1 MHz around 100 MHz
//! let mut power = vec![-80.0; 1000];
//! power[620..780].fill(-40.0);
//!
//! let stations = find_stations(&power, 100e6, 1_000_000, &FmBand::WORLD, 0.8);
//! assert_eq!(stations.len(), 1);
//! assert_eq!(stations[0].frequency_hz, 100.2e6);
//! ```

pub mod cdr;
mod codec;
pub mod digital;
pub mod fm;
pub mod hd;
pub mod rds;
pub mod receiver;
pub mod resampler;
pub mod scan;

// Re-export main types for convenience
pub use cdr::CdrReceiver;
pub use digital::DigitalCompanion;
pub use fm::{DeemphasisFilter, PhaseExtractor};
pub use hd::HdReceiver;
pub use rds::{RdsDecoder, RdsParser, RdsResamplerCustom, StereoDecoderPLL};
pub use receiver::{FmOutput, FmReceiver, RdsInfo};
pub use resampler::AdaptiveResampler;
pub use scan::{Candidate, FmBand, find_stations};
