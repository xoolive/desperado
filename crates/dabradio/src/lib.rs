//! DAB and DAB+ receiver: the services of a multiplex, their sound, titles and
//! pictures.
//!
//! It is both a library and a command, `dabradio`. They read recordings (gqrx
//! `.raw`, raw I/Q, `.zst`) and SDRs (`rtlsdr://`, `airspy://`, `soapy://`…).
//!
//! | I want | Command | Library |
//! |--------|---------|---------|
//! | [the services of a channel](#the-services-of-a-channel) | `-c 12A --list` | [`DabReceiver::ensemble`] |
//! | [to listen to one](#listening-to-a-service) | `--service FIP` | [`DabReceiver::select_service_label`] |
//! | [what it plays, and its pictures](#titles-and-pictures) | `--slideshow DIR` | [`DabOutput::dls`], [`DabOutput::slides`] |
//! | [a dashboard](#the-dashboard) | `--tui` | |
//! | [to keep the sound](#keeping-the-sound) | `--wav out.wav` | [`DabOutput::audio`] |
//! | [to know how well it is received](#the-quality-of-the-reception) | | [`DabReceiver::quality`] |
//! | [the frequency of a channel](#channels) | `--list-channels` | [`receiver::channels`] |
//!
//! The sample rate, the centre and the format come from the names of gqrx and
//! `rtl_sdr` recordings; for other files, give them if they are not 2.048 MS/s
//! as `cu8`, centred on the channel:
//!
//! ```bash
//! dabradio samples.iq -c 12A --sample-rate 2400000 --center-freq 224000000 --format cf32 --list
//! ```
//!
//! # The services of a channel
//!
//! ```bash
//! dabradio rtlsdr:// -c 12A --list
//! dabradio rtlsdr_20260313_222721_223936000_2048000_cu8.iq -c 12A --list --json | jq .services
//! ```
//!
//! The library takes chunks of I/Q from any source. The names of the services
//! come little by little, within a few seconds:
//!
//! ```no_run
//! use dabradio::DabReceiver;
//! use dabradio::constants::channel_frequency;
//! use desperado::{IqFormat, IqSource};
//!
//! let channel = channel_frequency("12A").expect("a Band III channel");
//! let rate = 2_048_000;
//! let source = IqSource::from_file(
//!     "rtlsdr_20260313_222721_223936000_2048000_cu8.iq",
//!     channel, // the centre of the recording, Hz
//!     rate,
//!     65_536, // samples per chunk
//!     IqFormat::Cu8,
//! )?;
//! let mut receiver = DabReceiver::new(rate, f64::from(channel), f64::from(channel))?;
//! for chunk in source {
//!     if receiver.process(&chunk?).ensemble_changed {
//!         for service in &receiver.ensemble().services {
//!             println!("0x{:04X} {}", service.sid, service.label);
//!         }
//!     }
//! }
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! For an SDR, only the source changes:
//!
//! ```no_run
//! use desperado::{DeviceConfig, IqSource};
//!
//! # #[cfg(feature = "cli")]
//! let config: DeviceConfig = "rtlsdr://0?freq=223.936M&rate=2.048M&gain=29.7".parse()?;
//! # #[cfg(feature = "cli")]
//! let source = IqSource::from_device_config(config)?;
//! # Ok::<(), desperado::Error>(())
//! ```
//!
//! # Listening to a service
//!
//! By its name, or its identifier:
//!
//! ```bash
//! dabradio rtlsdr:// -c 12A --service "FRANCE CULTURE"
//! dabradio rtlsdr:// -c 12A --service 0xF202
//! ```
//!
//! ```no_run
//! # let source: Vec<Vec<num_complex::Complex<f32>>> = Vec::new();
//! # fn play(_: &[f32]) {}
//! let mut receiver = dabradio::DabReceiver::new(2_048_000, 223.936e6, 223.936e6)?;
//! receiver.select_service_label("FRANCE CULTURE");
//! for chunk in source {
//!     // 48 kHz, left and right interleaved
//!     play(&receiver.process(&chunk).audio);
//! }
//! # Ok::<(), String>(())
//! ```
//!
//! One service is decoded at a time; [`DabReceiver::select_service`] goes to
//! another.
//!
//! # Titles and pictures
//!
//! The titles are printed as they come. The pictures go to a directory, which
//! must exist:
//!
//! ```bash
//! mkdir slides
//! dabradio rtlsdr:// -c 12A --service FIP --slideshow slides
//! ```
//!
//! ```no_run
//! # let mut receiver = dabradio::DabReceiver::new(2_048_000, 223.936e6, 223.936e6)?;
//! # let chunk = Vec::new();
//! let output = receiver.process(&chunk);
//! if let Some(title) = &output.dls {
//!     println!("{title}");
//! }
//! for slide in &output.slides {
//!     println!("{} ({} bytes)", slide.content_type, slide.data.len());
//! }
//! # Ok::<(), String>(())
//! ```
//!
//! # The dashboard
//!
//! Services, titles, pictures and a waterfall, with the mouse to choose:
//!
//! ```bash
//! dabradio rtlsdr:// -c 12A --tui
//! ```
//!
//! # Keeping the sound
//!
//! ```bash
//! # Decoded
//! dabradio rtlsdr:// -c 12A --service FIP --wav fip.wav --no-audio
//! # As received, before the audio decoder
//! dabradio rtlsdr:// -c 12A --service FIP --output fip.bin --no-audio
//! ```
//!
//! # The quality of the reception
//!
//! [`DabReceiver::has_sync`] tells whether the channel is there, and
//! [`DabQuality`] how much of it is decoded: `fic` for the description of the
//! services, `audio` for the one chosen, both near 1 on a good signal.
//!
//! # Channels
//!
//! ```bash
//! dabradio --list-channels
//! ```
//!
//! ```
//! use dabradio::{constants::channel_frequency, receiver::nearest_channel};
//!
//! assert_eq!(channel_frequency("12A"), Some(223_936_000));
//! assert_eq!(nearest_channel(223.9e6).0, "12A");
//! ```
//!
//! # Without the command
//!
//! Applications can leave out the terminal, the devices and the sound card:
//! `dabradio = { version = "…", default-features = false }`.

pub mod audio;
pub mod charsets;
pub mod constants;
pub mod dab_resampler;
pub mod fec;
pub mod fic;
pub mod msc;
pub mod ofdm;
pub mod pad;
pub mod receiver;

pub use receiver::{DabOutput, DabQuality, DabReceiver, DabService, Ensemble, Slide};
