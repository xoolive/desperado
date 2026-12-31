//! Decoder of aviation navigation signals: VOR, ILS localizers and DME.
//!
//! It is both a library and a command, `voracious`, which prints one line of
//! JSON per window. They read recordings (gqrx `.raw`, `.sdriq`, raw I/Q, WAV
//! audio) and SDRs (`rtlsdr://`, `airspy://`, `soapy://`…).
//!
//! | I want | Command | Library |
//! |--------|---------|---------|
//! | [my bearing from a VOR](#vor-the-radial) | `-v 116M` | [`VorSource`], [`WavVorSource`] |
//! | [several VORs at once](#several-vors-from-one-capture) | `-v 115.1M -v 115.3M` | [`MultiVorSource`] |
//! | [my deviation from a runway's axis](#ils-the-deviation-from-the-axis) | `--ils-freq 110.7M` | [`IlsLocalizerSource`], [`WavIlsLocalizerSource`] |
//! | [the ident of a DME, and how well it is received](#dme-the-station) | `--dme 98Y` | [`DmeSource`] |
//! | [how busy a DME is](#dme-the-aircraft) | `--dme 98Y --dme-side aircraft` | [`DmeSource`] |
//! | [to hear a Morse ident](#hearing-the-ident) | `--audio` | [`AudioOutput`](audio::AudioOutput) |
//! | [to keep the signal of each VOR](#keeping-the-signal) | `--jsonl`, `--wav`, `--iq` | [`DumpOptions`] |
//! | [to control a receiver while it runs](#a-receiver-controlled-while-it-runs) | | [`VorReceiver`] |
//!
//! Frequencies are written `116M`, `115.15M`, or as bare MHz. The sample rate
//! and the centre come from the names of gqrx recordings; for other files,
//! give them, with the format:
//!
//! ```bash
//! voracious samples.iq -v 114.85M --center-freq 114.647M --sample-rate 1.8M --format cu8
//! ```
//!
//! # VOR: the radial
//!
//! ```bash
//! # A recording, then an RTL-SDR
//! voracious gqrx_20251107_182558_116000000_1800000_fc.raw -v 116M
//! voracious rtlsdr:// -v 116M
//! # The audio of a receiver in AM mode
//! voracious gqrx_20251107_182558_116000000.wav -v 116M
//! ```
//!
//! ```no_run
//! use voracious::{IqFormat, VorSource};
//!
//! let source = VorSource::new(
//!     "gqrx_20251107_182558_116000000_1800000_fc.raw",
//!     1_800_000, // samples per second
//!     IqFormat::Cf32,
//!     116.0, // the VOR, MHz
//!     116.0, // the centre of the recording, MHz
//!     3.0,   // one radial per 3 s
//!     15.0,  // seconds of audio kept to read the ident
//!     false,
//! )?;
//! for radial in source {
//!     let radial = radial?;
//!     println!("{:.1}° {:?}", radial.radial_deg, radial.ident);
//! }
//! # Ok::<(), std::io::Error>(())
//! ```
//!
//! [`SignalQualityMetrics`](decoders::SignalQualityMetrics) tells whether to
//! trust a radial.
//!
//! ## Several VORs from one capture
//!
//! All those within the band received are decoded from the same samples:
//!
//! ```bash
//! voracious rtlsdr:// -v 115.1M -v 115.3M
//! ```
//!
//! ```no_run
//! use voracious::{DumpOptions, MultiVorSource, ReceiverConfig};
//!
//! let config = ReceiverConfig::new("rtlsdr://", 1_800_000, 115.2);
//! let mut source = MultiVorSource::open(&config)?;
//! source.add_vor(115.1, DumpOptions::none())?;
//! source.add_vor(115.3, DumpOptions::none())?;
//! for radial in source {
//!     let radial = radial?;
//!     println!("{} MHz: {:.1}°", radial.frequency_mhz, radial.radial_deg);
//! }
//! # Ok::<(), std::io::Error>(())
//! ```
//!
//! # ILS: the deviation from the axis
//!
//! ```bash
//! voracious gqrx_20260330_120000_110700000_1800000_fc.raw --ils-freq 110.7M
//! voracious rtlsdr:// --ils-freq 110.7M --window 1
//! ```
//!
//! The deviation, `ddm`, is positive on the left of the axis, and 0.155 at
//! the needle's full scale. It means nothing unless the frame is `valid`:
//!
//! ```no_run
//! use voracious::{IlsLocalizerSource, IqFormat};
//!
//! let source = IlsLocalizerSource::new(
//!     "gqrx_20260330_120000_110700000_1800000_fc.raw",
//!     1_800_000,
//!     IqFormat::Cf32,
//!     110.7, // the localizer, MHz
//!     110.7, // the centre of the recording, MHz
//!     1.0,
//!     15.0,
//!     false,
//! )?;
//! for frame in source {
//!     let frame = frame?;
//!     if frame.valid {
//!         println!("{:+.3} {:?} {:?}", frame.ddm, frame.side, frame.ident);
//!     }
//! }
//! # Ok::<(), std::io::Error>(())
//! ```
//!
//! From a WAV ([`WavIlsLocalizerSource`]), at 48 kHz, the scale of `ddm` is
//! approximate: see [`decoders::estimate_ddm`].
//!
//! # DME: the station
//!
//! A DME is given by its channel, or by the frequency of the VOR or ILS it
//! goes with. It sends elsewhere, between 962 and 1213 MHz, which an SDR is
//! tuned to by itself:
//!
//! ```bash
//! voracious "rtlsdr://0?rate=2.4M&gain=20" --dme 98Y
//! voracious "rtlsdr://0?rate=2.4M&gain=20" --dme 115.15M
//! ```
//!
//! ```
//! use voracious::decoders::{DmeChannel, DmeSide};
//!
//! let channel: DmeChannel = "98Y".parse()?;
//! assert_eq!(channel.vhf_mhz(), Some(115.15));
//! assert_eq!(channel.frequency_mhz(DmeSide::Ground), 1059.0);
//! assert_eq!(channel.frequency_mhz(DmeSide::Aircraft), 1122.0);
//! # Ok::<(), String>(())
//! ```
//!
//! ```no_run
//! use voracious::decoders::{DmeChannel, DmeSide};
//! use voracious::{DmeSource, IqFormat};
//!
//! let source = DmeSource::new(
//!     "gqrx_20251107_183809_1194000000_1800000_fc.raw",
//!     1_800_000, // at least 1 MS/s
//!     IqFormat::Cf32,
//!     DmeChannel::from_vhf(116.0).expect("a channel goes with 116 MHz"),
//!     DmeSide::Ground,
//!     1194.0, // the centre of the recording, MHz
//!     1.0,
//!     45.0, // the ident is sent every 40 s at most
//! )?;
//! for frame in source {
//!     let frame = frame?;
//!     if frame.valid {
//!         println!("{:?}: {} pairs/s", frame.ident, frame.pairs_per_second);
//!     }
//! }
//! # Ok::<(), std::io::Error>(())
//! ```
//!
//! There is no distance: it takes the time from an interrogation to its
//! reply. The bearing of a TACAN is not decoded.
//!
//! # DME: the aircraft
//!
//! Aircraft interrogate the station 63 MHz away from its replies. They send
//! no identifier: a frame describes all those received together.
//!
//! ```bash
//! voracious "rtlsdr://0?rate=2.4M&gain=40" --dme 98Y --dme-side aircraft
//! ```
//!
//! For a recording, the side follows from its centre.
//!
//! # Hearing the ident
//!
//! ```bash
//! voracious rtlsdr:// -v 115.1M -v 115.3M --audio 115.3M
//! voracious rtlsdr:// --ils-freq 110.7M --audio
//! voracious "rtlsdr://0?rate=2.4M&gain=20" --dme 98Y --audio
//! ```
//!
//! Each source has a `set_audio_output`:
//!
//! ```no_run
//! use voracious::{WavVorSource, audio::AudioOutput};
//!
//! let mut source = WavVorSource::new("vor.wav", 116.0, 3.0, 15.0, false)?;
//! // `true`: played at its own pace, not as fast as it is read
//! source.set_audio_output(AudioOutput::open(48_000, true)?);
//! for radial in source {
//!     println!("{:?}", radial?.ident);
//! }
//! # Ok::<(), std::io::Error>(())
//! ```
//!
//! # Keeping the signal
//!
//! For VORs, received as I/Q: their radials, audio, or the I/Q around them,
//! which can be decoded again.
//!
//! ```bash
//! voracious rtlsdr:// -v 115.1M -v 115.3M --jsonl kept --wav kept --iq kept
//! ```
//!
//! # A receiver controlled while it runs
//!
//! For applications: VORs and localizers are added and removed, the gain and
//! the tuning changed, without stopping. In Swift, see `voracious-ffi`.
//!
//! ```no_run
//! use voracious::{DumpOptions, ReceiverConfig, ReceiverEvent, VorReceiver};
//!
//! let config = ReceiverConfig::new("rtlsdr://", 1_800_000, 110.4);
//! let vors = vec![(110.0, DumpOptions::none())];
//! let localizers = vec![(110.7, 1.0)]; // MHz, seconds per frame
//! let receiver =
//!     VorReceiver::start_with_localizers(config, vors, localizers, |event| match event {
//!         ReceiverEvent::Radial(radial) => println!("{:.1}°", radial.radial_deg),
//!         ReceiverEvent::Localizer(frame) if frame.valid => println!("{:+.3}", frame.ddm),
//!         _ => {}
//!     })?;
//! receiver.add_vor(110.2, DumpOptions::none())?;
//! receiver.set_gain(desperado::Gain::Manual(30.0))?;
//! std::thread::sleep(std::time::Duration::from_secs(60));
//! receiver.stop();
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

pub mod audio;
pub mod decoders;
pub mod device_uri;
pub mod dsp_utils;
pub mod receiver;
pub mod sdriq;
pub mod sources;
pub mod timestamp_helpers;

pub use decoders::{
    VorDemodulator, VorRadial,
    error::{Error, Result},
};
pub use desperado::IqFormat;
pub use receiver::{
    DumpOptions, MultiVorSource, ReceiverConfig, ReceiverEvent, VorChannels, VorReceiver,
};
pub use sources::iq::{DmeSource, IlsLocalizerSource, VorSource};
pub use sources::wav::{WavIlsLocalizerSource, WavVorSource};
