# Changelog

## [Unreleased]

## [0.7.0] - 2026-12-31

### Added

- fmradio: the digital services next to an FM station, China Digital Radio (CDR, GY/T 268) and HD Radio (NRSC-5-D, FM hybrid), whichever is found. With `--tui`, they are shown with what they play, and `D` chooses one. `--digital PREFIX` writes the sound of each to a file, and `--digital-play SERVICE` plays one. `DigitalCompanion` adds this to an FM receiver. ([#81], [#83])
- fmradio: `cdr::CdrReceiver` and `cdr::DraDecoder` (DRA and DRA+, mono core): transmission mode 1, spectrum mode 9, QPSK and LDPC 3/4 only. ([#81])
- fmradio: `hd::HdReceiver` and `hd::HdSound`: HD1 to HD4 of modes MP1, MP2, MP3 and MP11, titles and station information. ([#83])
- desperado-ffi: these services, with `on_digital` (a new method listeners must implement) and `set_digital_service`. ([#81], [#83])
- fmradio, dabradio: `--tui` shows a waterfall of the captured band, an image in Ghostty and Kitty, coloured half blocks in other terminals. A click in it changes the station or the DAB channel; a click also chooses a service in dabradio, a digital service in fmradio. ([#84])
- dabradio: `-c` for `--channel`. `desperado::waterfall` (feature `tui`) draws it in any ratatui dashboard. ([#84])
- voracious: channel level and noise floor of each VOR, in dBFS (`level_dbfs`, `noise_floor_dbfs`; also in `voracious-ffi`). ([#82])
- voracious: reception quality of ILS localizers (`signal_quality`: SNR of the 90 and 150 Hz tones, sum of the modulation depths, spread of the DDM, clipping, level) and a `valid` indicator. ([#82])
- voracious: `--audio` plays the ident of an ILS from a WAV file (`WavIlsLocalizerSource::set_audio_output`). ([#82])
- voracious: ILS localizers in the receiver, along with VORs (`VorReceiver::start_with_localizers`, `add_localizer`, `ReceiverEvent::Localizer`; `MultiVorSource::add_localizer`, `take_frames`), and in `voracious-ffi` from I/Q, SDRs and WAV files, with the playback of their ident (`IlsObservation`, `ReceiverListener::on_localizer`, `start_localizer`). Applications must implement `on_localizer`. ([#82])
- voracious: DME (`--dme 98Y` or `--dme 115.15M`, `--dme-side`; `DmeSource`, `DmeProcessor`, `DmeChannel`): reception quality, pairs per second and Morse ident of a station, with its sound (`--audio`), or pulses of the aircraft that interrogate it. X and Y channels. ([#82])
- The bias tee of an RTL-SDR or an Airspy can be turned on or off while receiving: `IqAsyncSource::set_bias_tee`, `VorReceiver::set_bias_tee`, and `set_bias_tee` in `desperado-ffi` and `voracious-ffi`. `RtlSdrMessage` and `AirspyMessage` have a new variant, `BiasTee`. ([#86])
- rs-spy: `Airspy::rf_bias` reads whether the RF bias (bias tee) is on. ([#86])

### Changed

- **Breaking:** applications using the Swift bindings must implement `on_digital` (desperado-ffi) and `on_localizer` (voracious-ffi). ([#81], [#82])
- **Breaking:** an unknown option in a device URI, one without a value (`?bias_tee`), or a switch that is neither true nor false, is now an error. They were ignored without a word, so that `gian=12` left the gain automatic. `on`, `off`, `yes` and `no` are accepted for switches. ([#86])
- voracious: Morse playback (`--audio`, `audio::MorseMonitor`) follows the ident's tone with a 36 Hz wide filter instead of 80 Hz, and only lets through what stands out of the noise measured beside it for as long as a dot: silence between the idents. ([#82])
- voracious: `SignalQualityMetrics` and `IlsFrame` have new fields; `IlsSide` has a new variant, `Unknown`; `IlsLocalizerDemodulator::precompute_morse_envelope` becomes the function `ils_loc::ident_envelope`, and the constants of the former ILS channel filter are removed. ([#82])

### Fixed

- Airspy samples were at half scale, a full-scale signal at 0.5 instead of 1: clipping was hardly ever detected. Their levels rise by 6 dB, the SNR is unchanged. The tuner of an Airspy may still saturate before its ADC, around 0.75, which the clipping ratio shows little of. A clipped signal may exceed 1: saturate when converting to integers. ([#86])
- `airspy://` URIs: `bias_tee` and `serial` were ignored: an LNA powered through the coaxial cable stayed off, and the first Airspy was opened. ([#86])
- rs-spy, rs-rtl: the bias tee stayed on after the program ended. It is turned off when the device is closed. ([#86])
- `hackrf://` URIs: `lna_gain` and `vga_gain` (or `lna`, `vga`) were ignored, leaving the default gains. ([#86])
- voracious: `airspy://` URIs only took `gain` into account, not the gains of the stages. ([#86])
- dabradio: messages go to the standard error, no longer among the JSON of `--json` on the standard output. ([#82])
- voracious: `ddm` of ILS frames follows ICAO's definition, the difference of the modulation depths. It was divided by their sum: values were about 2.5 times too large for a nominal localizer, more for a weak modulation. `side` and `ddm_std` follow. For demodulated audio (WAV), which has no carrier, it is estimated from the nominal sum of the depths and flagged by the new `ddm_estimated` (`voracious::decoders::estimate_ddm`); the modulation depths, meaningless until now, too. ([#82])
- voracious: an ILS localizer that is not received is no longer reported as `OnCourse`, `Left` or `Right`, but `Unknown`. ([#82])
- voracious: the 90 and 150 Hz tones of an ILS received as I/Q are now separated. The former filter let the whole audio through: modulation depths were some 20 times too low, and the DDM could have the wrong sign. WAV files were not affected. ([#82])
- voracious: ILS localizers received as I/Q are decoded much further down in the noise, and up to 8 kHz off their nominal frequency. The channel filter was too short to filter anything at 1.8 MS/s; it is now followed by a search of the carrier, a ±1.5 kHz filter and synchronous detection (I/Q is demodulated by blocks of 0.09 s). ([#82])
- voracious: time of an ILS WAV named after its date and time without dashes (it was that of the decoding), and strong idents, which the removal of a residual carrier could erase. WAV files of an ILS must be at 48 kHz: others gave a wrong DDM. ([#82])
- voracious: ident of ILS localizers. In WAV files, the filter meant for 1020 Hz was centred on 166 Hz, because of rounded coefficients, and idents were read from the 150 Hz tone. Idents of 2 to 4 letters are now read whole, between two silences (`morse::decode_ils_ident`), when several thresholds agree; the decoder made for VORs rejected those ending with a short letter, such as `NSA` or `TBN`. ([#82])

### Dependencies

- Update `tinyaudio` to 2.0, `viuer` to 0.15, `base64` to 0.23, `oxideav-mp2` to 0.0.13, and all compatible versions (`rubato` 5.2, `nusb` 0.2.11, `tokio` 1.55, `zstd` 0.14.6).

## [0.6.0] - 2026-12-05

### Added

- Radio receivers as libraries, independent of the I/Q source, UI and audio output: `fmradio::FmReceiver` (demodulation, stereo, RDS, AGC, optional audio and raw MPX, live rate adjustment) with `find_stations` on a spectrum; `dabradio::DabReceiver` (synchronisation, ensemble and services, selection by SId or label, DAB+ and DAB audio, DLS and slides, quality counters); `voracious::receiver` (`VorChannels`, `MultiVorSource`, `VorReceiver`: several VORs from one I/Q stream, controlled while running). Examples: `fm_file`, `fm_scan`, `dab_file`, `live_receiver`. ([#62])
- `desperado::wav`: a streaming WAV writer (16-bit PCM or float), shared by fmradio, dabradio and voracious. ([#62])
- Seek and skip in recordings, a band spectrum for waterfalls, RTL-SDR selection by serial number. ([#62])
- `desperado-ffi` and `voracious-ffi` (not published): Swift bindings (UniFFI) for a radio session with FM and DAB playback, spectrum and station scans, and for VOR reception. ([#62])
- voracious: several VORs at once (`-v` repeatable), `--audio`, per-VOR `--jsonl/--wav/--iq` recordings; SI navigation frequencies (`-v 116M`); capture metadata inferred from file names, including RTL-SDR, `.raw.zst` and SDRIQ with timestamps. ([#62], [#78])
- Timestamped RTL-SDR and Airspy capture file names are recognised. ([#70])

### Changed

- The `fmradio` and `dabradio` binaries run on `FmReceiver` and `DabReceiver`. Output is unchanged (RDS, raw MPX, DAB lists, MSC output, slides and DLS identical on recordings; audio within one LSB), and decoding is faster: about 1.5× for FM, 3–4× for DAB. The #58/#59 queue, service-switch and shutdown behaviour is kept. ([#62])
- FM: mono output follows the stereo path with AGC, and no longer clips. ([#62])
- voracious: VOR channels isolated and decoded at their native rate; much faster multi-channel decimation. ([#62], [#77])

### Fixed

- fmradio: the RDS decoder's JSON output no longer grows without bound when not logged. ([#62])
- dabradio: the fine frequency is re-estimated after re-acquisition; a service selected by label starts in the frame where it is found. ([#62])
- voracious: quality metrics measured on the right signals, radial as a circular mean (no more 360° jumps), 9960 Hz SNR over the subcarrier's band, better Morse ident decoding and audible ident playback. ([#77], [#78], [#79])
- rs-spy: USB lifecycle. ([#71])

### Dependencies

- Add `hound`. Update `rubato` to 5.1.0, `clap` to 4.6.10, `async-compression` to 0.4.54 and `oxideav-mp2` to 0.0.11.

## [0.5.2] - 2026-11-09

### Added

- `desperado::capture::parse_capture_filename` recognises GQRX, SDRuno and rtl_sdr capture file names, including `.zst`-compressed ones, and returns the center frequency, sample rate, I/Q format and, when the name carries a full date and time, the UTC capture start. ([#68])
- `IqFormat` parsing accepts the spellings used by rtl_sdr, acarsdec and dumpvdl2 (`U8`, `S16`, `S16_LE`), GQRX (`fc`) and SoapySDR, case-insensitively. ([#68])
- `parse_si_value` accepts a trailing `Hz` unit, e.g. `131.725 MHz` or `12.5kHz`. ([#68])

### Changed

- fmradio and dabradio detect capture parameters through `desperado::capture`. Undated `rtlsdr_<freq>_<rate>_...` recordings are now auto-configured, and dabradio's `--format` accepts the same aliases. ([#68])

### Dependencies

- Update `tokio` to 1.54.1, `serde_json` to 1.0.154, `async-compression` to 0.4.51, `rubato` to 5.0.1, and `nusb` to 0.2.9.

## [0.5.1] - 2026-10-23

### Fixed

- Stop and join live SDR readers when FM and DAB receivers exit, including decoding-error paths and quit requests while input is idle. ([#58])
- Power down the RTL-SDR demodulator and ADCs after USB transfers finish, in addition to placing the tuner in standby. Cleanup attempts all shutdown steps even if an earlier step fails. ([#58])
- Prevent RTL-SDR, Airspy, and HackRF shutdown deadlocks when their sample queues are full. Normal reception retains lossless backpressure. ([#59])
- Make DAB service switching interrupt obsolete audio enqueueing, flush the previous station's playback queue, and re-prime playback for the selected service. Re-selecting the active service no longer resets playback. ([#59])
- Improve DAB TUI responsiveness by reducing shared-state lock contention, draining queued keyboard events, and avoiding unnecessary slideshow redraws. ([#59])

### Dependencies

- Update `zstd` to 0.14, `dirs` to 7, `oxideav-mp2` to 0.0.10, `async-compression` to 0.4.48, and `thiserror` to 2.0.21.

This patch release does not include HD Radio, FM WAV export, or the upcoming radio-library refactor.

[0.7.0]: https://github.com/xoolive/desperado/compare/v0.6.0...v0.7.0
[0.6.0]: https://github.com/xoolive/desperado/compare/v0.5.2...v0.6.0
[0.5.2]: https://github.com/xoolive/desperado/compare/v0.5.1...v0.5.2
[0.5.1]: https://github.com/xoolive/desperado/compare/v0.5.0...v0.5.1
[#58]: https://github.com/xoolive/desperado/pull/58
[#59]: https://github.com/xoolive/desperado/pull/59
[#68]: https://github.com/xoolive/desperado/pull/68
[#62]: https://github.com/xoolive/desperado/pull/62
[#70]: https://github.com/xoolive/desperado/pull/70
[#71]: https://github.com/xoolive/desperado/pull/71
[#77]: https://github.com/xoolive/desperado/pull/77
[#78]: https://github.com/xoolive/desperado/pull/78
[#79]: https://github.com/xoolive/desperado/pull/79
[#81]: https://github.com/xoolive/desperado/pull/81
[#82]: https://github.com/xoolive/desperado/pull/82
[#83]: https://github.com/xoolive/desperado/pull/83
[#84]: https://github.com/xoolive/desperado/pull/84
[#86]: https://github.com/xoolive/desperado/pull/86
