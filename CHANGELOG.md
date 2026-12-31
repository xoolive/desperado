# Changelog

## [Unreleased]

### Added

- fmradio: the digital services next to an FM station, China Digital Radio (CDR, GY/T 268) and HD Radio (NRSC-5-D, FM hybrid), whichever is found. With `--tui`, they are shown with what they play, and `D` chooses one. `--digital PREFIX` writes the sound of each to a file, and `--digital-play SERVICE` plays one. `DigitalCompanion` adds this to an FM receiver.
- fmradio: `cdr::CdrReceiver` and `cdr::DraDecoder` (DRA and DRA+, mono core): transmission mode 1, spectrum mode 9, QPSK and LDPC 3/4 only.
- fmradio: `hd::HdReceiver` and `hd::HdSound`: HD1 to HD4 of modes MP1, MP2, MP3 and MP11, titles and station information.
- desperado-ffi: these services, with `on_digital` (a new method listeners must implement) and `set_digital_service`.
- fmradio, dabradio: `--tui` shows a waterfall of the captured band, an image in Ghostty and Kitty, coloured half blocks in other terminals. A click in it changes the station or the DAB channel; a click also chooses a service in dabradio, a digital service in fmradio.
- dabradio: `-c` for `--channel`. `desperado::waterfall` (feature `tui`) draws it in any ratatui dashboard.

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
