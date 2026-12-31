# fmradio

A high-performance FM radio demodulator and RDS (Radio Data System) decoder in pure Rust. Supports multiple SDR backends (RTL-SDR, Airspy, SoapySDR) and real-time audio output with integrated RDS data extraction.

![fmradio screenshot](fmradio.png)

## Overview

`fmradio` is a complete FM broadcasting receiver with:

- **FM Demodulation:** Phase-locked loop (PLL) based FM detection
- **Stereo Decoding:** 19 kHz pilot + 38 kHz subcarrier for L/R separation
- **RDS Decoding:** Full-featured RDS group parser (9 of 32 group types implemented)
- **Multiple Backends:** RTL-SDR, Airspy, and SoapySDR (with fallback to file/pipe input)
- **Audio Output:** Direct playback via system audio, or a WAV file
- **RDS as JSON:** The groups received, among the messages of `-v`

## Features

- **Real-time FM Reception:** Tune any FM frequency (88.0–108.0 MHz)
- **Stereo Audio:** Automatic L/R channel decoding
- **RDS Data:** Station name, song metadata (RadioText), time/date, program type
- **Low Latency:** <100 ms audio-to-output latency on modern hardware
- **Pipe-friendly:** Output the raw multiplex for `redsea`
- **Cross-platform:** Runs on Linux, macOS, Windows (with WinUSB drivers)

## Installation

### Requirements

- libusb (for RTL-SDR/Airspy backends)
- Audio output library (ALSA on Linux, CoreAudio on macOS, WinMM on Windows)

### Build

```bash
# Default: RTL-SDR + Airspy support
cargo build --release -p fmradio

# With SoapySDR backend (optional)
cargo build --release -p fmradio --features soapy
```

## Usage

### Basic FM Listening

Listen to stereo FM on 103.5 MHz with RTL-SDR:

```bash
cargo run --release -p fmradio -- rtlsdr:// -c 103.5M
```

Keep the sound of a recording, without playing it:

```bash
cargo run --release -p fmradio -- recording.iq -c 103.5M -s 1024000 --offset-freq 0 --wav out.wav --no-audio
```

The rate, centre and format of gqrx and `rtl_sdr` recordings come from their names.

### Airspy Backend

```bash
cargo run --release -p fmradio -- airspy:// -c 99.1M
```

### RDS

With `-v`, the RDS groups are printed as JSON among the messages of the standard error:

```bash
cargo run --release -p fmradio -- rtlsdr:// -c 98.1M -v --no-audio
```

### Dashboard

`--tui` shows the station, its RDS and a waterfall of the captured band. The waterfall is an image in terminals with the Kitty graphics protocol (Ghostty, Kitty), and coloured half blocks elsewhere, tmux included. It takes the rows the statistics leave: 29 rows show all of it, 24 a shorter one.

A click in the waterfall goes to the station there: a device retunes, a recording stays within its band. With the mouse in use, most terminals select text with Shift held.

### Digital services next to a station (CDR, HD Radio)

Some FM stations carry digital sidebands: China Digital Radio (GY/T 268) in China, HD Radio (NRSC-5) in the Americas. With `--tui`, both are looked for next to the station; the services found are shown with what they play, and `D` goes from FM to each of them and back; a click chooses one.

`--digital` writes the sound of each service to its own file, and prints the reception quality and what the station tells about itself:

```bash
cargo run --release -p fmradio -- gqrx_20260728_230507_106100000_1024000_fc.raw.zst --digital beijing --digital-play 703
cargo run --release -p fmradio -- gqrx_20260916_220902_106800000_2400000_fc.raw.zst -c 106.7M --digital orlando --digital-play HD2
```

400 kS/s or more are needed around the station.

- CDR: `beijing-701.wav` (48 kHz stereo) and `beijing-701.dra` (as received: DRA audio, GB/T 22726, with its DRA+ extension). The first second is mono and muffled, until the extension's header comes. Supported: transmission mode 1, spectrum mode 9, QPSK, LDPC 3/4. Programme names, if any, are in the electronic service guide, which is detected but not decoded.
- HD Radio: `orlando-HD1.wav` (44.1 kHz stereo) and so on. The first second is muffled too. Supported: FM hybrid modes MP1, MP2, MP3 and MP11; not the all-digital modes, nor data services.

### Band Scan

The `fm_scan` example finds the stations of a recording's band on its spectrum, then waits for their RDS names, all listened to at once. The second argument is the country, for the channels of its band:

```bash
cargo run --release -p fmradio --example fm_scan -- gqrx_20260730_053648_106800000_1800000_fc.raw.zst CN
```

In an application, see `find_stations`.

### Pipe to redsea (External RDS Decoder)

Output raw MPX signal for comparison with reference implementation:

```bash
cargo run --release -p fmradio -- rtlsdr:// -c 103.5M --raw-out --resample-out 228000 | \
  redsea -r 228000
```

## Architecture

### Signal Processing Pipeline

```
Input (6 MSps)
  ↓
[AGC] → Automatic gain control
  ↓
[NCO + PLL] → Carrier recovery & frequency lock
  ↓
[FM Demod] → Phase extraction
  ↓
[Stereo Decoder] → L/R channel separation (19k pilot detection)
  ↓
[RDS Extractor] → 57 kHz subcarrier → Symbol sync → Biphase decode
  ↓
[Audio Resample] → 48 kHz PCM out | [RDS Parser] → JSON out
```

### RDS Implementation

- **Symbol Sync:** Polyphase filterbank (liquid-dsp compatible)
- **Clock Recovery:** NCO-based PLL with adaptive bandwidth
- **Biphase Decoding:** Clock polarity detection + FEC correction
- **Group Parsing:** 9 of 32 RDS group types fully implemented
  - **Complete:** 0A/0B (PS), 1A (PIN), 2A/2B (RadioText), 4A (Clock), 10A (PTYN)
  - **Partial:** 3A (ODA), 14A (EON)

## Examples

### Example 1: Listen and Log

Listen to 99.1 MHz and save RDS data to a file:

```bash
# Press Ctrl+C to stop
cargo run --release -p fmradio -- rtlsdr:// -c 99.1M -v 2> rds.log
```

### Example 2: Headless Monitoring

Monitor RDS with no audio playback:

```bash
cargo run --release -p fmradio -- rtlsdr:// -c 98.1M -v --no-audio
```

## Testing

Run the full test suite:

```bash
cargo test -p fmradio
```

Run with live FM signal (manual verification):

1. Tune to a strong local station
2. Verify station name, song title, and time appear in RDS output
3. Compare with external decoders (e.g., `redsea`)

## Integration & External Tools

### With redsea (Reference RDS Decoder)

```bash
fmradio rtlsdr:// -c 103.5M --raw-out --resample-out 171000 | redsea -r 171000
```

### With ffmpeg

```bash
fmradio recording.iq -c 103.5M --wav output.wav --no-audio
ffmpeg -i output.wav output.mp3
```

## Troubleshooting

### No Audio Output

- Check source URI/path is correct and device is connected
- Try `--mono` if stereo causes issues
- Verify gain with `-g auto` or manual value

### RDS Data Not Appearing

- Weak signal? Try increasing gain: `-g 50` (RTL-SDR)
- Some stations broadcast incomplete RDS groups
- RDS groups are only printed with `-v`, or shown by `--tui`

### USB Device Not Found

- **Linux:** Install udev rules for your device
- **Windows:** Use Zadig to install WinUSB drivers
- **macOS:** libusb usually works out of the box

## Performance

On a modern CPU:

- **CPU:** ~15–25% single-core (RTL-SDR @ 2.4 MSps)
- **Memory:** ~50 MB (includes audio buffers)
- **Latency:** ~100 ms (tuning to audio output)

## References

- **RDS Standard:** IEC 62106
- **FM Modulation:** ITU-R BS.412
- **Redsea:** Reference C++ implementation - [GitHub](https://github.com/windytan/redsea)
- **liquid-dsp:** DSP library - [GitHub](https://github.com/jgaeddert/liquid-dsp)

## License

See [`LICENSE`](../../LICENSE) in the repository root.

## Contributing

Bug reports and feature requests welcome! See the [project plan](../../plan.md) for the roadmap.
