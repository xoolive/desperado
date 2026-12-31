# Voracious - VOR, ILS and DME decoder

A Rust library and CLI tool for decoding the radio navigation signals used in aviation: VHF Omnidirectional Range (VOR), ILS localizers and DME.

## Features

- Decode VOR signals from I/Q sample files or live SDR devices
- Measure the deviation from the axis of an ILS localizer (DDM)
- Receive the pulses and the ident of a DME, or the interrogations of aircraft
- Extract VOR radial (bearing) using the VORtrack phase-tracking algorithm
- Decode the Morse station identifier (e.g. `KLO`, `ARL`)
- Signal quality metrics per window (SNR, clipping, lock quality, radial variance)
- JSON output for easy integration with `jq` or other tools

## VOR Signal Overview

VOR stations transmit on 108–117.95 MHz. The signal encodes the receiver's bearing to the station using two 30 Hz tones:

- A **reference** signal: FM-modulated on a 9960 Hz subcarrier, phase is fixed
- A **variable** signal: AM-modulated directly on the carrier, phase rotates with the antenna pattern

The bearing (radial) is the phase difference between the two 30 Hz components. Additionally, a Morse ident (three letters, ~1020 Hz tone) is transmitted every ~30 seconds.

## Installation

```bash
cargo build --release -p voracious
```

Without RTL-SDR or Airspy support:

```bash
cargo build --release -p voracious --no-default-features
```

## Usage

### Decode from a gqrx recording

gqrx filenames encode center frequency and sample rate. `voracious` infers them automatically:

```bash
voracious gqrx_20251107_182558_116000000_1800000_fc.raw --vor-freq 116
```

### Decode from any I/Q file

```bash
voracious samples.cf32 \
    --vor-freq 114.85 \
    --center-freq 114.647 \
    --sample-rate 1800000 \
    --format cf32 \
    --window 3.0
```

### Several VORs from one capture

Every VOR within the captured band can be decoded from the same samples:
repeat `-v`. All radials go to standard output, each line with its
`frequency_mhz`.

```bash
# BIG and OCK, 200 kHz apart, from one 384 kS/s recording
voracious sdriq_20201123_134336_115200000_384000_s24in32.sdriq -v 115.1M -v 115.3M
```

A VOR must lie within 0.47 × the sample rate of the centre, less the
channel's 20 kHz (1.8 MS/s: ±826 kHz). Live, without `--center-freq`, the
centre is placed between the VORs, and for an RTL-SDR at least 30 kHz from
any of them (its DC spike). `--audio` plays the first VOR's ident;
`--audio 115.3M` another.

### Keeping each VOR's signal

```bash
voracious rtlsdr:// -v 115.1M -v 115.3M --jsonl kept --wav kept --iq kept
```

| Flag | File, per VOR | Size |
|------|---------------|------|
| `--jsonl DIR` | `vor_<date>_<time>_<freq>.jsonl`: the radials, flushed line by line | ~100 kB/h |
| `--wav DIR` | `gqrx_<date>_<time>_<freq>.wav`: the AM audio, 32-bit float, ~48 kHz | ~700 MB/h |
| `--iq DIR` | `gqrx_<date>_<time>_<freq>_<rate>_fc.raw`: the I/Q around the VOR (channel filter at 22 kHz), at the channel rate (≥ 48 kS/s, the I/Q rate over an integer factor) | ~1.4 GB/h |

Times are UTC, of the first sample kept. Both the WAV and the I/Q read back
with `-v` and give the radials they were recorded with (same timestamps;
WAV identical, I/Q within a few tenths of a degree).

### Decode from a live SDR

```bash
# RTL-SDR (centre placed 30 kHz off the VOR, away from the DC spike)
voracious rtlsdr:// --vor-freq 114.85

# Airspy device 0
voracious airspy:// --vor-freq 116 --sample-rate 2500000

# SoapySDR with embedded tuning
voracious "soapy://driver=rtlsdr?freq=114.85M&rate=1.8M" --vor-freq 114.85
```

### Parameters

| Flag | Default | Description |
|------|---------|-------------|
| `--vor-freq` | – | VOR station frequency (`116M`, or bare MHz); repeat for several. One of this, `--ils-freq` and `--dme` is required |
| `--ils-freq` | – | ILS localizer frequency |
| `--dme` | – | DME or TACAN, by its channel (`98Y`) or the frequency of its VOR or ILS (`115.15M`) |
| `--dme-side` | auto | `ground` (or `up`): the station; `aircraft` (or `down`): interrogations |
| `--center-freq` | auto | SDR center frequency in MHz (inferred from gqrx filenames) |
| `--sample-rate` | 1800000 | Sample rate in Hz |
| `--format` | cf32 | I/Q format: `cu8`, `cs8`, `cs16`, `cf32` |
| `--window` | 3.0 | Radial calculation window in seconds |
| `--morse-window` | 15.0 | Audio buffer size for Morse decoding in seconds |
| `--debug-morse` | off | Include Morse decode attempt details in JSON output |
| `--audio [FREQ]` | off | Play the Morse ident of the ILS, of the DME, or of a VOR (the first, or FREQ) |
| `--jsonl`, `--wav`, `--iq` | off | Keep each VOR's radials, audio, I/Q in DIR (one directory) |

Feature flags (all enabled by default):

- `rtlsdr` — RTL-SDR device support
- `airspy` — Airspy HF+/Mini support
- `soapy` — SoapySDR support (requires system `libsoapysdr`)

### Output

One JSON line per radial window (default every 3 seconds):

```json
{
  "timestamp": 1762539961.05835,
  "radial_deg": 115.31,
  "frequency_mhz": 116.0,
  "signal_quality": {
    "clipping_ratio": "<1.82e-7",
    "snr_30hz_db": 36.89,
    "snr_9960hz_db": 15.7,
    "lock_quality": "9.72e-2",
    "radial_variance": "1.00e0",
    "level_dbfs": -16.18,
    "noise_floor_dbfs": -44.25
  },
  "ident": "ARL"
}
```

`timestamp` is a Unix timestamp in seconds (UTC, floating-point):
- For file inputs: `t0 + elapsed`, where `t0` comes from the gqrx filename, file creation time, or modification time (in that order).
- For live SDR: wall-clock time at output.

Pretty-print with human-readable timestamps:

```bash
voracious gqrx_20251107_182558_116000000_1800000_fc.raw --vor-freq 116 \
  | jq -c '.timestamp = (.timestamp | floor | strftime("%Y-%m-%d %H:%M:%S"))'
```

### Signal Quality Metrics

`signal_quality` contains raw per-window indicators. These are internal relative measures — compare across frames from the same run rather than to absolute thresholds.

| Field | Format | Meaning | Good | Bad |
|-------|--------|---------|------|-----|
| `clipping_ratio` | scientific string | Fraction of I/Q samples hitting the ADC ceiling | near `0` | `> 0.01` suggests gain overload |
| `snr_30hz_db` | float (dB) | SNR of the 30 Hz bearing tone | `10–40+ dB` | near `0` or negative |
| `snr_9960hz_db` | float (dB) | SNR of the 9960 Hz VOR subcarrier | `6–20+ dB` | near `0` or negative |
| `lock_quality` | scientific string, `0–1` | Phase coherence between variable and reference 30 Hz tones | near `1` | near `0` |
| `radial_variance` | scientific string, `0–1` | Short-term spread of recent radial outputs | near `0` (stable) | large (jittery) |
| `level_dbfs` | float (dBFS) | Mean power in the VOR's channel (I/Q inputs only) | well above the noise floor | near the noise floor |
| `noise_floor_dbfs` | float (dBFS) | Noise power over the ±11 kHz of a VOR (I/Q inputs only) | steady | rising with a constant gain: interference |

### ILS Localizer

```bash
voracious rtlsdr:// --ils-freq 110.7M --window 1

# With the sound of the ident
voracious rtlsdr:// --ils-freq 110.7M --window 1 --audio
```

Each frame tells whether the localizer was received (`valid`) and how, in its own `signal_quality`. Without a usable signal, `valid` is `false` and `side` is `Unknown`: `ddm` then means nothing. `valid` describes the reception; it is not a navigation flag.

`ddm` is the deviation as ICAO defines it, `m90 − m150` as a fraction of the carrier: positive on the left of the centreline, `0.155` at the needle's full scale.

Demodulated audio (WAV) has lost the carrier. `ddm`, `mod_90_pct` and `mod_150_pct` are then scaled to the nominal sum of the depths, 40 %, and `ddm_estimated` is `true`: the side and the crossing of the centreline are reliable, the scale is approximate.

| Field | Meaning | Good | Bad |
|-------|---------|------|-----|
| `snr_90hz_db`, `snr_150hz_db` | SNR of each tone, over the 10 Hz around it; `-30` when lost in the noise or unavailable | `> 15 dB` | the stronger one below `6 dB`: not valid |
| `modulation_sum_pct` | Sum of the two modulation depths (I/Q inputs only) | near the nominal `40` | below `10` or above `70`: not valid |
| `ddm_std` | Spread of the DDM within the window (0.2 s pieces): noise, multipath and movement | near `0` | large |
| `clipping_ratio` | Fraction of I/Q samples hitting the ADC ceiling (I/Q inputs only) | `0` | `> 0.01` |
| `level_dbfs` | Mean power in the channel (I/Q inputs only) | | |

### DME and TACAN

```bash
# The ident of the station, with its sound
voracious gqrx_20251107_183809_1194000000_1800000_fc.raw --dme 116.0 --window 1 --audio

# Live: the station, then the aircraft that interrogate it
voracious "rtlsdr://0?rate=2.4M&gain=20" --dme 98Y
voracious "rtlsdr://0?rate=2.4M&gain=20" --dme 98Y --dme-side aircraft
```

Aircraft and stations send on two frequencies, 63 MHz apart, neither of which is that of the VOR: channel 98Y (115.15 MHz) is 1059 MHz for the station and 1122 MHz for aircraft. The side is known from the centre of the recording. Give at least 1 MS/s.

A frame has the `channel`, the `side`, `pairs_per_second`, the `ident`, and `valid`: whether these are the pulses of a DME, not noise. There is no distance: it takes the time between an interrogation and its reply. The bearing of a TACAN is not decoded.

- The ident is sent every 40 s at most: let it run for a minute.
- A station sends some 700 to 800 pairs per second even without aircraft, and up to 2700 with many.

| Field of `signal_quality` | Meaning |
|-------|---------|
| `level_dbfs`, `noise_floor_dbfs`, `snr_db` | Power of the pulses at their peak, and of the noise between them |
| `level_range_dbfs` | Power that 10 % and 90 % of the pairs stay below: close for a DME station, apart for a TACAN or several aircraft |
| `spacing_us`, `spacing_spread_us` | Time between the pulses of a pair (12 µs for X channels; 30 µs from the station and 36 µs from aircraft for Y channels), and its spread: below `0.1` on a good signal, `0.5` for noise |
| `frequency_offset_hz` | Distance of the carrier to its nominal frequency, receiver included |
| `clipping_ratio` | Fraction of I/Q samples hitting the ADC ceiling |

## Library Usage

The documentation of the crate has an example for each use, ILS and DME included.

```rust
use voracious::{IqFormat, VorSource};

let source = VorSource::new(
    "samples.cf32",
    1_800_000,     // sample rate (Hz)
    IqFormat::Cf32,
    114.85,        // VOR frequency (MHz)
    114.647,       // SDR center frequency (MHz)
    3.0,           // radial window (seconds)
    15.0,          // Morse window (seconds)
    false,         // debug_morse
)?;

for result in source {
    match result {
        Ok(radial) => println!("{:.1}° ident={:?}", radial.radial_deg, radial.ident),
        Err(e) => eprintln!("Error: {}", e),
    }
}
```

### Several VORs, controlled while running

`VorReceiver` runs on its own thread: VORs can be added or removed, the gain
set and the SDR retuned without interrupting the samples; a new sample rate
reopens the device (about a second without samples, files reopened).

```rust
use voracious::receiver::{DumpOptions, ReceiverConfig, ReceiverEvent, VorReceiver};

let config = ReceiverConfig::new("rtlsdr://", 1_800_000, 115.2);
let receiver = VorReceiver::start(config, vec![(115.1, DumpOptions::none())], |event| {
    if let ReceiverEvent::Radial(radial) = event {
        println!("{} {:.1}°", radial.frequency_mhz, radial.radial_deg);
    }
})?;
receiver.add_vor(115.3, DumpOptions::none())?;
receiver.set_gain(desperado::Gain::Manual(30.0))?;
receiver.stop();
```

`VorChannels` is the decoding alone (I/Q chunks in, radials out), for
callers with their own source.

## Architecture

```
src/
├── lib.rs              — public re-exports
├── main.rs             — CLI (clap, gqrx filename inference, SDR URI parsing)
├── source.rs           — IqSource iterator: chunked I/Q → VorRadial
├── metrics.rs          — signal quality computation (SNR, lock, variance)
└── decoders/
    ├── mod.rs          — module coordinator and re-exports
    ├── vor.rs          — VorDemodulator, VORtrack radial algorithm, DSP pipeline
    ├── dme.rs          — DME channels, pairs of pulses and ident
    └── morse.rs        — generic Morse ident parser (reusable for NDB, ILS, DME)
```

DSP filters are provided by the `desperado` crate (`desperado::dsp::filters`, `desperado::dsp::iir`).

## Signal Processing Pipeline

```
IQ samples (cf32, 1.8 MSps)
  │
  ├─ Frequency shift to VOR baseband
  ├─ 200 kHz Butterworth lowpass
  ├─ AM envelope detection
  ├─ 20 kHz lowpass
  └─ Decimate 38× → audio at ~47368 Hz
       │
       ├─── VORtrack radial algorithm
       │      Tracks 30 Hz variable (9–11 kHz BPF + envelope)
       │      and reference (9.5–10.5 kHz BPF + FM demod)
       │      → radial_deg
       │
       └─── Morse ident decoder (sliding 15-second windows)
              900–1100 Hz BPF + Hilbert envelope
              → threshold → dot/dash detection → 3-letter ident
```

## Testing

The test suite covers both unit tests (within modules) and integration tests against real VOR captures.

### Unit tests

Run with:

```bash
cargo test -p voracious
```

### Integration tests

Integration tests in `tests/vor_decoding.rs` exercise the full decoding pipeline using two real gqrx recordings, pre-demodulated to audio fixtures stored in `tests/data/`:

| Fixture stem | Station | Freq | Duration | Source recording |
|---|---|---|---|---|
| `gqrx_20250925_144051_114647000_1800000_fc` | KLO | 114.85 MHz | ~18 s | `gqrx_…114647000…_fc.raw` |
| `gqrx_20251107_182558_116000000_1800000_fc` | ARL | 116.00 MHz | ~26 s | `gqrx_…116000000…_fc.raw` |

Each fixture set contains three f32 binary files (all < 5 MB):

- `*_audio.f32` — mono audio at ~47368 Hz; input to the Morse decoder and VORtrack algorithm
- `*_var30.f32` — 30 Hz variable signal extracted from the 9960 Hz subcarrier envelope
- `*_ref30.f32` — 30 Hz reference signal from FM-demodulation of the 9960 Hz subcarrier

The fixtures were generated from the raw `.raw` captures using the actual Rust `VorDemodulator` (not a Python approximation), so they match the exact filter chain used in production. To regenerate them:

```bash
cargo run --release --example extract_audio -- \
  samples/gqrx_20250925_144051_114647000_1800000_fc.raw \
  114.85 114.647 tests/data/gqrx_20250925_144051_114647000_1800000_fc

cargo run --release --example extract_audio -- \
  samples/gqrx_20251107_182558_116000000_1800000_fc.raw \
  116.0 116.0 tests/data/gqrx_20251107_182558_116000000_1800000_fc 26
```

The tests cover:

| Test | What it checks |
|------|----------------|
| `test_klo_vortrack_radial_in_range` | Full-signal radial in 115–125° for KLO |
| `test_klo_vortrack_windowed_consistent` | Three 3-second windows each agree with full-signal within 5° |
| `test_klo_morse_ident` | Sliding 15-second Morse windows decode to `"KLO"` |
| `test_arl_vortrack_radial_in_range` | Full-signal radial in 110–120° for ARL |
| `test_arl_vortrack_windowed_consistent` | Five 3-second windows each agree with full-signal within 5° |
| `test_arl_morse_ident` | Sliding 15-second Morse windows decode to `"ARL"` |
| `test_vortrack_returns_none_for_short_input` | <0.5 s of audio returns `None` gracefully |
| `test_calculate_radial_returns_none_for_short_input` | FFT radial method also returns `None` for <0.5 s |
| `test_morse_returns_none_for_silence` | Pure silence produces no tokens and no ident |

**Why sliding windows for Morse?** The VOR Morse ident is a 3-letter code transmitted for ~3 seconds out of every ~12-second cycle. Passing a 26-second buffer directly to `decode_morse_ident` drops the duty cycle well below the decoder's 25–55% on-ratio threshold. The `IqSource` iterator in production uses a 15-second sliding buffer with 50% overlap — the tests mirror this with `decode_morse_sliding`.

Run the integration tests with:

```bash
cargo test -p voracious --test vor_decoding
```

## License

MIT License
