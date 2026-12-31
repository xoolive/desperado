# voracious-ffi

Swift bindings (UniFFI 0.33) for voracious' receiver: several VORs and
ILS localizers from one SDR or recording, decoded on a thread of their own and controlled while
running.

- `Receiver.start(settings, vors, listener, localizers)`, then `addVor`,
  `removeVor`, `addLocalizer`, `removeLocalizer`, `setGain`, `tune`, `setSampleRate`, `stop`; events through a
  `ReceiverListener` (radials and localizer frames with their JSON line, files completed,
  retuning, sample rate, errors, stop).
- `WavDecoding.start`, `.startLocalizer`: demodulated audio.
- `AudioPlayback.start`, `.startLocalizer`: the Morse ident.
- `captureSettings(path)`: sample rate, centre, format of a recording.
- `covers`, `planCenter`: which VORs one device captures, and where to tune.

An application with other Rust bindings should link them all through one
static library of its own (one Rust runtime, one copy of the shared
dependencies) and generate each crate's Swift module from it in UniFFI's
library mode, as Travel does in `ffi/`. Alone:

```sh
cargo build --release -p voracious-ffi
cargo run -p voracious-ffi --features bindgen --bin uniffi-bindgen -- \
    generate --library target/release/libvoracious_ffi.a --language swift --out-dir out
```

The workspace's release profile strips symbols; UniFFI's library mode needs
them, so build the library unstripped (`CARGO_PROFILE_RELEASE_STRIP=false`).
