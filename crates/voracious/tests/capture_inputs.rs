//! End-to-end input/CLI tests, not reception-validity tests. Synthetic silence
//! lets us compare all serialized output without asserting a navigational fix.
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::sync::atomic::{AtomicU64, Ordering};

struct Scratch(PathBuf);
impl Scratch {
    fn new() -> Self {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        let path = std::env::temp_dir().join(format!(
            "voracious-input-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        std::fs::create_dir(&path).unwrap();
        Self(path)
    }
}
impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn run(path: &Path, args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_voracious"))
        .arg(path)
        .args(["-v", "115.2M"])
        .args(args)
        .output()
        .unwrap()
}

fn native_bytes() -> Vec<u8> {
    let mut bytes = Vec::new();
    bytes.extend(48000_u32.to_le_bytes());
    bytes.extend(115200000_u64.to_le_bytes());
    bytes.extend(1606139016_i64.to_le_bytes());
    bytes.extend(24_u32.to_le_bytes());
    bytes.extend(0_u32.to_le_bytes());
    let crc = crc32fast::hash(&bytes);
    bytes.extend(crc.to_le_bytes());
    bytes.resize(32 + 48000 * 3 * 8, 0);
    bytes
}

fn check_roundtrip(name: &str, data: &[u8]) {
    let scratch = Scratch::new();
    let plain = scratch.0.join(name);
    let compressed = scratch.0.join(format!("{name}.zst"));
    std::fs::write(&plain, data).unwrap();
    std::fs::write(&compressed, zstd::stream::encode_all(data, 1).unwrap()).unwrap();
    let a = run(&plain, &[]);
    let b = run(&compressed, &[]);
    assert!(a.status.success(), "{}", String::from_utf8_lossy(&a.stderr));
    assert!(b.status.success(), "{}", String::from_utf8_lossy(&b.stderr));
    assert!(!a.stdout.is_empty());
    assert_eq!(a.stdout, b.stdout);
    let row: serde_json::Value = serde_json::from_slice(&a.stdout).unwrap();
    assert_eq!(row["timestamp"], 1606139019.0);
    assert_eq!(row["frequency_mhz"], 115.2);
    // These are silent inputs: even an unavailable SNR must remain numeric
    // and deserialize through the same public type emitted by the CLI.
    assert_eq!(row["signal_quality"]["snr_9960hz_db"], -30.0);
    let decoded: voracious::VorRadial = serde_json::from_slice(&a.stdout).unwrap();
    assert_eq!(decoded.signal_quality.unwrap().snr_9960hz_db, -30.0);
}

#[test]
fn raw_gqrx_and_zstd_emit_identical_json_with_inferred_metadata() {
    check_roundtrip(
        "gqrx_20201123_134336_115200000_48000_fc.raw",
        &vec![0; 48000 * 3 * 8],
    );
}

#[test]
fn native_sdriq_and_zstd_use_header_metadata_not_name_labels() {
    check_roundtrip(
        "sdriq_19990101_000000_999_888_s24in32_BIG-115100000_OCK-115300000.sdriq",
        &native_bytes(),
    );
}

#[test]
fn malformed_files_exit_nonzero_and_native_format_cannot_be_overridden() {
    let scratch = Scratch::new();
    let native = scratch.0.join("capture.sdriq");
    let mut bytes = native_bytes();
    bytes.push(0); // Incomplete I/Q pair in the final payload chunk.
    std::fs::write(&native, &bytes).unwrap();
    let failure = run(&native, &[]);
    assert!(!failure.status.success());
    assert!(String::from_utf8_lossy(&failure.stderr).contains("Truncated SDRIQ"));
    assert!(!run(&native, &["-f", "cf32"]).status.success());
    let corrupt = scratch
        .0
        .join("gqrx_20201123_134336_115200000_48000_fc.raw.zst");
    std::fs::write(&corrupt, b"not a zstd stream").unwrap();
    assert!(!run(&corrupt, &[]).status.success());
}
