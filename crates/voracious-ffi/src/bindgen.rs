//! Generates the Swift bindings: `cargo run -p voracious-ffi --features bindgen
//! --bin uniffi-bindgen -- generate --library <lib…a> --language swift --out-dir <dir>`.
fn main() {
    uniffi::uniffi_bindgen_main()
}
