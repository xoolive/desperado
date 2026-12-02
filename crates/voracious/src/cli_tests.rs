use super::*;

fn cli(name: &str, extra: &[&str]) -> Cli {
    let mut args = vec!["voracious", name, "-v", "116M"];
    args.extend_from_slice(extra);
    Cli::try_parse_from(args).unwrap()
}

#[test]
fn frequency_units_and_legacy_mhz_are_unambiguous() {
    for input in ["116M", "116MHz", "116000k", "116000000Hz", "116", "116.0"] {
        assert_eq!(parse_frequency_mhz(input).unwrap(), 116.0, "{input}");
    }
    assert_eq!(parse_frequency_mhz("116k").unwrap(), 0.116);
    assert_eq!(parse_frequency_mhz("114.85M").unwrap(), 114.85);
    for bad in ["NaN", "inf", "-116M", "0", "116000000", "garbage"] {
        assert!(parse_frequency_mhz(bad).is_err(), "{bad}");
    }
    let ils = Cli::try_parse_from([
        "voracious",
        "audio.wav",
        "--ils-freq",
        "108.8M",
        "-c",
        "114.647M",
    ])
    .unwrap();
    assert_eq!(ils.ils_freq, Some(108.8));
    assert_eq!(ils.center_freq, Some(114.647));
}

#[test]
fn gqrx_and_compressed_gqrx_infer_the_same_settings() {
    let plain = "gqrx_20250925_144051_114647000_1800000_fc.raw";
    for name in [plain.to_owned(), format!("{plain}.zst")] {
        assert_eq!(
            resolve_iq_settings(&cli(&name, &[])).unwrap(),
            (1800000, 114.647, IqFormat::Cf32)
        );
    }
}

#[test]
fn rtl_settings_and_format_are_inferred_not_defaulted_to_float() {
    for name in [
        "rtlsdr_116000000_2048000_cu8_arl.iq",
        "rtlsdr_116000000_2048000_cu8_arl_hotel.iq.zst",
    ] {
        assert_eq!(
            resolve_iq_settings(&cli(name, &[])).unwrap(),
            (2048000, 116.0, IqFormat::Cu8)
        );
    }
}

#[test]
fn explicit_raw_overrides_take_precedence() {
    let c = cli(
        "rtlsdr_116000000_2048000_cu8_arl.iq",
        &["-s", "384k", "-c", "115.2M", "-f", "cs16"],
    );
    assert_eq!(
        resolve_iq_settings(&c).unwrap(),
        (384000, 115.2, IqFormat::Cs16)
    );
    assert!(resolve_iq_settings(&cli("unknown.iq", &[])).is_err());
    assert!(resolve_iq_settings(&cli("unknown.iq", &["-c", "116M", "-s", "1k"])).is_err());
}

#[test]
fn capture_utc_is_invariant_under_compression_and_works_for_rtl() {
    let names = [
        "gqrx_20201123_134336_115200000_384000_fc.raw",
        "rtlsdr_20201123_134336_115200000_384000_cu8.iq",
    ];
    for name in names {
        for path in [PathBuf::from(name), PathBuf::from(format!("{name}.zst"))] {
            assert_eq!(
                voracious::timestamp_helpers::resolve_file_start_unix(&path).unwrap(),
                1606139016.0
            );
        }
    }
}
