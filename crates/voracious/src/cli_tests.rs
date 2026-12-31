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

#[test]
fn several_vors_audio_choice_and_dumps() {
    let c = Cli::try_parse_from([
        "voracious",
        "x.sdriq",
        "-v",
        "115.1M",
        "-v",
        "115.3M",
        "--audio",
        "115.3M",
        "--wav",
        "out",
        "--iq",
        "out",
    ])
    .unwrap();
    assert_eq!(c.vor_freq, vec![115.1, 115.3]);
    assert_eq!(c.audio, Some(Some(115.3)));
    let dumps = c.dumps().unwrap();
    assert!(dumps.wav && dumps.iq && !dumps.jsonl);
    assert_eq!(dumps.directory, PathBuf::from("out"));

    let first = Cli::try_parse_from(["voracious", "x.sdriq", "-v", "115.1M", "--audio"]).unwrap();
    assert_eq!(first.audio, Some(None));
    let none = Cli::try_parse_from(["voracious", "x.sdriq", "-v", "115.1M"]).unwrap();
    assert_eq!(none.audio, None);
    assert!(none.dumps().unwrap().is_empty());

    let split = Cli::try_parse_from([
        "voracious",
        "x.sdriq",
        "-v",
        "115.1M",
        "--wav",
        "a",
        "--iq",
        "b",
    ])
    .unwrap();
    assert!(split.dumps().is_err());
}

#[test]
fn live_centre_lies_between_the_vors_clear_of_the_dc_spike() {
    let c = Cli::try_parse_from([
        "voracious",
        "rtlsdr://",
        "-v",
        "115.1M",
        "-v",
        "115.3M",
        "-s",
        "1.8M",
    ])
    .unwrap();
    let (_, center, _) = resolve_iq_settings(&c).unwrap();
    assert!((center - 115.2).abs() < 1e-6);
    let one = Cli::try_parse_from(["voracious", "rtlsdr://", "-v", "116M", "-s", "2.4M"]).unwrap();
    let (_, center, _) = resolve_iq_settings(&one).unwrap();
    assert!((center - 116.0).abs() >= 0.03 - 1e-9);
}

#[test]
fn a_dme_side_follows_from_the_center_received() {
    let parse = |args: &[&str]| {
        Cli::try_parse_from(["voracious"].iter().chain(args)).map_err(|e| e.to_string())
    };
    let side = |args: &[&str]| {
        let cli = parse(args)?;
        let (rate, center, _) = resolve_iq_settings(&cli).map_err(|e| e.to_string())?;
        dme_side(&cli, cli.dme.unwrap(), rate, center)
    };
    let ground = "gqrx_20270101_100000_1059500000_2400000_fc.raw";
    let aircraft = "gqrx_20270101_100000_1121500000_2400000_fc.raw";
    assert_eq!(side(&[ground, "--dme", "98Y"]), Ok(DmeSide::Ground));
    assert_eq!(side(&[ground, "--dme", "115.15M"]), Ok(DmeSide::Ground));
    assert_eq!(side(&[aircraft, "--dme", "98Y"]), Ok(DmeSide::Aircraft));
    assert!(side(&[aircraft, "--dme", "98Y", "--dme-side", "ground"]).is_err());
    assert!(side(&[ground, "--dme", "107X"]).is_err());
    // A device is tuned to the side wanted
    let live = "rtlsdr://0?rate=2.4M";
    assert_eq!(side(&[live, "--dme", "98Y"]), Ok(DmeSide::Ground));
    assert_eq!(
        side(&[live, "--dme", "98Y", "--dme-side", "down"]),
        Ok(DmeSide::Aircraft)
    );
    assert!(side(&[ground, "--dme", "98Y", "-s", "900k"]).is_err());
    assert!(parse(&[ground, "-v", "116M", "--dme-side", "up"]).is_err());
}
