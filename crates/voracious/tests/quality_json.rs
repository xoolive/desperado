//! Unavailable quality estimates must preserve the public numeric JSON schema.
use voracious::{VorRadial, decoders::compute_signal_quality};

#[test]
fn unavailable_subcarrier_snr_is_finite_and_roundtrips() {
    let cases = [
        ("empty", Vec::new(), 48_000.0),
        ("silence", vec![0.0; 48_000], 48_000.0),
        ("constant DC", vec![0.5; 2048], 48_000.0),
        ("short", vec![0.1; 100], 48_000.0),
        ("unsupported rate", vec![0.0; 2048], 22_050.0),
        ("zero rate", vec![0.0; 2048], 0.0),
        ("NaN rate", vec![0.0; 2048], f64::NAN),
        ("infinite rate", vec![0.0; 2048], f64::INFINITY),
        ("NaN audio", vec![f64::NAN; 2048], 48_000.0),
        ("infinite audio", vec![f64::INFINITY; 2048], 48_000.0),
        ("overflowing mean", vec![f64::MAX; 2048], 48_000.0),
        (
            "overflowing power",
            (0..2048)
                .map(|i| if i % 2 == 0 { 1e308 } else { -1e308 })
                .collect(),
            48_000.0,
        ),
    ];
    for (name, audio, rate) in cases {
        let quality = compute_signal_quality(None, &audio, &[], &[], rate, 1, &[]);
        assert_eq!(quality.snr_9960hz_db, -30.0, "{name}");
        assert!(quality.snr_9960hz_db.is_finite(), "{name}");
        let frame = VorRadial::new(0.0, 0.0, 117.7).with_quality(quality);
        let json = serde_json::to_value(&frame).unwrap();
        assert!(
            json["signal_quality"]["snr_9960hz_db"].is_number(),
            "{name}"
        );
        let restored: VorRadial =
            serde_json::from_value(json).unwrap_or_else(|e| panic!("{name}: {e}"));
        assert_eq!(
            restored.signal_quality.unwrap().snr_9960hz_db,
            -30.0,
            "{name}"
        );
    }
}
