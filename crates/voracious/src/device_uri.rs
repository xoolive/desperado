//! Device URI parsing and source building.
//!
//! This module handles CLI-level concerns of parsing device URIs
//! (rtlsdr://, airspy://, soapy://) and building IQ sources from them.

use desperado::{DeviceConfig, IqSource as BaseIqSource};
use std::io;
use std::str::FromStr;

/// Check if input string is a device URI.
pub fn is_device_uri(input: &str) -> bool {
    input.starts_with("rtlsdr://")
        || input.starts_with("soapy://")
        || input.starts_with("airspy://")
}

/// Build an IQ source from a device URI.
pub fn build_device_source(
    uri: &str,
    center_freq_hz: u32,
    sample_rate: u32,
) -> Result<BaseIqSource, io::Error> {
    let configured_uri = if uri.starts_with("airspy://") {
        with_tuning(uri, center_freq_hz, sample_rate)
    } else {
        ensure_tuning_query(uri, center_freq_hz, sample_rate)
    };
    let config =
        DeviceConfig::from_str(&configured_uri).map_err(|e| io::Error::other(e.to_string()))?;
    BaseIqSource::from_device_config(config).map_err(|e| io::Error::other(e.to_string()))
}

/// The URI with its frequency and sample rate set to these, replacing any
/// given (a receiver reopened at another rate or centre).
pub fn with_tuning(uri: &str, center_freq_hz: u32, sample_rate: u32) -> String {
    let (base, query) = uri.split_once('?').unwrap_or((uri, ""));
    let kept: Vec<&str> = query
        .split('&')
        .filter(|p| {
            let key = p.split('=').next().unwrap_or("");
            !p.is_empty() && !matches!(key, "freq" | "frequency" | "rate" | "sample_rate")
        })
        .collect();
    let mut params = vec![
        format!("freq={center_freq_hz}"),
        format!("rate={sample_rate}"),
    ];
    params.extend(kept.into_iter().map(String::from));
    format!("{base}?{}", params.join("&"))
}

/// Add missing frequency and sample rate to device URI query string.
fn ensure_tuning_query(uri: &str, center_freq_hz: u32, sample_rate: u32) -> String {
    let has_query = uri.contains('?');
    let has_freq = uri.contains("freq=") || uri.contains("frequency=");
    let has_rate = uri.contains("rate=") || uri.contains("sample_rate=");

    let mut out = uri.to_string();
    if !has_query {
        out.push('?');
    }
    if !has_freq {
        if !out.ends_with('?') && !out.ends_with('&') {
            out.push('&');
        }
        out.push_str(&format!("freq={center_freq_hz}"));
    }
    if !has_rate {
        if !out.ends_with('?') && !out.ends_with('&') {
            out.push('&');
        }
        out.push_str(&format!("rate={sample_rate}"));
    }
    out
}
