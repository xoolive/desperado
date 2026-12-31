#![doc = include_str!("../readme.md")]
//!
//! # API Naming Conventions
//!
//! This library follows consistent naming conventions:
//! - **Synchronous types**: `IqSource`, `IqRead`, `RtlSdrReader`, etc.
//! - **Asynchronous types**: `IqAsyncSource`, `IqAsyncRead`, `AsyncRtlSdrReader`, etc.
//! - Async types are prefixed with `Async` or use `IqAsync` naming
//! - All async operations return `Future`s or implement the `Stream` trait

pub use error::{Error, Result};
use futures::Stream;
pub use metrics::{RfMetrics, RfMetricsCalculator, iq_level_dbfs};
use num_complex::Complex;
use serde::{Deserialize, Serialize};
use std::path::PathBuf;
use std::pin::Pin;
use std::task::{Context, Poll};

#[cfg(feature = "airspy")]
pub mod airspy;
pub mod capture;
pub mod dsp;
pub mod error;
pub mod gqrx;
#[cfg(feature = "hackrf")]
pub mod hackrf;
pub mod iqread;
#[cfg(any(
    feature = "rtlsdr",
    feature = "airspy",
    feature = "hackrf",
    feature = "soapy"
))]
mod lifecycle;
pub mod metrics;
#[cfg(feature = "pluto")]
pub mod pluto;
#[cfg(feature = "rtlsdr")]
pub mod rtlsdr;
pub mod sdr;
#[cfg(feature = "soapy")]
pub mod soapy;
#[cfg(feature = "tui")]
pub mod waterfall;
pub mod wav;
pub mod wav_iq;

/// Expand tilde (~) in path to home directory
///
/// This function expands paths starting with `~` to the user's home directory.
/// If the path doesn't start with `~` or the home directory cannot be determined,
/// the original path is returned unchanged.
///
/// # Examples
///
/// ```
/// use std::path::PathBuf;
/// use desperado::expanduser;
///
/// let path = PathBuf::from("~/Documents/data.iq");
/// let expanded = expanduser(path);
/// // On Unix: /home/username/Documents/data.iq
/// ```
pub fn expanduser(path: PathBuf) -> PathBuf {
    // Check if the path starts with "~"
    if let Some(stripped) = path.to_str().and_then(|p| p.strip_prefix("~"))
        && let Some(home_dir) = dirs::home_dir()
    {
        // Join the home directory with the rest of the path
        return home_dir.join(stripped.trim_start_matches('/'));
    }
    path
}

/// Parse a numeric value with optional SI suffix (k, M, G)
///
/// Supports both integer and floating-point values with SI multipliers:
/// - `k` or `K`: multiply by 1,000 (kilo)
/// - `M`: multiply by 1,000,000 (mega)
/// - `G`: multiply by 1,000,000,000 (giga)
///
/// A trailing `Hz` unit is also accepted, case-insensitively and optionally
/// separated by whitespace (`131.725 MHz`, `12.5kHz`, `1090000000Hz`). With
/// the unit present the multiplier is case-insensitive, so `mhz` is mega,
/// never milli.
///
/// # Examples
///
/// ```
/// use desperado::parse_si_value;
///
/// assert_eq!(parse_si_value::<u32>("1090M").unwrap(), 1090000000);
/// assert_eq!(parse_si_value::<u32>("2400k").unwrap(), 2400000);
/// assert_eq!(parse_si_value::<u32>("1090000000").unwrap(), 1090000000);
/// assert_eq!(parse_si_value::<f64>("2.4M").unwrap(), 2400000.0);
/// assert_eq!(parse_si_value::<i64>("1090M").unwrap(), 1090000000);
/// assert_eq!(parse_si_value::<u32>("131.725 MHz").unwrap(), 131725000);
/// assert_eq!(parse_si_value::<u32>("12.5kHz").unwrap(), 12500);
/// ```
pub fn parse_si_value<T>(s: &str) -> Result<T>
where
    T: std::str::FromStr,
    <T as std::str::FromStr>::Err: std::fmt::Display,
{
    let s = s.trim();

    // Optional `Hz` unit; when present, the multiplier is case-insensitive.
    let lower = s.to_ascii_lowercase();
    if let Some(stripped) = lower.strip_suffix("hz") {
        let stripped = stripped.trim_end();
        let (num_str, multiplier) = match stripped.chars().last() {
            Some('g') => (&stripped[..stripped.len() - 1], 1_000_000_000.0),
            Some('m') => (&stripped[..stripped.len() - 1], 1_000_000.0),
            Some('k') => (&stripped[..stripped.len() - 1], 1_000.0),
            _ => (stripped, 1.0),
        };
        return scale_si(num_str.trim_end(), multiplier);
    }

    // Check for SI suffix
    let (num_str, multiplier) = if let Some(stripped) = s.strip_suffix('G') {
        (stripped, 1_000_000_000.0)
    } else if let Some(stripped) = s.strip_suffix('M') {
        (stripped, 1_000_000.0)
    } else if let Some(stripped) = s.strip_suffix(['k', 'K']) {
        (stripped, 1_000.0)
    } else {
        // No suffix - try to parse directly
        return s
            .parse()
            .map_err(|e| Error::other(format!("Invalid numeric value '{}': {}", s, e)));
    };

    scale_si(num_str.trim_end(), multiplier)
}

fn scale_si<T>(num_str: &str, multiplier: f64) -> Result<T>
where
    T: std::str::FromStr,
    <T as std::str::FromStr>::Err: std::fmt::Display,
{
    // Parse as f64 first to handle both integers and floats with suffixes
    let value_f64: f64 = num_str
        .parse()
        .map_err(|e| Error::other(format!("Invalid numeric value '{}': {}", num_str, e)))?;

    // Apply multiplier
    let result = value_f64 * multiplier;

    // Convert to string and parse as target type (handles rounding for integers)
    let result_str = format!("{:.0}", result);
    result_str.parse().map_err(|e| {
        Error::other(format!(
            "Failed to convert '{}' to target type: {}",
            result_str, e
        ))
    })
}

/// Unified gain configuration across all SDR devices
///
/// This enum provides a consistent interface for configuring tuner gain
/// across different SDR hardware (RTL-SDR, SoapySDR, PlutoSDR).
///
/// # Examples
///
/// ```
/// use desperado::Gain;
///
/// // Automatic gain control
/// let auto_gain = Gain::Auto;
///
/// // Manual gain of 49.6 dB
/// let manual_gain = Gain::Manual(49.6);
/// ```
#[derive(Debug, Clone, PartialEq, Serialize)]
pub enum Gain {
    /// Automatic gain control (AGC)
    Auto,
    /// Manual gain in dB (global setting)
    Manual(f64),
    /// Element-specific gain settings (e.g., LNA, MIX, IF for different devices)
    Elements(Vec<GainElement>),
}

/// Individual gain element configuration
///
/// Represents a named gain element with its value in dB.
/// Different SDR devices support different gain elements (e.g., TUNER, LNA, MIX, IF, PGA).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct GainElement {
    pub name: GainElementName,
    pub value_db: f64,
}

/// Gain element identifier
///
/// Common gain elements across different SDR devices.
/// Devices validate which elements they support.
#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize)]
pub enum GainElementName {
    // RTL-SDR element
    Tuner,
    // Airspy elements
    Lna,
    Mix,
    Vga,
    // PlutoSDR element
    Pga,
    // Extensible for custom element names
    Custom(String),
}

impl<'de> Deserialize<'de> for Gain {
    fn deserialize<D>(deserializer: D) -> std::result::Result<Self, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        use serde::de::{self, MapAccess, Visitor};
        use std::fmt;

        struct GainVisitor;

        impl<'de> Visitor<'de> for GainVisitor {
            type Value = Gain;

            fn expecting(&self, formatter: &mut fmt::Formatter) -> fmt::Result {
                formatter.write_str(r#""auto", a number (e.g., 49.6), or a map of gain elements (e.g., { LNA = 5, VGA = 5 })"#)
            }

            // Handle "auto" string
            fn visit_str<E>(self, value: &str) -> std::result::Result<Gain, E>
            where
                E: de::Error,
            {
                if value.eq_ignore_ascii_case("auto") {
                    Ok(Gain::Auto)
                } else {
                    Err(de::Error::custom(format!(
                        "expected \"auto\", got \"{}\"",
                        value
                    )))
                }
            }

            // Handle numeric gain value
            fn visit_i64<E>(self, value: i64) -> std::result::Result<Gain, E>
            where
                E: de::Error,
            {
                Ok(Gain::Manual(value as f64))
            }

            fn visit_u64<E>(self, value: u64) -> std::result::Result<Gain, E>
            where
                E: de::Error,
            {
                Ok(Gain::Manual(value as f64))
            }

            fn visit_f64<E>(self, value: f64) -> std::result::Result<Gain, E>
            where
                E: de::Error,
            {
                Ok(Gain::Manual(value))
            }

            // Handle { LNA = 5, VGA = 5, MIX = 0 } style map
            fn visit_map<M>(self, mut map: M) -> std::result::Result<Gain, M::Error>
            where
                M: MapAccess<'de>,
            {
                let mut elements = Vec::new();

                while let Some(key) = map.next_key::<String>()? {
                    let value: f64 = map.next_value()?;

                    // Parse the gain element name
                    let name = match key.to_uppercase().as_str() {
                        "TUNER" => GainElementName::Tuner,
                        "LNA" => GainElementName::Lna,
                        "MIX" => GainElementName::Mix,
                        "VGA" => GainElementName::Vga,
                        "PGA" => GainElementName::Pga,
                        custom => GainElementName::Custom(custom.to_string()),
                    };

                    elements.push(GainElement {
                        name,
                        value_db: value,
                    });
                }

                if elements.is_empty() {
                    Err(de::Error::custom("gain elements map cannot be empty"))
                } else {
                    Ok(Gain::Elements(elements))
                }
            }
        }

        deserializer.deserialize_any(GainVisitor)
    }
}

impl Gain {
    /// Parse a gain setting from a string
    ///
    /// Supports:
    /// - "auto" -> Gain::Auto
    /// - "48.6" -> Gain::Manual(48.6)
    /// - "IF=8,LNA=8,MIX=0" -> Gain::Elements(...)
    ///
    /// # Examples
    ///
    /// ```
    /// use desperado::Gain;
    ///
    /// let auto = Gain::parse("auto").unwrap();
    /// let manual = Gain::parse("48.6").unwrap();
    /// let elements = Gain::parse("IF=8,LNA=8,MIX=0").unwrap();
    /// ```
    pub fn parse(input: &str) -> error::Result<Self> {
        let input = input.trim();

        if input.eq_ignore_ascii_case("auto") {
            return Ok(Gain::Auto);
        }

        // Try parsing as a single numeric value
        if let Ok(value) = input.parse::<f64>() {
            return Ok(Gain::Manual(value));
        }

        // Parse as element list: NAME=VALUE,NAME=VALUE
        let mut elements = Vec::new();

        for part in input.split(',') {
            let part = part.trim();
            if part.is_empty() {
                continue;
            }

            let (name, value) = part.split_once('=').ok_or_else(|| {
                Error::other(format!(
                    "Invalid gain element '{}', expected format NAME=VALUE",
                    part
                ))
            })?;

            let value_db = value.trim().parse::<f64>().map_err(|_| {
                Error::other(format!("Invalid gain value '{}', expected a number", value))
            })?;

            let name = match name.trim().to_ascii_uppercase().as_str() {
                "TUNER" => GainElementName::Tuner,
                "LNA" => GainElementName::Lna,
                "MIX" => GainElementName::Mix,
                "VGA" => GainElementName::Vga,
                "PGA" => GainElementName::Pga,
                other => GainElementName::Custom(other.to_string()),
            };

            elements.push(GainElement { name, value_db });
        }

        if elements.is_empty() {
            return Err(Error::other(format!("Invalid gain setting: '{}'", input)));
        }

        Ok(Gain::Elements(elements))
    }
}

/// I/Q Data Format
///
/// Represents the different formats for I/Q sample data. Each variant corresponds
/// to a specific data type and encoding used for representing complex samples.
#[derive(Debug, Copy, Clone, PartialEq, Eq, Serialize)]
pub enum IqFormat {
    /// Complex unsigned 8-bit (Cu8)
    ///
    /// Two bytes per sample: I (unsigned 8-bit), Q (unsigned 8-bit)
    /// Values range from 0-255, with 127.5 representing zero
    Cu8,
    /// Complex signed 8-bit (Cs8)
    ///
    /// Two bytes per sample: I (signed 8-bit), Q (signed 8-bit)
    /// Values range from -128 to 127
    Cs8,
    /// Complex signed 16-bit little-endian (Cs16)
    ///
    /// Four bytes per sample: I (signed 16-bit LE), Q (signed 16-bit LE)
    /// Values range from -32768 to 32767
    Cs16,
    /// Complex 32-bit float little-endian (Cf32)
    ///
    /// Eight bytes per sample: I (32-bit float LE), Q (32-bit float LE)
    /// Normalized float values
    Cf32,
}

#[derive(Debug, Clone, PartialEq)]
pub enum DeviceConfig {
    #[cfg(feature = "pluto")]
    Pluto(pluto::PlutoConfig),
    #[cfg(feature = "rtlsdr")]
    RtlSdr(rtlsdr::RtlSdrConfig),
    #[cfg(feature = "soapy")]
    Soapy(soapy::SoapyConfig),
    #[cfg(feature = "airspy")]
    Airspy(airspy::AirspyConfig),
    #[cfg(feature = "hackrf")]
    HackRf(hackrf::HackRfConfig),
}

/// The `key=value` options of a device URI.
#[cfg(any(
    feature = "rtlsdr",
    feature = "soapy",
    feature = "pluto",
    feature = "airspy",
    feature = "hackrf"
))]
fn query_params(query: &str) -> impl Iterator<Item = Result<(&str, &str)>> {
    query.split('&').filter(|p| !p.is_empty()).map(|param| {
        param
            .split_once('=')
            .ok_or_else(|| Error::other(format!("Device URI option '{param}' has no value")))
    })
}

/// A device URI option that is on or off.
#[cfg(any(
    feature = "rtlsdr",
    feature = "soapy",
    feature = "airspy",
    feature = "hackrf"
))]
fn parse_switch(key: &str, value: &str) -> Result<bool> {
    match value.to_ascii_lowercase().as_str() {
        "1" | "true" | "on" | "yes" => Ok(true),
        "0" | "false" | "off" | "no" => Ok(false),
        _ => Err(Error::other(format!(
            "Invalid {key} '{value}': expected true or false"
        ))),
    }
}

/// An option that would otherwise be dropped without a word.
#[cfg(any(
    feature = "rtlsdr",
    feature = "soapy",
    feature = "pluto",
    feature = "airspy",
    feature = "hackrf"
))]
fn unknown_param(scheme: &str, key: &str, known: &str) -> Error {
    Error::other(format!(
        "Unknown option '{key}' for {scheme}://, expected one of: {known}"
    ))
}

impl std::str::FromStr for DeviceConfig {
    type Err = Error;

    /// Parse device configuration from URL-style string
    ///
    /// Supported formats:
    /// - `rtlsdr://[device_index]?freq=<hz>&rate=<hz>&gain=<db|auto>&bias_tee=<bool>&serial=<serial>&ppm=<ppm>`
    /// - `airspy://[device_index]?freq=<hz>&rate=<hz>&gain=<db|auto>&gain_mode=<linearity|sensitivity>&bias_tee=<bool>&serial=<serial>`,
    ///   or the gain of each stage: `lna_gain=<0-14>&mixer_gain=<0-15>&vga_gain=<0-15>`
    /// - `hackrf://[device_index]?freq=<hz>&rate=<hz>&gain=<db|auto>&amp=<bool>&bias_tee=<bool>`,
    ///   or the gain of each stage: `lna_gain=<db>&vga_gain=<db>`
    /// - `soapy://<driver>?freq=<hz>&rate=<hz>&gain=<db|auto>&bias_tee=<bool>`
    /// - `pluto://<uri>?freq=<hz>&rate=<hz>&gain=<db|auto>`
    ///
    /// The gain of a stage prevails over `gain`, and a `serial` over the index.
    /// An unknown option, or one without a value, is an error.
    ///
    /// For RTL-SDR, Airspy and HackRF, if `device_index` is omitted, it defaults to 0 (first device).
    ///
    /// For PlutoSDR, the URI can be:
    /// - An IP address: `pluto://192.168.2.1`
    /// - With ip: prefix: `pluto://ip:192.168.2.1`
    /// - USB device: `pluto://usb:` or `pluto:///usb:1.18.5` (use triple slash for URIs with colons/dots)
    ///
    /// Frequency and sample rate values support SI suffixes (k/K, M, G):
    /// - `1090M` = 1,090,000,000 Hz
    /// - `2.4M` = 2,400,000 Hz
    /// - `1090000000` (raw Hz values also supported)
    ///
    /// # Examples
    ///
    /// ```
    /// # #[cfg(feature = "rtlsdr")]
    /// # {
    /// use desperado::DeviceConfig;
    /// use std::str::FromStr;
    ///
    /// // RTL-SDR with SI suffixes (most convenient)
    /// let config = DeviceConfig::from_str("rtlsdr://0?freq=1090M&rate=2.4M&gain=auto").unwrap();
    ///
    /// // RTL-SDR with raw Hz values
    /// let config = DeviceConfig::from_str("rtlsdr://0?freq=1090000000&rate=2400000&gain=auto").unwrap();
    ///
    /// // RTL-SDR first available device (implicit device 0)
    /// let config = DeviceConfig::from_str("rtlsdr://?freq=1090M&rate=2.4M&gain=49.6").unwrap();
    /// # }
    /// ```
    ///
    /// ```
    /// # #[cfg(feature = "pluto")]
    /// # {
    /// use desperado::DeviceConfig;
    /// use std::str::FromStr;
    ///
    /// // PlutoSDR with IP address
    /// let config = DeviceConfig::from_str("pluto://192.168.2.1?freq=1090M&rate=2.4M&gain=40").unwrap();
    ///
    /// // PlutoSDR with explicit ip: prefix
    /// let config = DeviceConfig::from_str("pluto://ip:192.168.2.1?freq=1090M&rate=2.4M&gain=40").unwrap();
    ///
    /// // PlutoSDR via USB (use triple slash for USB URIs with version numbers)
    /// let config = DeviceConfig::from_str("pluto:///usb:1.18.5?freq=1090M&rate=2.4M&gain=40").unwrap();
    /// # }
    /// ```
    fn from_str(s: &str) -> Result<Self> {
        // Parse URL scheme
        let parts: Vec<&str> = s.splitn(2, "://").collect();
        if parts.len() != 2 {
            return Err(Error::other(
                "Invalid device URL: missing '://' separator".to_string(),
            ));
        }

        let scheme = parts[0];
        #[allow(unused_variables)]
        let rest = parts[1];

        match scheme {
            #[cfg(feature = "rtlsdr")]
            "rtlsdr" => {
                // Parse: rtlsdr://[device_index]?freq=...&rate=...&gain=...&bias_tee=...&serial=...
                let (device_part, query) = if let Some(q_pos) = rest.find('?') {
                    (&rest[..q_pos], &rest[q_pos + 1..])
                } else {
                    (rest, "")
                };

                let device_index = if device_part.is_empty() {
                    0
                } else {
                    device_part.parse::<usize>().map_err(|_| {
                        Error::other(format!("Invalid device index: {}", device_part))
                    })?
                };

                // Parse query parameters
                let mut center_freq: Option<u32> = None;
                let mut sample_rate: Option<u32> = None;
                let mut gain = Gain::Auto;
                let mut bias_tee = false;
                let mut ppm: i32 = 0;
                // A dongle's USB serial number: the same dongle whatever the
                // port or the order of enumeration.
                let mut serial: Option<String> = None;

                for param in query_params(query) {
                    let (key, value) = param?;
                    match key {
                        "freq" | "frequency" => {
                            center_freq = Some(parse_si_value(value)?);
                        }
                        "rate" | "sample_rate" => {
                            sample_rate = Some(parse_si_value(value)?);
                        }
                        "gain" => {
                            if value.to_lowercase() == "auto" {
                                gain = Gain::Auto;
                            } else {
                                let gain_db: f64 = value.parse().map_err(|_| {
                                    Error::other(format!("Invalid gain: {}", value))
                                })?;
                                gain = Gain::Manual(gain_db);
                            }
                        }
                        "bias_tee" | "bias-tee" => {
                            bias_tee = parse_switch(key, value)?;
                        }
                        "serial" => serial = Some(value.to_string()),
                        "ppm" | "freq_correction" | "freq-correction" => {
                            ppm = value
                                .parse::<i32>()
                                .map_err(|_| Error::other(format!("Invalid ppm: {}", value)))?;
                        }
                        _ => {
                            return Err(unknown_param(
                                scheme,
                                key,
                                "freq, rate, gain, bias_tee, serial, ppm",
                            ));
                        }
                    }
                }

                let center_freq = center_freq
                    .ok_or_else(|| Error::other("Missing freq parameter".to_string()))?;
                let sample_rate = sample_rate
                    .ok_or_else(|| Error::other("Missing rate parameter".to_string()))?;

                Ok(DeviceConfig::RtlSdr(rtlsdr::RtlSdrConfig {
                    device: match serial {
                        Some(serial) => rtlsdr::DeviceSelector::Filter {
                            manufacturer: None,
                            product: None,
                            serial: Some(serial),
                        },
                        None => rtlsdr::DeviceSelector::Index(device_index),
                    },
                    center_freq,
                    sample_rate,
                    gain,
                    bias_tee,
                    freq_correction_ppm: ppm,
                }))
            }
            #[cfg(feature = "soapy")]
            "soapy" => {
                // Parse: soapy://<args>?freq=...&rate=...&gain=...
                let (args_part, query) = if let Some(q_pos) = rest.find('?') {
                    (&rest[..q_pos], &rest[q_pos + 1..])
                } else {
                    (rest, "")
                };

                let args = args_part.to_string();

                // Parse query parameters
                let mut center_freq: Option<f64> = None;
                let mut sample_rate: Option<f64> = None;
                let mut gain = Gain::Auto;
                let channel = 0;
                let mut bias_tee = false;

                for param in query_params(query) {
                    let (key, value) = param?;
                    match key {
                        "freq" | "frequency" => {
                            center_freq = Some(parse_si_value(value)?);
                        }
                        "rate" | "sample_rate" => {
                            sample_rate = Some(parse_si_value(value)?);
                        }
                        "gain" => {
                            gain = Gain::parse(value)?;
                        }
                        "bias_tee" | "bias-tee" => {
                            bias_tee = parse_switch(key, value)?;
                        }
                        _ => return Err(unknown_param(scheme, key, "freq, rate, gain, bias_tee")),
                    }
                }

                let center_freq = center_freq
                    .ok_or_else(|| Error::other("Missing freq parameter".to_string()))?;
                let sample_rate = sample_rate
                    .ok_or_else(|| Error::other("Missing rate parameter".to_string()))?;

                Ok(DeviceConfig::Soapy(soapy::SoapyConfig {
                    args,
                    center_freq,
                    sample_rate,
                    channel,
                    gain,
                    bias_tee,
                }))
            }
            #[cfg(feature = "pluto")]
            "pluto" => {
                // Parse: pluto://<uri>?freq=...&rate=...&gain=...
                // URI can be: ip:192.168.2.1, usb:, usb:1, usb:1.18.5, or plain IP like 192.168.2.1
                // Also supports path format: pluto:///usb:1.18.5 (triple slash for URIs with colons)

                // Strip leading slash if present (from pluto:///uri format)
                let rest_trimmed = rest.strip_prefix('/').unwrap_or(rest);

                let (uri_part, query) = if let Some(q_pos) = rest_trimmed.find('?') {
                    (&rest_trimmed[..q_pos], &rest_trimmed[q_pos + 1..])
                } else {
                    (rest_trimmed, "")
                };

                let uri = uri_part.to_string();

                // Parse query parameters
                let mut center_freq: Option<i64> = None;
                let mut sample_rate: Option<i64> = None;
                let mut gain = Gain::Manual(40.0); // Default manual gain for Pluto

                for param in query_params(query) {
                    let (key, value) = param?;
                    match key {
                        "freq" | "frequency" => {
                            center_freq = Some(parse_si_value(value)?);
                        }
                        "rate" | "sample_rate" => {
                            sample_rate = Some(parse_si_value(value)?);
                        }
                        "gain" => {
                            if value.to_lowercase() == "auto" {
                                gain = Gain::Auto;
                            } else {
                                let gain_db: f64 = value.parse().map_err(|_| {
                                    Error::other(format!("Invalid gain: {}", value))
                                })?;
                                gain = Gain::Manual(gain_db);
                            }
                        }
                        _ => return Err(unknown_param(scheme, key, "freq, rate, gain")),
                    }
                }

                let center_freq = center_freq
                    .ok_or_else(|| Error::other("Missing freq parameter".to_string()))?;
                let sample_rate = sample_rate
                    .ok_or_else(|| Error::other("Missing rate parameter".to_string()))?;

                Ok(DeviceConfig::Pluto(pluto::PlutoConfig {
                    uri,
                    center_freq,
                    sample_rate,
                    gain,
                }))
            }
            #[cfg(feature = "airspy")]
            "airspy" => {
                // Parse: airspy://[device_index]?freq=...&rate=...&gain=...&lna=...&mix=...&if=...
                let (device_part, query) = if let Some(q_pos) = rest.find('?') {
                    (&rest[..q_pos], &rest[q_pos + 1..])
                } else {
                    (rest, "")
                };

                let device_index = if device_part.is_empty() {
                    0
                } else {
                    device_part.parse::<usize>().map_err(|_| {
                        Error::other(format!("Invalid airspy device index: {}", device_part))
                    })?
                };

                // Parse query parameters
                let mut center_freq: Option<u32> = None;
                let mut sample_rate: Option<u32> = None;
                let mut gain = Gain::Auto;
                let mut lna_gain: Option<u8> = None;
                let mut mixer_gain: Option<u8> = None;
                let mut vga_gain: Option<u8> = None;
                let mut gain_mode = airspy::AirspyGainMode::default();
                let mut bias_tee = false;
                let mut serial: Option<u64> = None;

                for param in query_params(query) {
                    let (key, value) = param?;
                    match key {
                        "freq" | "frequency" => {
                            center_freq = Some(parse_si_value(value)?);
                        }
                        "rate" | "sample_rate" => {
                            sample_rate = Some(parse_si_value(value)?);
                        }
                        "gain" => {
                            if value.to_lowercase() == "auto" {
                                gain = Gain::Auto;
                            } else {
                                let gain_db: f64 = value.parse().map_err(|_| {
                                    Error::other(format!("Invalid gain: {}", value))
                                })?;
                                gain = Gain::Manual(gain_db);
                            }
                        }
                        "lna" | "lna_gain" => {
                            let v: u8 = value.parse().map_err(|_| {
                                Error::other(format!("Invalid lna gain: {}", value))
                            })?;
                            lna_gain = Some(v);
                        }
                        "mix" | "mixer" | "mixer_gain" => {
                            let v: u8 = value.parse().map_err(|_| {
                                Error::other(format!("Invalid mixer gain: {}", value))
                            })?;
                            mixer_gain = Some(v);
                        }
                        "if" | "if_gain" | "vga" | "vga_gain" => {
                            let v: u8 = value.parse().map_err(|_| {
                                Error::other(format!("Invalid IF/VGA gain: {}", value))
                            })?;
                            vga_gain = Some(v);
                        }
                        "bias_tee" | "bias-tee" => {
                            bias_tee = parse_switch(key, value)?;
                        }
                        "serial" => {
                            serial = Some(sdr::parse_airspy_serial(value).map_err(Error::other)?);
                        }
                        "gain_mode" | "gain-mode" => match value.to_lowercase().as_str() {
                            "linearity" | "linear" => {
                                gain_mode = airspy::AirspyGainMode::Linearity;
                            }
                            "sensitivity" | "sensitive" => {
                                gain_mode = airspy::AirspyGainMode::Sensitivity;
                            }
                            _ => {
                                return Err(Error::other(format!(
                                    "Invalid gain_mode '{}': expected 'linearity' or 'sensitivity'",
                                    value
                                )));
                            }
                        },
                        _ => {
                            return Err(unknown_param(
                                scheme,
                                key,
                                "freq, rate, gain, gain_mode, lna_gain, mixer_gain, vga_gain, bias_tee, serial",
                            ));
                        }
                    }
                }

                let center_freq = center_freq
                    .ok_or_else(|| Error::other("Missing freq parameter".to_string()))?;
                let sample_rate = sample_rate
                    .ok_or_else(|| Error::other("Missing rate parameter".to_string()))?;

                let mut cfg =
                    airspy::AirspyConfig::new(device_index, center_freq, sample_rate, gain);
                cfg.lna_gain = lna_gain;
                cfg.mixer_gain = mixer_gain;
                cfg.vga_gain = vga_gain;
                cfg.gain_mode = gain_mode;
                cfg.bias_tee = bias_tee;
                if let Some(serial) = serial {
                    cfg.device = airspy::DeviceSelector::Serial(serial);
                }
                Ok(DeviceConfig::Airspy(cfg))
            }
            #[cfg(feature = "hackrf")]
            "hackrf" => {
                // Parse: hackrf://[device_index]?freq=...&rate=...&gain=...&amp=...&bias_tee=...
                let (device_part, query) = if let Some(q_pos) = rest.find('?') {
                    (&rest[..q_pos], &rest[q_pos + 1..])
                } else {
                    (rest, "")
                };

                let device_index = if device_part.is_empty() {
                    0
                } else {
                    device_part.parse::<usize>().map_err(|_| {
                        Error::other(format!("Invalid hackrf device index: {}", device_part))
                    })?
                };

                // Parse query parameters
                let mut center_freq: Option<u64> = None;
                let mut sample_rate: Option<u32> = None;
                let mut gain = Gain::Auto;
                // Gains of the stages, which prevail over `gain`, as for an Airspy
                let mut stages = Vec::new();
                let mut amp_enable = false;
                let mut bias_tee = false;

                for param in query_params(query) {
                    let (key, value) = param?;
                    match key {
                        "freq" | "frequency" => {
                            center_freq = Some(parse_si_value(value)?);
                        }
                        "rate" | "sample_rate" => {
                            sample_rate = Some(parse_si_value(value)?);
                        }
                        "gain" => {
                            gain = Gain::parse(value)?;
                        }
                        "lna" | "lna_gain" | "vga" | "vga_gain" => {
                            let db: u32 = value
                                .parse()
                                .map_err(|_| Error::other(format!("Invalid {key}: {value}")))?;
                            stages.push(GainElement {
                                name: if key.starts_with("lna") {
                                    GainElementName::Lna
                                } else {
                                    GainElementName::Vga
                                },
                                value_db: f64::from(db),
                            });
                        }
                        "amp" | "amp_enable" => {
                            amp_enable = parse_switch(key, value)?;
                        }
                        "bias_tee" | "bias-tee" => {
                            bias_tee = parse_switch(key, value)?;
                        }
                        _ => {
                            return Err(unknown_param(
                                scheme,
                                key,
                                "freq, rate, gain, lna_gain, vga_gain, amp, bias_tee",
                            ));
                        }
                    }
                }

                let center_freq = center_freq
                    .ok_or_else(|| Error::other("Missing freq parameter".to_string()))?;
                let sample_rate = sample_rate
                    .ok_or_else(|| Error::other("Missing rate parameter".to_string()))?;

                if !stages.is_empty() {
                    gain = Gain::Elements(stages);
                }

                Ok(DeviceConfig::HackRf(hackrf::HackRfConfig {
                    device_index,
                    center_freq,
                    sample_rate,
                    gain,
                    amp_enable,
                    bias_tee,
                }))
            }
            _ => Err(Error::other(format!("Unknown device scheme: {}", scheme))),
        }
    }
}

impl std::fmt::Display for IqFormat {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            IqFormat::Cu8 => write!(f, "cu8"),
            IqFormat::Cs8 => write!(f, "cs8"),
            IqFormat::Cs16 => write!(f, "cs16"),
            IqFormat::Cf32 => write!(f, "cf32"),
        }
    }
}

impl std::str::FromStr for IqFormat {
    type Err = Error;

    fn from_str(s: &str) -> Result<Self> {
        // Canonical names plus the spellings used by other tools: rtl_sdr and
        // acarsdec/dumpvdl2 (`U8`, `S16`, `S16_LE`), GQRX (`fc`) and SoapySDR
        // (`CF32`, `CS16`, ...). Separators are ignored.
        let token = s.trim().to_ascii_lowercase().replace(['_', '-'], "");
        match token.as_str() {
            "cu8" | "u8" => Ok(IqFormat::Cu8),
            "cs8" | "s8" => Ok(IqFormat::Cs8),
            "cs16" | "s16" | "s16le" | "cs16le" | "c16" => Ok(IqFormat::Cs16),
            "cf32" | "f32" | "f32le" | "cf32le" | "fc" | "fc32" | "float" => Ok(IqFormat::Cf32),
            _ => Err(Error::format(format!(
                "Invalid IQ format: '{}' (expected cu8, cs8, cs16 or cf32)",
                s
            ))),
        }
    }
}

impl<'de> Deserialize<'de> for IqFormat {
    fn deserialize<D>(deserializer: D) -> std::result::Result<Self, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        let value = String::deserialize(deserializer)?;
        value
            .parse()
            .map_err(|err: Error| serde::de::Error::custom(err.to_string()))
    }
}

fn is_zstd_path(path: &std::path::Path) -> bool {
    path.extension()
        .and_then(|extension| extension.to_str())
        .is_some_and(|extension| extension.eq_ignore_ascii_case("zst"))
}

/// Synchronous I/Q Data Source (iterable)
///
/// An enum representing different sources of I/Q data that can be read synchronously.
/// Implements [`Iterator`] to yield chunks of I/Q samples as [`Complex<f32>`] vectors.
pub enum IqSource {
    /// Uncompressed file-based IQ source.
    IqFile(iqread::IqRead<std::io::BufReader<std::fs::File>>),
    /// Zstandard-compressed file-based IQ source.
    IqZstdFile(iqread::IqRead<iqread::ZstdIqReader>),
    /// Stdin-based IQ source
    IqStdin(iqread::IqRead<std::io::BufReader<std::io::Stdin>>),
    /// TCP-based IQ source
    IqTcp(iqread::IqRead<std::io::BufReader<std::net::TcpStream>>),
    /// Stereo PCM16 WAV-IQ source.
    WavIqFile(wav_iq::WavIqReader),
    /// Adalm Pluto-based IQ source (requires "pluto" feature)
    #[cfg(feature = "pluto")]
    PlutoSdr(pluto::PlutoSdrReader),
    /// RTL-SDR-based IQ source (requires "rtlsdr" feature)
    #[cfg(feature = "rtlsdr")]
    RtlSdr(rtlsdr::RtlSdrReader),
    /// SoapySDR-based IQ source (requires "soapy" feature)
    #[cfg(feature = "soapy")]
    SoapySdr(soapy::SoapySdrReader),
    /// Airspy-based IQ source (requires "airspy" feature)
    #[cfg(feature = "airspy")]
    Airspy(airspy::AirspySdrReader),
    /// HackRF-based IQ source (requires "hackrf" feature)
    #[cfg(feature = "hackrf")]
    HackRf(hackrf::HackRfReader),
}

impl Iterator for IqSource {
    type Item = error::Result<Vec<Complex<f32>>>;

    fn next(&mut self) -> Option<Self::Item> {
        match self {
            IqSource::IqFile(source) => source.next(),
            IqSource::IqZstdFile(source) => source.next(),
            IqSource::IqStdin(source) => source.next(),
            IqSource::IqTcp(source) => source.next(),
            IqSource::WavIqFile(source) => source.next(),
            #[cfg(feature = "pluto")]
            IqSource::PlutoSdr(source) => source.next(),
            #[cfg(feature = "rtlsdr")]
            IqSource::RtlSdr(source) => source.next(),
            #[cfg(feature = "soapy")]
            IqSource::SoapySdr(source) => source.next(),
            #[cfg(feature = "airspy")]
            IqSource::Airspy(source) => source.next(),
            #[cfg(feature = "hackrf")]
            IqSource::HackRf(source) => source.next(),
        }
    }
}
impl IqSource {
    /// Create a new file-based I/Q source.
    ///
    /// Files ending in `.zst` are decompressed incrementally while reading;
    /// no temporary uncompressed file is created.
    ///
    /// # Example
    ///
    /// ```no_run
    /// use desperado::{IqSource, IqFormat};
    ///
    /// let source = IqSource::from_file(
    ///     "samples.iq",
    ///     100_000_000,  // 100 MHz center frequency
    ///     2_048_000,    // 2.048 MS/s sample rate
    ///     16384,        // 16K samples per chunk
    ///     IqFormat::Cu8
    /// )?;
    ///
    /// for chunk in source {
    ///     let samples = chunk?;
    ///     println!("Read {} samples", samples.len());
    /// }
    /// # Ok::<(), desperado::Error>(())
    /// ```
    pub fn from_file<P: AsRef<std::path::Path>>(
        path: P,
        center_freq: u32,
        sample_rate: u32,
        chunk_size: usize,
        iq_format: IqFormat,
    ) -> error::Result<Self> {
        if is_zstd_path(path.as_ref()) {
            let source = iqread::IqRead::from_zstd_file(
                path,
                center_freq,
                sample_rate,
                chunk_size,
                iq_format,
            )?;
            Ok(IqSource::IqZstdFile(source))
        } else {
            let source =
                iqread::IqRead::from_file(path, center_freq, sample_rate, chunk_size, iq_format)?;
            Ok(IqSource::IqFile(source))
        }
    }

    /// Recordings: jumps to a sample. Compressed files cannot jump (false):
    /// [`IqSource::skip_samples`] forward, or reopen.
    pub fn seek(&mut self, sample: u64) -> error::Result<bool> {
        match self {
            IqSource::IqFile(source) => source.seek(sample).map(|_| true),
            IqSource::WavIqFile(source) => source.seek(sample).map(|_| true),
            _ => Ok(false),
        }
    }

    /// Recordings: skips samples forward (false for other sources).
    pub fn skip_samples(&mut self, samples: u64) -> error::Result<bool> {
        match self {
            IqSource::IqFile(source) => source.skip(samples).map(|_| true),
            IqSource::IqZstdFile(source) => source.skip(samples).map(|_| true),
            _ => Ok(false),
        }
    }

    /// Open a stereo signed-PCM16 WAV-IQ capture.
    ///
    /// The WAV header supplies the sample rate. The left channel is I and the
    /// right channel is Q; decoded-audio WAV input is not accepted here.
    pub fn from_wav_iq_file<P: AsRef<std::path::Path>>(
        path: P,
        chunk_size: usize,
    ) -> error::Result<Self> {
        Ok(IqSource::WavIqFile(wav_iq::WavIqReader::from_file(
            path, chunk_size,
        )?))
    }

    /// Return the WAV header sample rate for a WAV-IQ source.
    pub fn wav_iq_sample_rate(&self) -> Option<u32> {
        match self {
            IqSource::WavIqFile(source) => Some(source.sample_rate()),
            _ => None,
        }
    }

    /// Create a new stdin-based I/Q source
    ///
    /// # Example
    ///
    /// ```no_run
    /// use desperado::{IqSource, IqFormat};
    ///
    /// // Read from piped input: cat samples.iq | my_program
    /// let source = IqSource::from_stdin(
    ///     100_000_000,  // 100 MHz
    ///     2_048_000,    // 2.048 MS/s
    ///     16384,        // 16K samples per chunk
    ///     IqFormat::Cu8
    /// )?;
    /// # Ok::<(), desperado::Error>(())
    /// ```
    pub fn from_stdin(
        center_freq: u32,
        sample_rate: u32,
        chunk_size: usize,
        iq_format: IqFormat,
    ) -> error::Result<IqSource> {
        let source = iqread::IqRead::from_stdin(center_freq, sample_rate, chunk_size, iq_format);
        Ok(IqSource::IqStdin(source))
    }

    pub fn from_tcp(
        addr: &str,
        port: u16,
        center_freq: u32,
        sample_rate: u32,
        chunk_size: usize,
        iq_format: IqFormat,
    ) -> error::Result<Self> {
        let source =
            iqread::IqRead::from_tcp(addr, port, center_freq, sample_rate, chunk_size, iq_format)?;
        Ok(IqSource::IqTcp(source))
    }

    /// Create a new I/Q source from a device configuration
    pub fn from_device_config(config: DeviceConfig) -> error::Result<Self> {
        match config {
            #[cfg(feature = "pluto")]
            DeviceConfig::Pluto(cfg) => {
                let source = pluto::PlutoSdrReader::new(&cfg)?;
                Ok(IqSource::PlutoSdr(source))
            }
            #[cfg(feature = "rtlsdr")]
            DeviceConfig::RtlSdr(cfg) => {
                let source = rtlsdr::RtlSdrReader::new(&cfg)?;
                Ok(IqSource::RtlSdr(source))
            }
            #[cfg(feature = "soapy")]
            DeviceConfig::Soapy(cfg) => {
                let source = soapy::SoapySdrReader::new(&cfg)?;
                Ok(IqSource::SoapySdr(source))
            }
            #[cfg(feature = "airspy")]
            DeviceConfig::Airspy(cfg) => {
                let source = airspy::AirspySdrReader::new(&cfg)?;
                Ok(IqSource::Airspy(source))
            }
            #[cfg(feature = "hackrf")]
            DeviceConfig::HackRf(cfg) => {
                let source = hackrf::HackRfReader::new(&cfg)?;
                Ok(IqSource::HackRf(source))
            }
        }
    }

    #[cfg(feature = "pluto")]
    /// Create a new Adalm Pluto-based I/Q source
    pub fn from_pluto(
        uri: &str,
        center_freq: i64,
        sample_rate: i64,
        gain: f64,
    ) -> error::Result<Self> {
        let config = pluto::PlutoConfig {
            uri: uri.to_string(),
            center_freq,
            sample_rate,
            gain: Gain::Manual(gain),
        };
        let source = pluto::PlutoSdrReader::new(&config)?;
        Ok(IqSource::PlutoSdr(source))
    }

    #[cfg(feature = "rtlsdr")]
    /// Create a new RTL-SDR-based I/Q source
    pub fn from_rtlsdr(
        device_index: usize,
        center_freq: u32,
        sample_rate: u32,
        gain: Option<i32>,
    ) -> error::Result<Self> {
        let config = rtlsdr::RtlSdrConfig {
            device: rtlsdr::DeviceSelector::Index(device_index),
            center_freq,
            sample_rate,
            gain: match gain {
                Some(g) => Gain::Manual((g as f64) / 10.0),
                None => Gain::Auto,
            },
            bias_tee: false,
            freq_correction_ppm: 0,
        };
        let source = rtlsdr::RtlSdrReader::new(&config)?;
        Ok(IqSource::RtlSdr(source))
    }

    #[cfg(feature = "soapy")]
    /// Create a new SoapySDR-based I/Q source
    pub fn from_soapy(
        args: &str,
        channel: usize,
        center_freq: u32,
        sample_rate: u32,
        gain: Gain,
    ) -> error::Result<Self> {
        let config = soapy::SoapyConfig {
            args: args.to_string(),
            center_freq: center_freq as f64,
            sample_rate: sample_rate as f64,
            channel,
            gain,
            bias_tee: false,
        };
        let source = soapy::SoapySdrReader::new(&config)?;
        Ok(IqSource::SoapySdr(source))
    }

    #[cfg(feature = "airspy")]
    /// Create a new Airspy-based I/Q source
    pub fn from_airspy(
        device_index: usize,
        center_freq: u32,
        sample_rate: u32,
        gain: Gain,
    ) -> error::Result<Self> {
        let config = airspy::AirspyConfig::new(device_index, center_freq, sample_rate, gain);
        let source = airspy::AirspySdrReader::new(&config)?;
        Ok(IqSource::Airspy(source))
    }
}

/// Asynchronous I/Q Data Source (streamable)
///
/// An enum representing different sources of I/Q data that can be read asynchronously.
/// Implements [`Stream`] to yield chunks of I/Q samples as [`Complex<f32>`] vectors.
///
/// Use this when you need non-blocking I/O operations in an async runtime.
pub enum IqAsyncSource {
    /// Uncompressed file-based IQ source.
    IqAsyncFile(iqread::IqAsyncRead<tokio::io::BufReader<tokio::fs::File>>),
    /// Zstandard-compressed file-based IQ source.
    IqAsyncZstdFile(Box<iqread::IqAsyncRead<iqread::AsyncZstdIqReader>>),
    /// Stdin-based IQ source
    IqAsyncStdin(iqread::IqAsyncRead<tokio::io::BufReader<tokio::io::Stdin>>),
    /// TCP-based IQ source
    IqAsyncTcp(iqread::IqAsyncRead<tokio::io::BufReader<tokio::net::TcpStream>>),
    /// Adalm Pluto-based IQ source (requires "pluto" feature)
    #[cfg(feature = "pluto")]
    PlutoSdr(pluto::AsyncPlutoSdrReader),
    /// RTL-SDR-based IQ source (requires "rtlsdr" feature)
    #[cfg(feature = "rtlsdr")]
    RtlSdr(rtlsdr::AsyncRtlSdrReader),
    /// SoapySDR-based IQ source (requires "soapy" feature)
    #[cfg(feature = "soapy")]
    SoapySdr(soapy::AsyncSoapySdrReader),
    /// Airspy-based IQ source (requires "airspy" feature)
    #[cfg(feature = "airspy")]
    Airspy(airspy::AsyncAirspySdrReader),
    /// HackRF-based IQ source (requires "hackrf" feature)
    #[cfg(feature = "hackrf")]
    HackRf(hackrf::AsyncHackRfReader),
}

impl IqAsyncSource {
    /// The sample rates the device supports, when it says (Airspy).
    pub fn supported_sample_rates(&self) -> Option<Vec<u32>> {
        match self {
            #[cfg(feature = "airspy")]
            IqAsyncSource::Airspy(source) => {
                Some(source.supported_sample_rates().to_vec()).filter(|rates| !rates.is_empty())
            }
            _ => None,
        }
    }

    /// Retune center frequency on supported live SDR sources.
    pub fn tune(&self, _center_freq: u32) -> error::Result<()> {
        match self {
            #[cfg(feature = "rtlsdr")]
            IqAsyncSource::RtlSdr(source) => source.tune(_center_freq),
            #[cfg(feature = "airspy")]
            IqAsyncSource::Airspy(source) => source.tune(_center_freq),
            #[cfg(feature = "hackrf")]
            IqAsyncSource::HackRf(source) => source.tune(_center_freq as u64),
            _ => Err(error::Error::other(
                "Retune is only supported for RTL-SDR/Airspy/HackRF async sources".to_string(),
            )),
        }
    }

    /// Stop a live SDR source and wait for its bridge thread to exit.
    ///
    /// Dropping a source only requests best-effort nonblocking shutdown. Call this
    /// method when deterministic live-stream cleanup is required.
    pub async fn stop(&mut self) -> error::Result<()> {
        match self {
            #[cfg(feature = "rtlsdr")]
            IqAsyncSource::RtlSdr(source) => source.stop().await,
            #[cfg(feature = "airspy")]
            IqAsyncSource::Airspy(source) => source.stop().await,
            #[cfg(feature = "hackrf")]
            IqAsyncSource::HackRf(source) => source.stop().await,
            #[cfg(feature = "soapy")]
            IqAsyncSource::SoapySdr(source) => source.stop().await,
            _ => Err(error::Error::other(
                "Explicit stop is only supported for live SDR async sources",
            )),
        }
    }

    /// Adjust tuner gain on supported live SDR sources.
    ///
    /// Returns an error for source types that do not support runtime gain
    /// adjustment (e.g., file sources, SoapySDR).
    pub fn set_gain(&self, _gain: Gain) -> error::Result<()> {
        match self {
            #[cfg(feature = "rtlsdr")]
            IqAsyncSource::RtlSdr(source) => {
                source.adjust(crate::rtlsdr::RtlSdrMessage::Gain(_gain))
            }
            #[cfg(feature = "airspy")]
            IqAsyncSource::Airspy(source) => {
                source.adjust(crate::airspy::AirspyMessage::Gain(_gain))
            }
            #[cfg(feature = "hackrf")]
            IqAsyncSource::HackRf(source) => source.set_gain(_gain),
            _ => Err(error::Error::other(
                "Runtime gain adjustment is not supported for this source type",
            )),
        }
    }

    /// Turn the bias tee (DC power on the antenna connector) on or off while
    /// receiving, on an RTL-SDR or an Airspy.
    ///
    /// It is turned off when the source is closed.
    pub fn set_bias_tee(&self, _on: bool) -> error::Result<()> {
        match self {
            #[cfg(feature = "rtlsdr")]
            IqAsyncSource::RtlSdr(source) => {
                source.adjust(crate::rtlsdr::RtlSdrMessage::BiasTee(_on))
            }
            #[cfg(feature = "airspy")]
            IqAsyncSource::Airspy(source) => {
                source.adjust(crate::airspy::AirspyMessage::BiasTee(_on))
            }
            _ => Err(error::Error::other(
                "The bias tee can only be changed while receiving from an RTL-SDR or an Airspy",
            )),
        }
    }

    /// Create a new file-based asynchronous I/Q source.
    ///
    /// Files ending in `.zst` are decompressed incrementally while reading;
    /// no temporary uncompressed file is created.
    ///
    /// # Example
    ///
    /// ```no_run
    /// use desperado::{IqAsyncSource, IqFormat};
    /// use futures::StreamExt;
    ///
    /// # #[tokio::main]
    /// # async fn main() -> Result<(), desperado::Error> {
    /// let mut source = IqAsyncSource::from_file(
    ///     "samples.iq",
    ///     100_000_000,  // 100 MHz
    ///     2_048_000,    // 2.048 MS/s
    ///     16384,        // 16K samples per chunk
    ///     IqFormat::Cu8
    /// ).await?;
    ///
    /// while let Some(chunk) = source.next().await {
    ///     let samples = chunk?;
    ///     println!("Read {} samples", samples.len());
    /// }
    /// # Ok(())
    /// # }
    /// ```
    pub async fn from_file<P: AsRef<std::path::Path>>(
        path: P,
        center_freq: u32,
        sample_rate: u32,
        chunk_size: usize,
        iq_format: IqFormat,
    ) -> error::Result<Self> {
        if is_zstd_path(path.as_ref()) {
            let source = iqread::IqAsyncRead::from_zstd_file(
                path,
                center_freq,
                sample_rate,
                chunk_size,
                iq_format,
            )
            .await?;
            Ok(IqAsyncSource::IqAsyncZstdFile(Box::new(source)))
        } else {
            let source = iqread::IqAsyncRead::from_file(
                path,
                center_freq,
                sample_rate,
                chunk_size,
                iq_format,
            )
            .await?;
            Ok(IqAsyncSource::IqAsyncFile(source))
        }
    }

    /// Create a new stdin-based asynchronous I/Q source
    ///
    /// # Example
    ///
    /// ```no_run
    /// use desperado::{IqAsyncSource, IqFormat};
    ///
    /// # #[tokio::main]
    /// # async fn main() -> Result<(), desperado::Error> {
    /// let source = IqAsyncSource::from_stdin(
    ///     100_000_000,  // 100 MHz
    ///     2_048_000,    // 2.048 MS/s
    ///     16384,
    ///     IqFormat::Cu8
    /// );
    /// # Ok(())
    /// # }
    /// ```
    pub fn from_stdin(
        center_freq: u32,
        sample_rate: u32,
        chunk_size: usize,
        iq_format: IqFormat,
    ) -> Self {
        let source =
            iqread::IqAsyncRead::from_stdin(center_freq, sample_rate, chunk_size, iq_format);
        IqAsyncSource::IqAsyncStdin(source)
    }

    /// Create a new TCP-based asynchronous I/Q source
    pub async fn from_tcp(
        addr: &str,
        port: u16,
        center_freq: u32,
        sample_rate: u32,
        chunk_size: usize,
        iq_format: IqFormat,
    ) -> error::Result<Self> {
        let source = iqread::IqAsyncRead::from_tcp(
            addr,
            port,
            center_freq,
            sample_rate,
            chunk_size,
            iq_format,
        )
        .await?;
        Ok(IqAsyncSource::IqAsyncTcp(source))
    }

    #[cfg(feature = "pluto")]
    /// Create a new Adalm Pluto-based asynchronous I/Q source
    pub async fn from_pluto(
        uri: &str,
        center_freq: i64,
        sample_rate: i64,
        gain: f64,
    ) -> error::Result<Self> {
        let config = pluto::PlutoConfig {
            uri: uri.to_string(),
            center_freq,
            sample_rate,
            gain: Gain::Manual(gain),
        };
        let source = pluto::AsyncPlutoSdrReader::new(&config).await?;
        Ok(IqAsyncSource::PlutoSdr(source))
    }

    #[cfg(feature = "rtlsdr")]
    /// Create a new RTL-SDR-based asynchronous I/Q source
    pub async fn from_rtlsdr(
        device_index: usize,
        center_freq: u32,
        sample_rate: u32,
        gain: Option<i32>,
    ) -> error::Result<Self> {
        let config = rtlsdr::RtlSdrConfig {
            device: rtlsdr::DeviceSelector::Index(device_index),
            center_freq,
            sample_rate,
            gain: match gain {
                Some(g) => Gain::Manual((g as f64) / 10.0),
                None => Gain::Auto,
            },
            bias_tee: false,
            freq_correction_ppm: 0,
        };
        let async_reader = rtlsdr::AsyncRtlSdrReader::new(&config)?;
        Ok(IqAsyncSource::RtlSdr(async_reader))
    }

    #[cfg(feature = "soapy")]
    /// Create a new SoapySDR-based asynchronous I/Q source
    pub async fn from_soapy(
        args: &str,
        channel: usize,
        center_freq: u32,
        sample_rate: u32,
        gain: Gain,
    ) -> error::Result<Self> {
        let config = soapy::SoapyConfig {
            args: args.to_string(),
            center_freq: center_freq as f64,
            sample_rate: sample_rate as f64,
            channel,
            gain,
            bias_tee: false,
        };
        let async_reader = soapy::AsyncSoapySdrReader::new(&config)?;
        Ok(IqAsyncSource::SoapySdr(async_reader))
    }

    #[cfg(feature = "airspy")]
    /// Create a new Airspy-based asynchronous I/Q source
    pub async fn from_airspy(
        device_index: Option<usize>,
        center_freq: u32,
        sample_rate: u32,
        gain: Gain,
        lna_gain: Option<u8>,
        mixer_gain: Option<u8>,
        vga_gain: Option<u8>,
    ) -> error::Result<Self> {
        let config = airspy::AirspyConfig {
            device: match device_index {
                Some(idx) => airspy::DeviceSelector::Index(idx),
                None => airspy::DeviceSelector::Index(0),
            },
            center_freq,
            sample_rate,
            gain,
            bias_tee: false,
            packing: false,
            lna_gain,
            mixer_gain,
            vga_gain,
            gain_mode: airspy::AirspyGainMode::default(),
        };
        let async_reader = airspy::AsyncAirspySdrReader::new(&config)?;
        Ok(IqAsyncSource::Airspy(async_reader))
    }

    /// Create a new asynchronous I/Q source from a DeviceConfig
    ///
    /// This is a convenience method that dispatches to the appropriate device-specific
    /// constructor based on the DeviceConfig variant.
    #[cfg(any(
        feature = "rtlsdr",
        feature = "pluto",
        feature = "soapy",
        feature = "airspy",
        feature = "hackrf"
    ))]
    pub async fn from_device_config(config: &DeviceConfig) -> error::Result<Self> {
        match config {
            #[cfg(feature = "rtlsdr")]
            DeviceConfig::RtlSdr(cfg) => {
                let async_reader = rtlsdr::AsyncRtlSdrReader::new(cfg)?;
                Ok(IqAsyncSource::RtlSdr(async_reader))
            }
            #[cfg(feature = "pluto")]
            DeviceConfig::Pluto(cfg) => {
                let async_reader = pluto::AsyncPlutoSdrReader::new(cfg).await?;
                Ok(IqAsyncSource::PlutoSdr(async_reader))
            }
            #[cfg(feature = "soapy")]
            DeviceConfig::Soapy(cfg) => {
                let async_reader = soapy::AsyncSoapySdrReader::new(cfg)?;
                Ok(IqAsyncSource::SoapySdr(async_reader))
            }
            #[cfg(feature = "airspy")]
            DeviceConfig::Airspy(cfg) => {
                let async_reader = airspy::AsyncAirspySdrReader::new(cfg)?;
                Ok(IqAsyncSource::Airspy(async_reader))
            }
            #[cfg(feature = "hackrf")]
            DeviceConfig::HackRf(cfg) => {
                let async_reader = hackrf::AsyncHackRfReader::new(cfg)?;
                Ok(IqAsyncSource::HackRf(async_reader))
            }
        }
    }
}

impl Stream for IqAsyncSource {
    type Item = error::Result<Vec<Complex<f32>>>;

    fn poll_next(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Option<Self::Item>> {
        match self.get_mut() {
            IqAsyncSource::IqAsyncFile(source) => Pin::new(source).poll_next(cx),
            IqAsyncSource::IqAsyncZstdFile(source) => Pin::new(source.as_mut()).poll_next(cx),
            IqAsyncSource::IqAsyncStdin(source) => Pin::new(source).poll_next(cx),
            IqAsyncSource::IqAsyncTcp(source) => Pin::new(source).poll_next(cx),
            #[cfg(feature = "pluto")]
            IqAsyncSource::PlutoSdr(source) => Pin::new(source).poll_next(cx),
            #[cfg(feature = "rtlsdr")]
            IqAsyncSource::RtlSdr(source) => Pin::new(source).poll_next(cx),
            #[cfg(feature = "soapy")]
            IqAsyncSource::SoapySdr(source) => Pin::new(source).poll_next(cx),
            #[cfg(feature = "airspy")]
            IqAsyncSource::Airspy(source) => Pin::new(source).poll_next(cx),
            #[cfg(feature = "hackrf")]
            IqAsyncSource::HackRf(source) => Pin::new(source).poll_next(cx),
        }
    }
}

fn convert_bytes_to_complex(format: IqFormat, buffer: &[u8]) -> Vec<Complex<f32>> {
    match format {
        IqFormat::Cu8 => buffer
            .as_chunks::<2>()
            .0
            .iter()
            .map(|c| Complex::new((c[0] as f32 - 127.5) / 128.0, (c[1] as f32 - 127.5) / 128.0))
            .collect(),
        IqFormat::Cs8 => buffer
            .as_chunks::<2>()
            .0
            .iter()
            .map(|c| Complex::new((c[0] as i8) as f32 / 128.0, (c[1] as i8) as f32 / 128.0))
            .collect(),
        IqFormat::Cs16 => buffer
            .as_chunks::<4>()
            .0
            .iter()
            .map(|c| {
                Complex::new(
                    i16::from_le_bytes([c[0], c[1]]) as f32 / 32768.0,
                    i16::from_le_bytes([c[2], c[3]]) as f32 / 32768.0,
                )
            })
            .collect(),
        IqFormat::Cf32 => buffer
            .as_chunks::<8>()
            .0
            .iter()
            .map(|c| {
                Complex::new(
                    f32::from_le_bytes([c[0], c[1], c[2], c[3]]),
                    f32::from_le_bytes([c[4], c[5], c[6], c[7]]),
                )
            })
            .collect(),
    }
}

#[cfg(test)]
mod tests {

    #[cfg(feature = "rtlsdr")]
    #[test]
    fn rtlsdr_uri_selects_a_dongle_by_serial() {
        use std::str::FromStr;
        let config =
            DeviceConfig::from_str("rtlsdr://?serial=00000102&freq=116M&rate=2.4M").unwrap();
        let DeviceConfig::RtlSdr(rtl) = config else {
            panic!("an RTL-SDR")
        };
        assert_eq!(
            rtl.device,
            rtlsdr::DeviceSelector::Filter {
                manufacturer: None,
                product: None,
                serial: Some("00000102".into())
            }
        );
        let DeviceConfig::RtlSdr(rtl) =
            DeviceConfig::from_str("rtlsdr://1?freq=116M&rate=2.4M").unwrap()
        else {
            panic!("an RTL-SDR")
        };
        assert_eq!(rtl.device, rtlsdr::DeviceSelector::Index(1));
    }

    #[cfg(feature = "airspy")]
    #[test]
    #[allow(unreachable_patterns)] // with this device alone
    fn airspy_uri_options() {
        let airspy = |options: &str| {
            let uri = format!("airspy://1?freq=1090M&rate=6M{options}");
            match uri.parse::<DeviceConfig>().unwrap() {
                DeviceConfig::Airspy(config) => config,
                other => panic!("{other:?}"),
            }
        };
        let config = airspy("");
        assert_eq!(config.device, airspy::DeviceSelector::Index(1));
        assert!(!config.bias_tee);

        let config = airspy("&bias_tee=on&serial=0x35AC63DC2D8C7A4F&lna_gain=14&vga=9");
        assert_eq!(
            config.device,
            airspy::DeviceSelector::Serial(0x35AC_63DC_2D8C_7A4F)
        );
        assert!(config.bias_tee);
        assert_eq!((config.lna_gain, config.vga_gain), (Some(14), Some(9)));
    }

    #[cfg(feature = "hackrf")]
    #[test]
    #[allow(unreachable_patterns)] // with this device alone
    fn hackrf_uri_stage_gains() {
        let gain = |options: &str| {
            let uri = format!("hackrf://?freq=1032M&rate=16M&{options}");
            match uri.parse::<DeviceConfig>().unwrap() {
                DeviceConfig::HackRf(config) => config.gain,
                other => panic!("{other:?}"),
            }
        };
        let stages = Gain::parse("LNA=16,VGA=34").unwrap();
        assert_eq!(gain("lna_gain=16&vga_gain=34"), stages);
        assert_eq!(gain("gain=LNA=16,VGA=34"), stages);
        // Also over the default gain that applications add
        assert_eq!(gain("lna=16&vga=34&gain=72"), stages);
        assert_eq!(gain("gain=72"), Gain::Manual(72.0));
    }

    #[cfg(all(feature = "rtlsdr", feature = "airspy", feature = "hackrf"))]
    #[test]
    fn device_uri_refuses_what_it_would_ignore() {
        for scheme in ["rtlsdr", "airspy", "hackrf"] {
            for (options, expected) in [
                ("gian=12", "'gian'"),
                ("bias_tee", "'bias_tee' has no value"),
                ("bias_tee=maybe", "'maybe'"),
            ] {
                let uri = format!("{scheme}://0?freq=100M&rate=2.4M&{options}");
                let error = uri.parse::<DeviceConfig>().unwrap_err().to_string();
                assert!(error.contains(expected), "{uri}: {error}");
            }
        }
        assert!(
            "airspy://?freq=100M&rate=6M&serial=abc"
                .parse::<DeviceConfig>()
                .is_err()
        );
        assert!(
            "hackrf://?freq=100M&rate=2M&serial=1"
                .parse::<DeviceConfig>()
                .is_err()
        );
    }

    use super::*;

    #[test]
    fn test_iqformat_display() {
        assert_eq!(IqFormat::Cu8.to_string(), "cu8");
        assert_eq!(IqFormat::Cs8.to_string(), "cs8");
        assert_eq!(IqFormat::Cs16.to_string(), "cs16");
        assert_eq!(IqFormat::Cf32.to_string(), "cf32");
    }

    #[test]
    fn test_iqformat_fromstr() {
        assert_eq!("cu8".parse::<IqFormat>().unwrap(), IqFormat::Cu8);
        assert_eq!("cs8".parse::<IqFormat>().unwrap(), IqFormat::Cs8);
        assert_eq!("cs16".parse::<IqFormat>().unwrap(), IqFormat::Cs16);
        assert_eq!("cf32".parse::<IqFormat>().unwrap(), IqFormat::Cf32);
    }

    #[test]
    fn test_iqformat_fromstr_case_insensitive() {
        assert_eq!("CU8".parse::<IqFormat>().unwrap(), IqFormat::Cu8);
        assert_eq!("Cs8".parse::<IqFormat>().unwrap(), IqFormat::Cs8);
        assert_eq!("CS16".parse::<IqFormat>().unwrap(), IqFormat::Cs16);
        assert_eq!("CF32".parse::<IqFormat>().unwrap(), IqFormat::Cf32);
    }

    #[test]
    fn test_iqformat_fromstr_invalid() {
        assert!("invalid".parse::<IqFormat>().is_err());
        assert!("cu16".parse::<IqFormat>().is_err());
        assert!("".parse::<IqFormat>().is_err());
    }

    #[test]
    fn test_iqformat_roundtrip() {
        let formats = [IqFormat::Cu8, IqFormat::Cs8, IqFormat::Cs16, IqFormat::Cf32];
        for format in formats {
            let s = format.to_string();
            let parsed: IqFormat = s.parse().unwrap();
            assert_eq!(parsed, format);
        }
    }

    #[test]
    #[cfg(feature = "pluto")]
    fn test_pluto_uri_parsing() {
        use std::str::FromStr;

        // Test IP address
        let config = DeviceConfig::from_str("pluto://192.168.2.1?freq=1090M&rate=2.4M").unwrap();
        if let DeviceConfig::Pluto(pluto_config) = config {
            assert_eq!(pluto_config.uri, "192.168.2.1");
        } else {
            panic!("Expected PlutoSDR config");
        }

        // Test explicit ip: prefix
        let config = DeviceConfig::from_str("pluto://ip:192.168.2.1?freq=1090M&rate=2.4M").unwrap();
        if let DeviceConfig::Pluto(pluto_config) = config {
            assert_eq!(pluto_config.uri, "ip:192.168.2.1");
        } else {
            panic!("Expected PlutoSDR config");
        }

        // Test USB with triple slash (for URIs containing colons)
        let config = DeviceConfig::from_str("pluto:///usb:1.18.5?freq=1090M&rate=2.4M").unwrap();
        if let DeviceConfig::Pluto(pluto_config) = config {
            assert_eq!(pluto_config.uri, "usb:1.18.5");
        } else {
            panic!("Expected PlutoSDR config");
        }

        // Test simple USB
        let config = DeviceConfig::from_str("pluto:///usb:?freq=1090M&rate=2.4M").unwrap();
        if let DeviceConfig::Pluto(pluto_config) = config {
            assert_eq!(pluto_config.uri, "usb:");
        } else {
            panic!("Expected PlutoSDR config");
        }
    }
}
