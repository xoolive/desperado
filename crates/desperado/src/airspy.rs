//! Airspy SDR I/Q Data Source Module
//! (requires the `airspy` feature)
//!
//! This module provides functionality to read I/Q samples from Airspy devices
//! (R2, Mini, HF+), both synchronously and asynchronously. It uses the `rs_spy`
//! crate to interface with the Airspy hardware.
//!
//! # Sample Format
//!
//! Airspy hardware outputs **REAL samples** from a single ADC sampling the
//! IF (Intermediate Frequency) output from the R820T tuner chip.
//!
//! This module converts real samples to complex I/Q using the `IqConverter`
//! from rs-spy, which implements libairspy-compatible Fs/4 frequency translation:
//!
//! 1. **DC Removal**: High-pass filter to remove DC offset
//! 2. **Fs/4 Translation**: Frequency shift by sample_rate/4
//! 3. **Half-band FIR Filter**: 47-tap filter for I channel
//! 4. **Delay Line**: Matches group delay for Q channel
//!
//! This provides proper I/Q samples without requiring frequency offset compensation.
//!
//! A signal at the full scale of the ADC has an amplitude of 1. The filter may
//! take the I channel of a clipped signal above it: conversions to integers must
//! saturate.
//!
//! With strong signals and a high gain, the tuner saturates before the ADC: samples
//! were then seen to stop at about 0.75, below the threshold of the clipping ratio.
//!
//! # Example
//!
//! ```no_run
//! use desperado::airspy::{AirspyConfig, AirspySdrReader};
//! use desperado::Gain;
//!
//! let config = AirspyConfig::new(0, 100_000_000, 6_000_000, Gain::Auto);
//! let reader = AirspySdrReader::new(&config)?;
//!
//! for samples in reader.take(10) {
//!     let samples = samples?;
//!     println!("Received {} samples", samples.len());
//! }
//! # Ok::<(), desperado::Error>(())
//! ```

use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};

use futures::Stream;
use num_complex::Complex;
use rs_spy::{Airspy, AirspyGainStages, IqConverter, RECOMMENDED_BUFFER_SIZE};
use tracing::{debug, info, warn};

use crate::{Gain, GainElementName, error, lifecycle};

/// Airspy gain preset mode
///
/// Controls which gain lookup tables are used when `Gain::Manual(dB)` is applied.
///
/// - **Sensitivity** (default): Optimizes for weak-signal reception (e.g. FM radio).
///   Uses `set_sensitivity_gain()` internally.
/// - **Linearity**: Optimizes for signal linearity, important for multi-carrier
///   modulation such as OFDM/DAB where intermodulation distortion matters more than
///   raw sensitivity. Uses `set_linearity_gain()` internally.
///   welle.io defaults to linearity gain 10 for Airspy DAB reception.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AirspyGainMode {
    /// Sensitivity-optimized gain presets (default, best for FM)
    Sensitivity,
    /// Linearity-optimized gain presets (best for DAB/OFDM)
    Linearity,
}

#[allow(clippy::derivable_impls)]
impl Default for AirspyGainMode {
    fn default() -> Self {
        AirspyGainMode::Sensitivity
    }
}

/// Device selector for Airspy devices
#[derive(Debug, Clone, PartialEq)]
pub enum DeviceSelector {
    /// Select device by index (0 for first device)
    Index(usize),
    /// Select device by serial number
    Serial(u64),
}

impl Default for DeviceSelector {
    fn default() -> Self {
        DeviceSelector::Index(0)
    }
}

/// Airspy SDR configuration
///
/// # Sample Rate Note
///
/// Sample rate selection is most reliable when using the default rate (index 0,
/// typically 6 MSPS for Airspy Mini). Switching to non-default sample rates may
/// require the device to be in a specific state. If you encounter sample rate
/// errors, try using the highest available rate (index 0) or power-cycling the device.
#[derive(Debug, Clone, PartialEq)]
pub struct AirspyConfig {
    /// Device selector (index or serial)
    pub device: DeviceSelector,
    /// Center frequency in Hz (24 MHz to 1.8 GHz for Mini)
    pub center_freq: u32,
    /// Sample rate in Hz (must match one of the device's supported rates)
    pub sample_rate: u32,
    /// Gain configuration
    pub gain: Gain,
    /// Enable bias tee / RF bias (DC on antenna port)
    pub bias_tee: bool,
    /// Enable 12-bit sample packing (default: false = 16-bit samples)
    pub packing: bool,
    /// LNA gain (0-14), None for default/auto
    pub lna_gain: Option<u8>,
    /// Mixer gain (0-15), None for default/auto
    pub mixer_gain: Option<u8>,
    /// VGA gain (0-15), None for default/auto
    pub vga_gain: Option<u8>,
    /// Gain preset mode (Sensitivity vs Linearity)
    pub gain_mode: AirspyGainMode,
}

impl AirspyConfig {
    /// Create a new Airspy configuration with device index
    ///
    /// # Arguments
    ///
    /// * `device_index` - Zero-based device index
    /// * `center_freq` - Center frequency in Hz
    /// * `sample_rate` - Sample rate in Hz (must be supported by device)
    /// * `gain` - Gain configuration (Auto, Manual dB, or per-element)
    pub fn new(device_index: usize, center_freq: u32, sample_rate: u32, gain: Gain) -> Self {
        Self {
            device: DeviceSelector::Index(device_index),
            center_freq,
            sample_rate,
            gain,
            bias_tee: false,
            packing: false,
            lna_gain: None,
            mixer_gain: None,
            vga_gain: None,
            gain_mode: AirspyGainMode::default(),
        }
    }

    /// Create a new Airspy configuration with serial number selection
    pub fn new_with_serial(serial: u64, center_freq: u32, sample_rate: u32, gain: Gain) -> Self {
        Self {
            device: DeviceSelector::Serial(serial),
            center_freq,
            sample_rate,
            gain,
            bias_tee: false,
            packing: false,
            lna_gain: None,
            mixer_gain: None,
            vga_gain: None,
            gain_mode: AirspyGainMode::default(),
        }
    }
}

/// Device information for Airspy devices
#[derive(Debug, Clone, PartialEq)]
pub struct AirspyDeviceInfo {
    /// Device index (0-based)
    pub index: usize,
    /// Board ID (0 = AIRSPY, 1 = AIRSPY MINI, etc.)
    pub board_id: u32,
    /// Firmware version string
    pub firmware_version: String,
    /// Part IDs (two u32 values)
    pub part_id: [u32; 2],
    /// Serial number
    pub serial_number: u64,
    /// Supported sample rates in Hz
    pub supported_sample_rates: Vec<u32>,
}

impl AirspyDeviceInfo {
    /// Get a human-readable board name
    pub fn board_name(&self) -> &'static str {
        match self.board_id {
            0 => "AIRSPY",
            1 => "AIRSPY MINI",
            2 => "AIRSPY HF+",
            _ => "AIRSPY (Unknown)",
        }
    }
}

/// List all available Airspy devices
///
/// Returns a list of detected Airspy devices with their information.
/// This can be used to discover what devices are available and their properties.
///
/// # Examples
///
/// ```no_run
/// use desperado::airspy::list_devices;
///
/// match list_devices() {
///     Ok(devices) => {
///         println!("Found {} Airspy device(s):", devices.len());
///         for dev in devices {
///             println!("  [{}] {} - {} (SN: 0x{:016X})",
///                      dev.index, dev.board_name(), dev.firmware_version, dev.serial_number);
///         }
///     }
///     Err(e) => eprintln!("Error listing devices: {}", e),
/// }
/// ```
pub fn list_devices() -> error::Result<Vec<AirspyDeviceInfo>> {
    let device_strings = Airspy::list_devices()
        .map_err(|e| error::Error::device(format!("Failed to enumerate Airspy devices: {}", e)))?;

    let mut devices = Vec::new();
    for (index, _) in device_strings.iter().enumerate() {
        // Open device to query info
        match Airspy::open_by_index(index) {
            Ok(device) => {
                let board_id = device.board_id().unwrap_or(0);
                let firmware_version = device.version().unwrap_or_default();
                let (part_id_1, part_id_2, serial_number) =
                    device.board_partid_serialno().unwrap_or((0, 0, 0));
                let supported_sample_rates = device.supported_sample_rates().unwrap_or_default();

                devices.push(AirspyDeviceInfo {
                    index,
                    board_id,
                    firmware_version,
                    part_id: [part_id_1, part_id_2],
                    serial_number,
                    supported_sample_rates,
                });
            }
            Err(e) => {
                // Device exists but we can't open it (permissions, busy, etc.)
                warn!(index, error = %e, "Could not open Airspy device");
            }
        }
    }

    Ok(devices)
}

/// Helper function to open Airspy device based on selector
fn open_device_with_selector(selector: &DeviceSelector) -> error::Result<Airspy> {
    match selector {
        DeviceSelector::Index(idx) => {
            Airspy::open_by_index(*idx).map_err(|e| error::Error::device(e.to_string()))
        }
        DeviceSelector::Serial(serial) => {
            // Enumerate devices and find matching serial
            let devices = list_devices()?;
            for dev in devices {
                if dev.serial_number == *serial {
                    return Airspy::open_by_index(dev.index)
                        .map_err(|e| error::Error::device(e.to_string()));
                }
            }
            Err(error::Error::device(format!(
                "No Airspy device found with serial 0x{:016X}",
                serial
            )))
        }
    }
}

/// Configure gain on Airspy device based on Gain enum and gain mode
fn configure_gain(
    device: &Airspy,
    gain: &Gain,
    gain_mode: AirspyGainMode,
    lna: Option<u8>,
    mixer: Option<u8>,
    vga: Option<u8>,
) -> error::Result<()> {
    // If individual gains are specified, apply them directly
    if let Some(lna_val) = lna {
        device
            .set_lna_gain(lna_val)
            .map_err(|e| error::Error::device(format!("Failed to set LNA gain: {}", e)))?;
    }
    if let Some(mixer_val) = mixer {
        device
            .set_mixer_gain(mixer_val)
            .map_err(|e| error::Error::device(format!("Failed to set Mixer gain: {}", e)))?;
    }
    if let Some(vga_val) = vga {
        device
            .set_vga_gain(vga_val)
            .map_err(|e| error::Error::device(format!("Failed to set VGA gain: {}", e)))?;
    }

    // If individual gains are specified, skip the normal gain configuration
    if lna.is_some() || mixer.is_some() || vga.is_some() {
        // Disable AGC when using manual gains
        device
            .set_lna_agc(false)
            .map_err(|e| error::Error::device(format!("Failed to disable LNA AGC: {}", e)))?;
        device
            .set_mixer_agc(false)
            .map_err(|e| error::Error::device(format!("Failed to disable Mixer AGC: {}", e)))?;
        return Ok(());
    }

    // Otherwise use the standard gain configuration
    match gain {
        Gain::Auto => {
            // Enable AGC for both LNA and Mixer
            device
                .set_lna_agc(true)
                .map_err(|e| error::Error::device(format!("Failed to enable LNA AGC: {}", e)))?;
            device
                .set_mixer_agc(true)
                .map_err(|e| error::Error::device(format!("Failed to enable Mixer AGC: {}", e)))?;
            // VGA gain: set to middle value when using AGC
            device
                .set_vga_gain(8)
                .map_err(|e| error::Error::device(format!("Failed to set VGA gain: {}", e)))?;
        }
        Gain::Manual(db) => {
            // Map dB value (0-50 range typical) to Airspy's gain preset (0-21)
            // This is an approximation; actual dB depends on frequency and other factors
            let level = ((*db / 50.0) * 21.0).clamp(0.0, 21.0) as u8;
            match gain_mode {
                AirspyGainMode::Linearity => {
                    device.set_linearity_gain(level).map_err(|e| {
                        error::Error::device(format!("Failed to set linearity gain: {}", e))
                    })?;
                    info!(level, "Airspy linearity gain set");
                }
                AirspyGainMode::Sensitivity => {
                    device.set_sensitivity_gain(level).map_err(|e| {
                        error::Error::device(format!("Failed to set sensitivity gain: {}", e))
                    })?;
                    info!(level, "Airspy sensitivity gain set");
                }
            }
        }
        Gain::Elements(elements) => {
            // Disable AGC when using element-based gain
            device
                .set_lna_agc(false)
                .map_err(|e| error::Error::device(format!("Failed to disable LNA AGC: {}", e)))?;
            device
                .set_mixer_agc(false)
                .map_err(|e| error::Error::device(format!("Failed to disable Mixer AGC: {}", e)))?;

            for element in elements {
                match &element.name {
                    GainElementName::Lna => {
                        // The direct driver clamps and warns when needed.
                        let gain = element.value_db as u8;
                        device.set_lna_gain(gain).map_err(|e| {
                            error::Error::device(format!("Failed to set LNA gain: {}", e))
                        })?;
                    }
                    GainElementName::Mix => {
                        // The direct driver clamps and warns when needed.
                        let gain = element.value_db as u8;
                        device.set_mixer_gain(gain).map_err(|e| {
                            error::Error::device(format!("Failed to set Mixer gain: {}", e))
                        })?;
                    }
                    GainElementName::Vga => {
                        // The direct driver clamps and warns when needed.
                        let gain = element.value_db as u8;
                        device.set_vga_gain(gain).map_err(|e| {
                            error::Error::device(format!("Failed to set VGA gain: {}", e))
                        })?;
                    }
                    other => {
                        warn!(element = ?other, "Airspy does not support gain element, ignoring");
                    }
                }
            }
        }
    }
    Ok(())
}

/// Synchronous Airspy I/Q Reader
///
/// Provides an iterator-based interface for reading I/Q samples from Airspy devices.
/// Each call to `next()` returns a chunk of `Complex<f32>` samples.
///
/// # Example
///
/// ```no_run
/// use desperado::airspy::{AirspyConfig, AirspySdrReader};
/// use desperado::Gain;
///
/// let config = AirspyConfig::new(0, 100_000_000, 6_000_000, Gain::Auto);
/// let mut reader = AirspySdrReader::new(&config)?;
///
/// for result in reader.take(10) {
///     let samples = result?;
///     println!("Got {} samples", samples.len());
/// }
/// # Ok::<(), desperado::Error>(())
/// ```
pub struct AirspySdrReader {
    device: Airspy,
    buf: Vec<u8>,
    float_buf: Vec<f32>,
    iq_converter: IqConverter,
    packing: bool,
}

/// Convert raw Airspy USB bytes to f32 samples.
///
/// Airspy hardware stores 12-bit ADC values in the lower 12 bits of each 16-bit word
/// (upper 4 bits are always zero).
///
/// They come out in ±2, twice what libairspy's `convert_samples_float` gives:
/// a real signal has half its amplitude in the band that `IqConverter` keeps, so
/// that a full-scale one is then at ±1, as with the other devices.
fn convert_airspy_real_to_f32(bytes: &[u8], out: &mut [f32]) -> usize {
    let num_samples = bytes.len() / 2;
    for (i, chunk) in bytes.as_chunks::<2>().0.iter().enumerate() {
        let raw = u16::from_le_bytes([chunk[0], chunk[1]]);
        out[i] = (raw as f32 - 2048.0) / 1024.0;
    }
    num_samples
}

impl AirspySdrReader {
    /// Create a new synchronous Airspy reader
    ///
    /// Opens the device, configures it according to the provided config,
    /// and starts streaming.
    pub fn new(config: &AirspyConfig) -> error::Result<Self> {
        let device = open_device_with_selector(&config.device)?;

        // Set frequency directly - no offset needed!
        // The IqConverter performs Fs/4 translation which brings the IF signal to baseband.
        device
            .set_freq(config.center_freq)
            .map_err(|e| error::Error::device(format!("Failed to set frequency: {}", e)))?;

        // Configure gain
        configure_gain(
            &device,
            &config.gain,
            config.gain_mode,
            config.lna_gain,
            config.mixer_gain,
            config.vga_gain,
        )?;

        // Set RF bias (Bias-T)
        device
            .set_rf_bias(config.bias_tee)
            .map_err(|e| error::Error::device(format!("Failed to set RF bias: {}", e)))?;

        // Set packing mode
        device
            .set_packing(config.packing)
            .map_err(|e| error::Error::device(format!("Failed to set packing: {}", e)))?;

        // Set requested sample rate BEFORE starting RX.
        // Note: sample rate setting may fail on some firmware versions before streaming starts;
        // if it fails here, we retry after start_rx().
        let mut sample_rate_set = false;
        match device.set_sample_rate_for_iq(config.sample_rate) {
            Ok(()) => sample_rate_set = true,
            Err(_e) => {
                // Will try again after start_rx
                // Some firmware versions require streaming to be active first
            }
        }

        // Start streaming
        device
            .start_rx()
            .map_err(|e| error::Error::device(format!("Failed to start RX: {}", e)))?;

        // If sample rate wasn't set before, try now after start_rx
        if !sample_rate_set {
            match device.set_sample_rate_for_iq(config.sample_rate) {
                Ok(()) => {}
                Err(e) => {
                    let supported = device.supported_sample_rates().unwrap_or_default();
                    return Err(error::Error::device(format!(
                        "Failed to set sample rate after start_rx: {}. \
                        Supported rates: {:?}. \
                        Requested IQ: {} Hz",
                        e, supported, config.sample_rate
                    )));
                }
            }
        }

        // Pre-allocate float buffer for sample conversion
        // RECOMMENDED_BUFFER_SIZE bytes / 2 bytes per sample = number of samples
        let max_samples = RECOMMENDED_BUFFER_SIZE / 2;

        Ok(Self {
            device,
            buf: vec![0u8; RECOMMENDED_BUFFER_SIZE],
            float_buf: vec![0.0f32; max_samples],
            iq_converter: IqConverter::new(),
            packing: config.packing,
        })
    }

    /// Get device information
    pub fn device_info(&self) -> error::Result<AirspyDeviceInfo> {
        let board_id = self
            .device
            .board_id()
            .map_err(|e| error::Error::device(e.to_string()))?;
        let firmware_version = self
            .device
            .version()
            .map_err(|e| error::Error::device(e.to_string()))?;
        let (part_id_1, part_id_2, serial_number) = self
            .device
            .board_partid_serialno()
            .map_err(|e| error::Error::device(e.to_string()))?;
        let supported_sample_rates = self
            .device
            .supported_sample_rates()
            .map_err(|e| error::Error::device(e.to_string()))?;

        Ok(AirspyDeviceInfo {
            index: 0, // We don't track the index after opening
            board_id,
            firmware_version,
            part_id: [part_id_1, part_id_2],
            serial_number,
            supported_sample_rates,
        })
    }
}

impl Iterator for AirspySdrReader {
    type Item = error::Result<Vec<Complex<f32>>>;

    fn next(&mut self) -> Option<Self::Item> {
        match self.device.read_sync(&mut self.buf) {
            Ok(bytes_read) => {
                if bytes_read == 0 {
                    return None; // End of stream
                }

                if self.packing {
                    // TODO: Implement 12-bit unpacking for packed mode
                    warn!("12-bit unpacking not yet implemented, data may be incorrect");
                }

                let num_samples =
                    convert_airspy_real_to_f32(&self.buf[..bytes_read], &mut self.float_buf);

                // Process through IqConverter (Fs/4 translation)
                // This converts real samples to interleaved I/Q
                let samples = self
                    .iq_converter
                    .process_to_complex(&mut self.float_buf[..num_samples]);

                Some(Ok(samples))
            }
            Err(e) => Some(Err(error::Error::device(format!("Read error: {}", e)))),
        }
    }
}

impl Drop for AirspySdrReader {
    fn drop(&mut self) {
        // Stop streaming when reader is dropped
        let _ = self.device.stop_rx();
    }
}

/// Asynchronous Airspy I/Q Reader
///
/// Control message for dynamic Airspy parameter adjustment during streaming.
#[derive(Debug, Clone)]
pub enum AirspyMessage {
    /// Retune to a new center frequency (Hz)
    Frequency(u32),
    /// Change gain configuration
    Gain(Gain),
    /// Turn the bias tee on or off
    BiasTee(bool),
}

/// Convert a `Gain` to raw `AirspyGainStages` for the control channel.
fn gain_to_stages(
    gain: &Gain,
    gain_mode: AirspyGainMode,
    lna: Option<u8>,
    mixer: Option<u8>,
    vga: Option<u8>,
) -> AirspyGainStages {
    match gain {
        Gain::Auto => AirspyGainStages {
            lna_agc: true,
            mixer_agc: true,
            lna: 0,
            mixer: 0,
            vga: vga.unwrap_or(15),
        },
        Gain::Manual(db) => {
            // Map 0–50 dB to gain preset 0–21; matches configure_gain()
            let level = ((*db as u32 * 21) / 50).min(21) as u8;
            let idx = (21 - level) as usize;
            match gain_mode {
                AirspyGainMode::Linearity => {
                    const LINEARITY_VGA: [u8; 22] = [
                        13, 12, 11, 11, 11, 11, 11, 10, 10, 10, 10, 10, 10, 10, 10, 10, 9, 8, 7, 6,
                        5, 4,
                    ];
                    const LINEARITY_MIXER: [u8; 22] = [
                        12, 12, 11, 9, 8, 7, 6, 6, 5, 0, 0, 1, 0, 0, 2, 2, 1, 1, 1, 1, 0, 0,
                    ];
                    const LINEARITY_LNA: [u8; 22] = [
                        14, 14, 14, 13, 12, 10, 9, 9, 8, 9, 8, 6, 5, 3, 1, 0, 0, 0, 0, 0, 0, 0,
                    ];
                    AirspyGainStages {
                        lna_agc: false,
                        mixer_agc: false,
                        lna: LINEARITY_LNA[idx],
                        mixer: LINEARITY_MIXER[idx],
                        vga: LINEARITY_VGA[idx],
                    }
                }
                AirspyGainMode::Sensitivity => {
                    const SENSITIVITY_VGA: [u8; 22] = [
                        13, 12, 11, 10, 9, 8, 7, 6, 5, 5, 5, 5, 5, 4, 4, 4, 4, 4, 4, 4, 4, 4,
                    ];
                    const SENSITIVITY_MIXER: [u8; 22] = [
                        12, 12, 12, 12, 11, 10, 10, 9, 9, 8, 7, 4, 4, 4, 3, 2, 2, 1, 0, 0, 0, 0,
                    ];
                    const SENSITIVITY_LNA: [u8; 22] = [
                        14, 14, 14, 14, 14, 14, 14, 14, 14, 13, 12, 12, 9, 9, 8, 7, 6, 5, 3, 2, 1,
                        0,
                    ];
                    AirspyGainStages {
                        lna_agc: false,
                        mixer_agc: false,
                        lna: SENSITIVITY_LNA[idx],
                        mixer: SENSITIVITY_MIXER[idx],
                        vga: SENSITIVITY_VGA[idx],
                    }
                }
            }
        }
        Gain::Elements(elements) => {
            let mut s = AirspyGainStages {
                lna_agc: false,
                mixer_agc: false,
                lna: lna.unwrap_or(14),
                mixer: mixer.unwrap_or(12),
                vga: vga.unwrap_or(13),
            };
            for elem in elements {
                match &elem.name {
                    GainElementName::Lna => s.lna = (elem.value_db as u8).min(14),
                    GainElementName::Mix => s.mixer = (elem.value_db as u8).min(15),
                    GainElementName::Vga => s.vga = (elem.value_db as u8).min(15),
                    _ => {}
                }
            }
            s
        }
    }
}

/// Provides a `futures::Stream`-based interface for reading I/Q samples.
/// Internally spawns a background thread that reads from the device and
/// sends samples through a tokio channel.
///
/// # Example
///
/// ```no_run
/// use desperado::airspy::{AirspyConfig, AsyncAirspySdrReader};
/// use desperado::Gain;
/// use futures::StreamExt;
///
/// # async fn example() -> Result<(), desperado::Error> {
/// let config = AirspyConfig::new(0, 100_000_000, 6_000_000, Gain::Auto);
/// let mut reader = AsyncAirspySdrReader::new(&config)?;
///
/// while let Some(result) = reader.next().await {
///     let samples = result?;
///     println!("Got {} samples", samples.len());
/// }
/// # Ok(())
/// # }
/// ```
pub struct AsyncAirspySdrReader {
    rx: tokio::sync::mpsc::Receiver<error::Result<Vec<Complex<f32>>>>,
    ctrl: rs_spy::transport::AsyncReadControlHandle,
    gain_mode: AirspyGainMode,
    cancelled: Arc<AtomicBool>,
    bridge: Option<std::thread::JoinHandle<()>>,
    supported_sample_rates: Vec<u32>,
}

impl AsyncAirspySdrReader {
    /// Create a new asynchronous Airspy reader
    ///
    /// Opens the device in a background thread and streams samples through
    /// an async channel.
    pub fn new(config: &AirspyConfig) -> error::Result<Self> {
        let (tx, rx) = tokio::sync::mpsc::channel::<error::Result<Vec<Complex<f32>>>>(32);
        let cancelled = Arc::new(AtomicBool::new(false));
        let bridge_cancelled = Arc::clone(&cancelled);
        let cfg = config.clone();

        let device = open_device_with_selector(&cfg.device)?;

        let supported_sample_rates = device.supported_sample_rates().unwrap_or_default();
        info!(rates = ?supported_sample_rates, "Airspy supported sample rates");
        if let Ok((_, _, sn)) = device.board_partid_serialno() {
            info!(serial = format!("0x{:016X}", sn), "Airspy serial number");
        }

        device
            .set_freq(cfg.center_freq)
            .map_err(|e| error::Error::device(format!("Failed to set frequency: {}", e)))?;

        configure_gain(
            &device,
            &cfg.gain,
            cfg.gain_mode,
            cfg.lna_gain,
            cfg.mixer_gain,
            cfg.vga_gain,
        )?;

        device
            .set_rf_bias(cfg.bias_tee)
            .map_err(|e| error::Error::device(format!("Failed to set RF bias: {}", e)))?;

        device
            .set_packing(cfg.packing)
            .map_err(|e| error::Error::device(format!("Failed to set packing: {}", e)))?;

        let mut sample_rate_set = false;
        if device.set_sample_rate_for_iq(cfg.sample_rate).is_ok() {
            sample_rate_set = true;
        }

        device
            .start_rx()
            .map_err(|e| error::Error::device(format!("Failed to start RX: {}", e)))?;

        if !sample_rate_set {
            device
                .set_sample_rate_for_iq(cfg.sample_rate)
                .map_err(|e| error::Error::device(format!("Failed to set sample rate: {}", e)))?;
        }

        // Use 15 concurrent bulk transfers (same as RTL-SDR's DEFAULT_ASYNC_BUF_NUMBER)
        // to keep the device FIFO from overflowing between reads.
        // At 6 Msps (12 MB/s), a single sequential read leaves the FIFO exposed for ~21 ms;
        // with 15 in-flight transfers the gap is <2 ms.
        let async_reader = device
            .into_multi_transfer_reader(15, RECOMMENDED_BUFFER_SIZE)
            .map_err(|e| error::Error::device(format!("Failed to start async reader: {}", e)))?;
        let ctrl = async_reader.control_handle();

        let handle = std::thread::spawn(move || {
            let reader = async_reader;
            let max_samples = RECOMMENDED_BUFFER_SIZE / 2;
            let mut float_buf = vec![0.0f32; max_samples];
            let mut iq_converter = IqConverter::new();
            let mut chunk_count = 0usize;
            loop {
                if bridge_cancelled.load(Ordering::Acquire) {
                    break;
                }
                match reader.recv() {
                    Ok(Some(bytes)) => {
                        if bytes.is_empty() {
                            continue;
                        }

                        if cfg.packing {
                            warn!("12-bit unpacking not yet implemented");
                        }

                        let num_samples = convert_airspy_real_to_f32(&bytes, &mut float_buf);

                        let samples =
                            iq_converter.process_to_complex(&mut float_buf[..num_samples]);
                        chunk_count += 1;
                        if chunk_count <= 5 {
                            debug!(
                                chunk = chunk_count,
                                bytes = bytes.len(),
                                num_samples,
                                iq_samples = samples.len(),
                                "Airspy sending chunk"
                            );
                        }
                        // Use blocking_send for backpressure (lesson 20.1:
                        // never use try_send in real-time signal processing
                        // pipelines — dropped samples corrupt protocol framing).
                        if !lifecycle::send_or_cancel(&tx, &bridge_cancelled, Ok(samples)) {
                            debug!("Airspy bridge cancelled or channel closed, exiting");
                            break;
                        }
                    }
                    Ok(None) => break,
                    Err(reader_error) => {
                        if !bridge_cancelled.load(Ordering::Acquire) {
                            let _ = lifecycle::send_or_cancel(
                                &tx,
                                &bridge_cancelled,
                                Err(error::Error::stream_terminated(
                                    "Airspy",
                                    reader_error.to_string(),
                                )),
                            );
                        }
                        break;
                    }
                }
            }
            debug!(chunks = chunk_count, "Airspy background thread exiting");
        });

        Ok(Self {
            rx,
            ctrl,
            gain_mode: cfg.gain_mode,
            cancelled,
            bridge: Some(handle),
            supported_sample_rates,
        })
    }

    /// The I/Q sample rates the device supports (Hz), as its firmware lists them.
    pub fn supported_sample_rates(&self) -> &[u32] {
        &self.supported_sample_rates
    }

    pub fn tune(&self, center_freq: u32) -> error::Result<()> {
        self.adjust(AirspyMessage::Frequency(center_freq))
    }

    /// Send a control message to the device thread (tune or gain change).
    /// Stop the live stream and wait for its bridge thread to exit.
    pub async fn stop(&mut self) -> error::Result<()> {
        self.cancelled.store(true, Ordering::Release);
        self.ctrl.stop();
        lifecycle::join_bridge(self.bridge.take()).await;
        Ok(())
    }

    pub fn adjust(&self, message: AirspyMessage) -> error::Result<()> {
        match message {
            AirspyMessage::Frequency(freq) => self
                .ctrl
                .tune(freq)
                .map_err(|e| error::Error::device(format!("Airspy async tune failed: {}", e))),
            AirspyMessage::Gain(gain) => {
                let stages = gain_to_stages(&gain, self.gain_mode, None, None, None);
                self.ctrl.set_gain(stages).map_err(|e| {
                    error::Error::device(format!("Airspy async set_gain failed: {}", e))
                })
            }
            AirspyMessage::BiasTee(on) => self
                .ctrl
                .set_rf_bias(on)
                .map_err(|e| error::Error::device(format!("Airspy async bias tee failed: {e}"))),
        }
    }
}

impl Drop for AsyncAirspySdrReader {
    fn drop(&mut self) {
        self.cancelled.store(true, Ordering::Release);
        self.ctrl.stop();
        // Dropping the JoinHandle detaches; Drop must never block an async executor.
    }
}

impl Stream for AsyncAirspySdrReader {
    type Item = error::Result<Vec<Complex<f32>>>;

    fn poll_next(
        mut self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<Option<Self::Item>> {
        match self.rx.poll_recv(cx) {
            std::task::Poll::Ready(Some(item)) => std::task::Poll::Ready(Some(item)),
            std::task::Poll::Ready(None) => std::task::Poll::Ready(None),
            std::task::Poll::Pending => std::task::Poll::Pending,
        }
    }
}

/// Get the index of the first available Airspy device
///
/// Returns 0, which is the conventional index for the first device.
pub fn get_first_device_index() -> usize {
    0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_device_selector_default() {
        assert_eq!(DeviceSelector::default(), DeviceSelector::Index(0));
    }

    #[test]
    fn test_airspy_config_new() {
        let config = AirspyConfig::new(0, 100_000_000, 6_000_000, Gain::Auto);
        assert_eq!(config.device, DeviceSelector::Index(0));
        assert_eq!(config.center_freq, 100_000_000);
        assert_eq!(config.sample_rate, 6_000_000);
        assert_eq!(config.gain, Gain::Auto);
        assert!(!config.bias_tee);
        assert!(!config.packing);
    }

    #[test]
    fn test_airspy_config_with_serial() {
        let config =
            AirspyConfig::new_with_serial(0x35AC63DC2D8C7A4F, 100_000_000, 6_000_000, Gain::Auto);
        assert_eq!(config.device, DeviceSelector::Serial(0x35AC63DC2D8C7A4F));
    }

    /// I/Q of a real tone near Fs/4, of this amplitude at the ADC (1: full scale).
    fn tone(amplitude: f32) -> Vec<Complex<f32>> {
        let bytes: Vec<u8> = (0..20_000)
            .flat_map(|n| {
                let phase = 2.0 * std::f32::consts::PI * ((n as f32 * 0.27) % 1.0);
                let raw = 2048.0 + 2047.0 * amplitude * phase.cos();
                (raw.round().clamp(0.0, 4095.0) as u16).to_le_bytes()
            })
            .collect();
        let mut reals = vec![0.0; bytes.len() / 2];
        let n = convert_airspy_real_to_f32(&bytes, &mut reals);
        let mut samples = IqConverter::new().process_to_complex(&mut reals[..n]);
        samples.drain(..1_000); // the filters settle
        samples
    }

    #[test]
    fn full_scale_is_one() {
        for amplitude in [1.0, 0.25] {
            for sample in tone(amplitude) {
                assert!((sample.norm() - amplitude).abs() < 0.02, "{sample}");
            }
        }
    }

    #[test]
    fn clipping_is_detected() {
        let clipped = |amplitude| {
            let samples = tone(amplitude);
            crate::metrics::RfMetricsCalculator::with_config(samples.len() as f64, 1.0, 1.0, 0.98)
                .push_chunk(&samples, 0.0)
                .expect("a full window")
                .clipping_ratio
        };
        assert_eq!(clipped(0.9), 0.0);
        assert!(clipped(1.5) > 0.1);
    }

    #[test]
    fn test_device_info_board_name() {
        let info = AirspyDeviceInfo {
            index: 0,
            board_id: 1,
            firmware_version: "test".to_string(),
            part_id: [0, 0],
            serial_number: 0,
            supported_sample_rates: vec![],
        };
        assert_eq!(info.board_name(), "AIRSPY MINI");
    }
}
