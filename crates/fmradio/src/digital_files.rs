//! `--digital`: the sound of each digital service next to the station (CDR or
//! HD Radio) to its own files, and one of them to the sound card.

use std::collections::BTreeMap;
use std::collections::btree_map::Entry;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use crossbeam::channel;
use desperado::IqAsyncSource;
use desperado::wav::{WavFormat, WavWriter};
use fmradio::cdr::{CdrInfo, CdrReceiver, CdrSound, CdrUnit};
use fmradio::digital::DigitalSystem;
use fmradio::hd::{HdInfo, HdPacket, HdReceiver, HdSound};
use num_complex::Complex;
use tinyaudio::prelude::*;
use tracing::{info, warn};

use super::{Args, is_device_uri, next_while_running, tuning_freq_from_center};

/// Sound of a service, by its name.
struct Sound {
    name: String,
    id: Option<u16>,
    samples: Vec<f32>,
    /// None until known.
    rate: Option<u32>,
}

/// The receiver of a system, and what it needs for the sound.
enum Receiver {
    Cdr(
        Box<CdrReceiver>,
        BTreeMap<String, (CdrSound, BufWriter<File>)>,
    ),
    Hd(Box<HdReceiver>, BTreeMap<u8, HdSound>),
}

impl Receiver {
    fn found(&self) -> bool {
        match self {
            Self::Cdr(receiver, _) => !receiver.info().services.is_empty(),
            Self::Hd(receiver, _) => receiver.info().blocks_valid > 0,
        }
    }

    fn process(&mut self, chunk: &[Complex<f32>], prefix: &str) -> std::io::Result<Vec<Sound>> {
        match self {
            Self::Cdr(receiver, services) => receiver
                .process(chunk)
                .iter()
                .map(|unit| cdr_sound(services, unit, prefix))
                .collect(),
            Self::Hd(receiver, services) => Ok(receiver
                .process(chunk)
                .iter()
                .map(|packet| hd_sound(services, packet))
                .collect()),
        }
    }

    /// The end of the recording.
    fn finish(&mut self, prefix: &str) -> std::io::Result<Vec<Sound>> {
        match self {
            Self::Cdr(receiver, services) => {
                let units = receiver.finish();
                let sounds = units.iter().map(|unit| cdr_sound(services, unit, prefix));
                let sounds = sounds.collect::<std::io::Result<_>>()?;
                for (_, dra) in services.values_mut() {
                    dra.flush()?;
                }
                Ok(sounds)
            }
            Self::Hd(..) => Ok(Vec::new()),
        }
    }

    fn report(&self) {
        match self {
            Self::Cdr(receiver, services) => {
                report_cdr(receiver.info());
                for (name, (sound, _)) in services {
                    let info = sound.info();
                    println!(
                        "{name}: {} units, {} decoded, {} with DRA+",
                        info.units, info.cores_valid, info.extensions_valid
                    );
                }
            }
            Self::Hd(receiver, _) => report_hd(receiver.info()),
        }
    }
}

/// The sound of a unit, with that of the units lost since the last one, so
/// that the time is kept. The unit goes to `<prefix>-<service>.dra`.
fn cdr_sound(
    services: &mut BTreeMap<String, (CdrSound, BufWriter<File>)>,
    unit: &CdrUnit,
    prefix: &str,
) -> std::io::Result<Sound> {
    // Until its identifier is known, a service goes by its rank.
    let name = unit.service_id.map_or_else(
        || format!("rank{}", unit.service),
        |id| DigitalSystem::Cdr.service_name(id),
    );
    let (sound, dra) = match services.entry(name.clone()) {
        Entry::Occupied(entry) => entry.into_mut(),
        Entry::Vacant(entry) => {
            let dra = File::create(format!("{prefix}-{name}.dra"))?;
            entry.insert((CdrSound::new(), BufWriter::new(dra)))
        }
    };
    dra.write_all(&unit.data)?;
    let (samples, error) = sound.decode(unit);
    if let Some(error) = error {
        warn!("CDR {name}: {error}");
    }
    Ok(Sound {
        id: unit.service_id,
        samples: samples.into_flattened(),
        rate: sound.sample_rate(),
        name,
    })
}

fn hd_sound(services: &mut BTreeMap<u8, HdSound>, packet: &HdPacket) -> Sound {
    let sound = services.entry(packet.programme).or_default();
    let id = u16::from(packet.programme);
    Sound {
        name: DigitalSystem::Hd.service_name(id),
        id: Some(id),
        samples: sound.decode(packet.data.as_deref()).into_flattened(),
        rate: Some(HdSound::SAMPLE_RATE),
    }
}

/// The sound card, and where to send its samples.
struct Player {
    _device: Box<dyn BaseAudioOutputDevice>,
    samples: channel::Sender<f32>,
}

impl Player {
    fn new(rate: u32) -> std::io::Result<Self> {
        let rate = rate as usize;
        let (tx, rx) = channel::bounded::<f32>(rate * 2 * 5);
        // The sound comes in bursts, one every 0.64 s (CDR) or 1.49 s (HD
        // Radio): start one burst late.
        for _ in 0..rate * 2 * 3 / 2 {
            let _ = tx.try_send(0.0);
        }
        let config = OutputDeviceParameters {
            channels_count: 2,
            sample_rate: rate,
            channel_sample_count: 1024,
        };
        let device = run_output_device(config, move |data| {
            for sample in data.iter_mut() {
                *sample = rx.try_recv().unwrap_or(0.0);
            }
        })
        .map_err(|e| std::io::Error::other(e.to_string()))?;
        Ok(Self {
            _device: device,
            samples: tx,
        })
    }
}

/// Writes and plays, until the end of the recording or Ctrl-C, then prints a
/// summary.
pub async fn run(
    iq_source: &mut IqAsyncSource,
    args: &Args,
    prefix: &str,
) -> desperado::Result<()> {
    let station_hz = args.center_freq_hz();
    let tuning_hz = f64::from(tuning_freq_from_center(station_hz, args.offset_freq_hz()));
    let station_hz = f64::from(station_hz);
    let rate = args.sample_rate_hz();
    let cdr = CdrReceiver::new(rate, tuning_hz, station_hz).map_err(std::io::Error::other)?;
    let hd = HdReceiver::new(rate, tuning_hz, station_hz).map_err(std::io::Error::other)?;
    // Both until the signal of one is found.
    let mut receivers = vec![
        Receiver::Cdr(Box::new(cdr), BTreeMap::new()),
        Receiver::Hd(Box::new(hd), BTreeMap::new()),
    ];
    let running = Arc::new(AtomicBool::new(true));
    let stop = running.clone();
    tokio::spawn(async move {
        if tokio::signal::ctrl_c().await.is_ok() {
            stop.store(false, Ordering::Relaxed);
        }
    });

    let live = is_device_uri(&args.source);
    let mut files: BTreeMap<String, WavWriter> = BTreeMap::new();
    let mut player: Option<Player> = None;
    let mut heard = false;
    let mut save = |sounds: Vec<Sound>| -> std::io::Result<()> {
        for sound in sounds {
            let Some(rate) = sound.rate else { continue };
            let file = match files.entry(sound.name) {
                Entry::Occupied(entry) => entry.into_mut(),
                Entry::Vacant(entry) => {
                    let path = format!("{prefix}-{}.wav", entry.key());
                    info!("writing {path}");
                    entry.insert(WavWriter::create(path, rate, 2, WavFormat::Pcm16)?)
                }
            };
            file.write(&sound.samples)?;
            if args.digital_play.is_none() || args.digital_play != sound.id {
                continue;
            }
            heard = true;
            let player = match &player {
                Some(player) => player,
                None => player.insert(Player::new(rate)?),
            };
            for sample in sound.samples {
                // A recording is read at the pace of the sound card.
                let _ = if live {
                    player.samples.try_send(sample).is_ok()
                } else {
                    player.samples.send(sample).is_ok()
                };
            }
        }
        Ok(())
    };
    while let Some(chunk) = next_while_running(iq_source, &running).await {
        let chunk = chunk.map_err(|e| std::io::Error::other(format!("{e}")))?;
        for receiver in &mut receivers {
            save(receiver.process(&chunk, prefix)?)?;
        }
        if receivers.len() > 1
            && let Some(found) = receivers.iter().position(Receiver::found)
        {
            receivers = vec![receivers.swap_remove(found)];
        }
    }
    for receiver in &mut receivers {
        save(receiver.finish(prefix)?)?;
    }

    receivers.retain(Receiver::found);
    if receivers.is_empty() {
        println!("No digital signal");
    }
    for receiver in &receivers {
        receiver.report();
    }
    if let Some(service) = args.digital_play
        && !heard
    {
        println!("No service {service} to play");
    }
    for (name, file) in files {
        file.finish()?;
        println!("{prefix}-{name}.wav");
    }
    if let Some(player) = &player {
        while !live && !player.samples.is_empty() && running.load(Ordering::Relaxed) {
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
    }
    Ok(())
}

fn report_cdr(info: &CdrInfo) {
    println!(
        "CDR: offset {:+.0} Hz, MER {:.1} dB, system information {}/{}",
        info.offset_hz, info.mer_db, info.subframes_valid, info.subframes
    );
    if let Some(configuration) = info.configuration.filter(|c| !c.is_supported()) {
        println!("Unsupported configuration: {configuration:?}");
    }
    println!(
        "Frames {}, service descriptions {}, multiplexes {}, LDPC codewords {}/{}",
        info.frames,
        info.descriptions_valid,
        info.multiplexes_valid,
        info.codewords_valid,
        info.codewords
    );
    if let Some(network) = &info.network {
        let frequencies: Vec<String> = network
            .frequencies_hz
            .iter()
            .map(|&f| format!("{} MHz", f as f64 / 1e6))
            .collect();
        println!(
            "Network: {:?}, {}, {}",
            network.name,
            network.country,
            frequencies.join(", ")
        );
    }
    println!("Services: {:?}", info.services);
    if info.guide_or_data {
        println!("A service guide or data is present (not decoded)");
    }
}

fn report_hd(info: &HdInfo) {
    println!(
        "HD Radio: offset {:+.0} Hz, MER {:.1} dB, mode MP{}{}, station information {}/{}",
        info.offset_hz,
        info.mer_db,
        info.mode.unwrap_or(0),
        if info.is_supported() {
            ""
        } else {
            " (not supported)"
        },
        info.blocks_valid,
        info.blocks
    );
    let station = &info.station;
    let texts = [&station.name, &station.slogan, &station.message];
    let texts: Vec<&str> = texts.into_iter().flatten().map(String::as_str).collect();
    println!("Station: {}", texts.join(", "));
    if let (Some(latitude), Some(longitude)) = (station.latitude, station.longitude) {
        println!("Transmitter: {latitude:.4}, {longitude:.4}");
    }
    for (&number, programme) in &info.programmes {
        let title = &programme.title;
        let texts = [&title.genre, &title.artist, &title.title];
        let texts: Vec<&str> = texts.into_iter().flatten().map(String::as_str).collect();
        println!(
            "{}: {}/{} packets, {}",
            DigitalSystem::Hd.service_name(u16::from(number)),
            programme.packets_valid,
            programme.packets,
            texts.join(", ")
        );
    }
}
