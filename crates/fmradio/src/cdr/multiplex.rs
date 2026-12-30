//! Service description and service multiplex frames (GY/T 268.2).
//!
//! Lengths come from the air: every access is checked, and a structure whose
//! checksum fails is skipped.

use super::fec::{crc8, crc32};

/// `n` (at most 32) bits from bit `at`.
fn field(data: &[u8], at: usize, n: usize) -> Option<u32> {
    let bytes = data.get(at / 8..(at + n).div_ceil(8))?;
    let value = bytes.iter().fold(0u64, |v, &b| v << 8 | u64::from(b));
    Some((value >> (8 * bytes.len() - at % 8 - n) & ((1 << n) - 1)) as u32)
}

/// `length` bytes from `at`, if the CRC-32 that follows them is right.
fn checked(data: &[u8], at: usize, length: usize) -> Option<&[u8]> {
    let end = at.checked_add(length)?;
    let body = data.get(at..end).filter(|b| !b.is_empty())?;
    (field(data, 8 * end, 32)? == crc32(body)).then_some(body)
}

/// The valid tables of a service description frame, and whether all are valid.
pub fn tables(data: &[u8]) -> (Vec<&[u8]>, bool) {
    let count = usize::from(data.get(1).copied().unwrap_or(0) & 0x7F);
    let mut at = 3 + 2 * count; // version, count, lengths, CRC-8
    let mut found = Vec::new();
    for k in 0..count {
        let Some(size) = field(data, 16 + 16 * k, 16) else {
            break;
        };
        let size = size as usize;
        if size > 4
            && let Some(table) = checked(data, at, size - 4)
        {
            found.push(table);
        }
        at += size;
    }
    let complete = count > 0 && found.len() == count;
    (found, complete)
}

/// The service identifiers, if this is the table that lists them.
pub fn service_ids(table: &[u8]) -> Option<Vec<u16>> {
    if table.first() != Some(&1) {
        return None;
    }
    let count = usize::from(table.get(7)? & 15);
    (0..count)
        .map(|k| field(table, 64 + 16 * k, 16).map(|id| id as u16))
        .collect()
}

/// The network that a transmitter belongs to. Transmitters may leave default
/// values here: `cdr-network` on 93.0 MHz was received on other frequencies.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct CdrNetwork {
    /// ISO 3166 code, three letters.
    pub country: String,
    pub id: u64,
    pub frequencies_hz: Vec<u64>,
    /// Read as UTF-8; other character sets are not converted.
    pub name: String,
}

/// The network, if this is the first segment of the table that describes it.
pub fn network(table: &[u8]) -> Option<CdrNetwork> {
    if table.first() != Some(&2) || table.get(3)? >> 4 != 0 {
        return None;
    }
    let text = |bytes: &[u8]| String::from_utf8_lossy(bytes).trim().to_string();
    let id = u64::from(field(table, 64, 32)?) << 4 | u64::from(field(table, 96, 4)?);
    let count = field(table, 100, 12)? as usize;
    let frequencies_hz = (0..count)
        .map(|k| field(table, 112 + 32 * k, 32).map(|f| 10 * u64::from(f)))
        .collect::<Option<_>>()?;
    let at = 14 + 4 * count;
    let length = usize::from(*table.get(at)?);
    Some(CdrNetwork {
        country: text(table.get(5..8)?),
        id,
        frequencies_hz,
        name: text(table.get(at + 1..at + 1 + length)?),
    })
}

/// Whether this table is the basic description of the service guide.
pub fn is_guide(table: &[u8]) -> bool {
    table.first() == Some(&3)
}

/// An audio unit within a multiplex frame.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Unit {
    /// Rank of the service.
    pub service: usize,
    /// Presentation time, 1/22500 s.
    pub time: u32,
    pub data: Vec<u8>,
}

/// The content of a multiplex frame.
#[derive(Debug, Default)]
pub struct Content {
    pub units: Vec<Unit>,
    /// Some service has a data section (service guide, emergency messages...).
    pub has_data: bool,
}

/// Splits a multiplex frame; `None` when its header is wrong.
pub fn content(frame: &[u8]) -> Option<Content> {
    let header = checked(frame, 0, usize::from(*frame.first()?))?;
    let mut at = header.len() + 4;
    let mut content = Content::default();
    for service in 0..field(header, 44, 4)? as usize {
        let size = field(header, 48 + 24 * service, 24)? as usize;
        let Some(data) = frame.get(at..at.saturating_add(size)) else {
            break;
        };
        at += size;
        // A damaged service must not lose the others.
        let _ = service_units(service, data, &mut content);
    }
    Some(content)
}

fn service_units(service: usize, data: &[u8], content: &mut Content) -> Option<()> {
    let header = checked(data, 0, usize::from(*data.first()?))?;
    let flags = *header.get(1)?;
    let (timed, has_audio, stream_mode) = (flags & 0x80 != 0, flags & 0x40 != 0, flags & 0x08 != 0);
    content.has_data |= flags & 0x20 != 0;
    if !has_audio {
        return None;
    }
    let start = if timed { field(header, 16, 32)? } else { 0 };
    let length = field(header, if timed { 48 } else { 16 }, 21)? as usize;
    let section = header.len() + 4;
    let audio = data.get(section..section + length)?;
    let count = usize::from(*audio.first()?);
    let index = checked(audio, 0, 1 + 5 * count)?;
    let mut at = index.len() + 4;
    for entry in index[1..].as_chunks::<5>().0 {
        let size = field(entry, 0, 16)? as usize;
        let unit = audio.get(at..at + size)?;
        at += size;
        let data = if stream_mode {
            unit.to_vec()
        } else {
            data_blocks(unit).unwrap_or_default()
        };
        if !data.is_empty() {
            content.units.push(Unit {
                service,
                time: start.wrapping_add(field(entry, 24, 16)?),
                data,
            });
        }
    }
    Some(())
}

/// Strips the data block headers: 0x55, 4 bits, 12-bit length, CRC-8.
fn data_blocks(mut unit: &[u8]) -> Option<Vec<u8>> {
    let mut body = Vec::with_capacity(unit.len());
    while !unit.is_empty() {
        let (header, rest) = unit.split_at_checked(4)?;
        if header[0] != 0x55 || crc8(&header[..3]) != header[3] {
            return None;
        }
        let (data, rest) = rest.split_at_checked(field(header, 12, 12)? as usize)?;
        body.extend_from_slice(data);
        unit = rest;
    }
    Some(body)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn damaged_lengths_never_panic() {
        // Any bytes, then the same with a header made valid.
        let mut seed = 1u32;
        let mut random = || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 24) as u8
        };
        for _ in 0..2000 {
            let mut frame: Vec<u8> = (0..300).map(|_| random()).collect();
            let length = usize::from(random() % 40) + 1;
            frame[0] = length as u8;
            frame[length..length + 4].copy_from_slice(&[0; 4]);
            let crc = crc32(&frame[..length]).to_be_bytes();
            frame[length..length + 4].copy_from_slice(&crc);
            let _ = content(&frame);
            let _ = service_units(0, &frame, &mut Content::default());
            let _ = tables(&frame);
            let _ = service_ids(&frame[..length]);
            frame[0] = 2;
            frame[3] &= 15;
            let _ = network(&frame[..length]);
        }
        for length in 0..12 {
            let _ = content(&vec![255; length]);
            let _ = tables(&vec![255; length]);
        }
    }

    #[test]
    fn the_network_of_a_real_transmitter() {
        let table = b"\x02\x00\x1f\x01\x10CHN\0\0\0\x02\0\x01\0\x8d\xe8\x20\x0bcdr-network\0";
        let network = network(table).unwrap();
        assert_eq!(network.country, "CHN");
        assert_eq!(network.id, 32);
        assert_eq!(network.frequencies_hz, [93_000_000]);
        assert_eq!(network.name, "cdr-network");
    }

    #[test]
    fn bit_fields_may_cross_bytes() {
        let data = [0x12, 0x34, 0x56, 0x78, 0x9A];
        assert_eq!(field(&data, 4, 12), Some(0x234));
        assert_eq!(field(&data, 4, 32), Some(0x2345_6789));
        assert_eq!(field(&data, 16, 32), None);
    }
}
