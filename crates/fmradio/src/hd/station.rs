//! Station information (document 1020s): 80 bits in each block.

use std::collections::BTreeMap;

const BITS: usize = 80;
const CRC_BITS: usize = 12;

/// What the station tells about itself.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct HdStation {
    /// Country code, two letters, and number given by its regulator.
    pub country: Option<String>,
    pub facility: Option<u32>,
    pub name: Option<String>,
    pub slogan: Option<String>,
    pub message: Option<String>,
    /// Degrees, north and east.
    pub latitude: Option<f32>,
    pub longitude: Option<f32>,
    /// Type of each programme (that of RDS in America), by number from 1.
    pub programmes: BTreeMap<u8, u8>,
}

/// Reads the messages, some of them in several blocks.
#[derive(Default)]
pub struct StationReader {
    pub station: HdStation,
    name: Text,
    slogan: Text,
    message: Text,
}

impl StationReader {
    /// Reads the 80 bits of a block. False when their checksum is wrong.
    pub fn read(&mut self, sent: &[bool]) -> bool {
        // Bytes are sent lowest bit first.
        let bits: Vec<bool> = sent
            .chunks(8)
            .flat_map(|byte| byte.iter().rev().copied())
            .collect();
        let bits = Bits(&bits);
        if bits.0.len() != BITS || checksum(&bits.0[..BITS - CRC_BITS]) != received(bits) {
            return false;
        }
        let mut at = 2;
        for _ in 0..1 + usize::from(bits.0[1]) {
            let id = bits.field(at, 4);
            let size = match id {
                0 | 3 => 32,
                1 | 7 => 22,
                4 | 6 => 27,
                2 | 5 | 8 | 9 => 58,
                _ => break,
            };
            at += 4;
            if at + size > BITS - CRC_BITS {
                break;
            }
            self.message(id, Bits(&bits.0[at..at + size]));
            at += size;
        }
        true
    }

    fn message(&mut self, id: u32, bits: Bits) {
        let station = &mut self.station;
        match id {
            0 => {
                let letters = [bits.field(0, 5), bits.field(5, 5)].map(letter);
                station.country = Some(letters.iter().collect());
                station.facility = Some(bits.field(13, 19));
            }
            1 => {
                let name: String = (0..4).map(|n| letter(bits.field(5 * n, 5))).collect();
                let suffix = if bits.field(20, 2) == 1 { "-FM" } else { "" };
                station.name = Some(format!("{}{suffix}", name.trim_end()));
            }
            4 => {
                let raw = bits.field(1, 22) as i32;
                let value = (raw - ((raw >> 21) << 22)) as f32 / 8192.0;
                // An unknown position is sent as 0.
                let value = (value != 0.0).then_some(value);
                if bits.0[0] {
                    station.latitude = value;
                } else {
                    station.longitude = value;
                }
            }
            5 => {
                let (frame, sequence) = (bits.field(0, 5), bits.field(5, 2));
                let header = (frame == 0).then(|| Header {
                    encoding: bits.field(8, 3),
                    length: bits.field(11, 8) as usize,
                });
                let first = if frame == 0 { 26 } else { 10 };
                self.message.add(frame, Some(sequence), header, bits, first);
                station.message = self.message.text(4, 6).or(station.message.take());
            }
            // Audio services only.
            6 if bits.field(0, 2) == 0 && bits.field(3, 6) < 8 => {
                let programme = bits.field(3, 6) as u8 + 1;
                station.programmes.insert(programme, bits.field(9, 8) as u8);
            }
            8 if bits.0[4] => {
                let frame = bits.field(0, 4);
                let header = (frame == 0).then(|| Header {
                    encoding: bits.field(5, 3),
                    length: bits.field(11, 7) as usize,
                });
                let first = if frame == 0 { 18 } else { 10 };
                self.slogan.add(frame, None, header, bits, first);
                station.slogan = self.slogan.text(5, 6).or(station.slogan.take());
            }
            8 => {
                let frame = bits.field(0, 4);
                let header = (frame == 0).then(|| Header {
                    encoding: bits.field(5, 3),
                    length: 6 * (1 + usize::from(bits.0[9])),
                });
                self.name.add(frame, None, header, bits, 10);
                if let Some(name) = self.name.text(6, 6) {
                    station.name = Some(name);
                }
            }
            _ => (),
        }
    }
}

#[derive(Clone, Copy)]
struct Bits<'a>(&'a [bool]);

impl Bits<'_> {
    fn field(&self, from: usize, size: usize) -> u32 {
        self.0[from..from + size]
            .iter()
            .fold(0, |v, &b| v << 1 | u32::from(b))
    }
}

/// The five-bit characters of names and countries.
fn letter(value: u32) -> char {
    char::from(b"ABCDEFGHIJKLMNOPQRSTUVWXYZ ?-*$ "[value as usize & 31])
}

#[derive(Clone, Copy, PartialEq)]
struct Header {
    encoding: u32,
    length: usize,
}

/// A text sent in several frames.
#[derive(Default)]
struct Text {
    sequence: Option<u32>,
    header: Option<Header>,
    frames: BTreeMap<u32, Vec<u8>>,
}

impl Text {
    fn add(
        &mut self,
        frame: u32,
        sequence: Option<u32>,
        header: Option<Header>,
        bits: Bits,
        first: usize,
    ) {
        let bytes = (first..bits.0.len())
            .step_by(8)
            .map(|at| bits.field(at, 8) as u8)
            .collect::<Vec<_>>();
        let changed = self.sequence != sequence
            || header.is_some_and(|new| self.header.is_some_and(|old| old != new))
            || self.frames.get(&frame).is_some_and(|old| *old != bytes);
        if changed {
            *self = Self {
                sequence,
                ..Self::default()
            };
        }
        self.header = header.or(self.header);
        self.frames.insert(frame, bytes);
    }

    /// The text, once whole: `first` bytes in frame 0, `next` in the others.
    fn text(&self, first: usize, next: usize) -> Option<String> {
        let header = self.header?;
        let last = header.length.saturating_sub(first).div_ceil(next) as u32;
        let mut bytes: Vec<u8> = (0..=last)
            .map(|n| self.frames.get(&n).map(Vec::as_slice))
            .collect::<Option<Vec<_>>>()?
            .concat();
        bytes.truncate(header.length);
        let text = match header.encoding {
            0 => latin_1(&bytes),
            4 => utf_16_little_endian(&bytes),
            _ => return None,
        };
        let text = text.trim_matches(|c: char| c == '\0' || c.is_whitespace());
        (!text.is_empty()).then(|| text.to_string())
    }
}

pub fn latin_1(bytes: &[u8]) -> String {
    bytes.iter().copied().map(char::from).collect()
}

pub fn utf_16_little_endian(bytes: &[u8]) -> String {
    let words: Vec<u16> = bytes
        .as_chunks::<2>()
        .0
        .iter()
        .map(|&pair| u16::from_le_bytes(pair))
        .collect();
    String::from_utf16_lossy(&words)
}

/// CRC-12 of the other bits, last bit first. The polynomial of the standard
/// does not agree with what is sent: this one and the final mask were found on
/// the air, where they hold for all stations.
fn checksum(bits: &[bool]) -> u16 {
    let zeros = [false; 16];
    let register = bits.iter().rev().chain(&zeros).fold(0u32, |v, &bit| {
        let v = v << 1 | u32::from(bit);
        if v >> 16 == 1 { v ^ 0x1_080B } else { v }
    });
    (register >> 4) as u16 ^ 0xAA9
}

fn received(bits: Bits) -> u16 {
    bits.0[BITS - CRC_BITS..]
        .iter()
        .rev()
        .fold(0, |v, &b| v << 1 | u16::from(b))
}

#[cfg(test)]
pub mod tests {
    use super::*;

    /// The 80 bits of a block with one message, as sent.
    pub fn block(id: u32, fields: &[(u32, usize)]) -> Vec<bool> {
        let mut bits = vec![false; 2];
        for &(value, size) in [(id, 4)].iter().chain(fields) {
            bits.extend((0..size).rev().map(|k| value >> k & 1 == 1));
        }
        bits.resize(BITS - CRC_BITS, false);
        let crc = checksum(&bits);
        bits.extend((0..CRC_BITS).map(|k| crc >> k & 1 == 1));
        bits.chunks(8)
            .flat_map(|byte| byte.iter().rev().copied())
            .collect()
    }

    #[test]
    fn names_numbers_and_places_are_read() {
        let mut reader = StationReader::default();
        assert!(reader.read(&block(0, &[(20, 5), (18, 5), (0, 3), (29_569, 19)])));
        assert!(reader.read(&block(1, &[(22, 5), (14, 5), (2, 5), (11, 5), (1, 2)])));
        let west = (1u32 << 22) - (81.5939f32 * 8192.0) as u32;
        assert!(reader.read(&block(4, &[(0, 1), (west, 22), (0, 4)])));
        assert!(reader.read(&block(
            4,
            &[(1, 1), ((28.5592f32 * 8192.0) as u32, 22), (0, 4)]
        )));
        assert!(reader.read(&block(6, &[(0, 2), (0, 1), (2, 6), (3, 8), (0, 10)])));
        let station = &reader.station;
        assert_eq!(station.country.as_deref(), Some("US"));
        assert_eq!(station.facility, Some(29_569));
        assert_eq!(station.name.as_deref(), Some("WOCL-FM"));
        assert!((station.latitude.unwrap() - 28.5592).abs() < 1e-3);
        assert!((station.longitude.unwrap() + 81.5939).abs() < 1e-3);
        assert_eq!(station.programmes, BTreeMap::from([(3, 3)]));

        let mut damaged = block(0, &[(20, 5)]);
        damaged[30] ^= true;
        assert!(!reader.read(&damaged));
    }

    #[test]
    fn a_text_is_given_once_whole() {
        let mut reader = StationReader::default();
        let bytes = |text: &[u8]| text.iter().map(|&b| (u32::from(b), 8)).collect::<Vec<_>>();
        let mut first = vec![(0, 4), (1, 1), (0, 3), (0, 3), (7, 7)];
        first.extend(bytes(b"XL106"));
        let mut second = vec![(1, 4), (1, 1), (0, 5)];
        second.extend(bytes(b".7\0\0\0\0"));
        reader.read(&block(8, &first));
        assert_eq!(reader.station.slogan, None);
        reader.read(&block(8, &second));
        assert_eq!(reader.station.slogan.as_deref(), Some("XL106.7"));
    }
}
