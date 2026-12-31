//! What a programme is playing (documents 1028s and 1085s): ID3v2.3 tags in
//! HDLC-like frames.

use super::station::{latin_1, utf_16_little_endian};

const FLAG: u8 = 0x7E;
const ESCAPE: u8 = 0x7D;
/// Protocol of the frames with a tag.
const PROTOCOL: u8 = 0x21;
/// Longest frame kept: tags are about a hundred bytes long.
const LONGEST: usize = 4096;

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct HdTitle {
    pub title: Option<String>,
    pub artist: Option<String>,
    pub album: Option<String>,
    /// Many stations put the name of the programme there.
    pub genre: Option<String>,
}

#[derive(Debug, Default)]
pub struct TitleReader {
    /// The frame being received, without escapes; None before the first flag.
    frame: Option<Vec<u8>>,
    escaped: bool,
}

impl TitleReader {
    /// Bytes were lost: waits for the next frame.
    pub fn interrupt(&mut self) {
        *self = Self::default();
    }

    /// The last title completed by these bytes.
    pub fn add(&mut self, data: &[u8]) -> Option<HdTitle> {
        let mut last = None;
        for &byte in data {
            if byte == FLAG {
                let frame = self.frame.replace(Vec::new());
                self.escaped = false;
                last = frame.and_then(|frame| read(&frame)).or(last);
                continue;
            }
            let Some(frame) = &mut self.frame else {
                continue;
            };
            if byte == ESCAPE {
                self.escaped = true;
            } else {
                frame.push(byte ^ if self.escaped { 0x20 } else { 0 });
                self.escaped = false;
            }
            if frame.len() > LONGEST {
                self.frame = None;
            }
        }
        last
    }
}

/// The title of a frame, when its checksum is right.
fn read(frame: &[u8]) -> Option<HdTitle> {
    if frame.first() != Some(&PROTOCOL) || checksum(frame) != 0xF0B8 {
        return None;
    }
    let start = frame.windows(3).position(|bytes| bytes == b"ID3")?;
    let mut tags = frame.get(start + 10..frame.len() - 2)?;
    let mut title = HdTitle::default();
    while let Some((header, rest)) = tags.split_at_checked(10) {
        let size = u32::from_be_bytes([header[4], header[5], header[6], header[7]]) as usize;
        let Some((content, rest)) = rest.split_at_checked(size) else {
            break;
        };
        tags = rest;
        let field = match &header[..4] {
            b"TIT2" => &mut title.title,
            b"TPE1" => &mut title.artist,
            b"TALB" => &mut title.album,
            b"TCON" => &mut title.genre,
            _ => continue,
        };
        *field = text(content);
    }
    (title != HdTitle::default()).then_some(title)
}

fn text(content: &[u8]) -> Option<String> {
    let (&encoding, bytes) = content.split_first()?;
    let text = match (encoding, bytes) {
        (0, _) => latin_1(bytes),
        (1, [0xFF, 0xFE, bytes @ ..]) => utf_16_little_endian(bytes),
        _ => return None,
    };
    let text = text.split('\0').next()?.trim();
    (!text.is_empty()).then(|| text.to_string())
}

/// The checksum of RFC 1662: always the same over a whole frame.
fn checksum(data: &[u8]) -> u16 {
    data.iter().fold(0xFFFF, |crc, &byte| {
        (0..8).fold(crc ^ u16::from(byte), |c, _| {
            c >> 1 ^ if c & 1 == 1 { 0x8408 } else { 0 }
        })
    })
}

#[cfg(test)]
pub mod tests {
    use super::*;

    /// A frame with its flag, as sent.
    pub fn frame(tags: &[(&[u8; 4], &str)]) -> Vec<u8> {
        let mut content = vec![PROTOCOL];
        content.extend(b"ID3\x03\0\0\0\0\0\0");
        for (name, text) in tags {
            content.extend(*name);
            content.extend((text.chars().count() as u32 + 1).to_be_bytes());
            content.extend([0, 0, 0]);
            content.extend(text.chars().map(|c| c as u8));
        }
        content.extend((!checksum(&content)).to_le_bytes());
        let mut sent = vec![FLAG];
        for byte in content {
            if byte == FLAG || byte == ESCAPE {
                sent.extend([ESCAPE, byte ^ 0x20]);
            } else {
                sent.push(byte);
            }
        }
        sent
    }

    #[test]
    fn a_title_is_read_in_pieces() {
        let mut sent = frame(&[(b"TIT2", "Halo }~"), (b"TPE1", "Beyonc\u{e9}")]);
        sent.push(FLAG);
        let mut reader = TitleReader::default();
        let titles: Vec<HdTitle> = sent.chunks(7).filter_map(|part| reader.add(part)).collect();
        assert_eq!(titles.len(), 1);
        assert_eq!(titles[0].title.as_deref(), Some("Halo }~"));
        assert_eq!(titles[0].artist.as_deref(), Some("Beyoncé"));

        sent[20] ^= 1;
        assert_eq!(TitleReader::default().add(&sent), None);
    }
}
