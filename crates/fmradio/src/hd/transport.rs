//! Layer 2 (documents 1014s and 1017s): from the bits of a logical channel to
//! the audio packets of each programme.

use std::ops::Range;

use crate::digital::fec::crc8;

/// Bits of the header spread over a transfer frame.
const HEADER_BITS: usize = 24;

/// The bytes of a transfer frame, without the bits of its header. They are
/// sent lowest bit first.
pub fn payload(bits: &[bool]) -> Vec<u8> {
    let (first, step) = if bits.len() >= 72_000 {
        (bits.len() - 30_000, 1248)
    } else {
        (120, (bits.len() - 120) / 192 * 8)
    };
    let kept = bits
        .chunks(8)
        .flat_map(|byte| byte.iter().rev())
        .enumerate()
        .filter(|&(n, _)| n < first || (n - first) % step != 0 || (n - first) / step >= HEADER_BITS)
        .map(|(_, &bit)| bit);
    crate::digital::fec::pack(kept)
}

/// Part of a programme: whole packets, and the ends of two others.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct AudioUnit {
    /// 0 for HD1.
    pub programme: u8,
    /// The first packet ends one begun in the previous unit; the last one
    /// goes on in the next.
    pub first_continues: bool,
    pub last_continues: bool,
    /// None when the checksum is wrong.
    pub packets: Vec<Option<Vec<u8>>>,
    /// Bytes of the programme's data (titles).
    pub data: Vec<u8>,
}

const PROTECTED: usize = 96;
const PARITY: usize = 8;

/// The audio units of a payload, until the first that cannot be read.
pub fn audio_units(mut payload: Vec<u8>) -> Vec<AudioUnit> {
    let mut units = Vec::new();
    let mut at = 0;
    while let Some(header) = payload.get_mut(at..at + PROTECTED) {
        if !correct(header) {
            break;
        }
        let Some((unit, length)) = audio_unit(&payload[at..]) else {
            break;
        };
        units.push(unit);
        at += length;
    }
    units
}

/// An audio unit and its length.
fn audio_unit(data: &[u8]) -> Option<(AudioUnit, usize)> {
    let control: [u8; 6] = data.get(PARITY..PARITY + 6)?.try_into().ok()?;
    let codec = control[0] & 15;
    let count = usize::from(control[4] >> 1 & 63);
    let mut expansion = control[4] & 0x80 != 0;
    let data_end = usize::from(control[5]) + 1;
    // Where each packet ends, on 16 or 12 bits.
    let bits = if codec == 0 { 16 } else { 12 };
    let start = PARITY + control.len();
    let locator = |n: usize| -> Option<usize> {
        let (byte, half) = (start + n * bits / 8, !(n * bits).is_multiple_of(8));
        let word = usize::from(*data.get(byte)?) | usize::from(*data.get(byte + 1)?) << 8;
        Some(if bits == 16 {
            word
        } else if half {
            word >> 4
        } else {
            word & 0xFFF
        })
    };
    let ends: Vec<usize> = (0..count).map(locator).collect::<Option<_>>()?;

    let mut unit = AudioUnit {
        first_continues: control[3] & 2 != 0,
        last_continues: control[3] & 4 != 0,
        ..AudioUnit::default()
    };
    let mut at = start + (count * bits).div_ceil(8);
    while expansion {
        let byte = *data.get(at)?;
        at += 1;
        expansion = byte & 0x80 != 0;
        let more = match byte >> 4 & 7 {
            // Programme number, and two bytes more when displaced.
            1 => {
                unit.programme = byte >> 1 & 7;
                usize::from(byte & 1) * 2
            }
            // Programme type.
            2 => 1,
            _ => 0,
        };
        if more > 0 {
            expansion = *data.get(at + more - 1)? & 0x80 != 0;
            at += more;
        }
    }
    unit.data = data.get(at..data_end)?.to_vec();
    let mut from = data_end;
    for end in ends {
        let packet: Range<usize> = from..end;
        let checksum = *data.get(end)?;
        let packet = data.get(packet)?;
        unit.packets
            .push((crc8(packet) == checksum).then(|| packet.to_vec()));
        from = end + 1;
    }
    (from > data_end).then_some((unit, from))
}

/// Puts back together the packets cut between two units of a programme.
#[derive(Debug, Default)]
pub struct Assembler {
    /// A packet begun; None in it when damaged.
    begun: Option<Option<Vec<u8>>>,
}

impl Assembler {
    /// Forgets what the previous unit began: it was lost.
    pub fn interrupt(&mut self) {
        self.begun = None;
    }

    /// The whole packets, None for the damaged ones.
    pub fn add(&mut self, unit: AudioUnit) -> Vec<Option<Vec<u8>>> {
        let last = unit.packets.len().saturating_sub(1);
        let mut whole = Vec::new();
        for (n, mut packet) in unit.packets.into_iter().enumerate() {
            if n == 0 && unit.first_continues {
                let Some(begun) = self.begun.take() else {
                    if last == 0 && unit.last_continues {
                        self.begun = Some(None);
                    }
                    continue;
                };
                packet = begun.zip(packet).map(|(mut begun, end)| {
                    begun.extend(end);
                    begun
                });
            }
            if n == last && unit.last_continues {
                self.begun = Some(packet);
            } else {
                whole.push(packet);
            }
        }
        whole
    }
}

/// Corrects up to four bytes of a header, protected by a Reed-Solomon code
/// (96, 88) whose generator has the roots a to a^8. The first byte is the
/// lowest power. False when it cannot.
fn correct(header: &mut [u8]) -> bool {
    let syndromes: [u8; PARITY] = std::array::from_fn(|r| {
        header
            .iter()
            .enumerate()
            .fold(0, |sum, (n, &x)| sum ^ multiply(x, power((r + 1) * n)))
    });
    if syndromes == [0; PARITY] {
        return true;
    }
    // Berlekamp-Massey: the locator of the errors.
    let (mut locator, mut previous) = ([0u8; PARITY + 1], [0u8; PARITY + 1]);
    (locator[0], previous[0]) = (1, 1);
    let (mut errors, mut gap, mut last) = (0, 1, 1u8);
    for n in 0..PARITY {
        let discrepancy =
            (0..=errors.min(n)).fold(0, |sum, i| sum ^ multiply(locator[i], syndromes[n - i]));
        if discrepancy == 0 {
            gap += 1;
            continue;
        }
        let factor = multiply(discrepancy, inverse(last));
        let before = locator;
        for i in gap..=PARITY {
            locator[i] ^= multiply(factor, previous[i - gap]);
        }
        if 2 * errors <= n {
            errors = n + 1 - errors;
            (previous, last, gap) = (before, discrepancy, 1);
        } else {
            gap += 1;
        }
    }
    if errors > PARITY / 2 {
        return false;
    }
    let evaluate = |polynomial: &[u8], x: u8| {
        polynomial
            .iter()
            .rev()
            .fold(0, |sum, &c| multiply(sum, x) ^ c)
    };
    // The values of the errors (Forney).
    let evaluator: [u8; PARITY] = std::array::from_fn(|n| {
        (0..=n).fold(0, |sum, i| sum ^ multiply(locator[i], syndromes[n - i]))
    });
    let mut found = 0;
    for (n, byte) in header.iter_mut().enumerate() {
        let x = power(255 - n % 255);
        if evaluate(&locator, x) != 0 {
            continue;
        }
        let slope = (1..=PARITY).step_by(2).fold(0, |sum, i| {
            sum ^ multiply(locator[i], (1..i).fold(1, |p, _| multiply(p, x)))
        });
        if slope == 0 {
            return false;
        }
        *byte ^= multiply(evaluate(&evaluator, x), inverse(slope));
        found += 1;
    }
    found == errors
}

/// Product in the field of 256 elements, polynomial 0x11D.
fn multiply(a: u8, b: u8) -> u8 {
    let (mut a, mut product) = (a, 0);
    for bit in 0..8 {
        if b >> bit & 1 == 1 {
            product ^= a;
        }
        a = a << 1 ^ if a & 0x80 != 0 { 0x1D } else { 0 };
    }
    product
}

/// The generator a = 2 to a power.
fn power(exponent: usize) -> u8 {
    let (mut result, mut square, mut exponent) = (1, 2, exponent % 255);
    while exponent > 0 {
        if exponent & 1 == 1 {
            result = multiply(result, square);
        }
        square = multiply(square, square);
        exponent >>= 1;
    }
    result
}

fn inverse(x: u8) -> u8 {
    // x^254
    (0..7)
        .fold((1, x), |(result, power), _| {
            let square = multiply(power, power);
            (multiply(result, square), square)
        })
        .0
}

#[cfg(test)]
pub mod tests {
    use super::*;

    /// A unit of whole packets.
    fn unit(programme: u8, packets: &[Vec<u8>], data: &[u8]) -> Vec<u8> {
        let start = PARITY + 6 + 2 * packets.len() + 1;
        let mut unit = vec![0; PARITY];
        unit.extend([0, 0, 0, 0, 0x80 | (packets.len() as u8) << 1]);
        unit.push((start + data.len() - 1) as u8);
        let mut end = start + data.len();
        for packet in packets {
            end += packet.len();
            unit.extend((end as u16).to_le_bytes());
            end += 1;
        }
        unit.push(0x10 | programme << 1);
        unit.extend(data);
        for packet in packets {
            unit.extend(packet);
            unit.push(crc8(packet));
        }
        protect(&mut unit[..PROTECTED]);
        unit
    }

    /// Number, packets, and data.
    type Content<'a> = (u8, &'a [Vec<u8>], &'a [u8]);

    /// The bits of a transfer frame with these programmes.
    pub fn frame_bits(size: usize, programmes: &[Content]) -> Vec<bool> {
        let mut units: Vec<u8> = programmes
            .iter()
            .flat_map(|&(programme, packets, data)| unit(programme, packets, data))
            .collect();
        assert!(units.len() <= (size - HEADER_BITS) / 8, "{}", units.len());
        units.resize((size - HEADER_BITS) / 8, 0);
        let mut bits = units
            .iter()
            .flat_map(|byte| (0..8).rev().map(move |k| byte >> k & 1 == 1));
        let (first, step) = match size {
            146_176 => (116_176, 1248),
            _ => (120, 184),
        };
        let mut frame: Vec<bool> = (0..size)
            .map(|n| {
                let header = n >= first && (n - first) % step == 0 && (n - first) / step < 24;
                if header { true } else { bits.next().unwrap() }
            })
            .collect();
        for byte in frame.chunks_mut(8) {
            byte.reverse();
        }
        frame
    }

    /// A header with its parity: the code word is a multiple of the generator.
    pub fn protect(header: &mut [u8]) {
        let mut generator = vec![1u8];
        for r in 1..=PARITY {
            let mut next = vec![0; generator.len() + 1];
            for (i, &c) in generator.iter().enumerate() {
                next[i] ^= multiply(c, power(r));
                next[i + 1] ^= c;
            }
            generator = next;
        }
        let mut rest = header.to_vec();
        rest[..PARITY].fill(0);
        for n in (PARITY..rest.len()).rev() {
            let c = rest[n];
            for (i, &g) in generator.iter().enumerate() {
                rest[n - PARITY + i] ^= multiply(c, g);
            }
        }
        header[..PARITY].copy_from_slice(&rest[..PARITY]);
    }

    #[test]
    fn four_bytes_of_a_header_are_corrected() {
        let mut sent: Vec<u8> = (0..PROTECTED).map(|n| (n * 37 + 5) as u8).collect();
        protect(&mut sent);
        for places in [&[][..], &[0], &[95], &[3, 50], &[1, 2, 40, 90]] {
            let mut header = sent.clone();
            for &n in places {
                header[n] ^= 0x41 + n as u8;
            }
            assert!(correct(&mut header), "{places:?}");
            assert_eq!(header, sent, "{places:?}");
        }
        let mut header = sent.clone();
        header[10..17].iter_mut().for_each(|byte| *byte ^= 0x55);
        assert!(!correct(&mut header) || header != sent);
    }

    #[test]
    fn packets_cut_between_units_are_put_back_together() {
        let unit = |first, last, packets: &[&[u8]]| AudioUnit {
            first_continues: first,
            last_continues: last,
            packets: packets.iter().map(|p| Some(p.to_vec())).collect(),
            ..AudioUnit::default()
        };
        let mut assembler = Assembler::default();
        // The start of the first packet was not received.
        assert_eq!(
            assembler.add(unit(true, true, &[b"x", b"a", b"b"])),
            [Some(b"a".to_vec())]
        );
        assert_eq!(assembler.add(unit(true, true, &[b"c"])), []);
        assert_eq!(
            assembler.add(unit(true, false, &[b"d", b"e"])),
            [Some(b"bcd".to_vec()), Some(b"e".to_vec())]
        );
        assembler.add(unit(false, true, &[b"f"]));
        assembler.interrupt();
        assert_eq!(
            assembler.add(unit(true, false, &[b"g", b"h"])),
            [Some(b"h".to_vec())]
        );
    }
}
