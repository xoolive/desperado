//! HDC, the audio coding of HD Radio: AAC-LC at 22.05 kHz with another header,
//! and spectral band replication up to 44.1 kHz.
//!
//! HDC has no public specification. The author worked out the layout of its
//! headers (this file only) by hand, without the code of nrsc5, for the earlier
//! `hdradio-syom` crate.

use super::bits::BitReader;
use super::filterbank::Filterbank;
use super::ics::{IcsInfo, WindowSequence, WindowShape, grouping_of};
use super::pns::{self, Lcg};
use super::raw_data_block::IdSynEle;
use super::sbr_decoder::{SbrDecoder, planes_f32};
use super::sbr_extension::SbrExtensionData;
use super::sbr_header::SbrHeader;
use super::section::SectionData;
use super::sf::{self, ScaleFactors};
use super::spectrum;
use super::stereo::{self, MsInfo};
use super::swb::{long_offsets, short_offsets};
use super::tns::{self, TnsData, TnsFilter, TnsWindow};
use super::{Error, Result};

/// 22.05 kHz among the AAC sampling rates.
const RATE_INDEX: u8 = 7;
const FULL_SCALE: f32 = 32768.0;

#[derive(Default)]
struct Channel {
    spectrum: Vec<f32>,
    sections: SectionData,
    factors: ScaleFactors,
    bank: Filterbank,
}

impl Channel {
    fn parse(&mut self, bits: &mut BitReader<'_>, ics: &IcsInfo) -> Result<()> {
        let global_gain = bits.read(8)? as u8;
        let mut quantised = Vec::new();
        self.sections.parse_into(bits, ics)?;
        sf::parse_into(
            bits,
            ics,
            &self.sections.sfb_cb,
            global_gain,
            &mut self.factors,
        )?;
        spectrum::parse_quant_into(bits, ics, &self.sections, RATE_INDEX, &mut quantised)?;
        spectrum::rescale_into(
            &quantised,
            ics,
            &self.sections,
            &self.factors,
            RATE_INDEX,
            &mut self.spectrum,
        )
    }

    fn synthesise(
        &mut self,
        ics: &IcsInfo,
        shaping: Option<&TnsData>,
        noise: &mut Lcg,
    ) -> Result<Vec<f32>> {
        let mut pcm = Vec::new();
        pns::apply(
            &mut self.spectrum,
            ics,
            &self.sections,
            &self.factors,
            RATE_INDEX,
            noise,
            None,
        )?;
        if let Some(shaping) = shaping {
            tns::apply(&mut self.spectrum, shaping, ics, RATE_INDEX)?;
        }
        self.bank.synthesize_into(&self.spectrum, ics, &mut pcm)?;
        Ok(pcm)
    }
}

/// Decodes the packets of one programme.
#[derive(Default)]
pub struct HdcDecoder {
    left: Channel,
    right: Channel,
    noise: Lcg,
    header: Option<SbrHeader>,
    /// Channels it was made for, and the band replication.
    replication: Option<(usize, SbrDecoder)>,
}

impl HdcDecoder {
    /// Rate of the sound.
    pub const SAMPLE_RATE: u32 = 44_100;
    /// Samples of a packet, for each channel.
    pub const SAMPLES: usize = 2048;

    /// The sound of a packet, ±1 at full scale. It stops at 11 kHz until the
    /// first header of the band replication, sent about once a second.
    pub fn decode(&mut self, packet: &[u8]) -> Result<Vec<[f32; 2]>> {
        let bits = &mut BitReader::new(packet);
        let stereo = match bits.read(3)? {
            0 | 1 | 5 | 6 => false,
            2 | 7 => true,
            _ => return Err(Error::Format("HDC block type")),
        };
        let ics = window(bits)?;
        let mid_side = stereo.then(|| MsInfo::parse(bits, &ics)).transpose()?;
        let mut shaping = || -> Result<Option<TnsData>> {
            bits.read_bit()?
                .then(|| noise_shaping(bits, &ics))
                .transpose()
        };
        let shaping = (shaping()?, if stereo { shaping()? } else { None });
        self.left.parse(bits, &ics)?;
        if stereo {
            self.right.parse(bits, &ics)?;
        }
        if let Some(mid_side) = &mid_side {
            stereo::apply_ms(
                &mut self.left.spectrum,
                &mut self.right.spectrum,
                &ics,
                &self.left.sections,
                &self.right.sections,
                mid_side,
                RATE_INDEX,
            )?;
        }
        let mut core = vec![
            self.left
                .synthesise(&ics, shaping.0.as_ref(), &mut self.noise)?,
        ];
        if stereo {
            core.push(
                self.right
                    .synthesise(&ics, shaping.1.as_ref(), &mut self.noise)?,
            );
        }
        let extension = self.extension(bits, stereo);
        self.replicate(&core, extension.as_ref())
    }

    /// The sound in place of a lost packet: silence.
    pub fn conceal(&mut self) -> Vec<[f32; 2]> {
        let channels = self.replication.as_ref().map_or(1, |(count, _)| *count);
        let core = vec![vec![0.0; Self::SAMPLES / 2]; channels];
        self.left.bank = Filterbank::new();
        self.right.bank = Filterbank::new();
        self.replicate(&core, None)
            .unwrap_or_else(|_| vec![[0.0; 2]; Self::SAMPLES])
    }

    /// The band replication data, after the core.
    fn extension(&mut self, bits: &mut BitReader<'_>, stereo: bool) -> Option<SbrExtensionData> {
        // The identifier of a fill element, then whether there is any.
        if bits.read(3).ok()? != 6 || !bits.read_bit().ok()? {
            return None;
        }
        let element = if stereo {
            IdSynEle::Cpe
        } else {
            IdSynEle::Base
        };
        let extension =
            SbrExtensionData::parse(bits, element, false, Self::SAMPLE_RATE, None, self.header)
                .ok()?;
        self.header = Some(extension.header);
        Some(extension)
    }

    fn replicate(
        &mut self,
        core: &[Vec<f32>],
        extension: Option<&SbrExtensionData>,
    ) -> Result<Vec<[f32; 2]>> {
        if self
            .replication
            .as_ref()
            .is_none_or(|(channels, _)| *channels != core.len())
        {
            let decoder = SbrDecoder::new(Self::SAMPLE_RATE, core.len())?;
            self.replication = Some((core.len(), decoder));
        }
        let Some((_, decoder)) = &mut self.replication else {
            return Err(Error::SbrQmfInvalid);
        };
        let core: Vec<Vec<f64>> = core
            .iter()
            .map(|plane| plane.iter().copied().map(f64::from).collect())
            .collect();
        let core: Vec<&[f64]> = core.iter().map(Vec::as_slice).collect();
        let planes = match extension.map(|extension| decoder.process_frame(extension, &core)) {
            Some(Ok(planes)) => planes,
            // Without usable replication, the core still makes sound.
            Some(Err(_)) | None => decoder.upsample_frame(&core)?,
        };
        let planes = planes_f32(planes, false);
        let (Some(left), Some(right)) = (planes.first(), planes.last()) else {
            return Err(Error::SbrQmfInvalid);
        };
        Ok(left
            .iter()
            .zip(right)
            .map(|(&l, &r)| [l / FULL_SCALE, r / FULL_SCALE])
            .collect())
    }
}

/// The window header: that of AAC, with shape and sequence swapped and without
/// prediction.
fn window(bits: &mut BitReader<'_>) -> Result<IcsInfo> {
    if bits.read_bit()? {
        return Err(Error::Format("HDC window header"));
    }
    let window_shape = WindowShape::from_bit(bits.read_bit()?);
    let window_sequence = WindowSequence::from_bits(bits.read(2)? as u8);
    let (max_sfb, grouping, offsets) = if window_sequence.is_eight_short() {
        (
            bits.read(4)? as u8,
            Some(bits.read(7)? as u8),
            short_offsets(RATE_INDEX)?,
        )
    } else {
        (bits.read(6)? as u8, None, long_offsets(RATE_INDEX)?)
    };
    let (num_windows, num_window_groups, window_group_length) =
        grouping_of(window_sequence, grouping);
    let num_swb = offsets.len().saturating_sub(1) as u8;
    if max_sfb > num_swb {
        return Err(Error::IcsInfoInvalid);
    }
    Ok(IcsInfo {
        window_sequence,
        window_shape,
        max_sfb,
        num_windows,
        num_window_groups,
        window_group_length,
        num_swb,
    })
}

/// Temporal noise shaping: that of AAC, but a long window always has one filter.
fn noise_shaping(bits: &mut BitReader<'_>, ics: &IcsInfo) -> Result<TnsData> {
    let short = ics.window_sequence.is_eight_short();
    let (length_bits, order_bits) = if short { (4, 3) } else { (6, 5) };
    let windows = (0..ics.num_windows)
        .map(|_| {
            if short && !bits.read_bit()? {
                return Ok(TnsWindow {
                    coef_res: false,
                    filters: Vec::new(),
                });
            }
            let coef_res = bits.read_bit()?;
            let length = bits.read(length_bits)? as u8;
            let order = bits.read(order_bits)? as u8;
            let mut filter = TnsFilter {
                length,
                order,
                direction: false,
                coef_compress: false,
                coef: Vec::new(),
            };
            if order > 0 {
                filter.direction = bits.read_bit()?;
                filter.coef_compress = bits.read_bit()?;
                let size = 3 + u32::from(coef_res) - u32::from(filter.coef_compress);
                filter.coef = (0..order)
                    .map(|_| Ok(bits.read(size)? as u8))
                    .collect::<Result<_>>()?;
            }
            Ok(TnsWindow {
                coef_res,
                filters: vec![filter],
            })
        })
        .collect::<Result<_>>()?;
    Ok(TnsData { windows })
}
