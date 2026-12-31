//! Audio coding shared by CDR and HD Radio: AAC-LC, spectral band replication
//! and parametric stereo (ISO/IEC 14496-3).
//!
//! DRA+ (CDR) uses the replication and the stereo of HE-AAC v2 unchanged. HDC
//! (HD Radio) is close to AAC-LC with that replication and the parametric
//! stereo of DRM: see [`hdc`] and [`drm_ps`].
//!
//! The other files are those of syom 0.6.0
//! (<https://github.com/ekhodzitsky/syom>, MIT, see `LICENSE`), whose public
//! interface decodes only AAC. Changed as little as possible: their paths, and
//! what is marked "Not in syom".

#![allow(dead_code, clippy::all)]

pub(crate) mod hdc;

pub(crate) mod bits;
pub(crate) mod drm_ps;
pub(crate) mod filterbank;
pub(crate) mod huff;
pub(crate) mod huff_esc;
pub(crate) mod huff_pair;
pub(crate) mod huff_quad;
pub(crate) mod ics;
pub(crate) mod imdct;
pub(crate) mod pns;
pub(crate) mod ps_data;
pub(crate) mod ps_decoder;
pub(crate) mod ps_decorr;
pub(crate) mod ps_huffman;
pub(crate) mod ps_hybrid;
pub(crate) mod ps_map;
pub(crate) mod ps_stereo;
pub(crate) mod sbr_decoder;
pub(crate) mod sbr_dequant;
pub(crate) mod sbr_element;
pub(crate) mod sbr_env_adjust;
pub(crate) mod sbr_envelope;
pub(crate) mod sbr_extension;
pub(crate) mod sbr_freq_bands;
pub(crate) mod sbr_grid;
pub(crate) mod sbr_header;
pub(crate) mod sbr_hf_gen;
pub(crate) mod sbr_huffman;
pub(crate) mod sbr_limiter;
pub(crate) mod sbr_noise_table;
pub(crate) mod sbr_qmf;
pub(crate) mod sbr_reconstruct;
pub(crate) mod sbr_time_grid;
pub(crate) mod section;
pub(crate) mod sf;
pub(crate) mod sf_tab;
pub(crate) mod spectrum;
pub(crate) mod stereo;
pub(crate) mod swb;
pub(crate) mod tns;

/// Why a payload was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    UnexpectedEnd,
    UnsupportedSampleRateIndex(u8),
    IcsInfoInvalid,
    SectionDataOverrun,
    InvalidCodebook(u8),
    HuffmanInvalid,
    SpectrumInvalid,
    FilterbankInvalid,
    Format(&'static str),
    SbrQmfInvalid,
    SbrFreqBandInvalid,
    SbrGridInvalid,
    SbrHuffInvalid,
    PsDataInvalid,
}

pub type Result<T> = core::result::Result<T, Error>;

pub(crate) mod error {
    pub use super::{Error, Result};
}

pub(crate) mod raw_data_block {
    /// The channel element an extension belongs to.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum IdSynEle {
        Sce,
        Cpe,
        Lfe,
        /// Not in syom: a mono channel coded as the base of a pair.
        Base,
    }
}
