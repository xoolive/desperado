//! Spectral band replication and parametric stereo of HE-AAC v2 (ISO/IEC
//! 14496-3), which DRA+ uses unchanged.
//!
//! The other files are those of syom 0.6.0
//! (<https://github.com/ekhodzitsky/syom>, MIT, see `LICENSE`), whose public
//! interface decodes only AAC. Unchanged but for their paths: keep them so.

#![allow(dead_code, clippy::all)]

pub(crate) mod bits;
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

/// Why a payload was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    UnexpectedEnd,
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
    }
}
