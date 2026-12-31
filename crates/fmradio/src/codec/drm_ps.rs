//! Parametric stereo of DRM: ETSI ES 201 980 V3.2.1, clause 5.7 and annex I.
//!
//! Two stages in the QMF domain of a mono signal: an ambience, added to one
//! side and removed from the other, then a panorama.

use crate::codec::bits::BitReader;
use crate::codec::sbr_qmf::Complex;
use crate::codec::{Error, Result};
use std::f64::consts::PI;

/// Huffman tables, (length, code) by index: coded in frequency or in time.
const F_SA: [(u8, u32); 15] = [
    (7, 126),
    (7, 127),
    (6, 61),
    (6, 60),
    (5, 27),
    (4, 12),
    (4, 11),
    (1, 0),
    (4, 10),
    (5, 26),
    (5, 28),
    (6, 58),
    (6, 59),
    (6, 62),
    (3, 4),
];
const T_SA: [(u8, u32); 15] = [
    (8, 254),
    (7, 126),
    (7, 124),
    (6, 60),
    (5, 28),
    (4, 12),
    (3, 4),
    (1, 0),
    (3, 5),
    (4, 13),
    (5, 29),
    (6, 61),
    (7, 125),
    (9, 510),
    (9, 511),
];
const F_PAN: [(u8, u32); 29] = [
    (16, 65532),
    (15, 32762),
    (16, 65533),
    (15, 32763),
    (13, 8188),
    (14, 16378),
    (12, 4092),
    (9, 510),
    (9, 508),
    (8, 252),
    (7, 124),
    (6, 60),
    (5, 28),
    (2, 2),
    (1, 0),
    (3, 6),
    (5, 29),
    (6, 61),
    (7, 125),
    (8, 253),
    (9, 509),
    (10, 1022),
    (12, 4093),
    (14, 16379),
    (14, 16380),
    (15, 32764),
    (16, 65534),
    (15, 32765),
    (16, 65535),
];
const T_PAN: [(u8, u32); 29] = [
    (18, 262136),
    (18, 262137),
    (18, 262138),
    (18, 262139),
    (15, 32764),
    (16, 65532),
    (14, 16380),
    (13, 8188),
    (12, 4092),
    (11, 2044),
    (8, 254),
    (6, 62),
    (4, 14),
    (2, 2),
    (1, 0),
    (3, 6),
    (5, 30),
    (7, 126),
    (9, 510),
    (11, 2045),
    (12, 4093),
    (13, 8189),
    (14, 16381),
    (16, 65533),
    (15, 32765),
    (18, 262140),
    (18, 262141),
    (18, 262142),
    (18, 262143),
];
/// `bs_extension_id` of this stereo.
pub const EXTENSION_ID_DRM_PS: u8 = 0;

/// Quantised gains of the ambience and panorama, by class, and the class and
/// QMF bands of each scale factor band (tables I.10 to I.15).
const SA_Q: [[f64; 8]; 2] = [
    [0., 0.0501, 0.0706, 0.0995, 0.1399, 0.1957, 0.2713, 0.3699],
    [0., 0.1778, 0.2818, 0.4467, 0.5623, 0.7079, 0.8913, 1.],
];
const PAN_Q: [[f64; 8]; 5] = [
    [0., 0.1661, 0.3322, 0.4983, 0.6644, 0.8305, 0.9966, 1.3288],
    [0., 0.1661, 0.3322, 0.6644, 0.9966, 1.3288, 1.8271, 2.3253],
    [0., 0.3322, 0.6644, 0.9966, 1.4949, 2.1593, 2.8236, 3.4880],
    [0., 0.3322, 0.8305, 1.4949, 2.1593, 2.9897, 3.8202, 4.6507],
    [0., 0.3322, 0.8305, 1.6610, 2.4914, 3.4880, 4.6507, 5.8134],
];
const SA_CLASS: [usize; 8] = [0, 1, 1, 1, 1, 1, 1, 1];
const PAN_CLASS: [usize; 20] = [0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 4, 4, 4];
const F_SA_T: [usize; 9] = [0, 1, 2, 3, 5, 7, 10, 13, 23];
const F_PAN_T: [usize; 21] = [
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 18, 22, 26, 32, 64,
];
/// QMF bands with an ambience.
const N: usize = 23;
/// All-pass links of the ambience: gains, delays, fractional delays.
const A: [f64; 3] = [0.65143905753106, 0.56471812200776, 0.48954165955695];
const D: [usize; 3] = [3, 4, 5];
const Q: [f64; 3] = [0.43, 0.75, 0.347];

fn huff(r: &mut BitReader<'_>, t: &[(u8, u32)]) -> Result<i32> {
    let (mut c, mut l) = (0u32, 0u8);
    while l < 18 {
        c = c << 1 | r.read_u32(1).map_err(|_| Error::PsDataInvalid)?;
        l += 1;
        if let Some(i) = t.iter().position(|&e| e == (l, c)) {
            return Ok(i as i32 - (t.len() / 2) as i32);
        }
    }
    Err(Error::PsDataInvalid)
}

fn indices(
    r: &mut BitReader<'_>,
    prev: &mut [i32],
    f: &[(u8, u32)],
    t: &[(u8, u32)],
    lo: i32,
) -> Result<()> {
    let dt = r.read_u32(1).map_err(|_| Error::PsDataInvalid)? == 1;
    let mut new = prev.to_vec();
    for i in 0..new.len() {
        let base = if dt {
            prev[i]
        } else if i > 0 {
            new[i - 1]
        } else {
            0
        };
        new[i] = base + huff(r, if dt { t } else { f })?;
        if !(lo..=7).contains(&new[i]) {
            return Err(Error::PsDataInvalid);
        }
    }
    prev.copy_from_slice(&new);
    Ok(())
}

#[derive(Debug, Clone, Copy)]
struct Band {
    delay: [Complex; 2],
    links: [[Complex; 5]; 3],
    at: [usize; 3],
    peak: f64,
    smooth: f64,
    smooth_diff: f64,
}

#[derive(Debug)]
pub struct DrmPs {
    sa: [i32; 8],
    pan: [i32; 20],
    on: (bool, bool),
    g_sa: [f64; N],
    g_pan: [f64; 64],
    bands: Vec<Band>,
}

impl DrmPs {
    pub fn new() -> Self {
        let z = Complex::default();
        let b = Band {
            delay: [z; 2],
            links: [[z; 5]; 3],
            at: [0; 3],
            peak: 0.,
            smooth: 0.,
            smooth_diff: 0.,
        };
        DrmPs {
            sa: [0; 8],
            pan: [0; 20],
            on: (false, false),
            g_sa: [0.; N],
            g_pan: [0.; 64],
            bands: vec![b; N],
        }
    }

    fn parse(&mut self, data: &[u8]) -> Result<()> {
        let mut r = BitReader::new(data);
        let mut bit = || {
            r.read_u32(1)
                .map(|b| b == 1)
                .map_err(|_| Error::PsDataInvalid)
        };
        let on = (bit()?, bit()?);
        let (mut sa, mut pan) = (self.sa, self.pan);
        if on.0 {
            indices(&mut r, &mut sa, &F_SA, &T_SA, 0)?;
        }
        if on.1 {
            indices(&mut r, &mut pan, &F_PAN, &T_PAN, -7)?;
        }
        (self.on, self.sa, self.pan) = (on, sa, pan);
        Ok(())
    }

    pub fn process(
        &mut self,
        data: Option<&[u8]>,
        x: &[[Complex; 64]],
    ) -> (Vec<[Complex; 64]>, Vec<[Complex; 64]>) {
        if let Some(d) = data {
            // A damaged element keeps the last settings (clause 5.7.5).
            let _ = self.parse(d);
        }
        let (mut g_sa, mut g_pan) = ([0.; N], [0.; 64]);
        if self.on.0 {
            for i in 0..8 {
                g_sa[F_SA_T[i]..F_SA_T[i + 1]].fill(SA_Q[SA_CLASS[i]][self.sa[i] as usize]);
            }
        }
        if self.on.1 {
            for i in 0..20 {
                let v = self.pan[i];
                g_pan[F_PAN_T[i]..F_PAN_T[i + 1]]
                    .fill(PAN_Q[PAN_CLASS[i]][v.unsigned_abs() as usize] * f64::from(v.signum()));
            }
        }
        let (mut left, mut right) = (x.to_vec(), x.to_vec());
        let slots = x.len() as f64;
        for m in 0..N {
            let b = &mut self.bands[m];
            let decay = if m > 3 {
                1. - 0.05 * (m as f64 - 3.)
            } else {
                1.
            };
            let direct = |g: f64| (1. - g * g).max(0.).sqrt();
            for n in 0..x.len() {
                let v = x[n][m];
                let nrg = v.re * v.re + v.im * v.im;
                b.peak = (0.76592833836465 * b.peak).max(nrg);
                b.smooth += 0.25 * (nrg - b.smooth);
                b.smooth_diff += 0.25 * (b.peak - nrg - b.smooth_diff);
                let duck = if 1.5 * b.smooth_diff > b.smooth {
                    b.smooth / (1.5 * b.smooth_diff)
                } else {
                    1.
                };
                let mut s = b.delay[n % 2];
                b.delay[n % 2] = v;
                for k in 0..3 {
                    let g = A[k] * decay;
                    let (sin, cos) = (-PI * Q[k] * (m as f64 + 0.5)).sin_cos();
                    let w = b.links[k][b.at[k]];
                    let qw = Complex {
                        re: w.re * cos - w.im * sin,
                        im: w.re * sin + w.im * cos,
                    };
                    let new = Complex {
                        re: s.re + g * qw.re,
                        im: s.im + g * qw.im,
                    };
                    b.links[k][b.at[k]] = new;
                    b.at[k] = (b.at[k] + 1) % D[k];
                    s = Complex {
                        re: qw.re - g * new.re,
                        im: qw.im - g * new.im,
                    };
                }
                let t = n as f64 / slots;
                let g = self.g_sa[m] + (g_sa[m] - self.g_sa[m]) * t;
                let d = direct(self.g_sa[m]) + (direct(g_sa[m]) - direct(self.g_sa[m])) * t;
                let a = 1.5625 * duck * g;
                left[n][m] = Complex {
                    re: d * v.re + a * s.re,
                    im: d * v.im + a * s.im,
                };
                right[n][m] = Complex {
                    re: d * v.re - a * s.re,
                    im: d * v.im - a * s.im,
                };
            }
        }
        for n in 0..x.len() {
            let t = n as f64 / slots;
            for m in 0..64 {
                let p = (self.g_pan[m] + (g_pan[m] - self.g_pan[m]) * t).exp2();
                let (l, r) = (2. * p / (1. + p), 2. / (1. + p));
                left[n][m] = Complex {
                    re: left[n][m].re * l,
                    im: left[n][m].im * l,
                };
                right[n][m] = Complex {
                    re: right[n][m].re * r,
                    im: right[n][m].im * r,
                };
            }
        }
        (self.g_sa, self.g_pan) = (g_sa, g_pan);
        (left, right)
    }
}
