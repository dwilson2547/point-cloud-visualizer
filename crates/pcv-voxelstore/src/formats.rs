//! Wire point format encoders matching `public/viewer.js` (`q8_chunk_v2`, `xyzi_q4_v2`, `xyz_rgb_i_v1`).

use crate::lod::{frustum_contains_point, Frustum};

pub const FORMAT_XYZ_RGB_I_V1: &str = "xyz_rgb_i_v1";
pub const FORMAT_XYZI_Q4_V2: &str = "xyzi_q4_v2";
pub const FORMAT_Q8_CHUNK_V2: &str = "q8_chunk_v2";
pub const FORMAT_Q8_CHUNK_V3: &str = "q8_chunk_v3";

pub const STRIDE_XYZ_RGB_I_V1: usize = 18;
pub const STRIDE_XYZI_Q4_V2: usize = 7;
pub const STRIDE_Q8_CHUNK_V2: usize = 7;
pub const STRIDE_Q8_CHUNK_V3: usize = 11;

pub const Q4_METERS: f64 = 0.004;
pub const Q8_STEPS: f64 = 256.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ServeFormat {
    Q8ChunkV2,
    Q8ChunkV3,
    XyzRgbIV1,
}

impl ServeFormat {
    pub fn from_query(s: Option<&str>) -> Self {
        match s {
            Some(FORMAT_XYZ_RGB_I_V1) => Self::XyzRgbIV1,
            Some(FORMAT_Q8_CHUNK_V3) => Self::Q8ChunkV3,
            _ => Self::Q8ChunkV2,
        }
    }

    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Q8ChunkV2 => FORMAT_Q8_CHUNK_V2,
            Self::Q8ChunkV3 => FORMAT_Q8_CHUNK_V3,
            Self::XyzRgbIV1 => FORMAT_XYZ_RGB_I_V1,
        }
    }

    pub fn stride_bytes(&self) -> usize {
        match self {
            Self::Q8ChunkV2 => STRIDE_Q8_CHUNK_V2,
            Self::Q8ChunkV3 => STRIDE_Q8_CHUNK_V3,
            Self::XyzRgbIV1 => STRIDE_XYZ_RGB_I_V1,
        }
    }
}

#[inline]
fn clamp_u8(v: i32) -> u8 {
    v.clamp(0, 255) as u8
}

#[inline]
fn clamp_i16(v: i32) -> i16 {
    v.clamp(i16::MIN as i32, i16::MAX as i32) as i16
}

#[inline]
pub fn range_rgb(shade: u8) -> (u8, u8, u8) {
    (shade, shade.saturating_add(20), 255u8.saturating_sub(shade / 2))
}

/// Encode world-frame `(x, y, z, intensity_u8)` points as `q8_chunk_v2` (7 B/pt).
pub fn encode_q8_chunk(
    points: &[(f64, f64, f64, u8)],
    origin: [f64; 3],
    chunk_size_m: f64,
) -> Vec<u8> {
    let mut out = Vec::with_capacity(points.len() * STRIDE_Q8_CHUNK_V2);
    let scale = Q8_STEPS / chunk_size_m;
    for &(x, y, z, inten) in points {
        let (r, g, b) = range_rgb(inten);
        out.push(clamp_u8(((x - origin[0]) * scale).floor() as i32));
        out.push(clamp_u8(((y - origin[1]) * scale).floor() as i32));
        out.push(clamp_u8(((z - origin[2]) * scale).floor() as i32));
        out.push(r);
        out.push(g);
        out.push(b);
        out.push(inten);
    }
    out
}

/// Encode world-frame `(x, y, z, intensity_u8, first_spin)` points as `q8_chunk_v3` (11 B/pt):
/// `[qx: u8, qy: u8, qz: u8, r: u8, g: u8, b: u8, inten: u8, first_spin: u32 LE]`.
pub fn encode_q8_chunk_v3(
    points: &[(f64, f64, f64, u8, u32)],
    origin: [f64; 3],
    chunk_size_m: f64,
) -> Vec<u8> {
    let mut out = Vec::with_capacity(points.len() * STRIDE_Q8_CHUNK_V3);
    let scale = Q8_STEPS / chunk_size_m;
    for &(x, y, z, inten, first_spin) in points {
        let (r, g, b) = range_rgb(inten);
        out.push(clamp_u8(((x - origin[0]) * scale).floor() as i32));
        out.push(clamp_u8(((y - origin[1]) * scale).floor() as i32));
        out.push(clamp_u8(((z - origin[2]) * scale).floor() as i32));
        out.push(r);
        out.push(g);
        out.push(b);
        out.push(inten);
        out.extend_from_slice(&first_spin.to_le_bytes());
    }
    out
}

/// Encode world-frame `(x, y, z, intensity_u8)` points as `xyz_rgb_i_v1` (18 B/pt).
pub fn encode_xyz_rgb_i_v1(points: &[(f64, f64, f64, u8)]) -> Vec<u8> {
    let mut out = Vec::with_capacity(points.len() * STRIDE_XYZ_RGB_I_V1);
    for &(x, y, z, inten) in points {
        let (r, g, b) = range_rgb(inten);
        out.extend_from_slice(&(x as f32).to_le_bytes());
        out.extend_from_slice(&(y as f32).to_le_bytes());
        out.extend_from_slice(&(z as f32).to_le_bytes());
        out.push(r);
        out.push(g);
        out.push(b);
        let i16_val = (inten as u16) << 8;
        out.extend_from_slice(&i16_val.to_le_bytes());
        out.push(0);
    }
    out
}

#[inline]
pub fn rotate_vec(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let [qx, qy, qz, qw] = q;
    let [vx, vy, vz] = v;
    let tx = 2.0 * (qy * vz - qz * vy);
    let ty = 2.0 * (qz * vx - qx * vz);
    let tz = 2.0 * (qx * vy - qy * vx);
    [
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    ]
}

/// Encode a `PlacedCloud`'s local-frame `points_xyzi_f32le` (16 B/pt) into `xyzi_q4_v2` (7 B/pt)
/// for a viewer's live overlay (`chunk_update`), optionally frustum-culling and decimating.
pub fn encode_q4_overlay(
    points_xyzi_f32le: &[u8],
    pose_t: [f64; 3],
    pose_q: [f64; 4],
    frustum: Option<&Frustum>,
    max_points: Option<usize>,
) -> (Vec<u8>, usize) {
    let total = points_xyzi_f32le.len() / 16;
    if total == 0 {
        return (Vec::new(), 0);
    }

    // Collect indices of surviving points.
    let mut keep: Vec<usize> = Vec::with_capacity(total.min(max_points.unwrap_or(total)));
    if let Some(f) = frustum {
        for i in 0..total {
            let o = i * 16;
            let lx = f32::from_le_bytes(points_xyzi_f32le[o..o + 4].try_into().unwrap()) as f64;
            let ly = f32::from_le_bytes(points_xyzi_f32le[o + 4..o + 8].try_into().unwrap()) as f64;
            let lz = f32::from_le_bytes(points_xyzi_f32le[o + 8..o + 12].try_into().unwrap()) as f64;
            let w = rotate_vec(pose_q, [lx, ly, lz]);
            if frustum_contains_point(f, w[0] + pose_t[0], w[1] + pose_t[1], w[2] + pose_t[2]) {
                keep.push(i);
            }
        }
    } else {
        keep.extend(0..total);
    }

    let kept_len = keep.len();
    if kept_len == 0 {
        return (Vec::new(), 0);
    }

    let cap = max_points.filter(|&m| m > 0 && m < kept_len).unwrap_or(kept_len);
    let mut out = Vec::with_capacity(cap * STRIDE_XYZI_Q4_V2);
    let inv_q4 = 1.0 / Q4_METERS;

    if cap < kept_len {
        let step = kept_len as f64 / cap as f64;
        for j in 0..cap {
            let idx = keep[((j as f64) * step) as usize];
            write_q4_point(&mut out, points_xyzi_f32le, idx, inv_q4);
        }
    } else {
        for &idx in &keep {
            write_q4_point(&mut out, points_xyzi_f32le, idx, inv_q4);
        }
    }

    (out, cap)
}

#[inline]
fn write_q4_point(out: &mut Vec<u8>, src: &[u8], idx: usize, inv_q4: f64) {
    let o = idx * 16;
    let lx = f32::from_le_bytes(src[o..o + 4].try_into().unwrap()) as f64;
    let ly = f32::from_le_bytes(src[o + 4..o + 8].try_into().unwrap()) as f64;
    let lz = f32::from_le_bytes(src[o + 8..o + 12].try_into().unwrap()) as f64;
    let inten = f32::from_le_bytes(src[o + 12..o + 16].try_into().unwrap());
    out.extend_from_slice(&clamp_i16((lx * inv_q4).round() as i32).to_le_bytes());
    out.extend_from_slice(&clamp_i16((ly * inv_q4).round() as i32).to_le_bytes());
    out.extend_from_slice(&clamp_i16((lz * inv_q4).round() as i32).to_le_bytes());
    out.push(clamp_u8(inten.round() as i32));
}
