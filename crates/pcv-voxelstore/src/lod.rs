//! View-driven LOD selection and frustum/range culling (exact Rust port of src/lod-select.ts).

use serde::{Deserialize, Serialize};

pub type Vec3 = [f64; 3];

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Aabb {
    pub min: Vec3,
    pub max: Vec3,
}

impl Aabb {
    pub fn empty() -> Self {
        Self {
            min: [f64::INFINITY; 3],
            max: [f64::NEG_INFINITY; 3],
        }
    }

    #[inline]
    pub fn expand(&mut self, x: f64, y: f64, z: f64) {
        if x < self.min[0] { self.min[0] = x; }
        if y < self.min[1] { self.min[1] = y; }
        if z < self.min[2] { self.min[2] = z; }
        if x > self.max[0] { self.max[0] = x; }
        if y > self.max[1] { self.max[1] = y; }
        if z > self.max[2] { self.max[2] = z; }
    }

    pub fn is_valid(&self) -> bool {
        self.min[0].is_finite() && self.max[0].is_finite()
    }
}

#[derive(Debug, Clone, Copy)]
pub struct ViewCamera {
    pub position: Vec3,
    pub forward: Vec3,
    pub up: Vec3,
    pub fov_y_rad: f64,
    pub viewport_px: [f64; 2],
    pub near_m: f64,
    pub far_m: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct LodLadder {
    pub fuse_voxel_m: f64,
    pub num_levels: u8,
}

impl LodLadder {
    pub fn spacing_m(&self, level: u8) -> f64 {
        let finest = self.num_levels.saturating_sub(1);
        let shift = finest.saturating_sub(level.min(finest)) as u32;
        self.fuse_voxel_m * (1u64 << shift) as f64
    }
}

#[derive(Debug, Clone, Copy)]
struct Plane {
    n: Vec3,
    d: f64,
}

#[derive(Debug, Clone)]
pub struct Frustum {
    planes: [Plane; 6],
    pub position: Vec3,
    pub tan_half_fov_y: f64,
    pub viewport_h: f64,
    pub near_m: f64,
    pub far_m: f64,
}

pub const DEFAULT_TARGET_PX: f64 = 1.5;

#[inline]
fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn norm(v: Vec3) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

#[inline]
fn normalize(v: Vec3) -> Vec3 {
    let l = norm(v);
    if l > 0.0 { [v[0] / l, v[1] / l, v[2] / l] } else { [0.0; 3] }
}

#[inline]
fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
fn scale(v: Vec3, s: f64) -> Vec3 {
    [v[0] * s, v[1] * s, v[2] * s]
}

fn plane_through(p: Vec3, a: Vec3, b: Vec3, interior: Vec3) -> Plane {
    let mut n = cross(a, b);
    if dot(n, interior) < 0.0 {
        n = [-n[0], -n[1], -n[2]];
    }
    Plane { n, d: -dot(n, p) }
}

pub fn build_frustum(camera: &ViewCamera) -> Frustum {
    let forward = normalize(camera.forward);
    let mut right = cross(forward, camera.up);
    if norm(right) < 1e-9 {
        right = cross(forward, [0.0, 0.0, 1.0]);
        if norm(right) < 1e-9 {
            right = cross(forward, [0.0, 1.0, 0.0]);
        }
    }
    right = normalize(right);
    let up = normalize(cross(right, forward));

    let aspect = if camera.viewport_px[1] > 0.0 {
        camera.viewport_px[0] / camera.viewport_px[1]
    } else {
        1.0
    };
    let tan_y = (camera.fov_y_rad * 0.5).tan();
    let tan_x = tan_y * aspect;

    let top_left = add(add(forward, scale(up, tan_y)), scale(right, -tan_x));
    let top_right = add(add(forward, scale(up, tan_y)), scale(right, tan_x));
    let bot_left = add(add(forward, scale(up, -tan_y)), scale(right, -tan_x));
    let bot_right = add(add(forward, scale(up, -tan_y)), scale(right, tan_x));

    let p = camera.position;
    let near_pt = add(p, scale(forward, camera.near_m));
    let far_pt = add(p, scale(forward, camera.far_m));
    let neg_fwd = scale(forward, -1.0);

    let planes = [
        Plane { n: forward, d: -dot(forward, near_pt) },
        Plane { n: neg_fwd, d: -dot(neg_fwd, far_pt) },
        plane_through(p, bot_left, top_left, forward),
        plane_through(p, top_right, bot_right, forward),
        plane_through(p, top_left, top_right, forward),
        plane_through(p, bot_right, bot_left, forward),
    ];

    Frustum {
        planes,
        position: p,
        tan_half_fov_y: tan_y,
        viewport_h: camera.viewport_px[1],
        near_m: camera.near_m,
        far_m: camera.far_m,
    }
}

#[inline]
pub fn frustum_contains_aabb(frustum: &Frustum, aabb: &Aabb) -> bool {
    for plane in &frustum.planes {
        let px = if plane.n[0] >= 0.0 { aabb.max[0] } else { aabb.min[0] };
        let py = if plane.n[1] >= 0.0 { aabb.max[1] } else { aabb.min[1] };
        let pz = if plane.n[2] >= 0.0 { aabb.max[2] } else { aabb.min[2] };
        if plane.n[0] * px + plane.n[1] * py + plane.n[2] * pz + plane.d < 0.0 {
            return false;
        }
    }
    true
}

#[inline]
pub fn frustum_contains_point(frustum: &Frustum, x: f64, y: f64, z: f64) -> bool {
    for plane in &frustum.planes {
        if plane.n[0] * x + plane.n[1] * y + plane.n[2] * z + plane.d < 0.0 {
            return false;
        }
    }
    true
}

#[inline]
pub fn nearest_distance_to_aabb(point: Vec3, aabb: &Aabb) -> f64 {
    let dx = (aabb.min[0] - point[0]).max(0.0).max(point[0] - aabb.max[0]);
    let dy = (aabb.min[1] - point[1]).max(0.0).max(point[1] - aabb.max[1]);
    let dz = (aabb.min[2] - point[2]).max(0.0).max(point[2] - aabb.max[2]);
    (dx * dx + dy * dy + dz * dz).sqrt()
}

pub fn level_for_voxel(desired_voxel_m: f64, ladder: &LodLadder) -> u8 {
    let finest = ladder.num_levels.saturating_sub(1);
    let ratio = desired_voxel_m / ladder.fuse_voxel_m;
    if !(ratio > 0.0) {
        return finest;
    }
    let step = ratio.log2().floor() as i32;
    let level = (finest as i32) - step;
    level.clamp(0, finest as i32) as u8
}

pub fn select_chunk_level(
    aabb: &Aabb,
    frustum: &Frustum,
    ladder: &LodLadder,
    target_px: f64,
) -> Option<u8> {
    if !aabb.is_valid() || !frustum_contains_aabb(frustum, aabb) {
        return None;
    }
    let distance = nearest_distance_to_aabb(frustum.position, aabb);
    if distance > frustum.far_m {
        return None;
    }
    let effective = distance.max(frustum.near_m);
    let viewport_h = frustum.viewport_h.max(1.0);
    let desired_voxel = (target_px * 2.0 * effective * frustum.tan_half_fov_y) / viewport_h;
    Some(level_for_voxel(desired_voxel, ladder))
}
