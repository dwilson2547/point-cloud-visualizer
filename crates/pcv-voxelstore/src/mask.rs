//! Composable voxel masks (`.pcvm`), 3D DDA ray-trace validation (`.pcvr`),
//! floating-outlier cleanup, and binary PLY export for `VoxelStore`.

use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::Path;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};

use anyhow::{bail, Context, Result};
use serde::{Deserialize, Serialize};

use crate::formats::{range_rgb, rotate_vec};
use crate::store::{ChunkKey, FxHashMap, FxHashSet, SessionData};

const MASK_MAGIC: &[u8; 4] = b"PCVM";
const MASK_VERSION: u32 = 1;

const RAY_MAGIC: &[u8; 4] = b"PCVR";
const RAY_VERSION: u32 = 2;

/// Set of masked-out (removed) voxels per chunk. Composable across chained stages:
/// each stage inherits its parent's mask and adds any newly removed voxels.
#[derive(Debug, Clone, Default)]
pub struct VoxelMask {
    pub chunks: FxHashMap<ChunkKey, FxHashSet<u32>>,
}

impl VoxelMask {
    pub fn new() -> Self {
        Self::default()
    }

    #[inline]
    pub fn insert(&mut self, key: ChunkKey, local_key: u32) {
        self.chunks.entry(key).or_default().insert(local_key);
    }

    #[inline]
    pub fn is_masked(&self, key: &ChunkKey, local_key: u32) -> bool {
        self.chunks
            .get(key)
            .map_or(false, |set| set.contains(&local_key))
    }

    pub fn total_masked(&self) -> usize {
        self.chunks.values().map(|s| s.len()).sum()
    }

    pub fn union_with(&mut self, other: &VoxelMask) {
        for (&ck, keys) in &other.chunks {
            let entry = self.chunks.entry(ck).or_default();
            entry.reserve(keys.len());
            for &lk in keys {
                entry.insert(lk);
            }
        }
    }

    pub fn serialize(&self) -> Vec<u8> {
        let total_keys = self.total_masked();
        let mut buf = Vec::with_capacity(12 + self.chunks.len() * 16 + total_keys * 4);
        buf.extend_from_slice(MASK_MAGIC);
        buf.extend_from_slice(&MASK_VERSION.to_le_bytes());
        buf.extend_from_slice(&(self.chunks.len() as u32).to_le_bytes());
        for (ck, keys) in &self.chunks {
            buf.extend_from_slice(&ck.cx.to_le_bytes());
            buf.extend_from_slice(&ck.cy.to_le_bytes());
            buf.extend_from_slice(&ck.cz.to_le_bytes());
            buf.extend_from_slice(&(keys.len() as u32).to_le_bytes());
            for &lk in keys {
                buf.extend_from_slice(&lk.to_le_bytes());
            }
        }
        buf
    }

    pub fn deserialize(data: &[u8]) -> Result<Self> {
        if data.len() < 12 || &data[0..4] != MASK_MAGIC {
            bail!("invalid PCVM mask header");
        }
        let ver = u32::from_le_bytes(data[4..8].try_into().unwrap());
        if ver != MASK_VERSION {
            bail!("unsupported PCVM version {ver}");
        }
        let n_chunks = u32::from_le_bytes(data[8..12].try_into().unwrap()) as usize;
        let mut off = 12usize;
        let mut mask = VoxelMask::new();
        mask.chunks.reserve(n_chunks);
        for _ in 0..n_chunks {
            if off + 16 > data.len() {
                bail!("truncated PCVM chunk header");
            }
            let cx = i32::from_le_bytes(data[off..off + 4].try_into().unwrap());
            let cy = i32::from_le_bytes(data[off + 4..off + 8].try_into().unwrap());
            let cz = i32::from_le_bytes(data[off + 8..off + 12].try_into().unwrap());
            let n_keys = u32::from_le_bytes(data[off + 12..off + 16].try_into().unwrap()) as usize;
            off += 16;
            if off + n_keys * 4 > data.len() {
                bail!("truncated PCVM keys");
            }
            let mut set = FxHashSet::default();
            set.reserve(n_keys);
            for _ in 0..n_keys {
                let lk = u32::from_le_bytes(data[off..off + 4].try_into().unwrap());
                off += 4;
                set.insert(lk);
            }
            mask.chunks.insert(ChunkKey { cx, cy, cz }, set);
        }
        Ok(mask)
    }

    pub fn save_atomic(&self, path: &Path) -> Result<()> {
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)?;
        }
        let tmp = path.with_extension("pcvm.tmp");
        fs::write(&tmp, self.serialize())?;
        fs::rename(&tmp, path)?;
        Ok(())
    }

    pub fn load(path: &Path) -> Result<Self> {
        let data = fs::read(path).with_context(|| format!("reading mask {}", path.display()))?;
        Self::deserialize(&data)
    }
}

/// Cached per-voxel ray pass-through counts (`PCVR` v2). Persisted once per session so
/// repeat ray-clean parameter sweeps are instant (<50 ms) even after NATS retention expires.
#[derive(Debug, Clone, Default)]
pub struct RayCounts {
    pub chunks: FxHashMap<ChunkKey, FxHashMap<u32, u32>>,
    pub spins_traced: u64,
    pub rays_traced: u64,
}

impl RayCounts {
    #[inline]
    pub fn get(&self, key: &ChunkKey, local_key: u32) -> u32 {
        self.chunks
            .get(key)
            .and_then(|m| m.get(&local_key).copied())
            .unwrap_or(0)
    }

    pub fn save_atomic(&self, path: &Path) -> Result<()> {
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)?;
        }
        let total_entries: usize = self.chunks.values().map(|m| m.len()).sum();
        let mut buf = Vec::with_capacity(28 + self.chunks.len() * 16 + total_entries * 8);
        buf.extend_from_slice(RAY_MAGIC);
        buf.extend_from_slice(&RAY_VERSION.to_le_bytes());
        buf.extend_from_slice(&self.spins_traced.to_le_bytes());
        buf.extend_from_slice(&self.rays_traced.to_le_bytes());
        buf.extend_from_slice(&(self.chunks.len() as u32).to_le_bytes());
        for (ck, map) in &self.chunks {
            buf.extend_from_slice(&ck.cx.to_le_bytes());
            buf.extend_from_slice(&ck.cy.to_le_bytes());
            buf.extend_from_slice(&ck.cz.to_le_bytes());
            buf.extend_from_slice(&(map.len() as u32).to_le_bytes());
            for (&lk, &cnt) in map {
                buf.extend_from_slice(&lk.to_le_bytes());
                buf.extend_from_slice(&cnt.to_le_bytes());
            }
        }
        let tmp = path.with_extension("pcvr.tmp");
        fs::write(&tmp, &buf)?;
        fs::rename(&tmp, path)?;
        Ok(())
    }

    pub fn load(path: &Path) -> Result<Self> {
        let data = fs::read(path).with_context(|| format!("reading ray counts {}", path.display()))?;
        if data.len() < 28 || &data[0..4] != RAY_MAGIC {
            bail!("invalid PCVR header");
        }
        let ver = u32::from_le_bytes(data[4..8].try_into().unwrap());
        if ver != RAY_VERSION {
            bail!("unsupported PCVR version {ver}");
        }
        let spins_traced = u64::from_le_bytes(data[8..16].try_into().unwrap());
        let rays_traced = u64::from_le_bytes(data[16..24].try_into().unwrap());
        let n_chunks = u32::from_le_bytes(data[24..28].try_into().unwrap()) as usize;
        let mut off = 28usize;
        let mut chunks = FxHashMap::default();
        chunks.reserve(n_chunks);
        for _ in 0..n_chunks {
            if off + 16 > data.len() {
                bail!("truncated PCVR chunk header");
            }
            let cx = i32::from_le_bytes(data[off..off + 4].try_into().unwrap());
            let cy = i32::from_le_bytes(data[off + 4..off + 8].try_into().unwrap());
            let cz = i32::from_le_bytes(data[off + 8..off + 12].try_into().unwrap());
            let n_ent = u32::from_le_bytes(data[off + 12..off + 16].try_into().unwrap()) as usize;
            off += 16;
            if off + n_ent * 8 > data.len() {
                bail!("truncated PCVR entries");
            }
            let mut map = FxHashMap::default();
            map.reserve(n_ent);
            for _ in 0..n_ent {
                let lk = u32::from_le_bytes(data[off..off + 4].try_into().unwrap());
                let cnt = u32::from_le_bytes(data[off + 4..off + 8].try_into().unwrap());
                off += 8;
                map.insert(lk, cnt);
            }
            chunks.insert(ChunkKey { cx, cy, cz }, map);
        }
        Ok(Self {
            chunks,
            spins_traced,
            rays_traced,
        })
    }
}

struct ChunkSlot {
    /// Dense occupancy bitset of size `vpc^3` (15.6 KB for vpc=50), L1/L2 cache-friendly.
    occ: Vec<u64>,
    /// Only consulted on the <1% of DDA steps that actually pass through an occupied voxel.
    local_to_idx: FxHashMap<u32, u32>,
}

/// Fast, lock-free 3D Amanatides–Woo DDA ray-marcher against a snapshot of occupied session voxels.
///
/// Uses chunk-cached occupancy bitsets (zero divisions and zero hash lookups on empty voxels)
/// and `AtomicU32` pass-through counters so batches of spins trace in parallel across all CPU cores.
pub struct RayTracer {
    slots: FxHashMap<ChunkKey, ChunkSlot>,
    voxel_meta: Vec<(ChunkKey, u32)>,
    pass_counts: Vec<AtomicU32>,
    spins_traced: AtomicU64,
    rays_traced: AtomicU64,
    voxel_m: f64,
    inv_voxel: f64,
    voxels_per_chunk: i32,
}

impl RayTracer {
    pub fn from_session(session: &SessionData, chunk_size_m: f64, voxel_m: f64) -> Self {
        let vpc = (chunk_size_m / voxel_m).round() as i32;
        let vpc_u = vpc as usize;
        let n_bits = vpc_u * vpc_u * vpc_u;
        let n_words = (n_bits + 63) / 64;

        let total_voxels: usize = session.chunks.values().map(|c| c.voxels.len()).sum();
        let mut slots = FxHashMap::default();
        slots.reserve(session.chunks.len());
        let mut voxel_meta = Vec::with_capacity(total_voxels);

        for (&ck, ch) in &session.chunks {
            let mut occ = vec![0u64; n_words];
            let mut local_to_idx = FxHashMap::default();
            local_to_idx.reserve(ch.voxels.len());
            for v in &ch.voxels {
                let (vx, vy, vz) = v.local_xyz();
                let bx = vx as usize;
                let by = vy as usize;
                let bz = vz as usize;
                if bx < vpc_u && by < vpc_u && bz < vpc_u {
                    let bit = bx + by * vpc_u + bz * vpc_u * vpc_u;
                    occ[bit >> 6] |= 1u64 << (bit & 63);
                    let idx = voxel_meta.len() as u32;
                    voxel_meta.push((ck, v.local_key));
                    local_to_idx.insert(v.local_key, idx);
                }
            }
            slots.insert(ck, ChunkSlot { occ, local_to_idx });
        }

        let mut pass_counts = Vec::with_capacity(voxel_meta.len());
        for _ in 0..voxel_meta.len() {
            pass_counts.push(AtomicU32::new(0));
        }

        Self {
            slots,
            voxel_meta,
            pass_counts,
            spins_traced: AtomicU64::new(0),
            rays_traced: AtomicU64::new(0),
            voxel_m,
            inv_voxel: 1.0 / voxel_m,
            voxels_per_chunk: vpc,
        }
    }

    /// Trace all rays from a single `PlacedCloud` (`pose_t`, `pose_q`, local `points_xyzi_f32le`).
    /// Thread-safe (`&self`): callers may trace different spins concurrently across threads.
    pub fn trace_spin(
        &self,
        pose_t: [f64; 3],
        pose_q: [f64; 4],
        points_xyzi_f32le: &[u8],
        stride: usize,
    ) {
        let step = stride.max(1);
        let ox = pose_t[0];
        let oy = pose_t[1];
        let oz = pose_t[2];
        let gx0 = (ox * self.inv_voxel).floor() as i32;
        let gy0 = (oy * self.inv_voxel).floor() as i32;
        let gz0 = (oz * self.inv_voxel).floor() as i32;

        let vpc = self.voxels_per_chunk;
        let vpc_u = vpc as usize;
        let vpc2_u = vpc_u * vpc_u;

        let cx0 = gx0.div_euclid(vpc);
        let cy0 = gy0.div_euclid(vpc);
        let cz0 = gz0.div_euclid(vpc);
        let vx0 = gx0.rem_euclid(vpc);
        let vy0 = gy0.rem_euclid(vpc);
        let vz0 = gz0.rem_euclid(vpc);
        let start_slot = self.slots.get(&ChunkKey {
            cx: cx0,
            cy: cy0,
            cz: cz0,
        });

        let mut seen_targets: FxHashSet<(i32, i32, i32)> = FxHashSet::default();
        let mut local_rays = 0u64;

        for (idx, pt) in points_xyzi_f32le.chunks_exact(16).enumerate() {
            if idx % step != 0 {
                continue;
            }
            let lx = f32::from_le_bytes(pt[0..4].try_into().unwrap()) as f64;
            let ly = f32::from_le_bytes(pt[4..8].try_into().unwrap()) as f64;
            let lz = f32::from_le_bytes(pt[8..12].try_into().unwrap()) as f64;
            if !lx.is_finite() || !ly.is_finite() || !lz.is_finite() {
                continue;
            }
            let rot = rotate_vec(pose_q, [lx, ly, lz]);
            let wx = rot[0] + ox;
            let wy = rot[1] + oy;
            let wz = rot[2] + oz;

            let gx1 = (wx * self.inv_voxel).floor() as i32;
            let gy1 = (wy * self.inv_voxel).floor() as i32;
            let gz1 = (wz * self.inv_voxel).floor() as i32;
            if (gx1 == gx0 && gy1 == gy0 && gz1 == gz0) || !seen_targets.insert((gx1, gy1, gz1)) {
                continue;
            }

            local_rays += 1;

            let dx = wx - ox;
            let dy = wy - oy;
            let dz = wz - oz;

            let step_x = if dx > 0.0 { 1 } else if dx < 0.0 { -1 } else { 0 };
            let step_y = if dy > 0.0 { 1 } else if dy < 0.0 { -1 } else { 0 };
            let step_z = if dz > 0.0 { 1 } else if dz < 0.0 { -1 } else { 0 };

            let t_delta_x = if step_x != 0 { (self.voxel_m / dx).abs() } else { f64::INFINITY };
            let t_delta_y = if step_y != 0 { (self.voxel_m / dy).abs() } else { f64::INFINITY };
            let t_delta_z = if step_z != 0 { (self.voxel_m / dz).abs() } else { f64::INFINITY };

            let mut t_max_x = if step_x > 0 {
                (((gx0 + 1) as f64) * self.voxel_m - ox) / dx
            } else if step_x < 0 {
                ((gx0 as f64) * self.voxel_m - ox) / dx
            } else {
                f64::INFINITY
            };
            let mut t_max_y = if step_y > 0 {
                (((gy0 + 1) as f64) * self.voxel_m - oy) / dy
            } else if step_y < 0 {
                ((gy0 as f64) * self.voxel_m - oy) / dy
            } else {
                f64::INFINITY
            };
            let mut t_max_z = if step_z > 0 {
                (((gz0 + 1) as f64) * self.voxel_m - oz) / dz
            } else if step_z < 0 {
                ((gz0 as f64) * self.voxel_m - oz) / dz
            } else {
                f64::INFINITY
            };

            let mut gx = gx0;
            let mut gy = gy0;
            let mut gz = gz0;
            let mut cx = cx0;
            let mut cy = cy0;
            let mut cz = cz0;
            let mut vx = vx0;
            let mut vy = vy0;
            let mut vz = vz0;
            let mut cur_slot = start_slot;

            let max_steps = ((gx1 - gx0).abs() + (gy1 - gy0).abs() + (gz1 - gz0).abs()).min(1500);
            for _ in 0..max_steps {
                let mut chunk_changed = false;
                if t_max_x < t_max_y {
                    if t_max_x < t_max_z {
                        gx += step_x;
                        vx += step_x;
                        if vx >= vpc {
                            vx = 0;
                            cx += 1;
                            chunk_changed = true;
                        } else if vx < 0 {
                            vx = vpc - 1;
                            cx -= 1;
                            chunk_changed = true;
                        }
                        t_max_x += t_delta_x;
                    } else {
                        gz += step_z;
                        vz += step_z;
                        if vz >= vpc {
                            vz = 0;
                            cz += 1;
                            chunk_changed = true;
                        } else if vz < 0 {
                            vz = vpc - 1;
                            cz -= 1;
                            chunk_changed = true;
                        }
                        t_max_z += t_delta_z;
                    }
                } else if t_max_y < t_max_z {
                    gy += step_y;
                    vy += step_y;
                    if vy >= vpc {
                        vy = 0;
                        cy += 1;
                        chunk_changed = true;
                    } else if vy < 0 {
                        vy = vpc - 1;
                        cy -= 1;
                        chunk_changed = true;
                    }
                    t_max_y += t_delta_y;
                } else {
                    gz += step_z;
                    vz += step_z;
                    if vz >= vpc {
                        vz = 0;
                        cz += 1;
                        chunk_changed = true;
                    } else if vz < 0 {
                        vz = vpc - 1;
                        cz -= 1;
                        chunk_changed = true;
                    }
                    t_max_z += t_delta_z;
                }

                // Stop 1 voxel short of the hit surface so surfaces never self-occlude.
                if (gx - gx1).abs() <= 1 && (gy - gy1).abs() <= 1 && (gz - gz1).abs() <= 1 {
                    break;
                }

                if chunk_changed {
                    cur_slot = self.slots.get(&ChunkKey { cx, cy, cz });
                }

                if let Some(slot) = cur_slot {
                    let bit = (vx as usize) + (vy as usize) * vpc_u + (vz as usize) * vpc2_u;
                    if (slot.occ[bit >> 6] >> (bit & 63)) & 1 != 0 {
                        let lk = (vx as u32) | ((vy as u32) << 8) | ((vz as u32) << 16);
                        if let Some(&idx) = slot.local_to_idx.get(&lk) {
                            self.pass_counts[idx as usize].fetch_add(1, Ordering::Relaxed);
                        }
                    }
                }
            }
        }
        self.rays_traced.fetch_add(local_rays, Ordering::Relaxed);
        self.spins_traced.fetch_add(1, Ordering::Relaxed);
    }

    pub fn finish(self) -> RayCounts {
        let mut chunks: FxHashMap<ChunkKey, FxHashMap<u32, u32>> = FxHashMap::default();
        for (i, count_atom) in self.pass_counts.into_iter().enumerate() {
            let cnt = count_atom.into_inner();
            if cnt > 0 {
                let (ck, lk) = self.voxel_meta[i];
                chunks.entry(ck).or_default().insert(lk, cnt);
            }
        }
        RayCounts {
            chunks,
            spins_traced: self.spins_traced.into_inner(),
            rays_traced: self.rays_traced.into_inner(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RayCleanSummary {
    pub total_voxels: usize,
    pub kept_voxels: usize,
    pub removed_min_hits: usize,
    pub removed_shot_through: usize,
    pub removed_parent: usize,
    pub removed_pct: f64,
    pub spins_traced: u64,
    pub rays_traced: u64,
}

/// Apply `(min_hits, max_pass_ratio)` thresholds to cached `RayCounts`, inheriting `parent_mask`.
pub fn apply_ray_threshold(
    session: &SessionData,
    ray_counts: &RayCounts,
    parent_mask: Option<&VoxelMask>,
    min_hits: u32,
    max_pass_ratio: f64,
) -> (VoxelMask, RayCleanSummary) {
    let mut mask = VoxelMask::new();
    let mut total = 0usize;
    let mut kept = 0usize;
    let mut rem_hits = 0usize;
    let mut rem_shot = 0usize;
    let mut rem_parent = 0usize;

    for (&ck, ch) in &session.chunks {
        let parent_set = parent_mask.and_then(|m| m.chunks.get(&ck));
        let ray_map = ray_counts.chunks.get(&ck);
        for v in &ch.voxels {
            total += 1;
            if parent_set.map_or(false, |s| s.contains(&v.local_key)) {
                mask.insert(ck, v.local_key);
                rem_parent += 1;
                continue;
            }
            if v.n < min_hits {
                mask.insert(ck, v.local_key);
                rem_hits += 1;
                continue;
            }
            let passes = ray_map
                .and_then(|m| m.get(&v.local_key).copied())
                .unwrap_or(0);
            if (passes as f64) > (v.n as f64) * max_pass_ratio {
                mask.insert(ck, v.local_key);
                rem_shot += 1;
                continue;
            }
            kept += 1;
        }
    }

    let removed_total = total.saturating_sub(kept);
    let removed_pct = if total > 0 {
        ((removed_total as f64 / total as f64) * 1000.0).round() / 10.0
    } else {
        0.0
    };

    (
        mask,
        RayCleanSummary {
            total_voxels: total,
            kept_voxels: kept,
            removed_min_hits: rem_hits,
            removed_shot_through: rem_shot,
            removed_parent: rem_parent,
            removed_pct,
            spins_traced: ray_counts.spins_traced,
            rays_traced: ray_counts.rays_traced,
        },
    )
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FloaterCleanSummary {
    pub total_voxels: usize,
    pub kept_voxels: usize,
    pub removed_floaters: usize,
    pub removed_parent: usize,
    pub removed_pct: f64,
}

/// Remove isolated floating voxels that have fewer than `min_neighbors` surviving voxels
/// within `[-radius_voxels..=radius_voxels]^3` (respecting `parent_mask`).
pub fn apply_floater_cleanup(
    session: &SessionData,
    chunk_size_m: f64,
    voxel_m: f64,
    parent_mask: Option<&VoxelMask>,
    radius_voxels: i32,
    min_neighbors: usize,
) -> (VoxelMask, FloaterCleanSummary) {
    let vpc = (chunk_size_m / voxel_m).round() as i32;
    let r = radius_voxels.clamp(1, 5);

    let mut mask = VoxelMask::new();
    let mut alive: FxHashSet<(i32, i32, i32)> = FxHashSet::default();
    let mut total = 0usize;
    let mut rem_parent = 0usize;

    for (&ck, ch) in &session.chunks {
        let parent_set = parent_mask.and_then(|m| m.chunks.get(&ck));
        for v in &ch.voxels {
            total += 1;
            if parent_set.map_or(false, |s| s.contains(&v.local_key)) {
                mask.insert(ck, v.local_key);
                rem_parent += 1;
                continue;
            }
            let (vx, vy, vz) = v.local_xyz();
            alive.insert((ck.cx * vpc + vx as i32, ck.cy * vpc + vy as i32, ck.cz * vpc + vz as i32));
        }
    }

    let mut kept = 0usize;
    let mut rem_floaters = 0usize;

    for (&ck, ch) in &session.chunks {
        let parent_set = parent_mask.and_then(|m| m.chunks.get(&ck));
        for v in &ch.voxels {
            if parent_set.map_or(false, |s| s.contains(&v.local_key)) {
                continue;
            }
            let (vx, vy, vz) = v.local_xyz();
            let gx = ck.cx * vpc + vx as i32;
            let gy = ck.cy * vpc + vy as i32;
            let gz = ck.cz * vpc + vz as i32;

            let mut neighbors = 0usize;
            'search: for dx in -r..=r {
                for dy in -r..=r {
                    for dz in -r..=r {
                        if dx == 0 && dy == 0 && dz == 0 {
                            continue;
                        }
                        if alive.contains(&(gx + dx, gy + dy, gz + dz)) {
                            neighbors += 1;
                            if neighbors >= min_neighbors {
                                break 'search;
                            }
                        }
                    }
                }
            }

            if neighbors < min_neighbors {
                mask.insert(ck, v.local_key);
                rem_floaters += 1;
            } else {
                kept += 1;
            }
        }
    }

    let removed_total = total.saturating_sub(kept);
    let removed_pct = if total > 0 {
        ((removed_total as f64 / total as f64) * 1000.0).round() / 10.0
    } else {
        0.0
    };

    (
        mask,
        FloaterCleanSummary {
            total_voxels: total,
            kept_voxels: kept,
            removed_floaters: rem_floaters,
            removed_parent: rem_parent,
            removed_pct,
        },
    )
}

/// Per-voxel clean vs occluded ray observation counts produced by `OcclusionTracer`.
#[derive(Debug, Clone, Default)]
pub struct OcclusionCounts {
    /// `(clean_obs, occluded_obs)` per `(ChunkKey, local_key)`.
    pub chunks: FxHashMap<ChunkKey, FxHashMap<u32, (u32, u32)>>,
    pub spins_traced: u64,
    pub rays_traced: u64,
    pub barrier_voxels: usize,
}

struct OcclusionSlot {
    /// Dense occupancy bitset of high-confidence solid barrier voxels (`n >= barrier_min_hits`).
    barrier_occ: Vec<u64>,
    /// Maps every surviving target voxel's `local_key` to its flat index in `clean_obs` / `occluded_obs`.
    local_to_idx: FxHashMap<u32, u32>,
}

/// Two-pass, order-independent 3D DDA ray-occlusion tracer.
///
/// Built from the complete finished `SessionData` (minus `parent_mask`), so surfaces scanned
/// late in the walk (e.g., the kitchen wall & ceiling) still invalidate mirror/TV reflections
/// emitted at spin 0 from the living room.
pub struct OcclusionTracer {
    slots: FxHashMap<ChunkKey, OcclusionSlot>,
    voxel_meta: Vec<(ChunkKey, u32)>,
    clean_obs: Vec<AtomicU32>,
    occluded_obs: Vec<AtomicU32>,
    spins_traced: AtomicU64,
    rays_traced: AtomicU64,
    barrier_voxels: usize,
    voxel_m: f64,
    inv_voxel: f64,
    voxels_per_chunk: i32,
    clearance_m: f64,
    origin_skip_m: f64,
}

impl OcclusionTracer {
    pub fn from_session(
        session: &SessionData,
        parent_mask: Option<&VoxelMask>,
        chunk_size_m: f64,
        voxel_m: f64,
        barrier_min_hits: u32,
        clearance_m: f64,
        origin_skip_m: f64,
    ) -> Self {
        let vpc = (chunk_size_m / voxel_m).round() as i32;
        let vpc_u = vpc as usize;
        let n_bits = vpc_u * vpc_u * vpc_u;
        let n_words = (n_bits + 63) / 64;

        let total_voxels: usize = session.chunks.values().map(|c| c.voxels.len()).sum();
        let mut slots = FxHashMap::default();
        slots.reserve(session.chunks.len());
        let mut voxel_meta = Vec::with_capacity(total_voxels);
        let mut barrier_voxels = 0usize;

        for (&ck, ch) in &session.chunks {
            let parent_set = parent_mask.and_then(|m| m.chunks.get(&ck));
            let mut barrier_occ = vec![0u64; n_words];
            let mut local_to_idx = FxHashMap::default();
            local_to_idx.reserve(ch.voxels.len());
            for v in &ch.voxels {
                if parent_set.map_or(false, |s| s.contains(&v.local_key)) {
                    continue;
                }
                let (vx, vy, vz) = v.local_xyz();
                let bx = vx as usize;
                let by = vy as usize;
                let bz = vz as usize;
                if bx < vpc_u && by < vpc_u && bz < vpc_u {
                    let idx = voxel_meta.len() as u32;
                    voxel_meta.push((ck, v.local_key));
                    local_to_idx.insert(v.local_key, idx);
                    if v.n >= barrier_min_hits {
                        let bit = bx + by * vpc_u + bz * vpc_u * vpc_u;
                        barrier_occ[bit >> 6] |= 1u64 << (bit & 63);
                        barrier_voxels += 1;
                    }
                }
            }
            if !local_to_idx.is_empty() {
                slots.insert(
                    ck,
                    OcclusionSlot {
                        barrier_occ,
                        local_to_idx,
                    },
                );
            }
        }

        let mut clean_obs = Vec::with_capacity(voxel_meta.len());
        let mut occluded_obs = Vec::with_capacity(voxel_meta.len());
        for _ in 0..voxel_meta.len() {
            clean_obs.push(AtomicU32::new(0));
            occluded_obs.push(AtomicU32::new(0));
        }

        Self {
            slots,
            voxel_meta,
            clean_obs,
            occluded_obs,
            spins_traced: AtomicU64::new(0),
            rays_traced: AtomicU64::new(0),
            barrier_voxels,
            voxel_m,
            inv_voxel: 1.0 / voxel_m,
            voxels_per_chunk: vpc,
            clearance_m: clearance_m.max(voxel_m),
            origin_skip_m: origin_skip_m.max(0.0),
        }
    }

    /// Trace rays from a single `PlacedCloud`, recording whether each observed target voxel
    /// had an unobstructed line of sight or had to penetrate a solid barrier voxel.
    pub fn trace_spin(
        &self,
        pose_t: [f64; 3],
        pose_q: [f64; 4],
        points_xyzi_f32le: &[u8],
        stride: usize,
    ) {
        let step = stride.max(1);
        let ox = pose_t[0];
        let oy = pose_t[1];
        let oz = pose_t[2];
        let gx0 = (ox * self.inv_voxel).floor() as i32;
        let gy0 = (oy * self.inv_voxel).floor() as i32;
        let gz0 = (oz * self.inv_voxel).floor() as i32;

        let vpc = self.voxels_per_chunk;
        let vpc_u = vpc as usize;
        let vpc2_u = vpc_u * vpc_u;

        let cx0 = gx0.div_euclid(vpc);
        let cy0 = gy0.div_euclid(vpc);
        let cz0 = gz0.div_euclid(vpc);
        let vx0 = gx0.rem_euclid(vpc);
        let vy0 = gy0.rem_euclid(vpc);
        let vz0 = gz0.rem_euclid(vpc);
        let start_slot = self.slots.get(&ChunkKey {
            cx: cx0,
            cy: cy0,
            cz: cz0,
        });

        let mut seen_targets: FxHashSet<(i32, i32, i32)> = FxHashSet::default();
        let mut local_rays = 0u64;

        for (idx, pt) in points_xyzi_f32le.chunks_exact(16).enumerate() {
            if idx % step != 0 {
                continue;
            }
            let lx = f32::from_le_bytes(pt[0..4].try_into().unwrap()) as f64;
            let ly = f32::from_le_bytes(pt[4..8].try_into().unwrap()) as f64;
            let lz = f32::from_le_bytes(pt[8..12].try_into().unwrap()) as f64;
            if !lx.is_finite() || !ly.is_finite() || !lz.is_finite() {
                continue;
            }
            let rot = rotate_vec(pose_q, [lx, ly, lz]);
            let wx = rot[0] + ox;
            let wy = rot[1] + oy;
            let wz = rot[2] + oz;

            let gx1 = (wx * self.inv_voxel).floor() as i32;
            let gy1 = (wy * self.inv_voxel).floor() as i32;
            let gz1 = (wz * self.inv_voxel).floor() as i32;
            if (gx1 == gx0 && gy1 == gy0 && gz1 == gz0) || !seen_targets.insert((gx1, gy1, gz1)) {
                continue;
            }

            // Look up target voxel index; skip if already masked out by parent.
            let tcx = gx1.div_euclid(vpc);
            let tcy = gy1.div_euclid(vpc);
            let tcz = gz1.div_euclid(vpc);
            let tvx = gx1.rem_euclid(vpc) as u32;
            let tvy = gy1.rem_euclid(vpc) as u32;
            let tvz = gz1.rem_euclid(vpc) as u32;
            let tlk = tvx | (tvy << 8) | (tvz << 16);
            let Some(target_idx) = self
                .slots
                .get(&ChunkKey {
                    cx: tcx,
                    cy: tcy,
                    cz: tcz,
                })
                .and_then(|s| s.local_to_idx.get(&tlk).copied())
            else {
                continue;
            };

            local_rays += 1;

            let dx = wx - ox;
            let dy = wy - oy;
            let dz = wz - oz;
            let dist = (dx * dx + dy * dy + dz * dz).sqrt();
            if dist <= self.origin_skip_m + self.clearance_m {
                self.clean_obs[target_idx as usize].fetch_add(1, Ordering::Relaxed);
                continue;
            }

            let t_start = self.origin_skip_m / dist;
            let t_end = 1.0 - self.clearance_m / dist;

            let step_x = if dx > 0.0 { 1 } else if dx < 0.0 { -1 } else { 0 };
            let step_y = if dy > 0.0 { 1 } else if dy < 0.0 { -1 } else { 0 };
            let step_z = if dz > 0.0 { 1 } else if dz < 0.0 { -1 } else { 0 };

            let t_delta_x = if step_x != 0 { (self.voxel_m / dx).abs() } else { f64::INFINITY };
            let t_delta_y = if step_y != 0 { (self.voxel_m / dy).abs() } else { f64::INFINITY };
            let t_delta_z = if step_z != 0 { (self.voxel_m / dz).abs() } else { f64::INFINITY };

            let mut t_max_x = if step_x > 0 {
                (((gx0 + 1) as f64) * self.voxel_m - ox) / dx
            } else if step_x < 0 {
                ((gx0 as f64) * self.voxel_m - ox) / dx
            } else {
                f64::INFINITY
            };
            let mut t_max_y = if step_y > 0 {
                (((gy0 + 1) as f64) * self.voxel_m - oy) / dy
            } else if step_y < 0 {
                ((gy0 as f64) * self.voxel_m - oy) / dy
            } else {
                f64::INFINITY
            };
            let mut t_max_z = if step_z > 0 {
                (((gz0 + 1) as f64) * self.voxel_m - oz) / dz
            } else if step_z < 0 {
                ((gz0 as f64) * self.voxel_m - oz) / dz
            } else {
                f64::INFINITY
            };

            let mut cx = cx0;
            let mut cy = cy0;
            let mut cz = cz0;
            let mut vx = vx0;
            let mut vy = vy0;
            let mut vz = vz0;
            let mut cur_slot = start_slot;
            let mut occluded = false;

            let max_steps = ((gx1 - gx0).abs() + (gy1 - gy0).abs() + (gz1 - gz0).abs()).min(1500);
            for _ in 0..max_steps {
                let mut chunk_changed = false;
                let t_enter;
                if t_max_x < t_max_y {
                    if t_max_x < t_max_z {
                        t_enter = t_max_x;
                        vx += step_x;
                        if vx >= vpc {
                            vx = 0;
                            cx += 1;
                            chunk_changed = true;
                        } else if vx < 0 {
                            vx = vpc - 1;
                            cx -= 1;
                            chunk_changed = true;
                        }
                        t_max_x += t_delta_x;
                    } else {
                        t_enter = t_max_z;
                        vz += step_z;
                        if vz >= vpc {
                            vz = 0;
                            cz += 1;
                            chunk_changed = true;
                        } else if vz < 0 {
                            vz = vpc - 1;
                            cz -= 1;
                            chunk_changed = true;
                        }
                        t_max_z += t_delta_z;
                    }
                } else if t_max_y < t_max_z {
                    t_enter = t_max_y;
                    vy += step_y;
                    if vy >= vpc {
                        vy = 0;
                        cy += 1;
                        chunk_changed = true;
                    } else if vy < 0 {
                        vy = vpc - 1;
                        cy -= 1;
                        chunk_changed = true;
                    }
                    t_max_y += t_delta_y;
                } else {
                    t_enter = t_max_z;
                    vz += step_z;
                    if vz >= vpc {
                        vz = 0;
                        cz += 1;
                        chunk_changed = true;
                    } else if vz < 0 {
                        vz = vpc - 1;
                        cz -= 1;
                        chunk_changed = true;
                    }
                    t_max_z += t_delta_z;
                }

                if t_enter >= t_end {
                    break;
                }

                if chunk_changed {
                    cur_slot = self.slots.get(&ChunkKey { cx, cy, cz });
                }

                if t_enter > t_start {
                    if let Some(slot) = cur_slot {
                        let bit = (vx as usize) + (vy as usize) * vpc_u + (vz as usize) * vpc2_u;
                        if (slot.barrier_occ[bit >> 6] >> (bit & 63)) & 1 != 0 {
                            occluded = true;
                            break;
                        }
                    }
                }
            }

            if occluded {
                self.occluded_obs[target_idx as usize].fetch_add(1, Ordering::Relaxed);
            } else {
                self.clean_obs[target_idx as usize].fetch_add(1, Ordering::Relaxed);
            }
        }
        self.rays_traced.fetch_add(local_rays, Ordering::Relaxed);
        self.spins_traced.fetch_add(1, Ordering::Relaxed);
    }

    pub fn finish(self) -> OcclusionCounts {
        let mut chunks: FxHashMap<ChunkKey, FxHashMap<u32, (u32, u32)>> = FxHashMap::default();
        for (i, (c_atom, o_atom)) in self
            .clean_obs
            .into_iter()
            .zip(self.occluded_obs.into_iter())
            .enumerate()
        {
            let c = c_atom.into_inner();
            let o = o_atom.into_inner();
            if c > 0 || o > 0 {
                let (ck, lk) = self.voxel_meta[i];
                chunks.entry(ck).or_default().insert(lk, (c, o));
            }
        }
        OcclusionCounts {
            chunks,
            spins_traced: self.spins_traced.into_inner(),
            rays_traced: self.rays_traced.into_inner(),
            barrier_voxels: self.barrier_voxels,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OcclusionCleanSummary {
    pub total_voxels: usize,
    pub kept_voxels: usize,
    pub removed_occluded: usize,
    pub removed_parent: usize,
    pub removed_pct: f64,
    pub barrier_voxels: usize,
    pub spins_traced: u64,
    pub rays_traced: u64,
}

/// Mask out surviving voxels whose observing rays predominantly penetrated solid barriers
/// (`occluded / (clean + occluded) >= min_occluded_ratio`), inheriting `parent_mask`.
pub fn apply_occlusion_threshold(
    session: &SessionData,
    counts: &OcclusionCounts,
    parent_mask: Option<&VoxelMask>,
    min_occluded_ratio: f64,
) -> (VoxelMask, OcclusionCleanSummary) {
    let mut mask = VoxelMask::new();
    let mut total = 0usize;
    let mut kept = 0usize;
    let mut rem_occluded = 0usize;
    let mut rem_parent = 0usize;

    for (&ck, ch) in &session.chunks {
        let parent_set = parent_mask.and_then(|m| m.chunks.get(&ck));
        let occ_map = counts.chunks.get(&ck);
        for v in &ch.voxels {
            total += 1;
            if parent_set.map_or(false, |s| s.contains(&v.local_key)) {
                mask.insert(ck, v.local_key);
                rem_parent += 1;
                continue;
            }
            if let Some(&(clean, occluded)) = occ_map.and_then(|m| m.get(&v.local_key)) {
                let tot = clean + occluded;
                if tot > 0 && (occluded as f64 / tot as f64) >= min_occluded_ratio {
                    mask.insert(ck, v.local_key);
                    rem_occluded += 1;
                    continue;
                }
            }
            kept += 1;
        }
    }

    let removed_total = total.saturating_sub(kept);
    let removed_pct = if total > 0 {
        ((removed_total as f64 / total as f64) * 1000.0).round() / 10.0
    } else {
        0.0
    };

    (
        mask,
        OcclusionCleanSummary {
            total_voxels: total,
            kept_voxels: kept,
            removed_occluded: rem_occluded,
            removed_parent: rem_parent,
            removed_pct,
            barrier_voxels: counts.barrier_voxels,
            spins_traced: counts.spins_traced,
            rays_traced: counts.rays_traced,
        },
    )
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ExportPlySummary {
    pub file: String,
    pub vertices: usize,
    pub bytes: u64,
}

/// Write a binary little-endian `.ply` with `(x, y, z, r, g, b)` for all surviving voxels.
pub fn export_ply(
    session: &SessionData,
    active_mask: Option<&VoxelMask>,
    out_path: &Path,
    file_name: String,
) -> Result<ExportPlySummary> {
    if let Some(parent) = out_path.parent() {
        fs::create_dir_all(parent)?;
    }

    let mut vertices = 0usize;
    for (&ck, ch) in &session.chunks {
        let mset = active_mask.and_then(|m| m.chunks.get(&ck));
        for v in &ch.voxels {
            if !mset.map_or(false, |s| s.contains(&v.local_key)) {
                vertices += 1;
            }
        }
    }

    let tmp = out_path.with_extension("ply.tmp");
    {
        let file = File::create(&tmp)?;
        let mut w = BufWriter::new(file);
        write!(
            w,
            "ply\nformat binary_little_endian 1.0\nelement vertex {vertices}\n\
             property float x\nproperty float y\nproperty float z\n\
             property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n"
        )?;
        for (&ck, ch) in &session.chunks {
            let mset = active_mask.and_then(|m| m.chunks.get(&ck));
            for v in &ch.voxels {
                if mset.map_or(false, |s| s.contains(&v.local_key)) {
                    continue;
                }
                let (x, y, z, inten) = v.mean();
                let (r, g, b) = range_rgb(inten);
                w.write_all(&(x as f32).to_le_bytes())?;
                w.write_all(&(y as f32).to_le_bytes())?;
                w.write_all(&(z as f32).to_le_bytes())?;
                w.write_all(&[r, g, b])?;
            }
        }
        w.flush()?;
    }
    fs::rename(&tmp, out_path)?;
    let bytes = fs::metadata(out_path)?.len();
    Ok(ExportPlySummary {
        file: file_name,
        vertices,
        bytes,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        ObservationFilter, ServeFormat, VoxelStore, DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M,
        DEFAULT_NUM_LEVELS,
    };

    fn pack_pts(pts: &[[f32; 4]]) -> Vec<u8> {
        let mut out = Vec::with_capacity(pts.len() * 16);
        for p in pts {
            for f in p {
                out.extend_from_slice(&f.to_le_bytes());
            }
        }
        out
    }

    #[test]
    fn ray_clean_and_chained_floater_cleanup() {
        let mut store =
            VoxelStore::new(DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS);
        let id_q = [0.0, 0.0, 0.0, 1.0];

        // Spin 1: transient object at (1.02, 0.02, 0.02) + 5x5 background wall patch at x=3.02 + isolated floater at (0.02, 5.02, 0.02).
        let mut wall_pts = Vec::new();
        for iy in -2..=2 {
            for iz in -2..=2 {
                wall_pts.push([3.02, (iy as f32 + 0.5) * 0.04, (iz as f32 + 0.5) * 0.04, 150.0]);
            }
        }
        let mut spin1 = wall_pts.clone();
        spin1.push([1.02, 0.02, 0.02, 180.0]); // transient person on ray from origin to (3.02, 0.02, 0.02)
        spin1.push([0.02, 5.02, 0.02, 180.0]); // isolated floater (hits >= 2 so it survives ray-clean)

        let bytes1 = pack_pts(&spin1);
        store.fuse_placed_cloud("s1", "live", 1, 1_000_000, [0.0, 0.0, 0.0], id_q, &bytes1);
        // Hit the wall and floater again, and shoot 5 rays straight through (1.02, 0.02, 0.02) to (3.02, 0.02, 0.02)!
        let mut spin2 = wall_pts.clone();
        spin2.push([0.02, 5.02, 0.02, 180.0]);
        let bytes2 = pack_pts(&spin2);
        for seq in 2..=6 {
            store.fuse_placed_cloud("s1", "live", seq, 1_000_000 + seq * 100_000, [0.0, 0.0, 0.0], id_q, &bytes2);
        }

        let sess = store.get_map("s1", "live").unwrap();
        let tracer = RayTracer::from_session(sess, DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M);
        tracer.trace_spin([0.0, 0.0, 0.0], id_q, &bytes1, 1);
        for _ in 2..=6 {
            tracer.trace_spin([0.0, 0.0, 0.0], id_q, &bytes2, 1);
        }
        let counts = tracer.finish();

        // Stage 1: ray-trace clean removes the transient at (1.0, 0.0, 0.0) (1 hit, 5 pass-throughs)
        // while keeping the 25 wall voxels and the 2-hit isolated floater at (0.0, 5.0, 0.0).
        let (ray_mask, ray_sum) = apply_ray_threshold(sess, &counts, None, 1, 1.0);
        assert_eq!(
            ray_sum.removed_shot_through, 1,
            "transient voxel must be ray-cleaned"
        );
        assert_eq!(ray_sum.kept_voxels, 26, "25 wall + 1 floater should survive ray-clean");

        // Stage 2: chain floater cleanup on top of ray_mask -> removes the isolated floater, keeps the 25 wall voxels!
        let (chain_mask, floater_sum) = apply_floater_cleanup(
            sess,
            DEFAULT_CHUNK_SIZE_M,
            DEFAULT_FUSE_VOXEL_M,
            Some(&ray_mask),
            2,
            3,
        );
        assert_eq!(floater_sum.removed_parent, 1);
        assert_eq!(floater_sum.removed_floaters, 1);
        assert_eq!(floater_sum.kept_voxels, 25);

        // Verify .pcvm round-trip + serve-time derive_chunk masking.
        let tmp = std::env::temp_dir().join("pcv_test_chain_mask.pcvm");
        chain_mask.save_atomic(&tmp).unwrap();
        let loaded = VoxelMask::load(&tmp).unwrap();
        let _ = std::fs::remove_file(&tmp);
        assert_eq!(loaded.total_masked(), 2);

        let sess_mut = store.get_map_mut("s1", "live").unwrap();
        sess_mut.masks.insert("run_chain".into(), loaded);
        sess_mut.default_mask_id = Some("run_chain".into());

        // Chunk (0, 0, 0) contains the transient voxel (1.0, 0.0, 0.0): raw has 1 pt, masked has 0.
        let key_transient = ChunkKey { cx: 0, cy: 0, cz: 0 };
        let raw_chunk = store
            .derive_chunk("s1", "live", key_transient, 3, &ObservationFilter::default(), None, ServeFormat::Q8ChunkV2)
            .unwrap();
        assert_eq!(raw_chunk.point_count, 1);

        let masked_chunk = store
            .derive_chunk(
                "s1",
                "live",
                key_transient,
                3,
                &ObservationFilter {
                    min_hits: 1,
                    min_ratio: 0.0,
                    ray_clean: true,
                    mask_id: Some("run_chain".into()),
                },
                None,
                ServeFormat::Q8ChunkV2,
            )
            .unwrap();
        assert_eq!(masked_chunk.point_count, 0);
    }

    #[test]
    fn occlusion_clean_removes_early_reflection_blocked_by_later_wall() {
        let mut store =
            VoxelStore::new(DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS);
        let id_q = [0.0, 0.0, 0.0, 1.0];

        // Spin 0 (living room, origin=(0,0,0) — scanned FIRST):
        // Reflects off a TV cutout and creates a stationary ghost voxel at (5.02, 0.02, 0.02).
        let ghost_spin = pack_pts(&[[5.02, 0.02, 0.02, 120.0]]);
        for seq in 0..3 {
            store.fuse_placed_cloud("s1", "live", seq, 1_000_000 + seq * 100_000, [0.0, 0.0, 0.0], id_q, &ghost_spin);
        }

        // Spins 3..5 (kitchen, origin=(3.5, 0, 0) — scanned LATER):
        // Scans the solid kitchen wall at x=2.52 (3 hits >= barrier_min_hits) AND a real kitchen
        // point at (4.52, 0.02, 0.02) with unobstructed line of sight from inside the kitchen.
        let kitchen_spin = pack_pts(&[[-0.98, 0.02, 0.02, 160.0], [1.02, 0.02, 0.02, 160.0]]);
        for seq in 3..6 {
            store.fuse_placed_cloud("s1", "live", seq, 2_000_000 + seq * 100_000, [3.5, 0.0, 0.0], id_q, &kitchen_spin);
        }

        let sess = store.get_map("s1", "live").unwrap();
        let tracer = OcclusionTracer::from_session(
            sess,
            None,
            DEFAULT_CHUNK_SIZE_M,
            DEFAULT_FUSE_VOXEL_M,
            3,
            0.28,
            0.40,
        );
        // Replay all spins (living room FIRST, kitchen LATER) against the complete barrier grid.
        for _ in 0..3 {
            tracer.trace_spin([0.0, 0.0, 0.0], id_q, &ghost_spin, 1);
        }
        for _ in 0..3 {
            tracer.trace_spin([3.5, 0.0, 0.0], id_q, &kitchen_spin, 1);
        }
        let counts = tracer.finish();
        let (_mask, summary) = apply_occlusion_threshold(sess, &counts, None, 0.80);

        assert_eq!(summary.total_voxels, 3);
        assert_eq!(summary.removed_occluded, 1, "early TV reflection blocked by later kitchen wall must be removed");
        assert_eq!(summary.kept_voxels, 2, "kitchen wall and real kitchen point must survive");
    }
}
