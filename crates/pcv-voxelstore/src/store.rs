//! Native 2 m chunk × 4 cm voxel accumulator with async-friendly disk checkpointing.
//!
//! No `.log` batch log is written (raw captures live in `rig.pbseq` via `pcv-archiver`).
//! Checkpointing writes compact `.pcvc` chunk files (~28 B/voxel) + `session.json`.

use std::collections::{HashMap, HashSet};
use std::fs;
use std::hash::{BuildHasherDefault, Hasher};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::time::Instant;

/// Fast non-cryptographic integer hasher (FxHash) for `ChunkKey` and packed `u32` voxel keys.
#[derive(Default)]
pub struct FxHasher {
    hash: u64,
}

impl Hasher for FxHasher {
    #[inline]
    fn finish(&self) -> u64 {
        self.hash
    }

    #[inline]
    fn write(&mut self, bytes: &[u8]) {
        let mut h = self.hash;
        for &b in bytes {
            h = (h.rotate_left(5) ^ (b as u64)).wrapping_mul(0x517cc1b727220a95);
        }
        self.hash = h;
    }

    #[inline]
    fn write_u32(&mut self, i: u32) {
        self.hash = (self.hash.rotate_left(5) ^ (i as u64)).wrapping_mul(0x517cc1b727220a95);
    }

    #[inline]
    fn write_i32(&mut self, i: i32) {
        self.write_u32(i as u32);
    }

    #[inline]
    fn write_u64(&mut self, i: u64) {
        self.hash = (self.hash.rotate_left(5) ^ i).wrapping_mul(0x517cc1b727220a95);
    }
}

pub type FxHashMap<K, V> = HashMap<K, V, BuildHasherDefault<FxHasher>>;
pub type FxHashSet<K> = HashSet<K, BuildHasherDefault<FxHasher>>;

use anyhow::{Context, Result};
use chrono::{DateTime, Utc};
use serde::{Deserialize, Serialize};

use crate::formats::{encode_q8_chunk, encode_xyz_rgb_i_v1, rotate_vec, ServeFormat};
use crate::lod::{Aabb, LodLadder};
use crate::mask::VoxelMask;

pub const DEFAULT_CHUNK_SIZE_M: f64 = 2.0;
pub const DEFAULT_FUSE_VOXEL_M: f64 = 0.04;
pub const DEFAULT_NUM_LEVELS: u8 = 4;

const CHUNK_MAGIC: &[u8; 4] = b"PCVC";
const CHUNK_VERSION: u32 = 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct ChunkKey {
    pub cx: i32,
    pub cy: i32,
    pub cz: i32,
}

impl ChunkKey {
    pub fn as_wire_key(&self) -> String {
        format!("{}:{}:{}", self.cx, self.cy, self.cz)
    }

    pub fn file_name(&self) -> String {
        format!("{}_{}_{}.pcvc", self.cx, self.cy, self.cz)
    }

    pub fn from_file_name(name: &str) -> Option<Self> {
        let stem = name.strip_suffix(".pcvc")?;
        let mut parts = stem.split('_');
        let cx = parts.next()?.parse().ok()?;
        let cy = parts.next()?.parse().ok()?;
        let cz = parts.next()?.parse().ok()?;
        if parts.next().is_some() {
            return None;
        }
        Some(Self { cx, cy, cz })
    }

    pub fn origin(&self, chunk_size_m: f64) -> [f64; 3] {
        [
            self.cx as f64 * chunk_size_m,
            self.cy as f64 * chunk_size_m,
            self.cz as f64 * chunk_size_m,
        ]
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct ObservationFilter {
    pub min_hits: u32,
    pub min_ratio: f32,
    pub ray_clean: bool,
    pub mask_id: Option<String>,
}

impl Default for ObservationFilter {
    fn default() -> Self {
        Self {
            min_hits: 1,
            min_ratio: 0.0,
            ray_clean: false,
            mask_id: None,
        }
    }
}

impl ObservationFilter {
    pub fn is_unfiltered(&self) -> bool {
        self.min_hits <= 1 && self.min_ratio <= 0.0 && !self.ray_clean && self.mask_id.is_none()
    }
}

#[derive(Debug, Clone, Copy)]
pub struct VoxelEntry {
    /// Local voxel index packed as `vx | (vy << 8) | (vz << 16)` (each 0..50 for 2 m / 0.04 m).
    pub local_key: u32,
    pub sx: f64,
    pub sy: f64,
    pub sz: f64,
    pub si: f64,
    pub n: u32,
    pub o0: u32,
}

impl VoxelEntry {
    #[inline]
    pub fn mean(&self) -> (f64, f64, f64, u8) {
        let inv = 1.0 / (self.n.max(1) as f64);
        let inten = (self.si * inv).round().clamp(0.0, 255.0) as u8;
        (self.sx * inv, self.sy * inv, self.sz * inv, inten)
    }

    #[inline]
    pub fn local_xyz(&self) -> (u32, u32, u32) {
        (
            self.local_key & 0xFF,
            (self.local_key >> 8) & 0xFF,
            (self.local_key >> 16) & 0xFF,
        )
    }
}

#[derive(Debug, Clone)]
pub struct Chunk {
    pub key: ChunkKey,
    pub voxels: Vec<VoxelEntry>,
    pub index: FxHashMap<u32, usize>,
    pub aabb: Aabb,
    pub opportunities: u32,
    pub dirty_for_disk: bool,
}

impl Chunk {
    pub fn new(key: ChunkKey) -> Self {
        Self {
            key,
            voxels: Vec::new(),
            index: FxHashMap::default(),
            aabb: Aabb::empty(),
            opportunities: 0,
            dirty_for_disk: false,
        }
    }

    pub fn version(&self) -> usize {
        self.voxels.len()
    }

    #[inline]
    fn add_point(&mut self, local_key: u32, wx: f64, wy: f64, wz: f64, intensity: f64) {
        self.aabb.expand(wx, wy, wz);
        self.dirty_for_disk = true;
        if let Some(&idx) = self.index.get(&local_key) {
            let v = &mut self.voxels[idx];
            v.sx += wx;
            v.sy += wy;
            v.sz += wz;
            v.si += intensity;
            v.n = v.n.saturating_add(1);
        } else {
            let idx = self.voxels.len();
            self.index.insert(local_key, idx);
            self.voxels.push(VoxelEntry {
                local_key,
                sx: wx,
                sy: wy,
                sz: wz,
                si: intensity,
                n: 1,
                o0: self.opportunities,
            });
        }
    }

    #[inline]
    fn passes_filter(&self, v: &VoxelEntry, filter: &ObservationFilter) -> bool {
        if v.n < filter.min_hits {
            return false;
        }
        if filter.min_ratio > 0.0 {
            let opps = self.opportunities.saturating_sub(v.o0).max(1) as f32;
            if (v.n as f32) / opps < filter.min_ratio {
                return false;
            }
        }
        true
    }

    /// Snapshot compact binary payload for async background disk checkpointing.
    pub fn serialize_checkpoint(&self) -> Vec<u8> {
        let count = self.voxels.len();
        let mut buf = Vec::with_capacity(16 + count * 28);
        buf.extend_from_slice(CHUNK_MAGIC);
        buf.extend_from_slice(&CHUNK_VERSION.to_le_bytes());
        buf.extend_from_slice(&self.opportunities.to_le_bytes());
        buf.extend_from_slice(&(count as u32).to_le_bytes());
        for v in &self.voxels {
            let inv = 1.0 / (v.n.max(1) as f64);
            buf.extend_from_slice(&v.local_key.to_le_bytes());
            buf.extend_from_slice(&((v.sx * inv) as f32).to_le_bytes());
            buf.extend_from_slice(&((v.sy * inv) as f32).to_le_bytes());
            buf.extend_from_slice(&((v.sz * inv) as f32).to_le_bytes());
            buf.extend_from_slice(&((v.si * inv) as f32).to_le_bytes());
            buf.extend_from_slice(&v.n.to_le_bytes());
            buf.extend_from_slice(&v.o0.to_le_bytes());
        }
        buf
    }

    pub fn deserialize_checkpoint(key: ChunkKey, data: &[u8]) -> Result<Self> {
        if data.len() < 16 || &data[0..4] != CHUNK_MAGIC {
            anyhow::bail!("invalid PCVC chunk header");
        }
        let version = u32::from_le_bytes(data[4..8].try_into().unwrap());
        if version != CHUNK_VERSION {
            anyhow::bail!("unsupported PCVC version {version}");
        }
        let opportunities = u32::from_le_bytes(data[8..12].try_into().unwrap());
        let count = u32::from_le_bytes(data[12..16].try_into().unwrap()) as usize;
        let expected = 16 + count * 28;
        if data.len() < expected {
            anyhow::bail!("truncated PCVC chunk file");
        }
        let mut chunk = Chunk::new(key);
        chunk.opportunities = opportunities;
        chunk.voxels.reserve(count);
        chunk.index.reserve(count);
        for i in 0..count {
            let o = 16 + i * 28;
            let local_key = u32::from_le_bytes(data[o..o + 4].try_into().unwrap());
            let mx = f32::from_le_bytes(data[o + 4..o + 8].try_into().unwrap()) as f64;
            let my = f32::from_le_bytes(data[o + 8..o + 12].try_into().unwrap()) as f64;
            let mz = f32::from_le_bytes(data[o + 12..o + 16].try_into().unwrap()) as f64;
            let mi = f32::from_le_bytes(data[o + 16..o + 20].try_into().unwrap()) as f64;
            let n = u32::from_le_bytes(data[o + 20..o + 24].try_into().unwrap());
            let o0 = u32::from_le_bytes(data[o + 24..o + 28].try_into().unwrap());
            let nf = n.max(1) as f64;
            chunk.aabb.expand(mx, my, mz);
            chunk.index.insert(local_key, i);
            chunk.voxels.push(VoxelEntry {
                local_key,
                sx: mx * nf,
                sy: my * nf,
                sz: mz * nf,
                si: mi * nf,
                n,
                o0,
            });
        }
        chunk.dirty_for_disk = false;
        Ok(chunk)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct SessionSummary {
    pub session_id: String,
    pub publisher_id: String,
    pub started_at: DateTime<Utc>,
    pub last_seen_at: DateTime<Utc>,
    pub closed: bool,
    pub point_batches: u64,
    pub total_points: u64,
    pub last_sequence: u64,
    pub last_pose_sequence: Option<u64>,
}

pub struct SessionData {
    pub summary: SessionSummary,
    pub chunks: FxHashMap<ChunkKey, Chunk>,
    pub summary_dirty: bool,
    /// Loaded serve-time voxel masks keyed by `run_id`.
    pub masks: HashMap<String, VoxelMask>,
    /// Default mask applied when `filter.ray_clean == true` and no explicit `mask_id` is given.
    pub default_mask_id: Option<String>,
}

impl SessionData {
    pub fn new(session_id: String) -> Self {
        let now = Utc::now();
        Self {
            summary: SessionSummary {
                session_id,
                publisher_id: "pcv-mapper".into(),
                started_at: now,
                last_seen_at: now,
                closed: false,
                point_batches: 0,
                total_points: 0,
                last_sequence: 0,
                last_pose_sequence: None,
            },
            chunks: FxHashMap::default(),
            summary_dirty: true,
            masks: HashMap::new(),
            default_mask_id: None,
        }
    }

    pub fn resolve_mask(&self, filter: &ObservationFilter) -> Option<&VoxelMask> {
        if let Some(id) = &filter.mask_id {
            if let Some(m) = self.masks.get(id) {
                return Some(m);
            }
        }
        if filter.ray_clean {
            if let Some(id) = &self.default_mask_id {
                return self.masks.get(id);
            }
        }
        None
    }
}

#[derive(Debug, Clone)]
pub struct FuseResult {
    pub touched_keys: Vec<ChunkKey>,
    pub accepted_points: usize,
    pub fuse_us: u64,
    pub skipped_duplicate: bool,
}

#[derive(Debug, Clone)]
pub struct DerivedChunk {
    pub is_delta: bool,
    pub chunk_key: ChunkKey,
    pub level: u8,
    pub spacing_m: f64,
    pub version: usize,
    pub point_count: usize,
    pub format: ServeFormat,
    pub origin: [f64; 3],
    pub quantum: f64,
    pub payload: Vec<u8>,
}

pub struct CheckpointTask {
    pub session_id: String,
    pub summary: Option<SessionSummary>,
    pub chunks: Vec<(ChunkKey, Vec<u8>)>,
}

pub struct VoxelStore {
    pub chunk_size_m: f64,
    pub ladder: LodLadder,
    pub sessions: HashMap<String, SessionData>,
    pub total_fuse_us: u64,
    pub total_fused_batches: u64,
}

impl VoxelStore {
    pub fn new(chunk_size_m: f64, fuse_voxel_m: f64, num_levels: u8) -> Self {
        Self {
            chunk_size_m,
            ladder: LodLadder {
                fuse_voxel_m,
                num_levels,
            },
            sessions: HashMap::new(),
            total_fuse_us: 0,
            total_fused_batches: 0,
        }
    }

    pub fn avg_fuse_ms(&self) -> f64 {
        if self.total_fused_batches == 0 {
            0.0
        } else {
            (self.total_fuse_us as f64 / self.total_fused_batches as f64) / 1000.0
        }
    }

    pub fn list_sessions(&self) -> Vec<SessionSummary> {
        self.sessions.values().map(|s| s.summary.clone()).collect()
    }

    pub fn finalize_session(&mut self, session_id: &str) -> bool {
        if let Some(s) = self.sessions.get_mut(session_id) {
            s.summary.closed = true;
            s.summary_dirty = true;
            true
        } else {
            false
        }
    }

    /// Fuse a single `PlacedCloud`'s local-frame `points_xyzi_f32le` (16 B/pt) into the
    /// session's 2 m × 4 cm voxel chunks. Returns ONLY the chunk keys touched by this spin.
    pub fn fuse_placed_cloud(
        &mut self,
        session_id: &str,
        spin_seq: u64,
        pose_t: [f64; 3],
        pose_q: [f64; 4],
        points_xyzi_f32le: &[u8],
    ) -> FuseResult {
        let t0 = Instant::now();
        let session = self
            .sessions
            .entry(session_id.to_string())
            .or_insert_with(|| SessionData::new(session_id.to_string()));

        // Idempotency guard: if a restarted mapper replays PlacedClouds past NATS's
        // duplicate window, never fuse the same spin_seq twice.
        if session
            .summary
            .last_pose_sequence
            .is_some_and(|last| spin_seq <= last)
        {
            return FuseResult {
                touched_keys: Vec::new(),
                accepted_points: 0,
                fuse_us: t0.elapsed().as_micros() as u64,
                skipped_duplicate: true,
            };
        }

        let inv_chunk = 1.0 / self.chunk_size_m;
        let inv_voxel = 1.0 / self.ladder.fuse_voxel_m;
        let voxels_per_axis = (self.chunk_size_m / self.ladder.fuse_voxel_m).round() as i32;
        let max_v = (voxels_per_axis - 1).max(0);

        let mut touched_set: FxHashSet<ChunkKey> = FxHashSet::default();
        let mut accepted = 0usize;
        let mut last_key: Option<ChunkKey> = None;

        for pt in points_xyzi_f32le.chunks_exact(16) {
            let lx = f32::from_le_bytes(pt[0..4].try_into().unwrap()) as f64;
            let ly = f32::from_le_bytes(pt[4..8].try_into().unwrap()) as f64;
            let lz = f32::from_le_bytes(pt[8..12].try_into().unwrap()) as f64;
            let inten = f32::from_le_bytes(pt[12..16].try_into().unwrap()) as f64;
            if !lx.is_finite() || !ly.is_finite() || !lz.is_finite() {
                continue;
            }
            let rot = rotate_vec(pose_q, [lx, ly, lz]);
            let wx = rot[0] + pose_t[0];
            let wy = rot[1] + pose_t[1];
            let wz = rot[2] + pose_t[2];

            let cx = (wx * inv_chunk).floor() as i32;
            let cy = (wy * inv_chunk).floor() as i32;
            let cz = (wz * inv_chunk).floor() as i32;
            let key = ChunkKey { cx, cy, cz };

            let ox = cx as f64 * self.chunk_size_m;
            let oy = cy as f64 * self.chunk_size_m;
            let oz = cz as f64 * self.chunk_size_m;

            let vx = (((wx - ox) * inv_voxel).floor() as i32).clamp(0, max_v) as u32;
            let vy = (((wy - oy) * inv_voxel).floor() as i32).clamp(0, max_v) as u32;
            let vz = (((wz - oz) * inv_voxel).floor() as i32).clamp(0, max_v) as u32;
            let local_key = vx | (vy << 8) | (vz << 16);

            let chunk = session.chunks.entry(key).or_insert_with(|| Chunk::new(key));
            chunk.add_point(local_key, wx, wy, wz, inten);
            if last_key != Some(key) {
                touched_set.insert(key);
                last_key = Some(key);
            }
            accepted += 1;
        }

        // Increment opportunities on touched chunks (and nearby chunks within sensor range).
        for key in &touched_set {
            if let Some(ch) = session.chunks.get_mut(key) {
                ch.opportunities = ch.opportunities.saturating_add(1);
            }
        }

        session.summary.last_seen_at = Utc::now();
        session.summary.point_batches += 1;
        session.summary.total_points += accepted as u64;
        session.summary.last_sequence = spin_seq;
        session.summary.last_pose_sequence = Some(spin_seq);
        session.summary_dirty = true;

        let fuse_us = t0.elapsed().as_micros() as u64;
        self.total_fuse_us += fuse_us;
        self.total_fused_batches += 1;

        FuseResult {
            touched_keys: touched_set.into_iter().collect(),
            accepted_points: accepted,
            fuse_us,
            skipped_duplicate: false,
        }
    }

    /// Derive a wire-ready chunk payload (`chunk_lod` keyframe or `chunk_delta` append)
    /// for a viewer at the requested LOD level and observation filter.
    pub fn derive_chunk(
        &self,
        session_id: &str,
        key: ChunkKey,
        level: u8,
        filter: &ObservationFilter,
        since_version: Option<usize>,
        format: ServeFormat,
    ) -> Option<DerivedChunk> {
        let session = self.sessions.get(session_id)?;
        let chunk = session.chunks.get(&key)?;
        let version = chunk.version();
        if version == 0 {
            return None;
        }

        let finest = self.ladder.num_levels.saturating_sub(1);
        let clamped_level = level.min(finest);
        let spacing_m = self.ladder.spacing_m(clamped_level);
        let origin = key.origin(self.chunk_size_m);
        let quantum = self.chunk_size_m / 256.0;

        // Fast path: finest level + unfiltered + viewer already holds an older version -> delta only!
        if clamped_level == finest && filter.is_unfiltered() {
            if let Some(prev) = since_version {
                if prev >= version {
                    return None; // no new voxels
                }
                if prev > 0 {
                    let mut pts = Vec::with_capacity(version - prev);
                    for v in &chunk.voxels[prev..] {
                        pts.push(v.mean());
                    }
                    let payload = match format {
                        ServeFormat::Q8ChunkV2 => encode_q8_chunk(&pts, origin, self.chunk_size_m),
                        ServeFormat::XyzRgbIV1 => encode_xyz_rgb_i_v1(&pts),
                    };
                    return Some(DerivedChunk {
                        is_delta: true,
                        chunk_key: key,
                        level: clamped_level,
                        spacing_m,
                        version,
                        point_count: pts.len(),
                        format,
                        origin,
                        quantum,
                        payload,
                    });
                }
            }
        }

        // Keyframe derivation (finest or coarsened), respecting any active serve-time mask.
        let active_mask = session.resolve_mask(filter);
        let masked_set = active_mask.and_then(|m| m.chunks.get(&key));

        let pts: Vec<(f64, f64, f64, u8)> = if clamped_level == finest {
            chunk
                .voxels
                .iter()
                .filter(|v| {
                    chunk.passes_filter(v, filter)
                        && !masked_set.map_or(false, |s| s.contains(&v.local_key))
                })
                .map(|v| v.mean())
                .collect()
        } else {
            let shift = (finest - clamped_level) as u32;
            let mut coarse: FxHashMap<u32, (f64, f64, f64, f64, u32)> = FxHashMap::default();
            for v in &chunk.voxels {
                if !chunk.passes_filter(v, filter)
                    || masked_set.map_or(false, |s| s.contains(&v.local_key))
                {
                    continue;
                }
                let (vx, vy, vz) = v.local_xyz();
                let ck = (vx >> shift) | ((vy >> shift) << 8) | ((vz >> shift) << 16);
                let e = coarse.entry(ck).or_insert((0.0, 0.0, 0.0, 0.0, 0));
                e.0 += v.sx;
                e.1 += v.sy;
                e.2 += v.sz;
                e.3 += v.si;
                e.4 = e.4.saturating_add(v.n);
            }
            coarse
                .into_values()
                .map(|(sx, sy, sz, si, n)| {
                    let inv = 1.0 / (n.max(1) as f64);
                    (
                        sx * inv,
                        sy * inv,
                        sz * inv,
                        (si * inv).round().clamp(0.0, 255.0) as u8,
                    )
                })
                .collect()
        };

        let payload = match format {
            ServeFormat::Q8ChunkV2 => encode_q8_chunk(&pts, origin, self.chunk_size_m),
            ServeFormat::XyzRgbIV1 => encode_xyz_rgb_i_v1(&pts),
        };

        Some(DerivedChunk {
            is_delta: false,
            chunk_key: key,
            level: clamped_level,
            spacing_m,
            version,
            point_count: pts.len(),
            format,
            origin,
            quantum,
            payload,
        })
    }

    /// Collect snapshots of all dirty chunks and summaries, clearing dirty flags so disk I/O
    /// can run completely off-lock in a background Tokio blocking task.
    pub fn drain_dirty_checkpoints(&mut self) -> Vec<CheckpointTask> {
        let mut tasks = Vec::new();
        for (sid, sess) in &mut self.sessions {
            let mut chunks = Vec::new();
            for (&key, ch) in &mut sess.chunks {
                if ch.dirty_for_disk {
                    chunks.push((key, ch.serialize_checkpoint()));
                    ch.dirty_for_disk = false;
                }
            }
            let summary = if sess.summary_dirty {
                sess.summary_dirty = false;
                Some(sess.summary.clone())
            } else {
                None
            };
            if !chunks.is_empty() || summary.is_some() {
                tasks.push(CheckpointTask {
                    session_id: sid.clone(),
                    summary,
                    chunks,
                });
            }
        }
        tasks
    }

    /// Load previously checkpointed sessions and `.pcvc` chunks from `root_dir`.
    pub fn load_from_disk(&mut self, root_dir: &Path) -> Result<usize> {
        if !root_dir.exists() {
            return Ok(0);
        }
        let mut loaded_chunks = 0usize;
        for entry in fs::read_dir(root_dir)? {
            let entry = entry?;
            if !entry.file_type()?.is_dir() {
                continue;
            }
            let sess_dir = entry.path();
            let summary_path = sess_dir.join("session.json");
            if !summary_path.exists() {
                continue;
            }
            let summary: SessionSummary = serde_json::from_slice(&fs::read(&summary_path)?)
                .with_context(|| format!("parsing {}", summary_path.display()))?;
            let sid = summary.session_id.clone();
            let mut sess = SessionData {
                summary,
                chunks: FxHashMap::default(),
                summary_dirty: false,
                masks: HashMap::new(),
                default_mask_id: None,
            };
            let chunks_dir = sess_dir.join("chunks");
            if chunks_dir.exists() {
                for ce in fs::read_dir(&chunks_dir)? {
                    let ce = ce?;
                    let fname = ce.file_name();
                    let Some(key) = ChunkKey::from_file_name(&fname.to_string_lossy()) else {
                        continue;
                    };
                    let mut data = Vec::new();
                    fs::File::open(ce.path())?.read_to_end(&mut data)?;
                    let chunk = Chunk::deserialize_checkpoint(key, &data)?;
                    sess.chunks.insert(key, chunk);
                    loaded_chunks += 1;
                }
            }
            self.sessions.insert(sid, sess);
        }
        Ok(loaded_chunks)
    }
}

/// Write a batch of drained checkpoints to `root_dir` atomically (safe to run on `spawn_blocking`).
pub fn write_checkpoints_to_disk(root_dir: &Path, tasks: &[CheckpointTask]) -> Result<u64> {
    fs::create_dir_all(root_dir)?;
    let mut bytes_written = 0u64;
    for task in tasks {
        let sess_dir = root_dir.join(&task.session_id);
        let chunks_dir = sess_dir.join("chunks");
        fs::create_dir_all(&chunks_dir)?;

        for (key, data) in &task.chunks {
            let final_path = chunks_dir.join(key.file_name());
            let tmp_path = chunks_dir.join(format!("{}.tmp", key.file_name()));
            let mut f = fs::File::create(&tmp_path)?;
            f.write_all(data)?;
            f.flush()?;
            drop(f);
            fs::rename(&tmp_path, &final_path)?;
            bytes_written += data.len() as u64;
        }

        if let Some(summary) = &task.summary {
            let json = serde_json::to_vec_pretty(summary)?;
            let final_path = sess_dir.join("session.json");
            let tmp_path = sess_dir.join("session.json.tmp");
            fs::write(&tmp_path, &json)?;
            fs::rename(&tmp_path, &final_path)?;
            bytes_written += json.len() as u64;
        }
    }
    Ok(bytes_written)
}

/// Recursively compute total bytes stored under `root_dir`.
pub fn dir_size_bytes(path: &Path) -> u64 {
    let mut total = 0u64;
    let mut stack: Vec<PathBuf> = vec![path.to_path_buf()];
    while let Some(dir) = stack.pop() {
        let Ok(rd) = fs::read_dir(&dir) else { continue };
        for entry in rd.flatten() {
            let Ok(meta) = entry.metadata() else { continue };
            if meta.is_dir() {
                stack.push(entry.path());
            } else if meta.is_file() {
                total += meta.len();
            }
        }
    }
    total
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS};

    #[test]
    fn duplicate_spin_seq_is_skipped_even_after_checkpoint_reload() {
        let tmp = tempfile::tempdir().unwrap();
        let mut pts = Vec::new();
        for v in [1.0f32, 2.0, 3.0, 100.0] {
            pts.extend_from_slice(&v.to_le_bytes());
        }

        let mut store =
            VoxelStore::new(DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS);
        let r0 = store.fuse_placed_cloud("s1", 0, [0.0; 3], [0.0, 0.0, 0.0, 1.0], &pts);
        assert!(!r0.skipped_duplicate);
        assert_eq!(r0.accepted_points, 1);

        // Re-fusing spin_seq 0 in memory must be skipped.
        let r0_dup = store.fuse_placed_cloud("s1", 0, [0.0; 3], [0.0, 0.0, 0.0, 1.0], &pts);
        assert!(r0_dup.skipped_duplicate);
        assert_eq!(r0_dup.accepted_points, 0);

        // Checkpoint to disk, reload fresh store, and re-fuse spin_seq 0 -> still skipped!
        let tasks = store.drain_dirty_checkpoints();
        write_checkpoints_to_disk(tmp.path(), &tasks).unwrap();

        let mut reloaded =
            VoxelStore::new(DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS);
        reloaded.load_from_disk(tmp.path()).unwrap();
        let r0_after = reloaded.fuse_placed_cloud("s1", 0, [0.0; 3], [0.0, 0.0, 0.0, 1.0], &pts);
        assert!(r0_after.skipped_duplicate);
        assert_eq!(reloaded.sessions["s1"].summary.point_batches, 1);

        // Next spin_seq 1 fuses normally.
        let r1 = reloaded.fuse_placed_cloud("s1", 1, [0.0; 3], [0.0, 0.0, 0.0, 1.0], &pts);
        assert!(!r1.skipped_duplicate);
        assert_eq!(reloaded.sessions["s1"].summary.point_batches, 2);
    }
}
