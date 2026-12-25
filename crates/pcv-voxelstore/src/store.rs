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

use crate::formats::{
    encode_q8_chunk, encode_q8_chunk_v3, encode_xyz_rgb_i_v1, rotate_vec, ServeFormat,
};
use crate::labels::VoxelLabels;
use crate::lod::{Aabb, LodLadder};
use crate::mask::VoxelMask;

pub const DEFAULT_CHUNK_SIZE_M: f64 = 2.0;
pub const DEFAULT_FUSE_VOXEL_M: f64 = 0.04;
pub const DEFAULT_NUM_LEVELS: u8 = 4;

const CHUNK_MAGIC: &[u8; 4] = b"PCVC";
const CHUNK_VERSION_V1: u32 = 1;
const CHUNK_VERSION: u32 = 2;

const TRAJ_MAGIC: &[u8; 4] = b"PCVT";
const TRAJ_VERSION: u32 = 1;
const TRAJ_RECORD_BYTES: usize = 40;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrajectoryPose {
    pub spin_seq: u32,
    pub timestamp_us: u64,
    pub tx: f32,
    pub ty: f32,
    pub tz: f32,
    pub qx: f32,
    pub qy: f32,
    pub qz: f32,
    pub qw: f32,
}

pub fn serialize_trajectory(poses: &[TrajectoryPose]) -> Vec<u8> {
    let mut buf = Vec::with_capacity(12 + poses.len() * TRAJ_RECORD_BYTES);
    buf.extend_from_slice(TRAJ_MAGIC);
    buf.extend_from_slice(&TRAJ_VERSION.to_le_bytes());
    buf.extend_from_slice(&(poses.len() as u32).to_le_bytes());
    for p in poses {
        buf.extend_from_slice(&p.spin_seq.to_le_bytes());
        buf.extend_from_slice(&p.timestamp_us.to_le_bytes());
        buf.extend_from_slice(&p.tx.to_le_bytes());
        buf.extend_from_slice(&p.ty.to_le_bytes());
        buf.extend_from_slice(&p.tz.to_le_bytes());
        buf.extend_from_slice(&p.qx.to_le_bytes());
        buf.extend_from_slice(&p.qy.to_le_bytes());
        buf.extend_from_slice(&p.qz.to_le_bytes());
        buf.extend_from_slice(&p.qw.to_le_bytes());
    }
    buf
}

pub fn deserialize_trajectory(data: &[u8]) -> Result<Vec<TrajectoryPose>> {
    if data.len() < 12 || &data[0..4] != TRAJ_MAGIC {
        anyhow::bail!("invalid PCVT trajectory header");
    }
    let version = u32::from_le_bytes(data[4..8].try_into().unwrap());
    if version != TRAJ_VERSION {
        anyhow::bail!("unsupported PCVT version {version}");
    }
    let count = u32::from_le_bytes(data[8..12].try_into().unwrap()) as usize;
    if data.len() < 12 + count * TRAJ_RECORD_BYTES {
        anyhow::bail!("truncated PCVT trajectory file");
    }
    let mut out = Vec::with_capacity(count);
    for i in 0..count {
        let o = 12 + i * TRAJ_RECORD_BYTES;
        out.push(TrajectoryPose {
            spin_seq: u32::from_le_bytes(data[o..o + 4].try_into().unwrap()),
            timestamp_us: u64::from_le_bytes(data[o + 4..o + 12].try_into().unwrap()),
            tx: f32::from_le_bytes(data[o + 12..o + 16].try_into().unwrap()),
            ty: f32::from_le_bytes(data[o + 16..o + 20].try_into().unwrap()),
            tz: f32::from_le_bytes(data[o + 20..o + 24].try_into().unwrap()),
            qx: f32::from_le_bytes(data[o + 24..o + 28].try_into().unwrap()),
            qy: f32::from_le_bytes(data[o + 28..o + 32].try_into().unwrap()),
            qz: f32::from_le_bytes(data[o + 32..o + 36].try_into().unwrap()),
            qw: f32::from_le_bytes(data[o + 36..o + 40].try_into().unwrap()),
        });
    }
    Ok(out)
}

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
    pub first_spin: u32,
    pub last_spin: u32,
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
    fn add_point(
        &mut self,
        local_key: u32,
        wx: f64,
        wy: f64,
        wz: f64,
        intensity: f64,
        spin_seq: u32,
    ) {
        self.aabb.expand(wx, wy, wz);
        self.dirty_for_disk = true;
        if let Some(&idx) = self.index.get(&local_key) {
            let v = &mut self.voxels[idx];
            v.sx += wx;
            v.sy += wy;
            v.sz += wz;
            v.si += intensity;
            v.n = v.n.saturating_add(1);
            if v.first_spin == 0 || spin_seq < v.first_spin {
                v.first_spin = spin_seq;
            }
            if spin_seq > v.last_spin {
                v.last_spin = spin_seq;
            }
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
                first_spin: spin_seq,
                last_spin: spin_seq,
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

    /// Snapshot compact binary payload for async background disk checkpointing (PCVC v2: 36 B/voxel).
    pub fn serialize_checkpoint(&self) -> Vec<u8> {
        let count = self.voxels.len();
        let mut buf = Vec::with_capacity(16 + count * 36);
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
            buf.extend_from_slice(&v.first_spin.to_le_bytes());
            buf.extend_from_slice(&v.last_spin.to_le_bytes());
        }
        buf
    }

    pub fn deserialize_checkpoint(key: ChunkKey, data: &[u8]) -> Result<Self> {
        if data.len() < 16 || &data[0..4] != CHUNK_MAGIC {
            anyhow::bail!("invalid PCVC chunk header");
        }
        let version = u32::from_le_bytes(data[4..8].try_into().unwrap());
        let stride = match version {
            CHUNK_VERSION_V1 => 28usize,
            CHUNK_VERSION => 36usize,
            _ => anyhow::bail!("unsupported PCVC version {version}"),
        };
        let opportunities = u32::from_le_bytes(data[8..12].try_into().unwrap());
        let count = u32::from_le_bytes(data[12..16].try_into().unwrap()) as usize;
        let expected = 16 + count * stride;
        if data.len() < expected {
            anyhow::bail!("truncated PCVC chunk file");
        }
        let mut chunk = Chunk::new(key);
        chunk.opportunities = opportunities;
        chunk.voxels.reserve(count);
        chunk.index.reserve(count);
        for i in 0..count {
            let o = 16 + i * stride;
            let local_key = u32::from_le_bytes(data[o..o + 4].try_into().unwrap());
            let mx = f32::from_le_bytes(data[o + 4..o + 8].try_into().unwrap()) as f64;
            let my = f32::from_le_bytes(data[o + 8..o + 12].try_into().unwrap()) as f64;
            let mz = f32::from_le_bytes(data[o + 12..o + 16].try_into().unwrap()) as f64;
            let mi = f32::from_le_bytes(data[o + 16..o + 20].try_into().unwrap()) as f64;
            let n = u32::from_le_bytes(data[o + 20..o + 24].try_into().unwrap());
            let o0 = u32::from_le_bytes(data[o + 24..o + 28].try_into().unwrap());
            let (first_spin, last_spin) = if version >= CHUNK_VERSION {
                (
                    u32::from_le_bytes(data[o + 28..o + 32].try_into().unwrap()),
                    u32::from_le_bytes(data[o + 32..o + 36].try_into().unwrap()),
                )
            } else {
                (0, 0)
            };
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
                first_spin,
                last_spin,
            });
        }
        chunk.dirty_for_disk = false;
        Ok(chunk)
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct MapKey {
    pub session_id: String,
    pub map_run_id: String,
}

impl MapKey {
    pub fn new(session_id: impl Into<String>, map_run_id: impl Into<String>) -> Self {
        Self {
            session_id: session_id.into(),
            map_run_id: map_run_id.into(),
        }
    }
}

fn default_map_run_id() -> String {
    "default".into()
}

fn default_status_done() -> String {
    "done".into()
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct SessionSummary {
    pub session_id: String,
    #[serde(default = "default_map_run_id")]
    pub map_run_id: String,
    #[serde(default = "default_status_done")]
    pub status: String, // "running" | "done" | "failed"
    pub publisher_id: String,
    pub started_at: DateTime<Utc>,
    pub last_seen_at: DateTime<Utc>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub finished_at: Option<DateTime<Utc>>,
    pub closed: bool,
    pub point_batches: u64,
    pub total_points: u64,
    pub last_sequence: u64,
    pub last_pose_sequence: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected_spins: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub voxel_size: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rko_threads: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub heights: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub keep_body: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>, // "live" | "refine" | "legacy"
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub trim_min_spin: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub trim_max_spin: Option<u32>,
}

pub struct SessionData {
    pub summary: SessionSummary,
    pub chunks: FxHashMap<ChunkKey, Chunk>,
    pub trajectory: Vec<TrajectoryPose>,
    /// Exact set of spin_seqs already fused into this map run (reconstructed from
    /// `trajectory.bin` on reload) so out-of-order JetStream redeliveries after a
    /// crash are fused instead of dropped while true duplicates are still skipped.
    pub fused_spins: FxHashSet<u64>,
    pub trajectory_dirty: bool,
    pub summary_dirty: bool,
    /// Loaded serve-time voxel masks keyed by `run_id`.
    pub masks: HashMap<String, VoxelMask>,
    /// Default mask applied when `filter.ray_clean == true` and no explicit `mask_id` is given.
    pub default_mask_id: Option<String>,
    /// Loaded serve-time voxel label maps keyed by `run_id`.
    pub labels: HashMap<String, VoxelLabels>,
}

impl SessionData {
    pub fn new(session_id: String, map_run_id: String) -> Self {
        let now = Utc::now();
        Self {
            summary: SessionSummary {
                session_id,
                map_run_id,
                status: "running".into(),
                publisher_id: "pcv-mapper".into(),
                started_at: now,
                last_seen_at: now,
                finished_at: None,
                closed: false,
                point_batches: 0,
                total_points: 0,
                last_sequence: 0,
                last_pose_sequence: None,
                expected_spins: None,
                voxel_size: None,
                rko_threads: None,
                heights: None,
                keep_body: None,
                source: None,
                error: None,
                trim_min_spin: None,
                trim_max_spin: None,
            },
            chunks: FxHashMap::default(),
            trajectory: Vec::new(),
            fused_spins: FxHashSet::default(),
            trajectory_dirty: false,
            summary_dirty: true,
            masks: HashMap::new(),
            default_mask_id: None,
            labels: HashMap::new(),
        }
    }

    #[inline]
    pub fn has_trim(&self) -> bool {
        self.summary.trim_min_spin.is_some() || self.summary.trim_max_spin.is_some()
    }

    #[inline]
    pub fn passes_trim(&self, v: &VoxelEntry) -> bool {
        if let Some(min_s) = self.summary.trim_min_spin {
            if v.last_spin < min_s {
                return false;
            }
        }
        if let Some(max_s) = self.summary.trim_max_spin {
            if v.first_spin > max_s {
                return false;
            }
        }
        true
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
pub struct DerivedLabels {
    pub chunk_key: ChunkKey,
    pub level: u8,
    pub version: usize,
    pub point_count: usize,
    /// Raw `u16` little-endian label IDs (`2 B/pt`), 1:1 aligned with `DerivedChunk` point order.
    pub payload: Vec<u8>,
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
    pub map_run_id: String,
    pub summary: Option<SessionSummary>,
    pub trajectory: Option<Vec<u8>>,
    pub chunks: Vec<(ChunkKey, Vec<u8>)>,
}

pub struct VoxelStore {
    pub chunk_size_m: f64,
    pub ladder: LodLadder,
    pub maps: HashMap<MapKey, SessionData>,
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
            maps: HashMap::new(),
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

    pub fn get_map(&self, session_id: &str, map_run_id: &str) -> Option<&SessionData> {
        self.maps.get(&MapKey::new(session_id, map_run_id))
    }

    pub fn get_map_mut(&mut self, session_id: &str, map_run_id: &str) -> Option<&mut SessionData> {
        self.maps.get_mut(&MapKey::new(session_id, map_run_id))
    }

    pub fn session_ids(&self) -> Vec<String> {
        let mut ids: Vec<String> = self
            .maps
            .keys()
            .map(|k| k.session_id.clone())
            .collect::<HashSet<_>>()
            .into_iter()
            .collect();
        ids.sort();
        ids
    }

    pub fn maps_for_session(&self, session_id: &str) -> Vec<&SessionData> {
        let mut out: Vec<&SessionData> = self
            .maps
            .iter()
            .filter(|(k, _)| k.session_id == session_id)
            .map(|(_, v)| v)
            .collect();
        out.sort_by(|a, b| b.summary.started_at.cmp(&a.summary.started_at));
        out
    }

    /// Default map run for viewing a session: latest `"done"` map run (by `started_at`).
    /// Falls back to a `"running"` map run ONLY when no `"done"` map exists yet (live walk in progress).
    /// Never returns a `"failed"` map run as default.
    pub fn default_map_run_id(&self, session_id: &str) -> Option<String> {
        let maps = self.maps_for_session(session_id);
        if let Some(m) = maps.iter().find(|m| m.summary.status == "done") {
            return Some(m.summary.map_run_id.clone());
        }
        if let Some(m) = maps.iter().find(|m| m.summary.status == "running") {
            return Some(m.summary.map_run_id.clone());
        }
        None
    }

    pub fn has_running_live_map(&self) -> bool {
        self.maps.values().any(|m| {
            m.summary.status == "running" && m.summary.source.as_deref() == Some("live")
        })
    }

    pub fn has_done_live_map(&self, session_id: &str) -> bool {
        self.maps.values().any(|m| {
            m.summary.session_id == session_id
                && m.summary.status == "done"
                && (m.summary.source.as_deref() == Some("live") || m.summary.map_run_id == "live")
        })
    }

    pub fn on_map_run_start(
        &mut self,
        session_id: &str,
        map_run_id: &str,
        voxel_size: Option<f64>,
        rko_threads: Option<u32>,
        heights: Option<bool>,
        keep_body: Option<bool>,
        source: Option<String>,
    ) {
        let key = MapKey::new(session_id, map_run_id);
        let sess = self
            .maps
            .entry(key)
            .or_insert_with(|| SessionData::new(session_id.to_string(), map_run_id.to_string()));
        if sess.summary.status != "done" {
            sess.summary.status = "running".into();
        }
        if voxel_size.is_some() {
            sess.summary.voxel_size = voxel_size;
        }
        if rko_threads.is_some() {
            sess.summary.rko_threads = rko_threads;
        }
        if heights.is_some() {
            sess.summary.heights = heights;
        }
        if keep_body.is_some() {
            sess.summary.keep_body = keep_body;
        }
        if source.is_some() {
            sess.summary.source = source;
        }
        sess.summary.error = None;
        sess.summary_dirty = true;
    }

    /// Record MapRunDone from NATS. Returns `true` if the map run transitioned to `"done"` now.
    pub fn on_map_run_done(
        &mut self,
        session_id: &str,
        map_run_id: &str,
        spin_count: u64,
        failed: bool,
        error: Option<String>,
    ) -> bool {
        let key = MapKey::new(session_id, map_run_id);
        let sess = self
            .maps
            .entry(key)
            .or_insert_with(|| SessionData::new(session_id.to_string(), map_run_id.to_string()));
        sess.summary.expected_spins = Some(spin_count);
        sess.summary.closed = true;
        sess.summary_dirty = true;
        if failed {
            sess.summary.status = "failed".into();
            sess.summary.error = error.or_else(|| Some("mapping failed".into()));
            return false;
        }
        if (sess.fused_spins.len() as u64) >= spin_count {
            let was_done = sess.summary.status == "done";
            sess.summary.status = "done".into();
            if sess.summary.finished_at.is_none() {
                sess.summary.finished_at = Some(Utc::now());
            }
            return !was_done;
        }
        false
    }

    pub fn mark_map_failed(&mut self, session_id: &str, map_run_id: &str, error: String) -> bool {
        if let Some(s) = self.get_map_mut(session_id, map_run_id) {
            if s.summary.status != "done" {
                s.summary.status = "failed".into();
                s.summary.error = Some(error);
                s.summary.closed = true;
                s.summary_dirty = true;
                return true;
            }
        }
        false
    }

    pub fn remove_map(&mut self, session_id: &str, map_run_id: &str) -> bool {
        self.maps.remove(&MapKey::new(session_id, map_run_id)).is_some()
    }

    pub fn finalize_session(&mut self, session_id: &str, map_run_id: &str) -> bool {
        if let Some(s) = self.get_map_mut(session_id, map_run_id) {
            s.summary.closed = true;
            if s.summary.status == "running" {
                s.summary.status = "done".into();
                if s.summary.finished_at.is_none() {
                    s.summary.finished_at = Some(Utc::now());
                }
            }
            s.summary_dirty = true;
            true
        } else {
            false
        }
    }

    pub fn set_trim(
        &mut self,
        session_id: &str,
        map_run_id: &str,
        min_spin: Option<u32>,
        max_spin: Option<u32>,
    ) -> bool {
        if let Some(s) = self.get_map_mut(session_id, map_run_id) {
            s.summary.trim_min_spin = min_spin;
            s.summary.trim_max_spin = max_spin;
            s.summary_dirty = true;
            true
        } else {
            false
        }
    }

    pub fn serialize_session_trajectory(&self, session_id: &str, map_run_id: &str) -> Option<Vec<u8>> {
        let sess = self.get_map(session_id, map_run_id)?;
        Some(serialize_trajectory(&sess.trajectory))
    }

    /// Fuse a single `PlacedCloud`'s local-frame `points_xyzi_f32le` (16 B/pt) into the
    /// map run's 2 m × 4 cm voxel chunks. Returns ONLY the chunk keys touched by this spin.
    pub fn fuse_placed_cloud(
        &mut self,
        session_id: &str,
        map_run_id: &str,
        spin_seq: u64,
        timestamp_us: u64,
        pose_t: [f64; 3],
        pose_q: [f64; 4],
        points_xyzi_f32le: &[u8],
    ) -> FuseResult {
        let t0 = Instant::now();
        let map_run_id = if map_run_id.is_empty() { "default" } else { map_run_id };
        let key = MapKey::new(session_id, map_run_id);
        let session = self
            .maps
            .entry(key)
            .or_insert_with(|| SessionData::new(session_id.to_string(), map_run_id.to_string()));

        // Idempotency guard: skip exact spin_seqs that were already fused, while still
        // accepting out-of-order JetStream redeliveries of uncheckpointed spins after a crash.
        // For legacy v1 checkpoints without trajectory.bin, fall back to last_pose_sequence.
        let already_fused = if !session.fused_spins.is_empty() {
            session.fused_spins.contains(&spin_seq)
        } else {
            session
                .summary
                .last_pose_sequence
                .is_some_and(|last| spin_seq <= last)
        };
        if already_fused {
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
        let spin_u32 = spin_seq.min(u32::MAX as u64) as u32;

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
            chunk.add_point(local_key, wx, wy, wz, inten, spin_u32);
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

        let pose = TrajectoryPose {
            spin_seq: spin_u32,
            timestamp_us,
            tx: pose_t[0] as f32,
            ty: pose_t[1] as f32,
            tz: pose_t[2] as f32,
            qx: pose_q[0] as f32,
            qy: pose_q[1] as f32,
            qz: pose_q[2] as f32,
            qw: pose_q[3] as f32,
        };
        if session
            .trajectory
            .last()
            .is_some_and(|last| last.spin_seq > spin_u32)
        {
            let pos = session
                .trajectory
                .partition_point(|p| p.spin_seq < spin_u32);
            session.trajectory.insert(pos, pose);
        } else {
            session.trajectory.push(pose);
        }
        session.fused_spins.insert(spin_seq);
        session.trajectory_dirty = true;

        session.summary.last_seen_at = Utc::now();
        session.summary.point_batches += 1;
        session.summary.total_points += accepted as u64;
        session.summary.last_sequence = session.summary.last_sequence.max(spin_seq);
        session.summary.last_pose_sequence = Some(
            session
                .summary
                .last_pose_sequence
                .unwrap_or(0)
                .max(spin_seq),
        );
        if session.summary.status == "running" {
            if let Some(exp) = session.summary.expected_spins {
                if (session.fused_spins.len() as u64) >= exp {
                    session.summary.status = "done".into();
                    if session.summary.finished_at.is_none() {
                        session.summary.finished_at = Some(Utc::now());
                    }
                }
            }
        }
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
        map_run_id: &str,
        key: ChunkKey,
        level: u8,
        filter: &ObservationFilter,
        since_version: Option<usize>,
        format: ServeFormat,
    ) -> Option<DerivedChunk> {
        let session = self.get_map(session_id, map_run_id)?;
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

        // If the viewer already holds this exact (level, version) for the unchanged filter,
        // skip re-deriving geometry (caller passes `since_version = None` whenever filter changes).
        if let Some(prev) = since_version {
            if prev >= version {
                return None;
            }
        }

        // Fast path: finest level + unfiltered + untrimmed + viewer already holds an older version -> delta only!
        if clamped_level == finest && filter.is_unfiltered() && !session.has_trim() {
            if let Some(prev) = since_version {
                if prev > 0 {
                    let count = version - prev;
                    let payload = match format {
                        ServeFormat::Q8ChunkV3 => {
                            let mut pts = Vec::with_capacity(count);
                            for v in &chunk.voxels[prev..] {
                                let (x, y, z, i) = v.mean();
                                pts.push((x, y, z, i, v.first_spin));
                            }
                            encode_q8_chunk_v3(&pts, origin, self.chunk_size_m)
                        }
                        ServeFormat::Q8ChunkV2 => {
                            let mut pts = Vec::with_capacity(count);
                            for v in &chunk.voxels[prev..] {
                                pts.push(v.mean());
                            }
                            encode_q8_chunk(&pts, origin, self.chunk_size_m)
                        }
                        ServeFormat::XyzRgbIV1 => {
                            let mut pts = Vec::with_capacity(count);
                            for v in &chunk.voxels[prev..] {
                                pts.push(v.mean());
                            }
                            encode_xyz_rgb_i_v1(&pts)
                        }
                    };
                    return Some(DerivedChunk {
                        is_delta: true,
                        chunk_key: key,
                        level: clamped_level,
                        spacing_m,
                        version,
                        point_count: count,
                        format,
                        origin,
                        quantum,
                        payload,
                    });
                }
            }
        }

        // Keyframe derivation (finest or coarsened), respecting any active serve-time mask and trim.
        let active_mask = session.resolve_mask(filter);
        let masked_set = active_mask.and_then(|m| m.chunks.get(&key));

        let pts_v3: Vec<(f64, f64, f64, u8, u32)> = if clamped_level == finest {
            chunk
                .voxels
                .iter()
                .filter(|v| {
                    session.passes_trim(v)
                        && chunk.passes_filter(v, filter)
                        && !masked_set.map_or(false, |s| s.contains(&v.local_key))
                })
                .map(|v| {
                    let (x, y, z, i) = v.mean();
                    (x, y, z, i, v.first_spin)
                })
                .collect()
        } else {
            let shift = (finest - clamped_level) as u32;
            let mut coarse: FxHashMap<u32, (f64, f64, f64, f64, u32, u32)> = FxHashMap::default();
            for v in &chunk.voxels {
                if !session.passes_trim(v)
                    || !chunk.passes_filter(v, filter)
                    || masked_set.map_or(false, |s| s.contains(&v.local_key))
                {
                    continue;
                }
                let (vx, vy, vz) = v.local_xyz();
                let ck = (vx >> shift) | ((vy >> shift) << 8) | ((vz >> shift) << 16);
                let e = coarse.entry(ck).or_insert((0.0, 0.0, 0.0, 0.0, 0, u32::MAX));
                e.0 += v.sx;
                e.1 += v.sy;
                e.2 += v.sz;
                e.3 += v.si;
                e.4 = e.4.saturating_add(v.n);
                e.5 = e.5.min(v.first_spin);
            }
            let mut coarse_vec: Vec<(u32, (f64, f64, f64, f64, u32, u32))> =
                coarse.into_iter().collect();
            coarse_vec.sort_unstable_by_key(|(ck, _)| *ck);
            coarse_vec
                .into_iter()
                .map(|(_, (sx, sy, sz, si, n, first_spin))| {
                    let inv = 1.0 / (n.max(1) as f64);
                    (
                        sx * inv,
                        sy * inv,
                        sz * inv,
                        (si * inv).round().clamp(0.0, 255.0) as u8,
                        first_spin,
                    )
                })
                .collect()
        };

        let point_count = pts_v3.len();
        let payload = match format {
            ServeFormat::Q8ChunkV3 => encode_q8_chunk_v3(&pts_v3, origin, self.chunk_size_m),
            ServeFormat::Q8ChunkV2 => {
                let pts: Vec<(f64, f64, f64, u8)> =
                    pts_v3.iter().map(|&(x, y, z, i, _)| (x, y, z, i)).collect();
                encode_q8_chunk(&pts, origin, self.chunk_size_m)
            }
            ServeFormat::XyzRgbIV1 => {
                let pts: Vec<(f64, f64, f64, u8)> =
                    pts_v3.iter().map(|&(x, y, z, i, _)| (x, y, z, i)).collect();
                encode_xyz_rgb_i_v1(&pts)
            }
        };

        Some(DerivedChunk {
            is_delta: false,
            chunk_key: key,
            level: clamped_level,
            spacing_m,
            version,
            point_count,
            format,
            origin,
            quantum,
            payload,
        })
    }

    /// Derive a `2 B/pt` (`u16 LE`) label payload for `chunk_labels`, aligned 1:1 with
    /// `derive_chunk` at the requested LOD level and observation filter.
    /// Coarse LOD cells receive the majority non-zero label (or `0` if all voxels are unlabeled).
    pub fn derive_chunk_labels(
        &self,
        session_id: &str,
        map_run_id: &str,
        key: ChunkKey,
        level: u8,
        filter: &ObservationFilter,
        label_run_id: &str,
    ) -> Option<DerivedLabels> {
        let session = self.get_map(session_id, map_run_id)?;
        let labels = session.labels.get(label_run_id)?;
        let chunk = session.chunks.get(&key)?;
        let version = chunk.version();
        if version == 0 {
            return None;
        }

        let finest = self.ladder.num_levels.saturating_sub(1);
        let clamped_level = level.min(finest);
        let active_mask = session.resolve_mask(filter);
        let masked_set = active_mask.and_then(|m| m.chunks.get(&key));
        let chunk_labels = labels.chunks.get(&key);

        let label_ids: Vec<u16> = if clamped_level == finest {
            chunk
                .voxels
                .iter()
                .filter(|v| {
                    session.passes_trim(v)
                        && chunk.passes_filter(v, filter)
                        && !masked_set.map_or(false, |s| s.contains(&v.local_key))
                })
                .map(|v| {
                    chunk_labels
                        .and_then(|m| m.get(&v.local_key).copied())
                        .unwrap_or(0)
                })
                .collect()
        } else {
            let shift = (finest - clamped_level) as u32;
            let mut coarse: FxHashMap<u32, Vec<(u16, u32)>> = FxHashMap::default();
            for v in &chunk.voxels {
                if !session.passes_trim(v)
                    || !chunk.passes_filter(v, filter)
                    || masked_set.map_or(false, |s| s.contains(&v.local_key))
                {
                    continue;
                }
                let (vx, vy, vz) = v.local_xyz();
                let ck = (vx >> shift) | ((vy >> shift) << 8) | ((vz >> shift) << 16);
                let lbl = chunk_labels
                    .and_then(|m| m.get(&v.local_key).copied())
                    .unwrap_or(0);
                let votes = coarse.entry(ck).or_default();
                if lbl != 0 {
                    if let Some(entry) = votes.iter_mut().find(|(id, _)| *id == lbl) {
                        entry.1 += 1;
                    } else {
                        votes.push((lbl, 1));
                    }
                }
            }
            let mut coarse_vec: Vec<(u32, Vec<(u16, u32)>)> = coarse.into_iter().collect();
            coarse_vec.sort_unstable_by_key(|(ck, _)| *ck);
            coarse_vec
                .into_iter()
                .map(|(_, votes)| {
                    votes
                        .into_iter()
                        .max_by(|a, b| a.1.cmp(&b.1).then_with(|| b.0.cmp(&a.0)))
                        .map(|(id, _)| id)
                        .unwrap_or(0)
                })
                .collect()
        };

        let point_count = label_ids.len();
        let mut payload = Vec::with_capacity(point_count * 2);
        for id in label_ids {
            payload.extend_from_slice(&id.to_le_bytes());
        }
        Some(DerivedLabels {
            chunk_key: key,
            level: clamped_level,
            version,
            point_count,
            payload,
        })
    }

    /// Collect snapshots of all dirty chunks, trajectories, and summaries, clearing dirty flags
    /// so disk I/O can run completely off-lock in a background Tokio blocking task.
    pub fn drain_dirty_checkpoints(&mut self) -> Vec<CheckpointTask> {
        let mut tasks = Vec::new();
        for (mkey, sess) in &mut self.maps {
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
            let trajectory = if sess.trajectory_dirty {
                sess.trajectory_dirty = false;
                Some(serialize_trajectory(&sess.trajectory))
            } else {
                None
            };
            if !chunks.is_empty() || summary.is_some() || trajectory.is_some() {
                tasks.push(CheckpointTask {
                    session_id: mkey.session_id.clone(),
                    map_run_id: mkey.map_run_id.clone(),
                    summary,
                    trajectory,
                    chunks,
                });
            }
        }
        tasks
    }

    /// One-time migration of legacy `<root>/<session_id>/{session.json,chunks,trajectory.bin,masks,runs,ray_counts.pcvr}`
    /// into `<root>/<session_id>/maps/default/`.
    fn migrate_legacy_session_dir(sess_dir: &Path) -> Result<()> {
        let legacy_summary = sess_dir.join("session.json");
        let maps_dir = sess_dir.join("maps");
        if !legacy_summary.exists() || maps_dir.exists() {
            return Ok(());
        }
        let default_dir = maps_dir.join("default");
        fs::create_dir_all(&default_dir)?;
        for name in ["chunks", "trajectory.bin", "masks", "runs", "ray_counts.pcvr"] {
            let src = sess_dir.join(name);
            if src.exists() {
                fs::rename(&src, default_dir.join(name))?;
            }
        }
        let mut summary: SessionSummary = serde_json::from_slice(&fs::read(&legacy_summary)?)
            .with_context(|| format!("parsing legacy {}", legacy_summary.display()))?;
        summary.map_run_id = "default".into();
        summary.status = "done".into();
        if summary.source.is_none() {
            summary.source = Some("legacy".into());
        }
        let json = serde_json::to_vec_pretty(&summary)?;
        let tmp = default_dir.join("map.json.tmp");
        fs::write(&tmp, &json)?;
        fs::rename(&tmp, default_dir.join("map.json"))?;
        fs::remove_file(&legacy_summary)?;
        Ok(())
    }

    /// Load previously checkpointed map runs, trajectories, and `.pcvc` chunks from `root_dir`.
    /// Migrates any legacy top-level session directories once into `maps/default/`.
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
            if entry.file_name() == "exports" {
                continue;
            }
            Self::migrate_legacy_session_dir(&sess_dir)?;

            let maps_dir = sess_dir.join("maps");
            if !maps_dir.exists() {
                continue;
            }
            for me in fs::read_dir(&maps_dir)? {
                let me = me?;
                if !me.file_type()?.is_dir() {
                    continue;
                }
                let map_dir = me.path();
                let summary_path = map_dir.join("map.json");
                if !summary_path.exists() {
                    continue;
                }
                let mut summary: SessionSummary = serde_json::from_slice(&fs::read(&summary_path)?)
                    .with_context(|| format!("parsing {}", summary_path.display()))?;
                if summary.map_run_id.is_empty() {
                    summary.map_run_id = me.file_name().to_string_lossy().to_string();
                }
                let mut summary_dirty = false;
                if summary.status == "running" {
                    summary.status = "failed".into();
                    summary.error = Some("interrupted by server restart".into());
                    summary.closed = true;
                    summary_dirty = true;
                    let json = serde_json::to_vec_pretty(&summary)?;
                    let tmp = map_dir.join("map.json.tmp");
                    fs::write(&tmp, &json)?;
                    fs::rename(&tmp, &summary_path)?;
                }
                let sid = summary.session_id.clone();
                let mid = summary.map_run_id.clone();
                let traj_path = map_dir.join("trajectory.bin");
                let trajectory = if traj_path.exists() {
                    deserialize_trajectory(&fs::read(&traj_path)?)
                        .with_context(|| format!("parsing {}", traj_path.display()))?
                } else {
                    Vec::new()
                };
                let fused_spins: FxHashSet<u64> =
                    trajectory.iter().map(|p| p.spin_seq as u64).collect();
                let mut sess = SessionData {
                    summary,
                    chunks: FxHashMap::default(),
                    trajectory,
                    fused_spins,
                    trajectory_dirty: false,
                    summary_dirty,
                    masks: HashMap::new(),
                    default_mask_id: None,
                    labels: HashMap::new(),
                };
                let chunks_dir = map_dir.join("chunks");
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
                self.maps.insert(MapKey::new(sid, mid), sess);
            }
        }
        Ok(loaded_chunks)
    }
}

/// Write a batch of drained checkpoints to `root_dir` atomically (safe to run on `spawn_blocking`).
pub fn write_checkpoints_to_disk(root_dir: &Path, tasks: &[CheckpointTask]) -> Result<u64> {
    fs::create_dir_all(root_dir)?;
    let mut bytes_written = 0u64;
    for task in tasks {
        let map_dir = root_dir
            .join(&task.session_id)
            .join("maps")
            .join(&task.map_run_id);
        let chunks_dir = map_dir.join("chunks");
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
            let final_path = map_dir.join("map.json");
            let tmp_path = map_dir.join("map.json.tmp");
            fs::write(&tmp_path, &json)?;
            fs::rename(&tmp_path, &final_path)?;
            bytes_written += json.len() as u64;
        }

        if let Some(traj) = &task.trajectory {
            let final_path = map_dir.join("trajectory.bin");
            let tmp_path = map_dir.join("trajectory.bin.tmp");
            fs::write(&tmp_path, traj)?;
            fs::rename(&tmp_path, &final_path)?;
            bytes_written += traj.len() as u64;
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
        let r0 = store.fuse_placed_cloud("s1", "m1", 0, 1_000_000, [0.0; 3], [0.0, 0.0, 0.0, 1.0], &pts);
        assert!(!r0.skipped_duplicate);
        assert_eq!(r0.accepted_points, 1);

        // Re-fusing spin_seq 0 in memory must be skipped.
        let r0_dup =
            store.fuse_placed_cloud("s1", "m1", 0, 1_000_000, [0.0; 3], [0.0, 0.0, 0.0, 1.0], &pts);
        assert!(r0_dup.skipped_duplicate);
        assert_eq!(r0_dup.accepted_points, 0);

        // Checkpoint to disk, reload fresh store, and re-fuse spin_seq 0 -> still skipped!
        let tasks = store.drain_dirty_checkpoints();
        write_checkpoints_to_disk(tmp.path(), &tasks).unwrap();

        let mut reloaded =
            VoxelStore::new(DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS);
        reloaded.load_from_disk(tmp.path()).unwrap();
        let r0_after =
            reloaded.fuse_placed_cloud("s1", "m1", 0, 1_000_000, [0.0; 3], [0.0, 0.0, 0.0, 1.0], &pts);
        assert!(r0_after.skipped_duplicate);
        assert_eq!(reloaded.get_map("s1", "m1").unwrap().summary.point_batches, 1);

        // Next spin_seq 1 fuses normally.
        let r1 =
            reloaded.fuse_placed_cloud("s1", "m1", 1, 1_100_000, [0.0; 3], [0.0, 0.0, 0.0, 1.0], &pts);
        assert!(!r1.skipped_duplicate);
        assert_eq!(reloaded.get_map("s1", "m1").unwrap().summary.point_batches, 2);
    }

    #[test]
    fn first_spin_trajectory_v3_and_trim_round_trip() {
        let tmp = tempfile::tempdir().unwrap();
        let pack = |pts: &[(f32, f32, f32, f32)]| {
            let mut out = Vec::with_capacity(pts.len() * 16);
            for &(x, y, z, i) in pts {
                out.extend_from_slice(&x.to_le_bytes());
                out.extend_from_slice(&y.to_le_bytes());
                out.extend_from_slice(&z.to_le_bytes());
                out.extend_from_slice(&i.to_le_bytes());
            }
            out
        };

        let mut store =
            VoxelStore::new(DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS);
        let q = [0.0, 0.0, 0.0, 1.0];
        // Spin 10 creates voxel A; spin 20 hits voxel A again and creates voxel B; spin 30 creates voxel C.
        store.fuse_placed_cloud("t1", "m1", 10, 10_000_000, [1.0, 0.0, 0.0], q, &pack(&[(0.1, 0.1, 0.1, 80.0)]));
        store.fuse_placed_cloud(
            "t1",
            "m1",
            20,
            10_100_000,
            [2.0, 0.0, 0.0],
            q,
            &pack(&[(-0.9, 0.1, 0.1, 90.0), (-0.5, 0.5, 0.1, 120.0)]),
        );
        store.fuse_placed_cloud("t1", "m1", 30, 10_200_000, [3.0, 0.0, 0.0], q, &pack(&[(-1.2, 0.8, 0.1, 150.0)]));

        let key = ChunkKey { cx: 0, cy: 0, cz: 0 };
        let d = store
            .derive_chunk("t1", "m1", key, 3, &ObservationFilter::default(), None, ServeFormat::Q8ChunkV3)
            .unwrap();
        assert_eq!(d.point_count, 3);
        assert_eq!(d.payload.len(), 3 * 11);
        // Extract first_spin u32 LE from each 11-byte record.
        let spins: Vec<u32> = d
            .payload
            .chunks_exact(11)
            .map(|c| u32::from_le_bytes(c[7..11].try_into().unwrap()))
            .collect();
        assert_eq!(spins, vec![10, 20, 30]);

        // Coarse LOD takes min(first_spin) of contributing voxels.
        let d_coarse = store
            .derive_chunk("t1", "m1", key, 0, &ObservationFilter::default(), None, ServeFormat::Q8ChunkV3)
            .unwrap();
        assert!(d_coarse.point_count >= 1);
        let min_coarse_spin = d_coarse
            .payload
            .chunks_exact(11)
            .map(|c| u32::from_le_bytes(c[7..11].try_into().unwrap()))
            .min()
            .unwrap();
        assert_eq!(min_coarse_spin, 10);

        // Trim to [20, 25]: voxel A (first=10, last=20) & voxel B (20..20) survive; voxel C (30..30) excluded.
        assert!(store.set_trim("t1", "m1", Some(20), Some(25)));
        let d_trim = store
            .derive_chunk("t1", "m1", key, 3, &ObservationFilter::default(), None, ServeFormat::Q8ChunkV3)
            .unwrap();
        assert_eq!(d_trim.point_count, 2);

        // Persist & reload: trajectory + first_spin + trim all survive.
        let tasks = store.drain_dirty_checkpoints();
        write_checkpoints_to_disk(tmp.path(), &tasks).unwrap();

        let mut reloaded =
            VoxelStore::new(DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS);
        reloaded.load_from_disk(tmp.path()).unwrap();
        let sess = reloaded.get_map("t1", "m1").unwrap();
        assert_eq!(sess.trajectory.len(), 3);
        assert_eq!(sess.trajectory[0].spin_seq, 10);
        assert_eq!(sess.trajectory[2].tx, 3.0);
        assert_eq!(sess.summary.trim_min_spin, Some(20));
        assert_eq!(sess.summary.trim_max_spin, Some(25));
        assert_eq!(sess.chunks[&key].voxels[0].first_spin, 10);
        assert_eq!(sess.chunks[&key].voxels[0].last_spin, 20);
    }

    #[test]
    fn deserializes_legacy_pcvc_v1_chunk() {
        let mut buf = Vec::new();
        buf.extend_from_slice(CHUNK_MAGIC);
        buf.extend_from_slice(&1u32.to_le_bytes()); // v1
        buf.extend_from_slice(&5u32.to_le_bytes()); // opportunities
        buf.extend_from_slice(&1u32.to_le_bytes()); // count = 1
        buf.extend_from_slice(&42u32.to_le_bytes()); // local_key
        buf.extend_from_slice(&0.5f32.to_le_bytes());
        buf.extend_from_slice(&0.6f32.to_le_bytes());
        buf.extend_from_slice(&0.7f32.to_le_bytes());
        buf.extend_from_slice(&128.0f32.to_le_bytes());
        buf.extend_from_slice(&3u32.to_le_bytes()); // n
        buf.extend_from_slice(&1u32.to_le_bytes()); // o0

        let ch = Chunk::deserialize_checkpoint(ChunkKey { cx: 0, cy: 0, cz: 0 }, &buf).unwrap();
        assert_eq!(ch.voxels.len(), 1);
        assert_eq!(ch.voxels[0].first_spin, 0);
        assert_eq!(ch.voxels[0].last_spin, 0);
        assert_eq!(ch.voxels[0].n, 3);
    }

    #[test]
    fn out_of_order_crash_redelivery_leaves_no_hole() {
        let tmp = tempfile::tempdir().unwrap();
        let make_pt = |x: f32| {
            let mut b = Vec::with_capacity(16);
            b.extend_from_slice(&x.to_le_bytes());
            b.extend_from_slice(&0.5f32.to_le_bytes());
            b.extend_from_slice(&0.5f32.to_le_bytes());
            b.extend_from_slice(&80.0f32.to_le_bytes());
            b
        };

        // Phase 1: fuse spins 1..=5, checkpoint to disk, then fuse 6..=8 in memory and "crash".
        {
            let mut store = VoxelStore::new(2.0, 0.02, 4);
            for s in 1..=5u64 {
                store.fuse_placed_cloud("crash-walk", "live", s, s * 100_000, [s as f64, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0], &make_pt(0.1 * s as f32));
            }
            let tasks = store.drain_dirty_checkpoints();
            write_checkpoints_to_disk(tmp.path(), &tasks).unwrap();
        }

        // Phase 2: restart, reload checkpoint (has 1..=5). Broker delivers 9..=10 first,
        // then redelivers 6..=8 after ack_wait, plus duplicate 3.
        let mut reloaded = VoxelStore::new(2.0, 0.02, 4);
        reloaded.load_from_disk(tmp.path()).unwrap();

        for s in [9u64, 10, 6, 7, 8] {
            let res = reloaded.fuse_placed_cloud("crash-walk", "live", s, s * 100_000, [s as f64, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0], &make_pt(0.1 * s as f32));
            assert!(!res.skipped_duplicate, "uncheckpointed spin {s} must not be dropped");
        }
        // True duplicate (already checkpointed spin 3) must still be skipped.
        let dup = reloaded.fuse_placed_cloud("crash-walk", "live", 3, 300_000, [3.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0], &make_pt(0.3));
        assert!(dup.skipped_duplicate);

        let sess = reloaded.get_map("crash-walk", "live").unwrap();
        assert_eq!(sess.summary.point_batches, 10);
        assert_eq!(sess.summary.last_sequence, 10);
        let seqs: Vec<u32> = sess.trajectory.iter().map(|p| p.spin_seq).collect();
        assert_eq!(seqs, vec![1, 2, 3, 4, 5, 6, 7, 8, 9, 10]);
    }

    #[test]
    fn legacy_layout_migrates_to_maps_default_and_multiple_maps_coexist() {
        let tmp = tempfile::tempdir().unwrap();
        let sess_dir = tmp.path().join("walk-legacy");
        fs::create_dir_all(sess_dir.join("chunks")).unwrap();
        let legacy_json = serde_json::json!({
            "sessionId": "walk-legacy",
            "publisherId": "pcv-mapper",
            "startedAt": "2026-12-23T00:00:00Z",
            "lastSeenAt": "2026-12-23T00:02:00Z",
            "closed": true,
            "pointBatches": 1,
            "totalPoints": 1,
            "lastSequence": 0,
            "lastPoseSequence": 0
        });
        fs::write(sess_dir.join("session.json"), serde_json::to_vec(&legacy_json).unwrap()).unwrap();

        let mut store = VoxelStore::new(DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS);
        store.load_from_disk(tmp.path()).unwrap();

        assert!(!sess_dir.join("session.json").exists());
        assert!(sess_dir.join("maps/default/map.json").exists());
        let def = store.get_map("walk-legacy", "default").unwrap();
        assert_eq!(def.summary.status, "done");
        assert_eq!(store.default_map_run_id("walk-legacy").as_deref(), Some("default"));

        // Start a second map run on the same capture; while running, default stays "default".
        store.on_map_run_start("walk-legacy", "map-2", Some(0.10), Some(2), Some(false), Some(false), Some("refine".into()));
        assert_eq!(store.default_map_run_id("walk-legacy").as_deref(), Some("default"));

        // Fuse its spin and mark done -> default advances to "map-2".
        let mut pts = Vec::new();
        for v in [0.5f32, 0.5, 0.5, 100.0] {
            pts.extend_from_slice(&v.to_le_bytes());
        }
        store.fuse_placed_cloud("walk-legacy", "map-2", 0, 1_000_000, [0.0; 3], [0.0, 0.0, 0.0, 1.0], &pts);
        assert!(store.on_map_run_done("walk-legacy", "map-2", 1, false, None));
        assert_eq!(store.default_map_run_id("walk-legacy").as_deref(), Some("map-2"));
    }

    #[test]
    fn derive_chunk_and_derive_chunk_labels_align_at_finest_and_coarse_lods() {
        let mut store =
            VoxelStore::new(DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS);
        let mut pts = Vec::new();
        // Three well-separated voxels inside chunk (0,0,0) so they occupy distinct coarse cells too.
        for &(x, y, z) in &[(0.10f32, 0.10, 0.10), (0.90, 0.10, 0.10), (1.70, 0.90, 0.10)] {
            for v in [x, y, z, 100.0f32] {
                pts.extend_from_slice(&v.to_le_bytes());
            }
        }
        store.fuse_placed_cloud("s-lbl", "m1", 0, 1_000_000, [0.0; 3], [0.0, 0.0, 0.0, 1.0], &pts);
        let ck = ChunkKey { cx: 0, cy: 0, cz: 0 };

        // Assign distinct labels (1, 2, 3) to each voxel and remember each voxel's (x, y, z) -> label.
        let mut labels = VoxelLabels::new(crate::labels::default_plane_classes());
        let sess = store.get_map_mut("s-lbl", "m1").unwrap();
        let ch = sess.chunks.get(&ck).unwrap();
        assert_eq!(ch.voxels.len(), 3);
        let mut expected_pts: Vec<(f32, f32, f32, u16)> = Vec::new();
        for (i, v) in ch.voxels.iter().enumerate() {
            let lid = (i + 1) as u16;
            labels.set(ck, v.local_key, lid);
            let (vx, vy, vz, _) = v.mean();
            expected_pts.push((vx as f32, vy as f32, vz as f32, lid));
        }
        sess.labels.insert("planes-1".into(), labels);

        // Finest LOD (level 3) and coarse LOD (level 0): label[i] must match point[i]'s coordinates.
        for level in [3u8, 0u8] {
            let dc = store
                .derive_chunk("s-lbl", "m1", ck, level, &ObservationFilter::default(), None, ServeFormat::XyzRgbIV1)
                .unwrap();
            let dl = store
                .derive_chunk_labels("s-lbl", "m1", ck, level, &ObservationFilter::default(), "planes-1")
                .unwrap();
            assert_eq!(dc.point_count, 3, "LOD {level} unexpected point count");
            assert_eq!(dc.point_count, dl.point_count, "LOD {level} point count mismatch");
            assert_eq!(dl.payload.len(), dc.point_count * 2, "LOD {level} payload size mismatch");
            let ids: Vec<u16> = dl
                .payload
                .chunks_exact(2)
                .map(|c| u16::from_le_bytes([c[0], c[1]]))
                .collect();
            for (idx, pt_bytes) in dc.payload.chunks_exact(18).enumerate() {
                let px = f32::from_le_bytes(pt_bytes[0..4].try_into().unwrap());
                let py = f32::from_le_bytes(pt_bytes[4..8].try_into().unwrap());
                let pz = f32::from_le_bytes(pt_bytes[8..12].try_into().unwrap());
                let expected_lid = expected_pts
                    .iter()
                    .find(|&&(vx, vy, vz, _)| (px - vx).abs() < 1e-3 && (py - vy).abs() < 1e-3 && (pz - vz).abs() < 1e-3)
                    .map(|&(_, _, _, lid)| lid)
                    .unwrap_or_else(|| panic!("LOD {level} point {idx} ({px},{py},{pz}) matched no input voxel"));
                assert_eq!(
                    ids[idx], expected_lid,
                    "LOD {level} positional label mismatch at point {idx} ({px},{py},{pz})"
                );
            }
        }
    }
}
