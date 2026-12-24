//! Chunk-indexed voxel label storage (`.pcvl`), semantic class palettes, and
//! RANSAC + PCA plane segmentation (`Floor`, `Wall`, `Ceiling`, `Plane`).

use std::collections::HashMap;
use std::fs::{self, File};
use std::io::{BufReader, BufWriter, Read, Write};
use std::path::Path;

use anyhow::{bail, Context, Result};
use serde::{Deserialize, Serialize};

use crate::mask::VoxelMask;
use crate::store::{ChunkKey, SessionData};

const PCVL_MAGIC: &[u8; 4] = b"PCVL";
const PCVL_VERSION: u32 = 1;

pub const LABEL_UNLABELED: u16 = 0;
pub const LABEL_FLOOR: u16 = 1;
pub const LABEL_WALL: u16 = 2;
pub const LABEL_CEILING: u16 = 3;
pub const LABEL_OTHER_PLANE: u16 = 4;

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct LabelClass {
    pub id: u16,
    pub name: String,
    pub color: [u8; 3],
}

pub fn default_plane_classes() -> Vec<LabelClass> {
    vec![
        LabelClass {
            id: LABEL_UNLABELED,
            name: "Unlabeled".into(),
            color: [100, 116, 139],
        },
        LabelClass {
            id: LABEL_FLOOR,
            name: "Floor".into(),
            color: [34, 197, 94],
        },
        LabelClass {
            id: LABEL_WALL,
            name: "Wall".into(),
            color: [59, 130, 246],
        },
        LabelClass {
            id: LABEL_CEILING,
            name: "Ceiling".into(),
            color: [245, 158, 11],
        },
        LabelClass {
            id: LABEL_OTHER_PLANE,
            name: "Plane".into(),
            color: [168, 85, 247],
        },
    ]
}

/// Chunk-indexed per-voxel `u16` semantic/instance label map.
/// Missing entries default to `0` (`LABEL_UNLABELED`).
#[derive(Debug, Clone, Default)]
pub struct VoxelLabels {
    pub chunks: HashMap<ChunkKey, HashMap<u32, u16>>,
    pub classes: Vec<LabelClass>,
}

impl VoxelLabels {
    pub fn new(classes: Vec<LabelClass>) -> Self {
        Self {
            chunks: HashMap::new(),
            classes,
        }
    }

    #[inline]
    pub fn get(&self, key: &ChunkKey, local_key: u32) -> u16 {
        self.chunks
            .get(key)
            .and_then(|m| m.get(&local_key).copied())
            .unwrap_or(LABEL_UNLABELED)
    }

    #[inline]
    pub fn set(&mut self, key: ChunkKey, local_key: u32, label: u16) {
        if label == LABEL_UNLABELED {
            return;
        }
        self.chunks.entry(key).or_default().insert(local_key, label);
    }

    pub fn labeled_count(&self) -> usize {
        self.chunks.values().map(|m| m.len()).sum()
    }

    pub fn save_to_file(&self, path: &Path) -> Result<()> {
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)?;
        }
        let tmp = path.with_extension("pcvl.tmp");
        let f = File::create(&tmp).with_context(|| format!("create {}", tmp.display()))?;
        let mut w = BufWriter::new(f);
        w.write_all(PCVL_MAGIC)?;
        w.write_all(&PCVL_VERSION.to_le_bytes())?;
        w.write_all(&(self.chunks.len() as u32).to_le_bytes())?;
        for (ck, entries) in &self.chunks {
            w.write_all(&ck.cx.to_le_bytes())?;
            w.write_all(&ck.cy.to_le_bytes())?;
            w.write_all(&ck.cz.to_le_bytes())?;
            w.write_all(&(entries.len() as u32).to_le_bytes())?;
            for (&lk, &lbl) in entries {
                w.write_all(&lk.to_le_bytes())?;
                w.write_all(&lbl.to_le_bytes())?;
            }
        }
        w.flush()?;
        drop(w);
        fs::rename(&tmp, path)?;

        let meta_path = path.with_extension("json");
        let meta_tmp = path.with_extension("json.tmp");
        fs::write(&meta_tmp, serde_json::to_vec_pretty(&self.classes)?)?;
        fs::rename(&meta_tmp, &meta_path)?;
        Ok(())
    }

    pub fn load_from_file(path: &Path) -> Result<Self> {
        let f = File::open(path).with_context(|| format!("open {}", path.display()))?;
        let mut r = BufReader::new(f);
        let mut hdr = [0u8; 12];
        r.read_exact(&mut hdr)?;
        if &hdr[0..4] != PCVL_MAGIC {
            bail!("invalid PCVL magic in {}", path.display());
        }
        let ver = u32::from_le_bytes(hdr[4..8].try_into().unwrap());
        if ver != PCVL_VERSION {
            bail!("unsupported PCVL version {ver} in {}", path.display());
        }
        let chunk_count = u32::from_le_bytes(hdr[8..12].try_into().unwrap()) as usize;
        let mut chunks = HashMap::with_capacity(chunk_count);
        let mut ch_hdr = [0u8; 16];
        let mut ent = [0u8; 6];
        for _ in 0..chunk_count {
            r.read_exact(&mut ch_hdr)?;
            let cx = i32::from_le_bytes(ch_hdr[0..4].try_into().unwrap());
            let cy = i32::from_le_bytes(ch_hdr[4..8].try_into().unwrap());
            let cz = i32::from_le_bytes(ch_hdr[8..12].try_into().unwrap());
            let entry_count = u32::from_le_bytes(ch_hdr[12..16].try_into().unwrap()) as usize;
            let mut map = HashMap::with_capacity(entry_count);
            for _ in 0..entry_count {
                r.read_exact(&mut ent)?;
                let lk = u32::from_le_bytes(ent[0..4].try_into().unwrap());
                let lbl = u16::from_le_bytes(ent[4..6].try_into().unwrap());
                map.insert(lk, lbl);
            }
            chunks.insert(ChunkKey { cx, cy, cz }, map);
        }

        let meta_path = path.with_extension("json");
        let classes = if meta_path.is_file() {
            serde_json::from_slice(&fs::read(&meta_path)?)?
        } else {
            default_plane_classes()
        };
        Ok(Self { chunks, classes })
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PlaneGeometry {
    pub plane_index: usize,
    pub label_id: u16,
    pub semantic: String,
    pub normal: [f64; 3],
    pub centroid: [f64; 3],
    pub d: f64,
    pub inlier_count: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PlaneSegmentSummary {
    pub total_voxels: usize,
    pub labeled_voxels: usize,
    pub unlabeled_voxels: usize,
    pub planes_found: usize,
    pub floor_voxels: usize,
    pub wall_voxels: usize,
    pub ceiling_voxels: usize,
    pub other_plane_voxels: usize,
    pub classes: Vec<LabelClass>,
    pub planes: Vec<PlaneGeometry>,
}

#[inline]
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Eigenvector for the smallest eigenvalue plus normalized curvature `λ_min / (λ0 + λ1 + λ2)`
/// of a symmetric 3×3 covariance matrix via cyclic Jacobi rotations.
fn smallest_eigenvector_and_curvature_3x3(mut a: [[f64; 3]; 3]) -> ([f64; 3], f64) {
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..20 {
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            let apq = a[p][q];
            if apq.abs() < 1e-15 {
                continue;
            }
            let tau = (a[q][q] - a[p][p]) / (2.0 * apq);
            let t = if tau >= 0.0 {
                1.0 / (tau + (1.0 + tau * tau).sqrt())
            } else {
                -1.0 / (-tau + (1.0 + tau * tau).sqrt())
            };
            let c = 1.0 / (1.0 + t * t).sqrt();
            let s = t * c;

            let app = a[p][p] - t * apq;
            let aqq = a[q][q] + t * apq;
            a[p][p] = app;
            a[q][q] = aqq;
            a[p][q] = 0.0;
            a[q][p] = 0.0;

            for r in 0..3 {
                if r != p && r != q {
                    let arp = a[r][p];
                    let arq = a[r][q];
                    a[r][p] = c * arp - s * arq;
                    a[p][r] = a[r][p];
                    a[r][q] = s * arp + c * arq;
                    a[q][r] = a[r][q];
                }
            }
            for r in 0..3 {
                let vrp = v[r][p];
                let vrq = v[r][q];
                v[r][p] = c * vrp - s * vrq;
                v[r][q] = s * vrp + c * vrq;
            }
        }
    }
    let l0 = a[0][0].max(0.0);
    let l1 = a[1][1].max(0.0);
    let l2 = a[2][2].max(0.0);
    let mut min_idx = 0;
    let mut min_val = l0;
    if l1 < min_val {
        min_idx = 1;
        min_val = l1;
    }
    if l2 < min_val {
        min_idx = 2;
        min_val = l2;
    }
    let sum = l0 + l1 + l2;
    let curvature = if sum > 1e-12 { min_val / sum } else { 1.0 };
    let n = [v[0][min_idx], v[1][min_idx], v[2][min_idx]];
    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-12);
    ([n[0] / len, n[1] / len, n[2] / len], curvature)
}

fn refine_plane_pca(pts: &[[f32; 3]], inliers: &[usize]) -> ([f64; 3], [f64; 3], f64) {
    let mut cx = 0.0f64;
    let mut cy = 0.0f64;
    let mut cz = 0.0f64;
    for &idx in inliers {
        let p = pts[idx];
        cx += p[0] as f64;
        cy += p[1] as f64;
        cz += p[2] as f64;
    }
    let inv = 1.0 / (inliers.len().max(1) as f64);
    let centroid = [cx * inv, cy * inv, cz * inv];

    let mut cov = [[0.0f64; 3]; 3];
    for &idx in inliers {
        let p = pts[idx];
        let dx = p[0] as f64 - centroid[0];
        let dy = p[1] as f64 - centroid[1];
        let dz = p[2] as f64 - centroid[2];
        cov[0][0] += dx * dx;
        cov[0][1] += dx * dy;
        cov[0][2] += dx * dz;
        cov[1][1] += dy * dy;
        cov[1][2] += dy * dz;
        cov[2][2] += dz * dz;
    }
    cov[1][0] = cov[0][1];
    cov[2][0] = cov[0][2];
    cov[2][1] = cov[1][2];

    let (mut normal, _) = smallest_eigenvector_and_curvature_3x3(cov);
    // Canonicalize normal orientation so nz >= 0 (or nx >= 0 for vertical walls).
    if normal[2] < -1e-6 || (normal[2].abs() <= 1e-6 && normal[0] < 0.0) {
        normal = [-normal[0], -normal[1], -normal[2]];
    }
    let d = -dot(normal, centroid);
    (normal, centroid, d)
}

#[inline]
fn cell_key(p: [f32; 3], inv_cell: f32) -> (i32, i32, i32) {
    (
        (p[0] * inv_cell).floor() as i32,
        (p[1] * inv_cell).floor() as i32,
        (p[2] * inv_cell).floor() as i32,
    )
}

/// Normal-guided voxel region growing plane segmentation over surviving voxels of `session`.
///
/// 1. Estimates local surface normal + curvature via 3×3 PCA over each voxel's `normal_radius_m`
///    spatial neighborhood (parallelized across CPU cores).
/// 2. Seeds planar regions from the lowest-curvature (flattest) voxels and grows via BFS across
///    spatially adjacent voxels agreeing on both normal angle (`<= angle_tol_deg`) and plane
///    distance (`<= distance_m`).
/// 3. Classifies each planar patch using normal orientation + local 1 m² XY column Z-envelope:
///    lowest horizontal patches -> Floor, highest -> Ceiling, mid-height horizontal / sloped ->
///    Plane, vertical patches with >= 0.4 m vertical extent -> Wall.
pub fn segment_planes(
    session: &SessionData,
    parent_mask: Option<&VoxelMask>,
    distance_m: f64,
    angle_tol_deg: f64,
    normal_radius_m: f64,
    min_inliers: usize,
    vertical_tol_deg: f64,
) -> (VoxelLabels, PlaneSegmentSummary) {
    let classes = default_plane_classes();
    let mut labels = VoxelLabels::new(classes.clone());

    let mut meta: Vec<(ChunkKey, u32)> = Vec::new();
    let mut pts: Vec<[f32; 3]> = Vec::new();
    for (&ck, ch) in &session.chunks {
        let masked_set = parent_mask.and_then(|m| m.chunks.get(&ck));
        for v in &ch.voxels {
            if !session.passes_trim(v) {
                continue;
            }
            if masked_set.is_some_and(|s| s.contains(&v.local_key)) {
                continue;
            }
            let (x, y, z, _) = v.mean();
            meta.push((ck, v.local_key));
            pts.push([x as f32, y as f32, z as f32]);
        }
    }

    let total_voxels = pts.len();
    if total_voxels < min_inliers.max(6) {
        return (
            labels,
            PlaneSegmentSummary {
                total_voxels,
                labeled_voxels: 0,
                unlabeled_voxels: total_voxels,
                planes_found: 0,
                floor_voxels: 0,
                wall_voxels: 0,
                ceiling_voxels: 0,
                other_plane_voxels: 0,
                classes,
                planes: Vec::new(),
            },
        );
    }

    // Build spatial hash grid for fast O(1) 3×3×3 neighborhood lookup.
    let radius = normal_radius_m.clamp(0.06, 0.50) as f32;
    let radius_sq = radius * radius;
    let cell_m = radius.max(0.06);
    let inv_cell = 1.0 / cell_m;

    let mut grid: HashMap<(i32, i32, i32), Vec<u32>> = HashMap::with_capacity(total_voxels / 4);
    // Also build 1 m² XY column Z-envelopes so Floor / Ceiling / mid-height Plane
    // classification handles varying room heights and ignores tables/counters.
    let mut xy_env: HashMap<(i32, i32), (f32, f32)> = HashMap::with_capacity(total_voxels / 64);
    for (idx, &p) in pts.iter().enumerate() {
        grid.entry(cell_key(p, inv_cell)).or_default().push(idx as u32);
        let col = (p[0].floor() as i32, p[1].floor() as i32);
        xy_env
            .entry(col)
            .and_modify(|e| {
                if p[2] < e.0 {
                    e.0 = p[2];
                }
                if p[2] > e.1 {
                    e.1 = p[2];
                }
            })
            .or_insert((p[2], p[2]));
    }

    // Step 1: Parallel local PCA normal + curvature estimation.
    let mut normals: Vec<[f32; 3]> = vec![[0.0, 0.0, 0.0]; total_voxels];
    let mut curvatures: Vec<f32> = vec![1.0; total_voxels];
    let n_threads = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(4)
        .clamp(1, 8);
    let chunk_len = (total_voxels + n_threads - 1) / n_threads;

    std::thread::scope(|s| {
        let pts_ref = &pts;
        let grid_ref = &grid;
        let mut n_chunks = normals.chunks_mut(chunk_len.max(1));
        let mut c_chunks = curvatures.chunks_mut(chunk_len.max(1));
        for t in 0..n_threads {
            let Some(n_out) = n_chunks.next() else { break };
            let Some(c_out) = c_chunks.next() else { break };
            let start = t * chunk_len;
            s.spawn(move || {
                let mut nbr_buf: Vec<[f32; 3]> = Vec::with_capacity(64);
                for local_i in 0..n_out.len() {
                    let i = start + local_i;
                    let p = pts_ref[i];
                    let (gx, gy, gz) = cell_key(p, inv_cell);
                    nbr_buf.clear();
                    for dx in -1..=1 {
                        for dy in -1..=1 {
                            for dz in -1..=1 {
                                if let Some(bucket) = grid_ref.get(&(gx + dx, gy + dy, gz + dz)) {
                                    for &j in bucket {
                                        let q = pts_ref[j as usize];
                                        let rx = q[0] - p[0];
                                        let ry = q[1] - p[1];
                                        let rz = q[2] - p[2];
                                        if rx * rx + ry * ry + rz * rz <= radius_sq {
                                            nbr_buf.push(q);
                                        }
                                    }
                                }
                            }
                        }
                    }
                    if nbr_buf.len() < 6 {
                        continue;
                    }
                    let inv = 1.0 / (nbr_buf.len() as f64);
                    let mut mx = 0.0f64;
                    let mut my = 0.0f64;
                    let mut mz = 0.0f64;
                    for q in &nbr_buf {
                        mx += q[0] as f64;
                        my += q[1] as f64;
                        mz += q[2] as f64;
                    }
                    mx *= inv;
                    my *= inv;
                    mz *= inv;

                    let mut cov = [[0.0f64; 3]; 3];
                    for q in &nbr_buf {
                        let rx = q[0] as f64 - mx;
                        let ry = q[1] as f64 - my;
                        let rz = q[2] as f64 - mz;
                        cov[0][0] += rx * rx;
                        cov[0][1] += rx * ry;
                        cov[0][2] += rx * rz;
                        cov[1][1] += ry * ry;
                        cov[1][2] += ry * rz;
                        cov[2][2] += rz * rz;
                    }
                    cov[1][0] = cov[0][1];
                    cov[2][0] = cov[0][2];
                    cov[2][1] = cov[1][2];

                    let (n, curv) = smallest_eigenvector_and_curvature_3x3(cov);
                    n_out[local_i] = [n[0] as f32, n[1] as f32, n[2] as f32];
                    c_out[local_i] = curv as f32;
                }
            });
        }
    });

    // Step 2: Curvature-ordered normal-guided region growing.
    let cos_angle = angle_tol_deg.clamp(3.0, 45.0).to_radians().cos() as f32;
    let dist_f32 = distance_m.clamp(0.01, 0.50) as f32;
    let grow_radius_sq = (radius * 1.15) * (radius * 1.15);
    let seed_curv_max: f32 = 0.06;

    let mut order: Vec<usize> = (0..total_voxels)
        .filter(|&i| curvatures[i] <= seed_curv_max)
        .collect();
    order.sort_unstable_by(|&a, &b| {
        curvatures[a]
            .total_cmp(&curvatures[b])
            .then_with(|| a.cmp(&b))
    });

    let mut assigned = vec![false; total_voxels];
    let mut seed_tried = vec![false; total_voxels];
    let mut queue: Vec<usize> = Vec::with_capacity(4096);
    let mut region: Vec<usize> = Vec::with_capacity(4096);

    struct CandidatePlane {
        inliers: Vec<usize>,
        normal: [f64; 3],
        centroid: [f64; 3],
        d: f64,
        z_min: f32,
        z_max: f32,
    }
    let mut candidates: Vec<CandidatePlane> = Vec::new();

    for seed in order {
        if assigned[seed] || seed_tried[seed] {
            continue;
        }
        queue.clear();
        region.clear();

        let mut rn = normals[seed];
        let sp = pts[seed];
        let mut rd = -(rn[0] * sp[0] + rn[1] * sp[1] + rn[2] * sp[2]);
        let mut next_refit = 32usize;

        assigned[seed] = true;
        seed_tried[seed] = true;
        queue.push(seed);
        region.push(seed);

        let mut q_head = 0usize;
        while q_head < queue.len() {
            let u = queue[q_head];
            q_head += 1;
            let pu = pts[u];
            let (gx, gy, gz) = cell_key(pu, inv_cell);

            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if let Some(bucket) = grid.get(&(gx + dx, gy + dy, gz + dz)) {
                            for &v_u32 in bucket {
                                let v = v_u32 as usize;
                                if assigned[v] {
                                    continue;
                                }
                                let pv = pts[v];
                                let rx = pv[0] - pu[0];
                                let ry = pv[1] - pu[1];
                                let rz = pv[2] - pu[2];
                                if rx * rx + ry * ry + rz * rz > grow_radius_sq {
                                    continue;
                                }
                                let nv = normals[v];
                                let align = (nv[0] * rn[0] + nv[1] * rn[1] + nv[2] * rn[2]).abs();
                                if align < cos_angle {
                                    continue;
                                }
                                let pdist = (rn[0] * pv[0] + rn[1] * pv[1] + rn[2] * pv[2] + rd).abs();
                                if pdist > dist_f32 {
                                    continue;
                                }
                                assigned[v] = true;
                                seed_tried[v] = true;
                                region.push(v);
                                // Only smooth interior voxels propagate the BFS frontier so
                                // noisy corner voxels cannot leak around a 90° bend.
                                if curvatures[v] <= seed_curv_max {
                                    queue.push(v);
                                }
                                if region.len() == next_refit {
                                    let (ref_n, _, ref_d) = refine_plane_pca(&pts, &region);
                                    rn = [ref_n[0] as f32, ref_n[1] as f32, ref_n[2] as f32];
                                    rd = ref_d as f32;
                                    next_refit = (next_refit * 4).min(region.len() + 4096);
                                }
                            }
                        }
                    }
                }
            }
        }

        if region.len() < min_inliers {
            // Release tiny patches so an adjacent large plane can still claim boundary points,
            // while `seed_tried` prevents re-seeding the exact same small cluster.
            for &idx in &region {
                assigned[idx] = false;
            }
            continue;
        }

        let (ref_n, centroid, ref_d) = refine_plane_pca(&pts, &region);
        let mut z_min = f32::INFINITY;
        let mut z_max = f32::NEG_INFINITY;
        for &idx in &region {
            let z = pts[idx][2];
            if z < z_min {
                z_min = z;
            }
            if z > z_max {
                z_max = z;
            }
        }
        candidates.push(CandidatePlane {
            inliers: region.clone(),
            normal: ref_n,
            centroid,
            d: ref_d,
            z_min,
            z_max,
        });
    }

    // Sort planes largest-first so plane_index 0..N is deterministic and readable.
    candidates.sort_by(|a, b| b.inliers.len().cmp(&a.inliers.len()));

    // Step 3: Semantic classification using normal orientation + local XY Z-envelope.
    let tol_rad = vertical_tol_deg.clamp(1.0, 45.0).to_radians();
    let horiz_nz_min = tol_rad.cos();
    let vert_nz_max = tol_rad.sin();
    let floor_ceil_margin_m: f32 = 0.35;
    let min_wall_height_m: f32 = 0.40;

    let mut planes = Vec::with_capacity(candidates.len());
    let mut floor_voxels = 0usize;
    let mut wall_voxels = 0usize;
    let mut ceiling_voxels = 0usize;
    let mut other_plane_voxels = 0usize;

    let mut above_floor_buf: Vec<f32> = Vec::new();
    let mut below_ceil_buf: Vec<f32> = Vec::new();

    for (plane_index, cand) in candidates.into_iter().enumerate() {
        let abs_nz = cand.normal[2].abs();
        let (label_id, semantic) = if abs_nz >= horiz_nz_min {
            above_floor_buf.clear();
            below_ceil_buf.clear();
            for &idx in &cand.inliers {
                let p = pts[idx];
                let col = (p[0].floor() as i32, p[1].floor() as i32);
                if let Some(&(cmin, cmax)) = xy_env.get(&col) {
                    above_floor_buf.push(p[2] - cmin);
                    below_ceil_buf.push(cmax - p[2]);
                }
            }
            let mid = above_floor_buf.len() / 2;
            let med_above_floor = if above_floor_buf.is_empty() {
                f32::INFINITY
            } else {
                *above_floor_buf
                    .select_nth_unstable_by(mid, |a, b| a.total_cmp(b))
                    .1
            };
            let med_below_ceil = if below_ceil_buf.is_empty() {
                f32::INFINITY
            } else {
                *below_ceil_buf
                    .select_nth_unstable_by(mid, |a, b| a.total_cmp(b))
                    .1
            };

            if med_above_floor <= floor_ceil_margin_m && med_above_floor <= med_below_ceil {
                floor_voxels += cand.inliers.len();
                (LABEL_FLOOR, "floor".to_string())
            } else if med_below_ceil <= floor_ceil_margin_m {
                ceiling_voxels += cand.inliers.len();
                (LABEL_CEILING, "ceiling".to_string())
            } else {
                other_plane_voxels += cand.inliers.len();
                (LABEL_OTHER_PLANE, "plane".to_string())
            }
        } else if abs_nz <= vert_nz_max && (cand.z_max - cand.z_min) >= min_wall_height_m {
            wall_voxels += cand.inliers.len();
            (LABEL_WALL, "wall".to_string())
        } else {
            other_plane_voxels += cand.inliers.len();
            (LABEL_OTHER_PLANE, "plane".to_string())
        };

        for &idx in &cand.inliers {
            let (ck, lk) = meta[idx];
            labels.set(ck, lk, label_id);
        }

        planes.push(PlaneGeometry {
            plane_index,
            label_id,
            semantic,
            normal: cand.normal,
            centroid: cand.centroid,
            d: cand.d,
            inlier_count: cand.inliers.len(),
        });
    }

    let labeled_voxels = floor_voxels + wall_voxels + ceiling_voxels + other_plane_voxels;
    let summary = PlaneSegmentSummary {
        total_voxels,
        labeled_voxels,
        unlabeled_voxels: total_voxels.saturating_sub(labeled_voxels),
        planes_found: planes.len(),
        floor_voxels,
        wall_voxels,
        ceiling_voxels,
        other_plane_voxels,
        classes,
        planes,
    };
    (labels, summary)
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClusterGeometry {
    pub cluster_id: u16,
    pub voxel_count: usize,
    pub centroid: [f64; 3],
    pub bbox_min: [f32; 3],
    pub bbox_max: [f32; 3],
    pub size_m: [f32; 3],
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClusterSegmentSummary {
    pub total_voxels: usize,
    pub structural_excluded: usize,
    pub margin_excluded: usize,
    pub clustered_voxels: usize,
    pub noise_voxels: usize,
    pub clusters_found: usize,
    pub classes: Vec<LabelClass>,
    pub clusters: Vec<ClusterGeometry>,
}

/// 16-slot GPU palette for object clustering: slot 0 is muted slate for Background/Structure/Noise,
/// slots 1..15 are 15 high-contrast colors cycled via `1 + ((cluster_id - 1) % 15)` in the shader.
pub fn default_cluster_classes() -> Vec<LabelClass> {
    let palette: [(u16, &str, [u8; 3]); 16] = [
        (0, "Background", [71, 85, 105]),
        (1, "Cluster 1", [239, 68, 68]),    // red
        (2, "Cluster 2", [34, 197, 94]),    // emerald
        (3, "Cluster 3", [59, 130, 246]),   // blue
        (4, "Cluster 4", [245, 158, 11]),   // amber
        (5, "Cluster 5", [168, 85, 247]),   // purple
        (6, "Cluster 6", [6, 182, 212]),    // cyan
        (7, "Cluster 7", [236, 72, 153]),   // pink
        (8, "Cluster 8", [132, 204, 22]),   // lime
        (9, "Cluster 9", [249, 115, 22]),   // orange
        (10, "Cluster 10", [20, 184, 166]), // teal
        (11, "Cluster 11", [99, 102, 241]), // indigo
        (12, "Cluster 12", [234, 179, 8]),  // yellow
        (13, "Cluster 13", [244, 63, 94]),  // rose
        (14, "Cluster 14", [14, 165, 233]), // sky
        (15, "Cluster 15", [217, 70, 239]), // fuchsia
    ];
    palette
        .into_iter()
        .map(|(id, name, color)| LabelClass {
            id,
            name: name.into(),
            color,
        })
        .collect()
}

/// DBSCAN object clustering over non-structural voxels.
///
/// When `parent_labels` (e.g. from `planes`) is provided, voxels labeled `Floor (1)`, `Wall (2)`,
/// or `Ceiling (3)` are excluded — along with any remaining voxel within `plane_margin_m` of a
/// structural voxel so floor/baseboard contact skirts cannot bridge separate objects.
/// Mid-height `Plane (4)` voxels (e.g. tabletops) are kept so furniture stays intact.
pub fn segment_clusters(
    session: &SessionData,
    parent_mask: Option<&VoxelMask>,
    parent_labels: Option<&VoxelLabels>,
    eps_m: f64,
    min_neighbors: usize,
    min_cluster_voxels: usize,
    plane_margin_m: f64,
) -> (VoxelLabels, ClusterSegmentSummary) {
    let classes = default_cluster_classes();
    let mut labels = VoxelLabels::new(classes.clone());

    let mut total_voxels = 0usize;
    let mut struct_pts: Vec<[f32; 3]> = Vec::new();
    let mut raw_cand_meta: Vec<(ChunkKey, u32)> = Vec::new();
    let mut raw_cand_pts: Vec<[f32; 3]> = Vec::new();

    for (&ck, ch) in &session.chunks {
        let masked_set = parent_mask.and_then(|m| m.chunks.get(&ck));
        let lbl_map = parent_labels.and_then(|l| l.chunks.get(&ck));
        for v in &ch.voxels {
            if !session.passes_trim(v) {
                continue;
            }
            if masked_set.is_some_and(|s| s.contains(&v.local_key)) {
                continue;
            }
            total_voxels += 1;
            let (x, y, z, _) = v.mean();
            let p = [x as f32, y as f32, z as f32];
            let pl = lbl_map.and_then(|m| m.get(&v.local_key)).copied().unwrap_or(LABEL_UNLABELED);
            if pl == LABEL_FLOOR || pl == LABEL_WALL || pl == LABEL_CEILING {
                struct_pts.push(p);
            } else {
                raw_cand_meta.push((ck, v.local_key));
                raw_cand_pts.push(p);
            }
        }
    }

    let structural_excluded = struct_pts.len();

    // Optional contact-margin dilation around structural surfaces to sever floor/wall bridges.
    let (cand_pts, cand_meta, margin_excluded) = if plane_margin_m > 1e-4 && !struct_pts.is_empty() {
        let margin = plane_margin_m.clamp(0.01, 0.50) as f32;
        let margin_sq = margin * margin;
        let inv_m = 1.0 / margin;
        let mut s_grid: HashMap<(i32, i32, i32), Vec<u32>> =
            HashMap::with_capacity(struct_pts.len() / 4);
        for (idx, &p) in struct_pts.iter().enumerate() {
            s_grid.entry(cell_key(p, inv_m)).or_default().push(idx as u32);
        }

        let mut kept_pts = Vec::with_capacity(raw_cand_pts.len());
        let mut kept_meta = Vec::with_capacity(raw_cand_meta.len());
        let mut excluded = 0usize;
        for (i, &p) in raw_cand_pts.iter().enumerate() {
            let (gx, gy, gz) = cell_key(p, inv_m);
            let mut near_struct = false;
            'outer: for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if let Some(bucket) = s_grid.get(&(gx + dx, gy + dy, gz + dz)) {
                            for &j in bucket {
                                let q = struct_pts[j as usize];
                                let rx = q[0] - p[0];
                                let ry = q[1] - p[1];
                                let rz = q[2] - p[2];
                                if rx * rx + ry * ry + rz * rz <= margin_sq {
                                    near_struct = true;
                                    break 'outer;
                                }
                            }
                        }
                    }
                }
            }
            if near_struct {
                excluded += 1;
            } else {
                kept_pts.push(p);
                kept_meta.push(raw_cand_meta[i]);
            }
        }
        (kept_pts, kept_meta, excluded)
    } else {
        (raw_cand_pts, raw_cand_meta, 0)
    };

    let n = cand_pts.len();
    if n < min_cluster_voxels.max(1) {
        return (
            labels,
            ClusterSegmentSummary {
                total_voxels,
                structural_excluded,
                margin_excluded,
                clustered_voxels: 0,
                noise_voxels: n,
                clusters_found: 0,
                classes,
                clusters: Vec::new(),
            },
        );
    }

    let eps = eps_m.clamp(0.04, 1.0) as f32;
    let eps_sq = eps * eps;
    let inv_eps = 1.0 / eps;
    let mut grid: HashMap<(i32, i32, i32), Vec<u32>> = HashMap::with_capacity(n / 4);
    for (idx, &p) in cand_pts.iter().enumerate() {
        grid.entry(cell_key(p, inv_eps)).or_default().push(idx as u32);
    }

    // Parallel core-point check (DBSCAN): a point is core iff it has >= min_neighbors within eps.
    let min_nbr = min_neighbors.max(1);
    let mut is_core = vec![false; n];
    let n_threads = std::thread::available_parallelism()
        .map(|t| t.get())
        .unwrap_or(4)
        .clamp(1, 8);
    let chunk_len = (n + n_threads - 1) / n_threads;

    std::thread::scope(|s| {
        let pts_ref = &cand_pts;
        let grid_ref = &grid;
        let mut out_chunks = is_core.chunks_mut(chunk_len.max(1));
        for t in 0..n_threads {
            let Some(out) = out_chunks.next() else { break };
            let start = t * chunk_len;
            s.spawn(move || {
                for local_i in 0..out.len() {
                    let i = start + local_i;
                    let p = pts_ref[i];
                    let (gx, gy, gz) = cell_key(p, inv_eps);
                    let mut count = 0usize;
                    'cells: for dx in -1..=1 {
                        for dy in -1..=1 {
                            for dz in -1..=1 {
                                if let Some(bucket) = grid_ref.get(&(gx + dx, gy + dy, gz + dz)) {
                                    for &j in bucket {
                                        let q = pts_ref[j as usize];
                                        let rx = q[0] - p[0];
                                        let ry = q[1] - p[1];
                                        let rz = q[2] - p[2];
                                        if rx * rx + ry * ry + rz * rz <= eps_sq {
                                            count += 1;
                                            if count >= min_nbr {
                                                out[local_i] = true;
                                                break 'cells;
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            });
        }
    });

    // DBSCAN BFS expansion from core points only.
    let mut visited = vec![false; n];
    let mut queue: Vec<usize> = Vec::with_capacity(2048);
    let mut raw_clusters: Vec<Vec<usize>> = Vec::new();

    for seed in 0..n {
        if visited[seed] || !is_core[seed] {
            continue;
        }
        visited[seed] = true;
        queue.clear();
        queue.push(seed);
        let mut members = vec![seed];
        let mut q_head = 0usize;
        while q_head < queue.len() {
            let u = queue[q_head];
            q_head += 1;
            let pu = cand_pts[u];
            let (gx, gy, gz) = cell_key(pu, inv_eps);
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if let Some(bucket) = grid.get(&(gx + dx, gy + dy, gz + dz)) {
                            for &v_u32 in bucket {
                                let v = v_u32 as usize;
                                if visited[v] {
                                    continue;
                                }
                                let pv = cand_pts[v];
                                let rx = pv[0] - pu[0];
                                let ry = pv[1] - pu[1];
                                let rz = pv[2] - pu[2];
                                if rx * rx + ry * ry + rz * rz <= eps_sq {
                                    visited[v] = true;
                                    members.push(v);
                                    if is_core[v] {
                                        queue.push(v);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        if members.len() >= min_cluster_voxels {
            raw_clusters.push(members);
        }
    }

    // Sort clusters largest-first and assign deterministic 1..N IDs.
    raw_clusters.sort_by(|a, b| b.len().cmp(&a.len()));
    let max_id = u16::MAX as usize;
    if raw_clusters.len() > max_id {
        raw_clusters.truncate(max_id);
    }

    let mut clusters = Vec::with_capacity(raw_clusters.len());
    let mut clustered_voxels = 0usize;
    for (idx, members) in raw_clusters.into_iter().enumerate() {
        let cluster_id = (idx + 1) as u16;
        let mut cx = 0.0f64;
        let mut cy = 0.0f64;
        let mut cz = 0.0f64;
        let mut bmin = [f32::INFINITY; 3];
        let mut bmax = [f32::NEG_INFINITY; 3];
        for &m in &members {
            let p = cand_pts[m];
            cx += p[0] as f64;
            cy += p[1] as f64;
            cz += p[2] as f64;
            for k in 0..3 {
                if p[k] < bmin[k] {
                    bmin[k] = p[k];
                }
                if p[k] > bmax[k] {
                    bmax[k] = p[k];
                }
            }
            let (ck, lk) = cand_meta[m];
            labels.set(ck, lk, cluster_id);
        }
        let inv = 1.0 / (members.len() as f64);
        clustered_voxels += members.len();
        clusters.push(ClusterGeometry {
            cluster_id,
            voxel_count: members.len(),
            centroid: [cx * inv, cy * inv, cz * inv],
            bbox_min: bmin,
            bbox_max: bmax,
            size_m: [bmax[0] - bmin[0], bmax[1] - bmin[1], bmax[2] - bmin[2]],
        });
    }

    let summary = ClusterSegmentSummary {
        total_voxels,
        structural_excluded,
        margin_excluded,
        clustered_voxels,
        noise_voxels: n.saturating_sub(clustered_voxels),
        clusters_found: clusters.len(),
        classes,
        clusters,
    };
    (labels, summary)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::store::{VoxelStore, DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS};

    fn pack_xyzi(pts: &[(f32, f32, f32, f32)]) -> Vec<u8> {
        let mut out = Vec::with_capacity(pts.len() * 16);
        for &(x, y, z, i) in pts {
            out.extend_from_slice(&x.to_le_bytes());
            out.extend_from_slice(&y.to_le_bytes());
            out.extend_from_slice(&z.to_le_bytes());
            out.extend_from_slice(&i.to_le_bytes());
        }
        out
    }

    #[test]
    fn segment_planes_classifies_floor_ceiling_and_wall_and_round_trips_pcvl() {
        let mut store =
            VoxelStore::new(DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS);
        let mut pts = Vec::new();
        // Floor at z = 0.0 (16x16 = 256 voxels)
        for ix in 0..16 {
            for iy in 0..16 {
                pts.push((ix as f32 * 0.1, iy as f32 * 0.1, 0.0, 100.0));
            }
        }
        // Ceiling at z = 2.5 (16x16 = 256 voxels)
        for ix in 0..16 {
            for iy in 0..16 {
                pts.push((ix as f32 * 0.1, iy as f32 * 0.1, 2.5, 100.0));
            }
        }
        // Wall at x = 0.0 (16x16 = 256 voxels)
        for iy in 0..16 {
            for iz in 1..17 {
                pts.push((0.0, iy as f32 * 0.1, iz as f32 * 0.12, 100.0));
            }
        }
        // Mid-height table at z = 0.8 (10x10 = 100 voxels) inside the room
        for ix in 4..14 {
            for iy in 4..14 {
                pts.push((ix as f32 * 0.1, iy as f32 * 0.1, 0.8, 100.0));
            }
        }
        // 15 scattered clutter voxels inside the room
        for k in 0..15 {
            pts.push((0.5 + k as f32 * 0.07, 0.6 + (k % 3) as f32 * 0.2, 1.4 + (k % 4) as f32 * 0.15, 80.0));
        }

        store.fuse_placed_cloud(
            "room",
            "live",
            1,
            1_000,
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
            &pack_xyzi(&pts),
        );
        let sess = store.get_map("room", "live").unwrap();
        let (labels, summary) = segment_planes(sess, None, 0.06, 20.0, 0.16, 80, 20.0);

        assert_eq!(summary.planes_found, 4);
        assert!(summary.floor_voxels >= 200);
        assert!(summary.ceiling_voxels >= 200);
        assert!(summary.wall_voxels >= 200);
        assert!(summary.other_plane_voxels >= 80);
        assert!(summary.unlabeled_voxels >= 10);

        // Save and reload .pcvl + .json round-trip
        let tmp = tempfile::tempdir().unwrap();
        let pcvl_path = tmp.path().join("planes-test.pcvl");
        labels.save_to_file(&pcvl_path).unwrap();
        let reloaded = VoxelLabels::load_from_file(&pcvl_path).unwrap();
        assert_eq!(reloaded.labeled_count(), labels.labeled_count());
        assert_eq!(reloaded.classes, labels.classes);
    }

    #[test]
    fn segment_clusters_separates_objects_after_plane_subtraction() {
        let mut store =
            VoxelStore::new(DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS);
        let mut pts = Vec::new();
        // Floor at z = 0.0 (20x20 = 400 voxels)
        for ix in 0..20 {
            for iy in 0..20 {
                pts.push((ix as f32 * 0.1, iy as f32 * 0.1, 0.0, 100.0));
            }
        }
        // Object A: 4x4x4 cube sitting on the floor at x=0.3..0.6, y=0.3..0.6, z=0.05..0.35
        for ix in 0..4 {
            for iy in 0..4 {
                for iz in 0..4 {
                    pts.push((
                        0.3 + ix as f32 * 0.05,
                        0.3 + iy as f32 * 0.05,
                        0.08 + iz as f32 * 0.05,
                        120.0,
                    ));
                }
            }
        }
        // Object B: 4x4x4 cube sitting on the floor at x=1.3..1.6, y=1.3..1.6, z=0.05..0.35
        for ix in 0..4 {
            for iy in 0..4 {
                for iz in 0..4 {
                    pts.push((
                        1.3 + ix as f32 * 0.05,
                        1.3 + iy as f32 * 0.05,
                        0.08 + iz as f32 * 0.05,
                        120.0,
                    ));
                }
            }
        }

        store.fuse_placed_cloud(
            "objs",
            "live",
            1,
            1_000,
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
            &pack_xyzi(&pts),
        );
        let sess = store.get_map("objs", "live").unwrap();
        let (plane_labels, _) = segment_planes(sess, None, 0.06, 20.0, 0.16, 100, 20.0);
        let (cluster_labels, csum) =
            segment_clusters(sess, None, Some(&plane_labels), 0.10, 4, 20, 0.06);

        assert_eq!(csum.clusters_found, 2);
        assert!(csum.structural_excluded >= 350);
        assert!(csum.clustered_voxels >= 80);
        assert_eq!(cluster_labels.labeled_count(), csum.clustered_voxels);
    }
}
