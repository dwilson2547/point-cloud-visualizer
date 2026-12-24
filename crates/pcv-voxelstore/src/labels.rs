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

struct SplitMix64(u64);

impl SplitMix64 {
    fn new(seed: u64) -> Self {
        Self(seed.wrapping_add(0x9e3779b97f4a7c15))
    }
    #[inline]
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e3779b97f4a7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
        z ^ (z >> 31)
    }
    #[inline]
    fn next_usize(&mut self, bound: usize) -> usize {
        (self.next_u64() as usize) % bound
    }
}

#[inline]
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Smallest eigenvector of a symmetric 3×3 covariance matrix via cyclic Jacobi rotations.
fn smallest_eigenvector_3x3(mut a: [[f64; 3]; 3]) -> [f64; 3] {
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..24 {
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
    let mut min_idx = 0;
    if a[1][1] < a[min_idx][min_idx] {
        min_idx = 1;
    }
    if a[2][2] < a[min_idx][min_idx] {
        min_idx = 2;
    }
    let n = [v[0][min_idx], v[1][min_idx], v[2][min_idx]];
    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-12);
    [n[0] / len, n[1] / len, n[2] / len]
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

    let mut normal = smallest_eigenvector_3x3(cov);
    // Canonicalize normal orientation so nz >= 0 (or nx >= 0 for vertical walls).
    if normal[2] < -1e-6 || (normal[2].abs() <= 1e-6 && normal[0] < 0.0) {
        normal = [-normal[0], -normal[1], -normal[2]];
    }
    let d = -dot(normal, centroid);
    (normal, centroid, d)
}

/// Sequential RANSAC + PCA plane segmentation over surviving voxels of `session`.
/// Consumes any `parent_mask` so transient/floater voxels are excluded before fitting.
pub fn segment_planes(
    session: &SessionData,
    parent_mask: Option<&VoxelMask>,
    distance_m: f64,
    min_inliers: usize,
    max_planes: usize,
    iterations: usize,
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
    if total_voxels < min_inliers.max(3) {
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

    // Scene median Z to distinguish floor (below median) vs ceiling (above median).
    let mut zs: Vec<f32> = pts.iter().map(|p| p[2]).collect();
    let mid = zs.len() / 2;
    let median_z = *zs.select_nth_unstable_by(mid, |a, b| a.total_cmp(b)).1 as f64;
    drop(zs);

    let tol_rad = vertical_tol_deg.clamp(1.0, 45.0).to_radians();
    let horiz_nz_min = tol_rad.cos(); // |nz| >= cos(tol) -> horizontal (floor/ceiling)
    let vert_nz_max = tol_rad.sin();  // |nz| <= sin(tol) -> vertical (wall)
    let dist_f32 = distance_m as f32;

    let mut remaining: Vec<usize> = (0..total_voxels).collect();
    let mut rng = SplitMix64::new(total_voxels as u64 ^ 0x517cc1b727220a95);
    let mut planes = Vec::new();
    let mut floor_voxels = 0usize;
    let mut wall_voxels = 0usize;
    let mut ceiling_voxels = 0usize;
    let mut other_plane_voxels = 0usize;

    for plane_index in 0..max_planes {
        if remaining.len() < min_inliers.max(3) {
            break;
        }
        // Stride over remaining points during hypothesis scoring so large maps (~1M voxels)
        // evaluate 400 hypotheses in < 1 s while keeping exact full-set evaluation for the winner.
        let eval_stride = (remaining.len() / 25_000).max(1);
        let mut best_score = 0usize;
        let mut best_plane: Option<([f32; 3], f32)> = None;

        for _ in 0..iterations {
            let n_rem = remaining.len();
            let i0 = remaining[rng.next_usize(n_rem)];
            let i1 = remaining[rng.next_usize(n_rem)];
            let i2 = remaining[rng.next_usize(n_rem)];
            if i0 == i1 || i1 == i2 || i0 == i2 {
                continue;
            }
            let p0 = pts[i0];
            let p1 = pts[i1];
            let p2 = pts[i2];
            let u = [
                (p1[0] - p0[0]) as f64,
                (p1[1] - p0[1]) as f64,
                (p1[2] - p0[2]) as f64,
            ];
            let v = [
                (p2[0] - p0[0]) as f64,
                (p2[1] - p0[1]) as f64,
                (p2[2] - p0[2]) as f64,
            ];
            let cr = cross(u, v);
            let norm = (cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]).sqrt();
            if norm < 1e-4 {
                continue;
            }
            let nx = (cr[0] / norm) as f32;
            let ny = (cr[1] / norm) as f32;
            let nz = (cr[2] / norm) as f32;
            let d = -(nx * p0[0] + ny * p0[1] + nz * p0[2]);

            let mut score = 0usize;
            let mut k = 0usize;
            while k < n_rem {
                let p = pts[remaining[k]];
                let dist = (nx * p[0] + ny * p[1] + nz * p[2] + d).abs();
                if dist <= dist_f32 {
                    score += 1;
                }
                k += eval_stride;
            }
            if score > best_score {
                best_score = score;
                best_plane = Some(([nx, ny, nz], d));
            }
        }

        let Some(([nx, ny, nz], d)) = best_plane else {
            break;
        };

        // Gather exact inliers for the winning hypothesis, then refine with PCA.
        let mut init_inliers = Vec::new();
        for &idx in &remaining {
            let p = pts[idx];
            if (nx * p[0] + ny * p[1] + nz * p[2] + d).abs() <= dist_f32 {
                init_inliers.push(idx);
            }
        }
        if init_inliers.len() < min_inliers {
            break;
        }

        let (ref_n, centroid, ref_d) = refine_plane_pca(&pts, &init_inliers);
        let rnx = ref_n[0] as f32;
        let rny = ref_n[1] as f32;
        let rnz = ref_n[2] as f32;
        let rd = ref_d as f32;

        let mut inliers = Vec::with_capacity(init_inliers.len());
        let mut next_remaining = Vec::with_capacity(remaining.len());
        for &idx in &remaining {
            let p = pts[idx];
            if (rnx * p[0] + rny * p[1] + rnz * p[2] + rd).abs() <= dist_f32 {
                inliers.push(idx);
            } else {
                next_remaining.push(idx);
            }
        }
        if inliers.len() < min_inliers {
            break;
        }

        let abs_nz = ref_n[2].abs();
        let (label_id, semantic) = if abs_nz >= horiz_nz_min {
            if centroid[2] <= median_z {
                floor_voxels += inliers.len();
                (LABEL_FLOOR, "floor".to_string())
            } else {
                ceiling_voxels += inliers.len();
                (LABEL_CEILING, "ceiling".to_string())
            }
        } else if abs_nz <= vert_nz_max {
            wall_voxels += inliers.len();
            (LABEL_WALL, "wall".to_string())
        } else {
            other_plane_voxels += inliers.len();
            (LABEL_OTHER_PLANE, "plane".to_string())
        };

        for &idx in &inliers {
            let (ck, lk) = meta[idx];
            labels.set(ck, lk, label_id);
        }

        planes.push(PlaneGeometry {
            plane_index,
            label_id,
            semantic,
            normal: ref_n,
            centroid,
            d: ref_d,
            inlier_count: inliers.len(),
        });
        remaining = next_remaining;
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
        // 15 scattered clutter voxels inside the room
        for k in 0..15 {
            pts.push((0.5 + k as f32 * 0.07, 0.6 + (k % 3) as f32 * 0.2, 1.1 + (k % 4) as f32 * 0.15, 80.0));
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
        let (labels, summary) = segment_planes(sess, None, 0.06, 150, 8, 300, 20.0);

        assert_eq!(summary.planes_found, 3);
        assert!(summary.floor_voxels >= 200);
        assert!(summary.ceiling_voxels >= 200);
        assert!(summary.wall_voxels >= 200);
        assert!(summary.unlabeled_voxels >= 10);

        // Save and reload .pcvl + .json round-trip
        let tmp = tempfile::tempdir().unwrap();
        let pcvl_path = tmp.path().join("planes-test.pcvl");
        labels.save_to_file(&pcvl_path).unwrap();
        let reloaded = VoxelLabels::load_from_file(&pcvl_path).unwrap();
        assert_eq!(reloaded.labeled_count(), labels.labeled_count());
        assert_eq!(reloaded.classes, labels.classes);
    }
}
