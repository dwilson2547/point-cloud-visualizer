//! Per-voxel colour: the sample reservoir the `colorize` stage accumulates into, the estimate
//! taken from it, and the `.pcvc` layer that stores the result.
//!
//! Design and the synthetic evidence behind it: `docs/voxel-color-fusion.md`. In short:
//!
//! * Each voxel keeps at most [`RESERVOIR_N`] samples, chosen by smallest hash of
//!   (voxel, frame) and never by weight or arrival order, so the kept set is the same whatever
//!   order frames are processed in and two reservoirs merge to the same result as one.
//! * The colour is the weighted mean, in linear light, of the samples within
//!   [`CLUSTER_DIST`] of the weighted medoid. Samples outside that cluster (an occluder's
//!   colour, a highlight) do not pull the result; their share of the weight is reported.
//!
//! Every constant here is an untuned starting value: no camera has produced a sample yet.

use std::collections::HashMap;
use std::fs::{self, File};
use std::io::{BufReader, BufWriter, Read, Write};
use std::path::Path;
use std::sync::OnceLock;

use anyhow::{bail, Context, Result};

use crate::store::ChunkKey;

/// Samples kept per voxel. 16 and 8 were clearly worse in the simulation.
pub const RESERVOIR_N: usize = 32;
/// Cluster radius in linear RGB (each channel 0..1).
pub const CLUSTER_DIST: f32 = 0.15;

const PCVC_MAGIC: &[u8; 4] = b"PCVC";
const PCVC_VERSION: u32 = 1;

/// One observation of a voxel: the sRGB bytes sampled from the image, the observation weight
/// quantised to 1..=255, and the selection hash. Ordered by `(hash, rgb, weight)` so that ties
/// on the hash still resolve the same way in any arrival order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
pub struct ColorSample {
    pub hash: u16,
    pub rgb: [u8; 3],
    pub weight: u8,
}

/// Selection hash for a sample: depends only on which voxel and which frame, never on the
/// colour or the weight.
pub fn sample_hash(chunk: ChunkKey, local_key: u32, cam_index: u32, frame_seq: u64) -> u16 {
    let mut x = (chunk.cx as u32 as u64) ^ ((chunk.cy as u32 as u64) << 21) ^ ((chunk.cz as u32 as u64) << 42);
    x ^= (local_key as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    x ^= frame_seq.wrapping_mul(0xC2B2_AE3D_27D4_EB4F) ^ ((cam_index as u64) << 56);
    // splitmix64 finaliser
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    ((x ^ (x >> 31)) >> 48) as u16
}

/// Quantise an observation weight in `(0, 1]` to the stored byte. Never 0: a sample that was
/// worth taking counts for something.
pub fn quantise_weight(w: f32) -> u8 {
    (w.clamp(0.0, 1.0) * 255.0).ceil().clamp(1.0, 255.0) as u8
}

/// The colour estimate for one voxel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ResolvedColor {
    pub rgb: [u8; 3],
    /// Share of the kept weight that fell outside the chosen cluster, 0..=255 for 0..=100 %.
    /// High values on a flat single-coloured surface point at visibility or calibration.
    pub disagreement: u8,
}

/// Fixed-size sample reservoir for one voxel (193 bytes).
#[derive(Debug, Clone)]
pub struct ColorReservoir {
    len: u8,
    samples: [ColorSample; RESERVOIR_N],
}

impl Default for ColorReservoir {
    fn default() -> Self {
        Self { len: 0, samples: [ColorSample::default(); RESERVOIR_N] }
    }
}

impl ColorReservoir {
    pub fn samples(&self) -> &[ColorSample] {
        &self.samples[..self.len as usize]
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Offer a sample. It is kept if the reservoir has room or if it orders before the
    /// largest kept sample, which it then replaces.
    pub fn observe(&mut self, s: ColorSample) {
        let n = self.len as usize;
        if n < RESERVOIR_N {
            self.samples[n] = s;
            self.len += 1;
            return;
        }
        let (worst, max) = self.samples.iter().enumerate().max_by_key(|(_, v)| **v).map(|(i, v)| (i, *v)).unwrap();
        if s < max {
            self.samples[worst] = s;
        }
    }

    /// Fold another reservoir of the same voxel into this one.
    pub fn merge(&mut self, other: &ColorReservoir) {
        for s in other.samples() {
            self.observe(*s);
        }
    }

    /// The colour estimate, or `None` when the voxel was never sampled.
    pub fn resolve(&self) -> Option<ResolvedColor> {
        let kept = self.samples();
        if kept.is_empty() {
            return None;
        }
        // Work on a sorted copy so the float sums below do not depend on storage order.
        let mut sorted: Vec<ColorSample> = kept.to_vec();
        sorted.sort_unstable();
        let lin: Vec<[f32; 3]> = sorted.iter().map(|s| srgb8_to_linear(s.rgb)).collect();
        let w: Vec<f32> = sorted.iter().map(|s| s.weight as f32).collect();

        // Weighted medoid: the sample with the least weighted distance to all the others.
        let mut medoid = 0usize;
        let mut best = f32::INFINITY;
        for i in 0..lin.len() {
            let cost: f32 = (0..lin.len()).map(|j| w[j] * dist(lin[i], lin[j])).sum();
            if cost < best {
                best = cost;
                medoid = i;
            }
        }

        let mut sum = [0f32; 3];
        let mut w_in = 0f32;
        let mut w_all = 0f32;
        for i in 0..lin.len() {
            w_all += w[i];
            if dist(lin[medoid], lin[i]) < CLUSTER_DIST {
                for c in 0..3 {
                    sum[c] += lin[i][c] * w[i];
                }
                w_in += w[i];
            }
        }
        let rgb = linear_to_srgb8([sum[0] / w_in, sum[1] / w_in, sum[2] / w_in]);
        let disagreement = (((w_all - w_in) / w_all) * 255.0).round().clamp(0.0, 255.0) as u8;
        Some(ResolvedColor { rgb, disagreement })
    }
}

#[inline]
fn dist(a: [f32; 3], b: [f32; 3]) -> f32 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

fn srgb_lut() -> &'static [f32; 256] {
    static LUT: OnceLock<[f32; 256]> = OnceLock::new();
    LUT.get_or_init(|| {
        let mut t = [0f32; 256];
        for (i, v) in t.iter_mut().enumerate() {
            let c = i as f32 / 255.0;
            *v = if c <= 0.04045 { c / 12.92 } else { ((c + 0.055) / 1.055).powf(2.4) };
        }
        t
    })
}

/// sRGB bytes to linear light, each channel 0..1.
pub fn srgb8_to_linear(rgb: [u8; 3]) -> [f32; 3] {
    let t = srgb_lut();
    [t[rgb[0] as usize], t[rgb[1] as usize], t[rgb[2] as usize]]
}

/// Linear light back to sRGB bytes.
pub fn linear_to_srgb8(lin: [f32; 3]) -> [u8; 3] {
    let enc = |c: f32| {
        let c = c.clamp(0.0, 1.0);
        let s = if c <= 0.003_130_8 { c * 12.92 } else { 1.055 * c.powf(1.0 / 2.4) - 0.055 };
        (s * 255.0).round() as u8
    };
    [enc(lin[0]), enc(lin[1]), enc(lin[2])]
}

/// Chunk-indexed per-voxel colour layer. A voxel with no entry was not seen by any camera.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct VoxelColors {
    pub chunks: HashMap<ChunkKey, HashMap<u32, ResolvedColor>>,
}

impl VoxelColors {
    #[inline]
    pub fn get(&self, key: &ChunkKey, local_key: u32) -> Option<ResolvedColor> {
        self.chunks.get(key).and_then(|m| m.get(&local_key).copied())
    }

    #[inline]
    pub fn set(&mut self, key: ChunkKey, local_key: u32, color: ResolvedColor) {
        self.chunks.entry(key).or_default().insert(local_key, color);
    }

    pub fn colored_count(&self) -> usize {
        self.chunks.values().map(|m| m.len()).sum()
    }

    /// Write `.pcvc`: magic, version, chunk count, then per chunk its key, entry count and
    /// `(local_key u32, r, g, b, disagreement)` entries. Chunks and entries are written in
    /// sorted order so the same colours always produce the same bytes.
    pub fn save_to_file(&self, path: &Path) -> Result<()> {
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)?;
        }
        let tmp = path.with_extension("pcvc.tmp");
        let f = File::create(&tmp).with_context(|| format!("create {}", tmp.display()))?;
        let mut w = BufWriter::new(f);
        w.write_all(PCVC_MAGIC)?;
        w.write_all(&PCVC_VERSION.to_le_bytes())?;
        w.write_all(&(self.chunks.len() as u32).to_le_bytes())?;
        let mut keys: Vec<&ChunkKey> = self.chunks.keys().collect();
        keys.sort_unstable_by_key(|k| (k.cx, k.cy, k.cz));
        for ck in keys {
            let entries = &self.chunks[ck];
            w.write_all(&ck.cx.to_le_bytes())?;
            w.write_all(&ck.cy.to_le_bytes())?;
            w.write_all(&ck.cz.to_le_bytes())?;
            w.write_all(&(entries.len() as u32).to_le_bytes())?;
            let mut lks: Vec<(&u32, &ResolvedColor)> = entries.iter().collect();
            lks.sort_unstable_by_key(|(lk, _)| **lk);
            for (lk, c) in lks {
                w.write_all(&lk.to_le_bytes())?;
                w.write_all(&[c.rgb[0], c.rgb[1], c.rgb[2], c.disagreement])?;
            }
        }
        w.flush()?;
        w.get_ref().sync_data()?;
        drop(w);
        fs::rename(&tmp, path)?;
        Ok(())
    }

    pub fn load_from_file(path: &Path) -> Result<Self> {
        let f = File::open(path).with_context(|| format!("open {}", path.display()))?;
        let mut r = BufReader::new(f);
        let mut hdr = [0u8; 12];
        r.read_exact(&mut hdr)?;
        if &hdr[0..4] != PCVC_MAGIC {
            bail!("invalid PCVC magic in {}", path.display());
        }
        let version = u32::from_le_bytes(hdr[4..8].try_into().unwrap());
        if version != PCVC_VERSION {
            bail!("unsupported PCVC version {version} in {}", path.display());
        }
        let chunk_count = u32::from_le_bytes(hdr[8..12].try_into().unwrap());
        let mut out = VoxelColors::default();
        for _ in 0..chunk_count {
            let mut ch = [0u8; 16];
            r.read_exact(&mut ch)?;
            let key = ChunkKey {
                cx: i32::from_le_bytes(ch[0..4].try_into().unwrap()),
                cy: i32::from_le_bytes(ch[4..8].try_into().unwrap()),
                cz: i32::from_le_bytes(ch[8..12].try_into().unwrap()),
            };
            let n = u32::from_le_bytes(ch[12..16].try_into().unwrap()) as usize;
            let mut buf = vec![0u8; n * 8];
            r.read_exact(&mut buf)?;
            let entries = out.chunks.entry(key).or_default();
            entries.reserve(n);
            for e in buf.chunks_exact(8) {
                let lk = u32::from_le_bytes(e[0..4].try_into().unwrap());
                entries.insert(lk, ResolvedColor { rgb: [e[4], e[5], e[6]], disagreement: e[7] });
            }
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Small deterministic generator so tests need no rand crate.
    struct Lcg(u64);
    impl Lcg {
        fn next(&mut self) -> u64 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            self.0 >> 33
        }
        fn unit(&mut self) -> f32 {
            (self.next() % 10_000) as f32 / 10_000.0
        }
        fn noise(&mut self, sigma: f32) -> f32 {
            // Sum of uniforms: near enough to normal for a test.
            let s: f32 = (0..6).map(|_| self.unit()).sum::<f32>() - 3.0;
            s * sigma * 1.41
        }
    }

    const CK: ChunkKey = ChunkKey { cx: 3, cy: -2, cz: 0 };

    fn noisy(rng: &mut Lcg, truth: [f32; 3], sigma: f32) -> [u8; 3] {
        linear_to_srgb8([
            truth[0] + rng.noise(sigma),
            truth[1] + rng.noise(sigma),
            truth[2] + rng.noise(sigma),
        ])
    }

    fn err(c: ResolvedColor, truth: [f32; 3]) -> f32 {
        dist(srgb8_to_linear(c.rgb), truth)
    }

    #[test]
    fn srgb_round_trips_every_byte() {
        for v in 0..=255u8 {
            assert_eq!(linear_to_srgb8(srgb8_to_linear([v, v, v])), [v, v, v]);
        }
    }

    #[test]
    fn mean_is_taken_in_linear_light() {
        let mut r = ColorReservoir::default();
        r.observe(ColorSample { hash: 1, rgb: [0, 50, 50], weight: 255 });
        r.observe(ColorSample { hash: 2, rgb: [100, 50, 50], weight: 255 });
        // sRGB 0 and 100 are 0 and 0.127 in linear light; their mean, 0.0637, encodes to 71.
        // Averaging the bytes would give 50, which is too dark.
        assert_eq!(r.resolve().unwrap().rgb, [71, 50, 50]);
        assert_eq!(r.resolve().unwrap().disagreement, 0);
    }

    #[test]
    fn empty_reservoir_has_no_colour() {
        assert!(ColorReservoir::default().resolve().is_none());
    }

    /// 200 samples offered forwards, backwards and split across two merged reservoirs must
    /// leave the same kept set and the same colour.
    #[test]
    fn result_does_not_depend_on_arrival_order_or_on_merging() {
        let mut rng = Lcg(42);
        let truth = [0.2, 0.5, 0.7];
        let samples: Vec<ColorSample> = (0..200u64)
            .map(|f| ColorSample {
                // Coarse hashes on purpose, to force ties at the reservoir boundary.
                hash: sample_hash(CK, 77, 0, f) >> 10,
                rgb: noisy(&mut rng, truth, 0.05),
                weight: quantise_weight(0.2 + 0.8 * rng.unit()),
            })
            .collect();

        let mut fwd = ColorReservoir::default();
        samples.iter().for_each(|s| fwd.observe(*s));
        let mut rev = ColorReservoir::default();
        samples.iter().rev().for_each(|s| rev.observe(*s));
        let (mut a, mut b) = (ColorReservoir::default(), ColorReservoir::default());
        samples.iter().enumerate().for_each(|(i, s)| if i % 3 == 0 { a.observe(*s) } else { b.observe(*s) });
        a.merge(&b);

        let set = |r: &ColorReservoir| {
            let mut v = r.samples().to_vec();
            v.sort_unstable();
            v
        };
        assert_eq!(set(&fwd).len(), RESERVOIR_N);
        assert_eq!(set(&fwd), set(&rev));
        assert_eq!(set(&fwd), set(&a));
        assert_eq!(fwd.resolve(), rev.resolve());
        assert_eq!(fwd.resolve(), a.resolve());
        assert!(err(fwd.resolve().unwrap(), truth) < 0.05);
    }

    /// The walk-order case from `scripts/sim_color_fusion.py` that the two-slot scheme failed:
    /// a few close, heavy samples of two wrong colours arrive first, then many far, lighter
    /// samples of the true colour.
    #[test]
    fn early_heavy_wrong_samples_do_not_lock_out_the_true_colour() {
        let mut rng = Lcg(7);
        let mut bad = 0;
        let voxels = 400;
        for v in 0..voxels {
            let truth = [rng.unit(), rng.unit(), rng.unit()];
            let wrong = [[rng.unit(), rng.unit(), rng.unit()], [rng.unit(), rng.unit(), rng.unit()]];
            let mut r = ColorReservoir::default();
            let mut frame = 0u64;
            for w in wrong {
                for _ in 0..3 {
                    r.observe(ColorSample { hash: sample_hash(CK, v, 0, frame), rgb: noisy(&mut rng, w, 0.029), weight: 255 });
                    frame += 1;
                }
            }
            for _ in 0..30 {
                // The script's typical noise for a far, oblique sample is 0.0725 against 0.029
                // for a close one, so 1/sigma weights are 2.5:1.
                r.observe(ColorSample { hash: sample_hash(CK, v, 0, frame), rgb: noisy(&mut rng, truth, 0.0725), weight: 102 });
                frame += 1;
            }
            let c = r.resolve().unwrap();
            if err(c, truth) > 0.10 {
                bad += 1;
            } else {
                assert!(c.disagreement > 0, "the wrong samples must show up in the diagnostic");
            }
        }
        // The Python model gives about 1 % here; allow slack for the cruder noise generator.
        assert!(bad * 100 < voxels * 5, "{bad} of {voxels} voxels off by more than 0.10");
    }

    #[test]
    fn sample_hash_ignores_nothing_it_should_use_and_spreads() {
        let h = |lk, cam, f| sample_hash(CK, lk, cam, f);
        assert_ne!(h(1, 0, 5), h(2, 0, 5));
        assert_ne!(h(1, 0, 5), h(1, 1, 5));
        assert_ne!(h(1, 0, 5), h(1, 0, 6));
        assert_ne!(sample_hash(ChunkKey { cx: 4, ..CK }, 1, 0, 5), h(1, 0, 5));
        // 10,000 consecutive frames of one voxel should fill most of 16 buckets evenly.
        let mut buckets = [0u32; 16];
        (0..10_000u64).for_each(|f| buckets[(h(9, 0, f) >> 12) as usize] += 1);
        assert!(buckets.iter().all(|&n| (500..750).contains(&n)), "{buckets:?}");
    }

    #[test]
    fn pcvc_round_trips_and_is_byte_stable() {
        let mut colors = VoxelColors::default();
        let mut rng = Lcg(3);
        for i in 0..500u32 {
            let ck = ChunkKey { cx: (i % 5) as i32 - 2, cy: (i % 3) as i32, cz: -1 };
            colors.set(ck, i * 7, ResolvedColor { rgb: [rng.next() as u8, rng.next() as u8, rng.next() as u8], disagreement: (i % 256) as u8 });
        }
        let tmp = tempfile::tempdir().unwrap();
        let (p1, p2) = (tmp.path().join("a.pcvc"), tmp.path().join("b.pcvc"));
        colors.save_to_file(&p1).unwrap();
        let loaded = VoxelColors::load_from_file(&p1).unwrap();
        assert_eq!(loaded, colors);
        assert_eq!(loaded.colored_count(), 500);
        assert_eq!(loaded.get(&ChunkKey { cx: -2, cy: 0, cz: -1 }, 0).map(|c| c.disagreement), Some(0));
        assert!(loaded.get(&CK, 123_456).is_none());
        loaded.save_to_file(&p2).unwrap();
        assert_eq!(fs::read(&p1).unwrap(), fs::read(&p2).unwrap());
    }

    #[test]
    fn pcvc_rejects_a_foreign_file() {
        let tmp = tempfile::tempdir().unwrap();
        let p = tmp.path().join("x.pcvc");
        fs::write(&p, b"PCVL\x01\x00\x00\x00\x00\x00\x00\x00").unwrap();
        assert!(VoxelColors::load_from_file(&p).is_err());
    }
}
