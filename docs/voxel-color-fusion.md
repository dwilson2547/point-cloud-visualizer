# Voxel colour fusion: a robust weighted estimate instead of the last colour seen

> **Status:** ⬜ planned. Nothing here is built, and there is no camera on the rig yet
> ([`camera-and-vision-roadmap.md`](./camera-and-vision-roadmap.md), phase 1). The only evidence is
> a synthetic comparison (below); every weight formula and threshold is an untuned starting value.
> This doc is the accumulator design for phase 3 of the roadmap. Revised 2026-12-26: the two-slot
> scheme first proposed here is replaced by a reservoir cluster mean after the walk-order runs.

## The problem

Each voxel is seen by the camera in many frames, and each frame offers a slightly different
colour for it. Keeping the last one seen means the final colour is one arbitrary sample: often a
distant, grazing or blurred one, and sometimes the colour of whatever stood in front of the voxel.
`livox_handheld_scanner` did exactly this (`colorize.py`, last-write-wins) and its doc calls the
result blotchy (`robotics/livox_handheld_scanner/docs/VOXEL_COLOR_MAP.md`).

## The idea

Treat the per-voxel colour histogram as two numbers: a **value** (the centre) and a **weight**
(how much evidence stands behind it, so how hard it is to move). A new sample `x` with weight `w`
moves the value by `(x - value) * w / (weight + w)`.

The store already does this for position and intensity: `VoxelEntry` keeps sums and a count
(`sx, sy, sz, si, n` in `crates/pcv-voxelstore/src/store.rs`) and divides at read time. Colour
uses the same sum form, with a real-valued weight instead of a count:

```rust
struct ColorSlot { sum: [f32; 3], w: f32 }   // linear RGB * weight, total weight

fn observe(s: &mut ColorSlot, rgb_linear: [f32; 3], w: f32) {
    for c in 0..3 { s.sum[c] += rgb_linear[c] * w; }
    s.w += w;
}
// colour = sum / w
```

The sum form of a **single** slot is order-independent and two such slots merge by adding. That
does not carry over to a scheme that routes each sample to one of several slots by its current
colour: there the result depends on arrival order (measured below).

## What the synthetic comparison showed

`scripts/sim_color_fusion.py` (run with `alignment/.venv/bin/python`, seed 1, 2026-12-26). Error is
distance from the true colour in linear RGB (0 to 1.73). Inverse-variance weights span about 19:1
over the simulated ranges and angles; `1/σ` weights span about 4.4:1.

**Random arrival order** (20,000 voxels, 5–60 observations each, a fraction carrying an occluder's
colour). Median error, with the share of voxels off by more than 0.10 in brackets:

| Estimator | 0 % contaminated | 5 % | 20 % |
|---|---|---|---|
| Last seen | 0.082 (35.3 %) | 0.085 (38.5 %) | 0.097 (48.2 %) |
| Mean, inverse-variance weights | 0.016 (0.0 %) | 0.031 (6.8 %) | 0.120 (60.6 %) |
| Two-slot, inverse-variance weights | 0.022 (0.2 %) | 0.021 (0.3 %) | 0.020 (1.7 %) |
| Two-slot + erosion, `1/σ` weights | 0.023 (0.3 %) | 0.022 (0.4 %) | 0.021 (1.6 %) |
| **Reservoir-32 cluster mean, `1/σ` weights** | 0.019 (0.1 %) | 0.019 (0.2 %) | 0.021 (1.1 %) |
| Median over every sample, inverse-variance | 0.019 (0.0 %) | 0.020 (0.2 %) | 0.032 (3.0 %) |

**Walk order** (4,000 voxels). A walk does not deliver a voxel's observations in random order but
in runs. Here a few close, face-on samples of two wrong colours (1 or 3 of each) and 30 far,
oblique samples of the true colour arrive as two runs, in either order. By count the wrong samples
are 6 % and 17 %. Share of voxels off by more than 0.10:

| Estimator | 1+1 wrong, wrong first | 1+1, true first | 3+3 wrong, wrong first | 3+3, true first |
|---|---|---|---|---|
| Mean, equal weights | 0.3 % | 0.3 % | 50.5 % | 50.5 % |
| Mean, inverse-variance weights | 85.6 % | 85.6 % | 97.7 % | 97.7 % |
| Two-slot, inverse-variance weights | 95.4 % | 0.7 % | 98.1 % | 19.8 % |
| Two-slot + erosion, inverse-variance | 16.6 % | 0.8 % | 98.1 % | 24.5 % |
| Two-slot + erosion, `1/σ` weights | 1.3 % | 0.7 % | 23.4 % | 1.1 % |
| Reservoir-32 cluster mean, inverse-variance | 0.4 % | 0.4 % | 41.8 % | 42.3 % |
| **Reservoir-32 cluster mean, `1/σ` weights** | 0.0 % | 0.0 % | 0.8 % | 0.7 % |
| Median over every sample, inverse-variance | 3.1 % | 3.1 % | 86.8 % | 86.8 % |

What this does and does not show:

- **With clean samples any mean is about five times closer than last-seen.**
- **The single mean depends entirely on the visibility test**: at 20 % contamination it is no
  better than last-seen.
- **The two-slot rule as first proposed locks the true colour out when wrong samples arrive
  first.** A sample that fits neither slot is dropped when both slots are heavier than it, so a
  run of light, correct samples never accumulates (95.4 % of voxels wrong, against 0.7 % for the
  same samples reversed). Letting an unmatched sample wear the lighter slot down ("erosion")
  removes most of that, but the result still depends on order.
- **Steep weights are the larger problem.** With inverse-variance weights a close sample counts
  about nine far ones, so six wrong samples outweigh thirty right ones and every weighted
  estimator fails, the all-sample median included. With `1/σ` weights the same cases pass. A
  steeper weight is only right if close samples are no more likely to be wrong than far ones,
  which occlusion bleed from calibration and pose error does not promise.
- **Choosing which samples to keep by weight is also harmful**: a best-16-by-weight medoid kept
  the heavy wrong samples and returned one noisy sample (34.2 % off in the 1+1 case, earlier run
  the same day; removed from the script). The reservoir chooses without looking at weight.
- **It is an invented noise model.** It says nothing about a real camera, calibration error, pose
  error, exposure drift, how much contamination the real visibility test lets through, or how a
  real walk orders its observations.

## Proposed design

### Accumulator: a weight-blind reservoir, then a cluster mean

1. **Keep 32 samples per voxel, chosen without regard to weight or order**: the 32 smallest
   hashes of (voxel key, frame sequence). The kept set is the same whatever order frames are
   processed in, so frames can be projected in parallel and merged.
2. **At the end**, take the weighted vector medoid of the kept samples (the sample with the least
   weighted distance to the others) and output the weighted mean of the samples within
   `SLOT_DIST` of it.
3. Record the share of weight that fell outside that cluster as a per-voxel diagnostic.

`SLOT_DIST` is 0.15 in linear RGB in the script, chosen against the simulated noise only. A
perceptual space (OKLab) would make one threshold behave the same for dark and bright colours;
that is untested. 32 is likewise a starting value: 16 gave 7.7 % off in the 3+3 case and 8 gave
22.3 % (scratch run, 2026-12-26).

Built as `ColorReservoir` / `VoxelColors` in `crates/pcv-voxelstore/src/colors.rs` (2026-12-26),
with tests for order- and merge-independence and for the 3+3 walk-order case. That Rust test
shows how thin the margin is: at the script's typical figures (weights 2.5:1, far noise 0.0725)
fewer than 5 % of 400 voxels were off by more than 0.10, but at weights 3:1 and far noise 0.08 it
was 25 of 400 (6.3 %). The projection stage that would feed it is not built.

This supersedes both the single mean and the two-slot scheme as the build target. The stage takes
an `estimator` parameter (reservoir cluster mean, two-slot with erosion, single mean) only so the
acceptance check below can colour one real walk each way; the ones not chosen are then deleted.

### Observation weights

Weight by how noisy a sample is expected to be, and **keep the range of weights narrow**: a few
to one, not tens to one. Starting form, all untuned:

- **View angle:** falls with the angle between the view ray and the voxel normal; reject past a
  grazing limit. Normals come from the same 3×3 PCA the `planes` stage uses.
- **Range:** falls with distance, much more gently than `1/d²`; reject past a maximum range.
- **Image position:** lower toward the corners, where vignetting and distortion are worst.
- **Motion:** lower when the rig is turning fast at the frame's timestamp (blur, rolling shutter).
- **Clipped pixels:** rejected outright when any channel is saturated or near black.

The real noise-versus-range and noise-versus-angle curves can be measured once a camera exists, by
looking at the spread of samples on voxels with many observations.

### Colour handling

- Convert sRGB to linear light before accumulating and back when writing bytes. Averaging
  gamma-encoded values comes out too dark.
- Sample the image over the voxel's projected footprint, not one pixel: a 4 cm voxel covers many
  pixels up close and less than one far away.
- The scene is assumed static within a session. Colouring one map across sessions with different
  lighting is out of scope.

### Where it runs

A derivation stage (`colorize`, kind `color`), not fields on `VoxelEntry`:

- It needs the finished map to decide visibility: project the surviving voxels into each camera
  frame with a depth buffer, and only the front-most voxel per pixel gets a sample. Where the
  D435i's own depth image is valid it must agree as well.
- It needs the camera pose at each frame's own timestamp, interpolated from the trajectory.
- The ingest path stays lidar-only and the store is not mutated, as with the other stages.
- Output is a per-voxel RGBA layer (`.pcvc`; A = 0 where no camera saw the voxel) plus the
  diagnostic byte, in the same deterministic order as `derive_chunk`, like `.pcvl` labels. The
  wire formats already carry `r, g, b` per point; today `range_rgb()` in
  `crates/pcv-voxelstore/src/formats.rs` fills them from intensity.

Working memory, estimated: 32 samples × 6 B (RGB8, weight, 16-bit hash) = 192 B per voxel, about
330 MB at the 1.74M-voxel map size quoted in `DESIGN-V2.md`. ⚠ unverified on the 5070.

## What the accumulator cannot fix

These produce *consistently* wrong samples, which any estimator will faithfully keep:

- **Pose at the wrong time.** Using the nearest lidar pose instead of interpolating to the image
  timestamp smears colour across edges. The scanner project's doc names this, not the estimator,
  as the dominant cause of its blotches.
- **Camera-to-lidar calibration error.** Shows as colour ghosting on door frames and edges.
- **Auto-exposure and auto white balance.** Lock both at capture.

## Acceptance check (once a camera exists)

- Colour one recorded walk three ways (single mean, two-slot with erosion, reservoir cluster mean)
  and compare the same views side by side, looking at object edges and at surfaces seen from both
  near and far.
- Look at the diagnostic layer. A high out-of-cluster share on flat, single-coloured walls means
  visibility or calibration is wrong, not the estimator.

## Prior work

`livox_handheld_scanner` replaced its last-write-wins colouriser with a best-N weighted median per
voxel plus occlusion and per-sample weights, and its doc reports a colour-coherent surface with
residual blotches at grazing boundaries. It keeps the N highest-weight samples; the simulation
here argues for choosing the kept samples without looking at weight.
