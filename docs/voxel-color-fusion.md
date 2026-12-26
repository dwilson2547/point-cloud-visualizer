# Voxel colour fusion: a weighted estimate instead of the last colour seen

> **Status:** ⬜ planned. Nothing here is built, and there is no camera on the rig yet
> ([`camera-and-vision-roadmap.md`](./camera-and-vision-roadmap.md), Phase 1). The only evidence is
> a synthetic comparison (below); every weight formula and threshold is an untuned starting value.
> This doc fills in Phase 2 of the roadmap.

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

The sum form is order-independent and two slots merge by adding, so frames can be processed in
parallel and combined.

## What the synthetic comparison showed

`scripts/sim_color_fusion.py` (run with `alignment/.venv/bin/python`, 20,000 voxels, seed 1,
2026-12-26). Each voxel gets 5–60 observations with range- and angle-dependent noise; a fraction is
"contaminated", carrying an occluder's colour instead. Error is distance from the true colour in
linear RGB (0 to 1.73). Median error, with the 95th percentile in brackets:

| Estimator | State per voxel | 0 % contaminated | 5 % | 20 % |
|---|---|---|---|---|
| Last seen | 3 numbers | 0.082 (0.174) | 0.085 (0.253) | 0.097 (0.834) |
| Mean, inverse-variance weights | 4 numbers | 0.016 (0.036) | 0.031 (0.113) | 0.120 (0.293) |
| Mean, `cos θ / d²` weights | 4 numbers | 0.024 (0.055) | 0.033 (0.170) | 0.095 (0.417) |
| Mean, equal weights | 4 numbers | 0.018 (0.041) | 0.036 (0.106) | 0.125 (0.278) |
| **Two-slot, inverse-variance weights** | 8 numbers | 0.022 (0.053) | 0.021 (0.053) | 0.020 (0.056) |
| Median, inverse-variance weights | every sample | 0.019 (0.046) | 0.020 (0.050) | 0.032 (0.082) |

A second run (5,000 voxels, seed 2) gave the same figures to within 0.002 for the rows checked
(last seen, inverse-variance mean, two-slot).

What this does and does not show:

- **With clean samples the mean is about five times closer than last-seen** (0.016 against 0.082).
- **The single mean depends entirely on the visibility test.** At 5 % contamination its tail is
  already twice as wide as the two-slot one, and at 20 % it is no better than last-seen.
- **Two slots hold their error at about 0.02 across all three levels**, for twice the state.
- **Weights that are too steep hurt.** Over the simulated ranges and angles `cos θ / d²` spans
  about 2,500:1, while the inverse-variance weights span about 19:1, so a few close samples
  dominate and the rest are wasted. Equal weights beat it on clean data.
- **It is an invented noise model.** It says nothing about a real camera, calibration error, pose
  error, exposure drift or how much contamination the real visibility test lets through.

## Proposed design

### Accumulator: two slots per voxel

Two `ColorSlot`s (32 bytes of working state). For each sample, in the order the script tests:

1. If it is within `SLOT_DIST` of an occupied slot's current colour, add it to the nearest one.
2. Otherwise take the lighter slot. If that slot outweighs the sample, drop the sample; if not,
   replace the slot with the sample.
3. The voxel's colour is the heavier slot's `sum / w`.

`SLOT_DIST` is 0.15 in linear RGB in the script, chosen against the simulated noise only. A
perceptual space (OKLab) would make one threshold behave the same for dark and bright colours;
that is untested.

This supersedes the plain two-number mean as the build target: the comparison gives no case where
the single mean is meaningfully better, and one where it fails.

### Observation weights

Weight by how noisy a sample is expected to be, not by raw pixel density, and keep the range of
weights modest. Starting form, all untuned:

- **View angle:** falls with the angle between the view ray and the voxel normal; reject past a
  grazing limit. Normals exist per voxel in the `planes` stage (3×3 PCA).
- **Range:** falls with distance, but more gently than `1/d²`; reject past a maximum range.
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
- No weight cap for a single session, since the scene is assumed static. A cap (which turns the
  mean into a moving average) only matters if a map is ever coloured across sessions with
  different lighting.

### Where it runs

Proposed as a derivation stage (`color`), not as fields on `VoxelEntry`:

- It needs the finished map to decide visibility: project the surviving voxels into each camera
  frame with a depth buffer, and only the front-most voxel per pixel gets a sample. That is what
  delivers "one observation for every frame the voxel is in view".
- It needs the camera pose at each frame's own timestamp, interpolated from the trajectory.
- The ingest path stays lidar-only and the store is not mutated, as with the other stages.
- Output is a per-voxel RGB layer (3 bytes per voxel) in the same deterministic order as
  `derive_chunk`, like `.pcvl` labels. The wire formats already carry `r, g, b` per point; today
  `range_rgb()` in `crates/pcv-voxelstore/src/formats.rs` fills them from intensity.

Working memory at the 1.74M-voxel map size quoted in `DESIGN-V2.md`: 32 B × 1.74M ≈ 56 MB during
the run.

## What the accumulator cannot fix

These produce *consistently* wrong samples, which any estimator will faithfully keep:

- **Pose at the wrong time.** Using the nearest lidar pose instead of interpolating to the image
  timestamp smears colour across edges. The scanner project's doc names this, not the estimator,
  as the dominant cause of its blotches.
- **Camera-to-lidar calibration error.** Shows as colour ghosting on door frames and edges.
- **Auto-exposure and auto white balance.** Lock both at capture.

## Acceptance check (once a camera exists)

- Colour one recorded walk three ways (last seen, single mean, two-slot) and compare the same
  views side by side, looking at object edges and at surfaces seen from both near and far.
- Per voxel, record the lighter slot's share of total weight. A map where that share is high on
  flat, single-coloured walls means visibility or calibration is wrong, not the estimator.

## Prior work

`livox_handheld_scanner` replaced its last-write-wins colouriser with a best-N weighted median per
voxel plus occlusion and per-sample weights, and its doc reports a colour-coherent surface with
residual blotches at grazing boundaries. That keeps N samples per voxel; the two-slot scheme here
is the constant-memory counterpart, and landed within 0.003 median error of the full median on
clean and 5 % data in the simulation.
