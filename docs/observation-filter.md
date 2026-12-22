# Observation filter — hits, opportunities and artefact rejection

A serve-time filter over the fused cloud that hides voxels the sensor rarely hit. The store
already counts hits per voxel (the accumulator's `n`); this adds a per-chunk **opportunity**
counter driven by a field-of-view test per batch, so each voxel also knows how many batches
*could* have re-observed it. The filter never mutates the store: the map stays lossless, the
threshold is a viewer knob, and a voxel that later gains hits reappears on its own.

Ray clearing (miss integration) is deliberately not part of this; see "Next" below. The idea
descends from the Livox scanner's voxel color map (`robotics/livox_handheld_scanner/docs/
VOXEL_COLOR_MAP.md`: log-odds occupancy, `--min-hits`, `--ray-clear`), reduced to what can run
live on the ingest path.

## Model

- **Hits** `n`: samples fused into the voxel (already tracked).
- **Chunk opportunities**: per chunk, the number of batches whose sensor pose had the chunk's box
  in the field of view. Tested per batch on a 3×3×3 lattice over the box against the session's
  elevation band and max range (`SENSOR_ELEVATION_MIN_DEG`/`MAX_DEG`, `SENSOR_MAX_RANGE_M`,
  defaults −15°/+15°/100 m for a level VLP-16; per-session override via `create_session`
  `metadata.sensor_fov`). A chunk that receives points counts regardless of the geometry test.
  Cost is O(chunks) per batch, not O(voxels).
- **Voxel baseline** `o0`: the chunk's opportunity count when the voxel first appeared. Its own
  opportunities are `chunk.opportunities − o0 + 1`, and its ratio is `n / opportunities`.
- **Filter** `{ min_hits, min_ratio }` in `viewer_view`: a voxel is served when
  `n ≥ min_hits` and `ratio ≥ min_ratio`. Coarser LOD levels bin only the survivors. The live
  overlay is never filtered.

Counters are persisted with the chunk (`.acc` v2 carries `o0` per voxel; the `chunks` row carries
`opportunities` and `fov_sequence`) and rebuilt by log replay, full rebuilds, and partial rebuilds,
with the same idempotency guard the point data uses (`fov_sequence`, like `applied_sequence`). A
crash mid-partial-rebuild can leave counters of non-rebuilt chunks slightly stale; they are a
heuristic, not data.

## Measured

`pcv-align-demo --fliers 0.02 --azimuth-steps 1800` publishes the synthetic room at VLP-16
density (28.8k points per spin, 16 rings over ±15°) with 2 % one-off artefact returns at random
ranges. Publishing the same scene with `--fliers 0` gives the wall voxel set, so a flier voxel is
one present only in the fliers session. Filters were evaluated at the store level over all
chunks (81 batches, 234k wall voxels, 66.5k flier voxels):

| Filter | Fliers removed | Wall voxels lost |
|---|---|---|
| min hits 2 | 87.6 % | 12.5 % |
| min hits 3 | 96.5 % | 23.2 % |
| min ratio 0.1 | 86.3 % | 38.9 % |
| min ratio 0.25 | 95.0 % | 68.8 % |
| min ratio 0.5 | 97.5 % | 86.2 % |
| hits 2 + ratio 0.25 | 99.4 % | 69.4 % |

**Reading it:** the hit count is the useful knob; the ratio, as counted here, is not. A 16-ring
sensor samples elevation sparsely: at 4 m the rings are ~14 cm apart, so a 4 cm wall voxel lies on
a ring for only a fraction of the batches whose field of view covers its chunk. Chunk-level
opportunities therefore over-count for every voxel between rings, and a ratio threshold that
removes fliers also removes most of the wall. The wall voxels that `min hits 2` loses are the
ones a ring crossed exactly once during the walk; on a real capture where the sensor lingers they
would accumulate hits. ⚠ synthetic only; no real VLP-16 data yet.

The field-of-view pass itself is cheap: the ingest benchmark shows no measurable change (p50 per
batch within noise of the pre-filter 22 ms).

## Recommended use for now

Start with `min hits 2` (first-order flier rejection, cheap, safe) and leave `min ratio` at 0.
Raise `min hits` while the sensor dwells. Treat `min ratio` as experimental until the per-voxel
counting below exists.

## Next

- ~~**Ring-aware, per-voxel opportunities.**~~ **Measured 2026-12-11: negative result —
  do not build.** The implementation (per-voxel ring-band sweep, sub-tiling bands at 0.35× the
  ring spacing, `.acc` v3 with a per-voxel count) was built and evaluated against the fliers
  scenario above; it does **not** pass this acceptance test. On both scenes (540k+ voxels each,
  `scripts/measure-filter.ts`, stride 2): at `min ratio 0.25` the ring-aware counter loses
  **46 % of solid voxels (n ≥ 10)** vs the chunk-level 31 %, and keeps *more* one-off voxels —
  worse on both axes. The structural reason no band tuning can fix: walls want tight bands
  (in-band-but-unhit is ~half the band width for a 4 cm voxel) while fliers want wide bands
  (their opportunities must inflate), so the (n, ro) statistics of a flier and a wall voxel
  converge as bands tighten and diverge from usefulness as they widen. The hit count `n`
  remains the only reliable flier knob; "aimed but occluded" — the walker, moved objects —
  is not separable from "aimed but thin-beam-missed" by opportunity counting alone. The
  implementation was reverted; the dynamics signal needs the ray-evidence pass below.
- **Ray clearing** as a post-alignment pass in the sidecar, off the log, never on the ingest
  path. Clearing against a drifted trajectory carves holes in real walls, so it belongs after
  loop closure. The Livox project's vectorised Amanatides–Woo is the reference. This is now
  the primary path for the movable-vs-solid probability and for dynamic-object detection.
- **Temporal decay** for dynamic scenes (a person walking through the room) rides on the ray
  evidence above (hit-then-cleared voxels are the movers), not on opportunity counting.

## Offline ray-traversal cleaning (2026-12-14)

`scripts/clean-session-rays.py` runs an offline pass-through analysis over a session's `.log`
(respecting `.trim.json` and installed pose corrections): for each batch it casts rays from the
sensor origin to `(endpoint - margin)` and counts how many times other rays shoot *through* an
occupied voxel. Solid walls block rays; moving targets and window ghosts get shot through.

Measured on trimmed `vlp16-batterywalk3-fixed` (`2,751` batches, `0.06 m` voxels, `--ray-stride 4`,
`min_hits=2`, `max_pass_ratio=2.0`):
- **Kept static voxels:** `205,156` of `332,069` (`61.8%`, `26.5M / 27.9M` points)
- **Removed:** `45,442` below `min_hits` + `81,471` shot-through (`24.5%`)

## Planned post-capture pipeline & goals

- **Composable post-capture workflows:** Keep raw captures lossless, let the user trim bad
  segments non-destructively (with UI undo/trim management outside timeline mode), and feed the
  trimmed capture into selectable pipelines (loop-closure alignment, ray-traversal cleaning,
  configurable histogram thresholding for consistent vs. transient returns, and surface/object
  cleanup).

## The operator in the map (2026-12-21, walk `walk-2026-12-20-221715-joined`)

The person carrying the dual-head rig shows up as a trail along the walk: head 0.54–0.68 m from the lidar,
the arm holding the rig, the other arm, feet. The ray cleaner above leaves them, probably because the head
shadows its own trail (⚠ unverified). Tried, on the 5070, results looked at in the viewer by the user:

| Approach | Removed | Result |
|---|---|---|
| `join-walk --min-range 0.8` | — | head mostly gone, arm still in; start-to-end 0.52 m against 0.22 m at 0.5 m. Cutting deep enough for the arm (~1.5 m) would lose most indoor data |
| Rig-frame cells filled in ≥ 20 % of spins, minus cells whose world voxel was hit from > 2.5 m, grown 1 cell | 1.9 % | removed set accurate; streak of the other arm, a foot and head points left |
| World voxels never hit from beyond X m | 4.5 % at 1.2 m, 24 % at 2 m, 56 % at 3 m | **does not work for this rig**: the tilted ±15° bands see most surfaces only from close by, so it eats real structure long before it reaches the feet |
| **Per-spin body cylinder** (below), plus the rig-frame cells | 8.1 % | **best so far**: trail, foot and head gone; some wall and ceiling removed, coverage of the kept map still good |

**Body cylinder.** In a level frame that turns with the rig, the body is a dense column centred 0.62 m beside
the rig. Each spin drops points within 0.45 m of the vertical line through it. Radius 0.35 / 0.45 / 0.55 m
removed 5.9 / 8.1 / 10.7 % (on the finished map). Static geometry survives because it is cut only in the spins
where the operator stood next to it.

**Up must come from the accelerometer.** The hand-run check took up from the walk's path (its smallest-spread
axis) and picked the sign by which side had more points: wrong. In the IMU's axes the accelerometer reads up
≈ +z, and the column around the operator confirms it: densest 0.1–0.6 m *below* the rig (chest, the arm
holding it), a flat ceiling 1.1–1.2 m above. So the `selfcheck3` cylinder stood upside down, reaching 1.6 m up
(the ceiling the user saw cut) and only 0.75 m down. Rig ≈ 1.3 m off the floor; top of the head ≈ 0.45 m
above the rig.

**Built in: `join-walk --remove-body`** (`src/body-filter.ts`, 2026-12-22). Applied to each joined cloud
before odometry; up = accelerometer low-passed over 1 s and turned by the gyro between samples
(as `gravity.py`), read only up to the spin's arrival. Cylinder 0.45 m, from 1.45 m below to 0.6 m above the
rig. On the 5070, walk `221715`, the same code with and without it:

| | end from start | path | removed |
|---|---|---|---|
| `-joined-3`, without | 0.22 m | 53.2 m | — |
| `-joined-4`, `--remove-body` | 0.20 m | 54.2 m | 7.86M points, 6.7 % (14 spins at the start uncut while gravity settled) |

The poses barely moved: 2 cm on one walk is within what a rerun could change, so this shows no harm rather
than a gain. ⚠ The cylinder's place and size fit one operator and one way of holding the rig; it is not
learned per walk. Not yet in the live join.

