# Camera integration roadmap: D435i capture through coloured cloud

> **Status:** ⬜ planned, agreed with Daniel 2026-12-26. Nothing here is built and no camera has
> been plugged into the rig. Every statement about the D435i's modes, formats and timestamps is
> ⚠ unverified until read off the real unit in phase 0. Rewritten 2026-12-26; the earlier version
> said the voxel store "already reserves `r, g, b` bytes per voxel", which is wrong: `VoxelEntry`
> (`crates/pcv-voxelstore/src/store.rs`) holds position sums, an intensity sum, a count and
> first/last spin, and `xyz_rgb_i_v1` is a wire format whose RGB `range_rgb()` computes from
> intensity.

## Decisions (Daniel, 2026-12-25/26)

- **Goals:** coloured cloud and semantic labels first; Gaussian splats later. The rig stays handheld.
- **First camera:** Intel D435i, one forward camera, recording **RGB + depth** on every walk. The
  depth stream is also the means of calibrating the camera against the lidars.
- **Host:** bench the D435i on the Wyse 3040 first. If it cannot keep up, replace the 3040 (one
  host, one clock); do not add a second computer.
- **Later candidate:** a 16 MP Sony USB (UVC) module with a 270° fisheye lens.
- **Colour** is a derivation stage with its own artifact, not fields on `VoxelEntry`
  ([`decisions/0012`](./decisions/0012-camera-frames-on-rig-cam-colour-as-a-dag-artifact.md)).

Prior work reused: `robotics/livox_handheld_scanner/docs/VOXEL_COLOR_MAP.md` and
`cam_lidar_calib_handoff.md` (D435i + Livox, mid-2026). Its findings: last-write-wins colour is
blotchy; the pose must be interpolated to each image's own timestamp; lock exposure and white
balance; gate on a static single-frame projection; mount dimensions give translation only, so
rotation must be measured.

## What the existing pipeline gives a camera

- A gravity-aligned pose per spin at 10 Hz from `pcv-mapper` (`PlacedCloud.pose_t`/`pose_q`,
  `trajectory.bin`), so camera poses come from interpolation, not structure-from-motion.
- `RawFrame.rx_offset_us` is 3040 `CLOCK_MONOTONIC` (the forwarder uses `std::time::Instant`).
  Hypothesis: V4L2 buffer timestamps are on the same clock, so frames and lidar share a time base
  up to a fixed offset. Check in phase 0; the offset is solved in phase 2.
- Derivation stages (`mask`, `labels`, `geometry`) under `maps/<map_run_id>/`, to which `color` is
  added.

## Constraints

- **3040** ([`wyse-3040-capture-host.md`](./wyse-3040-capture-host.md)): Atom x5-Z8350, 1.8 GiB RAM,
  all four USB ports taken; `lidar-b` and Wi-Fi are on USB 2.0. The camera goes on a powered USB 3
  hub on the front port, next to the buffer SSD.
- **Coverage:** the two VLP-16s see nearly the full sphere; one forward camera colours only what
  the rig is pointed at.
- **Splats pull the other way:** they want dense, sharp, overlapping, exposure-consistent views.
  Colour and labels tolerate a few frames per second.

## Phase 0: bench on the 3040 (gate, no project code) ⬜

1. `lsusb -t` shows the D435i at 5000M. `v4l2-ctl --list-devices` and `--list-formats-ext` per
   node: which colour formats (MJPEG, or only YUYV?) and whether depth appears as Z16.
2. Choose the capture API from step 1: plain V4L2 if colour and Z16 depth both stream with kernel
   timestamps (the Sony UVC module can then share the code); librealsense2 otherwise.
3. Read the factory calibration once (`rs-enumerate-devices -c`): colour and depth intrinsics,
   depth-to-colour extrinsics. Save it in the repo as the unit's calibration file.
4. Load test during a real dual-lidar capture with colour 1920x1080 and depth 848x480 streaming
   and a throwaway capture-and-JPEG-encode loop at 2, 5 and 10 fps. Record lidar UDP drops
   (`RcvbufErrors`, forwarder counters), per-core CPU, RAM, frame-interval jitter, encoded frame
   sizes, and SSD spool write speed with the camera on the same hub.

**Gate:** zero lidar drops and steady frame intervals at 2 fps or more: continue on the 3040 at
the highest rate that passed. Otherwise choose a replacement host before phase 1. Results go into
`wyse-3040-capture-host.md` as measured rows.

## Phase 1: capture and archive (`RIG_CAM`) ⬜

- **Proto:** `CamFrame { capture_id, cam_id, stream (COLOR | DEPTH), frame_seq, mono_us,
  exposure_us, width, height, encoding (JPEG | Z16_ZSTD), payload }` on
  `rig.<capture_id>.cam.<cam_id>`, JetStream stream `RIG_CAM`, one frame per message. `mono_us` is
  the kernel buffer timestamp. Camera calibration rides in `CaptureStart.extrinsics_json`.
- **Edge:** the camera is a sensor of the one rig capture, so it lives in `pcv-edge-forwarder`,
  on its **own spool and publish lane**: a camera backlog never sits ahead of lidar batches, and a
  camera fault stops only the camera lane. Exposure and white balance are locked at capture start.
- **Server:** `pcv-archiver` appends `cam.pbseq` beside `rig.pbseq` with the same dedupe,
  torn-tail and completion handling. `RIG_CAM` has its own byte limit. `pcv-mapper` is untouched.
- ⚠ unverified: that a 1080p JPEG and a compressed 848x480 depth frame fit the 1 MB NATS
  `max_payload` (`deploy/v2/nats-server.conf`). Measured in phase 0.

## Phase 2: rig-from-camera calibration and time offset ⬜

Depth-assisted and target-less, as an offline tool in `alignment/pcv_align`.

1. Calibration recording: a cluttered corner at 1 to 3 m, slow translation plus deliberate
   rotation about all three axes, then 10 s held still.
2. For each depth frame: deproject, move into the colour frame with the factory extrinsics, place
   with the trajectory pose at `mono_us + dt`, and register against the session's refined lidar
   map. Solve one rigid `rig_from_cam` over all frames, with a search over `dt`.
3. Result (rotation, translation, `time_offset_us`, source, residual) goes into the rig config
   beside `a_from_b` (`crates/pcv-head/src/extrinsics.rs`).
4. **Static-frame gate:** project the lidar points of the held-still stretch onto one RGB frame
   and write an overlay image. Depth edges must sit on photo edges: shifted but straight means
   extrinsics, warped means intrinsics. No colour stage runs until this passes.

## Phase 3: colour as a DAG stage ⬜

Stage `colorize`, kind `color`, inputs `map` + `mask`, output `artifacts/<run_id>.pcvc`.

- Per colour frame: pose interpolated to `mono_us + dt`, times `rig_from_cam`; project surviving
  voxels through the camera model; z-buffer occlusion, cross-checked against the recorded depth
  image where that is valid.
- Sampling, weights and the per-voxel accumulator: [`voxel-color-fusion.md`](./voxel-color-fusion.md)
  (weight-blind reservoir of 32 samples, weighted cluster mean, narrow weight range).
- `.pcvc`: RGBA per voxel (A = 0 where unseen) plus a diagnostic byte, streamed as `chunk_colors`
  in the same order as `derive_chunk` / `derive_chunk_labels`. Viewer colour-mode toggle;
  uncoloured voxels fall back to intensity. `export` writes RGB into the PLY.

## Later (outline only) ⬜

- **Semantic labels:** 2D instance segmentation on a GPU host over `cam.pbseq` frames, masks voted
  onto existing `clusters` / `planes` runs as a `labels` stage, reusing phase 3's projection.
- **Sony 16 MP fisheye:** same capture path; needs a fisheye intrinsic calibration, a larger NATS
  payload or frame chunking, and probably the replacement host.
- **Splats:** dense capture; COLMAP-format export from the trajectory and calibration; rolling
  shutter handled with per-row poses from the 200 Hz gyro and the trajectory, by undistorting or
  by a trainer with a rolling-shutter camera model (⚠ unverified which trainers have one). Motion
  blur is not correctable afterwards: it needs short exposure at capture.
