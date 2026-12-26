---
kind: decision
status: accepted
date: 2026-12-26
depends_on: [0011]
source: docs/camera-and-vision-roadmap.md
---

# 0012 — Camera frames go on their own stream; colour is a derivation artifact

## Context

The rig is getting a camera (D435i first). Two places could have absorbed it: the raw lidar
stream, and the voxel record. Neither is built yet; this fixes the shape before code exists.

## Decision

1. **Camera frames are published on `RIG_CAM`** (`rig.<capture_id>.cam.<cam_id>`), one frame per
   message, under the same `capture_id` as the lidar capture, and archived as `cam.pbseq` beside
   `rig.pbseq`. They never go into `RIG_RAW`.
2. **The camera is captured by `pcv-edge-forwarder`**, not a separate daemon or a second
   computer, on its own spool and publish lane.
3. **Colour is a derivation stage** (`colorize`, kind `color`) writing a per-voxel `.pcvc`
   artifact. `VoxelEntry` gains no colour fields.

## Why

- **Separate stream:** lidar batch size and mapper latency stay as measured in `DESIGN-V2.md`; a
  slow link delays pictures, not the map. `pcv-mapper` needs no change.
- **One host, one forwarder:** colour projection is most sensitive to camera-to-trajectory timing.
  One host keeps every sensor on one `CLOCK_MONOTONIC`; a second computer would add clock sync to
  the error budget. It also keeps invariant 1 of `DESIGN-V2.md`: one rig, one capture session.
- **Own lane:** "never drop a received frame" (invariant 3) must hold for lidar whatever the
  camera does.
- **Derived colour:** colour depends on calibration, time offset, visibility and weights, all of
  which will be revised. As an artifact it is re-run from `cam.pbseq` without touching the map, the
  same way masks and labels are.

## Not measured

Everything here is ⬜ planned. Whether the 3040 can carry the camera at all is phase 0 of the
roadmap; if it cannot, the host is replaced and this decision stands.
