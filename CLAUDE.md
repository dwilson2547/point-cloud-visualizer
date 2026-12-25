# point-cloud-visualizer (v2) — Agent Guide

Read this before touching any code. For full architecture and measurements, see
[`docs/DESIGN-V2.md`](docs/DESIGN-V2.md) and [`docs/derivation-dag-design.md`](docs/derivation-dag-design.md).

## What this system IS (and IS NOT)

- **It IS** a single-rig, compiled **Rust + NATS JetStream + Protobuf** pipeline with a C++ `rko_lio`
  odometry worker and a zero-build vanilla JS/Three.js viewer (`public/`, vendored Three.js).
- **It IS NOT** the retired v1 TypeScript server. There is no `src/`, no `package.json`, no dual
  per-lidar servers on 8080/8081, no Apache Iggy, and no `.log` batch logs. Do not reintroduce any
  of them.

## Services & Hosts

- **Capture rig (`3040tc-1`)**: `pcv-edge-forwarder` captures both VLP-16s + BNO085 IMU into one
  rig stream, spools locally to SSD on link loss, and publishes `RigFrameBatch` to NATS JetStream
  (`RIG_RAW`). Phone control runs via `edge/pcv-bt-agent` + `edge/pcv-edge-ctl`.
- **Server node (`5070n1`)**:
  - `pcv-nats` — NATS JetStream broker (`RIG_RAW`, `RIG_PLACED`)
  - `pcv-archiver` — writes immutable `/home/daniel/pcv-recordings-v2/<session_id>/rig.pbseq`
  - `pcv-mapper` — consumes `RIG_RAW`, pairs dual VLP-16 + IMU, runs `rko_lio` (live default
    `0.25 m` voxel size for real-time headroom), publishes `PlacedCloud` to `RIG_PLACED`
  - `pcv-scene-server` (`:8080`) — fuses `RIG_PLACED` into per-map voxel stores under
    `/home/daniel/pcv-scene-v2/<session_id>/maps/<map_run_id>/`, serves static `public/`, HTTP
    pipeline API, and WebSocket `/ws/view` (`q8_chunk_v3`, `chunk_labels`, `xyzi_q4_v2`).

## Derivation DAG Contract (Do Not Break)

1. **`map_run_id` is always explicit** on `POST /sessions/:id/runs` and must refer to a `"done"`
   map run. Never silently default to `"default"`.
2. **Offline `0.10 m` refine** (`POST /sessions/:id/maps`) spawns `pcv-mapper --replay-pbseq <path> --publish`
   directly from `rig.pbseq` into a new `maps/<map_run_id>/` without disturbing the live map.
3. **Composable stages** (`crates/pcv-scene-server/src/pipeline.rs`):
   - `clean` (`kind: mask`, `.pcvm`) — 3D DDA ray-trace validation, caches `ray_counts_s<stride>.pcvr`
   - `floater` (`kind: mask`, `.pcvm`) — neighborhood outlier removal
   - `planes` (`kind: labels`, `.pcvl` + `planes.json`) — **normal-guided voxel region growing**
     (parallel 3×3 PCA normals + curvature-ordered BFS + local 1 m² XY Z-envelope). Do **not**
     revert to global point-to-plane RANSAC (it slices multi-room scans into horizontal pancakes
     with 0 walls).
   - `clusters` (`kind: labels`, `.pcvl` + `clusters.json`) — **DBSCAN** over non-structural voxels.
     Accepts a `planes` run as `parent_run_id`, walks up to inherit the ancestor mask, excludes
     `Floor`/`Wall`/`Ceiling` + `plane_margin_m`, and **keeps** mid-height `Plane` surfaces
     (beds/tabletops/counters).
   - `export` (`kind: geometry`, `.ply`) — binary PLY export.
4. **Chunk + label ordering**: `derive_chunk` and `derive_chunk_labels` in `pcv-voxelstore` MUST
   iterate surviving voxels/coarse cells in identical deterministic order so `aLabel` aligns 1:1
   with vertex positions on the GPU.

## Build, Test & Deploy

Both dev machine and `5070n1` run Ubuntu (GLIBC 2.39), so release binaries cross-deploy directly:

```bash
# Test all Rust crates + check viewer JS syntax
cargo test --workspace
node --check public/viewer.js

# Build & deploy pcv-scene-server + viewer to 5070n1
cargo build --release -p pcv-scene-server
scp target/release/pcv-scene-server daniel@5070n1:/tmp/pcv-scene-server
scp public/viewer.js public/index.html daniel@5070n1:/home/daniel/workspace/tools/point-cloud-visualizer/public/
ssh daniel@5070n1 "sudo systemctl stop pcv-scene-server && sudo mv /tmp/pcv-scene-server /usr/local/bin/pcv-scene-server && sudo chmod +x /usr/local/bin/pcv-scene-server && sudo systemctl start pcv-scene-server"
```
