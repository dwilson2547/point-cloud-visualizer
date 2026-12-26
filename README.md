# Point Cloud Visualizer (v2)

Real-time dual-VLP-16 + BNO085 LiDAR capture, odometry, voxel fusion, and interactive 3D
segmentation pipeline built in **Rust + NATS JetStream + Protobuf + Three.js**.

```
Dual VLP-16 + BNO085 IMU
   │  (Wyse 3040: 3040tc-1)
   ▼
pcv-edge-forwarder ──► SSD spool (on link loss)
   │  NATS JetStream: RIG_RAW (RigFrameBatch, Protobuf)
   ▼
┌─────────────────────────────── Wyse 5070 (5070n1) ───────────────────────────────┐
│  pcv-nats       :4222   JetStream broker (RIG_RAW, RIG_PLACED)                   │
│  pcv-archiver           writes immutable /home/daniel/pcv-recordings-v2/<id>/rig.pbseq
│  pcv-mapper             pairs dual VLP-16 + IMU → rko_lio (0.25 m live) → RIG_PLACED
│  pcv-scene-server :8080 fuses PlacedCloud → multi-map voxel store + DAG stages   │
│                         + WebSocket /ws/view (q8_chunk_v3 + chunk_labels)        │
└──────────────────────────────────────────────────────────────────────────────────┘
   │  HTTP + WebSocket (:8080)
   ▼
public/ (vanilla Three.js WebGL viewer, vendored Three.js, zero npm build)
```

---

## Architecture & Crate Map

| Path | Role |
|---|---|
| `crates/pcv-proto` | Protobuf v2 definitions (`proto/pcv/v2/capture.proto`) + `.pbseq` length-prefixed framing |
| `crates/pcv-vlp16` | Velodyne VLP-16 UDP packet parser & per-spin accumulator |
| `crates/pcv-head` | Rigid dual-VLP-16 + BNO085 head calibration (`head.json`) & sensor-to-rig transforms |
| `crates/pcv-spool` | Crash-safe local disk spool for `pcv-edge-forwarder` on `3040tc-1` |
| `crates/pcv-edge-forwarder` | Thin capture daemon on `3040tc-1`: captures both VLP-16s + IMU into one rig stream |
| `crates/pcv-archiver` | Subscribes to `RIG_RAW` and appends immutable `rig.pbseq` per session |
| `crates/pcv-mapper` | Pairs dual-lidar spins + IMU, runs `clients/rko-lio`, publishes `PlacedCloud` (live `0.25 m` or `--replay-pbseq <path> --publish` at `0.10 m`) |
| `crates/pcv-voxelstore` | Chunked 2.5 cm voxel store, `q8_chunk_v3` GPU timeline chunks, `.pcvm` masks, `.pcvr` ray counts, `.pcvl` labels (`planes` normal-guided region growing + `clusters` DBSCAN), `.ply` export |
| `crates/pcv-scene-server` | Axum HTTP + WebSocket server (`:8080`), multi-map session manager, Derivation DAG runner, static `public/` |
| `clients/rko-lio/` | Python/C++ RKO-LIO odometry worker used by `pcv-mapper` |
| `public/` | Browser viewer (`index.html`, `viewer.js`, `vendor/three.module.js`) — no bundler |
| `deploy/v2/` | systemd unit files (`pcv-nats`, `pcv-archiver`, `pcv-mapper`, `pcv-scene-server`, edge units) + `nats-server.conf` |
| `edge/` | Phone BLE control agent (`pcv-bt-agent`) & edge controller (`pcv-edge-ctl`) on `3040tc-1` |
| `firmware/` | ESP32 BNO085 IMU firmware |
| `hardware/` | KiCad carrier PCB for ESP32 + BNO085 |
| `alignment/` | Offline pose-graph loop-closure sidecar |
| `scripts/` | Hardware bringup & Windows relay utilities (`velodyne-bringup.sh`, `windows-*.ps1`) |

---

## Derivation DAG & Pipeline Stages

Every recorded session keeps its immutable `rig.pbseq` and can hold multiple **map runs** under
`maps/<map_run_id>/` (e.g., live `default` at `0.25 m` + offline `refine-*` at `0.10 m` via
`POST /sessions/:id/maps`). Each map run supports composable, non-destructive stages served on top
of the base voxel chunks:

| Order | Stage | Kind | Inputs | Outputs | Method |
|---:|---|---|---|---|---|
| 1 | `clean` | `mask` | `map`, `mask` | `.pcvm` (+ cached `ray_counts_s<stride>.pcvr`) | 3D DDA ray-trace pass-through validation |
| 2 | `floater` | `mask` | `map`, `mask` | `.pcvm` | Neighborhood support outlier removal |
| 3 | `occlude` | `mask` | `map`, `mask` | `.pcvm` | Two-pass solid-barrier ray-occlusion clean (removes interior mirror/TV reflections whose rays penetrated solid walls or ceilings) |
| 4 | `planes` | `labels` | `map`, `mask` | `.pcvl` + `planes.json` | Parallel 3×3 PCA normals + curvature-ordered BFS region growing + local 1 m² Z-envelope (`Floor`, `Wall`, `Ceiling`, `Plane`) |
| 5 | `clusters` | `labels` | `map`, `mask`, `labels` | `.pcvl` + `clusters.json` | DBSCAN object clustering; excludes `Floor`/`Wall`/`Ceiling` + `plane_margin_m` while keeping mid-height `Plane` surfaces (beds, tables, counters) |
| 6 | `export` | `geometry` | `map`, `mask` | `.ply` | Binary PLY export |

### Planned Cleanup Stages (TODO)

- **Plane-sealed barriers in `occlude`:** optionally rasterize detected wall/ceiling `planes` (filling rectangular holes like TVs, exterior windows, and upper wall gaps) into `barrier_occ`, while carving open a `~0.6 m` corridor around `trajectory.bin` so walked-through doorways stay open. Blocks rays shooting through windows or unbacked wall gaps in a single pass.
- **Component-size filter on `floater` (`min_component_voxels`):** 3D connected-component pass (e.g., `0.3 m` grid) that prunes small detached outdoor clumps seen through windows (typically `< 1,500` voxels each) while keeping the connected building interior.
- **Mirror-symmetry detection (for exterior-wall mirrors/TVs):** detect interior cutouts in `planes` walls and test whether points behind the cutout reflect across the wall plane onto real room geometry (handles reflective surfaces with no scanned room behind them).
- **Free-space flood fill (`interior`):** 3D flood fill starting from the rig trajectory stopping at solid surfaces, pruning disconnected attic/exterior voids (also strips outdoor trees/yard seen through windows).

- **Mask layers (`.pcvm`)** filter surviving voxels server-side before encoding `q8_chunk_v3` chunks.
- **Label layers (`.pcvl`)** stream as aligned `chunk_labels` (`2 B/pt`) alongside `q8_chunk_v3` and
  render on the GPU via `aLabel` with per-class toggles and 15-color palette cycling for clusters.
- **Timeline scrubbing** runs on the GPU using per-voxel `first_spin`/`last_spin` in `q8_chunk_v3`
  and `trajectory.bin` (`PCVT`).

---

## On-Disk Layout (`5070n1`)

```text
/home/daniel/pcv-recordings-v2/<session_id>/
  rig.pbseq                           # immutable raw dual-VLP-16 + IMU recording

/home/daniel/pcv-scene-v2/<session_id>/
  session.json                        # active_map_id + session metadata
  maps/<map_run_id>/
    map.json                          # status, voxel_size_m, params, counts
    placed.pbseq                      # PlacedCloud frames for this map run
    chunks/                           # 2.5 cm voxel chunks
    trajectory.bin                    # PCVT rig trajectory
    ray_counts_s<stride>.pcvr         # cached DDA ray pass-through counts per ray_stride
    runs/                             # per-run metadata JSON
    artifacts/                        # <run_id>.pcvm, <run_id>.pcvl, <run_id>.planes.json, <run_id>.clusters.json, <run_id>.ply
```

---

## Build, Test & Deploy

```bash
# Run Rust unit tests across the workspace
cargo test --workspace

# Check viewer JS syntax
node --check public/viewer.js

# Build release binaries
cargo build --release -p pcv-scene-server -p pcv-mapper -p pcv-archiver

# Deploy pcv-scene-server + viewer to 5070n1
scp target/release/pcv-scene-server daniel@5070n1:/tmp/pcv-scene-server
scp public/viewer.js public/index.html daniel@5070n1:/home/daniel/workspace/tools/point-cloud-visualizer/public/
ssh daniel@5070n1 "sudo systemctl stop pcv-scene-server && sudo mv /tmp/pcv-scene-server /usr/local/bin/pcv-scene-server && sudo chmod +x /usr/local/bin/pcv-scene-server && sudo systemctl start pcv-scene-server"
```

Viewer URL: `http://5070n1:8080/`  
Health check: `curl http://5070n1:8080/health`

---

## Key Documentation

- [`CLAUDE.md`](CLAUDE.md) — concise agent guardrails & invariants
- [`docs/DESIGN-V2.md`](docs/DESIGN-V2.md) — v2 hardware/network/NATS architecture & benchmarks
- [`docs/derivation-dag-design.md`](docs/derivation-dag-design.md) — Derivation DAG, multi-map refine, `.pcvl` & segmentation design
- [`docs/dual-vlp16-head.md`](docs/dual-vlp16-head.md) — rig geometry & calibration
- [`docs/wyse-3040-capture-host.md`](docs/wyse-3040-capture-host.md) & [`docs/wyse-5070-server-node.md`](docs/wyse-5070-server-node.md) — host setup & networking
- [`docs/rko-lio.md`](docs/rko-lio.md) — RKO-LIO odometry notes
- [`docs/phone-control.md`](docs/phone-control.md) & [`docs/recording-away-from-home.md`](docs/recording-away-from-home.md) — field capture workflow
- [`docs/issues/`](docs/issues/), [`docs/decisions/`](docs/decisions/), [`docs/notes/`](docs/notes/) — incident reports, ADRs, and agent notes
