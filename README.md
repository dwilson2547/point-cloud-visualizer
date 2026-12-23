---
tier: project
domain: tools
status: active
---

# point-cloud-visualizer

A live point cloud streaming server and viewer. Publishers stream point batches plus pose/odometry
over WebSocket; the server logs every batch, fuses it into a bounded voxel world model, and serves
viewers a view-driven, level-of-detail base layer plus a low-latency live overlay. A Python sidecar
closes loops in the odometry after the fact and the server re-fuses from its log. The viewer is a
small Three.js page; Potree is a reference in `../potree/`, not a dependency.

Its main use now is a handheld rig that maps houses: two VLP-16 lidars and an IMU, carried through the rooms.

Changelog and version: [`CHANGELOG.md`](CHANGELOG.md). Open work: [`TODO.md`](TODO.md).

## Mapping a house with the rig

| | |
|---|---|
| **Rig** | two VLP-16s on one head and a BNO085 IMU ([`dual-vlp16-head.md`](docs/dual-vlp16-head.md)) |
| **Capture host** | Wyse 3040 on the rig: sends raw packets, keeps them on an SSD during a dropout ([`wyse-3040-capture-host.md`](docs/wyse-3040-capture-host.md)) |
| **Control** | a phone page over Bluetooth ([`phone-control.md`](docs/phone-control.md)) |
| **Server** | Wyse 5070, one server process per lidar, ports 8080 and 8081 ([`wyse-5070-server-node.md`](docs/wyse-5070-server-node.md)) |

Start and Stop on the phone make two recordings, `walk-<date>-<time>-a` and `-b`. The finished map is made from both of
them afterwards, on the 5070:

```bash
ssh daniel@5070n1.local join-walk --remove-body   # KISS-ICP plus gyro; the map is <walk>-joined
ssh daniel@5070n1.local rko-walk                  # the same walk with RKO-LIO; the map is <walk>-rko
```

`--remove-body` cuts out the person carrying the rig; `rko-walk` does so by itself. Which of the two is better is
[still being measured](docs/rko-lio.md). The whole procedure, with what can go wrong:
[`recording-away-from-home.md`](docs/recording-away-from-home.md).

## Goals

- Accept live client streams of point batches plus pose/odometry.
- Persist a room- or site-scale point cloud that updates over time.
- Support low-latency viewer updates without rebuilding the entire dataset for every change.
- Reuse Potree where it helps, while keeping the backend free to evolve beyond Potree's static
  dataset assumptions.
- Track recordings by negotiated session ID so multiple capture sessions can be persisted and
  resumed cleanly.

## Shape

1. **Ingest** point batches, pose/odometry and session metadata over WebSocket
   ([`docs/protocol-v1.md`](docs/protocol-v1.md)), or consume them from an Apache Iggy stream
   ([`docs/pubsub.md`](docs/pubsub.md)). In **raw capture mode** the client forwards raw VLP-16
   packets and the server runs odometry itself (KISS-ICP in a per-session worker;
   [`docs/decisions/0010`](docs/decisions/0010-raw-packet-inlet-with-server-side-odometry.md)).
2. **Log** every batch as sent to a per-session append-only log; ack after one fsync
   ([`docs/batch-log.md`](docs/batch-log.md)).
3. **Fuse** into per-chunk voxel accumulators with hit and opportunity counts; chunk files are a
   checkpointed cache of the log ([`docs/phase-2-voxel-fusion-lod.md`](docs/phase-2-voxel-fusion-lod.md),
   [`docs/observation-filter.md`](docs/observation-filter.md)).
4. **Serve** a view-driven LOD base layer refreshed by append-only deltas, plus a live overlay
   culled per viewer, in quantised formats.
5. **Align** after the fact: a pose graph with ICP-verified loop closures installs corrected poses
   and the server re-fuses only what moved ([`docs/alignment.md`](docs/alignment.md)).

Publishers own odometry by default (the KISS-ICP client does scan matching on the sensor side);
the server's alignment layer corrects it rather than replacing it. In raw capture mode the roles
invert: a thin forwarder streams raw packets over WS and the server runs the odometry
(decisions/0010) — the capture host needs nothing but the forwarder. Potree-format snapshot
export from the original plan has not been built and is not currently planned; the decisions that
shaped the current design are recorded in [`docs/decisions/`](docs/decisions/).

## Project docs

The rig:

- [`docs/recording-away-from-home.md`](docs/recording-away-from-home.md) — taking the rig and the 5070 to another network, recording, and making the map
- [`docs/dual-vlp16-head.md`](docs/dual-vlp16-head.md) — the two-lidar head: alignment, joining the clouds after a walk or live
- [`docs/wyse-3040-capture-host.md`](docs/wyse-3040-capture-host.md) — the capture host on the rig
- [`docs/wyse-5070-server-node.md`](docs/wyse-5070-server-node.md) — the server, and how much it can keep up with
- [`docs/phone-control.md`](docs/phone-control.md) — starting and stopping from a phone
- [`docs/nuc-capture-relay.md`](docs/nuc-capture-relay.md) — the Skull Canyon NUC, the capture host before the 3040
- [`docs/recordings.md`](docs/recordings.md) — where recordings go, on every machine, and copying them
- [`docs/reference-walks.md`](docs/reference-walks.md) — end-to-end tests on recorded walks: `npm run e2e`
- [`docs/rko-lio.md`](docs/rko-lio.md) — RKO-LIO as a second way to map a recorded walk, and how it compares
- [`docs/vlp16-moving-odometry.md`](docs/vlp16-moving-odometry.md) — odometry on the server with the BNO085 IMU: deskew, clocks, range gate

The server and other publishers:

- [`docs/architecture.md`](docs/architecture.md) — initial backend and viewer architecture
- [`docs/protocol-v1.md`](docs/protocol-v1.md) — draft WebSocket ingest protocol for v1
- [`docs/batch-log.md`](docs/batch-log.md) — append-only batch log: durability, checkpoint, replay
- [`docs/alignment.md`](docs/alignment.md) — pose graph + loop closure sidecar and the corrections layer
- [`docs/observation-filter.md`](docs/observation-filter.md) — hits/opportunities counters and the serve-time artefact filter
- [`docs/pubsub.md`](docs/pubsub.md) — the Apache Iggy consumer: batch-log records as messages, one topic per session
- [`docs/phase-2-voxel-fusion-lod.md`](docs/phase-2-voxel-fusion-lod.md) — voxel fusion + LOD design
- [`docs/vlp16-client.md`](docs/vlp16-client.md) — recommended Velodyne VLP-16 publisher setup
- [`docs/vlp16-kiss-icp.md`](docs/vlp16-kiss-icp.md) — IMU-free moving VLP-16 trial with KISS-ICP
- [`docs/vlp32-client.md`](docs/vlp32-client.md) — first-pass Velodyne VLP-32 publisher setup
- [`docs/pipeline-studio-ui-design.md`](docs/pipeline-studio-ui-design.md) — the viewer's processing pipeline and its runs
- [`docs/issues/`](docs/issues/) — problems that took real debugging, by date
- [`docs/decisions/`](docs/decisions/) — requirement, decision and outcome nodes (`scope-creep`)
- [`docs/notes/README.md`](docs/notes/README.md) — atomic project notes index

## What exists

A TypeScript server (`src/`), a Three.js viewer (`public/`), Velodyne and synthetic publishers
(`src/*-client.ts`, `src/synthetic-publisher.ts`, `clients/kiss-icp/`), the odometry workers
(`clients/kiss-icp/`, `clients/rko-lio/`), the two ways to map a recorded walk (`scripts/join-walk`,
`scripts/rko-walk`), the rig's phone control and IMU firmware (`edge/`, `firmware/`) and the alignment
sidecar (`alignment/`). The server provides:

- `GET /healthz` for health and protocol metadata
- `GET /storage` for chunk-store summary
- `GET /sessions` for restored and active session summaries
- `GET /sessions/:sessionId/chunks` for persisted chunk metadata
- `GET /sessions/:sessionId/log` for the raw batch log
- `GET|PUT|DELETE /sessions/:sessionId/pose-corrections` and `POST /sessions/:sessionId/rebuild`
  for the alignment layer
- `GET /sessions/:sessionId/timeline` and `GET|PUT|DELETE /sessions/:sessionId/trim` for
  client-side timeline scrubbing and non-destructive session trimming (`data/poses/<id>.trim.json`)
- `GET|POST /sessions/:sessionId/runs` and `GET /pipeline/stages` for processing jobs started from the viewer
- `scripts/clean-session-rays.py` for offline ray-traversal cleaning (moving-target and window
  ghost removal)
- `WS /ws/ingest` for publisher connections
- an optional Apache Iggy consumer as a second inlet (`IGGY_HTTP_URL`; [`docs/pubsub.md`](docs/pubsub.md))
- `WS /ws/view` for viewer connections
- an append-only per-session batch log under `data/log/` — the durability anchor; one write and
  one fsync per accepted batch (see [`docs/batch-log.md`](docs/batch-log.md))
- SQLite-backed session/chunk metadata under `data/metadata.sqlite` (WAL mode)
- fused world-space `.bin` chunks plus exact accumulator `.acc` sidecars under `data/chunks/`, a
  cache derived from the log and checkpointed incrementally
- session recovery from SQLite plus log replay, so persisted recordings remain viewable and
  resumable after a restart or crash
- bounded dirty chunk buffers with flush-on-threshold, cache pressure, and session close
- bounded in-memory pose tracking
- live viewer fan-out of accepted point batches
- view-driven LOD base layer refreshed by append-only deltas (`npm run meter:viewer` measures a
  viewer's keyframe, delta and overlay bytes)
- quantised wire formats: `xyzi_q4_v2` for ingest and `q8_chunk_v2` for the base layer, 7 bytes per
  point each, plus permessage-deflate on both WebSocket roles (`docs/protocol-v1.md`)
- a live overlay culled per viewer to the points inside its view, with an opt-out and a per-batch
  cap for slow links (viewer controls: overlay, max pts)
- a live-frame viewer mode: the newest batches within a short window (default 120 ms ≈ one spin)
  as a stand-alone view, swap-able with the accumulated world or shown side by side in a split
  view; the frame path sets `overlay_unculled` on `viewer_view` so the whole sweep survives a
  zoomed camera (viewer controls: accum / live frame / split, frame ms)
- a raw capture inlet: thin forwarders stream raw VLP-16 packets over WS and the server assembles
  spins and runs KISS-ICP in a per-session worker, publishing through the same durable path
  (`npm run forward:vlp16`; decisions/0010)
- an observation filter at serve time (viewer controls: min hits, min ratio)
- round splats sized from each chunk's LOD voxel spacing (`spacing_m` on `chunk_lod`/`chunk_delta`)
  plus an eye-dome lighting pass, Potree-style (viewer controls: size, edl, str)
- `WASD` + `Space`/`E` (up), `C`/`Q` (down), `Shift` boost traversal, plus an `orbit` / `walk`
  camera toggle for in-place look-around while moving through a scene

The write path appends each raw batch to the session log, then partitions its points into fixed
world chunks and fuses them into bounded voxel representatives in memory. Chunk files are rewritten
in the background by an incremental checkpoint, and anything not yet checkpointed is replayed from
the log at startup. Verified on a real walking capture (2026-12-11): a 780-spin handheld
VLP-16 walk through KISS-ICP odometry, 821 batches aligned with 112 ICP-verified loop
closures and a 0.60 m maximum drift correction, re-fused live (see
`docs/screenshots/2026-12-11/`).

## Quickstart

```bash
npm install
npm test
npm run build
./start.sh
```

The server listens on `http://localhost:8080` by default.

`npm test` skips what needs a real recording and says so. `npm run e2e` runs recorded walks through both mapping
pipelines and fails when a map gets worse; the recordings are not in git
([`docs/reference-walks.md`](docs/reference-walks.md)).

### Storage knobs

The chunk store is configurable by environment variables:

- `DATA_DIR` — root storage directory (default: `./data`)
- `CHUNK_SIZE_METERS` — world chunk edge length (default: `2`)
- `FLUSH_POINT_THRESHOLD` — flush a dirty chunk after this many buffered points (default: `50000`)
- `MAX_DIRTY_CHUNKS` — flush oldest dirty chunks when this cache size is exceeded (default: `128`)
- `MAX_CHUNKS_PER_BATCH` — reject a batch spanning more spatial chunks than this (default: `65536`, which no
  real spin reaches; a batch larger than `MAX_DIRTY_CHUNKS` is stored all the same)
- `MAX_POINTS_PER_BATCH` — hard ingest batch limit (default: `1000000`)
- `MAX_RETAINED_POSES` — recent poses retained per active session (default: `64`)
- `MAX_VIEWER_BUFFERED_BYTES` — disconnect viewers that stop consuming before their outbound queue
  exceeds this limit (default: `33554432`)
- `WS_DEFLATE` — set to `0` to disable permessage-deflate on both WebSocket endpoints
- `IGGY_HTTP_URL`, `IGGY_USERNAME`, `IGGY_PASSWORD`, `IGGY_STREAM`, `IGGY_CONSUMER`, `IGGY_POLL_MS`,
  `IGGY_PAGE_SIZE` — the pub/sub consumer; unset `IGGY_HTTP_URL` disables it
- `ODOM_WORKER_PYTHON` — interpreter for the raw-capture odometry worker
  (default: `clients/kiss-icp/.venv/bin/python`, run with cwd `clients/kiss-icp`)
- `RAW_ODOMETRY` — `off` only records raw captures, without odometry or a map of their own; for `src/live-join.ts`,
  which makes one map from two of them (default: `on`)
- `LIVE_REFRESH_MS` — coalescing interval for refreshing changed LOD chunks (default: `250`);
  refreshes send only the voxels added since the viewer's version (`chunk_delta`), with periodic
  keyframes
- `CHECKPOINT_TICK_MS` — how often the incremental checkpoint runs (default: `1000`)
- `CHECKPOINT_CHUNKS_PER_TICK` — chunk files one checkpoint tick may rewrite (default: `8`)
- `REFUSE_TOLERANCE_M` — a pose correction smaller than this does not re-fuse its batch (default:
  half the fusion voxel)
- `SENSOR_ELEVATION_MIN_DEG`, `SENSOR_ELEVATION_MAX_DEG`, `SENSOR_MAX_RANGE_M` — default sensor
  field of view for the observation counters (default: `-15`, `15`, `100`; per-session override
  via `create_session` `metadata.sensor_fov`)
- `SELF_MIN_RANGE_M` — walker shell: points closer than this to the batch pose never fuse
  (default `0`, off). The carrier's body and mount sit below the sensor's reliable minimum
  range; the raw capture path already crops them via KISS-ICP's `min_range`, so this is for
  legacy publishers that stream unfiltered near returns — set it and `POST /sessions/:id/rebuild`
  to clean an existing session's fused world (the log stays lossless).

`point_batch_ack` is sent only after the batch has been appended and fsynced to the session's
batch log and fused into the resident chunk cache. Publishers should keep at most one point batch
in flight and wait for its ACK before sending the next. After a server restart, a resumed publisher
must send a fresh `pose_update` before its next point batch, and should resume from its last
*acked batch* sequence.

`npm run bench:ingest` measures the durable write path with VLP-16-sized batches; the numbers
behind the current design are in [`docs/batch-log.md`](docs/batch-log.md).

Node 22 currently exposes `node:sqlite` as an experimental API, so test runs and server startup may
print an experimental warning while using the built-in SQLite-backed metadata store.

## Velodyne clients

Three VLP-16 paths exist; the **raw forwarder** is the thin-client architecture (decisions/0010)
and the one to reach for on a walking rig:

```bash
# thin: bind UDP, forward raw packets; the server runs odometry (needs the
# clients/kiss-icp venv on the server host)
npm run forward:vlp16 -- \
  --calibration-file ./vlp16-calibration.json \
  --session-id vlp16-raw-001

# thick, odometry on the capture host (needs the clients/kiss-icp venv there)
clients/kiss-icp/run.sh \
  --calibration-file ./vlp16-calibration.json \
  --session-id vlp16-kiss-001

# stationary identity-pose publisher
npm run client:vlp16 -- \
  --calibration-file ./vlp16-calibration.json \
  --session-id vlp16-room-a-001
```

The repo also still includes a first-pass `client:vlp32` path if you want to revisit the older
sensor later.

See [`docs/vlp16-client.md`](docs/vlp16-client.md) for the preferred starting setup and required
calibration JSON shape. For moving captures with odometry on the capture host, see the standalone
[KISS-ICP publisher](docs/vlp16-kiss-icp.md).

## Alignment

Odometry drift can be corrected after the fact. The `alignment/` sidecar builds a keyframe pose
graph over a session's batch log, verifies loop closures with ICP, and installs corrected poses;
the server re-fuses the session from its log and viewers snap to the corrected cloud.

```bash
alignment/setup.sh
alignment/.venv/bin/pcv-align-demo --session-id demo-loop    # synthetic drifted loop
alignment/run.sh --session-id demo-loop --loop-min-gap 15      # align + install (one shot)
alignment/run.sh --session-id demo-loop --watch                # or tail a live session and install on each closure
```

See [`docs/alignment.md`](docs/alignment.md) for the pipeline, tuning knobs and measured results.

## Observation filter

Every voxel carries a hit count and, per chunk, an opportunity count (batches whose sensor field
of view covered the chunk). The viewer's **min hits** and **min ratio** inputs hide voxels below
those thresholds at serve time; the store is never modified. On the synthetic fliers scenario
(`pcv-align-demo --fliers 0.02 --azimuth-steps 1800`) `min hits 2` removes 88 % of one-off
artefacts. See [`docs/observation-filter.md`](docs/observation-filter.md), including why the
ratio is a weak signal for a 16-ring sensor as currently counted.

## Runtime scripts

- `./start.sh` — starts the development server in the background and writes logs to `.runtime/server.log`
- `./stop.sh` — stops the background server using the recorded PID

## Nearby references

- Workspace Potree checkout: [`../potree/`](../potree/)
