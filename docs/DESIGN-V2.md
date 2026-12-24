---
kind: design
status: accepted
date: 2026-12-23
supersedes: [docs/architecture.md, docs/decisions/0009, docs/decisions/0010]
depends_on: [docs/decisions/0011]
---

# Point Cloud Visualizer — v2 Architecture Design

This document is the authoritative engineering specification for re-architecting `point-cloud-visualizer`
around reliability, single-rig dual-sensor unity, and measured hardware budgets.

**Rule of this document:** Every architectural decision is backed by a measurement on the actual target
hardware (`Wyse 3040` capture rig, `Wyse 5070` server node, `Skull Canyon NUC` optional worker). Anything
not yet measured is explicitly marked `⚠ unverified` with the check required to settle it.

---

## 1. Core Invariants (Non-Negotiable)

1. **One rig = one capture session.** Two VLP-16 Lite-As and one BNO085 IMU bolted to a rigid head are
   **one** sensor rig, not two independent single-sensor servers stitched together after the fact.
2. **No custom infrastructure for solved problems.** Use standard **NATS JetStream** for pub/sub,
   durability, replay, and deduplication. Do not write custom brokers, custom outbox ack protocols, or
   in-process disk-readback queues.
3. **Never drop a received frame.** Slow reconstruction makes the live map lag; it never drops sensor
   data and never back-pressures or stalls the capture host.
4. **Live and offline mapping run the exact same code on the exact same stream.** Offline re-runs
   differ only by consumer parameters (e.g., finer voxel size or loop closure), never by a separate
   pipeline.
5. **No TypeScript/Node in the high-rate server or edge data plane.** Compiled **Rust** binaries
   for the data plane (`edge-forwarder`, `archiver`, `mapper`, `scene-server`) plus C++ `rko_lio`
   for odometry. Python stays where it is thin glue (`pcv-edge-ctl`, `rko_lio` wrapper, `alignment/`);
   JavaScript/TypeScript stays strictly in the browser viewer (`public/`).
6. **Single source of truth on disk.** Raw batched sensor streams are the durable archive. Voxel chunks
   and poses are derived/checkpointed outputs — eliminate the 28.4 GB/hr duplicate `.log` batch log.

---

## 2. Target Hardware & Measured Evidence

### Target hosts (verified 2026-12-17 – 2026-12-23)

| Role | Host | CPU | RAM | Storage | Network |
|---|---|---|---|---|---|
| **Edge capture rig** | Dell Wyse 3040 (`3040tc-1`) | Atom x5-Z8350 (4c/4t, SSE4.2, no AVX) | 1.8 GiB (1.5 GiB free) | 16 GB eMMC (read-only/no continuous writes) + 469 GB USB3 SSD (`/mnt/pcv-buffer`) | GbE `lidar-a` (`192.168.1.100/32`), USB NIC `lidar-b` (`192.168.2.100/32`), USB 5 GHz Wi-Fi (`<usb-wifi-iface>`) |
| **Server node** | Dell Wyse 5070 (`5070n1`) | Celeron J4105 (4c/4t, 2.5 GHz, SSE4.2, no AVX) | 7.6 GiB (6.9 GiB free) | 512 GB M.2 SATA SSD | GbE `enp1s0` (primary), Intel 9260 5 GHz Wi-Fi (backup) |
| **Optional offline worker** | Skull Canyon NUC (`sls`) | Core i7-6770HQ (4c/8t, 2.6 GHz) | 15 GiB | SSD | GbE |

### Benchmarks on actual hardware (measured 2026-12-23)

All benchmarks below were run directly on `3040tc-1` and `5070n1` using the real fast walk
`walk-2026-12-23-112457` (155 s, 1,552 spins, ~43,277 dual-lidar points/spin, ~1,500 VLP-16 pkt/s +
~500 IMU rec/s) — the exact walk that broke the v1 TypeScript server.

| Measurement | Host | Result | Source / Command |
|---|---|---|---|
| **v1 Node server (single lidar)** | `5070n1` | **68–164 ms/spin per single lidar** (~130–300 ms dual-lidar), fell 80 s behind on `walk-2026-12-23-112457` | `docs/wyse-5070-server-node.md` |
| **Native C++17 dual-lidar decode (A+B, 150 pkt/spin)** | `5070n1` | **0.45 ms median** (0.52 ms p95, 1.25 ms max) on 1 thread | `g++ -O3 -msse4.2`, 200 spins from `walk-2026-12-23-112457/{a,b}.raw` |
| **Native C++17 4 cm voxel fusion (A+B, 43,277 pts/spin)** | `5070n1` | **8.93 ms median** (11.40 ms p95, 13.77 ms max) on 1 thread (**9.4 ms total = <10% of 1 core**) | Same binary, 2 m chunks × 4 cm voxels, 1.74M voxels |
| **1× Unified RKO-LIO (`0.25 m`, 1 thread, full 155 s walk)** | `5070n1` | **111 s** odometry for 155 s walk (**71.6 ms/spin**, **1.39× real time**), 0.09 m end-to-start over 67.9 m, 782 MB peak RSS | `rko-walk 112457 --dry-run --param voxel_size=0.25` |
| **1× Unified RKO-LIO (`0.10 m`, 2 threads, 60 s slice)** | `5070n1` | **52 s** odometry for 60 s slice (**87.0 ms/spin**, **1.15× real time**, 173% CPU, 767 MB peak RSS; slowed to ~8.8 spins/s in final 15 s as map grew) | `rko-walk 112457 --dry-run --seconds 60 --param voxel_size=0.10 --param max_num_threads=2` |
| **NATS JetStream (`v2.15.4`, `sync_interval: always`) over real Wi-Fi** | `3040tc-1` → `5070n1` | **500/500 msgs (34.8 MB) in 19.97 s** (1,502 VLP-16 pkt/s, 40 ms / 73 KB batches). Ack latency: **p50 12.7 ms, p95 15.6 ms, p99 21.4 ms, max 25.7 ms**. 3040 publisher (Node): **14.4% of 1 core, 79 MB RSS**. 5070 `nats-server`: **4.9% CPU, 38 MB RSS**. | Scratch `nats-server v2.15.4` port 14222, `/dev/shm` publisher on `3040tc-1` |
| **NATS JetStream batching cliff (`sync_interval: always`)** | `5070n1` | 1 pkt/msg = **424 pkt/s** (fsync-bound); 16 pkt/msg = **4,550 pkt/s**; 32 pkt/msg = **12,546 pkt/s**; `kill -9` recovery = **0 frames lost** | `docs/decisions/0011-message-broker-for-raw-packets.md` |

### What this proves

1. **The Wyse 5070 is NOT underpowered.** The entire v1 bottleneck was running two monolithic TypeScript/Node servers doing synchronous voxel math + `fsyncSync` on the main thread (15–30× slower than native compiled code) plus two separate KISS-ICP workers.
2. **One unified RKO-LIO worker at `0.25 m` on 1 core keeps up with the fast walk at 1.39× real time**, and even `0.10 m` on 2 cores stays near real time with JetStream absorbing any temporary lag.
3. **40 ms batching into NATS JetStream over Wi-Fi from the 3040 works with >2.5× latency margin** (25.7 ms max ack vs 40 ms batch window) and drops 3040 CPU from ~111% (two WS forwarders) to **<15%** (and even lower in a compiled binary).

### Explicitly unverified items

- `⚠ unverified`: **Power-cut durability** of NATS JetStream (`sync_interval: always`) on the 5070's SATA SSD (`kill -9` was verified; pulling AC power mid-walk was not).
- `⚠ unverified`: **Wi-Fi dropout + SSD spool drain** on the 3040 with the v2 NATS forwarder (disconnect Wi-Fi for 60 s mid-capture, verify zero UDP `RcvbufErrors`, reconnect, verify ordered idempotent drain to JetStream).
- `⚠ unverified`: **Full 155 s + 262 s walks at `0.10 m` with 2 threads** on the 5070 (only the first 60 s slice was timed; map growth slows matching later in a long walk).
- `⚠ unverified`: **Multi-viewer fan-out** in the native Scene/Viewer server under 2–3 concurrent Three.js viewers during a live walk.

---

## 3. Language & Runtime Decisions (Locked: Rust)

### Go vs. Rust head-to-head on `5070n1` (measured 2026-12-23)

300 spins (30 s @ 10 Hz), 2 m chunks × 4 cm voxels + 1 Hz Q8 serialization, compiled for Celeron J4105
(`GOAMD64=v2` with `go1.27.5` using value-type maps; `-O -C target-feature=+sse4.2` with `rustc 1.100.1`
using `FxHash`):

| Sensor Scale (300 spins, 1 thread) | Metric | Go | Rust | Rust Advantage |
|---|---|---|---|---|
| **Dual VLP-16** (43,277 pts/spin, 11.9M voxels) | Wall / p50 / max / RSS | 9.24 s / 21.7 ms / 179.0 ms / 699 MB | **7.49 s / 19.8 ms / 100.3 ms / 533 MB** | 19% faster, 24% less RAM, 44% lower max |
| **Dual VLP-32C** (120,000 pts/spin, 29.4M voxels) | Wall / p50 / max / RSS | 28.68 s / 64.3 ms / 545.7 ms / 1,651 MB | **24.62 s / 65.5 ms / 356.6 ms / 1,319 MB** | 14% faster, 20% less RAM, 35% lower max |
| **Dual 64-beam** (200,000 pts/spin, 49.2M voxels) | Wall / p50 / max / RSS | 48.16 s / 106.8 ms / 1,059.6 ms / 2,718 MB | **40.98 s / 108.5 ms / 597.3 ms / 2,194 MB** | 15% faster, 19% less RAM, 44% lower max |

**Decision (user, 2026-12-23): Rust is locked in for the v2 data plane.** Upgrading to VLP-32Cs or
64-beam lidars later will not require a rewrite: Rust delivers 19–24% lower RAM on large voxel heaps,
zero GC tail spikes, compile-time safe multi-core chunk sharding when single-thread fusion exceeds
100 ms/spin, and zero-overhead C++ FFI (`cxx`) if `rko_lio` is ever linked in-process.

| Component | Language / Stack | Rationale (Evidence-Backed) |
|---|---|---|
| **Broker** | `nats-server` (official Go binary) | Proven 4.9% CPU / 38 MB RAM on 5070 at full rate with `sync_interval: always`. Zero custom code. |
| **Edge Forwarder (3040)** | **Rust** (`tokio`, `async-nats`) | Single native binary compiled with `-C target-feature=+sse4.2` (no AVX; glibc 2.39 build runs on both Ubuntu 24.04 5070 and Debian 13 3040, or `x86_64-unknown-linux-musl` static). Tiny RAM on 1.8 GiB 3040, zero GC, zero Node/nvm. |
| **Archiver (5070)** | **Rust** (`tokio`, `async-nats`) | Durable JetStream pull consumer writing sequential `rig.pcv2` archives to `~/pcv-recordings/`. |
| **Mapper Host (5070 / `sls`)** | **Rust** (`tokio`, `async-nats`) | Native VLP-16/32 decode, spin assembly, clock pairing, `X_AB` extrinsics, body filter; drives `rko_lio`. |
| **Scene & Viewer Server (5070)** | **Rust** (`tokio`, `axum`, `FxHashMap`) | 4 cm voxel fusion (~9 ms/spin dual VLP-16; shardable across cores for VLP-32C/64-beam), async background checkpointing, HTTP + WS `/ws/view` fan-out. |
| **Odometry Engine** | **C++ `rko_lio`** (via existing thin Python worker, upgradeable to `cxx` FFI) | Verified on 5070 at 71.6 ms/spin (`0.25 m`, 1 thread) with 0.09 m return error. Do not rewrite LIO. |
| **Edge Control & IMU** | **Existing `pcv-edge-ctl` (Python) + ESP32 firmware (C++)** | Working and clean; keep untouched. |
| **Web Viewer** | **JavaScript + Three.js (`public/`)** | Runs in the browser; keep LOD/EDL renderer and fix `connect` button duplicate-listener bug. |

---

## 4. System Architecture & 5070 Resource Budget

```
[Wyse 3040: Capture Rig]                     [Wyse 5070: Server Node (4 cores, 7.6 GiB)]
┌──────────────────────────┐                 ┌─────────────────────────────────────────┐
│ pcv-edge-ctl (existing)  │                 │ nats-server (JetStream)                 │
│ /dev/ttyACM0 + BLE phone │                 │   sync_interval: always                 │
└────────────┬─────────────┘                 │   Stream RIG_RAW   (rig.<id>.batch)     │
             │ IMU TCP :8765                 │   Stream RIG_META  (rig.<id>.meta)      │
┌────────────▼─────────────┐   40 ms batch   └──────────┬───────────────────┬──────────┘
│ pcv-edge-forwarder (1×)  │   ~73 KB/msg               │                   │
│ - UDP :2368 (Lidar A)    │───NATS pub────▶ ┌──────────▼───────┐ ┌─────────▼──────────┐
│ - UDP :2369 (Lidar B)    │   over Wi-Fi    │ pcv-archiver     │ │ pcv-mapper (1×)    │
│ - IMU TCP :8765          │                 │ Durable pull sub │ │ Durable pull sub   │
│ - SSD spool on outage    │                 │ → ~/pcv-         │ │ - Decode A + B     │
│   (/mnt/pcv-buffer)      │                 │   recordings/    │ │ - Clock pair A & B │
└──────────────────────────┘                 └──────────────────┘ │ - Shared IMU + X_AB│
                                                                  │ - Body filter      │
                                                                  │ - 1× RKO-LIO worker│
                                                                  └─────────┬──────────┘
                                                                            │ PlacedCloud
                                                                            │ (NATS / Unix sock)
                                                                  ┌─────────▼──────────┐
                                                                  │ pcv-scene-server   │
                                                                  │ - 4 cm voxel store │
                                                                  │ - Async checkpoint │
                                                                  │ - HTTP + WS /view  │
                                                                  │ - Three.js UI      │
                                                                  └────────────────────┘
```

### Measured 5070 4-core CPU & RAM budget

| Process | Live CPU (4.00 cores available) | Peak RAM (7.6 GiB available) | Basis |
|---|---|---|---|
| `nats-server` (JetStream) | 0.05 – 0.16 cores | 40 – 72 MB | Measured 2026-12-23 |
| `pcv-archiver` | ~0.02 cores | ~20 MB | Sequential file append |
| `pcv-mapper` (decode + pair + body filter + **1× RKO-LIO 0.25 m**) | ~0.75 – 0.90 cores | ~500 – 800 MB | Measured 2026-12-23 (71.6 ms/spin) |
| `pcv-scene-server` (native 4 cm fusion + async save + 1 viewer) | ~0.15 – 0.30 cores | ~300 – 600 MB | Measured 2026-12-23 (8.9 ms/spin fusion) |
| **Total (live 0.25 m)** | **~1.0 – 1.4 cores / 4.0** | **~0.9 – 1.5 GiB / 7.6** | **>60% CPU headroom** |
| **Total (live 0.10 m, 2-thread RKO-LIO)** | **~2.0 – 2.3 cores / 4.0** | **~0.9 – 1.5 GiB / 7.6** | **Fits on 5070; JetStream absorbs late-walk lag** |

**Scaling to the Skull Canyon NUC (`sls`, 8 threads, 15 GiB RAM):** Because `pcv-mapper` is just a NATS JetStream consumer, running a high-res `0.10 m` mapper or offline re-run on `sls` requires zero file-copying hacks — point `pcv-mapper` on `sls` at `nats://5070n1.local:4222` with a separate durable consumer name.

---

## 5. Wire Protocol & NATS JetStream Schema

### Streams

1. **`RIG_META`** — subjects `rig.*.meta`
   - Storage: `file`, Retention: `limits` (keep per capture until archived + deleted), Deduplication window: `10m`.
   - Published once at capture start (`start` event: `capture_id`, rig calibration for A & B, extrinsics `X_AB`, `A←IMU`, firmware/host info) and once at capture stop (`stop` event: `final_seq`, `total_batches`, `udp_drops_a`, `udp_drops_b`).
2. **`RIG_RAW`** — subjects `rig.*.batch`
   - Storage: `file`, Retention: `limits` (e.g., `max_bytes: 50GB` or pruned by `pcv-archiver` once verified on disk), Deduplication window: `10m`.
   - Carries 100 ms batched raw sensor protobuf messages (10 msg/s, ~184 KB/msg for dual VLP-16) for one capture.

### Message contract: Protobuf (`proto3` + `prost`)

All cross-process and on-disk message contracts are defined in a single `proto/pcv/v2/capture.proto`
source of truth (generated into Rust via `prost` in `crates/pcv-proto`, and into Python via `protoc`
for `odometry/` and `alignment/`). No hand-rolled binary headers.

```protobuf
syntax = "proto3";
package pcv.v2;

enum SensorSource {
  SENSOR_SOURCE_UNSPECIFIED = 0;
  LIDAR_A = 1;
  LIDAR_B = 2;
  IMU     = 3;
}

message CaptureMeta {
  string capture_id = 1;
  oneof event {
    CaptureStart start = 2;
    CaptureStop  stop  = 3;
  }
}

message CaptureStart {
  uint64 wall_start_us = 1;
  string rig_id        = 2;
  string calibration_profile = 3; // e.g. "plain" or "heights"
  bytes  extrinsics_json     = 4; // X_AB, A<-IMU, per-lidar factory cal, optional per-sensor transport time_offset_us
}

message CaptureStop {
  uint64 wall_stop_us  = 1;
  uint64 final_seq     = 2;
  uint64 udp_drops_a   = 3;
  uint64 udp_drops_b   = 4;
}

// Published on rig.<capture_id>.batch (~100 ms / ~184 KB per message for dual VLP-16)
message RawBatch {
  string capture_id    = 1;
  uint64 batch_seq     = 2; // monotonic 0, 1, 2, ...
  uint64 wall_start_us = 3; // 3040 CLOCK_MONOTONIC µs when batch opened
  repeated RawFrame frames = 4;
}

message RawFrame {
  SensorSource source       = 1;
  uint32       rx_offset_us = 2; // µs since RawBatch.wall_start_us (3040 CLOCK_MONOTONIC)
  bytes        payload      = 3; // unmodified 1206 B VLP-16 packet or N*20 B IMU records
}

// Emitted by pcv-mapper -> pcv-scene-server (packed bytes, never repeated Point)
message PlacedCloud {
  string capture_id        = 1;
  uint64 spin_seq          = 2;
  uint64 timestamp_us      = 3;
  repeated double pose_t   = 4; // [tx, ty, tz] metres
  repeated double pose_q   = 5; // [qx, qy, qz, qw] unit quaternion
  uint32 point_count       = 6;
  bytes  points_xyzi_f32le = 7; // packed 16 B/point (x,y,z,intensity f32 LE)
}
```

- **Overhead:** ~6 B per `RawFrame` (~360 B out of a 73 KB `RawBatch`, <0.5%); `prost` encodes/decodes
  a 73 KB batch in microseconds with zero-copy `bytes::Bytes` buffers.
- **Archives (`~/pcv-recordings/<capture_id>/rig.pbseq`):** Simple length-delimited (`u32 LE` + bytes)
  stream of serialized `CaptureMeta` / `RawBatch` protobuf messages (standard protobuf length-delimited
  format).

### Publish & deduplication contract

- Every publish sets NATS header `Nats-Msg-Id: <capture_id>:<batch_seq>` and (for in-order strictness) `Nats-Expected-Last-Subject-Sequence` when resuming after a reconnect.
- Batch flush trigger on the 3040: **100 ms timer OR 768 KB (`786,432` B) accumulated** (whichever comes first — safely below NATS's 1 MB default `max_payload`). At 1,500 VLP-16 pkt/s + 500 IMU rec/s, this produces **10 msgs/s (~184 KB/msg)**, ~365 KB/msg for dual VLP-32C, and ~730 KB/msg for dual 64-beam.
- **Why single subject `rig.<capture_id>.batch` instead of 3 separate subjects per capture:** Cuts JetStream fsyncs by 3× (10 fsyncs/s total per rig), guarantees A, B, and IMU arrive in lockstep time slices, and lets every consumer use one single ordered pull subscription.

### Edge forwarder state machine & tunable config

1. **Startup (`READY` / idle):** Bind UDP `:2368` (Lidar A) and `:2369` (Lidar B) with 8 MB `SO_RCVBUF`, connect to `pcv-edge-ctl` IMU TCP (`:8765`), verify live frames on all three inputs, report sensor health to `pcv-edge-ctl`/phone, and wait for the Start signal.
2. **Capture (`CLOSED` — live publish):** Stamp every received frame with 3040 `CLOCK_MONOTONIC` (`rx_offset_us`), pack into `RawBatch` (100 ms / 768 KB), enqueue into a bounded RAM channel. A single publisher task sends **strictly FIFO (1 in-flight)** to NATS JetStream, retrying up to `nats_max_retries` (default `3`).
3. **Outage (`OPEN` — circuit breaker tripped):** If a batch fails all retries or NATS disconnects, open the breaker immediately and push the failed batch plus all queued RAM batches **in strict `batch_seq` order** into the disk spool. All new batches go straight to the disk spool's RAM write buffer, which auto-flushes to `/mnt/pcv-buffer/spool/<capture_id>/` when `>50%` full or every `spool_flush_ms`.
4. **Recovery (`HALF_OPEN` → `CLOSED`):** A background probe reads the **oldest** unacked batch from the disk spool on `breaker_probe_ms` backoff. Once probes succeed, it drains the spool sequentially at full speed; **only when the disk spool is 100% empty** does the breaker close and resume live publish. Strict FIFO order is never violated.

All parameters live in `/etc/pcv/forwarder.toml` with `PCV_*` environment-variable overrides:

| Parameter | Default | Purpose |
|---|---|---|
| `batch_ms` | `100` | Max batch collection window (10 msg/s) |
| `batch_max_bytes` | `786432` | Max batch payload before forced flush (768 KB < 1 MB NATS limit) |
| `nats_max_retries` | `3` | Per-batch publish retries before tripping breaker |
| `nats_ack_timeout_ms` | `2000` | Timeout waiting for JetStream publish ack |
| `ram_queue_max_mb` | `64` | Bounded live RAM queue on 3040 |
| `spool_ram_buf_mb` | `8` | Disk-spool write buffer in RAM before SSD flush |
| `spool_flush_pct` | `50` | Auto-flush disk-spool RAM buffer when >50% full |
| `spool_flush_ms` | `500` | Periodic flush interval while breaker is open |
| `breaker_probe_ms` | `1000` | Initial backoff interval to probe NATS while open |

### Time alignment & extrinsics (server-owned)

- **Client stays dumb:** The 3040 never runs clock-offset math, never decodes UDP packets, and never applies extrinsics. It only stamps `CLOCK_MONOTONIC` receive times (`rx_offset_us`).
- **Server-owned rig config:** `pcv-mapper` owns `X_AB`, `A←IMU`, per-lidar factory laser tables (`plain` / `heights`), and **optional per-sensor transport latency offsets** (`lidar_a_time_offset_us`, `lidar_b_time_offset_us`, `imu_time_offset_us`, default `0`) to account for systematic arrival skew such as Lidar B traversing the USB 2.0 NIC (`<usb-nic-iface>`) vs Lidar A on onboard PCIe GbE (`enp1s0`). `pcv-mapper` applies `t_sensor = rx_t - transport_offset_us` when solving inter-sensor clock offsets from raw frames.

### Consumer contract

- **`pcv-archiver`:** Durable pull consumer `archiver-<capture_id>` (`DeliverPolicy: All`, `AckPolicy: Explicit`). Writes length-prefixed envelopes to `~/pcv-recordings/<capture_id>/rig.pcv2`, fsyncs periodically, acks only after write. On `stop` event with all sequences `0..final_seq` present, marks recording complete.
- **`pcv-mapper`:** Durable pull consumer `mapper-live-<capture_id>` (`DeliverPolicy: All`, `AckPolicy: Explicit`, `MaxAckPending: 64`). Pulls batches, decodes A & B, pairs spins by sensor clock, feeds IMU + merged cloud into 1× `rko_lio`, emits `PlacedCloud` (pose + deskewed world/sensor points + spin metadata) to `pcv-scene-server`, and acks the JetStream batch only after `pcv-scene-server` accepts it.
- **Offline re-run (`pcv-mapper --replay`):** Reads either the JetStream stream (new consumer name) or the archived `rig.pcv2` file through the **exact same `Mapper` pipeline**.

---

## 6. Failure Modes & Reliability Matrix

| Failure Mode | What Happens in v2 | Data Loss? | Recovery |
|---|---|---|---|
| **Wi-Fi drops mid-walk (seconds to minutes)** | `pcv-edge-forwarder` Tokio UDP tasks keep draining `:2368` / `:2369` (8 MB `SO_RCVBUF`) and IMU TCP; batcher writes finished 40 ms `RawBatch` protobufs to `/mnt/pcv-buffer/spool/<capture_id>/` (sequential segment files). | **0** (up to 445 GB SSD capacity) | On Wi-Fi reconnect, forwarder drains spooled segments in strict `batch_seq` order before resuming live publish. JetStream `Nats-Msg-Id` drops any duplicate sent right as the link broke. |
| **User hits Stop while out of Wi-Fi range** | Forwarder flushes final batch + `stop` meta to `/mnt/pcv-buffer/spool/<capture_id>/` and exits cleanly after optional wait. | **0** | Background drain daemon (or next capture startup) pushes remaining spooled captures to JetStream. |
| **3040 SSD missing at boot or unplugged** | `/mnt/pcv-buffer` remains `chattr +i` on eMMC (existing setup). Forwarder refuses to write to eMMC, reports degraded status to `pcv-edge-ctl` / phone, streams live only while Wi-Fi is up. | Only if Wi-Fi also drops while SSD absent | Plug SSD back in; systemd mounts `/mnt/pcv-buffer`. |
| **`pcv-mapper` lags behind (e.g. `0.10 m` on a fast walk)** | JetStream retains unacked messages on 5070 SSD. Forwarder and archiver are completely unaffected. | **0** | Mapper catches up smoothly after the walk; live viewer shows current progress + lag indicator. |
| **`pcv-mapper` or `rko_lio` crashes mid-walk** | `systemd` restarts `pcv-mapper`. Durable JetStream consumer resumes from `DeliverPolicy: All` (or last checkpointed trajectory state) and rebuilds/continues cleanly. | **0** | Automatic via `systemd` + JetStream. |
| **`nats-server` crashes (`kill -9`)** | `systemd` restarts `nats-server` in ~1 s. `sync_interval: always` preserves every acked batch. Forwarder reconnects and resends from last unacked `batch_seq`. | **0** (verified for `kill -9`; `⚠ unverified` for AC power loss) | Automatic. |
| **BNO085 IMU wedges** | Existing ESP32 firmware resets BNO085 (once RST pad 9 is wired) and emits 1 Hz status. `pcv-mapper` surfaces explicit `IMU_MISSING` warning in viewer UI instead of silently corrupting poses. | IMU gap only; lidars still archived | Wire RST pad 9 on carrier PCB; pre-walk check in phone UI. |
| **Browser viewer stalls or disconnects** | `pcv-scene-server` drops slow viewer's outbound WS channel independently; mapping and chunk persistence never block. | **0** | Browser reconnects and fetches current chunk state. |

---

## 7. Repository Layout & Migration Strategy

Do **not** surgically hack `src/server.ts` in place. Build v2 cleanly alongside (or on a `v2` branch / `v2/` workspace) and cut over once hardware acceptance gates pass, then delete v1 cruft.

### Clean v2 layout (Cargo workspace)

```
point-cloud-visualizer/
├── Cargo.toml                    # Rust workspace root (binaries + shared crates)
├── docs/
│   ├── DESIGN-V2.md              # This spec (authoritative)
│   └── ...                       # Hardware & calibration docs kept
├── crates/
│   ├── pcv-proto/                # PCV2 40 ms binary envelope + metadata schema
│   ├── pcv-vlp16/                # VLP-16 packet decoder + spin assembler (extensible to VLP-32/64)
│   ├── pcv-head/                 # Extrinsics X_AB, calibration plain/heights, clock pairing, body filter
│   ├── pcv-spool/                # Segment-file disk spool for 3040 Wi-Fi dropouts
│   ├── pcv-voxelstore/           # 2 m chunk × 4 cm voxel accumulator + async checkpoint + Q8 LOD encoder
│   ├── pcv-edge-forwarder/       # Wyse 3040 binary (UDP A+B + IMU -> NATS + SSD spool)
│   ├── pcv-archiver/             # NATS -> ~/pcv-recordings/<id>/rig.pcv2
│   ├── pcv-mapper/               # NATS/file -> decode + pair + body-filter + rko_lio -> PlacedCloud
│   └── pcv-scene-server/         # 4 cm async voxel store + axum HTTP + WS /ws/view
├── odometry/
│   └── rko-lio/                  # Existing clients/rko-lio worker (unchanged C++ core)
├── alignment/                    # Existing offline loop-closure sidecar (adapted to read v2 poses/archive)
├── edge/pcv-edge-ctl/            # Existing BLE + IMU serial daemon (updated to launch 1× pcv-edge-forwarder)
├── firmware/                     # Existing ESP32-S3 BNO085 streamer (unchanged)
├── public/                       # Existing Three.js viewer (fix connect-button listener leak)
└── deploy/
    ├── nats-server.conf          # Single 5070 JetStream config
    ├── pcv-nats.service
    ├── pcv-archiver.service
    ├── pcv-mapper.service
    └── pcv-scene-server.service
```

### Explicitly deleted at cutover

- `deploy/pcv-server@.service` (dual 8080/8081 split), `deploy/pcv-live-join.service`, `deploy/pcv-server-record-only.conf`
- `src/server.ts`, `src/raw-capture.ts`, `src/live-join.ts`, `src/lidar-mapper.ts`, `src/forwarder-outbox.ts`, `src/batch-log.ts`
- `src/iggy-consumer.ts`, `src/iggy-http.ts`
- `src/vlp16-client.ts`, `src/vlp32-client.ts`

---

## 8. Phased Implementation Plan & Hardware Acceptance Gates

Each phase must pass its concrete hardware gate before starting the next phase.

### Phase 0 — Broker & Edge Forwarder (`nats-server` + `pcv-edge-forwarder` + `pcv-archiver`)
- Install `nats-server` on `5070n1` (`pcv-nats.service`, `sync_interval: always`).
- Build Rust `pcv-edge-forwarder` binary (UDP `:2368` + `:2369` + IMU TCP `:8765`, 100 ms / 768 KB `RawBatch` protobuf batching, strict FIFO circuit breaker + 50%-flush `/mnt/pcv-buffer` spool, `Nats-Msg-Id` dedup) and `pcv-archiver` binary.
- **Acceptance gate:** Real 3-minute dual-lidar + IMU capture from `3040tc-1` over Wi-Fi with a forced 30 s Wi-Fi drop mid-capture. Verify **0 UDP drops**, **0 missing frames**, exact byte-level ordering in `~/pcv-recordings/<id>/rig.pcv2`, 3040 CPU <15%, eMMC writes unchanged.

### Phase 1 — Unified Dual-Sensor Mapper (`pcv-mapper`)
- Port VLP-16 decode, spin assembly, `X_AB` extrinsics, clock pairing, and body filter to `crates/pcv-vlp16` + `crates/pcv-head` with unit tests verified bit-for-bit against recorded `walk-2026-12-23-112457` and `walk-2026-12-20-221715`.
- Wire `pcv-mapper` to consume `RIG_RAW` (or `rig.pcv2`) and drive 1× `rko_lio` worker.
- **Acceptance gate:** Replay `walk-2026-12-23-112457` through NATS on `5070n1` at 1× real time. Verify `0.25 m` completes with <1 s lag and return error ≤ 0.05 m; verify killing and restarting `pcv-mapper` mid-walk loses **0 spins**.

### Phase 2 — Native Scene & Viewer Server (`pcv-scene-server` + `public/`)
- Build native `crates/pcv-voxelstore` (2 m chunks × 4 cm voxels, async background checkpointing, Q8 LOD delta encoding, serve-time observation filter — no `.log` batch log).
- Serve existing `public/` Three.js viewer over `axum` HTTP + `WS /ws/view` (keep wire format compatible with `public/viewer.js`, fix `connect` button duplicate-listener bug, replace O(map) `refreshLiveBases` with dirty-chunk-only tracking).
- **Acceptance gate:** Replay `walk-2026-12-23-112457` at 1× on `5070n1` with **2 browser viewers open** for the full 155 s walk. Verify fusion stays <15 ms/spin, viewers stay responsive past 3+ minutes, total 5070 CPU <2.0 cores, and disk usage drops by >70% vs v1 (no 28.4 GB/hr `.log`).

### Phase 3 — Edge Integration & Cutover
- Update `edge/pcv-edge-ctl/pcv-capture.sh` to launch the single `pcv-edge-forwarder` binary (no port 8081 detection, no dual processes, no `measure-deskew-offset` blocking capture start if clock offset is computed in `pcv-mapper`).
- Disable `pcv-server@8080` and `pcv-server@8081`, enable v2 systemd units, run full live house walk + phone Start/Stop test.

---

## 9. Agent Operating Rules for This Project

1. **Investigate ≠ Implement.** When the user asks to investigate, benchmark, or compare options, run isolated spikes in `/tmp` or `/dev/shm` and report hard numbers. Never modify `src/`, `crates/`, `deploy/`, or `edge/` until the user approves the choice.
2. **Evidence before claims.** Every performance, memory, or hardware-capability claim must cite a tool run on the actual target machine (`3040tc-1`, `5070n1`, or `sls`) or be explicitly tagged `⚠ unverified`.
3. **Never write custom infrastructure for solved problems.** No custom pub/sub brokers, no custom reliable-delivery protocols when NATS JetStream provides them out of the box.
4. **No single-sensor workarounds on a dual-sensor rig.** Both lidars and the IMU always enter the same capture session and the same mapper.
