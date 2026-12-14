# VLP-16 moving-sensor odometry

## Goal

Support a handheld or tripod-walked VLP-16 by running LiDAR odometry on the server, then
improving it with a rigidly mounted external IMU: gyro-based deskew within each spin and a
gravity-referenced tilt/Z correction. The measured weaknesses of the LiDAR-only walks drive
the design — Z is nearly unobservable for scan matching alone (lifting the tripod 0.5 m
produced ±0.5 m of Z wobble in the first walk), and deskew estimated from scan matching
degrades under fast motion.

Current pipeline (the raw-capture thin-client architecture, decisions/0010, plus the IMU
inlet shipped in 0.4.0):

```text
VLP-16 packets ──UDP──► forwarder ──WS──┐
                                       ├──► server: spin assembly ─► KISS-ICP worker ─► fused chunks
BNO085 ──I2C── ESP32-S3 ──USB CDC──►───┘            └─► .imu sidecar (fusion: next step)
```

## Hardware (in hand)

- **IMU:** BNO085 — the same chip the canstream dongle samples
  (`embedded/can-dongle-firmware`), so the SH-2 recipe is proven: I2C @0x4B,
  `SparkFun_BNO08x` 1.0.6, power-on retry loop, report-starvation signature.
- **Controller:** Waveshare ESP32-S3-Zero (native USB CDC; no Wi-Fi in the data path).
- **Firmware:** [`firmware/bno085_streamer`](../firmware/bno085_streamer/README.md) —
  SH-2 calibrated accelerometer + gyroscope at 200 Hz per stream, timestamped at drain,
  streamed as fixed 20-byte records (kind/flags/seq/ts_us/xyz) over USB CDC. A 1 Hz
  status record carries emitted/dropped counters and self-reset flags.

The original BMI088-raw-module direction is superseded: the BNO085 gives factory-calibrated
accel/gyro reports in-chip, which removes the ESP32-side bias/scale work, and the chip is
already on the bench. The rule that survives from the old design: the MCU only samples and
timestamps — no device-side AHRS, all fusion server-side, where it can be replayed from the
logs.

## Transport and capture

The IMU never gets its own protocol path — it rides the raw-capture connection
(docs/protocol-v1.md § raw capture):

1. The forwarder (`src/vlp16-forwarder.ts`) reads the stream (`--imu-serial <path>` for a
   local USB CDC device, `--imu-tcp` for the Windows COM→TCP relay,
   `scripts/windows-imu-serial-relay.ps1`) and declares `raw_capture.imu` in
   `create_session`.
2. Binary frames become tagged envelopes (`0x01` packet / `0x02` IMU records), whole
   records only.
3. The server appends every record to the session's `.imu` sidecar (`src/imu-log.ts`),
   versioned and log-lossless like the batch log, with gap/rate health stats.

This keeps the capture host thin (one process, one connection) and leaves fusion replayable:
the fusion stage reads the sidecar, so deskew and gravity corrections can be re-run or
re-tuned on a logged capture without re-walking the house.

## Fusion plan (IMU-assisted KISS-ICP)

Status: **gyro deskew is implemented, synthetically verified (v0.5.0) and now measured on
live data (v0.5.2)**. First synchronized motion capture banked
(`vlp16-imu-move3-2026-12-13`: 38,016 IMU records, 0 bad/0 gaps, against 987 spins across a
68.7° yaw at 39.2°/s peak — the IMU and the scan matcher agree on the motion in one
session). Remaining, in order of value per measured weakness:

**Live A/B, `vlp16-deskew2-2026-12-13`** (157 s, 1578 spins, 25.2 M points, IMU 0 gaps,
100 % deskew coverage after relay connect; rig waved around handheld — oscillatory, so
correlation-lag constants are unreliable on it, use the pinned ones below). Same journal
replayed twice via `replay-raw-capture.ts --no-imu-deskew`:

| metric | gyro truth | deskew ON | deskew OFF (KISS-ICP only) |
|---|---|---|---|
| pose Z range | — | **1.18 m** | 1.72 m |
| pose Z std | — | **0.178 m** | 0.240 m |
| tracked yaw path | 399° | **566°** | 1138° (2.85× truth) |
| tracked yaw net | 1.5° | 0.1° | 0.1° |

**First full house walk, `vlp16-batterywalk3-2026-12-13`** — the fusion stack's first real
test: ~6 min, 3,740 spins, 57.5 M points, 200k IMU records, the NUC relay on battery over
WiFi. Deskew coverage 99.87 % (4,644/4,650 spins; the gyro-arrival hold of v0.6.2 made
the difference on a latency link). A/B against the same journal replayed without deskew:

| metric | gyro truth | deskew+gravity | gravity only |
|---|---|---|---|
| pose Z std | — | **1.73 m** | 5.82 m |
| pose Z range | — | **9.7 m** | 22.8 m (−21 m floor loss) |
| tracked yaw path | 4,306° | **7,103°** | 10,153° |

Known follow-ups from this walk: the deskew hold pushed the spin queue past its drop
cap in bursts (~800 of 4,540 spins dropped live — tune the margin/queue depth; the live
result above is conservative), and net yaw still drifts ~1,000° without loop closure
(the Point-LIO/optimization phase's job).

| metric | gyro truth | deskew ON | deskew OFF (KISS-ICP only) |
|---|---|---|---|
| pose Z range | — | **1.18 m** | 1.72 m |
| pose Z std | — | **0.178 m** | 0.240 m |
| tracked yaw path | 399° | **566°** | 1138° (2.85× truth) |
| tracked yaw net | 1.5° | 0.1° | 0.1° |

Without deskew the tracking noise inflates the traversed rotation 2.85× and
`analyze-imu-sync.ts` refuses the session outright; with deskew every metric improves and
the deskew-on replay reproduces the live session bit-for-bit (journal replay is
deterministic). Constants pinned for this power-cycle: yaw = gyro z, sign +1,
offset_us +2,724,560,322 — **but both clocks reset independently (sensor at power-up,
ESP32 at boot), so re-measure per capture session** (sniff a packet's sensor ts vs wall,
an IMU record's ts vs wall; the runbook § 3 has the forwarder flags).

1. **Clock alignment.** The IMU's `ts_us` (ESP32 monotonic) and the VLP-16's top-of-hour µs
   counter are unrelated clocks. A constant-offset estimate from a stationary/motion capture
   (cross-correlate gyro magnitude with the scan matcher's estimated rotation —
   `scripts/analyze-imu-sync.ts`) suffices for v1: deskew needs only *relative* IMU timing
   within a spin (100 ms), and a phase error of ~5 ms at 100°/s is 0.5°. Evaluate a shared
   PPS line as the final design later.
2. **Gyro deskew — shipped.** Each point in a spin is rotated by the trapezoid-integrated
   gyro from its own timestamp, in the worker, before registration
   (`clients/kiss-icp/pcv_kiss_icp/deskew.py`). Implementation notes:
   - The pipe carries `{"type":"imu","n":K}` + K×20 raw record frames; the worker buffers
     gyro samples (device µs, u32-wrap-aware) and deskews each spin before registration.
     Spins now carry their sensor-clock window (`t0_us`/`duration_us`) so points map onto
     the IMU clock.
   - The offset convention: `imu_us = lidar_us + offset_us`, calibrated from
     `scripts/analyze-imu-sync.ts` output; config rides `raw_capture.odometry.imu_deskew`
     (`yaw_axis`, `sign`, `offset_us`) and requires `raw_capture.imu`.
   - **The double-deskew question is settled empirically:** KISS-ICP's
     `Preprocessor(deskew=...)` switch fully neutralizes its internal compensation —
     with `config.data.deskew = False`, `preprocess` returns its input bit-identical for
     any delta and any timestamps (verified against v0.4.1's wheel), while range filtering
     still applies. When `imu_deskew` is configured the worker therefore disables
     KISS-ICP's deskew wholesale; there is no double correction. (Corollary found on the
     way: constant/all-zero timestamps with deskew *on* hard-abort the C++ extension —
     never feed a degenerate timestamp vector with deskew enabled.)
   - Validation: a synthetic constant-rate rotation through the real worker (venv, full
     pipe protocol) reconstructs the static scene to 4.5e-7 m over a 0.22 m raw skew —
     including across a u32 clock wrap — and an uncovered spin falls back to raw
     registration with `imu_deskew: false` in the pose header.
   - Constants for this rig (from `vlp16-imu-move3-2026-12-13`): yaw = gyro z, |g| =
     9.687 m/s²; sign and exact offset await a choreographed capture (a
     `raw_capture.odometry.imu_deskew` config is already replayable from the journal).
3. **Gravity alignment — shipped (v0.6.0).** An accelerometer EMA (default
   τ = 1.5 s) produces the gravity reference; each spin's frame is levelled to it
   after gyro deskew (`clients/kiss-icp/pcv_kiss_icp/gravity.py`), so "up" is
   session-global instead of guessed per scan. Config:
   `raw_capture.odometry.imu_gravity {time_constant_ms}` / forwarder
   `--imu-gravity-tau-ms` (independent of deskew — accel vs gyro — and composes:
   deskew first, then levelling). Validated synthetically (10°/25° tilts reconstruct
   the world scene to float32 precision; cold-filter spins pass through raw with
   `imu_gravity: false`) and on the `deskew2` journal A/B: all-session pose Z std
   0.178 → **0.090 m**, range 1.18 → **0.68 m**. Cost during the still window is a
   touch of roll jitter while the EMA warms (seed the filter with a first-window
   average when it matters). This is also the input the Phase-4
   floor/wall/ceiling labeling needs ("up" for free).

The VLP-16's own top-of-spin timestamp jitter and the IMU's wrap-aware `ts_us`/`seq` are the
two data-quality knobs to watch in the first fused capture.

## Mount and calibration

Accurate timing and extrinsics matter more than the sensor grade:

- Rigid bracket, IMU close to the LiDAR, no flex — bracket flex shows up directly in the gyro.
- Measure the LiDAR→IMU translation and rotation and configure them in the fusion stage.
- Verify axes and signs before walking: kind 1 at rest must read ≈ (0, 0, +9.8) m/s² in the
  sensor frame; flip/sign-correct server-side if the breakout orientation differs.
- Start with a stationary period while viewing varied 3D geometry.
- Record raw captures (packets + IMU are both logged lossless) so timing and calibration
  changes replay without new walks.

## Point-LIO (the eventual heavy end)

If fast-motion quality demands it, the proven full LIO from the Livox handheld scanner
(`robotics/livox_handheld_scanner`) runs server-side next to this stack and replaces
KISS-ICP in the raw-capture worker. The IMU inlet built here feeds it unchanged — the
sidecar and clock-alignment work is shared by both.

## Range gate: 1.5 m, and why (2026-12-14)

`min_range` was configured on the worker but never applied: KISS-ICP's preprocessor
owns min/max range and is an identity pass while its own deskew is disabled (our gyro
deskew replaces it). The gate now runs in the worker after deskew/levelling.

The batterywalk3 journal made the case: **22 % of all points fall in a 1.0–1.25 m band**
— walls vary over a walk, a fixed spike at ~1.1 m is the operator's body behind the rig.
Those self-returns are rigid with the sensor, so ICP explains their mismatch as sensor
motion (a small, *consistent* per-spin bias that accumulates — the per-spin correction
median is unchanged at ~1.1° across every cut, only the drift it produces changes), and
they smear into the fused scene as "walls at all angles".

Sweep on the same journal (gate 20°, worker-identical harness):

| min_range | z std | z span | yaw path (gyro truth 4306°) |
|---|---|---|---|
| none | 1.95 m | 9.5 m | 4669° |
| 1.0 m | 3.08 m | 13.8 m | 5300° |
| 1.25 m | 1.38 m | 6.8 m | 4429° |
| **1.5 m** | **0.84 m** | **5.5 m** | **4272°** |
| 1.75 m | 1.95 m | 9.0 m | 4537° |
| 2.0 m | 1.92 m | 8.5 m | 5282° |

1.0 m is *worse* than no filter (a partial operator ring is more confusing than the
whole one); past 1.75 m the cut starts removing the wall geometry registration needs.
**1.5 m is the optimum** — the operator band ends there — and it is the new
`DEFAULT_MIN_RANGE`. Real-pipeline replay (`batterywalk3-min15b`): z −1.85…+4.82 m,
fused scene 99.98 % one connected component with separated floor bands.

Replay any journaled walk with a different cut:
`npx tsx scripts/replay-raw-capture.ts --session-id <id> --replay-session-id <new> --min-range 1.5`

