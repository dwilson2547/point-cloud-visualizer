---
kind: decision
status: accepted
date: 2026-12-11T02:00:00-05:00
depends_on: [0001, 0002, 0007]
source: docs/protocol-v1.md
---

# 0010 — Raw packet inlet with server-side odometry: thin forwarders over WS, KISS-ICP in a per-session worker

## Context

The walking pipeline (2026-12-11 house walk, v0.2.0) runs odometry in a Python process on the
capture host (`clients/kiss-icp`): that host needs the full KISS-ICP stack, the calibration file,
and enough CPU to run scan matching. For the generalised server-based platform the capture host
should be *thin* — forward raw sensor data, nothing else — and the server builds the scene.
This supersedes protocol v1's deferred item "server-side SLAM / Point-LIO": odometry is now a
server capability, delivered as a raw capture mode rather than a protocol change to batches.

A second constraint: a remote capture host (a laptop on the house LAN) cannot reach the server's
UDP port at all on this deployment — WSL2 NAT drops inbound UDP, and Windows portproxy is
TCP-only. A WS-based inlet is plain TCP and crosses that boundary through the same portproxy as
every other client.

## Options

- **A. Raw VLP-16 packets as binary WS frames; the server assembles spins and runs KISS-ICP in a
  per-session Python worker child** (`pcv_kiss_icp/odom_worker.py` over a stdin/stdout pipe).
- B. The server spawns the existing standalone publisher locally (an orchestrator, no new inlet).
  Cheapest, but the capture host still needs odometry whenever it is not the server host — it
  solves nothing for remote rigs.
- C. Port KISS-ICP to TypeScript and run odometry in-process. No child process, but re-deriving a
  validated odometry implementation is high-risk for no architectural gain, and kiss-icp's
  deskew/timestamp handling would have to be re-verified against real data.
- D. Odometry over the Iggy inlet. Works, but brokers add operational weight to a path that is
  fundamentally a live sensor stream.

## Decision

Option A.

- `create_session` gains an optional `raw_capture` block (sensor type, the 16-laser calibration
  on the wire, odometry tuning). On such a connection, binary frames are raw 1206-byte VLP-16
  data packets and `pose_update`/`point_batch_header` are rejected: the server is the pose
  producer.
- Spin assembly is a faithful TypeScript port of the Python `SpinAssembler`
  (`src/spin-assembler.ts`, unit-tested against the same fixtures as the Python suite's
  scenarios), so both paths produce identical spin semantics.
- The odometry worker speaks a compact JSON-line + float32 binary pipe protocol; one worker per
  session, spawned from the repo's kiss-icp venv (`ODOM_WORKER_PYTHON` overrides; a per-session
  `worker_command` exists for tests). Worker death fails the connection with `odometry_error`;
  a backlog beyond 20 spins drops spins rather than buffering without bound.
- Completed spins publish through the same durable path as publisher batches: pose update, batch
  log append + fsync, fuse, viewer fan-out, `point_batch_ack` (one ack per spin — the first
  implementation double-acked and was fixed).
- `close_session` on a raw connection closes authoritatively: the server drains its own spin
  queue, then marks the session closed without a sequence check (the forwarder cannot know the
  final sequence while spins are inside the worker round-trip; the observed failure mode of the
  strict check).
- The capture host runs `npm run forward:vlp16` (`src/vlp16-forwarder.ts`): bind UDP, forward
  packets, forward acks to the log. That is the entire remote footprint.

## Consequences

- The batch log records deskewed points plus the odometry pose, so raw captures are re-runnable
  (re-odometrise from the log remains future work, but the record is sufficient for it).
- Deskew happens server-side, so per-point timestamps never cross the wire; the raw frame is
  exactly the sensor's UDP payload, unmodified.
- The forwarder is sensor-agnostic plumbing; new sensors (Livox) need a wire calibration block
  plus an assembler + worker on the server, not a new client protocol.

## Verification (2026-12-11, live sensor)

- 30,000 packets forwarded → 396 spins published, 75.8 packets/spin — exactly one revolution per
  spin, matching the standalone Python client's geometry.
- ~22k points per spin, ~10.7 spins/s at the sensor's 600 rpm; sensor power-cycle mid-capture was
  transparent (stream resumed with no restart).
- Clean shutdown marks the session `closed` after draining in-flight spins (verified live:
  135 → 161 batches then closed).
- Unit tests: `test/spin-assembler.test.ts` (5), `test/raw-capture.test.ts` (2, stub worker);
  suite 44 passing.
