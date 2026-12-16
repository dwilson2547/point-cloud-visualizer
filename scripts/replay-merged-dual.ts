// Merged-dual replay: the pre-pipeline fusion stage for the dual VLP-16 head
// (docs/dual-vlp16-head.md). Replays TWO raw-capture journals (the same walk,
// one per sensor) offline, assembles each sensor's spins independently, pairs
// them by wall-clock, transforms B's points into A's frame with the FROZEN
// extrinsic (measured value in code, or a calibrated JSON), and runs ONE odometry worker
// (KISS-ICP) over each merged cloud — exactly the user's architecture: build
// the pre-pipeline point cloud ourselves, then feed it in for global odometry.
// The fused batches + poses publish through the standard durable ingest path
// (same wire as the legacy KISS-ICP publisher), so the session is stored,
// viewable and replayable like any other.
//
// Usage:
//   npx tsx scripts/replay-merged-dual.ts --session-a <walk-a> --session-b <walk-b> \
//     [--data-dir data] [--replay-session-id <id>] [--server-url ws://localhost:8080/ws/ingest] \
//     [--extrinsic-json <file>] [--skip-seconds 0] [--max-seconds <s>] \
//     [--trajectory-out <file.json>]
//
// The extrinsic is NEVER estimated here. `--extrinsic-json` points at a file in
// src/dual-head-extrinsics.ts's shape; without it the measured v1-head value in
// that module is used.
//
// Two clocks note: the sensors' µs counters are independent, so pairing goes by
// the journal frames' wall-clock stamps (arrival), and per-point timestamps for
// the merged window are computed on the wall clock (each point's sensor-relative
// time mapped through its own spin's wall interval).

import fs from 'node:fs';
import path from 'node:path';
import process from 'node:process';
import { WebSocket } from 'ws';

import { readRawJournal } from '../src/raw-journal.js';
import { SpinAssembler, type Spin } from '../src/spin-assembler.js';
import { OdomWorker } from '../src/odom-worker.js';
import { encodeDeskewed } from '../src/raw-capture.js';
import {
  MEASURED_DUAL_HEAD_AB,
  NOMINAL_A_FROM_IMU_XYZW,
  bFromImu,
  extrinsicMatrix,
  loadExtrinsics,
  transformInto,
  type DualHeadExtrinsics,
  type ExtrinsicMatrix,
  type Quaternion,
} from '../src/dual-head-extrinsics.js';
import type { LaserCalibration } from '../src/vlp32-calibration.js';
import { RAW_FRAME_KIND_PACKET, RAW_FRAME_KIND_IMU } from '../src/protocol.js';
import { ImuRecordFramer } from '../src/imu-framer.js';
import { DeskewWorker } from '../src/deskew-worker.js';

export interface MergedReplayOptions {
  journalAPath: string;
  journalBPath: string;
  serverUrl: string;
  replaySessionId: string;
  extrinsic?: DualHeadExtrinsics;
  skipSeconds?: number;
  maxSeconds?: number;
  trajectoryOut?: string;
  // Minimum points for a sensor's spin assembly (per sensor, pre-merge).
  minimumPoints?: number;
  // Odometry overrides (default: the values recorded in A's journal header).
  minRange?: number;
  maxRange?: number;
  voxelSize?: number;
  // Test hook: skip publishing (compute-only; still runs the worker and
  // returns the trajectory).
  noPublish?: boolean;
  // Per-sensor gyro deskew (docs/dual-vlp16-head.md: "merged fusion needs
  // pairing + per-sensor deskew, not common time"). The IMU records come from
  // a tagged journal (default: A's — its forwarder declares the imu stream);
  // each sensor's cloud is deskewed in its own frame against that one gyro
  // stream with its own measured sensor->IMU clock offset, THEN B is
  // transformed into A's frame, THEN the merged cloud is registered (with
  // KISS-ICP's internal deskew disabled — the clouds are already corrected).
  imuJournalPath?: string;
  deskewOffsetAUs?: number;
  deskewOffsetBUs?: number;
  // IMU axes -> A's axes (default: the journal's recorded mount, else the dual
  // head's nominal). B's follows from it and the extrinsic.
  aFromImuXyzw?: Quaternion;
}

export interface MergedReplayResult {
  mergedSpins: number;
  aOnlySpins: number;
  bSpinsUsed: number;
  bSpinsTotal: number;
  pointsA: number;
  pointsB: number;
  pathLengthM: number;
  netDisplacementM: number;
  totalRotationDeg: number;
  wallSeconds: number;
  trajectory: TrajectorySample[];
  deskewAppliedA: number;
  deskewAppliedB: number;
}

export interface TrajectorySample {
  t: number; // seconds from first merged spin (wall clock)
  xyz: [number, number, number];
  q: [number, number, number, number]; // xyzw
  points: number;
  hasB: boolean;
}

interface TimedSpin {
  spin: Spin;
  wallStartUs: number;
  wallEndUs: number;
}

export type { TimedSpin };

// Assemble one sensor's spins from its journal over an ABSOLUTE wall-clock
// interval. The interval comes from A's journal start (skip/max are relative to
// A's first frame) — the two forwarders start at different wall times (measured
// on walk4: B's journal begins 22.8 s after A's), so windows computed relative
// to each journal's own start would cover different segments of the walk and
// the pairing would starve.
// Wall-clock interval per spin: the completing frame's arrival stamp minus the
// spin's sensor-clock duration (the two clocks run at the same nominal rate;
// sub-ms error is irrelevant for pairing and merged timestamp normalization).
export function collectSpins(
  journal: ReturnType<typeof readRawJournal>,
  label: string,
  startUs: number,
  endUs: number,
  minimumPoints: number,
): { spins: TimedSpin[]; calibration: LaserCalibration[]; odometry: Record<string, unknown> } {
  if (journal.truncatedBytes > 0) {
    console.warn(`${label}: ${journal.truncatedBytes} discarded tail/corrupt bytes`);
  }
  const rawCapture = journal.header.create_raw_capture as Record<string, unknown>;
  const calibration = (rawCapture.calibration as { lasers: LaserCalibration[] }).lasers;
  const odometry = (rawCapture.odometry as Record<string, unknown>) ?? {};
  const assembler = new SpinAssembler(calibration, minimumPoints);
  const tagged = journal.header.tagged;
  const spins: TimedSpin[] = [];
  if (journal.frames.length === 0) {
    throw new Error('journal contains no frames');
  }
  for (const frame of journal.frames) {
    if (frame.wallUs > endUs) break;
    if (frame.wallUs < startUs) continue;
    let packet = frame.payload;
    if (tagged) {
      if (frame.payload.byteLength === 0 || frame.payload[0] !== RAW_FRAME_KIND_PACKET) {
        continue; // IMU records / malformed envelopes are not merged-replay input
      }
      packet = frame.payload.subarray(1);
    }
    let completed: Spin[];
    try {
      completed = assembler.addPacket(packet);
    } catch {
      continue; // malformed packet: same tolerance as the live raw inlet
    }
    for (const spin of completed) {
      spins.push({ spin, wallStartUs: frame.wallUs - spin.durationUs, wallEndUs: frame.wallUs });
    }
  }
  // Arrival bursts: the journal's wall stamps are RECEIVE times, and buffering
  // (NIC/driver/socket) flushes several packets at once — measured on walk4-B,
  // three whole spins completed within 2 ms of wall time (true period 100 ms).
  // The naive [arrival - duration, arrival] interval is then shifted late by
  // whole spin periods for every spin but the last in the burst, and pairing
  // starves (28% of B's spins unmatchable). Reconstruct true intervals from the
  // SENSOR-clock deltas within each burst: the last spin anchors the wall time,
  // earlier spins are pushed back by their sensor-time separation (the crystals
  // run at the same nominal rate, so deltas are accurate).
  const BURST_GAP_US = 20_000; // true inter-spin gaps are ~100 ms
  for (let i = 0; i < spins.length; ) {
    let burstEnd = i;
    while (
      burstEnd + 1 < spins.length &&
      spins[burstEnd + 1].wallEndUs - spins[burstEnd].wallEndUs < BURST_GAP_US
    ) {
      burstEnd += 1;
    }
    const anchor = spins[burstEnd];
    const anchorSensorEndUs = anchor.spin.timestampUs + anchor.spin.durationUs;
    for (let k = i; k < burstEnd; k += 1) {
      const s = spins[k];
      const sensorEndUs = s.spin.timestampUs + s.spin.durationUs;
      s.wallEndUs = anchor.wallEndUs - (anchorSensorEndUs - sensorEndUs);
      s.wallStartUs = s.wallEndUs - s.spin.durationUs;
    }
    i = burstEnd + 1;
  }
  return { spins, calibration, odometry };
}

// How far the gyro feed runs ahead of the spins. The record that covers a spin's end
// can arrive well after the spin's last packet (walk 1: 0.3 s late for 10% of spins,
// 1.2 s at worst), and a spin without full coverage is not deskewed at all. Small
// against the worker's ~60 s gyro buffer.
const IMU_FEED_LEAD_US = 5_000_000;

// Collect the IMU payload frames (tagged kind 0x02) from a journal over the
// absolute wall window, keeping each blob's wall stamp so the deskew feed can
// pace with the spins (the worker's gyro buffer trims its oldest records; a
// feed that runs ahead of the spins would trim away coverage for later spins).
// Payloads are re-framed: captures made before ImuRecordFramer existed (walk 1)
// hold good records at the wrong byte phase, and this recovers them.
function collectImuFrames(
  journal: ReturnType<typeof readRawJournal>,
  startUs: number,
  endUs: number,
): { wallUs: number; payload: Buffer }[] {
  if (!journal.header.tagged) return [];
  const frames: { wallUs: number; payload: Buffer }[] = [];
  const framer = new ImuRecordFramer();
  for (const frame of journal.frames) {
    if (frame.wallUs > endUs) break;
    if (frame.wallUs < startUs) continue;
    if (frame.payload.byteLength === 0 || frame.payload[0] !== RAW_FRAME_KIND_IMU) continue;
    for (const payload of framer.push(frame.payload.subarray(1))) {
      frames.push({ wallUs: frame.wallUs, payload });
    }
  }
  return frames;
}

// Two-pointer pairing on wall-clock intervals: each A spin takes the B spin
// with the largest temporal overlap; each B spin is used at most once. A B spin
// with no overlap is skipped (the rig's two spins start within ~100 ms of each
// other, so overlaps are the norm; stragglers at stream start/end are dropped).
// Exported for the extrinsics/pairing unit tests.
export function pairSpins(a: TimedSpin[], b: TimedSpin[]): { a: TimedSpin; b: TimedSpin | null }[] {
  const pairs: { a: TimedSpin; b: TimedSpin | null }[] = [];
  let j = 0;
  for (const aSpin of a) {
    let best: TimedSpin | null = null;
    let bestIndex = -1;
    let bestOverlap = 0;
    let k = j;
    while (k < b.length && b[k].wallStartUs < aSpin.wallEndUs) {
      const overlap =
        Math.min(aSpin.wallEndUs, b[k].wallEndUs) - Math.max(aSpin.wallStartUs, b[k].wallStartUs);
      if (overlap > bestOverlap) {
        bestOverlap = overlap;
        best = b[k];
        bestIndex = k;
      }
      k += 1;
    }
    // Consume ONLY the chosen B spin — advancing past every overlapping B spin
    // (an earlier draft of this loop) silently discarded ~28% of B's spins on
    // walk4: each A spin overlaps ~1.4 B spins at the sensors' ~10 Hz rates.
    if (bestIndex >= 0) {
      j = bestIndex + 1;
    }
    pairs.push({ a: aSpin, b: best });
  }
  return pairs;
}

// Merge one pair into a single cloud in A's frame with wall-normalized
// timestamps. A-only pairs pass through unchanged (B's stream hiccupped; the
// odometry continues rather than dropping the scan).
function mergePair(
  pair: { a: TimedSpin; b: TimedSpin | null },
  x: ExtrinsicMatrix,
  aPoints: Float64Array,
  bPoints: Float64Array | null,
): { points: Float64Array; timestamps: Float64Array; durationUs: number; hasB: boolean } {
  const { a, b } = pair;
  const winStartUs = b ? Math.min(a.wallStartUs, b.wallStartUs) : a.wallStartUs;
  const winEndUs = b ? Math.max(a.wallEndUs, b.wallEndUs) : a.wallEndUs;
  const spanUs = Math.max(1, winEndUs - winStartUs);
  const nA = aPoints.length / 3;
  const nB = bPoints ? bPoints.length / 3 : 0;
  const points = new Float64Array((nA + nB) * 3);
  const timestamps = new Float64Array(nA + nB);
  points.set(aPoints, 0);
  for (let i = 0; i < nA; i += 1) {
    timestamps[i] = (a.wallStartUs + a.spin.timestamps[i] * a.spin.durationUs - winStartUs) / spanUs;
  }
  if (b && bPoints) {
    transformInto(x, bPoints, points, nA * 3);
    for (let i = 0; i < nB; i += 1) {
      timestamps[nA + i] =
        (b.wallStartUs + b.spin.timestamps[i] * b.spin.durationUs - winStartUs) / spanUs;
    }
  }
  return { points, timestamps, durationUs: spanUs, hasB: Boolean(b) };
}

export async function replayMergedDual(options: MergedReplayOptions): Promise<MergedReplayResult> {
  const started = Date.now();
  const extrinsic = options.extrinsic ?? MEASURED_DUAL_HEAD_AB;
  const x = extrinsicMatrix(extrinsic);
  const minimumPoints = options.minimumPoints ?? 1000;
  const skip = options.skipSeconds ?? 0;

  // The replay window is ABSOLUTE wall time, derived from A's journal start —
  // the two forwarders boot at different times, so a per-journal-relative
  // window would slice different segments of the walk (measured on walk4: the
  // B journal starts 22.8 s after A's).
  const journalA = readRawJournal(options.journalAPath);
  const journalB = readRawJournal(options.journalBPath);
  if (journalA.frames.length === 0) throw new Error(`${options.journalAPath}: no frames`);
  const baseUs = journalA.frames[0].wallUs;
  const windowStartUs = baseUs + skip * 1e6;
  const windowEndUs = options.maxSeconds !== undefined ? windowStartUs + options.maxSeconds * 1e6 : Infinity;

  const a = collectSpins(journalA, 'A', windowStartUs, windowEndUs, minimumPoints);
  const b = collectSpins(journalB, 'B', windowStartUs, windowEndUs, minimumPoints);
  if (a.spins.length === 0) throw new Error('sensor A: no spins in window');
  if (b.spins.length === 0) throw new Error('sensor B: no spins in window');

  const pairs = pairSpins(a.spins, b.spins);
  const odometry = a.odometry as {
    min_range?: number;
    max_range?: number;
    voxel_size?: number;
    imu_deskew?: { yaw_axis?: string; sign?: number; offset_us?: number; bias_tau_ms?: number };
  };

  // Per-sensor gyro deskew against the shared IMU stream (A's journal's
  // tagged frames). Enabled by passing offsets; A's journal's recorded
  // imu_deskew config supplies the yaw axis/sign/bias defaults.
  const imuJournalPath = options.imuJournalPath ?? options.journalAPath;
  const deskewImuFrames =
    options.deskewOffsetAUs !== undefined || options.deskewOffsetBUs !== undefined
      ? collectImuFrames(
          readRawJournal(imuJournalPath),
          windowStartUs - IMU_FEED_LEAD_US,
          windowEndUs + IMU_FEED_LEAD_US,
        )
      : [];
  const deskewEnabled = deskewImuFrames.length > 0 && options.deskewOffsetAUs !== undefined;
  if ((options.deskewOffsetAUs !== undefined || options.deskewOffsetBUs !== undefined) && !deskewEnabled) {
    throw new Error(
      `--deskew-offset-a-us is required with deskew (B's offset alone cannot enable it); ` +
        `got ${deskewImuFrames.length} IMU frames from ${imuJournalPath}`,
    );
  }
  const offsetA = options.deskewOffsetAUs ?? odometry.imu_deskew?.offset_us;
  const offsetB = options.deskewOffsetBUs;
  // The IMU is level on the head and both lidars are tilted, so each cloud needs
  // the gyro in its own axes.
  const recordedImu = (journalA.header.create_raw_capture as { imu?: { lidar_from_imu_xyzw?: Quaternion } }).imu;
  const mountA = options.aFromImuXyzw ?? recordedImu?.lidar_from_imu_xyzw ?? NOMINAL_A_FROM_IMU_XYZW;
  const mountB = bFromImu(extrinsic, mountA);
  const deskewWorker = deskewEnabled
    ? new DeskewWorker({
        cwd: path.resolve('clients/kiss-icp'),
        python: process.env.ODOM_WORKER_PYTHON ?? 'clients/kiss-icp/.venv/bin/python',
        yawAxis: (odometry.imu_deskew?.yaw_axis as 'x' | 'y' | 'z' | undefined) ?? 'z',
        sign: odometry.imu_deskew?.sign ?? 1,
        offsetUs: offsetA,
        biasTauMs: odometry.imu_deskew?.bias_tau_ms,
      })
    : null;
  if (deskewWorker) await deskewWorker.ready();

  const worker = new OdomWorker(
    [process.env.ODOM_WORKER_PYTHON ?? 'clients/kiss-icp/.venv/bin/python', '-m', 'pcv_kiss_icp.odom_worker'],
    {
      cwd: path.resolve('clients/kiss-icp'),
      minRange: options.minRange ?? odometry.min_range ?? 0.5,
      maxRange: options.maxRange ?? odometry.max_range ?? 100.0,
      voxelSize: options.voxelSize ?? odometry.voxel_size,
      // The merged clouds are already gyro-deskewed per sensor; leaving
      // KISS-ICP's internal deskew on would double-correct the timestamps.
      ...(deskewEnabled ? { noKissDeskew: true } : {}),
    },
  );
  await worker.ready();

  // Publisher session (same durable path as the legacy KISS-ICP publisher): no
  // raw_capture block, so the server stores whatever this publisher says.
  let ws: WebSocket | null = null;
  let sequence = 0;
  let acked = 0;
  let sent = 0;
  const serverErrors: string[] = [];
  if (!options.noPublish) {
    ws = new WebSocket(options.serverUrl, { perMessageDeflate: false });
    ws.binaryType = 'nodebuffer';
    await new Promise<void>((resolve, reject) => {
      ws!.once('error', (error: Error) => reject(error));
      ws!.once('open', () => {
        ws!.send(
          JSON.stringify({
            type: 'create_session',
            protocol_version: 1,
            session_id: options.replaySessionId,
            publisher_id: 'merged-dual-replay',
            started_at: new Date().toISOString(),
            frame_id: 'merged_dual',
            units: 'meters',
          }),
        );
        ws!.on('message', (data: Buffer, isBinary: boolean) => {
          if (isBinary) return;
          const message = JSON.parse(data.toString()) as { type: string; sequence?: number; server_sequence?: number };
          if (message.type === 'session_ack') {
            sequence = message.server_sequence ?? 0;
            resolve();
          } else if (message.type === 'point_batch_ack') {
            acked += 1;
            // NOTE: never take the sequence from acks — the publisher OWNS its
            // sequence space. Acks lag in-flight sends, so resetting the
            // counter from an ack rewinds it and the next batch reuses an
            // already-sent sequence ("Expected sequence 159, received 150").
          } else if (message.type === 'error') {
            // Post-ack errors must not vanish into the settled session_ack
            // promise — record them so the drain reports the real cause.
            serverErrors.push((JSON.parse(data.toString()) as { message: string }).message);
            reject(new Error(`server error: ${serverErrors[serverErrors.length - 1]}`));
          }
        });
      });
      ws!.once('close', () => reject(new Error('server closed the connection before ack')));
    });
  }

  const trajectory: TrajectorySample[] = [];
  const wallBaseUs = pairs[0].a.wallStartUs;
  let merged = 0;
  let aOnly = 0;
  let pointsA = 0;
  let pointsB = 0;
  let deskewAppliedA = 0;
  let deskewAppliedB = 0;
  let imuFeedIndex = 0;
  let prev: { xyz: [number, number, number]; q: [number, number, number, number] } | null = null;
  let pathLengthM = 0;
  let totalRotationDeg = 0;
  let lastError: Error | null = null;

  try {
    for (const pair of pairs) {
      // Pace the gyro feed with the spins, a little ahead of them (the buffer
      // trims oldest, so a full-upfront feed loses early coverage).
      if (deskewWorker) {
        while (
          imuFeedIndex < deskewImuFrames.length &&
          deskewImuFrames[imuFeedIndex].wallUs <= pair.a.wallEndUs + IMU_FEED_LEAD_US
        ) {
          deskewWorker.sendImu(deskewImuFrames[imuFeedIndex].payload);
          imuFeedIndex += 1;
        }
      }
      // Per-sensor deskew (each in its own frame, own clock offset), then the
      // frozen X_AB maps B's deskewed cloud into A's frame — deskew keeps the
      // points in B's spin-START frame, so the static extrinsic composes.
      let aPoints: Float64Array = pair.a.spin.points;
      let bPoints: Float64Array | null = pair.b ? pair.b.spin.points : null;
      if (deskewWorker && offsetA !== undefined) {
        const result = await deskewWorker.deskew(aPoints, pair.a.spin.timestamps, {
          t0Us: pair.a.spin.timestampUs,
          durationUs: pair.a.spin.durationUs,
          offsetUs: offsetA,
          lidarFromImuXyzw: mountA,
        });
        if (result.applied) {
          aPoints = Float64Array.from(result.points);
          deskewAppliedA += 1;
        }
      }
      if (deskewWorker && pair.b && offsetB !== undefined) {
        const result = await deskewWorker.deskew(bPoints!, pair.b.spin.timestamps, {
          t0Us: pair.b.spin.timestampUs,
          durationUs: pair.b.spin.durationUs,
          offsetUs: offsetB,
          lidarFromImuXyzw: mountB,
        });
        if (result.applied) {
          bPoints = Float64Array.from(result.points);
          deskewAppliedB += 1;
        }
      }
      const mergedSpin = mergePair(pair, x, aPoints, bPoints);
      const nA = pair.a.spin.points.length / 3;
      pointsA += nA;
      if (mergedSpin.hasB) {
        merged += 1;
        pointsB += mergedSpin.points.length / 3 - nA;
      } else {
        aOnly += 1;
      }
      const result = await worker.registerSpin(mergedSpin.points, mergedSpin.timestamps, {
        t0Us: pair.a.spin.timestampUs,
        durationUs: mergedSpin.durationUs,
      });
      const xyz: [number, number, number] = [result.translationM[0], result.translationM[1], result.translationM[2]];
      const q: [number, number, number, number] = [
        result.rotationXyzw[0], result.rotationXyzw[1], result.rotationXyzw[2], result.rotationXyzw[3],
      ];
      if (prev) {
        pathLengthM += Math.hypot(xyz[0] - prev.xyz[0], xyz[1] - prev.xyz[1], xyz[2] - prev.xyz[2]);
        // Relative rotation angle between consecutive poses.
        const [x1, y1, z1, w1] = prev.q;
        const [x2, y2, z2, w2] = q;
        const dot = Math.abs(x1 * x2 + y1 * y2 + z1 * z2 + w1 * w2);
        totalRotationDeg += 2 * Math.acos(Math.min(1, dot)) * (180 / Math.PI);
      }
      prev = { xyz, q };
      trajectory.push({
        t: (pair.a.wallStartUs - wallBaseUs) / 1e6,
        xyz,
        q,
        points: mergedSpin.points.length / 3,
        hasB: mergedSpin.hasB,
      });

      if (ws && ws.readyState === WebSocket.OPEN) {
        const { payload, bounds } = encodeDeskewed(result.deskewed);
        const count = payload.byteLength / 18;
        if (count === 0) continue;
        const timestamp = new Date().toISOString();
        ws.send(
          JSON.stringify({
            type: 'pose_update',
            session_id: options.replaySessionId,
            publisher_id: 'merged-dual-replay',
            sequence: ++sequence,
            timestamp,
            pose: { translation_m: xyz, rotation_xyzw: q },
          }),
        );
        ws.send(
          JSON.stringify({
            type: 'point_batch_header',
            session_id: options.replaySessionId,
            publisher_id: 'merged-dual-replay',
            sequence: ++sequence,
            timestamp,
            pose_sequence: sequence - 1,
            point_count: count,
            point_format: 'xyz_rgb_i_v1',
            encoding: 'binary_le',
            compression: 'none',
            stride_bytes: 18,
            bounds_local: bounds,
          }),
        );
        ws.send(payload, { binary: true });
        sent += 1;
      }
    }
  } catch (error) {
    lastError = error instanceof Error ? error : new Error(String(error));
  } finally {
    deskewWorker?.close();
    worker.close();
    if (ws && ws.readyState === WebSocket.OPEN) {
      // Drain: a full replay can buffer hundreds of MB on the socket (spin
      // clouds are ~0.5 MB each); closing while the send buffer is still full
      // silently drops every batch still in flight (measured: 75 of 296 batches
      // landed before this drain existed). Wait for the server's acks to catch
      // up, then close.
      const drainDeadline = Date.now() + 120_000;
      while (acked < sent && Date.now() < drainDeadline) {
        await new Promise((resolve) => setTimeout(resolve, 100));
      }
      if (acked < sent) {
        throw new Error(
          `server acked only ${acked} of ${sent} batches before the drain deadline` +
            (serverErrors.length ? ` (last server error: ${serverErrors[serverErrors.length - 1]})` : ''),
        );
      }
      ws.send(
        JSON.stringify({
          type: 'close_session',
          session_id: options.replaySessionId,
          publisher_id: 'merged-dual-replay',
          sequence: ++sequence,
        }),
      );
      // Give the server a beat to persist the close + final batches.
      await new Promise((resolve) => setTimeout(resolve, 500));
      ws.close();
    }
  }
  if (lastError) throw lastError;

  const first = trajectory[0]?.xyz ?? [0, 0, 0];
  const last = trajectory.length > 0 ? trajectory[trajectory.length - 1].xyz : first;
  const netDisplacementM = Math.hypot(last[0] - first[0], last[1] - first[1], last[2] - first[2]);
  const bUsed = pairs.filter((p) => p.b !== null).length;

  if (options.trajectoryOut) {
    fs.writeFileSync(
      options.trajectoryOut,
      JSON.stringify(
        {
          extrinsic,
          session: options.replaySessionId,
          samples: trajectory,
        },
        null,
        2,
      ),
    );
  }

  return {
    mergedSpins: merged,
    aOnlySpins: aOnly,
    bSpinsUsed: bUsed,
    bSpinsTotal: b.spins.length,
    pointsA,
    pointsB,
    pathLengthM,
    netDisplacementM,
    totalRotationDeg,
    wallSeconds: (Date.now() - started) / 1000,
    trajectory,
    deskewAppliedA,
    deskewAppliedB,
  };
}

function parseArgs(argv: string[]): MergedReplayOptions {
  const values = new Map<string, string>();
  for (let i = 0; i < argv.length; i += 2) {
    values.set(argv[i], argv[i + 1] ?? '');
  }
  const sessionA = values.get('--session-a');
  const sessionB = values.get('--session-b');
  if (!sessionA || !sessionB) {
    throw new Error(
      'usage: replay-merged-dual.ts --session-a <id> --session-b <id> [--data-dir data] [--extrinsic-json <file>] [--skip-seconds 0] [--max-seconds <s>] [--trajectory-out <file>]',
    );
  }
  const dataDir = values.get('--data-dir') ?? 'data';
  return {
    journalAPath: path.join(dataDir, 'log', `${sessionA}.raw`),
    journalBPath: path.join(dataDir, 'log', `${sessionB}.raw`),
    serverUrl: values.get('--server-url') ?? 'ws://localhost:8080/ws/ingest',
    replaySessionId: values.get('--replay-session-id') ?? `${sessionA}-merged`,
    skipSeconds: values.get('--skip-seconds') ? Number(values.get('--skip-seconds')) : undefined,
    maxSeconds: values.get('--max-seconds') ? Number(values.get('--max-seconds')) : undefined,
    trajectoryOut: values.get('--trajectory-out'),
    imuJournalPath: values.get('--imu-journal'),
    ...(values.get('--deskew-offset-a-us') ? { deskewOffsetAUs: Number(values.get('--deskew-offset-a-us')) } : {}),
    ...(values.get('--deskew-offset-b-us') ? { deskewOffsetBUs: Number(values.get('--deskew-offset-b-us')) } : {}),
    ...(values.get('--extrinsic-json')
      ? { extrinsic: loadExtrinsics(values.get('--extrinsic-json')!) }
      : {}),
  };
}

if (process.argv[1] && path.resolve(process.argv[1]).endsWith(path.join('scripts', 'replay-merged-dual.ts'))) {
  const options = parseArgs(process.argv.slice(2));
  if (!fs.existsSync(options.journalAPath)) throw new Error(`no journal at ${options.journalAPath}`);
  if (!fs.existsSync(options.journalBPath)) throw new Error(`no journal at ${options.journalBPath}`);
  replayMergedDual(options)
    .then((result) => {
      const deskew =
        result.deskewAppliedA || result.deskewAppliedB
          ? `, deskew A ${result.deskewAppliedA}/${result.mergedSpins + result.aOnlySpins} B ${result.deskewAppliedB}/${result.mergedSpins}`
          : '';
      console.log(
        `merged ${result.mergedSpins} dual spins (+${result.aOnlySpins} A-only) from ${result.pointsA + result.pointsB} points ` +
          `(${result.pointsB} from B) -> path ${result.pathLengthM.toFixed(1)} m, net ${result.netDisplacementM.toFixed(1)} m, ` +
          `rotation ${result.totalRotationDeg.toFixed(0)}°${deskew} in ${result.wallSeconds.toFixed(1)}s (session ${options.replaySessionId})`,
      );
    })
    .catch((error: Error) => {
      console.error(error.message);
      process.exit(1);
    });
}
