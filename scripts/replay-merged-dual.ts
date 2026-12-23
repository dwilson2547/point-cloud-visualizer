// Merged-dual replay: the pre-pipeline fusion stage for the dual VLP-16 head
// (docs/dual-vlp16-head.md). Replays TWO raw-capture journals (the same walk,
// one per sensor) offline, assembles each sensor's spins independently, pairs
// them by the lidars' own clocks, transforms B's points into A's frame with the FROZEN
// extrinsic (measured value in code, or a calibrated JSON), and runs ONE odometry worker
// (KISS-ICP) over each merged cloud — exactly the user's architecture: build
// the pre-pipeline point cloud ourselves, then feed it in for global odometry.
// The fused batches + poses publish through the standard durable ingest path
// (same wire as the legacy KISS-ICP publisher), so the session is stored,
// viewable and replayable like any other.
//
// Usage:
//   npx tsx scripts/replay-merged-dual.ts --session-a <walk-a> --session-b <walk-b> \
//     [--data-dir <server data folder>] [--replay-session-id <id>] [--server-url ws://localhost:8080/ws/ingest] \
//     [--data-dir-b <data dir of B, when it is not A's>] [--extrinsic-json <file>] \
//     [--skip-seconds 0] [--max-seconds <s>] [--trajectory-out <file.json>] [--imu off] [--remove-body on]
//
// When A's recording has the IMU, it is used without further options: A's clock
// offset to it is in the recording, and B's follows from the lidars' own clocks.
//
// The extrinsic is NEVER estimated here. `--extrinsic-json` points at a file in
// src/dual-head-extrinsics.ts's shape; without it the measured v1-head value in
// that module is used.
//
// Two clocks note: the sensors' µs counters are independent, but both run at the
// same rate, so they differ by one constant per recording. lidarClockOffset
// measures it, and pairing and the merged per-point timestamps go by it. The
// journal's wall stamps are arrival times, up to 3 s late on the recorded walks;
// they only pick the replay window and pace the gyro feed.

import fs from 'node:fs';
import path from 'node:path';
import process from 'node:process';
import { WebSocket } from 'ws';

import { readRawJournal } from '../src/raw-journal.js';
import { journalOf } from '../src/recordings.js';
import { SpinAssembler, TOP_OF_HOUR_US, VLP16_PACKET_BYTES, type Spin } from '../src/spin-assembler.js';
import {
  HeadJoiner,
  MAX_PAIR_LAG_SPINS,
  headCapture,
  joinedOdometryOptions,
  lidarPacket,
  lidarRestarted,
  mergePair,
  withinHalfHour,
  type SpinPair,
  type TimedSpin,
} from '../src/dual-head-join.js';
import { OdomWorker } from '../src/odom-worker.js';
import { encodeDeskewed } from '../src/raw-capture.js';
import {
  extrinsicMatrix,
  loadExtrinsics,
  type DualHeadExtrinsics,
  type Quaternion,
} from '../src/dual-head-extrinsics.js';
import type { LaserCalibration } from '../src/vlp32-calibration.js';
import { RAW_FRAME_KIND_IMU } from '../src/protocol.js';
import { DEFAULT_CALIBRATION, calibrationNamed, lasersFor, type HeadCalibration } from '../src/head-calibration.js';
import { ImuRecordFramer } from '../src/imu-framer.js';
import { DeskewWorker } from '../src/deskew-worker.js';
import { DEFAULT_BODY_CYLINDER, GravityEstimate, removeBody, type BodyCylinder } from '../src/body-filter.js';

export interface MergedReplayOptions {
  journalAPath: string;
  journalBPath: string;
  serverUrl: string;
  replaySessionId: string;
  // Laser table and alignment (default: src/head-calibration.ts's). `extrinsic` replaces its alignment.
  calibration?: HeadCalibration;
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
  // stream with its own sensor->IMU clock offset, both to the moment the first
  // of the two spins began, THEN B is transformed into A's frame, THEN the
  // merged cloud is registered (with KISS-ICP's internal deskew disabled — the
  // clouds are already corrected), starting from the gyro's rotation since the
  // last spin.
  // Offsets default to the one recorded in A's journal, and to A's less the
  // difference between the lidars' clocks for B. useImu: false turns all of it off.
  useImu?: boolean;
  imuJournalPath?: string;
  deskewOffsetAUs?: number;
  deskewOffsetBUs?: number;
  // IMU axes -> A's axes (default: the journal's recorded mount, else the dual
  // head's nominal). B's follows from it and the extrinsic.
  aFromImuXyzw?: Quaternion;
  // Drop the person carrying the rig from every joined cloud before odometry
  // (src/body-filter.ts). Needs the IMU: the cylinder stands along the accelerometer's up.
  removeBody?: BodyCylinder;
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
  // With removeBody: points dropped, and spins left uncut because gravity was not known yet.
  bodyPointsRemoved: number;
  bodySpinsUncut: number;
}

export interface TrajectorySample {
  t: number; // seconds from first merged spin (A's lidar clock)
  xyz: [number, number, number];
  q: [number, number, number, number]; // xyzw
  points: number;
  hasB: boolean;
}

type RawJournal = ReturnType<typeof readRawJournal>;

// Assemble one sensor's spins from its journal over an ABSOLUTE wall-clock
// interval. The interval comes from A's journal start (skip/max are relative to
// A's first frame) — the two forwarders start at different wall times (measured
// on walk4: B's journal begins 22.8 s after A's), so windows computed relative
// to each journal's own start would cover different segments of the walk and
// the pairing would starve.
export function collectSpins(
  journal: RawJournal,
  label: string,
  startUs: number,
  endUs: number,
  minimumPoints: number,
): { spins: TimedSpin[]; calibration: LaserCalibration[]; odometry: Record<string, unknown> } {
  if (journal.truncatedBytes > 0) {
    console.warn(`${label}: ${journal.truncatedBytes} discarded tail/corrupt bytes`);
  }
  if (journal.frames.length === 0) {
    throw new Error('journal contains no frames');
  }
  const spins = [...assembleSpins(journal, startUs, endUs, minimumPoints)];
  return { spins, ...captureSettings(journal) };
}

function captureSettings(journal: RawJournal): { calibration: LaserCalibration[]; odometry: Record<string, unknown> } {
  const rawCapture = journal.header.create_raw_capture as Record<string, unknown>;
  return {
    calibration: (rawCapture.calibration as { lasers: LaserCalibration[] }).lasers,
    odometry: (rawCapture.odometry as Record<string, unknown>) ?? {},
  };
}

// The spins one at a time, in order. The same journal and window give the same spins
// every time.
function* assembleSpins(
  journal: RawJournal,
  startUs: number,
  endUs: number,
  minimumPoints: number,
  calibration: HeadCalibration = DEFAULT_CALIBRATION,
): Generator<TimedSpin> {
  const assembler = new SpinAssembler(lasersFor(captureSettings(journal).calibration, calibration), minimumPoints);
  const tagged = journal.header.tagged;
  for (const frame of journal.frames) {
    if (frame.wallUs > endUs) break;
    if (frame.wallUs < startUs) continue;
    const packet = lidarPacket(frame.payload, tagged);
    if (!packet) continue;
    let completed: Spin[];
    try {
      completed = assembler.addPacket(packet);
    } catch {
      continue; // malformed packet: same tolerance as the live raw inlet
    }
    for (const spin of completed) {
      yield { spin, arrivalUs: frame.wallUs };
    }
  }
}

// When each spin happened, without its points. Pairing needs the whole walk at once, and
// the points of a whole walk are about 15 MB per second of it.
function spinTimings(spins: Iterable<TimedSpin>): TimedSpin[] {
  const timings: TimedSpin[] = [];
  const none = { points: new Float64Array(0), intensities: new Uint8Array(0), timestamps: new Float64Array(0) };
  for (const { spin, arrivalUs } of spins) {
    timings.push({
      spin: { ...none, timestampUs: spin.timestampUs, durationUs: spin.durationUs },
      arrivalUs,
    });
  }
  return timings;
}

// Reads on to the spin a timing belongs to. Timings must be asked for in order.
function spinReader(spins: Iterator<TimedSpin>): (timing: TimedSpin) => TimedSpin {
  return (timing) => {
    for (let next = spins.next(); !next.done; next = spins.next()) {
      if (next.value.spin.timestampUs === timing.spin.timestampUs) return next.value;
    }
    throw new Error(`no spin at ${timing.spin.timestampUs} µs when reading the recording again`);
  };
}

// How far the gyro feed runs ahead of the spins. The record that covers a spin's end
// can arrive well after the spin's last packet (walk 1: 0.3 s late for 10% of spins,
// 1.2 s at worst), and a spin without full coverage is not deskewed at all. Small
// against the worker's ~60 s gyro buffer.
const IMU_FEED_LEAD_US = 5_000_000;

// Spins sent to the server and not yet stored by it, at most (about 0.5 MB each).
const MAX_UNACKED_SPINS = 50;

// Collect the IMU payload frames (tagged kind 0x02) from a journal over the
// absolute wall window, keeping each blob's wall stamp so the deskew feed can
// pace with the spins (the worker's gyro buffer trims its oldest records; a
// feed that runs ahead of the spins would trim away coverage for later spins).
// Payloads are re-framed: captures made before ImuRecordFramer existed (walk 1)
// hold good records at the wrong byte phase, and this recovers them.
function collectImuFrames(
  journal: RawJournal,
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

// A stream heard from within this long is delivering, not stalled.
const FRESH_US = 20_000;
// What the median needs: 20 s of any walk is good to 1.3 ms, 10 s nearly always to
// 5 ms, and a few seconds can be off by whole spins.
const OFFSET_WINDOW_US = 20_000_000;
const OFFSET_MINIMUM_US = 10_000_000;
// The newest packet time per arrival stamp (a burst shares one stamp, the last one
// wins), and when the lidar restarted.
function packetClock(journal: RawJournal): { newest: Map<number, number>; restartsUs: number[] } {
  const newest = new Map<number, number>();
  const restartsUs: number[] = [];
  let last: { atUs: number; clockUs: number } | null = null;
  for (const frame of journal.frames) {
    const packet = lidarPacket(frame.payload, journal.header.tagged);
    if (packet?.byteLength !== VLP16_PACKET_BYTES) continue;
    const clockUs = packet.readUInt32LE(1200);
    const now = { atUs: frame.wallUs, clockUs };
    if (last && lidarRestarted(last, now)) restartsUs.push(frame.wallUs);
    last = now;
    newest.set(frame.wallUs, clockUs);
  }
  return { newest, restartsUs };
}

// B's lidar clock minus A's, µs, modulo one hour.
//
// At any moment the newest packet from each lidar was measured at almost the same
// time, because delivery delays hit both streams alike; the difference of their
// timestamps is the clock offset. Single samples are off by up to 1.4 s when one
// stream stalls alone, the median is not: on walk 1 it is 0.1 ms from the offset the
// gyro gives. Taken per packet, not per spin, so that a real difference between the
// two rotations is not mistaken for clock offset. Measured over the replay window if
// that is long enough, else over the whole recording.
export function lidarClockOffset(a: RawJournal, b: RawJournal, startUs = -Infinity, endUs = Infinity): number {
  const clocksA = packetClock(a);
  const clocksB = packetClock(b);
  const arrivals = [...new Set([...clocksA.newest.keys(), ...clocksB.newest.keys()])].sort((x, y) => x - y);

  const all: { atUs: number; offsetUs: number }[] = [];
  let lastA: { atUs: number; clockUs: number } | null = null;
  let lastB: { atUs: number; clockUs: number } | null = null;
  for (const atUs of arrivals) {
    const clockA = clocksA.newest.get(atUs);
    const clockB = clocksB.newest.get(atUs);
    if (clockA !== undefined) lastA = { atUs, clockUs: clockA };
    if (clockB !== undefined) lastB = { atUs, clockUs: clockB };
    // A stream that is stalled, not started or finished says nothing.
    if (!lastA || !lastB || atUs - lastA.atUs > FRESH_US || atUs - lastB.atUs > FRESH_US) continue;
    all.push({ atUs, offsetUs: lastB.clockUs - lastA.clockUs });
  }
  const spanUs = (list: typeof all): number => (list.length ? list[list.length - 1].atUs - list[0].atUs : 0);
  const inWindow = all.filter((s) => s.atUs >= startUs && s.atUs <= endUs);
  const windowed = spanUs(inWindow) >= OFFSET_WINDOW_US;
  const samples = windowed ? inWindow : all;
  if (spanUs(samples) < OFFSET_MINIMUM_US) {
    throw new Error(
      `the two recordings overlap for ${(spanUs(samples) / 1e6).toFixed(1)} s; matching the lidar clocks takes 10 s`,
    );
  }
  for (const [label, { restartsUs }] of [['A', clocksA], ['B', clocksB]] as const) {
    const restartUs = restartsUs.find((at) => !windowed || (at >= startUs && at <= endUs));
    if (restartUs === undefined) continue;
    const seconds = ((restartUs - a.frames[0].wallUs) / 1e6).toFixed(1);
    throw new Error(
      `lidar ${label} restarted ${seconds} s into the recording, so its clock has no single offset; ` +
        'replay one side of that at a time, 20 s or more (--skip-seconds / --max-seconds)',
    );
  }

  // Relative to one sample, so the median does not straddle the hour wrap.
  const reference = samples[0].offsetUs;
  const relative = samples.map((s) => withinHalfHour(s.offsetUs - reference)).sort((x, y) => x - y);
  const median = relative[Math.floor(relative.length / 2)];
  return withinHalfHour(reference + median);
}

// Pair each A spin with the B spin that started closest to it on the lidars' own
// clocks (clockOffsetUs from lidarClockOffset). Each B spin is used at most once; an
// A spin whose partner is missing stays alone.
export function pairSpins(a: TimedSpin[], b: TimedSpin[], clockOffsetUs: number): SpinPair[] {
  // Each spin list counts hours from its own first packet, so settle the whole hours
  // between them once, by arrival time.
  const clocksApartUs = a.length && b.length ? b[0].spin.timestampUs - a[0].spin.timestampUs : 0;
  const arrivalsApartUs = a.length && b.length ? b[0].arrivalUs - a[0].arrivalUs : 0;
  const hours = Math.round((clocksApartUs - clockOffsetUs - arrivalsApartUs) / TOP_OF_HOUR_US);
  const offsetUs = clockOffsetUs + hours * TOP_OF_HOUR_US;

  // The spin period from start to start: durationUs only runs from first to last return,
  // so it shrinks when part of the view is blank.
  const periods = a.slice(1).map((s, i) => s.spin.timestampUs - a[i].spin.timestampUs).sort((x, y) => x - y);
  const periodUs = periods.length ? periods[Math.floor(periods.length / 2)] : (a[0]?.spin.durationUs ?? 0);

  let next = 0;
  return a.map((aSpin) => {
    const pair: SpinPair = { a: aSpin, b: null, lagUs: 0 };
    let limitUs = MAX_PAIR_LAG_SPINS * periodUs;
    for (let k = next; k < b.length; k += 1) {
      const lagUs = b[k].spin.timestampUs - offsetUs - aSpin.spin.timestampUs;
      if (lagUs > limitUs) break;
      if (lagUs < -limitUs) continue;
      pair.b = b[k];
      pair.lagUs = lagUs;
      limitUs = Math.abs(lagUs);
      next = k + 1;
    }
    return pair;
  });
}

export async function replayMergedDual(options: MergedReplayOptions): Promise<MergedReplayResult> {
  const started = Date.now();
  const calibration = options.calibration ?? DEFAULT_CALIBRATION;
  const extrinsic = options.extrinsic ?? calibration.extrinsic;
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

  for (const [label, journal] of [['A', journalA], ['B', journalB]] as const) {
    if (journal.truncatedBytes > 0) console.warn(`${label}: ${journal.truncatedBytes} discarded tail/corrupt bytes`);
  }
  const spinsOf = (journal: RawJournal) => assembleSpins(journal, windowStartUs, windowEndUs, minimumPoints, calibration);
  const timingsA = spinTimings(spinsOf(journalA));
  const timingsB = spinTimings(spinsOf(journalB));
  if (timingsA.length === 0) throw new Error('sensor A: no spins in window');
  if (timingsB.length === 0) throw new Error('sensor B: no spins in window');

  const clockOffsetUs = lidarClockOffset(journalA, journalB, windowStartUs, windowEndUs);
  const pairs = pairSpins(timingsA, timingsB, clockOffsetUs);
  const capture = headCapture(journalA.header.create_raw_capture);
  // Per-sensor gyro deskew against the shared IMU stream (A's journal's
  // tagged frames). Enabled by passing offsets; A's journal's recorded
  // imu_deskew config supplies the yaw axis/sign/bias defaults.
  const imuJournalPath = options.imuJournalPath ?? options.journalAPath;
  const offsetA = options.deskewOffsetAUs ?? capture.imu?.offsetUs;
  if (options.deskewOffsetBUs !== undefined && offsetA === undefined) {
    throw new Error("--deskew-offset-a-us is required with deskew (B's offset alone cannot enable it)");
  }
  const deskewImuFrames =
    options.useImu !== false && offsetA !== undefined
      ? collectImuFrames(
          imuJournalPath === options.journalAPath ? journalA : readRawJournal(imuJournalPath),
          windowStartUs - IMU_FEED_LEAD_US,
          windowEndUs + IMU_FEED_LEAD_US,
        )
      : [];
  const deskewEnabled = deskewImuFrames.length > 0;
  if (options.useImu !== false && options.deskewOffsetAUs !== undefined && !deskewEnabled) {
    throw new Error(`no IMU frames in ${imuJournalPath}`);
  }
  if (options.aFromImuXyzw) capture.aFromImuXyzw = options.aFromImuXyzw;
  capture.imu = deskewEnabled ? { ...capture.imu, offsetUs: offsetA! } : null;
  capture.minRange = options.minRange ?? capture.minRange;
  capture.maxRange = options.maxRange ?? capture.maxRange;
  capture.voxelSize = options.voxelSize ?? capture.voxelSize;
  const python = process.env.ODOM_WORKER_PYTHON ?? 'clients/kiss-icp/.venv/bin/python';
  const cwd = path.resolve('clients/kiss-icp');
  const deskewWorker = capture.imu ? new DeskewWorker({ cwd, python, ...capture.imu }) : null;
  if (deskewWorker) await deskewWorker.ready();
  if (options.removeBody && !deskewWorker) {
    throw new Error('removing the operator needs the IMU (its accelerometer gives up), and this capture has none in use');
  }
  const gravity = options.removeBody ? new GravityEstimate() : null;
  const joiner =
    deskewWorker &&
    new HeadJoiner({ extrinsic, aFromImuXyzw: capture.aFromImuXyzw, deskewA: deskewWorker, deskewB: deskewWorker });

  const worker = new OdomWorker([python, '-m', 'pcv_kiss_icp.odom_worker'], { cwd, ...joinedOdometryOptions(capture) });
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
  const firstSpinUs = pairs[0].a.spin.timestampUs;
  let merged = 0;
  let aOnly = 0;
  let pointsA = 0;
  let pointsB = 0;
  let deskewAppliedA = 0;
  let deskewAppliedB = 0;
  let bodyPointsRemoved = 0;
  let bodySpinsUncut = 0;
  let imuFeedIndex = 0;
  let gravityIndex = 0;
  let prev: { xyz: [number, number, number]; q: [number, number, number, number] } | null = null;
  let pathLengthM = 0;
  let totalRotationDeg = 0;
  let lastError: Error | null = null;

  try {
    const readA = spinReader(spinsOf(journalA));
    const readB = spinReader(spinsOf(journalB));
    for (const timing of pairs) {
      const pair: SpinPair = { a: readA(timing.a), b: timing.b && readB(timing.b), lagUs: timing.lagUs };
      // Pace the gyro feed with the spins, a little ahead of them (the buffer
      // trims oldest, so a full-upfront feed loses early coverage).
      if (deskewWorker) {
        while (
          imuFeedIndex < deskewImuFrames.length &&
          deskewImuFrames[imuFeedIndex].wallUs <= pair.a.arrivalUs + IMU_FEED_LEAD_US
        ) {
          deskewWorker.sendImu(deskewImuFrames[imuFeedIndex].payload);
          worker.sendImu(deskewImuFrames[imuFeedIndex].payload);
          imuFeedIndex += 1;
        }
      }
      // Without the gyro the clouds are only put side by side, and KISS-ICP corrects them.
      const joined = joiner ? await joiner.join(pair, offsetA!, options.deskewOffsetBUs) : null;
      if (joined?.deskewedA) deskewAppliedA += 1;
      if (joined?.deskewedB) deskewAppliedB += 1;
      let mergedSpin = joined ?? mergePair(pair, x, pair.a.spin.points, pair.b && pair.b.spin.points);
      const nA = pair.a.spin.points.length / 3;
      pointsA += nA;
      if (pair.b) {
        merged += 1;
        pointsB += mergedSpin.points.length / 3 - nA;
      } else {
        aOnly += 1;
      }
      if (options.removeBody) {
        // Its own cursor: up as of this spin, not 5 s ahead like the deskew feed above.
        while (gravityIndex < deskewImuFrames.length && deskewImuFrames[gravityIndex].wallUs <= pair.a.arrivalUs) {
          gravity!.add(deskewImuFrames[gravityIndex].payload);
          gravityIndex += 1;
        }
        const up = gravity!.up();
        if (up) {
          const cut = removeBody(mergedSpin.points, mergedSpin.timestamps, up, options.removeBody);
          bodyPointsRemoved += cut.removed;
          mergedSpin = { ...mergedSpin, points: cut.points, timestamps: cut.timestamps };
        } else {
          bodySpinsUncut += 1;
        }
      }
      const result = await worker.registerSpin(mergedSpin.points, mergedSpin.timestamps, {
        t0Us: mergedSpin.t0Us,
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
        t: (pair.a.spin.timestampUs - firstSpinUs) / 1e6,
        xyz,
        q,
        points: mergedSpin.points.length / 3,
        hasB: pair.b !== null,
      });

      // Do not run ahead of the server: unsent clouds would pile up in memory.
      while (ws && ws.readyState === WebSocket.OPEN && sent - acked > MAX_UNACKED_SPINS) {
        await new Promise((resolve) => setTimeout(resolve, 5));
      }
      if (ws && ws.readyState !== WebSocket.OPEN) {
        throw new Error(`the server closed the connection after ${acked} of ${pairs.length} spins; the map is incomplete`);
      }
      if (ws) {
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
          calibration: calibration.name,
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
    bSpinsTotal: timingsB.length,
    pointsA,
    pointsB,
    pathLengthM,
    netDisplacementM,
    totalRotationDeg,
    wallSeconds: (Date.now() - started) / 1000,
    trajectory,
    deskewAppliedA,
    deskewAppliedB,
    bodyPointsRemoved,
    bodySpinsUncut,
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
      'usage: replay-merged-dual.ts --session-a <id> --session-b <id> [--data-dir <server data folder>] [--data-dir-b <dir>] [--calibration <name>] [--extrinsic-json <file>] [--skip-seconds 0] [--max-seconds <s>] [--trajectory-out <file>] [--imu off] [--remove-body on]',
    );
  }
  const dataDir = values.get('--data-dir'); // without: the recordings folder
  return {
    journalAPath: journalOf(sessionA, dataDir),
    journalBPath: journalOf(sessionB, values.get('--data-dir-b') ?? dataDir),
    serverUrl: values.get('--server-url') ?? 'ws://localhost:8080/ws/ingest',
    replaySessionId: values.get('--replay-session-id') ?? `${sessionA}-merged`,
    skipSeconds: values.get('--skip-seconds') ? Number(values.get('--skip-seconds')) : undefined,
    maxSeconds: values.get('--max-seconds') ? Number(values.get('--max-seconds')) : undefined,
    trajectoryOut: values.get('--trajectory-out'),
    ...(values.get('--imu') === 'off' ? { useImu: false } : {}),
    ...(values.get('--remove-body') === 'on' ? { removeBody: DEFAULT_BODY_CYLINDER } : {}),
    imuJournalPath: values.get('--imu-journal'),
    ...(values.get('--deskew-offset-a-us') ? { deskewOffsetAUs: Number(values.get('--deskew-offset-a-us')) } : {}),
    ...(values.get('--deskew-offset-b-us') ? { deskewOffsetBUs: Number(values.get('--deskew-offset-b-us')) } : {}),
    ...(values.has('--calibration') ? { calibration: calibrationNamed(values.get('--calibration')) } : {}),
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
