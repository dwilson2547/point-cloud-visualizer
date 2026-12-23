// A second way to make one map from both lidars of a recorded walk: RKO-LIO instead of KISS-ICP
// (docs/rko-lio.md). It stands next to join-walk and shares only code that was there already;
// nothing in the join-walk, live or server path knows about it.
//
//   rko-walk                     the newest walk
//   rko-walk 2217                the walk whose name contains "2217"
//   rko-walk --keep-body         leave the person carrying the rig in (default: removed,
//                                as join-walk --remove-body does)
//   rko-walk --param voxel_size=0.3    any RKO-LIO setting; may be given more than once
//   rko-walk --imu-position 0.01,0.05,-0.03   the IMU from lidar A's origin, metres, IMU axes
//   rko-walk --min-range 0.8 --seconds 60 --skip 10
//   rko-walk --trajectory out.json     write the path as well
//   rko-walk --dry-run           compute only, store nothing (works without a server)
//
// The map appears on port 8080 as <walk>-rko, next to join-walk's <walk>-joined.

import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import process from 'node:process';
import { WebSocket } from 'ws';

import { DEFAULT_BODY_CYLINDER, GravityEstimate, removeBody, type BodyCylinder } from '../src/body-filter.js';
import { headCapture, lidarPacket, mergePair, type SpinPair, type TimedSpin } from '../src/dual-head-join.js';
import {
  extrinsicMatrix,
  quaternionToMatrix,
  transformInto,
  type ExtrinsicMatrix,
  type Quaternion,
} from '../src/dual-head-extrinsics.js';
import { ImuRecordFramer } from '../src/imu-framer.js';
import { OdomWorker } from '../src/odom-worker.js';
import { POINT_FORMAT, POINT_STRIDE_BYTES, PROTOCOL_VERSION, RAW_FRAME_KIND_IMU } from '../src/protocol.js';
import { encodeDeskewed } from '../src/raw-capture.js';
import { readRawJournal, type Journal } from '../src/raw-journal.js';
import { listRecordings, recordingFile } from '../src/recordings.js';
import { SpinAssembler } from '../src/spin-assembler.js';
import { CALIBRATION_NAMES, DEFAULT_CALIBRATION, calibrationNamed, lasersFor, mapSuffix, type HeadCalibration } from '../src/head-calibration.js';
import type { LaserCalibration } from '../src/vlp32-calibration.js';
import { findWalks, plan, type SessionInfo } from './join-walk.js';
import { lidarClockOffset, pairSpins } from './replay-merged-dual.js';

const PORT_A = 8080;
const PORT_B = 8081;
const PUBLISHER_ID = 'rko-walk';
const CLIENT_DIR = path.resolve(import.meta.dirname, '..', 'clients', 'rko-lio');
const MINIMUM_POINTS = 1000;
// The record covering a spin's end can arrive up to 1.2 s after the spin (docs/dual-vlp16-head.md).
const IMU_LEAD_US = 5_000_000;
const MAX_UNSTORED = 50;
const STORE_TIMEOUT_MS = 120_000;
const CLOSE_TIMEOUT_MS = 60_000;

export interface Request {
  match?: string;
  keepBody: boolean;
  dryRun: boolean;
  params: string[];
  imuPosition?: string;
  minRange?: number;
  calibration?: HeadCalibration;
  skipSeconds: number;
  seconds?: number;
  trajectory?: string;
}

const USAGE =
  'usage: rko-walk [part of the walk name] [--keep-body] [--param name=value]... [--imu-position x,y,z] ' +
  `[--calibration ${CALIBRATION_NAMES}] ` +
  '[--min-range <m>] [--skip <s>] [--seconds <s>] [--trajectory <file>] [--dry-run]';

export function parseRequest(argv: string[]): Request {
  const request: Request = { keepBody: false, dryRun: false, params: [], skipSeconds: 0 };
  for (let i = 0; i < argv.length; i += 1) {
    const arg = argv[i];
    const text = (): string => {
      const value = argv[(i += 1)];
      if (value === undefined) throw new Error(`${arg} needs a value\n${USAGE}`);
      return value;
    };
    const number = (min: number, max: number): number => {
      const given = text();
      const value = Number(given);
      if (given.trim() === '' || !(value >= min && value <= max)) throw new Error(`${arg} takes a number from ${min} to ${max}, got "${given}"`);
      return value;
    };
    if (arg === '--keep-body') request.keepBody = true;
    else if (arg === '--dry-run') request.dryRun = true;
    else if (arg === '--param') {
      const pair = text();
      if (!/^\w+=.+$/.test(pair)) throw new Error(`--param takes name=value, got "${pair}"`);
      request.params.push(pair);
    } else if (arg === '--imu-position') {
      const position = text();
      const parts = position.split(',');
      if (parts.length !== 3 || !parts.every((p) => p.trim() !== '' && Math.abs(Number(p)) < 1)) {
        throw new Error(`--imu-position takes x,y,z in metres, got "${position}"`);
      }
      request.imuPosition = position;
    } else if (arg === '--calibration') request.calibration = calibrationNamed(text());
    else if (arg === '--min-range') request.minRange = number(0, 5);
    else if (arg === '--skip') request.skipSeconds = number(0, 1e6);
    else if (arg === '--seconds') request.seconds = number(1, 1e6);
    else if (arg === '--trajectory') request.trajectory = path.resolve(process.env.INIT_CWD ?? '.', text());
    else if (arg.startsWith('-') || request.match !== undefined) throw new Error(USAGE);
    else request.match = arg;
  }
  return request;
}

// <walk>-rko, or the next free <walk>-rko-2, -3, ...
export function outputName(walk: string, taken: Set<string>, calibration = DEFAULT_CALIBRATION): string {
  const base = `${walk}-rko${mapSuffix(calibration)}`;
  let name = base;
  for (let n = 2; taken.has(name); n += 1) name = `${base}-${n}`;
  return name;
}

// Both spins of a pair as they were measured, in the IMU's axes with the origin at lidar A, each
// point with its time. Not deskewed, unlike HeadJoiner's cloud: RKO-LIO does that itself.
export function mergeUncorrected(pair: SpinPair, aFromB: ExtrinsicMatrix, aFromImu: Quaternion): ReturnType<typeof mergePair> {
  const merged = mergePair(pair, aFromB, pair.a.spin.points, pair.b && pair.b.spin.points);
  const [x, y, z, w] = aFromImu;
  const points = new Float64Array(merged.points.length);
  transformInto({ r: quaternionToMatrix([-x, -y, -z, w]), t: [0, 0, 0] }, merged.points, points, 0);
  return { ...merged, points };
}

function* spinsOf(journal: Journal, startUs: number, endUs: number, calibration: HeadCalibration): Generator<TimedSpin> {
  const recorded = (journal.header.create_raw_capture.calibration as { lasers: LaserCalibration[] }).lasers;
  const assembler = new SpinAssembler(lasersFor(recorded, calibration), MINIMUM_POINTS);
  // From the very beginning also when the start is skipped: the assembler counts the times the
  // lidar's clock starts over at the top of the hour, and the IMU offset is for the first hour.
  for (const frame of journal.frames) {
    if (frame.wallUs > endUs) return;
    const packet = lidarPacket(frame.payload, journal.header.tagged);
    if (!packet) continue;
    let done: ReturnType<SpinAssembler['addPacket']>;
    try {
      done = assembler.addPacket(packet);
    } catch {
      continue; // a malformed packet, as in the live inlet
    }
    if (frame.wallUs < startUs) continue;
    for (const spin of done) yield { spin, arrivalUs: frame.wallUs };
  }
}

// Every pair of the walk, one at a time. Pairing needs all the times at once, but the points of a
// whole walk do not fit in memory, so the recordings are gone through twice.
export function* pairsOf(a: Journal, b: Journal, startUs: number, endUs: number, calibration: HeadCalibration): Generator<SpinPair> {
  const none = { points: new Float64Array(0), intensities: new Uint8Array(0), timestamps: new Float64Array(0) };
  const timesOf = (journal: Journal): TimedSpin[] => {
    const times: TimedSpin[] = [];
    for (const { spin, arrivalUs } of spinsOf(journal, startUs, endUs, calibration)) times.push({ spin: { ...spin, ...none }, arrivalUs });
    return times;
  };
  const [timesA, timesB] = [timesOf(a), timesOf(b)];
  if (timesA.length === 0 || timesB.length === 0) throw new Error(`no spins from lidar ${timesA.length === 0 ? 'A' : 'B'} in that part of the walk`);
  const pairs = pairSpins(timesA, timesB, lidarClockOffset(a, b, startUs, endUs));
  const [readA, readB] = [spinsOf(a, startUs, endUs, calibration), spinsOf(b, startUs, endUs, calibration)];
  const next = (spins: Generator<TimedSpin>, wanted: TimedSpin): TimedSpin => {
    for (let s = spins.next(); !s.done; s = spins.next()) {
      if (s.value.spin.timestampUs === wanted.spin.timestampUs) return s.value;
    }
    throw new Error(`no spin at ${wanted.spin.timestampUs} µs when reading the recording again`);
  };
  for (const { a: wantedA, b: wantedB, lagUs } of pairs) {
    yield { a: next(readA, wantedA), b: wantedB && next(readB, wantedB), lagUs };
  }
}

export function imuOf(journal: Journal): { wallUs: number; records: Buffer }[] {
  const framer = new ImuRecordFramer();
  const blocks: { wallUs: number; records: Buffer }[] = [];
  for (const { payload, wallUs } of journal.frames) {
    if (!journal.header.tagged || payload[0] !== RAW_FRAME_KIND_IMU) continue;
    for (const records of framer.push(payload.subarray(1))) blocks.push({ wallUs, records });
  }
  return blocks;
}

interface PlacedCloud {
  translation: [number, number, number];
  rotation: Quaternion;
  points: Float32Array;
}

// Stores a finished map through the server's normal ingest. Any refusal or lost connection ends
// the run: half a map that looks whole is worse than none.
export class MapWriter {
  stored = 0;
  private sent = 0;
  private sequence = 0;
  private problem: Error | null = null;

  private constructor(
    private readonly ws: WebSocket,
    private readonly url: string,
    private readonly sessionId: string,
  ) {}

  static async open(url: string, sessionId: string): Promise<MapWriter> {
    const ws = new WebSocket(url, { perMessageDeflate: false });
    const writer = new MapWriter(ws, url, sessionId);
    await new Promise<void>((resolve, reject) => {
      const fail = (message: string): void => {
        writer.problem ??= new Error(message);
        ws.terminate(); // an open connection would keep the process alive
        reject(writer.problem);
      };
      ws.on('error', (error) => fail(`map server: ${error.message}`));
      ws.on('close', () => fail('the map server closed the connection; the map is incomplete'));
      ws.on('open', () =>
        ws.send(
          JSON.stringify({
            type: 'create_session',
            protocol_version: PROTOCOL_VERSION,
            session_id: sessionId,
            publisher_id: PUBLISHER_ID,
            started_at: new Date().toISOString(),
            frame_id: 'rko_lio',
            units: 'meters',
          }),
        ),
      );
      ws.on('message', (data) => {
        const message = JSON.parse(data.toString()) as { type: string; server_sequence?: number; message?: string };
        if (message.type === 'session_ack') {
          writer.sequence = message.server_sequence ?? 0;
          resolve();
        } else if (message.type === 'point_batch_ack') writer.stored += 1;
        else if (message.type === 'error') fail(`the map server refused: ${message.message}`);
      });
    });
    return writer;
  }

  async write(cloud: PlacedCloud): Promise<void> {
    await this.drainTo(MAX_UNSTORED);
    const { payload, bounds } = encodeDeskewed(cloud.points);
    if (payload.byteLength === 0) return;
    const common = { session_id: this.sessionId, publisher_id: PUBLISHER_ID, timestamp: new Date().toISOString() };
    const poseSequence = ++this.sequence;
    this.ws.send(
      JSON.stringify({
        type: 'pose_update',
        ...common,
        sequence: poseSequence,
        pose: { translation_m: cloud.translation, rotation_xyzw: cloud.rotation },
      }),
    );
    this.ws.send(
      JSON.stringify({
        type: 'point_batch_header',
        ...common,
        sequence: ++this.sequence,
        pose_sequence: poseSequence,
        point_count: payload.byteLength / POINT_STRIDE_BYTES,
        point_format: POINT_FORMAT,
        encoding: 'binary_le',
        compression: 'none',
        stride_bytes: POINT_STRIDE_BYTES,
        bounds_local: bounds,
      }),
    );
    this.ws.send(payload, { binary: true });
    this.sent += 1;
  }

  // Marks the map finished, once the server has all of it.
  async finish(): Promise<void> {
    await this.drainTo(0);
    this.ws.send(
      JSON.stringify({
        type: 'close_session',
        session_id: this.sessionId,
        publisher_id: PUBLISHER_ID,
        sequence: ++this.sequence,
      }),
    );
    // The server says nothing when it has closed a session, only when it could not.
    const sessions = new URL('/sessions', this.url.replace(/^ws/, 'http'));
    for (const deadline = Date.now() + CLOSE_TIMEOUT_MS; ; ) {
      if (this.problem) throw this.problem;
      const list = (await (await fetch(sessions)).json()) as SessionInfo[];
      if (list.find((s) => s.sessionId === this.sessionId)?.closed) break;
      if (Date.now() > deadline) throw new Error('the map server did not mark the map as finished');
      await new Promise((resolve) => setTimeout(resolve, 100));
    }
    this.ws.close();
  }

  abandon(): void {
    this.ws.terminate();
  }

  private async drainTo(limit: number): Promise<void> {
    let [before, since] = [this.stored, Date.now()];
    while (!this.problem && this.sent - this.stored > limit) {
      if (this.stored !== before) [before, since] = [this.stored, Date.now()];
      if (Date.now() - since > STORE_TIMEOUT_MS) throw new Error(`the map server stored nothing for ${STORE_TIMEOUT_MS / 1000} s`);
      await new Promise((resolve) => setTimeout(resolve, 5));
    }
    if (this.problem) throw this.problem;
  }
}

export interface RkoOptions {
  journalA: string;
  journalB: string;
  output?: { serverUrl: string; sessionId: string }; // without: compute only
  removeBody?: BodyCylinder;
  params?: string[];
  imuPosition?: string;
  minRange?: number;
  calibration?: HeadCalibration;
  skipSeconds?: number;
  seconds?: number;
  onProgress?: (spins: number) => void;
}

export interface RkoResult {
  spins: number;
  bothLidars: number;
  beforeImu: number; // spins before the IMU's first record; not in the map either
  refused: number; // spins RKO-LIO could not place; they are not in the map
  imuMissing: number; // spins the IMU did not cover
  points: number;
  bodyPointsRemoved: number;
  pathM: number;
  endToStartM: number;
  samples: { t: number; xyz: [number, number, number]; q: Quaternion }[];
}

export async function rkoWalk(options: RkoOptions): Promise<RkoResult> {
  const python = process.env.RKO_WORKER_PYTHON ?? path.join(CLIENT_DIR, '.venv', 'bin', 'python');
  if (!fs.existsSync(python)) throw new Error(`RKO-LIO is not set up here; run clients/rko-lio/setup.sh (no ${python})`);
  const a = readRawJournal(options.journalA);
  const b = readRawJournal(options.journalB);
  if (a.frames.length === 0) throw new Error(`${options.journalA}: nothing recorded`);
  const capture = headCapture(a.header.create_raw_capture);
  if (capture.imu?.offsetUs === undefined) throw new Error('this recording has no IMU clock offset, and RKO-LIO cannot run without the IMU');
  if (capture.imu.sign !== undefined && capture.imu.sign !== 1) {
    // KISS-ICP only takes the gyro, so a mirrored one can be flipped there. Here it has to fit the accelerometer.
    throw new Error('this recording has its gyro sign reversed; RKO-LIO needs gyro and accelerometer in the same axes');
  }
  const imu = imuOf(a);
  if (imu.length === 0) throw new Error('this recording has no IMU data, and RKO-LIO cannot run without it');

  const startUs = a.frames[0].wallUs + (options.skipSeconds ?? 0) * 1e6;
  const endUs = options.seconds === undefined ? Infinity : startUs + options.seconds * 1e6;
  const calibration = options.calibration ?? DEFAULT_CALIBRATION;
  const aFromB = extrinsicMatrix(calibration.extrinsic);
  const gravity = new GravityEstimate();
  const result: RkoResult = {
    spins: 0, bothLidars: 0, beforeImu: 0, refused: 0, imuMissing: 0, points: 0, bodyPointsRemoved: 0, pathM: 0, endToStartM: 0, samples: [],
  };

  const worker = new OdomWorker(
    [
      python, '-m', 'pcv_rko_lio.worker',
      ...(options.params ?? []).flatMap((p) => ['--param', p]),
      ...(options.imuPosition ? [`--imu-position-m=${options.imuPosition}`] : []),
    ],
    {
      cwd: CLIENT_DIR,
      minRange: options.minRange ?? capture.minRange ?? 0.5,
      maxRange: capture.maxRange ?? 100,
      // Not the recording's voxel size: that one is meant for KISS-ICP.
      imuDeskew: capture.imu,
    },
  );
  let map: MapWriter | null = null;
  try {
    await worker.ready();
    let firstUs: number | null = null;
    let fed = 0;
    let felt = 0;
    for (const pair of pairsOf(a, b, startUs, endUs, calibration)) {
      for (; fed < imu.length && imu[fed].wallUs <= pair.a.arrivalUs + IMU_LEAD_US; fed += 1) {
        // Nothing from long before a skipped start.
        if (imu[fed].wallUs >= startUs - IMU_LEAD_US) worker.sendImu(imu[fed].records);
      }
      let cloud = mergeUncorrected(pair, aFromB, capture.aFromImuXyzw);
      if (options.removeBody) {
        // Up as of this spin, not seconds ahead of it.
        for (; felt < imu.length && imu[felt].wallUs <= pair.a.arrivalUs; felt += 1) gravity.add(imu[felt].records);
        const up = gravity.up();
        if (up) {
          const cut = removeBody(cloud.points, cloud.timestamps, up, options.removeBody);
          cloud = { ...cloud, points: cut.points, timestamps: cut.timestamps };
          result.bodyPointsRemoved += cut.removed;
        }
      }
      const placed = await worker.registerSpin(cloud.points, cloud.timestamps, { t0Us: cloud.t0Us, durationUs: cloud.durationUs });
      result.spins += 1;
      if (cloud.hasB) result.bothLidars += 1;
      options.onProgress?.(result.spins);
      if (placed.gated) {
        if (placed.imuDeskew || result.samples.length > 0) result.refused += 1;
        else result.beforeImu += 1;
        continue;
      }
      if (!placed.imuDeskew) result.imuMissing += 1;
      const xyz = placed.translationM;
      const last = result.samples.at(-1)?.xyz;
      if (last) result.pathM += Math.hypot(xyz[0] - last[0], xyz[1] - last[1], xyz[2] - last[2]);
      const atUs = cloud.t0Us + cloud.durationUs; // the pose is for the end of the spin
      firstUs ??= atUs;
      result.samples.push({ t: (atUs - firstUs) / 1e6, xyz, q: placed.rotationXyzw });
      result.points += placed.deskewed.length / 3;
      if (options.output) {
        // Only now, so that a walk that cannot be done leaves no empty map behind.
        map ??= await MapWriter.open(options.output.serverUrl, options.output.sessionId);
        await map.write({ translation: xyz, rotation: placed.rotationXyzw, points: placed.deskewed });
      }
    }
    await map?.finish();
  } catch (error) {
    map?.abandon();
    const reason = error instanceof Error ? error.message : String(error);
    // The server keeps what it has, and it looks like any other map in the list.
    throw new Error(map ? `${reason}\nThe map ${options.output?.sessionId} on the server is INCOMPLETE; do not use or compare it.` : reason);
  } finally {
    worker.close();
  }
  const [first, last] = [result.samples[0]?.xyz, result.samples.at(-1)?.xyz];
  if (!first || !last) throw new Error('RKO-LIO placed none of the spins');
  result.endToStartM = Math.hypot(last[0] - first[0], last[1] - first[1], last[2] - first[2]);
  return result;
}

async function sessionsOn(port: number): Promise<SessionInfo[]> {
  const response = await fetch(`http://localhost:${port}/sessions`).catch(() => null);
  if (!response?.ok) throw new Error(`The server on port ${port} does not answer. Try: sudo systemctl restart pcv-server@${port}`);
  return (await response.json()) as SessionInfo[];
}

async function main(): Promise<void> {
  const request = parseRequest(process.argv.slice(2));
  const sessions = request.dryRun ? [] : [...(await sessionsOn(PORT_A)), ...(await sessionsOn(PORT_B))];
  // join-walk's choice of walk, and its refusal while something is recording.
  const chosen = plan(
    { list: false, again: true, match: request.match },
    findWalks(listRecordings(), sessions),
    sessions,
    Date.now(),
  );
  if ('refuse' in chosen) throw new Error(chosen.refuse);
  const walk = chosen.walk.name;
  const sessionId = outputName(walk, new Set(sessions.map((s) => s.sessionId)), request.calibration);

  // A lost ssh connection must not end the run.
  process.on('SIGHUP', () => {});
  process.stdout.on('error', () => {});
  process.stderr.on('error', () => {});

  console.log(`RKO-LIO on ${walk}${request.calibration ? `, with the calibration "${request.calibration.name}"` : ''}. Reading both recordings first.`);
  const started = Date.now();
  const elapsed = (): string => {
    const s = Math.round((Date.now() - started) / 1000);
    return `${Math.floor(s / 60)}:${String(s % 60).padStart(2, '0')}`;
  };
  let shown = Date.now();
  const result = await rkoWalk({
    journalA: recordingFile(walk, 'a'),
    journalB: recordingFile(walk, 'b'),
    ...(request.dryRun ? {} : { output: { serverUrl: `ws://localhost:${PORT_A}/ws/ingest`, sessionId } }),
    ...(request.keepBody ? {} : { removeBody: DEFAULT_BODY_CYLINDER }),
    params: request.params,
    imuPosition: request.imuPosition,
    minRange: request.minRange,
    calibration: request.calibration,
    skipSeconds: request.skipSeconds,
    seconds: request.seconds,
    onProgress: (spins) => {
      if (Date.now() - shown < 15_000) return;
      shown = Date.now();
      console.log(`  ${spins} spins, ${elapsed()}`);
    },
  });
  if (request.trajectory) fs.writeFileSync(request.trajectory, JSON.stringify({ walk, samples: result.samples }));
  console.log(
    `Done in ${elapsed()}: ${result.spins} spins (${result.bothLidars} from both lidars), ` +
      `path ${result.pathM.toFixed(1)} m, end ${result.endToStartM.toFixed(2)} m from the start.`,
  );
  if (!request.keepBody) console.log(`Removed ${result.bodyPointsRemoved} points of the person carrying the rig.`);
  if (result.beforeImu > 0) console.log(`Left out the first ${result.beforeImu} spins, from before the IMU's first record.`);
  if (result.refused > 0) console.log(`WARNING: ${result.refused} spins could not be placed and are not in the map.`);
  if (result.imuMissing > 0) console.log(`WARNING: the IMU did not cover ${result.imuMissing} spins.`);
  if (!request.dryRun) console.log(`http://${os.hostname()}.local:${PORT_A}/?session_id=${sessionId}`);
}

if (process.argv[1] && path.basename(process.argv[1]) === 'rko-walk.ts') {
  main().catch((error: Error) => {
    console.error(error.message);
    process.exit(1);
  });
}
