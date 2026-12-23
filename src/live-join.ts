// The live map of the dual VLP-16 head: one odometry over both lidars' joined clouds, while
// the walk is being recorded (docs/dual-vlp16-head.md, "The live joined map").
//
//   two servers, recording only          this process                    one of the servers
//   A's packets + IMU -> <walk>-a.raw \
//                                      > pair, correct, join, register -> <walk>-joined-live
//   B's packets       -> <walk>-b.raw /
//
// It follows the two recordings on disk and never writes to them, so the recordings are
// complete whatever happens here, and scripts/join-walk makes the full map from them
// afterwards. This one is thinned, and when the machine falls behind it leaves pairs out.
//
// Usage (deploy/pcv-live-join.service):
//   node dist/src/live-join.js [--data-a ~/pcv-live/8080] [--data-b ~/pcv-live/8081] \
//     [--server http://localhost:8080] [--keep-one-in 5] [--calibration plain] [--extrinsic-json <file>]

import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import process from 'node:process';

import { DeskewWorker } from './deskew-worker.js';
import { loadExtrinsics, type DualHeadExtrinsics } from './dual-head-extrinsics.js';
import { HeadJoiner, headCapture, joinedOdometryOptions, type HeadCapture, type SpinPair } from './dual-head-join.js';
import { DEFAULT_CALIBRATION, calibrationNamed, lasersFor, type HeadCalibration } from './head-calibration.js';
import { ImuRecordFramer } from './imu-framer.js';
import { IMU_KIND_GYRO, decodeImuRecord } from './imu-log.js';
import { CatchUp, LidarClocks, LivePairer } from './live-pairing.js';
import { MapPublisher, type PlacedCloud } from './map-publisher.js';
import { OdomWorker } from './odom-worker.js';
import { IMU_RECORD_BYTES, RAW_FRAME_KIND_IMU, RAW_FRAME_KIND_PACKET, type Pose } from './protocol.js';
import { RAW_CAPTURE_DEFAULTS } from './raw-capture.js';
import { JournalTail, type JournalFrame } from './raw-journal.js';
import { SpinAssembler, VLP16_PACKET_BYTES } from './spin-assembler.js';
import type { LaserCalibration } from './vlp32-calibration.js';

const READ_EVERY_MS = 10;
const READ_BYTES = 256 * 1024; // of each recording at a time, a quarter of a second
// Not reading on leaves the data on disk instead of in memory.
const MAX_SPINS_IN_MEMORY = 60;
// The gyro reading for a spin's end can arrive after the spin's last packet.
const GYRO_WAIT_MS = 500;
const GYRO_SILENT_MS = 1_000;
// Clouds with the odometry worker: one it works on, one it can start on straight away.
const MAX_REGISTERING = 2;
const REPORT_MS = 10_000;
// How long nothing new may come in before asking whether the walk is over, and between asking.
const ASK_AFTER_MS = 2_000;

const sleep = (ms: number): Promise<void> => new Promise((resolve) => setTimeout(resolve, ms));

export interface JoinWorkers {
  deskewA: Pick<DeskewWorker, 'deskew' | 'sendImu' | 'close'>;
  deskewB: Pick<DeskewWorker, 'deskew' | 'sendImu' | 'close'>;
  odometry: Pick<OdomWorker, 'registerSpin' | 'sendImu' | 'close'>;
}

export interface LiveMap {
  send(cloud: PlacedCloud, onStored?: () => void): boolean;
  readonly leftOut: number;
}

// The rest of this walk cannot be joined live. Its recording is not affected.
export class CannotJoin extends Error {}

export interface LiveJoinOptions {
  name: string; // for the log
  journalA: string;
  journalB: string; // may not exist yet, or ever
  map: LiveMap;
  calibration?: HeadCalibration;
  extrinsic?: DualHeadExtrinsics; // instead of the calibration's own
  keepOneIn?: number; // of the points, for the map
  startWorkers?: (capture: HeadCapture) => Promise<JoinWorkers>;
  // Asked now and then while nothing new comes in: is the walk over?
  isOver: (silentMs: number) => Promise<boolean>;
  onPose?: (pose: Pose, pair: SpinPair) => void;
}

export interface LiveJoinCounts {
  joined: number;
  aAlone: number;
  leftOut: number; // pairs that were not registered, to catch up
  notDeskewed: number;
}

// One walk, from its first packets until it is over.
export class LiveJoin {
  readonly counts: LiveJoinCounts = { joined: 0, aAlone: 0, leftOut: 0, notDeskewed: 0 };
  private readonly clocks = new LidarClocks();
  private readonly pairer = new LivePairer();
  private readonly imuFramer = new ImuRecordFramer();
  private readonly tailA: JournalTail;
  private tailB: JournalTail | null = null;
  private readonly assemblerA: SpinAssembler;
  private assemblerB: SpinAssembler | null = null;
  private readonly capture: HeadCapture;
  private workers: JoinWorkers | null = null;
  private newestGyroUs: number | null = null; // on the IMU's clock
  private gyroHeardMs = -Infinity;
  private registering = 0;
  private published: Promise<void> = Promise.resolve();
  private clouds = 0;
  private mapLagMs: number | null = null;
  private inputEnded = false;
  private finishing = false;
  private readonly catchUp = new CatchUp();
  // Since the last report, for the time a pair takes in each step.
  private spent = { pairs: 0, gyroMs: 0, joinMs: 0, registerMs: 0 };
  private registeredMs = 0;

  // Throws when A's recording is not there yet, or has no gyro.
  constructor(private readonly options: LiveJoinOptions) {
    this.tailA = openTail(options.journalA);
    this.assemblerA = assemblerFor(this.tailA, this.options.calibration);
    this.capture = headCapture(this.tailA.header.create_raw_capture);
    if (this.capture.imu?.offsetUs === undefined || !this.tailA.header.tagged) {
      this.tailA.close();
      throw new CannotJoin('sensor A was recorded without the IMU');
    }
  }

  // Resolves once the walk is over and everything of it is in the map.
  async run(): Promise<LiveJoinCounts> {
    this.workers = await (this.options.startWorkers ?? startPythonWorkers)(this.capture);
    const { workers } = this;
    const joiner = new HeadJoiner({
      extrinsic: this.options.extrinsic ?? (this.options.calibration ?? DEFAULT_CALIBRATION).extrinsic,
      aFromImuXyzw: this.capture.aFromImuXyzw,
      deskewA: workers.deskewA,
      deskewB: workers.deskewB,
    });
    const report = setInterval(() => console.log(this.report()), REPORT_MS);
    try {
      await Promise.all([this.follow(), this.register(joiner, workers)]);
      await this.published;
    } finally {
      this.finishing = true; // stops the other one when one of them failed
      clearInterval(report);
      console.log(`${this.report()}; done`);
      workers.deskewA.close();
      workers.deskewB.close();
      workers.odometry.close();
      this.tailA.close();
      this.tailB?.close();
    }
    return this.counts;
  }

  // Stop following; what was read so far still goes into the map.
  finish(): void {
    this.finishing = true;
  }

  private report(): string {
    const { joined, aAlone, leftOut, notDeskewed } = this.counts;
    const lag = this.mapLagMs === null ? '' : `, map ${(this.mapLagMs / 1000).toFixed(1)} s behind`;
    const { pairs, gyroMs, joinMs, registerMs } = this.spent;
    const each = (ms: number): string => (ms / Math.max(1, pairs)).toFixed(0);
    this.spent = { pairs: 0, gyroMs: 0, joinMs: 0, registerMs: 0 };
    return (
      `${this.options.name}: ${joined} spins from both lidars, ${aAlone} from A alone, ` +
      `${leftOut} left out to catch up, ${notDeskewed} without gyro correction, ` +
      `${this.options.map.leftOut} not in the map${lag}; ms per spin: ` +
      `${each(gyroMs)} gyro wait, ${each(joinMs)} correct and join, ${each(registerMs)} register`
    );
  }

  // ---------------------------------------------------------------- reading

  private async follow(): Promise<void> {
    let heardMs = Date.now();
    let askedMs = heardMs;
    try {
      while (!this.finishing) {
        const full = this.pairer.waiting >= MAX_SPINS_IN_MEMORY;
        const nowMs = Date.now();
        if (full || this.readBoth()) heardMs = nowMs;
        if (nowMs - heardMs > ASK_AFTER_MS && nowMs - askedMs > ASK_AFTER_MS) {
          askedMs = nowMs;
          if (await this.options.isOver(nowMs - heardMs)) break;
        }
        const behind = !full && (this.tailA.unreadBytes > READ_BYTES || (this.tailB?.unreadBytes ?? 0) > READ_BYTES);
        await sleep(behind ? 0 : READ_EVERY_MS);
      }
    } finally {
      this.inputEnded = true;
    }
  }

  // True when there was anything new.
  private readBoth(): boolean {
    this.openB();
    const framesA = this.tailA.read(READ_BYTES);
    const framesB = this.tailB?.read(READ_BYTES) ?? [];
    for (const frame of framesA) this.addA(frame);
    for (const frame of framesB) this.addB(frame);
    return framesA.length + framesB.length > 0;
  }

  // B's server may create its recording a little later than A's.
  private openB(): void {
    if (this.tailB || !fs.existsSync(this.options.journalB)) return;
    try {
      this.tailB = openTail(this.options.journalB);
      this.assemblerB = assemblerFor(this.tailB, this.options.calibration);
    } catch {
      // Its header is not written yet.
    }
  }

  private addA({ payload, wallUs }: JournalFrame): void {
    const data = payload.subarray(1);
    if (payload[0] === RAW_FRAME_KIND_IMU) {
      for (const records of this.imuFramer.push(data)) this.addImu(records);
      return;
    }
    if (payload[0] !== RAW_FRAME_KIND_PACKET || data.byteLength !== VLP16_PACKET_BYTES) return;
    if (this.clocks.add('a', wallUs, data.readUInt32LE(1200)) === 'restarted') {
      // The gyro's offset to this lidar was measured before the walk and is void now.
      throw new CannotJoin('lidar A restarted');
    }
    for (const spin of spinsOf(this.assemblerA, data)) this.pairer.addA({ spin, arrivalUs: wallUs });
  }

  private addB({ payload, wallUs }: JournalFrame): void {
    const tagged = this.tailB!.header.tagged;
    if (tagged && payload[0] !== RAW_FRAME_KIND_PACKET) return;
    const packet = tagged ? payload.subarray(1) : payload;
    if (packet.byteLength !== VLP16_PACKET_BYTES) return;
    if (this.clocks.add('b', wallUs, packet.readUInt32LE(1200)) === 'restarted') {
      console.log(`${this.options.name}: lidar B restarted; matching its clock again`);
      this.pairer.forgetB();
      this.assemblerB = assemblerFor(this.tailB!, this.options.calibration);
    }
    this.pairer.heardB(Date.now());
    for (const spin of spinsOf(this.assemblerB!, packet)) this.pairer.addB({ spin, arrivalUs: wallUs });
  }

  private addImu(records: Buffer): void {
    const { deskewA, deskewB, odometry } = this.workers!;
    deskewA.sendImu(records);
    deskewB.sendImu(records);
    odometry.sendImu(records);
    for (let at = records.byteLength - IMU_RECORD_BYTES; at >= 0; at -= IMU_RECORD_BYTES) {
      const record = decodeImuRecord(records, at);
      if (record.kind !== IMU_KIND_GYRO) continue;
      this.newestGyroUs = record.tsUs;
      this.gyroHeardMs = Date.now();
      return;
    }
  }

  // ---------------------------------------------------------------- joining

  // Corrects one pair while the odometry worker registers the one before.
  private async register(joiner: HeadJoiner, workers: JoinWorkers): Promise<void> {
    const offsetAUs = this.capture.imu!.offsetUs!;
    for (;;) {
      const differenceUs = this.clocks.differenceUs();
      const pair = this.pairer.next(differenceUs, Date.now(), this.inputEnded);
      if (!pair) {
        if (this.inputEnded) return;
        await sleep(READ_EVERY_MS / 2);
        continue;
      }
      if (!this.catchUp.takes(this.pairer.ready(differenceUs, Date.now()))) {
        this.counts.leftOut += 1;
        continue;
      }
      const fromMs = performance.now();
      await this.gyroFor(pair, offsetAUs);
      const correctedFromMs = performance.now();
      const cloud = await joiner.join(pair, offsetAUs);
      this.spent.pairs += 1;
      this.spent.gyroMs += correctedFromMs - fromMs;
      this.spent.joinMs += performance.now() - correctedFromMs;
      if (pair.b) this.counts.joined += 1;
      else this.counts.aAlone += 1;
      if (!cloud.deskewedA || (pair.b && !cloud.deskewedB)) this.counts.notDeskewed += 1;

      while (this.registering >= MAX_REGISTERING) await this.oneRegistered();
      this.registering += 1;
      const givenMs = performance.now();
      const result = workers.odometry.registerSpin(cloud.points, cloud.timestamps, {
        t0Us: cloud.t0Us,
        durationUs: cloud.durationUs,
      });
      this.published = Promise.all([result, this.published]).then(([registered]) => {
        this.registering -= 1;
        const nowMs = performance.now();
        this.spent.registerMs += nowMs - Math.max(givenMs, this.registeredMs);
        this.registeredMs = nowMs;
        this.registeredOne?.();
        const pose: Pose = { translation_m: registered.translationM, rotation_xyzw: registered.rotationXyzw };
        this.options.onPose?.(pose, pair);
        this.publish(pose, registered.deskewed, pair.a.arrivalUs);
      });
      // Reported where it is waited for: here, or at the end of the walk.
      this.published.catch(() => this.registeredOne?.());
    }
  }

  private registeredOne: (() => void) | null = null;

  private async oneRegistered(): Promise<void> {
    await Promise.race([this.published, new Promise<void>((resolve) => (this.registeredOne = resolve))]);
  }

  // Waits until the gyro is known up to the end of the pair, unless it has gone silent.
  private async gyroFor({ a, b, lagUs }: SpinPair, offsetAUs: number): Promise<void> {
    const endUs = a.spin.timestampUs + Math.max(a.spin.durationUs, b ? lagUs + b.spin.durationUs : 0);
    const deadlineMs = Date.now() + GYRO_WAIT_MS;
    while (!this.gyroReaches(endUs + offsetAUs) && !this.inputEnded) {
      const nowMs = Date.now();
      if (nowMs > deadlineMs || nowMs - this.gyroHeardMs > GYRO_SILENT_MS) return;
      await sleep(READ_EVERY_MS / 2);
    }
  }

  // The IMU's clock is a 32-bit count of µs, so "later" is within the half of it ahead.
  private gyroReaches(imuUs: number): boolean {
    if (this.newestGyroUs === null) return false;
    const range = 2 ** 32;
    const aheadUs = (((this.newestGyroUs - imuUs) % range) + range) % range;
    return aheadUs < range / 2;
  }

  private publish(pose: Pose, points: Float32Array, arrivalUs: number): void {
    const thinned = keepOneIn(points, this.options.keepOneIn ?? DEFAULT_KEEP_ONE_IN, this.clouds);
    this.clouds += 1;
    this.options.map.send({ points: thinned, pose }, () => {
      this.mapLagMs = Date.now() - arrivalUs / 1000;
    });
  }
}

// The live view does not need every point, and each one costs the server time. Odd,
// because a firing is 16 lasers: an even step would keep the same few lasers each time.
const DEFAULT_KEEP_ONE_IN = 5;

// Every nth point, starting one further each time, so that over n spins all lasers and
// directions get their turn.
export function keepOneIn(points: Float32Array, n: number, turn: number): Float32Array {
  if (n <= 1) return points;
  const total = points.length / 3;
  const first = turn % n;
  const kept = new Float32Array(Math.max(0, Math.ceil((total - first) / n)) * 3);
  for (let from = first, to = 0; from < total; from += n, to += 1) {
    kept[to * 3] = points[from * 3];
    kept[to * 3 + 1] = points[from * 3 + 1];
    kept[to * 3 + 2] = points[from * 3 + 2];
  }
  return kept;
}

// Picking up a walk that has been going for longer than this (some 5 s of it) starts at now:
// going through all of it again would keep the map behind for minutes.
const FROM_START_BYTES = 5_000_000;

function openTail(filePath: string): JournalTail {
  return new JournalTail(filePath, { fromEnd: fs.statSync(filePath).size > FROM_START_BYTES });
}

function assemblerFor(tail: JournalTail, calibration = DEFAULT_CALIBRATION): SpinAssembler {
  const { calibration: recorded, odometry } = tail.header.create_raw_capture as {
    calibration: { lasers: LaserCalibration[] };
    odometry?: { minimum_points?: number };
  };
  return new SpinAssembler(lasersFor(recorded.lasers, calibration), odometry?.minimum_points ?? RAW_CAPTURE_DEFAULTS.minimumPoints);
}

function spinsOf(assembler: SpinAssembler, packet: Buffer): ReturnType<SpinAssembler['addPacket']> {
  try {
    return assembler.addPacket(packet);
  } catch {
    return []; // malformed packet: same tolerance as the raw inlet
  }
}

async function startPythonWorkers(capture: HeadCapture): Promise<JoinWorkers> {
  const python = process.env.ODOM_WORKER_PYTHON ?? 'clients/kiss-icp/.venv/bin/python';
  const cwd = path.resolve('clients/kiss-icp');
  const deskewA = new DeskewWorker({ cwd, python, ...capture.imu });
  const deskewB = new DeskewWorker({ cwd, python, ...capture.imu });
  const odometry = new OdomWorker([python, '-m', 'pcv_kiss_icp.odom_worker'], { cwd, ...joinedOdometryOptions(capture) });
  await Promise.all([deskewA.ready(), deskewB.ready(), odometry.ready()]);
  return { deskewA, deskewB, odometry };
}

// ------------------------------------------------------------------ the service

// A recording that was written to this recently is still being made.
const GROWING_MS = 5_000;
// Without a word from the rig for this long, the walk counts as over. Longer than any outage
// a walk has come back from.
const GIVE_UP_MS = 10 * 60_000;

// The newest walk whose recording from sensor A is growing.
export function growingWalk(logDir: string, nowMs: number, done: ReadonlySet<string>): string | null {
  if (!fs.existsSync(logDir)) return null;
  const walks = fs
    .readdirSync(logDir)
    .filter((file) => file.endsWith('-a.raw'))
    .map((file) => file.slice(0, -'-a.raw'.length))
    .filter((walk) => !done.has(walk))
    .sort();
  for (const walk of walks.reverse()) {
    const stat = fs.statSync(path.join(logDir, `${walk}-a.raw`), { throwIfNoEntry: false });
    if (stat && nowMs - stat.mtimeMs < GROWING_MS) return walk;
  }
  return null;
}

// Free name for the walk's live map. "-joined-live" and not "-joined", which is the full map
// that join-walk makes afterwards.
export function liveMapName(walk: string, taken: ReadonlySet<string>): string {
  let name = `${walk}-joined-live`;
  for (let n = 2; taken.has(name); n += 1) name = `${walk}-joined-live-${n}`;
  return name;
}

interface ServiceOptions {
  dataA: string;
  dataB: string;
  server: string;
  keepOneIn?: number;
  calibration?: HeadCalibration;
  extrinsic?: DualHeadExtrinsics;
}

function parseArgs(argv: string[]): ServiceOptions {
  const known = ['--data-a', '--data-b', '--server', '--keep-one-in', '--calibration', '--extrinsic-json'];
  const values = new Map<string, string>();
  for (let i = 0; i < argv.length; i += 2) {
    if (!known.includes(argv[i]) || argv[i + 1] === undefined) {
      throw new Error(`usage: live-join ${known.map((name) => `[${name} <value>]`).join(' ')}`);
    }
    values.set(argv[i], argv[i + 1]);
  }
  const live = path.join(os.homedir(), 'pcv-live');
  const keep = values.get('--keep-one-in');
  if (keep !== undefined && !(Number.isInteger(Number(keep)) && Number(keep) >= 1)) {
    throw new Error('--keep-one-in takes a whole number from 1');
  }
  const extrinsic = values.get('--extrinsic-json');
  return {
    dataA: values.get('--data-a') ?? path.join(live, '8080'),
    dataB: values.get('--data-b') ?? path.join(live, '8081'),
    server: (values.get('--server') ?? 'http://localhost:8080').replace(/\/$/, ''),
    ...(keep !== undefined ? { keepOneIn: Number(keep) } : {}),
    ...(values.has('--calibration') ? { calibration: calibrationNamed(values.get('--calibration')) } : {}),
    ...(extrinsic !== undefined ? { extrinsic: loadExtrinsics(extrinsic) } : {}),
  };
}

async function sessionsOf(server: string): Promise<{ sessionId: string; closed: boolean }[]> {
  const response = await fetch(`${server}/sessions`, { signal: AbortSignal.timeout(10_000) });
  if (!response.ok) throw new Error(`${server} answered ${response.status}`);
  return (await response.json()) as { sessionId: string; closed: boolean }[];
}

async function main(): Promise<void> {
  const options = parseArgs(process.argv.slice(2));
  const logA = path.join(options.dataA, 'log');
  const done = new Set<string>();
  let current: LiveJoin | null = null;
  let stopping = false;
  for (const signal of ['SIGTERM', 'SIGINT'] as const) {
    process.on(signal, () => {
      stopping = true;
      current?.finish();
    });
  }
  console.log(`live join: waiting for a walk in ${logA}`);
  while (!stopping) {
    const walk = growingWalk(logA, Date.now(), done);
    if (!walk) {
      await sleep(1_000);
      continue;
    }
    const name = liveMapName(walk, new Set((await sessionsOf(options.server)).map((s) => s.sessionId)));
    if (stopping) break;
    const map = new MapPublisher(`${options.server.replace(/^http/, 'ws')}/ws/ingest`, name);
    const newerWalk = setInterval(() => {
      const newest = growingWalk(logA, Date.now(), done);
      if (newest && newest > walk) current?.finish();
    }, 1_000);
    try {
      current = new LiveJoin({
        name,
        journalA: path.join(logA, `${walk}-a.raw`),
        journalB: path.join(options.dataB, 'log', `${walk}-b.raw`),
        map,
        keepOneIn: options.keepOneIn,
        calibration: options.calibration,
        extrinsic: options.extrinsic,
        isOver: async (silentMs) => {
          if (silentMs > GIVE_UP_MS) return true;
          try {
            return (await sessionsOf(options.server)).some((s) => s.sessionId === `${walk}-a` && s.closed);
          } catch {
            return false; // the server is being restarted; the recording may go on
          }
        },
      });
      console.log(`${name}: following ${walk}, calibration ${(options.calibration ?? DEFAULT_CALIBRATION).name}`);
      await current.run();
      done.add(walk);
    } catch (error) {
      if (!(error instanceof CannotJoin)) throw error;
      console.error(`${name}: no live joined map from here on: ${error.message}. The recording goes on.`);
      done.add(walk);
    } finally {
      clearInterval(newerWalk);
      current = null;
      await map.close();
    }
  }
}

if (process.argv[1] && /^live-join\.(ts|js)$/.test(path.basename(process.argv[1]))) {
  // Every failure ends the process; its service starts it again, and it picks the walk up
  // from where that is by then.
  main().then(
    () => process.exit(0),
    (error: Error) => {
      console.error(error.message);
      process.exit(1);
    },
  );
}
