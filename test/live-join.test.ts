import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import fs from 'node:fs';
import http from 'node:http';
import type { AddressInfo } from 'node:net';
import os from 'node:os';
import path from 'node:path';
import test, { type TestContext } from 'node:test';

import { batchHeadersFromLogBuffer, connect, messagesOf, reservePort, startServer, stopServer } from './helpers.js';
import { replayRawCapture } from '../scripts/replay-raw-capture.js';
import { collectSpins } from '../scripts/replay-merged-dual.js';
import { headCapture, type SpinPair } from '../src/dual-head-join.js';
import { IMU_KIND_GYRO, encodeImuRecord } from '../src/imu-log.js';
import {
  CannotJoin,
  LiveJoin,
  growingWalk,
  keepOneIn,
  liveMapName,
  type JoinWorkers,
  type LiveJoinCounts,
} from '../src/live-join.js';
import { MapPublisher, type PlacedCloud } from '../src/map-publisher.js';
import { IMU_RECORD_BYTES, type Pose } from '../src/protocol.js';
import { RawJournalWriter, readRawJournal } from '../src/raw-journal.js';
import { recordingFile } from '../src/recordings.js';
import { skipWithout } from './recordings.js';

const PACKETS_PER_SPIN = 30;
const PACKET_US = 100_000 / PACKETS_PER_SPIN;
const A_CLOCK_US = 2_500_000_000;
const B_CLOCK_US = 1_700_000_000;
const IMU_CLOCK_US = 40_000_000;
const WALL_US = 1_765_000_000_000_000;
const calibration = { lasers: Array.from({ length: 16 }, (_, laserId) => ({ laserId, verticalDegrees: laserId - 8 })) };

function tempDir(t: TestContext): string {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-live-join-'));
  t.after(() => fs.rmSync(dir, { recursive: true, force: true }));
  return dir;
}

function packet(index: number, clockUs: number): Buffer {
  const data = Buffer.alloc(1206);
  for (let block = 0; block < 12; block += 1) {
    data.writeUInt16LE(0xeeff, block * 100);
    data.writeUInt16LE((((index * 12 + block) % 360) * 100), block * 100 + 2);
    for (let channel = 0; channel < 32; channel += 1) data.writeUInt16LE(1_000, block * 100 + 4 + channel * 3);
  }
  data.writeUInt32LE(Math.floor(clockUs) % 3_600_000_000, 1200);
  return data;
}

interface Recording {
  seconds: number;
  from?: number; // first packet, s into the walk
  clock?: (t: number) => number; // the lidar's own clock at t µs
}

function writeA(file: string, { seconds, clock = (t) => A_CLOCK_US + t }: Recording, imu = true): void {
  const odometry = { minimum_points: 100, ...(imu ? { imu_deskew: { offset_us: IMU_CLOCK_US - A_CLOCK_US } } : {}) };
  const journal = new RawJournalWriter(file, { create_raw_capture: { calibration, odometry }, tagged: imu });
  const gyro = Buffer.alloc(1 + IMU_RECORD_BYTES);
  gyro[0] = 2;
  for (let i = 0; i * PACKET_US < seconds * 1e6; i += 1) {
    const t = i * PACKET_US;
    const data = packet(i, clock(t));
    journal.writeFrame(imu ? Buffer.concat([Buffer.from([1]), data]) : data, WALL_US + Math.floor(t) + 4_000);
    if (!imu) continue;
    encodeImuRecord({ kind: IMU_KIND_GYRO, flags: 0, seq: i & 0xffff, tsUs: IMU_CLOCK_US + Math.floor(t), x: 0, y: 0, z: 0 }, gyro, 1);
    journal.writeFrame(gyro, WALL_US + Math.floor(t) + 4_000);
  }
  journal.close();
}

function writeB(file: string, { seconds, from = 0, clock = (t) => B_CLOCK_US + t }: Recording): void {
  const journal = new RawJournalWriter(file, { create_raw_capture: { calibration, odometry: { minimum_points: 100 } }, tagged: false });
  for (let i = Math.ceil((from * 1e6) / PACKET_US); i * PACKET_US < seconds * 1e6; i += 1) {
    const t = i * PACKET_US;
    // B's spins begin 20 ms after A's
    journal.writeFrame(packet(i + PACKETS_PER_SPIN - 6, clock(t)), WALL_US + Math.floor(t) + 4_000);
  }
  journal.close();
}

// Answers without correcting or registering anything: pose x is the number of the cloud.
function stubWorkers(options: { registerMs?: number; dieAt?: number } = {}) {
  const offsets: { a: number[]; b: number[] } = { a: [], b: [] };
  const closed: string[] = [];
  const deskewer = (lidar: 'a' | 'b'): JoinWorkers['deskewA'] => ({
    sendImu: () => {},
    deskew: async (points, _timestamps, timing) => {
      offsets[lidar].push(timing.offsetUs!);
      return { points: Float32Array.from(points), applied: true };
    },
    close: () => void closed.push(lidar),
  });
  let registered = 0;
  let tail: Promise<unknown> = Promise.resolve();
  const workers: JoinWorkers = {
    deskewA: deskewer('a'),
    deskewB: deskewer('b'),
    odometry: {
      sendImu: () => {},
      registerSpin: (points) => {
        const x = registered++;
        const answer = tail.then(async () => {
          await new Promise((resolve) => setTimeout(resolve, options.registerMs ?? 0));
          if (x === options.dieAt) throw new Error('odometry worker exited with code 3');
          return {
            translationM: [x, 0, 0] as [number, number, number],
            rotationXyzw: [0, 0, 0, 1] as [number, number, number, number],
            deskewed: Float32Array.from(points),
            imuDeskew: true,
            imuGravity: false,
            gated: false,
          };
        });
        tail = answer.catch(() => {});
        return answer;
      },
      close: () => void closed.push('odometry'),
    },
  };
  return { workers, offsets, closed };
}

async function joinWalk(
  t: TestContext,
  write: (journalA: string, journalB: string) => void,
  options: Parameters<typeof stubWorkers>[0] = {},
): Promise<{ counts: LiveJoinCounts; map: PlacedCloud[]; pairs: SpinPair[]; spinsOfA: number } & Omit<ReturnType<typeof stubWorkers>, 'workers'>> {
  const dir = tempDir(t);
  const [journalA, journalB] = [path.join(dir, 'walk-a.raw'), path.join(dir, 'walk-b.raw')];
  write(journalA, journalB);
  const { workers, ...seen } = stubWorkers(options);
  const map: PlacedCloud[] = [];
  const pairs: SpinPair[] = [];
  const join = new LiveJoin({
    name: 'walk-joined-live',
    journalA,
    journalB,
    keepOneIn: 1,
    map: {
      leftOut: 0,
      send: (cloud, onStored) => {
        map.push(cloud);
        onStored?.();
        return true;
      },
    },
    startWorkers: async () => workers,
    isOver: async () => true,
    onPose: (_pose: Pose, pair) => pairs.push(pair),
  });
  // The spins that the join after a walk finds in the same recording.
  const spinsOfA = collectSpins(readRawJournal(journalA), 'a', 0, Infinity, 0).spins.length;
  return { counts: await join.run(), map, pairs, spinsOfA, ...seen };
}

const xs = (map: PlacedCloud[]): number[] => map.map((c) => c.pose.translation_m[0]);
const inOrder = (n: number): number[] => Array.from({ length: n }, (_, i) => i);

// Each waits 2 s for the end of the walk, so side by side.
test('the live join', { concurrency: true }, async (t) => {
  await Promise.all([
    t.test('joins both lidars once their clocks are matched, and puts every spin in the map in order', async (t) => {
      const { counts, map, pairs, offsets, spinsOfA } = await joinWalk(t, (a, b) => {
        writeA(a, { seconds: 4 });
        writeB(b, { seconds: 4 });
      });
      // The whole recording is there at once, so nothing is known for the first 256 KB only.
      assert.ok(counts.joined >= 8, JSON.stringify(counts));
      assert.equal(counts.leftOut + counts.joined + counts.aAlone, spinsOfA);
      assert.deepEqual(xs(map), inOrder(map.length));
      for (const { b, lagUs } of pairs) if (b) assert.ok(Math.abs(lagUs - 20_000) < 1_500, `${lagUs}`);
      assert.ok(offsets.a.every((us) => us === IMU_CLOCK_US - A_CLOCK_US));
      const matched = offsets.b.at(-1)!;
      assert.ok(Math.abs(matched - (IMU_CLOCK_US - B_CLOCK_US)) < 1_500, `${matched}`);
      const both = pairs.findIndex((p) => p.b);
      assert.equal(map[both].points.length, (pairs[both].a.spin.points.length + pairs[both].b!.spin.points.length));
    }),
    t.test('goes on with A alone when B never records', async (t) => {
      const { counts, map, spinsOfA } = await joinWalk(t, (a) => writeA(a, { seconds: 1 }));
      assert.ok(spinsOfA >= 8);
      assert.deepEqual(counts, { joined: 0, aAlone: spinsOfA, leftOut: 0, notDeskewed: 0 });
      assert.equal(map.length, spinsOfA);
    }),
    t.test('matches B again after B restarted', async (t) => {
      const { pairs, offsets } = await joinWalk(t, (a, b) => {
        writeA(a, { seconds: 11 });
        writeB(b, { seconds: 11, clock: (us) => (us < 5e6 ? B_CLOCK_US + us : us - 5e6) });
      });
      const last = pairs.filter((p) => p.b).at(-1)!;
      assert.ok(last.b!.spin.timestampUs < 6e6, 'the last pair is from before the restart');
      assert.ok(Math.abs(last.lagUs - 20_000) < 1_500, `${last.lagUs}`);
      // The clocks are now more than half an hour apart. The gyro has to be read at the right hour.
      const offset = offsets.b.at(-1)!;
      assert.ok(Math.abs(offset - (IMU_CLOCK_US + 5e6)) < 1_500, `${offset}`);
    }),
    t.test('ends the map, not the recording, when A restarted', async (t) => {
      await assert.rejects(
        joinWalk(t, (a) => writeA(a, { seconds: 4, clock: (us) => (us < 2e6 ? A_CLOCK_US + us : us - 2e6) })),
        (error) => error instanceof CannotJoin && /lidar A restarted/.test(error.message),
      );
    }),
    t.test('refuses a walk recorded without the IMU', async (t) => {
      await assert.rejects(joinWalk(t, (a) => writeA(a, { seconds: 1 }, false)), CannotJoin);
    }),
    t.test('fails when the odometry worker dies, and closes the others', async (t) => {
      const dir = tempDir(t);
      writeA(path.join(dir, 'a.raw'), { seconds: 3 });
      const { workers, closed } = stubWorkers({ dieAt: 5 });
      const sent: number[] = [];
      const join = new LiveJoin({
        name: 'x',
        journalA: path.join(dir, 'a.raw'),
        journalB: path.join(dir, 'b.raw'),
        map: { leftOut: 0, send: (c) => sent.push(c.pose.translation_m[0]) > 0 },
        startWorkers: async () => workers,
        isOver: async () => false, // the walk goes on
      });
      await assert.rejects(join.run(), /odometry worker exited/);
      assert.deepEqual(sent, inOrder(5));
      assert.deepEqual(closed.sort(), ['a', 'b', 'odometry']);
    }),
    t.test('leaves pairs out when it cannot keep up, and still comes to the end', async (t) => {
      const { counts, map, pairs, spinsOfA } = await joinWalk(
        t,
        (a, b) => {
          writeA(a, { seconds: 9 });
          writeB(b, { seconds: 9 });
        },
        { registerMs: 40 },
      );
      assert.ok(counts.leftOut > 20, JSON.stringify(counts));
      assert.equal(counts.leftOut + counts.joined + counts.aAlone, spinsOfA);
      assert.deepEqual(xs(map), inOrder(map.length));
      // The odometry expects the rig to move on as far as it did last time.
      const starts = pairs.map((p) => p.a.spin.timestampUs);
      const steps = starts.slice(1).map((us, i) => Math.round((us - starts[i]) / 100_000));
      assert.ok(steps.includes(3), steps.join());
      assert.ok(steps.every((step, i) => i === 0 || Math.abs(step - steps[i - 1]) <= 1), steps.join());
    }),
  ]);
});

test('thinning gives every point its turn', () => {
  const points = Float32Array.from({ length: 30 }, (_, i) => i);
  assert.equal(keepOneIn(points, 1, 5), points);
  assert.deepEqual([...keepOneIn(points, 3, 0)], [0, 1, 2, 9, 10, 11, 18, 19, 20, 27, 28, 29]);
  const seen = [0, 1, 2].flatMap((turn) => [...keepOneIn(points, 3, turn)]).sort((a, b) => a - b);
  assert.deepEqual(seen, [...points]);
  assert.equal(keepOneIn(new Float32Array(3), 3, 2).length, 0);
});

test('a recording that does not say the gyro offset still says how the gyro is read', () => {
  const { imu } = headCapture({ odometry: { imu_deskew: { yaw_axis: 'x', sign: -1, bias_tau_ms: 900 } } });
  assert.deepEqual(imu, { yawAxis: 'x', sign: -1, biasTauMs: 900 });
  assert.equal(headCapture({}).imu, null);
});

test('finds the newest walk that is being recorded, and a free name for its map', (t) => {
  const dir = tempDir(t);
  const now = Date.now();
  const file = (name: string, ageMs: number): void => {
    fs.writeFileSync(path.join(dir, name), '');
    fs.utimesSync(path.join(dir, name), (now - ageMs) / 1000, (now - ageMs) / 1000);
  };
  assert.equal(growingWalk(path.join(dir, 'none'), now, new Set()), null);
  file('walk-2026-12-20-100000-a.raw', 0);
  file('walk-2026-12-21-100000-a.raw', 1_000);
  file('walk-2026-12-22-100000-a.raw', 60_000);
  file('walk-2026-12-23-100000-b.raw', 0);
  file('walk-2026-12-23-100000-a.imu', 0);
  assert.equal(growingWalk(dir, now, new Set()), 'walk-2026-12-21-100000');
  assert.equal(growingWalk(dir, now, new Set(['walk-2026-12-21-100000'])), 'walk-2026-12-20-100000');
  assert.equal(liveMapName('walk-1', new Set()), 'walk-1-joined-live');
  assert.equal(liveMapName('walk-1', new Set(['walk-1-joined-live', 'walk-1-joined-live-2'])), 'walk-1-joined-live-3');
});

// -------------------------------------------------------------- against real servers

interface Session {
  sessionId: string;
  closed: boolean;
  pointBatches: number;
  totalPoints: number;
  lastSeenAt: string;
}
async function sessionOn(port: number, id: string): Promise<Session | undefined> {
  return ((await (await fetch(`http://127.0.0.1:${port}/sessions`)).json()) as Session[]).find((s) => s.sessionId === id);
}
async function until(what: string, done: () => boolean | Promise<boolean>, timeoutMs = 15_000): Promise<void> {
  const deadline = Date.now() + timeoutMs;
  while (!(await done())) {
    assert.ok(Date.now() < deadline, `timed out waiting until ${what}`);
    await new Promise((resolve) => setTimeout(resolve, 20));
  }
}
const cloud = (x: number): PlacedCloud => ({
  points: Float32Array.from([1, 0, 0, 0, 1, 0, 0, 0, 1]),
  pose: { translation_m: [x, 0, 0], rotation_xyzw: [0, 0, 0, 1] },
});

test('the map goes on in the same session after its server was away', async (t) => {
  const dataDir = tempDir(t);
  const port = await reservePort();
  const quiet = t.mock.method(console, 'error', () => {});
  const map = new MapPublisher(`ws://127.0.0.1:${port}/ws/ingest`, 'walk-joined-live');
  assert.equal(map.send(cloud(0)), false); // the server is not up yet
  let server = await startServer(port, dataDir);
  t.after(() => stopServer(server));
  await until('connected', () => map.send(cloud(1)));
  await until('stored', () => map.stored === 1);

  server.kill('SIGKILL');
  await until('noticed', () => !map.send(cloud(2)));
  const leftOut = map.leftOut;
  assert.ok(leftOut >= 2);
  server = await startServer(port, dataDir);
  await until('connected again', () => map.send(cloud(3)));
  await until('stored', () => map.stored >= 2);
  await map.close();
  assert.ok(quiet.mock.callCount() > 0); // it said that the server was away

  const session = (await sessionOn(port, 'walk-joined-live'))!;
  assert.equal(session.closed, true);
  assert.equal(session.pointBatches, map.stored);
  const log = fs.readFileSync(path.join(dataDir, 'log', 'walk-joined-live.log'));
  const at = batchHeadersFromLogBuffer(log).map((h) => (h.pose as Pose).translation_m[0]);
  assert.deepEqual([at[0], at.at(-1)], [1, 3]);
});

test('no walk, no empty map; and closing does not wait for a server that is gone', async (t) => {
  t.mock.method(console, 'error', () => {});
  const port = await reservePort();
  await new MapPublisher(`ws://127.0.0.1:${port}/ws/ingest`, 'unused').close();
  const map = new MapPublisher(`ws://127.0.0.1:${port}/ws/ingest`, 'nowhere');
  map.send(cloud(0));
  const from = Date.now();
  await map.close();
  assert.ok(Date.now() - from < 5_000);
});

test('a server that only records keeps every frame, makes no map and shows the capture as live', async (t) => {
  const dataDir = tempDir(t);
  const port = await reservePort();
  await assert.rejects(startServer(port, dataDir, { RAW_ODOMETRY: 'no' }), /RAW_ODOMETRY must be/);
  // A worker that cannot start would fail the capture, so this also shows that none is started.
  const server = await startServer(port, dataDir, { RAW_ODOMETRY: 'off', ODOM_WORKER_PYTHON: '/nonexistent' });
  t.after(() => stopServer(server));
  const ws = await connect(`ws://127.0.0.1:${port}/ws/ingest`, 'record-only');
  const messages = messagesOf(ws);
  const session = { protocol_version: 1, session_id: 'walk-a', publisher_id: 'rig' };
  const startedAt = new Date(Date.now() - 60_000).toISOString();
  ws.send(
    JSON.stringify({
      type: 'create_session',
      ...session,
      started_at: startedAt,
      frame_id: 'lidar',
      units: 'meters',
      raw_capture: { sensor: 'vlp16', packet_format: 'velodyne_vlp16_raw', calibration, odometry: { minimum_points: 100 } },
    }),
  );
  const ack = await messages.nextJson();
  assert.equal(ack.type, 'session_ack', JSON.stringify(ack));
  const created = (await sessionOn(port, 'walk-a'))!.lastSeenAt;
  const sent = Array.from({ length: 90 }, (_, i) => packet(i, A_CLOCK_US + i * PACKET_US));
  await new Promise((resolve) => setTimeout(resolve, 20));
  for (const data of sent) ws.send(data);
  ws.send(JSON.stringify({ type: 'close_session', session_id: 'walk-a', publisher_id: 'rig', sequence: 1 }));
  await until('closed', async () => (await sessionOn(port, 'walk-a'))!.closed);
  const after = (await sessionOn(port, 'walk-a'))!;
  assert.equal(after.pointBatches, 0);
  assert.ok(Date.parse(after.lastSeenAt) > Date.parse(created));
  const recorded = readRawJournal(path.join(dataDir, 'log', 'walk-a.raw')).frames.map((f) => f.payload);
  assert.ok(Buffer.concat(sent).equals(Buffer.concat(recorded)));
  ws.close();
});

test('stops at once when told to while it is asking the server for the walk', async (t) => {
  const dir = tempDir(t);
  fs.mkdirSync(path.join(dir, 'log'));
  writeA(path.join(dir, 'log', 'walk-1-a.raw'), { seconds: 1 });
  let asked = false;
  const server = http.createServer((_request, response) => {
    asked = true;
    setTimeout(() => response.end('[]'), 1_000);
  });
  await new Promise<void>((resolve) => server.listen(0, '127.0.0.1', resolve));
  t.after(() => server.close());
  const url = `http://127.0.0.1:${(server.address() as AddressInfo).port}`;
  const join = spawn(process.execPath, ['--import', 'tsx', 'src/live-join.ts', '--data-a', dir, '--data-b', dir, '--server', url]);
  let log = '';
  join.stdout.on('data', (data) => (log += data));
  join.stderr.on('data', (data) => (log += data));
  t.after(() => join.kill('SIGKILL'));
  await until('it asks', () => asked);
  join.kill('SIGTERM');
  await until('it has ended', () => join.exitCode !== null, 5_000);
  assert.equal(join.exitCode, 0, log);
  assert.doesNotMatch(log, /following/);
});

// The whole of it with a real walk and the real workers, as the services run it.
const walk = 'walk-2026-12-20-221715';
const python = 'clients/kiss-icp/.venv/bin/python';
test(
  'two recording servers and the live join make one map of a real walk',
  { skip: skipWithout(recordingFile(walk, 'a'), recordingFile(walk, 'b'), python) },
  async (t) => {
    const [dataA, dataB] = [tempDir(t), tempDir(t)];
    const [portA, portB] = [await reservePort(), await reservePort()];
    const servers = await Promise.all([
      startServer(portA, dataA, { RAW_ODOMETRY: 'off' }),
      startServer(portB, dataB, { RAW_ODOMETRY: 'off' }),
    ]);
    const args = ['--data-a', dataA, '--data-b', dataB, '--server', `http://127.0.0.1:${portA}`];
    const join = spawn(process.execPath, ['--import', 'tsx', 'src/live-join.ts', ...args]);
    let log = '';
    join.stdout.on('data', (data) => (log += data));
    join.stderr.on('data', (data) => (log += data));
    t.after(async () => {
      join.kill('SIGKILL');
      await Promise.all(servers.map(stopServer));
    });
    const replay = (lidar: 'a' | 'b', port: number): Promise<unknown> =>
      replayRawCapture({
        journalPath: recordingFile(walk, lidar),
        serverUrl: `ws://127.0.0.1:${port}/ws/ingest`,
        replaySessionId: `walk-2026-01-01-000000-${lidar}`,
        speed: 1,
        skipSeconds: 60,
        maxSeconds: 12,
      });
    await Promise.all([replay('a', portA), replay('b', portB)]);
    const id = 'walk-2026-01-01-000000-joined-live';
    await until('the live map is closed', async () => Boolean((await sessionOn(portA, id))?.closed), 20_000);
    const [, joined, alone] = /: (\d+) spins from both lidars, (\d+) from A alone.*; done/.exec(log)!;
    assert.ok(Number(joined) >= 60, log);
    assert.ok(Number(joined) + Number(alone) >= 100, log);
    assert.ok((await sessionOn(portA, id))!.pointBatches >= 90, log);
    assert.equal((await sessionOn(portA, 'walk-2026-01-01-000000-a'))!.pointBatches, 0);
    // SIGTERM is how the service is stopped.
    join.kill('SIGTERM');
    await until('it has ended', () => join.exitCode !== null);
    assert.equal(join.exitCode, 0, log);
  },
);
