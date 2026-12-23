import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import http from 'node:http';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';
import { WebSocketServer } from 'ws';

import { MapWriter, mergeUncorrected, outputName, parseRequest, rkoWalk } from '../scripts/rko-walk.js';
import { DEFAULT_BODY_CYLINDER } from '../src/body-filter.js';
import { HeadJoiner, type TimedSpin } from '../src/dual-head-join.js';
import { MEASURED_DUAL_HEAD_AB, NOMINAL_A_FROM_IMU_XYZW, extrinsicMatrix } from '../src/dual-head-extrinsics.js';
import { RawJournalWriter, readRawJournal } from '../src/raw-journal.js';
import { reservePort, startServer, stopServer } from './helpers.js';

const ROOT = path.resolve(import.meta.dirname, '..');

test('parseRequest: the newest walk without the operator is the default', () => {
  assert.deepEqual(parseRequest([]), { keepBody: false, dryRun: false, params: [], skipSeconds: 0 });
});

test('parseRequest: all options', () => {
  const request = parseRequest([
    '2217', '--keep-body', '--dry-run', '--param', 'voxel_size=0.2', '--param', 'min_beta=-1',
    '--imu-position', '-0.01,0.05,0', '--min-range', '0.8', '--skip', '10', '--seconds', '60', '--trajectory', '/tmp/t.json',
  ]);
  assert.deepEqual(request, {
    match: '2217', keepBody: true, dryRun: true, params: ['voxel_size=0.2', 'min_beta=-1'],
    imuPosition: '-0.01,0.05,0', minRange: 0.8, skipSeconds: 10, seconds: 60, trajectory: '/tmp/t.json',
  });
});

test('parseRequest: what it cannot use is refused, not guessed at', () => {
  for (const argv of [
    ['--nope'], ['one', 'two'], ['--min-range'], ['--min-range', ''], ['--min-range', 'x'], ['--min-range', '9'], ['--seconds', '0'],
    ['--param', 'voxel_size'], ['--imu-position', '1,2'], ['--imu-position', '10,50,-30'], ['--imu-position', '0,,0'],
  ]) {
    assert.throws(() => parseRequest(argv), Error, argv.join(' '));
  }
});

test('outputName: takes the next free name', () => {
  assert.equal(outputName('w', new Set(['w-a', 'w-joined'])), 'w-rko');
  assert.equal(outputName('w', new Set(['w-rko', 'w-rko-2'])), 'w-rko-3');
});

const spinAt = (timestampUs: number, points: number[], timestamps: number[]): TimedSpin => ({
  arrivalUs: 0,
  spin: {
    points: new Float64Array(points), intensities: new Uint8Array(timestamps.length), timestamps: new Float64Array(timestamps),
    timestampUs, durationUs: 100_000,
  },
});

test('mergeUncorrected: same place as the KISS-ICP join puts them, and every point keeps its own time', async () => {
  const pair = { a: spinAt(5e6, [1, 2, 3, -1, 0, 2], [0, 1]), b: spinAt(9e6, [2, 1, 0, 0, 3, 1], [0, 0.5]), lagUs: 40_000 };
  const cloud = mergeUncorrected(pair, extrinsicMatrix(MEASURED_DUAL_HEAD_AB), NOMINAL_A_FROM_IMU_XYZW);
  // The other pipeline's joiner with a rig that does not turn.
  const still = { deskew: async (points: Float64Array) => ({ points: new Float32Array(points), applied: true }) };
  const joiner = new HeadJoiner({ extrinsic: MEASURED_DUAL_HEAD_AB, aFromImuXyzw: NOMINAL_A_FROM_IMU_XYZW, deskewA: still, deskewB: still });
  const joined = await joiner.join(pair, 0);
  assert.equal(cloud.points.length, 12);
  cloud.points.forEach((v, i) => assert.ok(Math.abs(v - joined.points[i]) < 1e-5));
  // A runs from 0 to 100 ms, B from 40 to 140 ms.
  assert.equal(cloud.t0Us, 5e6);
  assert.equal(cloud.durationUs, 140_000);
  assert.deepEqual([...cloud.timestamps].map((t) => Math.round(t * 140)), [0, 100, 40, 90]);
});

test('mergeUncorrected: a B spin that began first starts the clock; a missing one is no problem', () => {
  const [a, x] = [spinAt(5e6, [1, 0, 0], [0.5]), extrinsicMatrix(MEASURED_DUAL_HEAD_AB)];
  const early = mergeUncorrected({ a, b: spinAt(9e6, [1, 0, 0], [0]), lagUs: -30_000 }, x, NOMINAL_A_FROM_IMU_XYZW);
  assert.equal(early.t0Us, 5e6 - 30_000);
  assert.deepEqual([...early.timestamps].map((t) => Math.round(t * early.durationUs)), [80_000, 0]);
  const alone = mergeUncorrected({ a, b: null, lagUs: 0 }, x, NOMINAL_A_FROM_IMU_XYZW);
  assert.equal(alone.points.length, 3);
  assert.equal(alone.hasB, false);
});

const cloud = { translation: [0, 0, 0] as [number, number, number], rotation: [0, 0, 0, 1] as [number, number, number, number], points: new Float32Array([1, 2, 3]) };

// A map server that does as told with every message.
async function fakeServer(
  onMessage: (message: { type: string } | null, socket: import('ws').WebSocket) => void,
  sessions: object[] = [],
) {
  const web = http.createServer((_, response) => response.end(JSON.stringify(sessions)));
  const server = new WebSocketServer({ server: web });
  server.on('connection', (socket) =>
    socket.on('message', (data, isBinary) => onMessage(isBinary ? null : JSON.parse(data.toString()), socket)),
  );
  await new Promise<void>((resolve) => web.listen(0, '127.0.0.1', resolve));
  return {
    url: `ws://127.0.0.1:${(web.address() as { port: number }).port}/ws/ingest`,
    close: () => {
      for (const client of server.clients) client.terminate();
      web.closeAllConnections();
      web.close();
    },
  };
}

test('MapWriter: a server that refuses the session is an error with its reason', async () => {
  const server = await fakeServer((_, socket) => socket.send(JSON.stringify({ type: 'error', message: 'Session already exists' })));
  try {
    await assert.rejects(MapWriter.open(server.url, 's'), /already exists/);
  } finally {
    server.close();
  }
});

test('MapWriter: a server that goes away half way fails the run instead of leaving out the rest', async () => {
  const server = await fakeServer((message, socket) => {
    if (message?.type === 'create_session') socket.send(JSON.stringify({ type: 'session_ack', server_sequence: 0 }));
    if (message === null) socket.terminate();
  });
  try {
    const map = await MapWriter.open(server.url, 's');
    await map.write(cloud);
    await assert.rejects(map.finish(), /incomplete/);
  } finally {
    server.close();
  }
});

test('MapWriter: a map the server will not finish is not reported as done', async () => {
  const server = await fakeServer((message, socket) => {
    if (message?.type === 'create_session') socket.send(JSON.stringify({ type: 'session_ack', server_sequence: 0 }));
    if (message === null) socket.send(JSON.stringify({ type: 'point_batch_ack' }));
    if (message?.type === 'close_session') socket.send(JSON.stringify({ type: 'error', message: 'disk full' }));
  }, [{ sessionId: 's', closed: false }]);
  try {
    const map = await MapWriter.open(server.url, 's');
    await map.write(cloud);
    await assert.rejects(map.finish(), /disk full/);
  } finally {
    server.close();
  }
});

test('MapWriter: no server is an error', async () => {
  await assert.rejects(MapWriter.open(`ws://127.0.0.1:${await reservePort()}`, 's'), /map server/);
});

// The real thing: real recordings, the real worker and a real server. Skipped where one is missing.
// PCV_RKO_WALK points at a data folder pair and a walk: <PCV_LIVE folder>:<walk name>.
const [live, walk] = (process.env.PCV_RKO_WALK ?? path.join(os.homedir(), 'pcv-live') + ':walk-2026-12-20-221715').split(':');
const journalA = path.join(live, '8080', 'log', `${walk}-a.raw`);
const journalB = path.join(live, '8081', 'log', `${walk}-b.raw`);
const ready = fs.existsSync(journalA) && fs.existsSync(journalB) && fs.existsSync(path.join(ROOT, 'clients/rko-lio/.venv/bin/python'));

test('a stretch of a real walk comes out whole, plausible and stored', { skip: !ready }, async () => {
  const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-rko-'));
  const port = await reservePort();
  const server = await startServer(port, dataDir);
  try {
    const result = await rkoWalk({
      journalA, journalB, output: { serverUrl: `ws://127.0.0.1:${port}/ws/ingest`, sessionId: 'rko-e2e' },
      removeBody: DEFAULT_BODY_CYLINDER, skipSeconds: 90, seconds: 20,
    });
    assert.ok(result.spins >= 180, `${result.spins} spins in 20 s`);
    assert.ok(result.bothLidars / result.spins > 0.9);
    assert.equal(result.refused, 0);
    assert.equal(result.imuMissing, 0);
    assert.ok(result.bodyPointsRemoved > 0);
    assert.ok(result.pathM > 0.5 && result.pathM < 20, `path ${result.pathM} m`);
    const sessions = (await (await fetch(`http://127.0.0.1:${port}/sessions`)).json()) as { sessionId: string; closed: boolean; pointBatches: number }[];
    const stored = sessions.find((s) => s.sessionId === 'rko-e2e');
    assert.equal(stored?.pointBatches, result.samples.length);
    assert.equal(stored?.closed, true);
  } finally {
    await stopServer(server);
    fs.rmSync(dataDir, { recursive: true, force: true });
  }
});

test('--skip past the top of the hour stays on the IMU clock', { skip: !ready }, async () => {
  // The same recording with the lidars' clocks moved so that they start over 15 s in.
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-rko-hour-'));
  const HOUR_US = 3_600_000_000;
  try {
    let shiftUs = 0;
    const moved = [journalA, journalB].map((source) => {
      const { header, frames } = readRawJournal(source);
      const packets = frames.filter((f) => f.wallUs < frames[0].wallUs + 45e6);
      const at = (f: { payload: Buffer }): number => (header.tagged ? (f.payload[0] === 1 ? 1201 : -1) : 1200);
      const first = packets.find((f) => at(f) >= 0)!;
      if (source === journalA) shiftUs = HOUR_US - 15e6 - first.payload.readUInt32LE(at(first));
      const capture = structuredClone(header) as { create_raw_capture: { odometry: { imu_deskew?: { offset_us: number } } }; tagged: boolean };
      const deskew = capture.create_raw_capture.odometry?.imu_deskew;
      if (deskew) deskew.offset_us -= shiftUs;
      const file = path.join(dir, path.basename(source));
      const writer = new RawJournalWriter(file, capture as never);
      for (const f of packets) {
        const payload = Buffer.from(f.payload);
        if (at(f) >= 0) payload.writeUInt32LE((((payload.readUInt32LE(at(f)) + shiftUs) % HOUR_US) + HOUR_US) % HOUR_US, at(f));
        writer.writeFrame(payload, f.wallUs);
      }
      writer.close();
      return file;
    });
    const result = await rkoWalk({ journalA: moved[0], journalB: moved[1], skipSeconds: 25, seconds: 12 });
    assert.ok(result.spins > 100);
    assert.equal(result.imuMissing + result.beforeImu + result.refused, 0);
  } finally {
    fs.rmSync(dir, { recursive: true, force: true });
  }
});

test('the command takes relative names from where it is run', () => {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-rko-cwd-'));
  try {
    const env = { ...process.env };
    delete env.INIT_CWD;
    const script = `cd ${ROOT}/scripts; sed 's/^exec .*/echo "$INIT_CWD"/' rko-walk > ${dir}/probe; cd ${dir}; bash ./probe`;
    assert.equal(execFileSync('bash', ['-c', script], { env, encoding: 'utf8' }).trim(), fs.realpathSync(dir));
  } finally {
    fs.rmSync(dir, { recursive: true, force: true });
  }
});

test('a recording without the IMU is refused before anything is stored', { skip: !ready }, async () => {
  // B's recording: its forwarder has no IMU.
  await assert.rejects(rkoWalk({ journalA: journalB, journalB: journalA, output: { serverUrl: 'ws://127.0.0.1:1', sessionId: 'x' } }), /IMU/);
});
