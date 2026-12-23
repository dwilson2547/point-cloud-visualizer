import assert from 'node:assert/strict';
import { spawn, type ChildProcessWithoutNullStreams } from 'node:child_process';
import { createSocket } from 'node:dgram';
import { once } from 'node:events';
import fs from 'node:fs';
import net, { type AddressInfo } from 'node:net';
import os from 'node:os';
import path from 'node:path';
import test, { type TestContext } from 'node:test';

import type { WebSocket } from 'ws';

import { batchHeadersFromLogBuffer, connect, messagesOf, reservePort, startServer, stopServer } from './helpers.js';
import { readRawJournal } from '../src/raw-journal.js';

// The rule of this pipeline: a frame that was received is never left out, neither of the
// recording nor of the map. When something is slow or away, it comes later.

const calibration = { lasers: Array.from({ length: 16 }, (_, laserId) => ({ laserId, verticalDegrees: 0 })) };
const PER_SPIN = 6;

function packet(index: number): Buffer {
  const data = Buffer.alloc(1206);
  for (let block = 0; block < 12; block += 1) {
    data.writeUInt16LE(0xeeff, block * 100);
    data.writeUInt16LE((((index % PER_SPIN) * 60 + block * 5) % 360) * 100, block * 100 + 2);
    for (let channel = 0; channel < 32; channel += 1) {
      data.writeUInt16LE(500, block * 100 + 4 + channel * 3);
      data[block * 100 + 6 + channel * 3] = 64;
    }
  }
  data.writeUInt32LE(1_000_000 + index * 1_327, 1200);
  return data;
}
const indexOf = (payload: Buffer): number => (payload.readUInt32LE(1200) - 1_000_000) / 1_327;
const range = (n: number): number[] => Array.from({ length: n }, (_, i) => i);

function setup(t: TestContext): string {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-no-frame-lost-'));
  t.after(() => fs.rmSync(dir, { recursive: true, force: true }));
  return dir;
}

async function until(what: string, done: () => boolean | Promise<boolean>, timeoutMs = 60_000): Promise<void> {
  const deadline = Date.now() + timeoutMs;
  while (!(await done())) {
    assert.ok(Date.now() < deadline, `timed out waiting until ${what}`);
    await new Promise((resolve) => setTimeout(resolve, 25));
  }
}
const pause = (ms: number): Promise<void> => new Promise((resolve) => setTimeout(resolve, ms));

async function sessionOn(port: number): Promise<{ closed: boolean; pointBatches: number }> {
  const all = (await (await fetch(`http://127.0.0.1:${port}/sessions`)).json()) as { sessionId: string; closed: boolean; pointBatches: number }[];
  return all.find((s) => s.sessionId === 'walk-a')!;
}
const recorded = (dir: string): number[] => {
  const { frames, reordered, repeated } = readRawJournal(path.join(dir, 'data/log/walk-a.raw'));
  assert.equal(reordered + repeated, 0, 'it arrived shuffled or twice');
  return frames.map((f) => indexOf(f.payload));
};
// With `--count` the odometry puts the number of the spin in x: 0, 1, 2... only when one
// worker had all of them, in order.
const mapped = (dir: string): number[] =>
  batchHeadersFromLogBuffer(fs.readFileSync(path.join(dir, 'data/log/walk-a.log'))).map(
    (h) => (h.pose as { translation_m: number[] }).translation_m[0],
  );

const session = (type: 'create_session' | 'resume_session', worker: string[]): string =>
  JSON.stringify({
    type, protocol_version: 1, session_id: 'walk-a', publisher_id: 'test', last_client_sequence: 0,
    started_at: '2026-12-23T00:00:00Z', frame_id: 'raw', units: 'meters',
    raw_capture: {
      sensor: 'vlp16', calibration,
      odometry: { minimum_points: 100, worker_command: [process.execPath, 'test/fixtures/stub-odom-worker.mjs', ...worker], worker_cwd: process.cwd() },
    },
  });
const close = JSON.stringify({ type: 'close_session', session_id: 'walk-a', publisher_id: 'test', sequence: 1 });

async function open(port: number, type: 'create_session' | 'resume_session', worker: string[]): Promise<{ ws: WebSocket; received: number }> {
  const ws = await connect(`ws://127.0.0.1:${port}/ws/ingest`);
  const messages = messagesOf(ws);
  ws.send(session(type, worker));
  const ack = await messages.nextJson();
  assert.equal(ack.type, 'session_ack', JSON.stringify(ack));
  return { ws, received: ack.received_frames as number };
}

const SPINS = 120;
const FRAMES = PER_SPIN * (SPINS + 1) + 1; // the assembler starts at the first wrap, and needs the next one to end a spin

test('odometry that cannot keep up makes the map late, not smaller', async (t) => {
  const dir = setup(t);
  const port = await reservePort();
  const server = await startServer(port, path.join(dir, 'data'), { MAX_QUEUED_SPINS: '5' });
  t.after(() => stopServer(server));
  const { ws } = await open(port, 'create_session', ['--count', '--delay', '15']);
  for (let i = 0; i < FRAMES; i += 1) {
    ws.send(packet(i));
    if (i % 60 === 0) await pause(20); // some of it while the map is behind
  }
  ws.send(close);
  await until('the map is finished', async () => (await sessionOn(port)).closed);
  ws.close();
  assert.deepEqual(recorded(dir), range(FRAMES));
  assert.deepEqual(mapped(dir), range(SPINS));
});

test('a new connection goes on with the same odometry, and what was waiting is not lost', async (t) => {
  const dir = setup(t);
  const port = await reservePort();
  const server = await startServer(port, path.join(dir, 'data'), { MAX_QUEUED_SPINS: '5' });
  t.after(() => stopServer(server));
  const worker = ['--count', '--delay', '15'];
  const first = await open(port, 'create_session', worker);
  assert.equal(first.received, 0);
  for (let i = 0; i < 400; i += 1) first.ws.send(packet(i));
  await until('some is there', () => fs.statSync(path.join(dir, 'data/log/walk-a.raw')).size > 200_000);
  // The old connection is still open: the forwarder notices a dead link first.
  const second = await open(port, 'resume_session', worker);
  for (let i = second.received; i < FRAMES; i += 1) second.ws.send(packet(i));
  await pause(100);
  second.ws.terminate();
  await pause(100);
  const third = await open(port, 'resume_session', worker);
  for (let i = third.received; i < FRAMES; i += 1) third.ws.send(packet(i));
  third.ws.send(close);
  await until('the map is finished', async () => (await sessionOn(port)).closed);
  assert.deepEqual(recorded(dir), range(FRAMES));
  assert.deepEqual(mapped(dir), range(SPINS));
});

test('when the odometry dies the recording goes on, on the same connection', async (t) => {
  const dir = setup(t);
  const port = await reservePort();
  const server = await startServer(port, path.join(dir, 'data'));
  t.after(() => stopServer(server));
  let log = '';
  server.stderr.on('data', (data) => (log += data));
  const ws = await connect(`ws://127.0.0.1:${port}/ws/ingest`);
  ws.send(session('create_session', []).replace('stub-odom-worker.mjs', 'no-such-worker.mjs'));
  assert.equal((await messagesOf(ws).nextJson()).type, 'session_ack');
  await until('it said so', () => /THE LIVE MAP ENDS HERE/.test(log));
  for (let i = 0; i < 300; i += 1) ws.send(packet(i));
  await pause(300);
  assert.equal(ws.readyState, ws.OPEN);
  ws.send(close);
  await until('closed', async () => (await sessionOn(port)).closed);
  assert.deepEqual(recorded(dir), range(300));
});

// ------------------------------------------------------------ the forwarder

// A link that can be cut, or go silent without closing.
async function link(port: number) {
  const pairs = new Set<[net.Socket, net.Socket]>();
  const state = { cuts: 0, up: true, bytesPerMs: Infinity };
  const server = net.createServer((near) => {
    if (!state.up) return void near.destroy();
    const far = net.connect(port, '127.0.0.1');
    const pair: [net.Socket, net.Socket] = [near, far];
    pairs.add(pair);
    near.on('data', (chunk) => {
      far.write(chunk);
      if (state.bytesPerMs === Infinity) return;
      near.pause();
      setTimeout(() => near.resume(), chunk.byteLength / state.bytesPerMs);
    });
    far.on('data', (chunk) => near.write(chunk));
    for (const [one, other] of [pair, [far, near]]) {
      one.on('error', () => {});
      one.on('close', () => {
        pairs.delete(pair);
        other.destroy();
      });
    }
  });
  await new Promise<void>((resolve) => server.listen(0, '127.0.0.1', resolve));
  const cut = (): void => {
    state.cuts += 1;
    for (const [near, far] of pairs) {
      near.destroy(); // with what is under way
      far.destroy();
    }
  };
  return { state, cut, close: () => (cut(), server.close()), url: `ws://127.0.0.1:${(server.address() as AddressInfo).port}/ws/ingest` };
}

function forwarder(t: TestContext, args: string[]) {
  const child: ChildProcessWithoutNullStreams = spawn(process.execPath, ['--import', 'tsx', 'src/vlp16-forwarder.ts', ...args]);
  const seen = { log: '' };
  child.stdout.on('data', (data) => (seen.log += data));
  child.stderr.on('data', (data) => (seen.log += data));
  t.after(() => void child.kill('SIGKILL'));
  return { child, seen };
}

async function capture(t: TestContext, dir: string, url: string, extra: string[] = []) {
  const calibrationFile = path.join(dir, 'calibration.json');
  fs.writeFileSync(calibrationFile, JSON.stringify(calibration));
  const udpPort = await reservePort();
  const { child, seen } = forwarder(t, [
    '--session-id', 'walk-a', '--calibration-file', calibrationFile, '--server-url', url,
    '--udp-port', String(udpPort), '--udp-bind-address', '127.0.0.1', '--spool-dir', path.join(dir, 'spool'), ...extra,
  ]);
  await until('it listens', () => seen.log.includes('forwarding UDP'));
  await pause(200);
  const sensor = createSocket('udp4');
  t.after(() => sensor.close());
  let next = 0;
  const send = async (count: number): Promise<void> => {
    for (const end = next + count; next < end; next += 1) {
      sensor.send(packet(next), udpPort, '127.0.0.1');
      if (next % 2 === 0) await pause(1); // about twice a lidar's rate
    }
  };
  return { child, seen, send };
}

test('through a link that keeps breaking, every packet arrives once and in order', async (t) => {
  const dir = setup(t);
  const port = await reservePort();
  const server = await startServer(port, path.join(dir, 'data'), { RAW_ODOMETRY: 'off' });
  t.after(() => stopServer(server));
  const line = await link(port);
  t.after(line.close);
  const { child, seen, send } = await capture(t, dir, line.url);
  line.state.bytesPerMs = 1_500; // slower than the packets come at times: there is always some under way
  for (let round = 0; round < 6; round += 1) {
    await send(1_500);
    line.cut();
    if (round % 2) {
      line.state.up = false;
      await send(1_500);
      line.state.up = true;
    }
  }
  child.kill('SIGTERM'); // with much still to deliver
  const [code] = await once(child, 'exit');
  assert.equal(code, 0, seen.log);
  assert.deepEqual(recorded(dir), range(6 * 1_500 + 3 * 1_500));
  await until('closed', async () => (await sessionOn(port)).closed);
  assert.deepEqual(fs.readdirSync(path.join(dir, 'spool')), [], seen.log);
});

test('stopped without a server, it keeps what is left, and --deliver sends it', async (t) => {
  const dir = setup(t);
  const port = await reservePort();
  let server = await startServer(port, path.join(dir, 'data'), { RAW_ODOMETRY: 'off' });
  t.after(() => stopServer(server));
  const url = `ws://127.0.0.1:${port}/ws/ingest`;
  const { child, seen, send } = await capture(t, dir, url, ['--stop-wait-secs', '1']);
  await send(1_000);
  await pause(700);
  await stopServer(server);
  await send(1_000);
  child.kill('SIGTERM');
  assert.equal((await once(child, 'exit'))[0], 1);
  assert.match(seen.log, /frames are NOT delivered\. They are kept/);

  server = await startServer(port, path.join(dir, 'data'), { RAW_ODOMETRY: 'off' });
  const later = forwarder(t, ['--deliver', 'walk-a', '--spool-dir', path.join(dir, 'spool'), '--server-url', url]);
  assert.equal((await once(later.child, 'exit'))[0], 0, later.seen.log);
  assert.deepEqual(recorded(dir), range(2_000));
  assert.deepEqual(fs.readdirSync(path.join(dir, 'spool')), []);
});
