import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import fs from 'node:fs';
import net, { type AddressInfo } from 'node:net';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';

import { reservePort, startServer, stopServer } from './helpers.js';
import { FrameSpool } from '../src/forwarder-spool.js';
import { readRawJournal } from '../src/raw-journal.js';

// The forwarder deletes what it kept during an outage once the server's acks go quiet. A
// server that only records has no batches to ack, so it has to say what it received itself.

const PACKETS = 2_500; // 3 MB
const BYTES_PER_MS = 600;
const DROP_AFTER_BYTES = 1_900_000;

function packet(index: number): Buffer {
  const data = Buffer.alloc(1206);
  for (let block = 0; block < 12; block += 1) data.writeUInt16LE(0xeeff, block * 100);
  data.writeUInt32LE(index, 1200);
  return data;
}

// A slow link to the server, whose first connection breaks with data still under way.
async function slowLink(port: number): Promise<{ server: net.Server; drops: () => number }> {
  let drops = 0;
  const server = net.createServer((near) => {
    const far = net.connect(port, '127.0.0.1');
    let passed = 0;
    near.on('data', (chunk) => {
      near.pause();
      far.write(chunk);
      passed += chunk.byteLength;
      if (drops === 0 && passed > DROP_AFTER_BYTES) {
        drops += 1;
        near.destroy();
        far.end();
        return;
      }
      setTimeout(() => near.resume(), chunk.byteLength / BYTES_PER_MS);
    });
    far.on('data', (chunk) => near.write(chunk));
    near.on('error', () => far.destroy());
    far.on('error', () => near.destroy());
    near.on('close', () => far.end());
    far.on('close', () => near.destroy());
  });
  await new Promise<void>((resolve) => server.listen(0, '127.0.0.1', resolve));
  return { server, drops: () => drops };
}

test('a link that breaks during a replay loses nothing on a server that only records', async (t) => {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-record-only-'));
  const spoolDir = path.join(dir, 'spool');
  const spool = new FrameSpool(spoolDir, 'walk-a', 1e9);
  for (let i = 0; i < PACKETS; i += 1) spool.append(packet(i));
  const calibration = path.join(dir, 'calibration.json');
  const lasers = Array.from({ length: 16 }, (_, laserId) => ({ laserId, verticalDegrees: laserId - 8 }));
  fs.writeFileSync(calibration, JSON.stringify({ lasers }));

  const [port, udpPort] = [await reservePort(), await reservePort()];
  const server = await startServer(port, path.join(dir, 'data'), { RAW_ODOMETRY: 'off' });
  const link = await slowLink(port);
  const forwarder = spawn(process.execPath, [
    ...['--import', 'tsx', 'src/vlp16-forwarder.ts', '--session-id', 'walk-a', '--calibration-file', calibration],
    ...['--server-url', `ws://127.0.0.1:${(link.server.address() as AddressInfo).port}/ws/ingest`],
    ...['--udp-port', String(udpPort), '--udp-bind-address', '127.0.0.1', '--spool-dir', spoolDir],
  ]);
  let log = '';
  forwarder.stdout.on('data', (data) => (log += data));
  forwarder.stderr.on('data', (data) => (log += data));
  t.after(async () => {
    forwarder.kill('SIGKILL');
    link.server.close();
    await stopServer(server);
    fs.rmSync(dir, { recursive: true, force: true });
  });

  const spooled = (): boolean => fs.readdirSync(spoolDir).some((name) => fs.statSync(path.join(spoolDir, name)).size > 0);
  const deadline = Date.now() + 40_000;
  while ((spooled() || link.drops() === 0) && Date.now() < deadline) await new Promise((resolve) => setTimeout(resolve, 100));
  assert.equal(link.drops(), 1, log);
  assert.ok(!spooled(), `the spool was never cleared\n${log}`);
  await new Promise((resolve) => setTimeout(resolve, 500));
  const { frames } = readRawJournal(path.join(dir, 'data', 'log', 'walk-a.raw'));
  const recorded = new Set(frames.map(({ payload }) => payload.readUInt32LE(1200)));
  assert.equal(recorded.size, PACKETS, log);
});
