import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';

import { OdomWorker } from '../src/odom-worker.js';
import { RawCapture } from '../src/raw-capture.js';
import { connect, messagesOf, reservePort, startServer, stopServer } from './helpers.js';

// Raw capture inlet: packets in, server-side odometry (stubbed worker), pose-tagged
// batches out through the same durable path as publisher batches.

function wireCalibration(): { lasers: { laserId: number; verticalDegrees: number }[] } {
  return {
    lasers: Array.from({ length: 16 }, (_, index) => ({ laserId: index, verticalDegrees: 0 })),
  };
}

function packet(azimuthDegrees: number, timestampUs: number): Buffer {
  const data = Buffer.alloc(1206);
  for (let blockIndex = 0; blockIndex < 12; blockIndex += 1) {
    const offset = blockIndex * 100;
    data.writeUInt16LE(0xeeff, offset);
    data.writeUInt16LE(Math.trunc(((azimuthDegrees + blockIndex) % 360) * 100), offset + 2);
    for (let channelIndex = 0; channelIndex < 32; channelIndex += 1) {
      const channelOffset = offset + 4 + channelIndex * 3;
      data.writeUInt16LE(500, channelOffset);
      data[channelOffset + 2] = 64;
    }
  }
  data.writeUInt32LE(timestampUs, 1200);
  return data;
}

test('the raw inlet assembles spins, runs the odometry worker and publishes pose-tagged batches', async (t) => {
  const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-raw-'));
  const port = await reservePort();
  const server = await startServer(port, dataDir);
  t.after(async () => {
    await stopServer(server);
    fs.rmSync(dataDir, { recursive: true, force: true });
  });

  const ws = await connect(`ws://127.0.0.1:${port}/ws/ingest`, 'raw-ingest');
  const messages = messagesOf(ws);
  ws.send(
    JSON.stringify({
      type: 'create_session',
      protocol_version: 1,
      session_id: 'raw-capture',
      publisher_id: 'raw-forwarder',
      started_at: '2026-12-11T00:00:00Z',
      frame_id: 'raw',
      units: 'meters',
      raw_capture: {
        sensor: 'vlp16',
        calibration: wireCalibration(),
        odometry: {
          minimum_points: 100,
          worker_command: [process.execPath, 'test/fixtures/stub-odom-worker.mjs'],
          worker_cwd: process.cwd(),
        },
      },
    }),
  );
  const ack = await messages.nextJson();
  assert.equal(ack.type, 'session_ack');
  assert.equal(ack.server_sequence, 0);

  // Enough packets to synchronize, complete one revolution and start the next.
  const azimuths = [300, 340, 5, 80, 160, 240, 320, 5, 80];
  for (const [index, azimuth] of azimuths.entries()) {
    ws.send(packet(azimuth, 1_000_000 + index * 1_500), { binary: true });
  }

  // The completed spin reaches the stub worker and comes back as a pose-tagged batch.
  const batchAck = await messages.nextJson();
  assert.equal(batchAck.type, 'point_batch_ack');
  assert.equal(batchAck.session_id, 'raw-capture');
  // Synchronized at the first wrap, the spin holds the packets between the wraps:
  // azimuths 5..320, i.e. 5 packets x 384 points. The stub passes points through.
  assert.equal(batchAck.accepted_points, 5 * 384);

  const sessions = (await (await fetch(`http://127.0.0.1:${port}/sessions`)).json()) as Array<{
    sessionId: string;
    totalPoints: number;
    pointBatches: number;
    closed: boolean;
  }>;
  const session = sessions.find((entry) => entry.sessionId === 'raw-capture');
  assert.ok(session, 'raw capture session exists');
  assert.equal(session.totalPoints, 5 * 384);
  assert.equal(session.pointBatches, 1);

  // close_session must carry the exact next sequence; the raw connection owns it.
  ws.send(
    JSON.stringify({
      type: 'close_session',
      session_id: 'raw-capture',
      publisher_id: 'raw-forwarder',
      sequence: Number(batchAck.sequence) + 1,
    }),
  );
  await new Promise((resolve) => setTimeout(resolve, 200));
  const closed = (await (await fetch(`http://127.0.0.1:${port}/sessions`)).json()) as Array<{
    sessionId: string;
    closed: boolean;
  }>;
  assert.equal(closed.find((entry) => entry.sessionId === 'raw-capture')?.closed, true);

  ws.close();
});

test('a raw capture connection rejects publisher-protocol messages and bad calibration', async (t) => {
  const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-raw2-'));
  const port = await reservePort();
  const server = await startServer(port, dataDir);
  t.after(async () => {
    await stopServer(server);
    fs.rmSync(dataDir, { recursive: true, force: true });
  });

  const ws = await connect(`ws://127.0.0.1:${port}/ws/ingest`, 'raw-ingest-2');
  const messages = messagesOf(ws);
  ws.send(
    JSON.stringify({
      type: 'create_session',
      protocol_version: 1,
      session_id: 'raw-bad',
      publisher_id: 'raw-forwarder',
      started_at: '2026-12-11T00:00:00Z',
      frame_id: 'raw',
      units: 'meters',
      raw_capture: {
        sensor: 'vlp16',
        calibration: { lasers: wireCalibration().lasers.slice(0, 15) },
        odometry: {
          worker_command: [process.execPath, 'test/fixtures/stub-odom-worker.mjs'],
          worker_cwd: process.cwd(),
        },
      },
    }),
  );
  const error = await messages.nextJson();
  assert.equal(error.type, 'error');
  assert.match(String(error.message), /exactly 16 laser entries/);
  ws.close();
});

function pairedCapture(t: test.TestContext, workerArgs: string[]) {
  const calibration = Array.from({ length: 16 }, (_, laserId) => ({
    laserId,
    verticalDegrees: 0,
    distanceOffsetMeters: 0,
  }));
  const events: Array<{ x: number } | { points: number } | { failed: string }> = [];
  const capture = new RawCapture({
    sessionId: 'paired',
    publisherId: 'test',
    lastSequence: 0,
    calibration,
    minimumPoints: 100,
    worker: new OdomWorker(
      [process.execPath, 'test/fixtures/stub-odom-worker-paired.mjs', ...workerArgs],
      { cwd: process.cwd(), minRange: 0.5, maxRange: 100 },
    ),
    hooks: {
      applyPose: (message) => events.push({ x: message.pose.translation_m[0] }),
      acceptBatch: (header) => events.push({ points: header.point_count }),
      recording: () => {},
      fail: (message) => events.push({ failed: message }),
    },
  });
  t.after(() => capture.close());
  return { capture, events };
}

async function until(done: () => boolean): Promise<void> {
  const deadline = Date.now() + 5_000;
  while (!done()) {
    assert.ok(Date.now() < deadline, 'timed out');
    await new Promise((resolve) => setTimeout(resolve, 10));
  }
}

// One packet more than `spins` revolutions of 5 packets, after the wrap that synchronizes.
function revolutions(spins: number): Buffer[] {
  const azimuths = [300, 340, ...Array.from({ length: spins }, () => [5, 80, 160, 240, 320]).flat(), 5];
  return azimuths.map((azimuth, index) => packet(azimuth, 1_000_000 + index * 1_500));
}

test('the next spin goes to the odometry worker before the last one is answered, and order holds', async (t) => {
  const { capture, events } = pairedCapture(t, []);
  for (const data of revolutions(6)) {
    capture.addPacket(data);
  }
  // The stub always holds back the newest spin, so five of the six come out.
  await until(() => events.length >= 10);
  assert.deepEqual(
    events,
    [0, 1, 2, 3, 4].flatMap((x) => [{ x }, { points: 5 * 384 }]),
  );
});

test('an odometry worker that dies with two spins in flight fails the capture and leaves nothing waiting', async (t) => {
  const { capture, events } = pairedCapture(t, ['die']);
  for (const data of revolutions(4)) {
    capture.addPacket(data);
  }
  await Promise.race([
    capture.drain(),
    new Promise((_, reject) => setTimeout(() => reject(new Error('drain never finished')), 5_000).unref()),
  ]);
  assert.ok(events.length > 0);
  assert.ok(events.every((event) => 'failed' in event), JSON.stringify(events));
  assert.match((events[0] as { failed: string }).failed, /exited unexpectedly \(code=3/);
});
