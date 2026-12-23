import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';

import { connect, messagesOf, reservePort, startServer, stopServer } from './helpers.js';
import { readRawJournal } from '../src/raw-journal.js';

// Raw-capture resume: the forwarder's outage path. A raw capture that loses its
// connection (wifi drop on the edge box) reconnects with resume_session +
// raw_capture; the server rebuilds the capture pipeline, acks continue at the
// persisted sequence, and the raw journal appends to the same file so the
// capture stays whole across the outage.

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

const SPIN_AZIMUTHS = [300, 340, 5, 80, 160, 240, 320, 5, 80];

function rawCaptureBlock(minimumPoints: number): Record<string, unknown> {
  return {
    sensor: 'vlp16',
    calibration: wireCalibration(),
    odometry: {
      minimum_points: minimumPoints,
      worker_command: [process.execPath, 'test/fixtures/stub-odom-worker.mjs'],
      worker_cwd: process.cwd(),
    },
  };
}

test('a raw capture resumes after a disconnect, appending to the same journal', async (t) => {
  const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-resume-'));
  const port = await reservePort();
  // A recordings folder that cannot be used must not cost a capture.
  const server = await startServer(port, dataDir, { RECORDINGS_DIR: '/dev/null/unusable' });
  t.after(async () => {
    await stopServer(server);
    fs.rmSync(dataDir, { recursive: true, force: true });
  });

  // First connection: create, run one spin, ack it.
  const first = await connect(`ws://127.0.0.1:${port}/ws/ingest`, 'resume-ingest');
  const firstMessages = messagesOf(first);
  first.send(
    JSON.stringify({
      type: 'create_session',
      protocol_version: 1,
      session_id: 'resume-capture',
      publisher_id: 'resume-forwarder',
      started_at: '2026-12-15T00:00:00Z',
      frame_id: 'raw',
      units: 'meters',
      raw_capture: rawCaptureBlock(100),
    }),
  );
  const ack = await firstMessages.nextJson();
  assert.equal(ack.type, 'session_ack');
  for (const [index, azimuth] of SPIN_AZIMUTHS.entries()) {
    first.send(packet(azimuth, 1_000_000 + index * 1_500), { binary: true });
  }
  const batchAck = await firstMessages.nextJson();
  assert.equal(batchAck.type, 'point_batch_ack');
  assert.equal(batchAck.accepted_points, 5 * 384);

  // The edge box loses wifi: the socket dies without close_session.
  first.close();
  await new Promise((resolve) => setTimeout(resolve, 200));

  // Reconnect and resume the same raw capture.
  const second = await connect(`ws://127.0.0.1:${port}/ws/ingest`, 'resume-ingest-2');
  const secondMessages = messagesOf(second);
  second.send(
    JSON.stringify({
      type: 'resume_session',
      protocol_version: 1,
      session_id: 'resume-capture',
      publisher_id: 'resume-forwarder',
      last_client_sequence: Number(batchAck.sequence),
      raw_capture: rawCaptureBlock(100),
    }),
  );
  const resumeAck = await secondMessages.nextJson();
  assert.equal(resumeAck.type, 'session_ack');
  assert.equal(resumeAck.server_sequence, Number(batchAck.sequence));

  // The capture pipeline is live again: another spin acks.
  for (const [index, azimuth] of SPIN_AZIMUTHS.entries()) {
    second.send(packet(azimuth, 2_000_000 + index * 1_500), { binary: true });
  }
  const resumedAck = await secondMessages.nextJson();
  assert.equal(resumedAck.type, 'point_batch_ack');
  // The spin that was under way (2 packets) goes on with what comes now (2 more).
  assert.equal(resumedAck.accepted_points, 4 * 384);

  // One journal, whole capture: frames from both connections, in order. The spin was done
  // before the last packets came, so wait until the server has had those too.
  await new Promise((resolve) => {
    second.once('pong', resolve);
    second.ping();
  });
  const journal = readRawJournal(path.join(dataDir, 'log', 'resume-capture.raw'));
  assert.equal(journal.frames.length, 2 * SPIN_AZIMUTHS.length);

  second.send(
    JSON.stringify({
      type: 'close_session',
      session_id: 'resume-capture',
      publisher_id: 'resume-forwarder',
      sequence: Number(resumedAck.sequence) + 1,
    }),
  );
  await new Promise((resolve) => setTimeout(resolve, 200));
  second.close();
});

test('resume with a different raw_capture config is refused', async (t) => {
  const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-resume-mismatch-'));
  const port = await reservePort();
  const server = await startServer(port, dataDir);
  t.after(async () => {
    await stopServer(server);
    fs.rmSync(dataDir, { recursive: true, force: true });
  });

  const ws = await connect(`ws://127.0.0.1:${port}/ws/ingest`, 'mismatch-ingest');
  const messages = messagesOf(ws);
  ws.send(
    JSON.stringify({
      type: 'create_session',
      protocol_version: 1,
      session_id: 'mismatch-capture',
      publisher_id: 'mismatch-forwarder',
      started_at: '2026-12-15T00:00:00Z',
      frame_id: 'raw',
      units: 'meters',
      raw_capture: rawCaptureBlock(100),
    }),
  );
  assert.equal((await messages.nextJson()).type, 'session_ack');
  ws.send(packet(300, 1_000_000), { binary: true });
  ws.close();
  await new Promise((resolve) => setTimeout(resolve, 200));

  const resumed = await connect(`ws://127.0.0.1:${port}/ws/ingest`, 'mismatch-ingest-2');
  const resumedMessages = messagesOf(resumed);
  resumed.send(
    JSON.stringify({
      type: 'resume_session',
      protocol_version: 1,
      session_id: 'mismatch-capture',
      publisher_id: 'mismatch-forwarder',
      last_client_sequence: 0,
      raw_capture: rawCaptureBlock(200), // different odometry config
    }),
  );
  const error = await resumedMessages.nextJson();
  assert.equal(error.type, 'error');
  assert.match(String(error.message), /different raw_capture config/);
  resumed.close();
});
