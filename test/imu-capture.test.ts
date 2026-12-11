import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';

import { connect, messagesOf, reservePort, startServer, stopServer } from './helpers.js';
import {
  IMU_KIND_ACCEL,
  IMU_KIND_GYRO,
  encodeImuRecord,
  readImuLog,
} from '../src/imu-log.js';
import { IMU_RECORD_BYTES, RAW_FRAME_KIND_IMU, RAW_FRAME_KIND_PACKET } from '../src/protocol.js';

// Raw capture with an IMU stream: binary frames are tagged envelopes, packets still
// produce spins through the (stubbed) odometry worker, and every IMU record lands in
// the session's .imu sidecar.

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

function createSession(
  ws: { send: (data: string) => void },
  sessionId: string,
  rawCapture: Record<string, unknown>,
): void {
  ws.send(
    JSON.stringify({
      type: 'create_session',
      protocol_version: 1,
      session_id: sessionId,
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
        ...rawCapture,
      },
    }),
  );
}

function imuRecords(specs: Array<[kind: number, seq: number, tsUs: number]>): Buffer {
  const buffer = Buffer.alloc(specs.length * IMU_RECORD_BYTES);
  specs.forEach(([kind, seq, tsUs], index) => {
    encodeImuRecord(
      { kind, flags: 0, seq, tsUs, x: 0.5, y: -1, z: 9.81 },
      buffer,
      index * IMU_RECORD_BYTES,
    );
  });
  return buffer;
}

test('an IMU-tagged raw capture logs records to the session sidecar while packets still spin', async (t) => {
  const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-imu-'));
  const port = await reservePort();
  const server = await startServer(port, dataDir);
  t.after(async () => {
    await stopServer(server);
    fs.rmSync(dataDir, { recursive: true, force: true });
  });

  const ws = await connect(`ws://127.0.0.1:${port}/ws/ingest`, 'imu-ingest');
  const messages = messagesOf(ws);
  createSession(ws, 'imu-capture', { imu: { format: 'bno085_v1' } });
  const ack = await messages.nextJson();
  assert.equal(ack.type, 'session_ack');

  // Tagged packets still reach the assembler: enough for one revolution.
  const azimuths = [300, 340, 5, 80, 160, 240, 320, 5, 80];
  for (const [index, azimuth] of azimuths.entries()) {
    ws.send(
      Buffer.concat([Buffer.from([RAW_FRAME_KIND_PACKET]), packet(azimuth, 1_000_000 + index * 1_500)]),
      { binary: true },
    );
  }
  const batchAck = await messages.nextJson();
  assert.equal(batchAck.type, 'point_batch_ack');
  assert.equal(batchAck.accepted_points, 5 * 384);

  // Whole records (seq 1..4 with one gap at 3) plus a torn tail and an unknown frame
  // kind: all must be tolerated without breaking the connection.
  const records = imuRecords([
    [IMU_KIND_ACCEL, 1, 1000],
    [IMU_KIND_ACCEL, 2, 1500],
    [IMU_KIND_GYRO, 4, 2000],
    [IMU_KIND_GYRO, 5, 2500],
  ]);
  ws.send(Buffer.concat([Buffer.from([RAW_FRAME_KIND_IMU]), records]), { binary: true });
  ws.send(
    Buffer.concat([Buffer.from([RAW_FRAME_KIND_IMU]), records.subarray(0, IMU_RECORD_BYTES * 3 + 7)]),
    { binary: true },
  );
  ws.send(Buffer.from([0x77, 0x00, 0x01]), { binary: true });
  await new Promise((resolve) => setTimeout(resolve, 200));

  // Close authoritatively so the sidecar is flushed.
  ws.send(
    JSON.stringify({
      type: 'close_session',
      session_id: 'imu-capture',
      publisher_id: 'raw-forwarder',
      sequence: Number(batchAck.sequence) + 1,
    }),
  );
  await new Promise((resolve) => setTimeout(resolve, 200));
  ws.close();

  const log = readImuLog(path.join(dataDir, 'log', 'imu-capture.imu'));
  assert.equal(log.version, 1);
  // The second (torn) envelope is dropped whole: its 3 whole records never land.
  assert.deepEqual(
    log.records.map((record) => [record.kind, record.seq, record.tsUs]),
    [
      [IMU_KIND_ACCEL, 1, 1000],
      [IMU_KIND_ACCEL, 2, 1500],
      [IMU_KIND_GYRO, 4, 2000],
      [IMU_KIND_GYRO, 5, 2500],
    ],
  );
  assert.ok(Math.abs(log.records[0].z - 9.81) < 1e-4); // f32 round-trip
});

test('a raw capture rejects an unknown imu format', async (t) => {
  const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-imu2-'));
  const port = await reservePort();
  const server = await startServer(port, dataDir);
  t.after(async () => {
    await stopServer(server);
    fs.rmSync(dataDir, { recursive: true, force: true });
  });

  const ws = await connect(`ws://127.0.0.1:${port}/ws/ingest`, 'imu-ingest-2');
  const messages = messagesOf(ws);
  createSession(ws, 'imu-bad', { imu: { format: 'bmi088_v0' } });
  const error = await messages.nextJson();
  assert.equal(error.type, 'error');
  assert.match(String(error.message), /bno085_v1/);
  ws.close();
});
