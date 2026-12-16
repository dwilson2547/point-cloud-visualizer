import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';

import { connect, messagesOf, reservePort, startServer, stopServer } from './helpers.js';
import { IMU_KIND_GYRO, encodeImuRecord } from '../src/imu-log.js';
import { IMU_RECORD_BYTES, RAW_FRAME_KIND_IMU, RAW_FRAME_KIND_PACKET } from '../src/protocol.js';

// IMU-assisted deskew plumbing: the fusion config reaches the worker's init message,
// gyro records are forwarded as "imu" pipe messages, and spins carry their
// sensor-clock window (t0_us/duration_us) so the worker can integrate gyro across
// the spin. Uses the recording stub worker; the deskew math itself is validated
// against the real Python worker (clients/kiss-icp/pcv_kiss_icp/deskew.py).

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

function gyroRecords(count: number): Buffer {
  const buffer = Buffer.alloc(count * IMU_RECORD_BYTES);
  for (let index = 0; index < count; index += 1) {
    encodeImuRecord(
      { kind: IMU_KIND_GYRO, flags: 0, seq: index, tsUs: 1_000 + index * 2_500, x: 0, y: 0, z: 0.52 },
      buffer,
      index * IMU_RECORD_BYTES,
    );
  }
  return buffer;
}

function createSession(
  ws: { send: (data: string) => void },
  rawCapture: Record<string, unknown>,
): void {
  const { odometry, ...rest } = rawCapture;
  ws.send(
    JSON.stringify({
      type: 'create_session',
      protocol_version: 1,
      session_id: 'imu-deskew',
      publisher_id: 'raw-forwarder',
      started_at: '2026-12-13T00:00:00Z',
      frame_id: 'raw',
      units: 'meters',
      raw_capture: {
        sensor: 'vlp16',
        calibration: wireCalibration(),
        odometry: {
          minimum_points: 100,
          worker_command: [process.execPath, 'test/fixtures/stub-odom-worker-recording.mjs'],
          worker_cwd: process.cwd(),
          ...(odometry as Record<string, unknown> | undefined),
        },
        ...rest,
      },
    }),
  );
}

test('imu_deskew without an imu stream is rejected at session creation', async (t) => {
  const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-deskew-'));
  const port = await reservePort();
  const server = await startServer(port, dataDir);
  t.after(async () => {
    await stopServer(server);
    fs.rmSync(dataDir, { recursive: true, force: true });
  });

  const ws = await connect(`ws://127.0.0.1:${port}/ws/ingest`, 'imu-deskew-reject');
  const messages = messagesOf(ws);
  createSession(ws, { odometry: { imu_deskew: { yaw_axis: 'z', sign: 1, offset_us: 0 } } });
  const error = await messages.nextJson();
  assert.equal(error.type, 'error');
  assert.match(String(error.message), /imu_deskew requires raw_capture\.imu/);
});

test('a mount rotation that is not a unit quaternion is rejected at session creation', async (t) => {
  const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-deskew-'));
  const port = await reservePort();
  const server = await startServer(port, dataDir);
  t.after(async () => {
    await stopServer(server);
    fs.rmSync(dataDir, { recursive: true, force: true });
  });

  const ws = await connect(`ws://127.0.0.1:${port}/ws/ingest`, 'imu-mount-reject');
  const messages = messagesOf(ws);
  createSession(ws, { imu: { format: 'bno085_v1', lidar_from_imu_xyzw: [45, 0, 0] } });
  const error = await messages.nextJson();
  assert.equal(error.type, 'error');
  assert.match(String(error.message), /lidar_from_imu_xyzw must be a unit quaternion/);
});

test('a deskew-configured capture forwards gyro records and spin timing to the worker', async (t) => {
  const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-deskew-'));
  const stubLog = path.join(dataDir, 'stub-log.jsonl');
  const previousLogEnv = process.env.PCV_ODOM_STUB_LOG;
  process.env.PCV_ODOM_STUB_LOG = stubLog;
  const port = await reservePort();
  const server = await startServer(port, dataDir);
  t.after(async () => {
    await stopServer(server);
    if (previousLogEnv === undefined) {
      delete process.env.PCV_ODOM_STUB_LOG;
    } else {
      process.env.PCV_ODOM_STUB_LOG = previousLogEnv;
    }
    fs.rmSync(dataDir, { recursive: true, force: true });
  });

  const ws = await connect(`ws://127.0.0.1:${port}/ws/ingest`, 'imu-deskew');
  const messages = messagesOf(ws);
  createSession(ws, {
    imu: { format: 'bno085_v1', lidar_from_imu_xyzw: [-0.6, 0, 0, 0.8] },
    odometry: {
      imu_deskew: { yaw_axis: 'z', sign: -1, offset_us: -8_760_000 },
      imu_gravity: { time_constant_ms: 800 },
    },
  });
  const ack = await messages.nextJson();
  assert.equal(ack.type, 'session_ack');

  // Gyro records first (they precede the packets that complete the spin on the wire).
  ws.send(Buffer.concat([Buffer.from([RAW_FRAME_KIND_IMU]), gyroRecords(3)]), { binary: true });
  // Then one revolution of tagged packets.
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

  const events = fs
    .readFileSync(stubLog, 'utf8')
    .trim()
    .split('\n')
    .map((line) => JSON.parse(line) as Record<string, unknown>);
  const init = events.find((event) => event.event === 'init');
  assert.ok(init, 'worker saw an init message');
  // bias_tau_ms defaults on (the measured rig bias is real hardware truth); an
  // explicit config value would flow through the same path.
  assert.deepEqual(init.imu, { yaw_axis: 'z', sign: -1, offset_us: -8_760_000, bias_tau_ms: 10_000 });
  assert.deepEqual(init.imu_gravity, { tau_ms: 800 });
  assert.deepEqual(init.lidar_from_imu_xyzw, [-0.6, 0, 0, 0.8], 'mount rotation reaches the worker');

  const imu = events.find((event) => event.event === 'imu');
  assert.ok(imu, 'worker saw an imu message');
  assert.equal(imu.n, 3);
  assert.equal(imu.bytes, 3 * IMU_RECORD_BYTES);

  const spin = events.find((event) => event.event === 'spin');
  assert.ok(spin, 'worker saw a spin message');
  assert.equal(spin.n, 5 * 384);
  assert.equal(typeof spin.t0_us, 'number');
  assert.ok((spin.t0_us as number) > 0);
  assert.equal(typeof spin.duration_us, 'number');
  assert.ok((spin.duration_us as number) > 0);
});
