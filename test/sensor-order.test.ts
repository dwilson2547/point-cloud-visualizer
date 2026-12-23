import assert from 'node:assert/strict';
import test from 'node:test';

import { encodeImuRecord } from '../src/imu-log.js';
import { inSensorOrder } from '../src/sensor-order.js';

const HOUR_US = 3_600_000_000;

function packets(count: number, fromUs = 5_000_000, stepUs = 1_327): { payload: Buffer; wallUs: number }[] {
  return Array.from({ length: count }, (_, i) => {
    const payload = Buffer.alloc(1206);
    payload.writeUInt32LE((fromUs + i * stepUs) % HOUR_US, 1200);
    return { payload, wallUs: 1e15 + i * 1_000 };
  });
}
const arrive = <T extends { wallUs: number }>(frames: T[]): T[] => frames.map((f, i) => ({ ...f, wallUs: 1e15 + i * 1_000 }));
const clocks = (frames: { payload: Buffer }[]): number[] => frames.map((f) => f.payload.readUInt32LE(1200));

test('a recording in order is left as it is', () => {
  const frames = packets(500);
  const result = inSensorOrder(frames, false);
  assert.equal(result.frames, frames);
  assert.equal(result.moved + result.repeated, 0);
});

test('live packets that overtook resent ones go back in their place, also across the hour', () => {
  for (const fromUs of [5_000_000, HOUR_US - 400_000]) {
    const p = packets(1_000, fromUs);
    // The pattern of walk-2026-12-23-112457-b: resent and live stretches by turns.
    const shuffled = [
      ...p.slice(0, 300), ...p.slice(500, 520), ...p.slice(300, 400), ...p.slice(520, 560),
      ...p.slice(400, 450), ...p.slice(560, 600), ...p.slice(450, 500), ...p.slice(600),
    ];
    const result = inSensorOrder(arrive(shuffled), false);
    assert.deepEqual(clocks(result.frames), clocks(p));
    assert.ok(result.moved > 0);
    assert.ok(result.frames.every((f, i) => i === 0 || f.wallUs > result.frames[i - 1].wallUs));
  }
});

test('a stretch that was sent twice is kept once', () => {
  const p = packets(600);
  const result = inSensorOrder(arrive([...p.slice(0, 400), ...p.slice(200)]), false);
  assert.deepEqual(clocks(result.frames), clocks(p));
  assert.equal(result.repeated, 200);
});

test('a lidar that restarted is not mixed into what it sent before', () => {
  const before = packets(400, 5_000_000);
  for (const fromUs of [1_000, 5_100_300]) {
    const frames = arrive([...before, ...packets(400, fromUs)]);
    const result = inSensorOrder(frames, false);
    assert.equal(result.moved + result.repeated, 0);
    assert.deepEqual(clocks(result.frames), clocks(frames));
  }
});

test('IMU records are put back too, and by their numbers when their clock and count wrap', () => {
  const imu = Array.from({ length: 300 }, (_, i) => {
    const payload = Buffer.alloc(1 + 2 * 20);
    payload[0] = 2;
    for (const k of [0, 1]) {
      const n = 2 * i + k;
      encodeImuRecord({ kind: 2, flags: 0, seq: (65_400 + n) & 0xffff, tsUs: (2 ** 32 - 200_000 + n * 2_200) % 2 ** 32, x: n, y: 0, z: 0 }, payload, 1 + k * 20);
    }
    return { payload, wallUs: 0 };
  });
  const lidar = packets(300).map((f) => ({ ...f, payload: Buffer.concat([Buffer.from([1]), f.payload]) }));
  const frames = imu.flatMap((f, i) => [f, lidar[i]]);
  const shuffled = arrive([...frames.slice(0, 200), ...frames.slice(300, 340), ...frames.slice(200, 300), ...frames.slice(300)]);
  const result = inSensorOrder(shuffled, true);
  const xs = result.frames.filter((f) => f.payload[0] === 2).map((f) => f.payload.readFloatLE(1 + 8));
  assert.deepEqual(xs, imu.map((_, i) => 2 * i));
  assert.equal(result.frames.length, 600);
  assert.equal(result.repeated, 40);
});

test('IMU blocks in which records start anywhere are left as they came', () => {
  const stream = Buffer.alloc(400 * 20);
  for (let n = 0; n < 400; n += 1) encodeImuRecord({ kind: 1 + (n % 2), flags: 0, seq: n, tsUs: 1e6 + n * 2_200, x: n, y: 1, z: 9.8 }, stream, n * 20);
  const frames = arrive(
    Array.from({ length: 199 }, (_, i) => ({ payload: Buffer.concat([Buffer.from([2]), stream.subarray(7 + i * 40, 7 + (i + 1) * 40)]), wallUs: 0 })),
  );
  assert.equal(inSensorOrder(frames, true).frames, frames);
});
