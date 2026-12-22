import assert from 'node:assert/strict';
import test from 'node:test';

import { DEFAULT_BODY_CYLINDER, GravityEstimate, removeBody, type BodyCylinder } from '../src/body-filter.js';

// BNO085 wire records: kind, flags, seq, ts_us, x, y, z.
function records(rows: [kind: number, tsUs: number, x: number, y: number, z: number][]): Buffer {
  const b = Buffer.alloc(rows.length * 20);
  rows.forEach(([kind, ts, x, y, z], i) => {
    b[i * 20] = kind;
    b.writeUInt16LE(i, i * 20 + 2);
    b.writeUInt32LE(ts >>> 0, i * 20 + 4);
    b.writeFloatLE(x, i * 20 + 8);
    b.writeFloatLE(y, i * 20 + 12);
    b.writeFloatLE(z, i * 20 + 16);
  });
  return b;
}

const accel = (fromUs: number, n: number, a: [number, number, number], stepUs = 10_000) =>
  records(Array.from({ length: n }, (_, i) => [1, fromUs + i * stepUs, ...a] as [number, number, number, number, number]));

const close = (actual: number[], expected: number[], tol = 1e-3) =>
  actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < tol, `${actual} vs ${expected}`));

test('gravity is unknown until a time constant of accelerometer data has arrived', () => {
  const g = new GravityEstimate(1_000_000);
  g.add(accel(0, 50, [0, 0, -9.81])); // 0.49 s
  assert.equal(g.up(), null);
  g.add(accel(500_000, 60, [0, 0, -9.81]));
  close(g.up()!, [0, 0, -1]);
});

test('gyro records are not averaged in as accelerometer readings', () => {
  const g = new GravityEstimate(100_000);
  const mixed = records(
    Array.from({ length: 40 }, (_, i) => (i % 2 ? [2, i * 10_000, 0, 0, 0] : [1, i * 10_000, 9.81, 0, 0]) as [number, number, number, number, number]),
  );
  g.add(mixed);
  close(g.up()!, [1, 0, 0]);
});

test('follows a tilt, and survives the timestamp wrapping at 2^32 µs', () => {
  const g = new GravityEstimate(200_000);
  const start = 2 ** 32 - 300_000;
  g.add(accel(start, 100, [0, 0, 9.81])); // crosses the wrap after 30 records
  close(g.up()!, [0, 0, 1]);
  const s = Math.sin(0.2), c = Math.cos(0.2);
  g.add(accel((start + 1_000_000) % 2 ** 32, 300, [9.81 * s, 0, 9.81 * c]));
  close(g.up()!, [s, 0, c]);
});

test('a gap in the stream restarts the estimate instead of blending across it', () => {
  const g = new GravityEstimate(200_000);
  g.add(accel(0, 100, [0, 0, 9.81]));
  g.add(accel(5_000_000, 5, [9.81, 0, 0]));
  assert.equal(g.up(), null); // warming up again
  g.add(accel(5_050_000, 30, [9.81, 0, 0]));
  close(g.up()!, [1, 0, 0]);
});

test('no up while the reading is far from 1 g (free fall)', () => {
  const g = new GravityEstimate(100_000);
  g.add(accel(0, 50, [0, 0, 0.5]));
  assert.equal(g.up(), null);
});

const body: BodyCylinder = { axisPointM: [0.6, 0, 0], radiusM: 0.3, bottomM: -1.5, topM: 0.6 };
const cut = (pts: number[][], up: [number, number, number] = [0, 0, 1], b = body) => {
  const flat = Float64Array.from(pts.flat());
  const times = Float64Array.from(pts.map((_, i) => i / 10));
  return removeBody(flat, times, up, b);
};

test('drops points inside the cylinder from feet to head, keeps the rest with their timestamps', () => {
  const r = cut([
    [0.6, 0.1, 0.4], // head
    [0.5, -0.1, -0.5], // torso
    [0.7, 0.0, -1.4], // foot
    [0.6, 0.0, 0.7], // above the head: ceiling
    [0.6, 0.0, -1.6], // below the floor
    [0.6, 0.35, 0.0], // just outside the radius: wall beside the operator
    [-2, 0, 0], // the room ahead
  ]);
  assert.equal(r.removed, 3);
  assert.deepEqual([...r.points], [0.6, 0, 0.7, 0.6, 0, -1.6, 0.6, 0.35, 0, -2, 0, 0]);
  assert.deepEqual([...r.timestamps], [0.3, 0.4, 0.5, 0.6]);
});

test('the cylinder stands along up when the rig is tilted, not along the rig', () => {
  // Rig rolled 20° about y: up in rig axes leans towards -x.
  const a = (20 * Math.PI) / 180;
  const up: [number, number, number] = [-Math.sin(a), 0, Math.cos(a)];
  // A foot 1.3 m straight below the operator's head line, in rig axes.
  const axis = [0.6, 0, 0];
  const h = axis[0] * up[0];
  const foot = [0, 1, 2].map((i) => axis[i] - h * up[i] - 1.3 * up[i]);
  // The same point under the rig-axis cylinder (no tilt correction) sits 0.44 m off the line.
  assert.ok(Math.hypot(foot[0] - 0.6, foot[1]) > body.radiusM);
  assert.equal(cut([foot], up).removed, 1);
  assert.equal(cut([foot], [0, 0, 1]).removed, 0);
});

test('returns the same arrays when nothing is inside', () => {
  const pts = Float64Array.from([5, 5, 0]);
  const times = Float64Array.from([0]);
  const r = removeBody(pts, times, [0, 0, 1], DEFAULT_BODY_CYLINDER);
  assert.equal(r.removed, 0);
  assert.equal(r.points, pts);
  assert.equal(r.timestamps, times);
});

test('an empty cloud passes through', () => {
  const r = removeBody(new Float64Array(0), new Float64Array(0), [0, 0, 1], DEFAULT_BODY_CYLINDER);
  assert.equal(r.removed, 0);
  assert.equal(r.points.length, 0);
});

test('a repeated or reordered record is skipped, not taken for a 71-minute gap', () => {
  const g = new GravityEstimate(100_000);
  g.add(accel(1_000_000, 30, [0, 0, 9.81]));
  const before = g.up()!;
  g.add(records([[1, 1_150_000, 9.81, 0, 0]])); // behind the last (1,290,000)
  assert.deepEqual(g.up(), before);
});

test('the gyro turns the estimate between accelerometer samples', () => {
  const g = new GravityEstimate(1_000_000);
  g.add(accel(0, 200, [0, 0, 9.81])); // 2 s level
  // Roll at 1 rad/s about x for 0.3 s, with no accelerometer samples in between.
  g.add(records(Array.from({ length: 31 }, (_, i) => [2, 2_000_000 + i * 10_000, 1, 0, 0] as [number, number, number, number, number])));
  // A fixed up turns by -0.3 rad about x in body axes: (0, sin 0.3, cos 0.3).
  close(g.up()!, [0, Math.sin(0.3), Math.cos(0.3)], 0.01);
});
