import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';

import {
  MEASURED_DUAL_HEAD_AB,
  NOMINAL_A_FROM_IMU_XYZW,
  NOMINAL_DUAL_HEAD_AB,
  bFromImu,
  extrinsicMatrix,
  loadExtrinsics,
  quaternionToMatrix,
  transformInto,
  type DualHeadExtrinsics,
  type Quaternion,
} from '../src/dual-head-extrinsics.js';
import type { TimedSpin } from '../scripts/replay-merged-dual.js';
import { collectSpins, pairSpins } from '../scripts/replay-merged-dual.js';
import { readRawJournal } from '../src/raw-journal.js';

type Vec = [number, number, number];

const rotate = (q: Quaternion, v: Vec): Vec => {
  const r = quaternionToMatrix(q);
  return [0, 3, 6].map((i) => r[i] * v[0] + r[i + 1] * v[1] + r[i + 2] * v[2]) as Vec;
};

const closeTo = (got: ArrayLike<number>, want: number[], tolerance: number, label: string): void =>
  assert.ok(
    want.every((v, i) => Math.abs(got[i] - v) <= tolerance),
    `${label}: got ${Array.from(got)}, want ${want}`,
  );

// Angle between two rotations, degrees.
const angleBetween = (a: Quaternion, b: Quaternion): number => {
  const dot = a.reduce((sum, v, i) => sum + v * b[i], 0) / (Math.hypot(...a) * Math.hypot(...b));
  return (2 * Math.acos(Math.min(1, Math.abs(dot))) * 180) / Math.PI;
};

test('nominal: 90 degrees about the sensor x axis, offset along both spin axes', () => {
  const { rotation_xyzw: q, translation_m: t } = NOMINAL_DUAL_HEAD_AB;
  closeTo(rotate(q, [1, 0, 0]), [1, 0, 0], 1e-9, 'the hinge is x');
  closeTo(rotate(q, [0, 1, 0]), [0, 0, -1], 1e-9, 'y_B -> -z_A');
  closeTo(rotate(q, [0, 0, 1]), [0, 1, 0], 1e-9, 'z_B -> y_A');
  assert.equal(t[0], 0, 'no offset along the hinge');
  assert.ok(Math.abs(Math.hypot(...t) - 0.141351) < 1e-4, 'CAD origin separation 141.351 mm');
  // Both origins sit the same distance out along their own spin axis from a
  // shared apex: t = h (z_B - z_A).
  const zB = rotate(q, [0, 0, 1]);
  closeTo(t, [0.09998 * zB[0], 0.09998 * zB[1], 0.09998 * (zB[2] - 1)], 1e-9, 'symmetric about the bisector');
});

test('the measured extrinsic is a small bolt-and-print correction to the nominal', () => {
  const degrees = angleBetween(MEASURED_DUAL_HEAD_AB.rotation_xyzw, NOMINAL_DUAL_HEAD_AB.rotation_xyzw);
  assert.ok(degrees < 3, `measured rotation is ${degrees.toFixed(2)} deg from nominal`);
  closeTo(MEASURED_DUAL_HEAD_AB.translation_m, NOMINAL_DUAL_HEAD_AB.translation_m, 0.02, 'translation');
});

test('IMU mounts: a level IMU sees both lidars leaning 45 degrees, opposite ways', () => {
  const half = Math.SQRT1_2;
  const up: Vec = [0, 0, 1];
  closeTo(rotate(NOMINAL_A_FROM_IMU_XYZW, up), [0, half, half], 1e-9, 'up in A');
  const b = bFromImu(NOMINAL_DUAL_HEAD_AB, NOMINAL_A_FROM_IMU_XYZW);
  closeTo(rotate(b, up), [0, -half, half], 1e-9, 'up in B');
  // Going IMU -> B -> A must equal IMU -> A for any extrinsic.
  const measuredB = bFromImu(MEASURED_DUAL_HEAD_AB, NOMINAL_A_FROM_IMU_XYZW);
  for (const v of [[1, 0, 0], [0, 1, 0], [0.2, -0.5, 0.7]] as Vec[]) {
    closeTo(
      rotate(MEASURED_DUAL_HEAD_AB.rotation_xyzw, rotate(measuredB, v)),
      rotate(NOMINAL_A_FROM_IMU_XYZW, v),
      1e-4,
      'mounts compose through the extrinsic',
    );
  }
});

test('transformInto maps B into A and leaves the rest of the buffer alone', () => {
  const m = extrinsicMatrix(NOMINAL_DUAL_HEAD_AB);
  const merged = new Float64Array(9);
  merged[0] = 42;
  transformInto(m, new Float64Array([0, 0, 0, 0, 0, 1]), merged, 3);
  assert.equal(merged[0], 42, 'A-side prefix untouched');
  closeTo(merged.subarray(3, 6), [0, 0.09998, -0.09998], 1e-9, "B's origin lands at t_AB");
  closeTo(merged.subarray(6, 9), [0, 1.09998, -0.09998], 1e-9, "1 m up B's spin axis is 1 m along y_A");
});

test('loadExtrinsics reads a calibration file and refuses one without the rotation', () => {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-extrinsic-'));
  try {
    const good = path.join(dir, 'good.json');
    // The shape pcv_align.dual_calibrate --json-out writes (extra keys included).
    fs.writeFileSync(good, JSON.stringify({ ...MEASURED_DUAL_HEAD_AB, map_fitness: 0.9, clean_windows: 10 }));
    assert.ok(angleBetween(loadExtrinsics(good).rotation_xyzw, MEASURED_DUAL_HEAD_AB.rotation_xyzw) < 0.01);
    const old = path.join(dir, 'old.json');
    fs.writeFileSync(old, JSON.stringify({ x_ab: { translation_m: [0, 0, 0], rotation: [] } }));
    assert.throws(() => loadExtrinsics(old), /rotation_xyzw/);
  } finally {
    fs.rmSync(dir, { recursive: true, force: true });
  }
});

// The one check that can tell which sensor axis the hinge is on: two lidars on one
// rigid head must measure the same walls. Take B's points, move them into A's frame,
// and compare each range with what A itself measured in that direction.
const LOG_DIR = path.resolve(import.meta.dirname, '..', 'data', 'log');
const WALK = (sensor: string): string => path.join(LOG_DIR, `dual-room-walk4-2026-12-14-${sensor}.raw`);
const NO_WALK = process.env.SKIP_DUAL === '1' || !fs.existsSync(WALK('a')) || !fs.existsSync(WALK('b'));

const AZIMUTHS = 900;
const direction = (x: number, y: number, z: number): { range: number; az: number; beam: number } => {
  const range = Math.hypot(x, y, z);
  return {
    range,
    az: Math.floor(((Math.atan2(y, x) / (2 * Math.PI) + 1) % 1) * AZIMUTHS) % AZIMUTHS,
    beam: ((Math.asin(z / range) * 180) / Math.PI + 15) / 2, // 16 beams, 2 deg apart from -15
  };
};

function agreement(pairs: { a: TimedSpin; b: TimedSpin | null }[], extrinsic: DualHeadExtrinsics) {
  const m = extrinsicMatrix(extrinsic);
  let compared = 0;
  let agreed = 0;
  for (const { a, b } of pairs) {
    if (!b) continue;
    const image = new Float64Array(AZIMUTHS * 16);
    const pa = a.spin.points;
    for (let i = 0; i < pa.length; i += 3) {
      const d = direction(pa[i], pa[i + 1], pa[i + 2]);
      image[d.az * 16 + Math.round(d.beam)] = d.range;
    }
    const pb = new Float64Array(b.spin.points.length);
    transformInto(m, b.spin.points, pb, 0);
    for (let i = 0; i < pb.length; i += 3) {
      const d = direction(pb[i], pb[i + 1], pb[i + 2]);
      if (d.range < 0.6 || d.beam < 0 || d.beam > 15) continue;
      const low = Math.min(14, Math.floor(d.beam));
      const r0 = image[d.az * 16 + low];
      const r1 = image[d.az * 16 + low + 1];
      // Skip empty cells and depth edges, where interpolating means nothing.
      if (!r0 || !r1 || Math.abs(r0 - r1) > 0.15 * Math.min(r0, r1) + 0.05) continue;
      const w = d.beam - low;
      const expected = 1 / ((1 - w) / r0 + w / r1);
      compared += 1;
      if (Math.abs(d.range - expected) < 0.03 + 0.01 * expected) agreed += 1;
    }
  }
  return { compared, fraction: compared ? agreed / compared : 0 };
}

test('on a real walk the two lidars agree under the frozen extrinsic, and only there', { skip: NO_WALK }, () => {
  const journalA = readRawJournal(WALK('a'));
  // 110 s in, the rig is moving and every candidate axis has plenty of overlap to
  // be judged on; earlier, parked, part of each belt is blank.
  const start = journalA.frames[0].wallUs + 110e6;
  const a = collectSpins(journalA, 'A', start, start + 20e6, 1000);
  const b = collectSpins(readRawJournal(WALK('b')), 'B', start, start + 20e6, 1000);
  const pairs = pairSpins(a.spins, b.spins).filter((_, i) => i % 5 === 0);

  const measured = agreement(pairs, MEASURED_DUAL_HEAD_AB);
  const nominal = agreement(pairs, NOMINAL_DUAL_HEAD_AB);
  // The hinge on y instead of x: same CAD numbers, wrong head (shipped until 0.9.18).
  const wrongAxis = agreement(pairs, {
    rotation_xyzw: [0, -Math.SQRT1_2, 0, Math.SQRT1_2],
    translation_m: [-0.09998, 0, -0.09998],
  });
  const show = (r: typeof measured): string => `${r.fraction.toFixed(3)} of ${r.compared}`;
  const label = `measured ${show(measured)}, nominal ${show(nominal)}, hinge on y ${show(wrongAxis)}`;
  console.log(`dual-head agreement: ${label}`);
  for (const r of [measured, nominal, wrongAxis]) assert.ok(r.compared > 50_000, label);
  assert.ok(measured.fraction > 0.7, label);
  assert.ok(measured.fraction > nominal.fraction, label);
  assert.ok(wrongAxis.fraction < 0.2, label);
});

test('pairSpins consumes each B spin once and picks the best overlap', () => {
  const mk = (start: number, dur: number): TimedSpin =>
    ({ spin: {} as never, wallStartUs: start, wallEndUs: start + dur });
  // A and B at a phase offset; each B spin overlaps two A spins — the better
  // overlap wins it and the other A spin falls back to A-only.
  const a = [mk(0, 100_000), mk(100_000, 100_000), mk(200_000, 100_000)];
  const b = [mk(50_000, 100_000), mk(150_000, 100_000), mk(250_000, 100_000)];
  const pairs = pairSpins(a, b);
  assert.equal(pairs.length, 3);
  const used = pairs.map((p) => p.b).filter((s) => s !== null);
  assert.equal(used.length, 3, 'every A spin found a partner');
  // Each B spin consumed at most once.
  const ids = new Set(used.map((s) => s!.wallStartUs));
  assert.equal(ids.size, 3, 'no B spin consumed twice');
  // Best-overlap check: A[0] (0-100ms) overlaps B[0] (50-150ms) by 50 ms and
  // nothing else, so it must take B[0].
  assert.equal(pairs[0].b!.wallStartUs, 50_000);
  // A far-future A spin with no overlapping B spin gets null (A-only pass).
  const pairs2 = pairSpins([mk(0, 100_000), mk(10_000_000, 100_000)], [mk(50_000, 100_000)]);
  assert.equal(pairs2[0].b!.wallStartUs, 50_000);
  assert.equal(pairs2[1].b, null, 'non-overlapping A spin falls back to A-only');
});
