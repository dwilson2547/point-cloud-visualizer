import assert from 'node:assert/strict';
import test from 'node:test';

import {
  NOMINAL_DUAL_HEAD_AB,
  extrinsicMatrix,
  quaternionToMatrix,
  transformInto,
} from '../src/dual-head-extrinsics.js';
import type { TimedSpin } from '../scripts/replay-merged-dual.js';
import { pairSpins } from '../scripts/replay-merged-dual.js';

// The merged-dual pipeline's frozen extrinsic: p_A = R_AB · p_B + t_AB with
// R_AB = Ry(-90°) and t_AB = (-99.98, 0, -99.98) mm (docs/dual-vlp16-head.md).
// These tests pin the math and the CAD-derived constants so a refactor of the
// transform code cannot silently flip a rotation sign or lose a translation.

test('Ry(-90°) quaternion maps axes exactly and preserves handedness', () => {
  const r = quaternionToMatrix(NOMINAL_DUAL_HEAD_AB.rotation_xyzw);
  // Ry(-90°): B's x̂ → A's ẑ, B's ẑ → A's -x̂, ŷ unchanged.
  const apply = (v: [number, number, number]): [number, number, number] => [
    r[0] * v[0] + r[1] * v[1] + r[2] * v[2],
    r[3] * v[0] + r[4] * v[1] + r[5] * v[2],
    r[6] * v[0] + r[7] * v[1] + r[8] * v[2],
  ];
  const close = (a: [number, number, number], b: [number, number, number]) =>
    a.every((v, i) => Math.abs(v - b[i]) < 1e-9);
  assert.ok(close(apply([1, 0, 0]), [0, 0, 1]), 'x_B -> z_A');
  assert.ok(close(apply([0, 1, 0]), [0, 1, 0]), 'y_B -> y_A (hinge axis invariant)');
  assert.ok(close(apply([0, 0, 1]), [-1, 0, 0]), 'z_B -> -x_A');
  // Determinant +1: a rotation, not a reflection (the chirality lesson).
  const det =
    r[0] * (r[4] * r[8] - r[5] * r[7]) - r[1] * (r[3] * r[8] - r[5] * r[6]) + r[2] * (r[3] * r[7] - r[4] * r[6]);
  assert.ok(Math.abs(det - 1) < 1e-9, `determinant 1, got ${det}`);
});

test('nominal translation matches the CAD measurements', () => {
  const [tx, ty, tz] = NOMINAL_DUAL_HEAD_AB.translation_m;
  assert.equal(ty, 0, 'pure bisector offset: no component along the hinge axis');
  assert.ok(Math.abs(tx - tz) < 1e-12, 'symmetric 45° bisector');
  // |t| = 141.351 mm, the CAD-measured origin separation.
  assert.ok(Math.abs(Math.hypot(tx, ty, tz) - 0.141351) < 1e-4, 'origin separation 141.351 mm');
  // Each component is 99.98 mm (62.24 mm side + 37.7 mm base→origin height).
  assert.ok(Math.abs(Math.abs(tx) - 0.09998) < 1e-6, '99.98 mm per side');
});

test('transformInto maps B origin to t_AB and rotates a scan point correctly', () => {
  const m = extrinsicMatrix(NOMINAL_DUAL_HEAD_AB);
  const out = new Float64Array(3);
  const close = (label: string, got: number[], want: number[]) =>
    assert.ok(got.every((v, i) => Math.abs(v - want[i]) < 1e-9), `${label}: got ${got}, want ${want}`);

  // B's own origin must land exactly at t_AB in A's frame.
  transformInto(m, new Float64Array([0, 0, 0]), out, 0);
  close('origin', [...out], [-0.09998, 0, -0.09998]);

  // A point 1 m along B's x̂: R·x̂ = ẑ, so expect t + (0, 0, 1).
  transformInto(m, new Float64Array([1, 0, 0]), out, 0);
  close('unit x', [...out], [-0.09998, 0, 0.90002]);

  // Batch: appending into a merged buffer at an offset must not clobber the
  // A-side prefix — the merged-cloud construction relies on this.
  const merged = new Float64Array(6);
  merged[0] = 42;
  transformInto(m, new Float64Array([1, 0, 0]), merged, 3);
  assert.equal(merged[0], 42, 'A-side prefix untouched');
  close('offset write', [...merged.subarray(3)], [-0.09998, 0, 0.90002]);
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
