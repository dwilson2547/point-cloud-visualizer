import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';

import { DeskewWorker } from '../src/deskew-worker.js';
import { deskewToCommonStart } from '../src/dual-head-join.js';
import { skipWithout } from './recordings.js';

// Deskew-only worker bridge (merged-dual pipeline): exercises the real
// pcv_kiss_icp.odom_worker 'deskew' request end-to-end — the protocol round
// trip, the gyro integration math against a hand-computable constant-rate
// rotation, the per-call offset_us override (the mechanism that lets ONE
// worker deskew BOTH sensors' clouds with their own clock offsets), and the
// coverage fallback (gyro not covering the window → applied=false, points
// echoed unchanged).

const RECORD_BYTES = 20;

function gyroRecord(tsUs: number, seq: number, rateZ: number): Buffer {
  const b = Buffer.alloc(RECORD_BYTES);
  b[0] = 2; // gyro kind
  b[1] = 0; // flags
  b.writeUInt16LE(seq & 0xffff, 2);
  b.writeUInt32LE(tsUs >>> 0, 4);
  b.writeFloatLE(0, 8);
  b.writeFloatLE(0, 12);
  b.writeFloatLE(rateZ, 16);
  return b;
}

const ROOT = path.resolve(import.meta.dirname, '..');
const PY = fs.existsSync(path.join(ROOT, 'clients/kiss-icp/.venv/bin/python'))
  ? path.join(ROOT, 'clients/kiss-icp/.venv/bin/python')
  : undefined;
const SKIP = process.env.SKIP_DUAL === '1' || skipWithout(path.join(ROOT, 'clients/kiss-icp/.venv/bin/python'));

test('deskew worker: constant-rate rotation, offset override, coverage fallback', { skip: SKIP }, async () => {
  const worker = new DeskewWorker({
    cwd: path.join(ROOT, 'clients/kiss-icp'),
    python: PY,
    yawAxis: 'z',
    sign: 1,
    offsetUs: 0,
  });
  try {
    await worker.ready();

    // 1 s of 400 Hz constant yaw at 0.5 rad/s, IMU clock starting at 1e6 µs.
    const records: Buffer[] = [];
    for (let i = 0; i < 400; i += 1) {
      records.push(gyroRecord(1_000_000 + i * 2500, i, 0.5));
    }
    worker.sendImu(Buffer.concat(records));

    // A spin entirely inside the buffer: t0=1.01e6, duration 100 ms.
    const t0Us = 1_010_000;
    const durationUs = 100_000;
    // One point at the spin start (unchanged), one at the spin end.
    // The rig rotates by R_z(ω·Δt) between the spin start and the point's
    // capture; the deskew applies exactly that rotation to the point.
    const points = new Float64Array([2, 0, 0, 2, 0, 0]);
    const timestamps = new Float64Array([0, 1]);
    const result = await worker.deskew(points, timestamps, { t0Us, durationUs, offsetUs: 0 });

    assert.equal(result.applied, true, 'deskew applied with gyro coverage');
    assert.equal(result.points.length, 6, 'all points returned');
    // Point 0 (spin start): unchanged.
    assert.ok(Math.abs(result.points[0] - 2) < 1e-4, `point 0 x unchanged, got ${result.points[0]}`);
    assert.ok(Math.abs(result.points[1]) < 1e-4, 'point 0 y unchanged');
    assert.ok(Math.abs(result.points[2]) < 1e-4, 'point 0 z unchanged');
    // Point 1 (spin end): rotated by ω·duration = 0.5 rad/s × 0.1 s = 0.05 rad.
    const angle = 0.05;
    const expectedX = 2 * Math.cos(angle);
    const expectedY = 2 * Math.sin(angle);
    assert.ok(
      Math.abs(result.points[3] - expectedX) < 1e-3 && Math.abs(result.points[4] - expectedY) < 1e-3,
      `point 1 rotated by ${angle} rad: got (${result.points[3]}, ${result.points[4]}), ` +
        `want (${expectedX.toFixed(3)}, ${expectedY.toFixed(3)})`,
    );

    // Offset override: the SAME worker, a window that only maps into coverage
    // with B's offset (t0 shifted out of the buffer; offset pulls it back in).
    const t0Shifted = 2_000_000; // 1 s after the buffer start — uncovered without the offset
    const shifted = await worker.deskew(points, timestamps, {
      t0Us: t0Shifted,
      durationUs,
      offsetUs: -990_000, // maps the window back onto 1.01e6..1.11e6 (buffer-relative 10_000..110_000)
    });
    assert.equal(shifted.applied, true, 'per-call offset override maps the window into coverage');
    assert.ok(Math.abs(shifted.points[3] - expectedX) < 1e-3, 'same correction under the shifted clock');

    // Mount override: a lidar leaning 45° about x sees the same level turn split
    // over its y and z. The head turns by `angle` about "up" = (0, √½, √½).
    const h = Math.SQRT1_2;
    const mounted = await worker.deskew(points, timestamps, {
      t0Us,
      durationUs,
      lidarFromImuXyzw: [-Math.sin(Math.PI / 8), 0, 0, Math.cos(Math.PI / 8)],
    });
    assert.equal(mounted.applied, true);
    const want = [2 * Math.cos(angle), 2 * h * Math.sin(angle), -2 * h * Math.sin(angle)];
    for (let k = 0; k < 3; k += 1) {
      assert.ok(
        Math.abs(mounted.points[3 + k] - want[k]) < 1e-3,
        `tilted mount: got ${Array.from(mounted.points.slice(3))}, want ${want}`,
      );
    }

    // Coverage fallback: a window nowhere near the buffer, no offset rescue.
    const fallback = await worker.deskew(points, timestamps, {
      t0Us: 50_000_000,
      durationUs,
      offsetUs: 0,
    });
    assert.equal(fallback.applied, false, 'uncovered window falls back');
    assert.ok(
      fallback.points[0] === 2 && fallback.points[3] === 2,
      'fallback echoes the original points',
    );
  } finally {
    worker.close();
  }
});

// The two lidars do not turn in step: their spins can start up to half a turn apart.
// While the rig turns, the same wall has to land in the same place from both.
test('two spins starting 50 ms apart agree once both are corrected to the first start', { skip: SKIP }, async () => {
  const worker = new DeskewWorker({ cwd: path.join(ROOT, 'clients/kiss-icp'), python: PY, yawAxis: 'z', sign: 1 });
  try {
    await worker.ready();
    const rate = 1.0; // rad/s
    worker.sendImu(Buffer.concat(Array.from({ length: 400 }, (_, i) => gyroRecord(1_000_000 + i * 2500, i, rate))));
    const startUs = 1_100_000;
    const durationUs = 100_000;
    // A point fixed in the room at (2, 0, 0) in the rig's frame at startUs, as each
    // lidar sees it at three moments of its own spin.
    const spinStarting = (atUs: number) => {
      const timestamps = Float64Array.from([0, 0.5, 1]);
      const points = new Float64Array(9);
      timestamps.forEach((t, i) => {
        const turned = (rate * (atUs + t * durationUs - startUs)) / 1e6;
        points[i * 3] = 2 * Math.cos(turned);
        points[i * 3 + 1] = -2 * Math.sin(turned);
      });
      return { points, timestamps, timestampUs: atUs, durationUs };
    };
    for (const delayUs of [0, 50_000]) {
      const result = await deskewToCommonStart(worker, spinStarting(startUs + delayUs), delayUs, { offsetUs: 0 });
      assert.equal(result.applied, true);
      assert.equal(result.points.length, 9, 'the marker point does not come back');
      for (let i = 0; i < 3; i += 1) {
        const off = Math.hypot(result.points[i * 3] - 2, result.points[i * 3 + 1], result.points[i * 3 + 2]);
        assert.ok(off < 2e-3, `spin starting ${delayUs} us later: point ${i} is ${(off * 1000).toFixed(1)} mm off`);
      }
    }
  } finally {
    worker.close();
  }
});
