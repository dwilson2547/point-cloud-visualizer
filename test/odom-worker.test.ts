import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import test, { type TestContext } from 'node:test';

import { OdomWorker, type OdomPoseResult } from '../src/odom-worker.js';

// The bridge to the real odometry worker.

const cwd = path.resolve(import.meta.dirname, '../clients/kiss-icp');
const python = path.join(cwd, '.venv/bin/python');
const skip = !fs.existsSync(python) && 'needs the Python workers';

// The walls of a 6 x 8 x 3 m room, seen from x metres off its middle.
function room(x: number, scale = 1): Float64Array {
  const points: number[] = [];
  for (let u = -1; u <= 1; u += 0.04) {
    for (let v = -1; v <= 1; v += 0.04) {
      for (const side of [-1, 1]) {
        points.push(3 * side - x, 4 * u, 1.5 * v, 3 * u - x, 4 * side, 1.5 * v, 3 * u - x, 4 * v, 1.5 * side);
      }
    }
  }
  return Float64Array.from(points, (p) => p * scale);
}

async function register(t: TestContext, clouds: Float64Array[]): Promise<OdomPoseResult[]> {
  const worker = new OdomWorker([python, '-m', 'pcv_kiss_icp.odom_worker'], {
    cwd,
    minRange: 0.5,
    maxRange: 100,
    noKissDeskew: true,
  });
  t.after(() => worker.close());
  await worker.ready();
  const all = Promise.all(clouds.map((points) => worker.registerSpin(points, new Float64Array(points.length / 3))));
  const late = new Promise<never>((_, reject) => setTimeout(() => reject(new Error('no answer')), 20_000).unref());
  return Promise.race([all, late]);
}

test('a spin with every point out of range is answered, and the next one too', { skip }, async (t) => {
  const results = await register(t, [room(0), room(0, 0.01), room(0.05)]);
  assert.equal(results[1].deskewed.length, 0);
  assert.ok(Math.abs(results[2].translationM[0] - 0.05) < 0.02, `${results[2].translationM}`);
});
