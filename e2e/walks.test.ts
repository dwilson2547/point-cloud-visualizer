// Real recordings the whole way through both pipelines, held to what they scored before.
//
//   npm run e2e         every test with a recording, and the two short walks at the settings the commands use
//   npm run e2e:full    every walk, engine and voxel size
//
// A missing recording is a failure here, never a skip.

import assert from 'node:assert/strict';
import test from 'node:test';

import { DEFAULT_CALIBRATION, calibrationNamed } from '../src/head-calibration.js';
import { recordingFile } from '../src/recordings.js';
import { skipWithout } from '../test/recordings.js';
import { BASELINES, faults, type Baseline } from './limits.js';
import { PYTHON_KISS, PYTHON_RKO, recordingFor, runWalk, type Score } from './run-walk.js';

const FULL = process.env.PCV_E2E_FULL === '1';
// The other calibration gets one walk here; all of it is in the full run.
const inShortRun = (b: Baseline): boolean => b.walk !== 'house' && isDefault(b) && (b.calibration === undefined || b.walk === 'walk1');
const isDefault = (b: Baseline): boolean => b.voxel === (b.engine === 'kiss' ? 0.25 : 0.1);

for (const base of BASELINES.filter((b) => FULL || inShortRun(b))) {
  test(`${base.walk}, ${base.engine === 'kiss' ? 'join-walk' : 'rko-walk'}, ${base.voxel} m${base.calibration ? `, ${base.calibration}` : ''}`, async (t) => {
    const recording = recordingFor(base.walk);
    skipWithout(recordingFile(recording, 'a'), recordingFile(recording, 'b'), PYTHON_KISS, PYTHON_RKO);
    const score = await runWalk(base.walk, base.engine, base.voxel, base.calibration ? calibrationNamed(base.calibration) : DEFAULT_CALIBRATION);
    t.diagnostic(JSON.stringify(score));
    assert.deepEqual(faults(score, base), []);
  });
}

test('the limits catch what they are there for', () => {
  const base = BASELINES.find((b) => b.walk === 'house' && b.engine === 'kiss' && b.voxel === 0.25)!;
  const good: Score = {
    ...base, stored: base.spins, seconds: 1, jitter_mm: 7, match_share: 0.7, rest_wander_m: 0.02,
    return_error_m: base.return_error_m!, return_error_deg: base.return_error_deg!, true_end_to_start_m: base.end_m!,
  };
  assert.deepEqual(faults(good, base), []);
  const caught = (change: Partial<Score>): string => faults({ ...good, ...change }, base).join('; ');
  assert.match(caught({ stored: base.spins - 1 }), /stored by the server/);
  assert.match(caught({ bodyPointsRemoved: 0 }), /operator/);
  assert.match(caught({ heading_deg: base.heading_deg + 6 }), /heading/); // the slip both engines are prone to
  assert.match(caught({ return_error_m: 0.24 }), /return error/);
  assert.match(caught({ return_error_m: null }), /return error missing/);
  assert.match(caught({ wall_mm: 1.1 * base.wall_mm }), /wall/);
  assert.match(caught({ wall_mm: NaN }), /wall/);
});
