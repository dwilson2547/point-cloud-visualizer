import assert from 'node:assert/strict';
import test from 'node:test';

import { findWalks, parseRequest, plan, type SessionInfo } from '../scripts/join-walk.js';
import type { Lidar } from '../src/recordings.js';

const NOW = Date.parse('2026-12-21T12:00:00Z');
const session = (sessionId: string, closed = true, ageS = 3600, pointBatches = 100): SessionInfo => ({
  sessionId,
  closed,
  lastSeenAt: new Date(NOW - ageS * 1000).toISOString(),
  pointBatches,
});
const recordings = new Map<string, Lidar[]>([
  ['walk-2026-12-21-1000', ['a', 'b']],
  ['walk-2026-12-20-0900', ['a', 'b']],
  ['walk-2026-12-22-1100', ['a']], // no B
  ['walk1-test', ['a', 'b']], // sorts after the real walks
]);
const run = (argv: string[], sessions: SessionInfo[]) =>
  plan(parseRequest(argv), findWalks(recordings, sessions), sessions, NOW);
const refusal = (argv: string[], sessions: SessionInfo[]) => {
  const result = run(argv, sessions);
  assert.ok('refuse' in result, JSON.stringify(result));
  return result.refuse;
};
const output = (argv: string[], sessions: SessionInfo[]) => {
  const result = run(argv, sessions);
  assert.ok(!('refuse' in result), JSON.stringify(result));
  return result.outputId;
};

test('takes the newest walk that both lidars recorded', () => {
  assert.equal(output([], []), 'walk-2026-12-21-1000-joined');
  assert.equal(output(['0900'], []), 'walk-2026-12-20-0900-joined');
  assert.equal(output(['walk1'], []), 'walk1-test-joined'); // others only by name
});

test('expects as many spins as the lidar that kept more of them', () => {
  const sessions = [session('walk-2026-12-21-1000-a', true, 60, 2520), session('walk-2026-12-21-1000-b', true, 60, 2619)];
  assert.equal(findWalks(recordings, sessions).find((w) => w.name === 'walk-2026-12-21-1000')?.spins, 2619);
});

test('refuses while a capture or another join is writing, but not for one that broke off long ago', () => {
  assert.match(refusal([], [session('walk-2026-12-22-1100-a', false, 2)]), /Still recording: walk-2026-12-22-1100-a/);
  assert.match(refusal([], [session('walk-2026-12-20-0900-joined', false, 2)]), /already running/);
  assert.equal(output([], [session('walk-2026-12-22-1100-a', false, 600)]), 'walk-2026-12-21-1000-joined');
});

test('does not join a walk twice unless asked, and never into an existing map', () => {
  const done = [session('walk-2026-12-21-1000-joined')];
  assert.match(refusal([], done), /already joined/);
  assert.equal(output(['--again'], done), 'walk-2026-12-21-1000-joined-2');
  // stopped half way: not finished, but the name is used up
  assert.equal(output([], [session('walk-2026-12-21-1000-joined', false, 600)]), 'walk-2026-12-21-1000-joined-2');
});

test('says so when the name fits no walk or several', () => {
  assert.match(refusal(['0800'], []), /No walk with "0800"/);
  assert.match(refusal(['walk-2026'], []), /more than one walk/);
  assert.throws(() => parseRequest(['--nope']), /usage/);
});

test('takes a near cut in metres, with the walk name in either place', () => {
  assert.deepEqual(parseRequest(['--again', '--min-range', '0.8', '2217']), { list: false, again: true, match: '2217', minRange: 0.8 });
  assert.equal(parseRequest(['2217', '--min-range', '1']).minRange, 1);
  assert.equal(parseRequest([]).minRange, undefined);
  assert.throws(() => parseRequest(['--min-range']), /metres/);
  assert.throws(() => parseRequest(['--min-range', 'far']), /metres/);
});

test('takes --remove-body with the other options', () => {
  assert.deepEqual(parseRequest(['--again', '--remove-body', '2217']), { list: false, again: true, match: '2217', removeBody: true });
  assert.equal(parseRequest([]).removeBody, undefined);
});

test('takes --voxel-size, and leaves it to the pipeline when it is not given', () => {
  assert.deepEqual(parseRequest(['--again', '--voxel-size', '0.1', '--remove-body', '2217']), {
    list: false, again: true, voxelSize: 0.1, removeBody: true, match: '2217',
  });
  assert.equal(parseRequest([]).voxelSize, undefined);
  for (const bad of [['--voxel-size'], ['--voxel-size', '0'], ['--voxel-size', 'fine'], ['--voxel-size', '10']]) {
    assert.throws(() => parseRequest(bad), /metres/);
  }
});
