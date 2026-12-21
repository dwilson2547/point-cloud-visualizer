import assert from 'node:assert/strict';
import test from 'node:test';

// @ts-expect-error plain browser module without type declarations
import { joinedMapFor } from '../public/joined-map.js';

const session = (sessionId: string, pointBatches = 100, closed = false) => ({ sessionId, pointBatches, closed });
const empty = [session('walk-1-a', 0), session('walk-1-b', 0)];

test('a recording without a map of its own leads to the joined one, once that has something', () => {
  assert.equal(joinedMapFor('walk-1-a', empty), null);
  assert.equal(joinedMapFor('walk-1-a', [...empty, session('walk-1-joined-live', 0)]), null);
  assert.equal(joinedMapFor('walk-1-a', [...empty, session('walk-1-joined-live')]), 'walk-1-joined-live');
  assert.equal(joinedMapFor('walk-1-b', [session('walk-1-joined-live')]), 'walk-1-joined-live'); // B is on the other server
});

test('the newest try wins, and a finished full map over a live one', () => {
  const live = [...empty, session('walk-1-joined-live', 5, true), session('walk-1-joined-live-2')];
  assert.equal(joinedMapFor('walk-1-a', live), 'walk-1-joined-live-2');
  assert.equal(joinedMapFor('walk-1-a', [...live, session('walk-1-joined', 9, false)]), 'walk-1-joined-live-2');
  assert.equal(joinedMapFor('walk-1-a', [...live, session('walk-1-joined', 9, true)]), 'walk-1-joined');
});

test('a recording with its own map, another walk and any other session stay as they are', () => {
  assert.equal(joinedMapFor('walk-1-a', [session('walk-1-a', 3), session('walk-1-joined-live')]), null);
  assert.equal(joinedMapFor('walk-1-a', [...empty, session('walk-10-joined-live'), session('walk-1-joined-tilted')]), null);
  assert.equal(joinedMapFor('walk-1-joined-live', [session('walk-1-joined-live-2')]), null);
  assert.equal(joinedMapFor(null, []), null);
});
