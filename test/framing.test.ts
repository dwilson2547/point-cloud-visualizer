import assert from 'node:assert/strict';
import test from 'node:test';

// @ts-expect-error plain browser module without type declarations
import { framingBox } from '../public/framing.js';

const room = [
  { count: 5000, min: [0, 0, 0], max: [2, 2, 2] },
  { count: 5000, min: [2, 0, 0], max: [4, 2, 2] },
  { count: 4000, min: [4, 0, 0], max: [6, 2, 2] },
];

test('a few stray points far away do not move the view', () => {
  const strays = [
    { count: 1, min: [-23, -4, 1], max: [-23, -4, 1] },
    { count: 17, min: [1, 1, -33], max: [1, 1, -32] },
  ];
  assert.deepEqual(framingBox([...strays, ...room]), { min: [0, 0, 0], max: [6, 2, 2] });
});

test('a map without strays keeps its full box', () => {
  assert.deepEqual(framingBox(room), { min: [0, 0, 0], max: [6, 2, 2] });
});

test('one chunk is framed as it is, and an empty map gives nothing', () => {
  assert.deepEqual(framingBox([room[0]]), { min: [0, 0, 0], max: [2, 2, 2] });
  assert.equal(framingBox([]), null);
  assert.equal(framingBox([{ count: 0, min: [0, 0, 0], max: [1, 1, 1] }]), null);
});
