import assert from 'node:assert/strict';
import test from 'node:test';

// @ts-expect-error plain browser module without type declarations
import { joinedMapFor } from '../public/joined-map.js';
import { findWalks, parseRequest, plan, type SessionInfo } from '../scripts/join-walk.js';
import { outputName, parseRequest as parseRko } from '../scripts/rko-walk.js';
import { DEFAULT_CALIBRATION, HEIGHTS, PLAIN, VLP16_LASER_HEIGHTS_M, calibrationNamed, lasersFor } from '../src/head-calibration.js';
import { parseVlp16Firings } from '../src/spin-assembler.js';
import type { Lidar } from '../src/recordings.js';

const recorded = Array.from({ length: 16 }, (_, laserId) => ({ laserId, verticalDegrees: laserId % 2 ? laserId : laserId - 15 }));

function packet(): Buffer {
  const out = Buffer.alloc(1206);
  for (let block = 0; block < 12; block += 1) {
    out.writeUInt16LE(0xeeff, block * 100);
    out.writeUInt16LE(1000 + block * 40, block * 100 + 2);
    for (let channel = 0; channel < 32; channel += 1) out.writeUInt16LE(1500, block * 100 + 4 + channel * 3); // 3 m
  }
  return out;
}

test('the default is the old one, and takes the lasers as recorded', () => {
  assert.equal(DEFAULT_CALIBRATION, PLAIN);
  assert.equal(lasersFor(recorded, PLAIN), recorded);
});

test("Velodyne's heights move each laser's points along the spin axis and nowhere else", () => {
  const [plain] = parseVlp16Firings(packet(), recorded, 0);
  const [high] = parseVlp16Firings(packet(), lasersFor(recorded, HEIGHTS), 0);
  assert.equal(plain.points.length, 48);
  for (let laser = 0; laser < 16; laser += 1) {
    assert.equal(high.points[laser * 3], plain.points[laser * 3]);
    assert.equal(high.points[laser * 3 + 1], plain.points[laser * 3 + 1]);
    assert.ok(Math.abs(high.points[laser * 3 + 2] - plain.points[laser * 3 + 2] - VLP16_LASER_HEIGHTS_M[laser]) < 1e-12);
  }
  // Manual, table 9-1: the lowest beam leaves highest, and they mirror each other.
  assert.deepEqual([VLP16_LASER_HEIGHTS_M[0], VLP16_LASER_HEIGHTS_M[15]], [0.0112, -0.0112]);
  assert.ok(Math.abs(VLP16_LASER_HEIGHTS_M.reduce((a, b) => a + b)) < 1e-12);
});

test('heights go by laser, not by place in the list', () => {
  const back = lasersFor([...recorded].reverse(), HEIGHTS);
  assert.equal(back[0].laserId, 15);
  assert.equal(back[0].heightOffsetMeters, -0.0112);
});

test('an unknown calibration is refused by name', () => {
  assert.throws(() => calibrationNamed('hieghts'), /plain\|heights, got "hieghts"/);
  assert.throws(() => parseRequest(['--calibration']), /plain\|heights/);
  assert.throws(() => parseRko(['--calibration', 'nope']), /plain\|heights/);
});

test('maps of both kinds lie side by side, and one does not count as the other', () => {
  const both: Lidar[] = ['a', 'b'];
  const session = (sessionId: string): SessionInfo => ({ sessionId, closed: true, lastSeenAt: '2026-12-01T00:00:00Z', pointBatches: 9 });
  const named = (argv: string[], ...done: string[]) => {
    const sessions = done.map(session);
    const next = plan(parseRequest(argv), findWalks(new Map([['walk-2026-1', both]]), sessions), sessions, Date.now());
    return 'refuse' in next ? next.refuse : next.outputId;
  };
  assert.equal(named(['--calibration', 'heights'], 'walk-2026-1-joined'), 'walk-2026-1-joined-heights');
  assert.equal(named([], 'walk-2026-1-joined-heights'), 'walk-2026-1-joined');
  assert.match(named(['--calibration', 'heights'], 'walk-2026-1-joined-heights'), /already joined: walk-2026-1-joined-heights\n/);
  assert.equal(named(['--again', '--calibration', 'heights'], 'walk-2026-1-joined-heights'), 'walk-2026-1-joined-heights-2');
  assert.equal(named(['--calibration', 'plain']), 'walk-2026-1-joined');
  assert.equal(outputName('w', new Set(['w-rko', 'w-rko-heights']), HEIGHTS), 'w-rko-heights-2');
  assert.equal(outputName('w', new Set()), 'w-rko');
});

test('the viewer finds a map with laser heights, but opens the default one first', () => {
  const s = (sessionId: string, closed = true) => ({ sessionId, pointBatches: 5, closed });
  assert.equal(joinedMapFor('w-a', [s('w-joined-live', false), s('w-joined-heights')]), 'w-joined-heights');
  assert.equal(joinedMapFor('w-a', [s('w-joined-heights-3'), s('w-joined')]), 'w-joined');
  assert.equal(joinedMapFor('w-a', [s('w-joined-heights', false)]), null);
});
