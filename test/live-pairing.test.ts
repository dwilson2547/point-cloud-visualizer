import assert from 'node:assert/strict';
import test from 'node:test';

import { pairSpins } from '../scripts/replay-merged-dual.js';
import type { TimedSpin } from '../src/dual-head-join.js';
import { LidarClocks, LivePairer } from '../src/live-pairing.js';

// Pairing while the data arrives (src/live-pairing.ts). The pairing after a walk,
// pairSpins, is the reference where both can answer.

const HOUR_US = 3_600_000_000;
const SPIN_US = 100_000;
const PACKET_US = 1_327;
const WALL_US = 1_765_000_000_000_000;

const spin = (startUs: number, durationUs = SPIN_US): TimedSpin => ({
  spin: {
    timestampUs: ((startUs % HOUR_US) + HOUR_US) % HOUR_US,
    durationUs,
    timestamps: new Float64Array([0, 1]),
    points: new Float64Array(6),
    intensities: new Uint8Array(2),
  },
  arrivalUs: startUs,
});
const spins = (count: number, startUs: number, periodUs = SPIN_US): TimedSpin[] =>
  Array.from({ length: count }, (_, i) => spin(startUs + i * periodUs));

// Packets of one lidar as they arrive: its clock is `clockUs` ahead of true time, and
// packets never overtake each other.
function feed(clocks: LidarClocks, lidar: 'a' | 'b', fromUs: number, toUs: number, clockUs: number, delay: (t: number) => number): void {
  let arrival = 0;
  for (let t = fromUs; t < toUs; t += PACKET_US) {
    arrival = Math.max(arrival, t + delay(t));
    clocks.add(lidar, WALL_US + Math.round(arrival), Math.floor(t + clockUs) % HOUR_US);
  }
}

test('clock difference: known after 3 s, through shared delays and one stream stalling', () => {
  const shared = (t: number): number => 4_000 + 1.5e6 * (1 + Math.sin(t / 7e6));
  const stall = (t: number, every: number): number => Math.max(0, 0.2 * every - (t % every));
  const clocks = new LidarClocks();
  feed(clocks, 'a', 0, 2.5e6, 500e6, () => 4_000);
  feed(clocks, 'b', 0, 2.5e6, 777e6, () => 4_000);
  assert.equal(clocks.differenceUs(), null); // too little to go by
  const wandering = new LidarClocks();
  feed(wandering, 'a', 0, 20e6, 500e6, (t) => shared(t) + stall(t, 2.1e6));
  feed(wandering, 'b', 0, 20e6, 777e6, (t) => shared(t) + stall(t + 9e5, 1.7e6));
  assert.ok(Math.abs(wandering.differenceUs()! - 277e6) < 2_000, `${wandering.differenceUs()}`);
});

test('clock difference: the same when either clock passes the top of the hour', () => {
  const clocks = new LidarClocks();
  feed(clocks, 'a', 0, 10e6, HOUR_US - 4e6, () => 4_000);
  feed(clocks, 'b', 0, 10e6, HOUR_US - 7e6, () => 4_000);
  assert.ok(Math.abs(clocks.differenceUs()! + 3e6) < 100, `${clocks.differenceUs()}`);
});

test('clock difference: measured again after a lidar restarts, and unknown until then', () => {
  const clocks = new LidarClocks();
  feed(clocks, 'a', 0, 5e6, 500e6, () => 4_000);
  feed(clocks, 'b', 0, 5e6, 777e6, () => 4_000);
  assert.equal(clocks.add('b', WALL_US + 9e6, 100), 'restarted');
  assert.equal(clocks.differenceUs(), null);
  feed(clocks, 'a', 9e6, 14e6, 500e6, () => 4_000);
  feed(clocks, 'b', 9e6, 14e6, -9e6, () => 4_000);
  assert.ok(Math.abs(clocks.differenceUs()! - -509e6) < 100, `${clocks.differenceUs()}`);
});

// Hands the spins over in the order they would arrive and pairs as soon as possible.
function pairLive(a: TimedSpin[], b: TimedSpin[], differenceUs: number, bLateUs = 0): { a: number; b: number }[] {
  const pairer = new LivePairer();
  pairer.heardB((Math.min(...a.map((x) => x.arrivalUs)) + SPIN_US) / 1000); // sending, if late
  const pairs: { a: number; b: number }[] = [];
  const take = (nowMs: number, noMore = false): void => {
    for (let p = pairer.next(differenceUs, nowMs, noMore); p; p = pairer.next(differenceUs, nowMs, noMore)) {
      pairs.push({ a: a.indexOf(p.a), b: p.b ? b.indexOf(p.b) : -1 });
    }
  };
  const events = [
    ...a.map((s) => ({ at: s.arrivalUs + SPIN_US, s, isA: true })),
    ...b.map((s) => ({ at: s.arrivalUs - differenceUs + SPIN_US + bLateUs, s, isA: false })),
    ...b.map((s) => ({ at: s.arrivalUs - differenceUs + bLateUs, s: null, isA: false })), // its first packet
  ].sort((x, y) => x.at - y.at);
  for (const { at, s, isA } of events) {
    if (!isA) pairer.heardB(at / 1000);
    if (s && isA) pairer.addA(s);
    else if (s) pairer.addB(s);
    take(at / 1000);
  }
  take(Infinity, true);
  return pairs;
}
const reference = (a: TimedSpin[], b: TimedSpin[], differenceUs: number) =>
  pairSpins(a, b, differenceUs).map((p) => ({ a: a.indexOf(p.a), b: p.b ? b.indexOf(p.b) : -1 }));

test('pairs like the join after the walk: any phase, different speeds, missing spins, B late', () => {
  for (const phaseUs of [-70_000, -50_000, -10_000, 0, 30_000, 50_000, 90_000]) {
    for (const [name, b] of [
      ['same speed', spins(100, 40e6 + phaseUs)],
      ['B slower', spins(98, 40e6 + phaseUs, 101_500)],
      ['B with gaps', spins(100, 40e6 + phaseUs).filter((_, i) => i % 9 !== 4 && !(i > 50 && i < 60))],
    ] as const) {
      const a = spins(100, 10e6);
      for (const lateUs of [0, 700_000]) {
        assert.deepEqual(pairLive(a, b, 30e6, lateUs), reference(a, b, 30e6), `${name}, phase ${phaseUs}, late ${lateUs}`);
      }
    }
  }
});

test('pairs across the top of the hour', () => {
  const a = spins(60, HOUR_US - 3e6);
  const b = spins(60, HOUR_US - 3e6 + 20_000);
  assert.deepEqual(pairLive(a, b, 0).map((p) => p.b), a.map((_, i) => i));
});

test('A goes on alone when B is silent, and together again when it is back', () => {
  const a = spins(100, 0);
  const b = spins(100, 5_000).filter((_, i) => i < 30 || i >= 70);
  const pairs = pairLive(a, b, 0);
  assert.deepEqual(pairs.map((p) => p.a), a.map((_, i) => i)); // every A spin once, in order
  assert.deepEqual(pairs.map((p) => (p.b < 0 ? 'alone' : 'both')), a.map((_, i) => (i < 30 || i >= 70 ? 'both' : 'alone')));
});

test('A does not wait for ever on a B that keeps sending old data', () => {
  const pairer = new LivePairer();
  spins(25, 100e6).forEach((s) => pairer.addA(s));
  pairer.heardB(1_000);
  spins(5, 0).forEach((s) => pairer.addB(s));
  let alone = 0;
  while (pairer.next(0, 1_000)) alone += 1;
  assert.equal(alone, 5); // the rest may still get a partner
  assert.equal(pairer.waiting, 20);
});

test('only spins that could go now count as a backlog', () => {
  const pairer = new LivePairer();
  spins(15, 0).forEach((s) => pairer.addA(s));
  assert.equal(pairer.ready(null, 0), 15); // B's clock is not known: all go alone
  pairer.heardB(0);
  assert.equal(pairer.ready(0, 0), 0); // all wait for B
  spins(6, 10_000).forEach((s) => pairer.addB(s));
  assert.equal(pairer.ready(0, 0), 6);
  assert.equal(pairer.ready(0, 5_000), 15); // B went silent
  pairer.forgetB();
  assert.equal(pairer.ready(0, 0), 0);
});
