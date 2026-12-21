import assert from 'node:assert/strict';
import test from 'node:test';

import { pairSpins } from '../scripts/replay-merged-dual.js';
import type { TimedSpin } from '../src/dual-head-join.js';
import { CatchUp, LidarClocks, LivePairer } from '../src/live-pairing.js';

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

// The difference as it is asked for while both lidars' packets come in, once a second.
function follow(untilUs: number, delays: { a: (t: number) => number; b: (t: number) => number }, fromUs = 0): (number | null)[] {
  const packets: { lidar: 'a' | 'b'; at: number; clock: number }[] = [];
  for (const [lidar, clockUs] of [['a', 500e6], ['b', 777e6]] as const) {
    let at = 0;
    for (let t = fromUs; t < untilUs; t += PACKET_US) {
      at = Math.max(at, t + delays[lidar](t));
      packets.push({ lidar, at, clock: Math.floor(t + clockUs) });
    }
  }
  packets.sort((x, y) => x.at - y.at);
  const clocks = new LidarClocks();
  const seen: (number | null)[] = [];
  let next = packets[0].at;
  for (const { lidar, at, clock } of packets) {
    clocks.add(lidar, WALL_US + Math.round(at), clock);
    if (at < next) continue;
    next += 1e6;
    seen.push(clocks.differenceUs());
  }
  return seen;
}
// Each forwarder reconnects by itself and then sends what it kept, faster than it came in.
const outage = (fromUs: number, backUs: number) => (t: number): number =>
  t < fromUs ? 4_000 : Math.max(4_000, backUs + (t - fromUs) / 1.4 - t);

test('clock difference: an outage that ends 8 s later for B than for A does not move it', () => {
  const seen = follow(240e6, { a: outage(30e6, 62e6), b: outage(30e6, 70e6) });
  const known = seen.slice(5) as number[];
  assert.ok(known.every((us) => us !== null && Math.abs(us - 277e6) < 2_000), `${known.map((us) => Math.round(us / 1e6))}`);
});

test('clock difference: put right when it was first measured while B was behind', () => {
  // The first 10 s of B come 8 s late, and A's do not.
  const seen = follow(90e6, { a: () => 4_000, b: outage(0, 8e6) });
  assert.ok(Math.abs(seen[8 + 5]! - 277e6) > 1e6, 'the case needs a wrong start');
  assert.ok(Math.abs(seen.at(-1)! - 277e6) < 2_000, `${seen.at(-1)}`);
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

test('catching up changes the step between registered spins by one at a time', () => {
  const catchUp = new CatchUp();
  const taken: number[] = [];
  for (let i = 0; i < 60; i += 1) if (catchUp.takes(i < 5 || i >= 40 ? 0 : 35)) taken.push(i);
  const steps = taken.slice(1).map((at, i) => at - taken[i]);
  assert.deepEqual(steps.slice(0, 8), [1, 1, 1, 1, 1, 2, 3, 3]);
  assert.equal(steps.at(-1), 1);
  assert.ok(steps.every((step, i) => i === 0 || Math.abs(step - steps[i - 1]) <= 1), steps.join());
});

test('a backlog of both lidars keeps every partner', () => {
  // live-join lets 60 spins of A wait, and B may have been read further.
  const pairer = new LivePairer();
  pairer.heardB(0);
  spins(60, 0).forEach((s) => pairer.addA(s));
  spins(80, 10_000).forEach((s) => pairer.addB(s));
  for (let i = 0; i < 60; i += 1) assert.ok(pairer.next(0, 0)?.b, `spin ${i} of A went alone`);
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
