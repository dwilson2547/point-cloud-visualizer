import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import test from 'node:test';

import { collectSpins, lidarClockOffset, pairSpins } from '../scripts/replay-merged-dual.js';
import { mergePair, type SpinPair, type TimedSpin } from '../src/dual-head-join.js';
import { NOMINAL_DUAL_HEAD_AB, extrinsicMatrix } from '../src/dual-head-extrinsics.js';
import { readRawJournal } from '../src/raw-journal.js';
import { skipWithout } from './recordings.js';

// Pairing the two lidars' spins (scripts/replay-merged-dual.ts). Their data reaches
// the journal late and unevenly, so what was measured at the same moment can only be
// read off the lidars' own clocks.

const HOUR_US = 3_600_000_000;
const SPIN_US = 100_000;
const PACKET_US = 1_327;
const WALL_US = 1_765_000_000_000_000; // any epoch time

type Journal = Parameters<typeof lidarClockOffset>[0];

// A journal holding packets taken every PACKET_US for `seconds`, each arriving
// delay(t) after it was taken. Only what lidarClockOffset reads is filled in.
function journal(options: {
  seconds: number;
  clock: (t: number) => number; // lidar clock at true time t, µs
  delay: (t: number) => number; // delivery delay, µs
  tagged?: boolean;
}): Journal {
  const frames: { payload: Buffer; wallUs: number }[] = [];
  let arrival = 0; // one TCP stream: nothing overtakes
  for (let t = 0; t < options.seconds * 1e6; t += PACKET_US) {
    arrival = Math.max(arrival, t + options.delay(t));
    const wallUs = WALL_US + Math.round(arrival / 1000) * 1000; // stamps have ms resolution
    const packet = Buffer.alloc(1206);
    packet.writeUInt32LE(Math.floor(options.clock(t)) % HOUR_US, 1200);
    frames.push({ wallUs, payload: options.tagged ? Buffer.concat([Buffer.from([1]), packet]) : packet });
    if (options.tagged) {
      frames.push({ wallUs, payload: Buffer.concat([Buffer.from([2]), Buffer.alloc(40, 0x7f)]) });
    }
  }
  return { header: { tagged: options.tagged ?? false }, frames, truncatedBytes: 0 } as unknown as Journal;
}

const spin = (startUs: number, arrivalUs = startUs, durationUs = SPIN_US): TimedSpin => ({
  spin: {
    timestampUs: startUs,
    durationUs,
    timestamps: new Float64Array([0, 0.5, 1]),
    points: new Float64Array(9),
    intensities: new Uint8Array(3),
  },
  arrivalUs,
});
const spins = (count: number, startUs: number, periodUs = SPIN_US): TimedSpin[] =>
  Array.from({ length: count }, (_, i) => spin(startUs + i * periodUs));
const partners = (pairs: SpinPair[], b: TimedSpin[]): number[] => pairs.map((p) => (p.b ? b.indexOf(p.b) : -1));
const close = (got: number, want: number, tolerance: number): void =>
  assert.ok(Math.abs(got - want) <= tolerance, `got ${got}, want ${want}`);

// Delays like the recorded walks': a wander of seconds hitting both streams, and each
// stream stalling on its own for a fifth of the time, then delivering in a burst.
const shared = (t: number): number => 1.5e6 * (1 + Math.sin(t / 7e6));
const stall = (t: number, everyUs: number, phaseUs: number): number => {
  const into = (t + phaseUs) % everyUs;
  return into < 0.2 * everyUs ? 0.2 * everyUs - into : 0;
};

test('clock offset: recovered through seconds of shared delay and separate stalls', () => {
  const a = journal({
    seconds: 60,
    clock: (t) => 500e6 + t,
    delay: (t) => shared(t) + stall(t, 2.1e6, 0),
    tagged: true, // A's stream also carries IMU records, which must not be read as packets
  });
  const b = journal({ seconds: 60, clock: (t) => 1163.5e6 + t, delay: (t) => shared(t) + stall(t, 1.7e6, 0.9e6) });
  close(lidarClockOffset(a, b), 663.5e6, 3_000);
  close(lidarClockOffset(b, a), -663.5e6, 3_000);
});

test('clock offset: unaffected by either counter wrapping at the top of the hour', () => {
  const a = journal({ seconds: 30, clock: (t) => HOUR_US - 10e6 + t, delay: shared });
  const b = journal({ seconds: 30, clock: (t) => HOUR_US - 20e6 + t, delay: shared });
  close(lidarClockOffset(a, b), -10e6, 3_000);
  // Half an hour apart is where the modulo itself folds: either sign is right.
  const far = journal({ seconds: 30, clock: (t) => HOUR_US / 2 - 10e6 + t, delay: shared });
  close(Math.abs(lidarClockOffset(a, far)), HOUR_US / 2, 3_000);
});

test('clock offset: refuses recordings that barely overlap', () => {
  const a = journal({ seconds: 20, clock: (t) => t, delay: () => 0 });
  const after = (us: number): Journal => journal({ seconds: 20, clock: (t) => t, delay: () => us });
  assert.throws(() => lidarClockOffset(a, after(60e6)), /overlap for 0\.0 s/);
  assert.throws(() => lidarClockOffset(a, after(15e6)), /overlap for 5\.0 s/);
  close(lidarClockOffset(a, after(5e6)), -5e6, 3_000);
});

test('clock offset: a restarted lidar is refused, and either side of the restart still works', () => {
  const a = journal({ seconds: 90, clock: (t) => t, delay: () => 0 });
  // Counter back to zero after 30 s. From 50 minutes that looks like an hour wrap,
  // except that the hour was ten minutes away.
  for (const before of [300e6, 3000e6]) {
    const b = journal({ seconds: 90, clock: (t) => (t < 30e6 ? before + t : t - 30e6), delay: () => 0 });
    assert.throws(() => lidarClockOffset(a, b), /lidar B restarted 30\.0 s/);
    assert.throws(() => lidarClockOffset(b, a), /lidar A restarted 30\.0 s/);
    close(Math.abs(lidarClockOffset(a, b, WALL_US, WALL_US + 28e6)), Math.min(before, HOUR_US - before), 3_000);
    close(lidarClockOffset(a, b, WALL_US + 32e6, Infinity), -30e6, 3_000);
    // Too short a window falls back to the whole recording, which has the restart in it.
    assert.throws(() => lidarClockOffset(a, b, WALL_US, WALL_US + 5e6), /restarted/);
  }
});

test('clock offset: an outage delivered late is not a restart, not even across the hour', () => {
  // A minute without a connection, then the forwarder's spool catches up; B reconnects
  // 8 s after A. A's counter wraps during the outage, B's while the spool drains.
  const outage = (untilUs: number) => (t: number) => (t > 60e6 && t < untilUs ? untilUs - t : 0);
  const a = journal({ seconds: 300, clock: (t) => HOUR_US - 90e6 + t, delay: outage(120e6) });
  const b = journal({ seconds: 300, clock: (t) => HOUR_US - 125e6 + t, delay: outage(128e6) });
  close(lidarClockOffset(a, b), -35e6, 3_000);
});

test('pairs go by when spins were taken, not when they arrived', () => {
  const offset = 40e6;
  const a = spins(10, 1e6);
  const b = spins(10, 1e6 + offset + 5_000);
  // B stalls for three spins, which then land together.
  for (const s of b) s.arrivalUs = WALL_US + s.spin.timestampUs - offset;
  for (const s of a) s.arrivalUs = WALL_US + s.spin.timestampUs;
  for (const i of [3, 4, 5]) b[i].arrivalUs = b[6].arrivalUs;
  const pairs = pairSpins(a, b, offset);
  assert.deepEqual(partners(pairs, b), [0, 1, 2, 3, 4, 5, 6, 7, 8, 9]);
  assert.ok(pairs.every((p) => p.lagUs === 5_000));
});

test('a dropped spin leaves its partner alone and the rest where they belong', () => {
  // B's spins start just before A's end: one lost B spin must not hand A the next one
  // (and every later A spin the one after its own).
  const a = spins(8, 0);
  const withoutOne = (list: TimedSpin[], i: number): TimedSpin[] => list.filter((_, n) => n !== i);
  const b = withoutOne(spins(8, -2_000), 3);
  assert.deepEqual(partners(pairSpins(a, b, 0), b), [0, 1, 2, -1, 3, 4, 5, 6]);
  // A drops one instead: that B spin goes unused.
  const full = spins(8, -2_000);
  assert.deepEqual(partners(pairSpins(withoutOne(a, 3), full, 0), full), [0, 1, 2, 4, 5, 6, 7]);
});

test('spins half a revolution out of step all still find a partner', () => {
  const a = spins(50, 0);
  const b = Array.from({ length: 50 }, (_, i) => spin(i * SPIN_US + 50_000 + (i % 2 ? 900 : -900)));
  const pairs = pairSpins(a, b, 0);
  assert.equal(pairs.filter((p) => p.b).length, 50);
  assert.equal(new Set(pairs.map((p) => p.b)).size, 50, 'each B spin used once');
});

test('a blank sector, which shortens the measured spin, does not cost a spin its partner', () => {
  const a = Array.from({ length: 10 }, (_, i) => spin(i * SPIN_US, i * SPIN_US, 45_000));
  const b = spins(10, 40_000);
  assert.deepEqual(partners(pairSpins(a, b, 0), b), [0, 1, 2, 3, 4, 5, 6, 7, 8, 9]);
});

test('lidars turning at slightly different rates: nearest partner throughout', () => {
  const a = spins(1000, 0);
  const b = spins(1000, 0, 100_300); // three spins adrift by the end
  const pairs = pairSpins(a, b, 0);
  assert.ok(pairs.every((p) => Math.abs(p.lagUs) <= 60_000));
  assert.ok(pairs.filter((p) => !p.b).length <= 4, 'a lone spin only where they slip past each other');
});

test('whole hours between the two spin lists are settled by arrival time', () => {
  // A's counter wrapped before B's recording began: A counts on past the hour, B's
  // list starts from its raw counter.
  const a = spins(5, HOUR_US + 10e6);
  const b = spins(5, 10e6 + 7e6);
  for (const s of a) s.arrivalUs = WALL_US + s.spin.timestampUs;
  for (const s of b) s.arrivalUs = WALL_US + HOUR_US + s.spin.timestampUs - 7e6 + 1.5e6; // late, too
  assert.deepEqual(partners(pairSpins(a, b, 7e6), b), [0, 1, 2, 3, 4]);
});

test('merged timestamps span both spins and put B where its clock says', () => {
  const x = extrinsicMatrix(NOMINAL_DUAL_HEAD_AB);
  const merge = (lagUs: number) => {
    const pair = { a: spin(1e6), b: spin(0), lagUs };
    return mergePair(pair, x, pair.a.spin.points, pair.b.spin.points);
  };
  const after = merge(25_000); // B began 25 ms after A
  assert.equal(after.durationUs, 125_000);
  assert.equal(after.t0Us, 1e6);
  assert.deepEqual([...after.timestamps], [0, 0.4, 0.8, 0.2, 0.6, 1]);
  const before = merge(-25_000);
  assert.equal(before.durationUs, 125_000);
  assert.equal(before.t0Us, 1e6 - 25_000);
  assert.deepEqual([...before.timestamps], [0.2, 0.6, 1, 0, 0.4, 0.8]);

  const alone = mergePair({ a: spin(1e6), b: null, lagUs: 0 }, x, new Float64Array(9), null);
  assert.deepEqual([...alone.timestamps], [0, 0.5, 1]);
  assert.equal(alone.hasB, false);
});

const LOG_DIR = path.resolve(import.meta.dirname, '..', 'data', 'log');
const WALK = (sensor: string): string => path.join(LOG_DIR, `dual-room-walk-2026-12-14-${sensor}.raw`);
const NO_WALK = process.env.SKIP_DUAL === '1' || skipWithout(WALK('a'), WALK('b'));

test('on a real walk the offset matches the one measured with the gyro, and every spin pairs', { skip: NO_WALK }, () => {
  const journalA = readRawJournal(WALK('a'));
  const journalB = readRawJournal(WALK('b'));
  const offset = lidarClockOffset(journalA, journalB);
  // Each lidar against the IMU separately (docs/dual-vlp16-head.md, "Which walks have IMU data").
  close(offset, 811_260_715 - 147_711_114, 2_000);
  const start = journalA.frames[0].wallUs + 160e6;
  const a = collectSpins(journalA, 'A', start, start + 60e6, 1000).spins;
  const b = collectSpins(journalB, 'B', start - 5e6, start + 65e6, 1000).spins;
  const pairs = pairSpins(a, b, offset);
  assert.ok(a.length > 500, `${a.length} spins`);
  assert.ok(pairs.every((p) => p.b && Math.abs(p.lagUs) < 10_000), 'the two lidars turned in step on this walk');
});
