// Pairing the two lidars' spins while they arrive (src/live-join.ts). The join after a walk
// looks at both recordings as a whole (lidarClockOffset and pairSpins in
// scripts/replay-merged-dual.ts); this has to decide with what is there so far.

import { MAX_PAIR_LAG_SPINS, lidarRestarted, withinHalfHour, type SpinPair, type TimedSpin } from './dual-head-join.js';

// B's lidar clock minus A's, from the packets' arrival times.
//
// Measuring:
// A packet's delay is its arrival less the lidar's own time for it. In a slice this short
// both streams see the same delay on the Wi-Fi, so the quickest packet of each differ by the
// clocks alone; the median over the slices ignores those where one stream stalled by itself.
// 3 s of it is within 0.7 ms of the whole walk's value on walk-2026-12-20-221715, and on
// simulated delays that wander by seconds. The median of single packets, which is what the
// join after the walk uses, is up to 24 ms off on 2 s of the same walk.
const SLICE_US = 250_000;
const MINIMUM_SLICES = 12;
const KEPT_SLICES = 240; // a minute
// Keeping: after an outage each forwarder comes back by itself, and for minutes one stream can
// be seconds later than the other. The clocks only drift, by less than this in a minute, so
// slices that say otherwise do not count. Unless both streams were quicker in them than in
// those that agree: being late only ever adds, so then the first measurement was the late one.
const DRIFT_US = 20_000;

type Lidar = 'a' | 'b';

export class LidarClocks {
  private last: Partial<Record<Lidar, { atUs: number; clockUs: number }>> = {};
  private reference: Partial<Record<Lidar, number>> = {}; // the first delay, so an hour wrap is not a jump
  private slices = new Map<number, Partial<Record<Lidar, number>>>(); // smallest delay, less the reference
  private known: { differenceUs: number; delayUs: number } | null = null; // both less the references
  private checkedSlice = -1;

  // 'restarted' when this lidar's clock began again: its earlier packets then say nothing.
  add(lidar: Lidar, atUs: number, clockUs: number): 'ok' | 'restarted' {
    const packet = { atUs, clockUs };
    const last = this.last[lidar];
    const restarted = last !== undefined && lidarRestarted(last, packet);
    if (restarted) this.forget();
    this.last[lidar] = packet;
    const reference = (this.reference[lidar] ??= atUs - clockUs);
    const delayUs = withinHalfHour(atUs - clockUs - reference);
    const key = Math.floor(atUs / SLICE_US);
    let slice = this.slices.get(key);
    if (!slice) {
      this.slices.set(key, (slice = {}));
      if (this.slices.size > KEPT_SLICES) this.slices.delete(this.slices.keys().next().value!);
    }
    slice[lidar] = Math.min(slice[lidar] ?? Infinity, delayUs);
    return restarted ? 'restarted' : 'ok';
  }

  // Modulo one hour; null until there is enough to go by.
  differenceUs(): number | null {
    const newest = Math.max(...this.slices.keys());
    if (this.slices.size > 0 && this.checkedSlice !== newest) {
      this.checkedSlice = newest;
      this.measure(newest);
    }
    return this.known && withinHalfHour(this.reference.a! - this.reference.b! + this.known.differenceUs);
  }

  private measure(newest: number): void {
    const slices: { differenceUs: number; delayUs: number }[] = [];
    for (const [key, { a, b }] of this.slices) {
      // The newest slice may have only one stream's packets so far.
      if (key !== newest && a !== undefined && b !== undefined) slices.push({ differenceUs: a - b, delayUs: a + b });
    }
    const agreeing = (us: number): typeof slices => slices.filter((s) => Math.abs(s.differenceUs - us) <= DRIFT_US);
    const shortest = (list: typeof slices): number => Math.min(...list.map((s) => s.delayUs));
    let use = slices;
    if (this.known) {
      const { differenceUs } = this.known;
      use = agreeing(differenceUs);
      const delayUs = Math.min(this.known.delayUs, shortest(use));
      this.known = { differenceUs, delayUs };
      const quicker = slices.filter((s) => s.delayUs < delayUs - DRIFT_US);
      if (quicker.length >= MINIMUM_SLICES) use = quicker;
    }
    if (use.length < MINIMUM_SLICES) return;
    const sorted = use.map((s) => s.differenceUs).sort((x, y) => x - y);
    const differenceUs = sorted[sorted.length >> 1];
    this.known = { differenceUs, delayUs: shortest(agreeing(differenceUs)) };
  }

  private forget(): void {
    this.reference = {};
    this.slices.clear();
    this.known = null;
    this.checkedSlice = -1;
  }
}

// Spins waiting, from which every second one, or two of three, are left out.
const BEHIND_SPINS = 10;
const FAR_BEHIND_SPINS = 30;

// Which pairs to register when they come faster than that goes: every one, every second or
// every third. One step at a time, because the odometry expects the rig to move as far as it
// did last time, and rejects a match that is more than 25 cm off.
export class CatchUp {
  private every = 1;
  private leftOut = 0;

  // `waiting`: how many could be registered now.
  takes(waiting: number): boolean {
    if (this.leftOut + 1 < this.every) {
      this.leftOut += 1;
      return false;
    }
    this.leftOut = 0;
    const wanted = waiting < BEHIND_SPINS ? 1 : waiting < FAR_BEHIND_SPINS ? 2 : 3;
    this.every += Math.sign(wanted - this.every);
    return true;
  }
}

// B silent for this long is taken as gone, and A goes on alone until B is heard again.
const B_SILENT_MS = 1_500;
// A spins waiting for their partner, at most: B may be sending, but only old data.
const MAX_WAITING_SPINS = 20;
// B spins kept while there is nothing to pair them with. More than the A spins that live-join
// lets wait, or their partners would go first.
const MAX_KEPT_B_SPINS = 120;
const NOMINAL_PERIOD_US = 100_000; // 600 rpm

// How much later B's spin began than A's.
function lagUs(a: TimedSpin, b: TimedSpin, clockDifferenceUs: number): number {
  return withinHalfHour(b.spin.timestampUs - clockDifferenceUs - a.spin.timestampUs);
}

// Gives every A spin the B spin that began closest to it, like pairSpins, as soon as that is
// certain. A goes alone when its partner is missing, or not coming.
export class LivePairer {
  private readonly a: TimedSpin[] = [];
  private readonly b: TimedSpin[] = [];
  private bHeardMs = -Infinity;
  private lastStartUs: number | null = null;
  private readonly periodsUs: number[] = [];

  addA(spin: TimedSpin): void {
    if (this.lastStartUs !== null) {
      this.periodsUs.push(spin.spin.timestampUs - this.lastStartUs);
      if (this.periodsUs.length > 9) this.periodsUs.shift();
    }
    this.lastStartUs = spin.spin.timestampUs;
    this.a.push(spin);
  }

  addB(spin: TimedSpin): void {
    this.b.push(spin);
    if (this.b.length > MAX_KEPT_B_SPINS) this.b.shift();
  }

  // Any packet from B, whether or not it finished a spin.
  heardB(nowMs: number): void {
    this.bHeardMs = nowMs;
  }

  // B's clock began again, so the spins it gave so far cannot be placed any more.
  forgetB(): void {
    this.b.length = 0;
  }

  get waiting(): number {
    return this.a.length;
  }

  // How many of those could go now, so not counting the ones that wait for data from B.
  ready(clockDifferenceUs: number | null, nowMs: number): number {
    if (clockDifferenceUs === null || !this.bIsSending(nowMs)) return this.a.length;
    const newestB = this.b.at(-1);
    const matched =
      this.a.length === 0 || !newestB
        ? 0
        : Math.floor(lagUs(this.a[0], newestB, clockDifferenceUs) / this.periodUs() + 0.5) + 1;
    return Math.min(this.a.length, Math.max(matched, this.a.length - MAX_WAITING_SPINS, 0));
  }

  // The next A spin with its partner; null while there is none, or its partner may still
  // come. `noMore` when nothing else will arrive.
  next(clockDifferenceUs: number | null, nowMs: number, noMore = false): SpinPair | null {
    const a = this.a[0];
    if (!a) return null;
    if (clockDifferenceUs === null) {
      this.a.shift();
      return { a, b: null, lagUs: 0 };
    }
    const limitUs = MAX_PAIR_LAG_SPINS * this.periodUs();
    // Too old for this A spin, and so for every later one.
    while (this.b.length > 0 && lagUs(a, this.b[0], clockDifferenceUs) < -limitUs) this.b.shift();

    let best = -1;
    let bestLagUs = limitUs;
    let certain = false;
    for (let k = 0; k < this.b.length && !certain; k += 1) {
      const lag = lagUs(a, this.b[k], clockDifferenceUs);
      if (Math.abs(lag) <= Math.abs(bestLagUs)) {
        best = k;
        bestLagUs = lag;
      }
      certain = lag >= 0; // every later one is further away
    }
    const bIsComing = this.bIsSending(nowMs) && this.a.length <= MAX_WAITING_SPINS;
    if (!certain && bIsComing && !noMore) return null;
    this.a.shift();
    if (best < 0) return { a, b: null, lagUs: 0 };
    const [b] = this.b.splice(0, best + 1).slice(-1);
    return { a, b, lagUs: bestLagUs };
  }

  private bIsSending(nowMs: number): boolean {
    return nowMs - this.bHeardMs < B_SILENT_MS;
  }

  private periodUs(): number {
    if (this.periodsUs.length === 0) return NOMINAL_PERIOD_US;
    const sorted = [...this.periodsUs].sort((x, y) => x - y);
    return sorted[sorted.length >> 1];
  }
}
