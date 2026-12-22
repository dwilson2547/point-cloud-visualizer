// Removes the person carrying the rig from each joined cloud before odometry.
//
// In every spin, points inside an upright cylinder around the operator are dropped: from
// below the floor to above the head, within a radius of a vertical line through the head.
// "Upright" comes from the accelerometer, low-passed, so it follows the rig's tilt. Static
// geometry is cut only in the spins where the operator stood next to it, and other spins
// still see it (docs/observation-filter.md, "The operator in the map").
//
// The clouds must be in the IMU's axes (HeadJoiner's output): the accelerometer and the
// cylinder's position are both given in those axes.

import { IMU_RECORD_BYTES } from './protocol.js';

const ACCEL_KIND = 1;
const GYRO_KIND = 2;
const TS_MODULUS = 2 ** 32;
// A gap longer than this restarts the low-pass instead of blending across it.
const MAX_GAP_US = 1_000_000;

export interface BodyCylinder {
  // A point on the vertical line through the operator's head, in the IMU's axes (m).
  // Only its horizontal part matters: the line is re-made vertical every spin.
  axisPointM: [number, number, number];
  radiusM: number;
  // Height range relative to the rig's origin, along up (m).
  bottomM: number;
  topM: number;
}

// From walk-2026-12-20-221715 (1.75 m operator, rig held at chest height), in the IMU's
// axes with up from the accelerometer (+z): the body is a column centred 0.62 m beside the
// rig, densest 0.1-0.6 m below it; the ceiling over the head is 1.1-1.2 m above, which puts
// the rig about 1.3 m off the floor and the top of the head about 0.45 m above the rig.
export const DEFAULT_BODY_CYLINDER: BodyCylinder = {
  axisPointM: [-0.42, 0.46, 0],
  radiusM: 0.45,
  bottomM: -1.45,
  topM: 0.6,
};

// Time from `last` to `ts` on the IMU's wrapping 32-bit µs clock: negative when `ts` is
// behind (a repeated or reordered record), not a near-2^32 jump forward.
function stepUs(last: number, ts: number): number {
  const d = (ts - last + TS_MODULUS) % TS_MODULUS;
  return d >= TS_MODULUS / 2 ? d - TS_MODULUS : d;
}

// Complementary filter, the same as clients/kiss-icp/pcv_kiss_icp/gravity.py: the
// accelerometer low-passed over ~tau is "up" (at rest it reads +1 g away from the ground;
// walking accelerations average out), and between its samples the estimate is turned by
// the gyro, so a quick tilt is followed at once instead of a second later.
export class GravityEstimate {
  private g: [number, number, number] | null = null;
  private lastAccelUs: number | null = null;
  private lastGyroUs: number | null = null;
  private seenUs = 0;

  constructor(private readonly tauUs = 1_000_000) {}

  // records: whole BNO085 wire records (kind, flags, seq, ts_us, x, y, z), as framed by
  // ImuRecordFramer. Accelerometer (m/s²) and gyro (rad/s) are used; other kinds skipped.
  add(records: Buffer): void {
    for (let o = 0; o + IMU_RECORD_BYTES <= records.byteLength; o += IMU_RECORD_BYTES) {
      const kind = records[o];
      if (kind !== ACCEL_KIND && kind !== GYRO_KIND) continue;
      const ts = records.readUInt32LE(o + 4);
      const v: [number, number, number] = [records.readFloatLE(o + 8), records.readFloatLE(o + 12), records.readFloatLE(o + 16)];
      if (!v.every(Number.isFinite)) continue;
      if (kind === ACCEL_KIND) this.addAccel(ts, v);
      else this.addGyro(ts, v);
    }
  }

  private addAccel(ts: number, a: [number, number, number]): void {
    if (this.g === null || this.lastAccelUs === null) {
      this.g = a;
      this.lastAccelUs = ts;
      return;
    }
    const dt = stepUs(this.lastAccelUs, ts);
    if (dt <= 0) return; // repeated or behind: skip it, keep the estimate
    this.lastAccelUs = ts;
    if (dt > MAX_GAP_US) {
      // A real gap: start again rather than blend across it.
      this.g = a;
      this.seenUs = 0;
      this.lastGyroUs = null;
      return;
    }
    const alpha = Math.min(1, dt / this.tauUs);
    for (let i = 0; i < 3; i += 1) this.g[i] += alpha * (a[i] - this.g[i]);
    this.seenUs += dt;
  }

  private addGyro(ts: number, w: [number, number, number]): void {
    if (this.g === null) return;
    if (this.lastGyroUs === null) {
      this.lastGyroUs = ts;
      return;
    }
    const dt = stepUs(this.lastGyroUs, ts);
    if (dt <= 0) return;
    this.lastGyroUs = ts;
    if (dt > MAX_GAP_US) return;
    // The body turned by w·dt, so a fixed vector turns the other way in body axes:
    // g' = g - (w·dt) × g, length kept.
    const s = dt / 1e6;
    const [wx, wy, wz] = [w[0] * s, w[1] * s, w[2] * s];
    const [gx, gy, gz] = this.g;
    const n0 = Math.hypot(gx, gy, gz);
    const r: [number, number, number] = [gx - (wy * gz - wz * gy), gy - (wz * gx - wx * gz), gz - (wx * gy - wy * gx)];
    const n1 = Math.hypot(...r);
    if (n0 > 1e-6 && n1 > 1e-6) this.g = [(r[0] * n0) / n1, (r[1] * n0) / n1, (r[2] * n0) / n1];
  }

  // Unit up vector, or null until a time constant's worth of samples has been folded in,
  // or when the reading is far from 1 g (free fall, a bad record).
  up(): [number, number, number] | null {
    if (this.g === null || this.seenUs < this.tauUs) return null;
    const n = Math.hypot(...this.g);
    if (n < 4.9 || n > 14.7) return null;
    return [this.g[0] / n, this.g[1] / n, this.g[2] / n];
  }
}

// Drops the points inside the cylinder. points: xyz triples in the IMU's axes; timestamps:
// one per point, kept in step. Returns new arrays and how many points were removed.
export function removeBody(
  points: Float64Array,
  timestamps: Float64Array,
  up: [number, number, number],
  body: BodyCylinder,
): { points: Float64Array; timestamps: Float64Array; removed: number } {
  const [ux, uy, uz] = up;
  const [px, py, pz] = body.axisPointM;
  // The axis point made horizontal: its height along up taken out.
  const h = px * ux + py * uy + pz * uz;
  const cx = px - h * ux;
  const cy = py - h * uy;
  const cz = pz - h * uz;
  const r2 = body.radiusM * body.radiusM;
  const n = timestamps.length;
  const keep = new Uint8Array(n);
  let kept = 0;
  for (let i = 0; i < n; i += 1) {
    const x = points[3 * i];
    const y = points[3 * i + 1];
    const z = points[3 * i + 2];
    const height = x * ux + y * uy + z * uz;
    let inside = false;
    if (height > body.bottomM && height < body.topM) {
      const dx = x - cx;
      const dy = y - cy;
      const dz = z - cz;
      const along = dx * ux + dy * uy + dz * uz; // == height: c is horizontal
      inside = dx * dx + dy * dy + dz * dz - along * along < r2;
    }
    if (!inside) {
      keep[i] = 1;
      kept += 1;
    }
  }
  if (kept === n) return { points, timestamps, removed: 0 };
  const outPoints = new Float64Array(kept * 3);
  const outTimes = new Float64Array(kept);
  for (let i = 0, j = 0; i < n; i += 1) {
    if (!keep[i]) continue;
    outPoints[3 * j] = points[3 * i];
    outPoints[3 * j + 1] = points[3 * i + 1];
    outPoints[3 * j + 2] = points[3 * i + 2];
    outTimes[j] = timestamps[i];
    j += 1;
  }
  return { points: outPoints, timestamps: outTimes, removed: n - kept };
}
