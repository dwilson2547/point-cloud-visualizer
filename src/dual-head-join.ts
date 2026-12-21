// Joining the two lidars of the dual VLP-16 head into one cloud (docs/dual-vlp16-head.md),
// one pair of spins at a time. Shared by the join after a walk (scripts/replay-merged-dual.ts)
// and the live one (src/live-join.ts), so both make the same cloud from the same pair.

import {
  NOMINAL_A_FROM_IMU_XYZW,
  bFromImu,
  extrinsicMatrix,
  quaternionToMatrix,
  transformInto,
  type DualHeadExtrinsics,
  type ExtrinsicMatrix,
  type Quaternion,
} from './dual-head-extrinsics.js';
import type { DeskewWorker } from './deskew-worker.js';
import type { ImuDeskewOptions } from './odom-worker.js';
import { RAW_FRAME_KIND_PACKET } from './protocol.js';
import { TOP_OF_HOUR_US, type Spin } from './spin-assembler.js';

export interface TimedSpin {
  spin: Spin;
  arrivalUs: number; // wall stamp of the packet that completed it; late by the delivery delay
}

export interface SpinPair {
  a: TimedSpin;
  b: TimedSpin | null;
  lagUs: number; // how long after A's spin B's began (negative: before); 0 without B
}

// The lidar packet in a journal frame, or null for IMU records and malformed envelopes.
export function lidarPacket(payload: Buffer, tagged: boolean): Buffer | null {
  if (!tagged) return payload;
  return payload.byteLength > 0 && payload[0] === RAW_FRAME_KIND_PACKET ? payload.subarray(1) : null;
}

// The lidars' µs counters wrap at the top of the hour, so a clock difference only
// means something modulo one hour: bring it into ±30 minutes.
export const withinHalfHour = (us: number): number => us - Math.round(us / TOP_OF_HOUR_US) * TOP_OF_HOUR_US;

// A lidar's counter only falls at the top of the hour, or when the lidar restarts.
const CLOCK_JUMP_US = 5_000_000;

// True when a lidar's counter fell between two of its packets because the lidar started
// again. Told by the counter, not by lateness: a forwarder with a spool delivers an
// outage's data any amount late.
export function lidarRestarted(
  last: { atUs: number; clockUs: number },
  next: { atUs: number; clockUs: number },
): boolean {
  if (last.clockUs - next.clockUs <= CLOCK_JUMP_US) return false;
  const elapsedIfWrapped = next.clockUs + TOP_OF_HOUR_US - last.clockUs;
  return elapsedIfWrapped > next.atUs - last.atUs + CLOCK_JUMP_US;
}

// Furthest apart two spins may start and still be a pair, in spins. The nearest
// partner is never more than half a spin away; the margin keeps spins that sit right
// at the half from losing theirs to jitter. Further than that, the real partner is
// missing, and taking its neighbour would shift every later pair along with it.
export const MAX_PAIR_LAG_SPINS = 0.6;

type Deskewer = Pick<DeskewWorker, 'deskew'>;

// Correct one spin's cloud for the rotation since the pair's common start, which is
// `delayUs` before the spin's own. Correcting each cloud only to its own start leaves
// B turned against A by whatever the rig rotated in between, up to half a spin
// (walk-2026-12-20-221715: 51 ms). The worker corrects to the earliest point it gets,
// so a marker point at the common start goes in first and is dropped again.
export async function deskewToCommonStart(
  worker: Deskewer,
  spin: Pick<Spin, 'points' | 'timestamps' | 'timestampUs' | 'durationUs'>,
  delayUs: number,
  options: { offsetUs: number; lidarFromImuXyzw?: Quaternion },
): Promise<{ points: Float64Array; applied: boolean }> {
  const points = new Float64Array(spin.points.length + 3);
  points.set(spin.points, 3);
  const timestamps = new Float64Array(spin.timestamps.length + 1);
  for (let i = 0; i < spin.timestamps.length; i += 1) {
    timestamps[i + 1] = spin.timestamps[i] + delayUs / spin.durationUs;
  }
  const result = await worker.deskew(points, timestamps, {
    t0Us: spin.timestampUs - delayUs,
    durationUs: spin.durationUs,
    ...options,
  });
  return result.applied
    ? { points: new Float64Array(result.points.subarray(3)), applied: true }
    : { points: spin.points, applied: false };
}

// Merge one pair into a single cloud in A's frame, with timestamps normalized over
// the time the two spins cover together. A-only pairs pass through unchanged (B's
// stream hiccupped; the odometry continues rather than dropping the scan).
export function mergePair(
  { a, b, lagUs }: SpinPair,
  x: ExtrinsicMatrix,
  aPoints: Float64Array,
  bPoints: Float64Array | null,
): { points: Float64Array; timestamps: Float64Array; t0Us: number; durationUs: number; hasB: boolean } {
  // Window relative to the start of A's spin.
  const startUs = Math.min(0, lagUs);
  const endUs = Math.max(a.spin.durationUs, b ? lagUs + b.spin.durationUs : 0);
  const spanUs = Math.max(1, endUs - startUs);
  const nA = aPoints.length / 3;
  const nB = bPoints ? bPoints.length / 3 : 0;
  const points = new Float64Array((nA + nB) * 3);
  const timestamps = new Float64Array(nA + nB);
  points.set(aPoints, 0);
  for (let i = 0; i < nA; i += 1) {
    timestamps[i] = (a.spin.timestamps[i] * a.spin.durationUs - startUs) / spanUs;
  }
  if (b && bPoints) {
    transformInto(x, bPoints, points, nA * 3);
    for (let i = 0; i < nB; i += 1) {
      timestamps[nA + i] = (lagUs + b.spin.timestamps[i] * b.spin.durationUs - startUs) / spanUs;
    }
  }
  return { points, timestamps, t0Us: a.spin.timestampUs + startUs, durationUs: spanUs, hasB: Boolean(b) };
}

export interface JoinedCloud {
  points: Float64Array; // both clouds, in the IMU's level axes
  timestamps: Float64Array; // all 0: every point is already where it was at t0Us
  t0Us: number; // the common start, on A's clock
  durationUs: number;
  pointsA: number;
  pointsB: number;
  deskewedA: boolean;
  deskewedB: boolean;
}

// Makes one gyro-corrected cloud from a pair of spins: each cloud is corrected in its own
// axes to the moment the first of the two spins began, then both are put into the IMU's
// level axes, so that the map comes out level instead of leaning with A.
export class HeadJoiner {
  private readonly mountB: Quaternion;
  private readonly levelFromA: ExtrinsicMatrix;
  private readonly aFromB: ExtrinsicMatrix;

  constructor(
    private readonly options: {
      extrinsic: DualHeadExtrinsics;
      aFromImuXyzw: Quaternion;
      deskewA: Deskewer;
      deskewB: Deskewer; // may be the same one; two work side by side
    },
  ) {
    this.mountB = bFromImu(options.extrinsic, options.aFromImuXyzw);
    const [x, y, z, w] = options.aFromImuXyzw;
    this.levelFromA = { r: quaternionToMatrix([-x, -y, -z, w]), t: [0, 0, 0] };
    this.aFromB = extrinsicMatrix(options.extrinsic);
  }

  // offsets: each lidar's clock to the IMU's, µs. B's follows from the pair: the clock
  // difference would not do, it leaves open which hour.
  async join({ a, b, lagUs }: SpinPair, offsetAUs: number, givenOffsetBUs?: number): Promise<JoinedCloud> {
    const offsetBUs = givenOffsetBUs ?? offsetAUs + a.spin.timestampUs + lagUs - (b?.spin.timestampUs ?? 0);
    const [cloudA, cloudB] = await Promise.all([
      deskewToCommonStart(this.options.deskewA, a.spin, Math.max(0, -lagUs), {
        offsetUs: offsetAUs,
        lidarFromImuXyzw: this.options.aFromImuXyzw,
      }),
      b &&
        deskewToCommonStart(this.options.deskewB, b.spin, Math.max(0, lagUs), {
          offsetUs: offsetBUs,
          lidarFromImuXyzw: this.mountB,
        }),
    ]);
    const inA = new Float64Array(cloudA.points.length + (cloudB?.points.length ?? 0));
    inA.set(cloudA.points, 0);
    if (cloudB) transformInto(this.aFromB, cloudB.points, inA, cloudA.points.length);
    const points = new Float64Array(inA.length);
    transformInto(this.levelFromA, inA, points, 0);
    const startUs = Math.min(0, lagUs);
    const endUs = Math.max(a.spin.durationUs, b ? lagUs + b.spin.durationUs : 0);
    return {
      points,
      timestamps: new Float64Array(points.length / 3),
      t0Us: a.spin.timestampUs + startUs,
      durationUs: Math.max(1, endUs - startUs),
      pointsA: cloudA.points.length / 3,
      pointsB: (cloudB?.points.length ?? 0) / 3,
      deskewedA: cloudA.applied,
      deskewedB: cloudB?.applied ?? false,
    };
  }
}

// What a capture says about the head it was made with: the IMU's place on it, and how the
// gyro is read. `imu` is null when it says nothing about the gyro; without `offsetUs` the
// gyro cannot be used until someone measures that.
export interface HeadCapture {
  aFromImuXyzw: Quaternion;
  imu: ImuDeskewOptions | null;
  minRange?: number;
  maxRange?: number;
  voxelSize?: number;
}

// From the raw_capture block of sensor A's session.
export function headCapture(rawCapture: Record<string, unknown>): HeadCapture {
  const odometry = (rawCapture.odometry ?? {}) as {
    min_range?: number;
    max_range?: number;
    voxel_size?: number;
    imu_deskew?: { yaw_axis?: 'x' | 'y' | 'z'; sign?: number; offset_us?: number; bias_tau_ms?: number };
  };
  const recordedMount = (rawCapture.imu as { lidar_from_imu_xyzw?: Quaternion } | undefined)?.lidar_from_imu_xyzw;
  const gyro = odometry.imu_deskew;
  return {
    aFromImuXyzw: recordedMount ?? NOMINAL_A_FROM_IMU_XYZW,
    imu: gyro
      ? {
          yawAxis: gyro.yaw_axis ?? 'z',
          sign: gyro.sign ?? 1,
          ...(gyro.offset_us !== undefined ? { offsetUs: gyro.offset_us } : {}),
          ...(gyro.bias_tau_ms !== undefined ? { biasTauMs: gyro.bias_tau_ms } : {}),
        }
      : null,
    minRange: odometry.min_range,
    maxRange: odometry.max_range,
    voxelSize: odometry.voxel_size,
  };
}

// How the odometry worker has to be set up for clouds from HeadJoiner. They are corrected
// already, so KISS-ICP's own correction stays off. The worker still gets the gyro, for the
// rotation between spins: without it the registration loses heading in turns and draws a
// revisited room twice. No gravity levelling: levelling every spin separately blurs the walls.
export function joinedOdometryOptions(capture: HeadCapture): {
  minRange: number;
  maxRange: number;
  voxelSize?: number;
  noKissDeskew?: boolean;
  imuDeskew?: ImuDeskewOptions;
} {
  return {
    minRange: capture.minRange ?? 0.5,
    maxRange: capture.maxRange ?? 100.0,
    voxelSize: capture.voxelSize,
    ...(capture.imu ? { noKissDeskew: true, imuDeskew: capture.imu } : {}),
  };
}
