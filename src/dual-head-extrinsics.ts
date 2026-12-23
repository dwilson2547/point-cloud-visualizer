// Dual-head geometry: the fixed rotations and offsets between the head's two
// lidars (A, B) and its IMU (docs/dual-vlp16-head.md). Calibrated offline from
// recorded walks and frozen here; the runtime never estimates them.
//
// Conventions:
//   p_A = R_AB · p_B + t_AB          pose of sensor B in sensor A's frame
//   v_lidar = R_lidar←imu · v_imu    IMU mount rotation
//
// Sensor frame = the SpinAssembler's: x = r·cos(azimuth), y = −r·sin(azimuth),
// z = spin axis, out of the base plate. The head tilts the two spin axes 90°
// apart about a hinge line, and as bolted that line is each sensor's **x** axis.
// The CAD alone cannot say which azimuth faces the hinge: a build with the
// sensors turned 90° in their mounts has the same CAD numbers and puts the hinge
// on y. An earlier version assumed exactly that (Ry(−90°)), 119° away from the
// truth; only recorded data settles it (docs/issues/2026_12_16_dual_head_wrong_hinge_axis.md).

import fs from 'node:fs';

export type Quaternion = [number, number, number, number]; // xyzw, as on the wire

export interface DualHeadExtrinsics {
  rotation_xyzw: Quaternion;
  // Translation of B's origin in A's frame, meters.
  translation_m: [number, number, number];
  // Provenance note: which calibration produced this value.
  source?: string;
}

// Rx(−90°): x_B → x_A, y_B → −z_A, z_B → +y_A. The translation is the symmetric
// bisector offset, 99.98 mm along each spin axis. A sanity reference and
// calibration seed, not what the replay uses.
export const NOMINAL_DUAL_HEAD_AB: DualHeadExtrinsics = {
  rotation_xyzw: [-Math.SQRT1_2, 0, 0, Math.SQRT1_2],
  translation_m: [0, 0.09998, -0.09998],
  source: 'CAD nominal, hinge on sensor x (docs/dual-vlp16-head.md)',
};

// The v1 printed head as measured: mean of 7 fits (parked and moving stretches of
// the four 2026-12-14 room walks), which agree to 0.35° and 3.4 mm. The position is less
// sure than that sounds: docs/dual-vlp16-head.md, "Two calibrations".
export const MEASURED_DUAL_HEAD_AB: DualHeadExtrinsics = {
  rotation_xyzw: [-0.70529, -0.01009, -0.00072, 0.70884],
  translation_m: [-0.0022, 0.1139, -0.1039],
  source: 'range-image fit over dual-room-walk 1-4, 2026-12-14 captures',
};

// Sensor A ← IMU. The IMU sits level on the head (its z is up when the head is
// upright) while A leans 45° about the hinge, so the mount is Rx(−45°). The tilt is
// measured from gravity. The IMU's heading on the plate is assumed square to the
// hinge: walk 1 pins it to about ±10°.
export const NOMINAL_A_FROM_IMU_XYZW: Quaternion = [-Math.sin(Math.PI / 8), 0, 0, Math.cos(Math.PI / 8)];

/** Sensor B ← IMU, from A's mount and the A/B extrinsic: R_AB⁻¹ · R_A←IMU. */
export function bFromImu(ab: DualHeadExtrinsics, aFromImu: Quaternion): Quaternion {
  const [x, y, z, w] = ab.rotation_xyzw;
  return multiplyQuaternions([-x, -y, -z, w], aFromImu);
}

/** Hamilton product a·b (xyzw): apply b first, then a. */
export function multiplyQuaternions(a: Quaternion, b: Quaternion): Quaternion {
  const [ax, ay, az, aw] = a;
  const [bx, by, bz, bw] = b;
  return [
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
    aw * bw - ax * bx - ay * by - az * bz,
  ];
}

export function isUnitQuaternion(value: unknown): value is Quaternion {
  return (
    Array.isArray(value) &&
    value.length === 4 &&
    value.every((v) => typeof v === 'number' && Number.isFinite(v)) &&
    Math.abs(Math.hypot(...(value as number[])) - 1) < 1e-2
  );
}

/** Quaternion (xyzw) → 3x3 rotation matrix (row-major). */
export function quaternionToMatrix(xyzw: Quaternion): number[] {
  const [x, y, z, w] = xyzw;
  return [
    1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
    2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
    2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y),
  ];
}

export interface ExtrinsicMatrix {
  // 3x3 row-major rotation.
  r: number[];
  // Translation (meters).
  t: [number, number, number];
  source?: string;
}

export function extrinsicMatrix(x: DualHeadExtrinsics): ExtrinsicMatrix {
  return { r: quaternionToMatrix(x.rotation_xyzw), t: x.translation_m, source: x.source };
}

/**
 * Transform B-frame points into A's frame, in place into `out` at `outOffset`
 * (float triples). `out` may be the same array as `points` only when the
 * regions do not overlap; callers normally append into a merged buffer.
 */
export function transformInto(
  m: ExtrinsicMatrix,
  points: Float64Array | Float32Array,
  out: Float64Array,
  outOffset: number,
): void {
  const n = points.length / 3;
  const [r00, r01, r02, r10, r11, r12, r20, r21, r22] = m.r;
  const [tx, ty, tz] = m.t;
  for (let i = 0; i < n; i += 1) {
    const px = points[i * 3];
    const py = points[i * 3 + 1];
    const pz = points[i * 3 + 2];
    out[outOffset + i * 3] = r00 * px + r01 * py + r02 * pz + tx;
    out[outOffset + i * 3 + 1] = r10 * px + r11 * py + r12 * pz + ty;
    out[outOffset + i * 3 + 2] = r20 * px + r21 * py + r22 * pz + tz;
  }
}

/** Load a calibrated extrinsic JSON file (same keys as DualHeadExtrinsics;
 * `pcv_align.dual_calibrate --json-out` writes them). */
export function loadExtrinsics(filePath: string): DualHeadExtrinsics {
  const raw = JSON.parse(fs.readFileSync(filePath, 'utf8')) as DualHeadExtrinsics;
  if (!Array.isArray(raw.rotation_xyzw) || raw.rotation_xyzw.length !== 4) {
    throw new Error(`${filePath}: rotation_xyzw must be a 4-element array`);
  }
  if (!Array.isArray(raw.translation_m) || raw.translation_m.length !== 3) {
    throw new Error(`${filePath}: translation_m must be a 3-element array`);
  }
  const norm = Math.hypot(...raw.rotation_xyzw);
  if (!Number.isFinite(norm) || norm === 0) {
    throw new Error(`${filePath}: rotation_xyzw is not a finite quaternion`);
  }
  return {
    rotation_xyzw: raw.rotation_xyzw.map((v) => v / norm) as DualHeadExtrinsics['rotation_xyzw'],
    translation_m: raw.translation_m,
    ...(raw.source ? { source: raw.source } : {}),
  };
}
