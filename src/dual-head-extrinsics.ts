// Dual-head extrinsics: the frozen sensor-B → sensor-A transform the merged-cloud
// pre-pipeline applies before odometry (docs/dual-vlp16-head.md). The user-facing
// architecture is explicit: the sensor-to-sensor extrinsic is calibrated ONCE
// offline (rigidity-gated hand-eye on a dedicated capture) and then HARD-CODED —
// the runtime never estimates it on the fly. This module owns that frozen value:
// the CAD-nominal seed ships in code, and a calibrated replacement is a JSON file
// (`--extrinsic-json`) with the same shape.
//
// Convention (docs/dual-vlp16-head.md, "pose of sensor B in sensor A's frame"):
//   p_A = R_AB · p_B + t_AB
// with R_AB = Ry(-90°) — the two mount planes form a right angle hinged on the
// tilt axis — and t_AB = (-99.98, 0, -99.98) mm, the pure bisector offset
// (|t| = 141.351 mm, the CAD-measured origin separation; each sensor's cloud
// origin sits 37.7 mm above its base per the VLP-16 manual).
//
// The point coordinates this transforms are the SpinAssembler's native sensor
// frames (x forward in the belt's azimuthal sense, y hinge axis, z out of the
// base plate), which is exactly the frame the CAD derivation used. The nominal
// assumes the two sensors' x azimuths correspond as bolted; the print/bolt
// misalignment the calibration removes (expected ≲1-2°, mm-scale) is well
// inside the convergence basin of the downstream ICP.

import fs from 'node:fs';

export interface DualHeadExtrinsics {  // Rotation as a unit quaternion, xyzw order (same convention as the wire
  // protocol's poses).
  rotation_xyzw: [number, number, number, number];
  // Translation of B's origin in A's frame, meters.
  translation_m: [number, number, number];
  // Provenance note: which calibration produced this value.
  source?: string;
}

// Ry(-90°) as xyzw quaternion: q = (0, sin(-45°), 0, cos(-45°)).
export const NOMINAL_DUAL_HEAD_AB: DualHeadExtrinsics = {
  rotation_xyzw: [0, -Math.SQRT1_2, 0, Math.SQRT1_2],
  translation_m: [-0.09998, 0, -0.09998],
  source: 'CAD nominal (docs/dual-vlp16-head.md, 2026-12-14)',
};

/** Quaternion (xyzw) → 3x3 rotation matrix (row-major). */
export function quaternionToMatrix(xyzw: [number, number, number, number]): number[] {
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

/** Load a calibrated extrinsic JSON file (same keys as DualHeadExtrinsics). */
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
