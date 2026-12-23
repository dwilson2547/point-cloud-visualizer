// Ways to turn the head's two packet streams into one cloud, by name, so that maps can be made with
// either and compared (docs/dual-vlp16-head.md, "Two calibrations"). The raw recordings are the same
// for all of them.

import { MEASURED_DUAL_HEAD_AB, type DualHeadExtrinsics } from './dual-head-extrinsics.js';
import type { LaserCalibration } from './vlp32-calibration.js';

export interface HeadCalibration {
  name: string;
  laserHeightsM?: readonly number[]; // by laserId; without: every laser fires from the sensor's origin
  extrinsic: DualHeadExtrinsics;
}

// VLP-16 user manual (63-9243), table 9-1, "Vertical Correction"; the same for the Puck LITE.
export const VLP16_LASER_HEIGHTS_M: readonly number[] = [
  11.2, -0.7, 9.7, -2.2, 8.1, -3.7, 6.6, -5.1, 5.1, -6.6, 3.7, -8.1, 2.2, -9.7, 0.7, -11.2,
].map((mm) => mm / 1000);

export const PLAIN: HeadCalibration = { name: 'plain', extrinsic: MEASURED_DUAL_HEAD_AB };

// The same alignment on purpose. Refitted ones were tried and made no better maps (docs/dual-vlp16-head.md).
export const HEIGHTS: HeadCalibration = {
  name: 'heights',
  laserHeightsM: VLP16_LASER_HEIGHTS_M,
  extrinsic: MEASURED_DUAL_HEAD_AB,
};

export const DEFAULT_CALIBRATION = PLAIN;
const ALL = [PLAIN, HEIGHTS];
export const CALIBRATION_NAMES = ALL.map((c) => c.name).join('|');

export function calibrationNamed(name: string | undefined): HeadCalibration {
  const found = ALL.find((c) => c.name === name);
  if (!found) throw new Error(`--calibration takes ${CALIBRATION_NAMES}, got "${name ?? ''}"`);
  return found;
}

/** The lasers as recorded, with the calibration's heights. */
export function lasersFor(recorded: LaserCalibration[], calibration: HeadCalibration): LaserCalibration[] {
  const heights = calibration.laserHeightsM;
  return heights ? recorded.map((laser) => ({ ...laser, heightOffsetMeters: heights[laser.laserId] })) : recorded;
}

/** What a map's name gets, so that maps of both kinds can lie side by side: nothing for the default. */
export const mapSuffix = (calibration: HeadCalibration): string =>
  calibration === DEFAULT_CALIBRATION ? '' : `-${calibration.name}`;
