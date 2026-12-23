// What each reference walk scored on 2026-12-22, and how far from that a change may take it
// (docs/reference-walks.md says how to change these, and when not to).

import type { Engine, Score } from './run-walk.js';

export interface Baseline {
  walk: string;
  engine: Engine;
  voxel: number;
  calibration?: string; // src/head-calibration.ts; without: the default one
  spins: number; // exact: a lost spin is a bug
  bodyPointsRemoved: number;
  heading_deg: number;
  path_m: number;
  wall_mm: number;
  cells_per_1000: number;
  return_error_m?: number; // only for walks that come back to where they began
  return_error_deg?: number;
  end_m?: number; // how far from the start the rig was really put down: a property of the recording
}

// prettier-ignore
export const BASELINES: Baseline[] = [
  { walk: 'room', engine: 'kiss', voxel: 0.25, spins: 749, bodyPointsRemoved: 2192500, heading_deg: -282.4, path_m: 4.6, wall_mm: 12.7, cells_per_1000: 3.44 },
  { walk: 'room', engine: 'rko', voxel: 0.25, spins: 744, bodyPointsRemoved: 2198143, heading_deg: -283.3, path_m: 4.6, wall_mm: 12.3, cells_per_1000: 3.44 },
  { walk: 'room', engine: 'kiss', voxel: 0.1, spins: 749, bodyPointsRemoved: 2192500, heading_deg: -284.4, path_m: 4.5, wall_mm: 11.6, cells_per_1000: 3.27 },
  { walk: 'room', engine: 'rko', voxel: 0.1, spins: 744, bodyPointsRemoved: 2198143, heading_deg: -285.8, path_m: 4.6, wall_mm: 11.4, cells_per_1000: 3.24 },
  { walk: 'walk1', engine: 'kiss', voxel: 0.25, spins: 1634, bodyPointsRemoved: 4960651, heading_deg: 21.5, path_m: 8.2, wall_mm: 12.8, cells_per_1000: 2.59, return_error_m: 0.073, return_error_deg: 2.48, end_m: 0.021 },
  { walk: 'walk1', engine: 'rko', voxel: 0.25, spins: 1634, bodyPointsRemoved: 4962145, heading_deg: 20.3, path_m: 7.4, wall_mm: 12.6, cells_per_1000: 2.51, return_error_m: 0.022, return_error_deg: 0.81, end_m: 0.021 },
  { walk: 'walk1', engine: 'kiss', voxel: 0.1, spins: 1634, bodyPointsRemoved: 4960651, heading_deg: 18.1, path_m: 7.1, wall_mm: 11.3, cells_per_1000: 2.36, return_error_m: 0.045, return_error_deg: 2.94, end_m: 0.021 },
  { walk: 'walk1', engine: 'rko', voxel: 0.1, spins: 1634, bodyPointsRemoved: 4962145, heading_deg: 20.1, path_m: 7.1, wall_mm: 11.6, cells_per_1000: 2.49, return_error_m: 0.001, return_error_deg: 0.26, end_m: 0.021 },
  { walk: 'house', engine: 'kiss', voxel: 0.25, spins: 2618, bodyPointsRemoved: 7861446, heading_deg: -723.3, path_m: 41.6, wall_mm: 15.1, cells_per_1000: 5.76, return_error_m: 0.021, return_error_deg: 1.23, end_m: 0.227 },
  { walk: 'house', engine: 'rko', voxel: 0.25, spins: 2613, bodyPointsRemoved: 7881109, heading_deg: -722.8, path_m: 42.1, wall_mm: 14.3, cells_per_1000: 5.41, return_error_m: 0.025, return_error_deg: 0.8, end_m: 0.227 },
  { walk: 'house', engine: 'kiss', voxel: 0.1, spins: 2618, bodyPointsRemoved: 7861446, heading_deg: -723.5, path_m: 41.9, wall_mm: 12.2, cells_per_1000: 4.69, return_error_m: 0.03, return_error_deg: 1.82, end_m: 0.227 },
  { walk: 'house', engine: 'rko', voxel: 0.1, spins: 2613, bodyPointsRemoved: 7881109, heading_deg: -723.2, path_m: 42.0, wall_mm: 11.3, cells_per_1000: 4.44, return_error_m: 0.014, return_error_deg: 1.45, end_m: 0.227 },
  // With Velodyne's laser heights, 2026-12-23.
  { walk: 'room', engine: 'kiss', voxel: 0.25, calibration: 'heights', spins: 749, bodyPointsRemoved: 2200206, heading_deg: -282.4, path_m: 4.6, wall_mm: 11.7, cells_per_1000: 3.39 },
  { walk: 'room', engine: 'rko', voxel: 0.1, calibration: 'heights', spins: 744, bodyPointsRemoved: 2205577, heading_deg: -285.8, path_m: 4.5, wall_mm: 11.8, cells_per_1000: 3.16 },
  { walk: 'walk1', engine: 'kiss', voxel: 0.25, calibration: 'heights', spins: 1634, bodyPointsRemoved: 4987546, heading_deg: 21.5, path_m: 7.7, wall_mm: 11.1, cells_per_1000: 2.43, return_error_m: 0.067, return_error_deg: 2.22, end_m: 0.021 },
  { walk: 'walk1', engine: 'rko', voxel: 0.1, calibration: 'heights', spins: 1634, bodyPointsRemoved: 4988300, heading_deg: 19.8, path_m: 7.1, wall_mm: 11.3, cells_per_1000: 2.45, return_error_m: 0.003, return_error_deg: 0.32, end_m: 0.021 },
  { walk: 'house', engine: 'rko', voxel: 0.1, calibration: 'heights', spins: 2613, bodyPointsRemoved: 7899233, heading_deg: -723.5, path_m: 42.0, wall_mm: 10.8, cells_per_1000: 4.38, return_error_m: 0.013, return_error_deg: 1.42, end_m: 0.227 },
];

/** Everything that is wrong with a score; empty when the walk still comes out as it did. */
export function faults(score: Score, base: Baseline): string[] {
  const found: string[] = [];
  const near = (name: string, got: number | null, want: number, by: number, unit: string): void => {
    // Written so that a missing or NaN score is a fault.
    if (!(got !== null && Math.abs(got - want) <= by)) found.push(`${name} ${got?.toFixed(3) ?? 'missing'} ${unit}, expected ${want} +- ${by}`);
  };
  const below = (name: string, got: number | null, was: number, limit: number, unit: string): void => {
    if (!(got !== null && got <= limit)) found.push(`${name} ${got?.toFixed(3) ?? 'missing'} ${unit}, limit ${limit.toFixed(3)} (was ${was})`);
  };
  near('spins', score.spins, base.spins, 0, '');
  near('spins stored by the server', score.stored, base.spins, 0, '');
  // Exact as well. Which points fall inside the cylinder follows from the gyro, the mounts and the pairing, so
  // this notices a small change there that the map itself hardly shows.
  near('operator points removed', score.bodyPointsRemoved, base.bodyPointsRemoved, 0, '');
  near('heading', score.heading_deg, base.heading_deg, 1.5, 'deg');
  near('path', score.path_m, base.path_m, 0.05 * base.path_m, 'm');
  below('wall thickness', score.wall_mm, base.wall_mm, 1.03 * base.wall_mm, 'mm');
  below('cells per 1,000 points', score.cells_per_1000, base.cells_per_1000, 1.03 * base.cells_per_1000, '');
  if (base.return_error_m !== undefined) below('return error', score.return_error_m, base.return_error_m, base.return_error_m + 0.015, 'm');
  if (base.return_error_deg !== undefined) below('return error', score.return_error_deg, base.return_error_deg, base.return_error_deg + 0.75, 'deg');
  if (base.end_m !== undefined) near('the real end', score.true_end_to_start_m, base.end_m, 0.015, 'm from the start');
  return found;
}
