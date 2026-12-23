// How lidar B is turned on the head relative to A, from recordings in which both saw the same walls.
// Its position comes from the CAD: the two share too little floor and ceiling to see it.
// For the `extrinsic` of a calibration in src/head-calibration.ts. Run it again after anything on
// the head was moved, or for a new laser table (docs/dual-vlp16-head.md, "Two calibrations").
//
//   npx tsx scripts/fit-head.ts --calibration heights <recording> [<recording>...]
//
// Prints a fit for each recording and their mean; it changes nothing. The mean is only worth
// something when the fits agree. The fitting is in clients/rko-lio/pcv_rko_lio/head_fit.py.

import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import process from 'node:process';

import { DeskewWorker } from '../src/deskew-worker.js';
import { NOMINAL_DUAL_HEAD_AB, bFromImu, type DualHeadExtrinsics, type Quaternion } from '../src/dual-head-extrinsics.js';
import { deskewToCommonStart, headCapture } from '../src/dual-head-join.js';
import { DEFAULT_CALIBRATION, calibrationNamed, type HeadCalibration } from '../src/head-calibration.js';
import { readRawJournal } from '../src/raw-journal.js';
import { recordingFile } from '../src/recordings.js';
import { imuOf, pairsOf } from './rko-walk.js';

const ROOT = path.resolve(import.meta.dirname, '..');
const BINS = 900;
const RANGE_M = { min: 0.7, max: 12 };
const TAKE_ONE_IN = 4;
// Parked, every spin says the same again, and one spot would outweigh the walk.
const MOVED_M = 0.03;
const IMU_LEAD_US = 5_000_000;

interface Fit extends DualHeadExtrinsics {
  residual_mm: number;
  pairs: number;
  off_cad_deg: number[]; // about A's x (the hinge), y and z
  quarters_off_cad_deg: number[][]; // each quarter of the walk by itself
}

// measured: as the laser saw it, which tells laser and direction. corrected: where the point goes.
function gridOf(measured: Float64Array, corrected: Float64Array): Float32Array {
  const grid = new Float32Array(16 * BINS * 3).fill(NaN);
  for (let i = 0; i < measured.length; i += 3) {
    const [x, y, z] = [measured[i], measured[i + 1], measured[i + 2]];
    const range = Math.hypot(x, y, z);
    if (range < RANGE_M.min || range > RANGE_M.max) continue;
    const laser = Math.round(((Math.asin(z / range) * 180) / Math.PI + 15) / 2);
    if (laser < 0 || laser > 15) continue;
    const bin = Math.floor((Math.atan2(y, x) / (2 * Math.PI) + 1) * BINS) % BINS;
    grid.set([corrected[i], corrected[i + 1], corrected[i + 2]], (laser * BINS + bin) * 3);
  }
  return grid;
}

function moved(before: Float32Array | null, now: Float32Array): boolean {
  if (!before) return true;
  const changes: number[] = [];
  for (let i = 0; i < now.length; i += 3 * 7) {
    const change = Math.abs(Math.hypot(now[i], now[i + 1], now[i + 2]) - Math.hypot(before[i], before[i + 1], before[i + 2]));
    if (Number.isFinite(change)) changes.push(change);
  }
  changes.sort((x, y) => x - y);
  return changes.length === 0 || changes[changes.length >> 1] > MOVED_M;
}

export async function fitHead(recording: string, calibration: HeadCalibration): Promise<Fit> {
  const a = readRawJournal(recordingFile(recording, 'a'));
  const b = readRawJournal(recordingFile(recording, 'b'));
  const capture = headCapture(a.header.create_raw_capture);
  const offsetUs = capture.imu?.offsetUs;
  if (!capture.imu || offsetUs === undefined) throw new Error(`${recording}: recorded without the IMU`);
  const imu = imuOf(a);
  const worker = new DeskewWorker({
    cwd: path.join(ROOT, 'clients/kiss-icp'),
    python: process.env.ODOM_WORKER_PYTHON ?? path.join(ROOT, 'clients/kiss-icp/.venv/bin/python'),
    ...capture.imu,
  });
  const file = path.join(fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-fit-head-')), 'grids');
  const out = fs.openSync(file, 'w');
  try {
    await worker.ready();
    const mountB = bFromImu(calibration.extrinsic, capture.aFromImuXyzw);
    let [fed, turn] = [0, 0];
    let last: Float32Array | null = null;
    for (const pair of pairsOf(a, b, a.frames[0].wallUs, Infinity, calibration)) {
      for (; fed < imu.length && imu[fed].wallUs <= pair.a.arrivalUs + IMU_LEAD_US; fed += 1) worker.sendImu(imu[fed].records);
      if (!pair.b || (turn += 1) % TAKE_ONE_IN !== 0) continue;
      const seen = gridOf(pair.a.spin.points, pair.a.spin.points);
      if (!moved(last, seen)) continue;
      const offsetBUs = offsetUs + pair.a.spin.timestampUs + pair.lagUs - pair.b.spin.timestampUs;
      const correct = (spin: typeof pair.a.spin, delayUs: number, clockUs: number, mount: Quaternion) =>
        deskewToCommonStart(worker, spin, delayUs, { offsetUs: clockUs, lidarFromImuXyzw: mount });
      const cloudA = await correct(pair.a.spin, Math.max(0, -pair.lagUs), offsetUs, capture.aFromImuXyzw);
      const cloudB = await correct(pair.b.spin, Math.max(0, pair.lagUs), offsetBUs, mountB);
      if (!cloudA.applied || !cloudB.applied) continue;
      last = seen;
      fs.writeSync(out, new Uint8Array(gridOf(pair.a.spin.points, cloudA.points).buffer));
      fs.writeSync(out, new Uint8Array(gridOf(pair.b.spin.points, cloudB.points).buffer));
    }
    const python = process.env.RKO_WORKER_PYTHON ?? path.join(ROOT, 'clients/rko-lio/.venv/bin/python');
    const found = execFileSync(python, ['-m', 'pcv_rko_lio.head_fit', file, '--bins', String(BINS), '--start', JSON.stringify({ ...calibration.extrinsic, translation_m: NOMINAL_DUAL_HEAD_AB.translation_m })], {
      cwd: path.join(ROOT, 'clients/rko-lio'), encoding: 'utf8',
    });
    return JSON.parse(found) as Fit;
  } finally {
    worker.close();
    fs.closeSync(out);
    fs.rmSync(path.dirname(file), { recursive: true, force: true });
  }
}

export function meanOf(fits: DualHeadExtrinsics[]): DualHeadExtrinsics {
  // The fits are within a degree or so of each other, where averaging quaternions is exact enough.
  const sum = [0, 0, 0, 0];
  for (const { rotation_xyzw: q } of fits) {
    const sign = q.reduce((dot, v, i) => dot + v * fits[0].rotation_xyzw[i], 0) < 0 ? -1 : 1;
    q.forEach((v, i) => (sum[i] += sign * v));
  }
  const size = Math.hypot(...sum);
  const t = [0, 1, 2].map((i) => fits.reduce((total, f) => total + f.translation_m[i], 0) / fits.length);
  return { rotation_xyzw: sum.map((v) => v / size) as Quaternion, translation_m: t as [number, number, number] };
}

const degrees = (v: number[]): string => v.map((d) => d.toFixed(2).padStart(6)).join('');
const spread = (all: number[][]): number[] => [0, 1, 2].map((i) => Math.max(...all.map((q) => q[i])) - Math.min(...all.map((q) => q[i])));

async function main(): Promise<void> {
  const args = process.argv.slice(2);
  let calibration = DEFAULT_CALIBRATION;
  if (args[0] === '--calibration') calibration = calibrationNamed(args.splice(0, 2)[1]);
  if (args.length === 0 || args.some((arg) => arg.startsWith('-'))) throw new Error('usage: fit-head [--calibration <name>] <recording>...');
  console.log(`laser table of "${calibration.name}". B's turn away from the CAD, degrees about x (hinge), y, z:`);
  const fits: Fit[] = [];
  for (const recording of args) {
    const fit = await fitHead(recording, calibration);
    fits.push(fit);
    console.log(
      `${degrees(fit.off_cad_deg)}   x ${(1000 * fit.translation_m[0]).toFixed(1)} mm, ${fit.pairs} pairs of spins, off by ${fit.residual_mm.toFixed(1)} mm, ` +
        `quarters differ by up to${degrees(spread(fit.quarters_off_cad_deg))}  ${recording}`,
    );
  }
  const mean = meanOf(fits);
  console.log(JSON.stringify({
    rotation_xyzw: mean.rotation_xyzw.map((v) => Number(v.toFixed(5))),
    translation_m: mean.translation_m.map((v) => Number(v.toFixed(4))),
  }));
}

if (process.argv[1] && path.basename(process.argv[1]) === 'fit-head.ts') {
  main().catch((error: Error) => {
    console.error(error.message);
    process.exit(1);
  });
}
