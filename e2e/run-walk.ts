// Takes a recording the whole way: both lidars and the IMU through one of the two pipelines into a real
// server, and scores the map that the server stored (docs/reference-walks.md).

import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';

import { rkoWalk } from '../scripts/rko-walk.js';
import { replayMergedDual } from '../scripts/replay-merged-dual.js';
import { DEFAULT_BODY_CYLINDER } from '../src/body-filter.js';
import { DEFAULT_CALIBRATION } from '../src/head-calibration.js';
import { reservePort, startServer, stopServer } from '../test/helpers.js';
import { recordingFile } from '../src/recordings.js';

export const ROOT = path.resolve(import.meta.dirname, '..');
export const PYTHON_KISS = process.env.ODOM_WORKER_PYTHON ?? path.join(ROOT, 'clients/kiss-icp/.venv/bin/python');
export const PYTHON_RKO = process.env.RKO_WORKER_PYTHON ?? path.join(ROOT, 'clients/rko-lio/.venv/bin/python');

export type Engine = 'kiss' | 'rko';

// Short names for the reference walks; any other name is a recording's own.
const REFERENCE: Record<string, string> = { room: 'test-room', walk1: 'test-walk1', house: 'walk-2026-12-20-221715' };
export const recordingFor = (walk: string): string => REFERENCE[walk] ?? walk;

// What compare.py measures; null where a walk does not end in sight of its start.
export interface Score {
  spins: number;
  stored: number; // spins the server says it has
  bodyPointsRemoved: number;
  seconds: number;
  path_m: number;
  jitter_mm: number;
  heading_deg: number;
  match_share: number;
  true_end_to_start_m: number | null;
  return_error_m: number | null;
  return_error_deg: number | null;
  rest_wander_m: number | null; // spread of the poses while the rig is parked
  cells_per_1000: number;
  wall_mm: number;
}

export async function runWalk(walk: string, engine: Engine, voxelSize: number, calibration = DEFAULT_CALIBRATION): Promise<Score> {
  const [journalA, journalB] = [recordingFile(recordingFor(walk), 'a'), recordingFile(recordingFor(walk), 'b')];
  const dataDir = fs.mkdtempSync(path.join(process.env.PCV_E2E_KEEP ?? os.tmpdir(), `pcv-e2e-${walk}-${engine}-${voxelSize}-`));
  const started = Date.now();
  try {
    const port = await reservePort();
    const server = await startServer(port, dataDir);
    const serverUrl = `ws://127.0.0.1:${port}/ws/ingest`;
    let bodyPointsRemoved: number;
    let stored: { closed: boolean; pointBatches: number } | undefined;
    try {
      // The same calls as join-walk --remove-body and rko-walk.
      ({ bodyPointsRemoved } =
        engine === 'kiss'
          ? await replayMergedDual({
              journalAPath: journalA, journalBPath: journalB, serverUrl, replaySessionId: 'map', voxelSize, calibration, removeBody: DEFAULT_BODY_CYLINDER,
            })
          : await rkoWalk({
              journalA, journalB, output: { serverUrl, sessionId: 'map' }, params: [`voxel_size=${voxelSize}`], calibration, removeBody: DEFAULT_BODY_CYLINDER,
            }));
      const sessions = (await (await fetch(`http://127.0.0.1:${port}/sessions`)).json()) as { sessionId: string; closed: boolean; pointBatches: number }[];
      stored = sessions.find((s) => s.sessionId === 'map');
    } finally {
      await stopServer(server);
    }
    if (!stored?.closed) throw new Error('the server did not finish the map');
    const out = execFileSync(PYTHON_RKO, ['-m', 'pcv_rko_lio.compare', '--json', '--data-dir', dataDir, 'map'], {
      cwd: path.join(ROOT, 'clients/rko-lio'), encoding: 'utf8',
    });
    return { ...JSON.parse(out), stored: stored.pointBatches, bodyPointsRemoved, seconds: Math.round((Date.now() - started) / 1000) };
  } finally {
    if (!process.env.PCV_E2E_KEEP) fs.rmSync(dataDir, { recursive: true, force: true });
  }
}
