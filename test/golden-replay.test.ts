import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';
import { execFileSync } from 'node:child_process';

import { batchHeadersFromLogBuffer, reservePort, startServer, stopServer } from './helpers.js';
import { recordingFile } from '../src/recordings.js';
import { skipWithout } from './recordings.js';

// Golden replay: the real end-to-end regression test.
//
// Replays 60 s of a real captured journal (the July house walk, gyro-deskewed,
// the pipeline's best verified capture) through a sandboxed server and the real
// KISS-ICP odometry worker, then asserts the odometry reproduces the committed
// golden trajectory (test/fixtures/golden-batterywalk-180-240.json) and passes
// physics sanity. Journal replay through unchanged code is deterministic, so any
// change that alters spin assembly, deskew, matching or ingest shows up here as
// a delta-mismatch failure — the "tweak broke the whole project" case the unit
// tests cannot see.
//
// Skips when the journal or fixture is absent (data/ is per-host) or when
// SKIP_GOLDEN=1. Runtime ~80 s: server boot + 60 s real-time replay (the worker
// drains at ~10 Hz; faster pacing bursts past the spin queue and drops frames,
// which would break the comparison by construction).

const ROOT = path.resolve(import.meta.dirname, '..');
const JOURNAL = recordingFile('vlp16-batterywalk3-2026-12-13', 'a');
const FIXTURE = path.join(ROOT, 'test', 'fixtures', 'golden-batterywalk-180-240.json');
const SKIP = process.env.SKIP_GOLDEN === '1' || skipWithout(JOURNAL, FIXTURE);

interface GoldenPose {
  t: number[];
  q: number[]; // xyzw
  n: number;
}

function quatToMatrix(q: number[]): number[][] {
  const [x, y, z, w] = q;
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
  ];
}

function matMul(a: number[][], b: number[][]): number[][] {
  return a.map((row) => b[0].map((_, j) => row.reduce((sum, v, k) => sum + v * b[k][j], 0)));
}

function transpose(m: number[][]): number[][] {
  return m.map((_, i) => m.map((row) => row[i]));
}

function rotationAngleDeg(m: number[][]): number {
  const trace = m[0][0] + m[1][1] + m[2][2];
  return (Math.acos(Math.min(1, Math.max(-1, (trace - 1) / 2)))) * (180 / Math.PI);
}

/** Relative motion D_k = T_k^-1 T_{k+1} of consecutive poses. */
function relativeMotion(set: GoldenPose[], k: number): { rD: number[][]; tD: number[] } {
  const rk = transpose(quatToMatrix(set[k].q));
  const rD = matMul(rk, quatToMatrix(set[k + 1].q));
  const d = [
    set[k + 1].t[0] - set[k].t[0],
    set[k + 1].t[1] - set[k].t[1],
    set[k + 1].t[2] - set[k].t[2],
  ];
  const tD = [0, 1, 2].map((j) => d[0] * quatToMatrix(set[k].q)[0][j]
    + d[1] * quatToMatrix(set[k].q)[1][j]
    + d[2] * quatToMatrix(set[k].q)[2][j]);
  return { rD, tD };
}

test('golden replay reproduces the verified odometry trajectory', { skip: SKIP }, async (t) => {
  const golden = JSON.parse(fs.readFileSync(FIXTURE, 'utf8')) as {
    journal_session: string;
    skip_seconds: number;
    max_seconds: number;
    batches: number;
    path_m: number;
    z_std_m: number;
    poses: GoldenPose[];
  };

  const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-golden-'));
  t.after(() => fs.rmSync(dataDir, { recursive: true, force: true }));

  const port = await reservePort();
  const server = await startServer(port, dataDir);
  t.after(() => stopServer(server));

  const replaySession = `golden-replay-test-${process.pid}`;
  execFileSync(
    'npx',
    [
      'tsx', 'scripts/replay-raw-capture.ts',
      '--session-id', golden.journal_session,
      '--replay-session-id', replaySession,
      '--server-url', `ws://127.0.0.1:${port}/ws/ingest`,
      '--skip-seconds', String(golden.skip_seconds),
      '--max-seconds', String(golden.max_seconds),
      '--speed', '1',
    ],
    { cwd: ROOT, stdio: 'pipe' },
  );

  // fetch the replayed session's log and pull just the pose headers
  const res = await fetch(`http://127.0.0.1:${port}/sessions/${replaySession}/log`);
  assert.equal(res.status, 200, 'replayed session log is fetchable');
  const headers = batchHeadersFromLogBuffer(Buffer.from(await res.arrayBuffer()));
  assert.ok(headers.length > 400, `expected several hundred batches, got ${headers.length}`);

  const poses: GoldenPose[] = headers.map((h) => {
    const pose = h.pose as { translation_m: number[]; rotation_xyzw: number[] };
    return {
      t: pose.translation_m,
      q: pose.rotation_xyzw,
      n: h.point_count as number,
    };
  });

  // physics sanity — a usable result, not merely a deterministic one
  const pos = poses.map((p) => p.t);
  const steps: number[] = [];
  for (let i = 1; i < pos.length; i++) {
    steps.push(Math.hypot(pos[i][0] - pos[i - 1][0], pos[i][1] - pos[i - 1][1], pos[i][2] - pos[i - 1][2]));
  }
  const pathLength = steps.reduce((a, b) => a + b, 0);
  const meanZ = pos.reduce((a, p) => a + p[2], 0) / pos.length;
  const zStd = Math.sqrt(pos.reduce((s, p) => s + (p[2] - meanZ) ** 2, 0) / pos.length);
  const speeds = steps.slice(0, -1).map((s) => s * 10).sort((a, b) => a - b);
  const p95 = speeds[Math.floor(speeds.length * 0.95)];

  assert.ok(pathLength < golden.path_m * 1.2 && pathLength > golden.path_m * 0.8,
    `path ${pathLength.toFixed(1)} m outside the golden band around ${golden.path_m.toFixed(1)} m`);
  assert.ok(zStd < 0.5, `z-std ${zStd.toFixed(2)} m — odometry diverging vertically (deskew broken?)`);
  assert.ok(p95 < 3, `p95 inter-batch speed ${p95.toFixed(2)} m/s — trajectory not physically plausible`);

  // trajectory regression: consecutive-pose relative motions must match the golden.
  // The first 25 batches are warm-up (cold-start KISS-ICP vs the live capture's
  // warmed-up local map). The gyro-arrival hold is wall-clock dependent, so a few
  // spins per run deskew on the fallback path — the distribution, not the worst
  // case, carries the signal: a broken pipeline diverges everywhere, hold noise
  // only at the tail.
  const warmup = 25;
  const compare = Math.min(poses.length, golden.poses.length) - 1;
  const dpos: number[] = [];
  const drot: number[] = [];
  for (let k = warmup; k < compare; k++) {
    const live = relativeMotion(poses, k);
    const gold = relativeMotion(golden.poses, k);
    dpos.push(Math.hypot(live.tD[0] - gold.tD[0], live.tD[1] - gold.tD[1], live.tD[2] - gold.tD[2]));
    drot.push(rotationAngleDeg(matMul(live.rD, transpose(gold.rD))));
  }
  const pct = (arr: number[], p: number) => arr.slice().sort((a, b) => a - b)[Math.floor(arr.length * p)];
  console.log(`golden delta distribution: pos p50 ${(pct(dpos, 0.5) * 1000).toFixed(1)}mm `
    + `p95 ${(pct(dpos, 0.95) * 1000).toFixed(1)}mm p99 ${(pct(dpos, 0.99) * 1000).toFixed(1)}mm `
    + `max ${(Math.max(...dpos) * 1000).toFixed(1)}mm | rot p95 ${pct(drot, 0.95).toFixed(4)}deg `
    + `max ${Math.max(...drot).toFixed(4)}deg`);
  assert.ok(pct(dpos, 0.95) < 0.06,
    `trajectory diverged from golden: p95 per-batch position delta ${(pct(dpos, 0.95) * 1000).toFixed(1)} mm`);
  assert.ok(pct(dpos, 0.99) < 0.12,
    `trajectory diverged from golden: p99 per-batch position delta ${(pct(dpos, 0.99) * 1000).toFixed(1)} mm`);
  assert.ok(Math.max(...dpos) < 0.25,
    `trajectory diverged from golden: worst per-batch position delta ${(Math.max(...dpos) * 1000).toFixed(1)} mm`);
  assert.ok(pct(drot, 0.95) < 2.5,
    `trajectory diverged from golden: p95 per-batch rotation delta ${pct(drot, 0.95).toFixed(4)} deg`);
  assert.ok(Math.max(...drot) < 5,
    `trajectory diverged from golden: worst per-batch rotation delta ${Math.max(...drot).toFixed(4)} deg`);
});
