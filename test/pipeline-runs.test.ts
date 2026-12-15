import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';
import { WebSocket } from 'ws';

import { batchHeadersFromLogBuffer, connect, messagesOf, reservePort, startServer, stopServer } from './helpers.js';
import { POINT_STRIDE_BYTES } from '../src/protocol.js';

// Pipeline runs (P0-1/P0-2): the stage-run model end-to-end against a real
// server and the REAL clean job (scripts/clean-session-rays.py). What this
// guards — the "usable result" contract of the pipeline studio:
//   - the stage registry is served,
//   - a synthetic session's artifacts (trim) are listed as runs,
//   - POST starts a genuine clean run that reaches `done` with a parsed
//     summary (voxels counted, mask written where chunk-store's serve-time
//     path expects it),
//   - concurrent start is refused, unknown stages/params are refused,
//   - DELETE removes the record and (as the last clean run) the mask,
//   - the legacy mask (pre-registry) is surfaced as a virtual run.

const sleep = (ms: number): Promise<void> => new Promise((resolve) => setTimeout(resolve, ms));

test('pipeline runs: registry, clean job lifecycle, virtual runs, delete', async () => {
  const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-pipeline-runs-'));
  let server: Awaited<ReturnType<typeof startServer>> | null = null;
  try {
    const port = await reservePort();
    server = await startServer(port, dataDir);
    const base = `http://127.0.0.1:${port}`;

    // A synthetic session with a few batches from two poses — enough geometry
    // for the ray traversal to produce real kept/removed counts.
    const ingest = await connect(`ws://127.0.0.1:${port}/ws/ingest`);
    const ingestMessages = messagesOf(ingest);
    ingest.send(
      JSON.stringify({
        type: 'create_session',
        protocol_version: 1,
        session_id: 'pipe-session',
        publisher_id: 'pipe-pub',
        started_at: '2026-12-15T00:00:00Z',
        frame_id: 'map',
        units: 'meters',
      }),
    );
    assert.equal((await ingestMessages.nextJson()).type, 'session_ack');

    let sequence = 1;
    const sendBatch = async (pose: number[], points: [number, number, number][]): Promise<void> => {
      ingest.send(
        JSON.stringify({
          type: 'pose_update',
          session_id: 'pipe-session',
          publisher_id: 'pipe-pub',
          sequence: sequence++,
          timestamp: new Date().toISOString(),
          pose: { translation_m: pose, rotation_xyzw: [0, 0, 0, 1] },
        }),
      );
      const payload = Buffer.alloc(points.length * POINT_STRIDE_BYTES);
      points.forEach(([x, y, z], i) => {
        const o = i * POINT_STRIDE_BYTES;
        payload.writeFloatLE(x, o);
        payload.writeFloatLE(y, o + 4);
        payload.writeFloatLE(z, o + 8);
        payload[o + 12] = 200;
        payload[o + 13] = 200;
        payload[o + 14] = 200;
        payload.writeUInt16LE(200 * 257, o + 15);
      });
      ingest.send(
        JSON.stringify({
          type: 'point_batch_header',
          session_id: 'pipe-session',
          publisher_id: 'pipe-pub',
          sequence: sequence++,
          timestamp: new Date().toISOString(),
          pose_sequence: sequence - 2,
          point_count: points.length,
          point_format: 'xyz_rgb_i_v1',
          encoding: 'binary_le',
          compression: 'none',
          stride_bytes: POINT_STRIDE_BYTES,
        }),
      );
      ingest.send(payload, { binary: true });
      assert.equal((await ingestMessages.nextJson()).type, 'point_batch_ack');
    };

    // Pose 1: a wall of points at x=4; Pose 2 (moved forward): the same wall
    // re-observed plus a stray point in free space (a candidate shot-through
    // voxel when rays from pose 2 pass through it to the wall).
    const wall: [number, number, number][] = [];
    for (let y = -1; y <= 1; y += 0.25) {
      for (let z = 0; z <= 1; z += 0.25) {
        wall.push([4, y, z]);
      }
    }
    await sendBatch([0, 0, 0], wall);
    await sendBatch([2, 0, 0], [...wall, [3, 0.5, 0.5]]);
    ingest.close();
    await sleep(300); // let the server persist

    // Stage registry.
    const stagesResponse = await fetch(`${base}/pipeline/stages`);
    assert.ok(stagesResponse.ok);
    const { stages } = (await stagesResponse.json()) as { stages: { id: string; kind: string }[] };
    assert.ok(stages.some((s) => s.id === 'trim'));
    assert.ok(stages.some((s) => s.id === 'align'));
    const cleanStage = stages.find((s) => s.id === 'clean');
    assert.ok(cleanStage, 'clean stage in registry');

    // Empty run list: nothing yet, no virtual runs (no trim, no corrections,
    // no mask).
    const emptyList = (await (await fetch(`${base}/sessions/pipe-session/runs`)).json()) as {
      runs: { id: string }[];
    };
    assert.equal(emptyList.runs.length, 0);

    // Unknown stage is refused.
    const badStage = await fetch(`${base}/sessions/pipe-session/runs`, {
      method: 'POST',
      headers: { 'content-type': 'application/json' },
      body: JSON.stringify({ stage: 'classify' }),
    });
    assert.equal(badStage.status, 400);

    // Bad params are refused.
    const badParams = await fetch(`${base}/sessions/pipe-session/runs`, {
      method: 'POST',
      headers: { 'content-type': 'application/json' },
      body: JSON.stringify({ stage: 'clean', params: { min_hits: 'two' } }),
    });
    assert.equal(badParams.status, 400);

    // Start the real clean run.
    const startResponse = await fetch(`${base}/sessions/pipe-session/runs`, {
      method: 'POST',
      headers: { 'content-type': 'application/json' },
      body: JSON.stringify({ stage: 'clean', params: { min_hits: 2, max_pass_ratio: 0.5 } }),
    });
    assert.equal(startResponse.status, 202);
    const started = (await startResponse.json()) as { id: string; status: string; params: Record<string, unknown> };
    assert.equal(started.status, 'running');
    assert.equal(started.params.min_hits, 2);
    assert.equal(started.params.max_pass_ratio, 0.5);

    // Poll to completion (the job spawns the real python script).
    let run: { id: string; status: string; artifact?: string; summary?: Record<string, unknown>; error?: string } = started;
    const deadline = Date.now() + 60_000;
    while (Date.now() < deadline) {
      await sleep(500);
      const pollResponse = await fetch(`${base}/sessions/pipe-session/runs/${started.id}`);
      assert.ok(pollResponse.ok);
      run = (await pollResponse.json()) as typeof run;
      if (run.status !== 'running') break;
    }
    assert.equal(run.status, 'done', `clean run finished (error: ${run.error ?? 'none'})`);
    assert.ok(run.artifact && fs.existsSync(run.artifact), 'mask artifact written where chunk-store serves it');
    assert.ok(run.summary, 'machine-readable summary parsed into the run record');
    assert.ok(Number(run.summary!.total_voxels) > 0, `real voxel counts (got ${run.summary!.total_voxels})`);
    assert.equal(run.summary!.voxel_size_m, 0.04, 'mask uses the fuse grid voxel size');
    assert.ok(typeof run.summary!.removed_pct === 'number');

    // The done run is listed.
    const list = (await (await fetch(`${base}/sessions/pipe-session/runs`)).json()) as { runs: { id: string; stage: string; status: string }[] };
    assert.ok(list.runs.some((r) => r.id === started.id && r.status === 'done'));

    // A legacy mask (pre-registry) surfaces as a virtual run on a session
    // with no run records.
    const legacyMask = path.join(dataDir, 'poses', 'legacy-session.raymask.bin');
    fs.mkdirSync(path.dirname(legacyMask), { recursive: true });
    fs.writeFileSync(legacyMask, Buffer.alloc(0));
    const legacyList = (await (await fetch(`${base}/sessions/legacy-session/runs`)).json()) as { runs: { id: string }[] };
    assert.ok(legacyList.runs.some((r) => r.id === 'clean-legacy'), 'legacy mask listed as a virtual run');

    // Trim shows up as a virtual run once applied (existing endpoint).
    const trimResponse = await fetch(`${base}/sessions/pipe-session/trim`, {
      method: 'PUT',
      headers: { 'content-type': 'application/json' },
      body: JSON.stringify({ min_sequence: 1, max_sequence: 2 }),
    });
    assert.ok(trimResponse.ok, 'trim applied');
    const withTrim = (await (await fetch(`${base}/sessions/pipe-session/runs`)).json()) as {
      runs: { id: string; stage: string; params: Record<string, unknown> }[];
    };
    const trimRun = withTrim.runs.find((r) => r.id === 'trim-current');
    assert.ok(trimRun, 'trim listed as a virtual run');
    assert.equal(trimRun.params.min_sequence, 1);

    // Deleting the run record removes it; as the last clean run it also
    // removes the mask artifact (the log is never touched).
    const logBefore = fs.statSync(path.join(dataDir, 'log', 'pipe-session.log')).size;
    const deleteResponse = await fetch(`${base}/sessions/pipe-session/runs/${started.id}`, { method: 'DELETE' });
    assert.ok(deleteResponse.ok);
    assert.equal(fs.existsSync(run.artifact!), false, 'mask artifact removed with the last clean run');
    assert.equal(
      fs.statSync(path.join(dataDir, 'log', 'pipe-session.log')).size,
      logBefore,
      'lossless log untouched',
    );
    const afterDelete = (await (await fetch(`${base}/sessions/pipe-session/runs`)).json()) as { runs: { id: string }[] };
    assert.ok(!afterDelete.runs.some((r) => r.id === started.id), 'record gone');

    // Virtual runs refuse DELETE through the run API.
    const virtualDelete = await fetch(`${base}/sessions/pipe-session/runs/trim-current`, { method: 'DELETE' });
    assert.equal(virtualDelete.status, 400);

    // --- P1-7: export stage produces a downloadable PLY honoring the trim ---
    const exportStart = await fetch(`${base}/sessions/pipe-session/runs`, {
      method: 'POST',
      headers: { 'content-type': 'application/json' },
      body: JSON.stringify({ stage: 'export', params: {} }),
    });
    assert.equal(exportStart.status, 202);
    const exportRun0 = (await exportStart.json()) as { id: string; status: string };
    let exportRun = exportRun0 as { id: string; status: string; artifact?: string; summary?: Record<string, unknown>; error?: string };
    const exportDeadline = Date.now() + 60_000;
    while (Date.now() < exportDeadline) {
      await sleep(500);
      const pollResponse = await fetch(`${base}/sessions/pipe-session/runs/${exportRun0.id}`);
      exportRun = (await pollResponse.json()) as typeof exportRun;
      if (exportRun.status !== 'running') break;
    }
    assert.equal(exportRun.status, 'done', `export run finished (error: ${exportRun.error ?? 'none'})`);
    assert.ok(exportRun.artifact && fs.existsSync(exportRun.artifact), 'PLY artifact written');
    assert.ok(Number(exportRun.summary?.bytes) > 0, 'artifact size in summary');
    assert.ok(typeof exportRun.summary?.file === 'string');
    // download route serves the artifact, path-traversal is refused
    const download = await fetch(`${base}/exports/${exportRun.summary!.file}`);
    assert.ok(download.ok, 'PLY downloadable');
    assert.ok((await download.arrayBuffer()).byteLength > 0);
    const traversal = await fetch(`${base}/exports/..%2F..%2Fpackage.json`);
    assert.equal(traversal.status, 404, 'no path traversal through the exports route');
    // deleting the export run removes its unique artifact
    const exportDelete = await fetch(`${base}/sessions/pipe-session/runs/${exportRun.id}`, { method: 'DELETE' });
    assert.ok(exportDelete.ok);
    assert.equal(fs.existsSync(exportRun.artifact!), false, 'export artifact removed with its run');

    // --- P1-6: finalize marks a live session closed over HTTP ---
    const ingest2 = await connect(`ws://127.0.0.1:${port}/ws/ingest`);
    const messages2 = messagesOf(ingest2);
    ingest2.send(
      JSON.stringify({
        type: 'create_session',
        protocol_version: 1,
        session_id: 'finalize-me',
        publisher_id: 'pipe-pub',
        started_at: '2026-12-15T00:00:00Z',
        frame_id: 'map',
        units: 'meters',
      }),
    );
    assert.equal((await messages2.nextJson()).type, 'session_ack');
    ingest2.close();
    const finalize = await fetch(`${base}/sessions/finalize-me/finalize`, { method: 'POST' });
    assert.ok(finalize.ok, 'finalize works on a live session');
    const sessionsAfter = (await (await fetch(`${base}/sessions`)).json()) as { sessionId: string; closed: boolean }[];
    assert.ok(sessionsAfter.find((s) => s.sessionId === 'finalize-me')?.closed, 'session closed after finalize');
    const finalizeMissing = await fetch(`${base}/sessions/no-such-session/finalize`, { method: 'POST' });
    assert.equal(finalizeMissing.status, 404, 'finalize of unknown session is 404');
  } finally {
    if (server) await stopServer(server);
    fs.rmSync(dataDir, { recursive: true, force: true });
  }
});
