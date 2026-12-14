import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';

import { POINT_FORMAT, POINT_STRIDE_BYTES } from '../src/protocol.js';
import { Q4_METERS, Q4_STRIDE_BYTES } from '../src/point-formats.js';
import { connect, messagesOf, reservePort, startServer, stopServer } from './helpers.js';

test('GET /sessions/:id/timeline streams decimated PCVT batches with effective poses', async (t) => {
  const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-timeline-'));
  const port = await reservePort();
  const server = await startServer(port, dataDir);
  t.after(async () => {
    await stopServer(server);
    fs.rmSync(dataDir, { recursive: true, force: true });
  });
  const base = `http://127.0.0.1:${port}`;

  const ingest = await connect(`ws://127.0.0.1:${port}/ws/ingest`);
  const ingestMessages = messagesOf(ingest);
  ingest.send(
    JSON.stringify({
      type: 'create_session',
      protocol_version: 1,
      session_id: 'tl-session',
      publisher_id: 'tl-pub',
      started_at: '2026-12-14T00:00:00Z',
      frame_id: 'map',
      units: 'meters',
    }),
  );
  assert.equal((await ingestMessages.nextJson()).type, 'session_ack');

  ingest.send(
    JSON.stringify({
      type: 'pose_update',
      session_id: 'tl-session',
      publisher_id: 'tl-pub',
      sequence: 1,
      timestamp: '2026-12-14T00:00:01Z',
      pose: { translation_m: [1.5, -2.0, 0.5], rotation_xyzw: [0, 0, 0, 1] },
    }),
  );
  const payload = Buffer.alloc(4 * POINT_STRIDE_BYTES);
  for (let i = 0; i < 4; i++) {
    const o = i * POINT_STRIDE_BYTES;
    payload.writeFloatLE(i + 1, o);
    payload.writeFloatLE(0, o + 4);
    payload.writeFloatLE(0, o + 8);
    payload.writeUInt16LE(128 << 8, o + 15);
  }
  ingest.send(
    JSON.stringify({
      type: 'point_batch_header',
      session_id: 'tl-session',
      publisher_id: 'tl-pub',
      sequence: 2,
      timestamp: '2026-12-14T00:00:01Z',
      pose_sequence: 1,
      point_count: 4,
      point_format: POINT_FORMAT,
      encoding: 'binary_le',
      compression: 'none',
      stride_bytes: POINT_STRIDE_BYTES,
      bounds_local: { min: [1, 0, 0], max: [4, 0, 0] },
    }),
  );
  ingest.send(payload, { binary: true });
  assert.equal((await ingestMessages.nextJson()).type, 'point_batch_ack');

  const res = await fetch(`${base}/sessions/tl-session/timeline?stride=2`);
  assert.equal(res.status, 200);
  const buf = Buffer.from(await res.arrayBuffer());
  assert.equal(buf.readUInt32LE(0), 0x54564350); // 'PCVT'
  assert.equal(buf.readUInt32LE(4), 1);
  assert.equal(buf.readUInt32LE(8), 2); // sequence
  assert.ok(Math.abs(buf.readFloatLE(20) - 1.5) < 1e-6);
  assert.ok(Math.abs(buf.readFloatLE(24) - -2.0) < 1e-6);
  assert.ok(Math.abs(buf.readFloatLE(28) - 0.5) < 1e-6);
  assert.equal(buf.readUInt32LE(48), 2); // 4 points / stride 2 = 2
  assert.equal(buf.byteLength, 8 + 44 + 2 * Q4_STRIDE_BYTES);
  assert.ok(Math.abs(buf.readInt16LE(52) * Q4_METERS - 1.0) < 0.01);
  assert.ok(Math.abs(buf.readInt16LE(52 + Q4_STRIDE_BYTES) * Q4_METERS - 3.0) < 0.01);

  // Add a second batch at x=10 (sequence 3), then trim to [2, 2] and verify chunks drop batch 3
  // while /timeline still retains both batches losslessly.
  const payload2 = Buffer.alloc(POINT_STRIDE_BYTES);
  payload2.writeFloatLE(10, 0);
  payload2.writeUInt16LE(128 << 8, 15);
  ingest.send(
    JSON.stringify({
      type: 'point_batch_header',
      session_id: 'tl-session',
      publisher_id: 'tl-pub',
      sequence: 3,
      timestamp: '2026-12-14T00:00:02Z',
      pose_sequence: 1,
      point_count: 1,
      point_format: POINT_FORMAT,
      encoding: 'binary_le',
      compression: 'none',
      stride_bytes: POINT_STRIDE_BYTES,
      bounds_local: { min: [10, 0, 0], max: [10, 0, 0] },
    }),
  );
  ingest.send(payload2, { binary: true });
  assert.equal((await ingestMessages.nextJson()).type, 'point_batch_ack');

  const putTrim = await fetch(`${base}/sessions/tl-session/trim`, {
    method: 'PUT',
    headers: { 'content-type': 'application/json' },
    body: JSON.stringify({ min_sequence: 2, max_sequence: 2 }),
  });
  assert.equal(putTrim.status, 200);
  const chunksTrimmed = (await (await fetch(`${base}/sessions/tl-session/chunks`)).json()) as Array<{ pointCount: number }>;
  assert.equal(chunksTrimmed.reduce((s, c) => s + c.pointCount, 0), 4);

  const getTrim = await fetch(`${base}/sessions/tl-session/trim`);
  assert.equal(getTrim.status, 200);
  assert.equal(((await getTrim.json()) as { max_sequence: number }).max_sequence, 2);

  const delTrim = await fetch(`${base}/sessions/tl-session/trim`, { method: 'DELETE' });
  assert.equal(delTrim.status, 200);
  const chunksRestored = (await (await fetch(`${base}/sessions/tl-session/chunks`)).json()) as Array<{ pointCount: number }>;
  assert.equal(chunksRestored.reduce((s, c) => s + c.pointCount, 0), 5);

  ingest.close();
});
