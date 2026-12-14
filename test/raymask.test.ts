import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';

import { ChunkStore } from '../src/chunk-store.js';
import { POINT_FORMAT, POINT_STRIDE_BYTES } from '../src/protocol.js';
import { SessionStore } from '../src/session-store.js';

// Serve-time ray-traversal mask (PCVR v1, written by scripts/clean-session-rays.py
// --out-mask): the durable store is never modified; voxels the mask names are
// dropped at derive time only when a viewer asks for rayClean. The mask and the
// hits filter compose; a mismatched voxel size is ignored.

const SESSION = 'raymask-demo';

function setup(rootDir: string) {
  const sessionStore = new SessionStore();
  const chunkStore = new ChunkStore({ rootDir, chunkSizeMeters: 1, fuseVoxelMeters: 0.04, log: () => {} });
  const session = sessionStore.createSession({
    type: 'create_session',
    protocol_version: 1,
    session_id: SESSION,
    publisher_id: 'pub',
    started_at: '2026-12-15T00:00:00Z',
    frame_id: 'map',
    units: 'meters',
  });
  chunkStore.syncSession(session);
  return { sessionStore, chunkStore };
}

function storeBatch(sessionStore: SessionStore, chunkStore: ChunkStore): void {
  sessionStore.applyPoseUpdate({
    type: 'pose_update',
    session_id: SESSION,
    publisher_id: 'pub',
    sequence: 1,
    timestamp: '2026-12-15T00:00:01Z',
    pose: { translation_m: [0, 0, 0], rotation_xyzw: [0, 0, 0, 1] },
  });
  // Two voxels ~1 fuse-grid step apart: [0.02, 0.02, 0.02] -> voxel (0,0,0),
  // [0.10, 0.02, 0.02] -> voxel (2,0,0) on the 0.04 m grid.
  const points: Array<[number, number, number]> = [
    [0.02, 0.02, 0.02],
    [0.1, 0.02, 0.02],
  ];
  const payload = Buffer.alloc(POINT_STRIDE_BYTES * points.length);
  points.forEach(([x, y, z], i) => {
    payload.writeFloatLE(x, i * POINT_STRIDE_BYTES);
    payload.writeFloatLE(y, i * POINT_STRIDE_BYTES + 4);
    payload.writeFloatLE(z, i * POINT_STRIDE_BYTES + 8);
  });
  const accepted = sessionStore.acceptPointBatch(
    {
      type: 'point_batch_header',
      session_id: SESSION,
      publisher_id: 'pub',
      sequence: 2,
      timestamp: '2026-12-15T00:00:02Z',
      pose_sequence: 1,
      point_count: points.length,
      point_format: POINT_FORMAT,
      encoding: 'binary_le',
      compression: 'none',
      stride_bytes: POINT_STRIDE_BYTES,
    },
    payload,
  );
  chunkStore.storeAcceptedBatchDurably(accepted, { ...sessionStore.listSessions()[0], lastSequence: 2 });
}

// PCVR v1 writer mirroring scripts/clean-session-rays.py --out-mask.
function writeMask(rootDir: string, voxelSize: number, chunks: Array<[string, Array<[number, number, number]>]>) {
  const filePath = path.join(rootDir, 'poses', `${SESSION}.raymask.bin`);
  fs.mkdirSync(path.dirname(filePath), { recursive: true });
  const head = Buffer.alloc(20);
  head.writeUInt32LE(0x52564350, 0);
  head.writeUInt32LE(1, 4);
  head.writeDoubleLE(voxelSize, 8);
  head.writeUInt32LE(chunks.length, 16);
  const parts: Buffer[] = [head];
  for (const [chunkKey, voxels] of chunks) {
    const key = Buffer.from(chunkKey, 'utf8');
    parts.push(Buffer.from([key.byteLength]), key, Buffer.from(new Uint32Array([voxels.length]).buffer));
    const body = Buffer.alloc(voxels.length * 12);
    voxels.forEach(([x, y, z], i) => {
      body.writeInt32LE(x, i * 12);
      body.writeInt32LE(y, i * 12 + 4);
      body.writeInt32LE(z, i * 12 + 8);
    });
    parts.push(body);
  }
  fs.writeFileSync(filePath, Buffer.concat(parts));
  return filePath;
}

function deriveCount(chunkStore: ChunkStore, filter?: { minHits: number; minRatio: number; rayClean?: boolean }) {
  // The finest LOD level serves the fine representatives directly.
  let total = 0;
  for (const cell of chunkStore.listSessionChunkKeys(SESSION)) {
    const derived = chunkStore.deriveChunk(SESSION, cell.chunkKey, chunkStore.numLevels - 1, filter);
    total += derived.points.byteLength / POINT_STRIDE_BYTES;
  }
  return total;
}

test('ray mask drops only the named voxels, only when rayClean is on', () => {
  const rootDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-raymask-'));
  const { sessionStore, chunkStore } = setup(rootDir);
  storeBatch(sessionStore, chunkStore);
  assert.equal(deriveCount(chunkStore), 2, 'unfiltered: both voxels serve');

  // Mask voxel (2,0,0) of chunk 0_0_0 — both points live in the 1 m chunk at origin.
  writeMask(rootDir, 0.04, [['0_0_0', [[2, 0, 0]]]]);

  assert.equal(
    deriveCount(chunkStore, { minHits: 1, minRatio: 0 }),
    2,
    'hits filter without rayClean: the mask is inert',
  );
  assert.equal(
    deriveCount(chunkStore, { minHits: 1, minRatio: 0, rayClean: true }),
    1,
    'rayClean drops the masked voxel, keeps the other',
  );

  // The durable store was never modified.
  assert.equal(
    chunkStore.readSessionWorldChunks(SESSION).reduce((t, b) => t + b.byteLength / POINT_STRIDE_BYTES, 0),
    2,
    'the chunk files still hold both voxels',
  );

  // A mask at the wrong voxel size is ignored, not fatal.
  writeMask(rootDir, 0.06, [['0_0_0', [[0, 0, 0], [2, 0, 0]]]]);
  assert.equal(
    deriveCount(chunkStore, { minHits: 1, minRatio: 0, rayClean: true }),
    2,
    'mismatched voxel size: mask ignored',
  );

  chunkStore.close();
  fs.rmSync(rootDir, { recursive: true, force: true });
});
