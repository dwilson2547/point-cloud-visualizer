import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';

import { ChunkStore } from '../src/chunk-store.js';
import { POINT_FORMAT, POINT_STRIDE_BYTES } from '../src/protocol.js';
import { SessionStore } from '../src/session-store.js';

// Walker shell (SELF_MIN_RANGE_M): points closer to the batch pose than the shell
// radius never fuse — the carrier's body, cables and mount, below the sensor's own
// reliable minimum range. Opt-in; the raw capture path already crops them via
// KISS-ICP's min_range before publishing. Replay and rebuild apply the same rule.

function setup(rootDir: string, selfMinRangeM?: number) {
  const sessionStore = new SessionStore();
  const chunkStore = new ChunkStore({
    rootDir,
    chunkSizeMeters: 1,
    fuseVoxelMeters: 0.04,
    ...(selfMinRangeM !== undefined ? { selfMinRangeM } : {}),
    log: () => {},
  });
  const session = sessionStore.createSession({
    type: 'create_session',
    protocol_version: 1,
    session_id: 'shell',
    publisher_id: 'shell-pub',
    started_at: '2026-12-11T00:00:00Z',
    frame_id: 'map',
    units: 'meters',
  });
  chunkStore.syncSession(session);
  return { sessionStore, chunkStore };
}

function storeBatch(sessionStore: SessionStore, chunkStore: ChunkStore): void {
  sessionStore.applyPoseUpdate({
    type: 'pose_update',
    session_id: 'shell',
    publisher_id: 'shell-pub',
    sequence: 1,
    timestamp: '2026-12-11T00:00:01Z',
    pose: { translation_m: [0, 0, 0], rotation_xyzw: [0, 0, 0, 1] },
  });
  // 0.5 m from the sensor: the walker's body. 2.0 m: the room.
  const points: Array<[number, number, number]> = [
    [0.5, 0, 0],
    [2, 0, 0],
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
      session_id: 'shell',
      publisher_id: 'shell-pub',
      sequence: 2,
      timestamp: '2026-12-11T00:00:02Z',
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

const worldPointCount = (chunkStore: ChunkStore): number =>
  chunkStore
    .readSessionWorldChunks('shell')
    .reduce((total, buffer) => total + buffer.byteLength / POINT_STRIDE_BYTES, 0);

test('the walker shell excludes near-sensor points from fusion, replay and rebuild', () => {
  const rootDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-shell-'));
  const { sessionStore, chunkStore } = setup(rootDir, 1.0);
  storeBatch(sessionStore, chunkStore);
  assert.equal(worldPointCount(chunkStore), 1, 'the 0.5 m body point never fuses; the 2 m room point does');

  // Rebuild replays the log through the same fusion: the shell holds.
  chunkStore.rebuildSession('shell');
  assert.equal(worldPointCount(chunkStore), 1, 'rebuild re-applies the shell to logged points');

  // Restart (fresh store over the same files) keeps the fused world consistent.
  chunkStore.close();
  const reopened = new ChunkStore({ rootDir, log: () => {} });
  assert.equal(
    reopened
      .readSessionWorldChunks('shell')
      .reduce((total, buffer) => total + buffer.byteLength / POINT_STRIDE_BYTES, 0),
    1,
    'the persisted world has only the room point',
  );
  reopened.close();

  // Without the option (the default), both points fuse — the shell is opt-in.
  const defaultRootDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-shell-default-'));
  const defaultSetup = setup(defaultRootDir);
  storeBatch(defaultSetup.sessionStore, defaultSetup.chunkStore);
  assert.equal(worldPointCount(defaultSetup.chunkStore), 2, 'shell off: both points fuse');
  defaultSetup.chunkStore.close();
  fs.rmSync(rootDir, { recursive: true, force: true });
  fs.rmSync(defaultRootDir, { recursive: true, force: true });
});
