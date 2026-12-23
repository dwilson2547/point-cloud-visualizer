import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';

import { ChunkStore } from '../src/chunk-store.js';
import { POINT_FORMAT, POINT_STRIDE_BYTES } from '../src/protocol.js';
import { SessionStore } from '../src/session-store.js';

test('persists accepted batches into chunk files and metadata', () => {
  const rootDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-chunks-'));
  const sessionStore = new SessionStore();
  const chunkStore = new ChunkStore({
    rootDir,
    chunkSizeMeters: 1,
    flushPointThreshold: 2,
    maxDirtyChunks: 8,
  });

  const session = sessionStore.createSession({
    type: 'create_session',
    protocol_version: 1,
    session_id: 'session-storage',
    publisher_id: 'publisher-storage',
    started_at: '2026-07-10T00:00:00Z',
    frame_id: 'map',
    units: 'meters',
  });
  chunkStore.syncSession(session);

  sessionStore.applyPoseUpdate({
    type: 'pose_update',
    session_id: 'session-storage',
    publisher_id: 'publisher-storage',
    sequence: 1,
    timestamp: '2026-07-10T00:00:01Z',
    pose: {
      translation_m: [1, 0, 0],
      rotation_xyzw: [0, 0, 0, 1],
    },
  });

  const payload = Buffer.alloc(POINT_STRIDE_BYTES * 2);
  payload.writeFloatLE(0.25, 0);
  payload.writeFloatLE(0.25, 4);
  payload.writeFloatLE(0.25, 8);
  payload[12] = 10;
  payload[13] = 20;
  payload[14] = 30;
  payload.writeUInt16LE(40, 15);

  payload.writeFloatLE(0.75, POINT_STRIDE_BYTES);
  payload.writeFloatLE(0.5, POINT_STRIDE_BYTES + 4);
  payload.writeFloatLE(0.5, POINT_STRIDE_BYTES + 8);
  payload[POINT_STRIDE_BYTES + 12] = 50;
  payload[POINT_STRIDE_BYTES + 13] = 60;
  payload[POINT_STRIDE_BYTES + 14] = 70;
  payload.writeUInt16LE(80, POINT_STRIDE_BYTES + 15);

  const accepted = sessionStore.acceptPointBatch(
    {
      type: 'point_batch_header',
      session_id: 'session-storage',
      publisher_id: 'publisher-storage',
      sequence: 2,
      timestamp: '2026-07-10T00:00:02Z',
      pose_sequence: 1,
      point_count: 2,
      point_format: POINT_FORMAT,
      encoding: 'binary_le',
      compression: 'none',
      stride_bytes: POINT_STRIDE_BYTES,
    },
    payload,
  );

  chunkStore.storeAcceptedBatch(accepted);
  chunkStore.flushAll();

  const chunks = chunkStore.listSessionChunks('session-storage');
  assert.equal(chunks.length, 1);
  assert.equal(chunks[0].pointCount, 2);
  assert.equal(chunks[0].chunkKey, '1_0_0');
  assert.equal(chunks[0].bytes, POINT_STRIDE_BYTES * 2);

  const chunkFile = path.join(rootDir, chunks[0].filePath);
  const stored = fs.readFileSync(chunkFile);
  assert.equal(stored.byteLength, POINT_STRIDE_BYTES * 2);
  assert.equal(stored.readFloatLE(0), 1.25);
  assert.equal(stored.readFloatLE(POINT_STRIDE_BYTES), 1.75);
});

test('reads back world-frame points for a session from both dirty and flushed state', () => {
  const rootDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-bootstrap-'));
  const sessionStore = new SessionStore();
  // High flush threshold so the batch stays in dirty buffers until we flush.
  const chunkStore = new ChunkStore({ rootDir, chunkSizeMeters: 1, flushPointThreshold: 1000, maxDirtyChunks: 8 });

  const session = sessionStore.createSession({
    type: 'create_session',
    protocol_version: 1,
    session_id: 'session-bootstrap',
    publisher_id: 'publisher-bootstrap',
    started_at: '2026-07-10T00:00:00Z',
    frame_id: 'map',
    units: 'meters',
  });
  chunkStore.syncSession(session);
  sessionStore.applyPoseUpdate({
    type: 'pose_update',
    session_id: 'session-bootstrap',
    publisher_id: 'publisher-bootstrap',
    sequence: 1,
    timestamp: '2026-07-10T00:00:01Z',
    pose: { translation_m: [1, 0, 0], rotation_xyzw: [0, 0, 0, 1] },
  });

  const payload = Buffer.alloc(POINT_STRIDE_BYTES * 2);
  payload.writeFloatLE(0.25, 0);
  payload.writeFloatLE(0.75, POINT_STRIDE_BYTES);
  const accepted = sessionStore.acceptPointBatch(
    {
      type: 'point_batch_header',
      session_id: 'session-bootstrap',
      publisher_id: 'publisher-bootstrap',
      sequence: 2,
      timestamp: '2026-07-10T00:00:02Z',
      pose_sequence: 1,
      point_count: 2,
      point_format: POINT_FORMAT,
      encoding: 'binary_le',
      compression: 'none',
      stride_bytes: POINT_STRIDE_BYTES,
    },
    payload,
  );
  chunkStore.storeAcceptedBatch(accepted);

  const countPoints = (buffers: Buffer[]): number =>
    buffers.reduce((total, buffer) => total + buffer.byteLength / POINT_STRIDE_BYTES, 0);

  // Still dirty (below threshold): read comes from the in-memory buffers, world-frame.
  const dirtyRead = chunkStore.readSessionWorldChunks('session-bootstrap');
  assert.equal(countPoints(dirtyRead), 2);
  assert.equal(dirtyRead[0].readFloatLE(0), 1.25);

  // After flush: read comes from the chunk file, same world-frame points, no double count.
  chunkStore.flushAll();
  const flushedRead = chunkStore.readSessionWorldChunks('session-bootstrap');
  assert.equal(countPoints(flushedRead), 2);
  assert.equal(flushedRead[0].readFloatLE(0), 1.25);
});

test('fuses repeated observations of a voxel into one mean representative and bounds density', () => {
  const rootDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-fuse-'));
  const sessionStore = new SessionStore();
  // 4 cm voxels, high flush threshold so the batch stays resident (read from memory),
  // then we flush and re-read to prove the disk round-trip fuses identically.
  const chunkStore = new ChunkStore({
    rootDir,
    chunkSizeMeters: 1,
    fuseVoxelMeters: 0.04,
    flushPointThreshold: 100_000,
    maxDirtyChunks: 8,
  });

  const session = sessionStore.createSession({
    type: 'create_session',
    protocol_version: 1,
    session_id: 'session-fuse',
    publisher_id: 'publisher-fuse',
    started_at: '2026-07-10T00:00:00Z',
    frame_id: 'map',
    units: 'meters',
  });
  chunkStore.syncSession(session);
  sessionStore.applyPoseUpdate({
    type: 'pose_update',
    session_id: 'session-fuse',
    publisher_id: 'publisher-fuse',
    sequence: 1,
    timestamp: '2026-07-10T00:00:01Z',
    pose: { translation_m: [0, 0, 0], rotation_xyzw: [0, 0, 0, 1] },
  });

  // Three local points: A and B share a voxel (0.100 and 0.105 both floor to 0.04*2),
  // C lands in its own voxel. Identity pose, so local == world.
  const points: Array<[number, number, number]> = [
    [0.1, 0.1, 0.1],
    [0.105, 0.1, 0.1],
    [0.5, 0.5, 0.5],
  ];
  const payload = Buffer.alloc(POINT_STRIDE_BYTES * points.length);
  points.forEach(([x, y, z], i) => {
    payload.writeFloatLE(x, i * POINT_STRIDE_BYTES);
    payload.writeFloatLE(y, i * POINT_STRIDE_BYTES + 4);
    payload.writeFloatLE(z, i * POINT_STRIDE_BYTES + 8);
  });

  const countPoints = (buffers: Buffer[]): number =>
    buffers.reduce((total, buffer) => total + buffer.byteLength / POINT_STRIDE_BYTES, 0);

  // Observe the identical batch five times: density must stay at 2 occupied voxels,
  // not 15 raw points.
  for (let seq = 0; seq < 5; seq++) {
    const accepted = sessionStore.acceptPointBatch(
      {
        type: 'point_batch_header',
        session_id: 'session-fuse',
        publisher_id: 'publisher-fuse',
        sequence: 2 + seq,
        timestamp: '2026-07-10T00:00:02Z',
        pose_sequence: 1,
        point_count: points.length,
        point_format: POINT_FORMAT,
        encoding: 'binary_le',
        compression: 'none',
        stride_bytes: POINT_STRIDE_BYTES,
      },
      payload,
    );
    chunkStore.storeAcceptedBatch(accepted);
  }

  const residentRead = chunkStore.readSessionWorldChunks('session-fuse');
  assert.equal(countPoints(residentRead), 2, 'repeated observations must not grow point count');
  // A/B voxel representative is the mean of 0.100 and 0.105 across all repeats = 0.1025.
  assert.ok(Math.abs(residentRead[0].readFloatLE(0) - 0.1025) < 1e-4);
  assert.ok(Math.abs(residentRead[0].readFloatLE(POINT_STRIDE_BYTES) - 0.5) < 1e-4);

  // The disk round-trip (flush -> re-seed on next touch is implied) fuses identically.
  chunkStore.flushAll();
  const flushedRead = chunkStore.readSessionWorldChunks('session-fuse');
  assert.equal(countPoints(flushedRead), 2);
  assert.ok(Math.abs(flushedRead[0].readFloatLE(0) - 0.1025) < 1e-4);

  const [meta] = chunkStore.listSessionChunks('session-fuse');
  assert.equal(meta.pointCount, 2);
  assert.equal(meta.bytes, POINT_STRIDE_BYTES * 2);
});

test('derives coarser LOD levels by mean-binning the fine grid (resident and on disk)', () => {
  const rootDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-lod-'));
  const sessionStore = new SessionStore();
  // Finest voxel 0.5 m, 2 levels: level 1 = 0.5 m (fine grid), level 0 = 1.0 m (coarse).
  const chunkStore = new ChunkStore({
    rootDir,
    chunkSizeMeters: 4,
    fuseVoxelMeters: 0.5,
    numLevels: 2,
    flushPointThreshold: 100_000,
    maxDirtyChunks: 8,
  });
  assert.equal(chunkStore.levelVoxelMeters(1), 0.5);
  assert.equal(chunkStore.levelVoxelMeters(0), 1.0);
  // Clamps out-of-range levels to the ends of the ladder.
  assert.equal(chunkStore.levelVoxelMeters(5), 0.5);
  assert.equal(chunkStore.levelVoxelMeters(-3), 1.0);

  const session = sessionStore.createSession({
    type: 'create_session',
    protocol_version: 1,
    session_id: 'session-lod',
    publisher_id: 'publisher-lod',
    started_at: '2026-07-10T00:00:00Z',
    frame_id: 'map',
    units: 'meters',
  });
  chunkStore.syncSession(session);
  sessionStore.applyPoseUpdate({
    type: 'pose_update',
    session_id: 'session-lod',
    publisher_id: 'publisher-lod',
    sequence: 1,
    timestamp: '2026-07-10T00:00:01Z',
    pose: { translation_m: [0, 0, 0], rotation_xyzw: [0, 0, 0, 1] },
  });

  // Three points, all in one 4 m chunk. Identity pose so local == world.
  //   A(0.25) and B(0.75) sit in distinct 0.5 m voxels but share the 1.0 m voxel (0,0,0).
  //   C(2.25) is alone in both grids.
  const points: Array<[number, number, number]> = [
    [0.25, 0.25, 0.25],
    [0.75, 0.25, 0.25],
    [2.25, 2.25, 2.25],
  ];
  const payload = Buffer.alloc(POINT_STRIDE_BYTES * points.length);
  points.forEach(([x, y, z], i) => {
    payload.writeFloatLE(x, i * POINT_STRIDE_BYTES);
    payload.writeFloatLE(y, i * POINT_STRIDE_BYTES + 4);
    payload.writeFloatLE(z, i * POINT_STRIDE_BYTES + 8);
  });
  chunkStore.storeAcceptedBatch(
    sessionStore.acceptPointBatch(
      {
        type: 'point_batch_header',
        session_id: 'session-lod',
        publisher_id: 'publisher-lod',
        sequence: 2,
        timestamp: '2026-07-10T00:00:02Z',
        pose_sequence: 1,
        point_count: points.length,
        point_format: POINT_FORMAT,
        encoding: 'binary_le',
        compression: 'none',
        stride_bytes: POINT_STRIDE_BYTES,
      },
      payload,
    ),
  );

  const chunkKey = '0_0_0';
  const readXs = (buffer: Buffer): number[] => {
    const xs: number[] = [];
    for (let o = 0; o + POINT_STRIDE_BYTES <= buffer.byteLength; o += POINT_STRIDE_BYTES) {
      xs.push(buffer.readFloatLE(o));
    }
    return xs;
  };

  // Finest level (1) is the fine grid unchanged: three representatives.
  const fine = chunkStore.deriveChunkLevel('session-lod', chunkKey, 1);
  assert.deepEqual(readXs(fine).sort((a, b) => a - b), [0.25, 0.75, 2.25]);
  // A level past the finest clamps to the fine grid.
  assert.equal(chunkStore.deriveChunkLevel('session-lod', chunkKey, 9).byteLength, fine.byteLength);

  // Coarse level (0): A and B collapse into one 1.0 m voxel at their mean (0.5); C stays.
  const coarseResident = chunkStore.deriveChunkLevel('session-lod', chunkKey, 0);
  assert.equal(readXs(coarseResident).length, 2, 'coarse level must have fewer points');
  assert.deepEqual(readXs(coarseResident).sort((a, b) => a - b), [0.5, 2.25]);
  // The merged coarse representative stays within its children's bounds (nesting holds).
  assert.ok(0.25 <= 0.5 && 0.5 <= 0.75);

  // Same derivation once the chunk is resting on disk (read + coarsen path).
  chunkStore.flushAll();
  const coarseDisk = chunkStore.deriveChunkLevel('session-lod', chunkKey, 0);
  assert.deepEqual(readXs(coarseDisk).sort((a, b) => a - b), [0.5, 2.25]);

  // Unknown chunk yields an empty buffer, not a throw.
  assert.equal(chunkStore.deriveChunkLevel('session-lod', '9_9_9', 0).byteLength, 0);
});

test('listSessionChunkKeys unions resident and persisted cells', () => {
  const rootDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-keys-'));
  const sessionStore = new SessionStore();
  const chunkStore = new ChunkStore({
    rootDir,
    chunkSizeMeters: 1,
    flushPointThreshold: 100_000, // keep chunks resident until we explicitly flush
    maxDirtyChunks: 8,
  });

  const session = sessionStore.createSession({
    type: 'create_session',
    protocol_version: 1,
    session_id: 'session-keys',
    publisher_id: 'publisher-keys',
    started_at: '2026-07-10T00:00:00Z',
    frame_id: 'map',
    units: 'meters',
  });
  chunkStore.syncSession(session);

  let sequence = 0;
  const storePoint = (x: number, y: number, z: number): void => {
    sessionStore.applyPoseUpdate({
      type: 'pose_update',
      session_id: 'session-keys',
      publisher_id: 'publisher-keys',
      sequence: ++sequence,
      timestamp: '2026-07-10T00:00:01Z',
      pose: { translation_m: [0, 0, 0], rotation_xyzw: [0, 0, 0, 1] },
    });
    const payload = Buffer.alloc(POINT_STRIDE_BYTES);
    payload.writeFloatLE(x, 0);
    payload.writeFloatLE(y, 4);
    payload.writeFloatLE(z, 8);
    chunkStore.storeAcceptedBatch(
      sessionStore.acceptPointBatch(
        {
          type: 'point_batch_header',
          session_id: 'session-keys',
          publisher_id: 'publisher-keys',
          sequence: ++sequence,
          timestamp: '2026-07-10T00:00:02Z',
          pose_sequence: sequence - 1,
          point_count: 1,
          point_format: POINT_FORMAT,
          encoding: 'binary_le',
          compression: 'none',
          stride_bytes: POINT_STRIDE_BYTES,
        },
        payload,
      ),
    );
  };

  // Two resident cells, nothing flushed yet.
  storePoint(0.5, 0.5, 0.5); // cell 0_0_0
  storePoint(3.5, 0.5, 0.5); // cell 3_0_0
  assert.equal(chunkStore.listSessionChunks('session-keys').length, 0, 'nothing persisted yet');
  assert.deepEqual(
    chunkStore.listSessionChunkKeys('session-keys').map((c) => c.chunkKey).sort(),
    ['0_0_0', '3_0_0'],
  );

  // Flush (both persisted) then add a third resident cell: union covers all three.
  chunkStore.flushAll();
  storePoint(6.5, 0.5, 0.5); // cell 6_0_0
  assert.deepEqual(
    chunkStore.listSessionChunkKeys('session-keys').map((c) => c.chunkKey).sort(),
    ['0_0_0', '3_0_0', '6_0_0'],
  );
});

test('replays a logged batch after a crash before fusion, without reapplying it later', () => {
  const rootDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-log-'));
  let injectCrash = false;
  const sessionStore = new SessionStore();
  const chunkStore = new ChunkStore({
    rootDir,
    chunkSizeMeters: 1,
    fuseVoxelMeters: 0.04,
    log: () => {},
    durableBatchHook: (phase) => {
      if (injectCrash && phase === 'logged') {
        throw new Error('simulated crash');
      }
    },
  });
  const session = sessionStore.createSession({
    type: 'create_session',
    protocol_version: 1,
    session_id: 'log-session',
    publisher_id: 'log-publisher',
    started_at: '2026-07-10T00:00:00Z',
    frame_id: 'map',
    units: 'meters',
  });
  chunkStore.syncSession(session);

  const storeBatch = (
    store: ChunkStore,
    sessions: SessionStore,
    poseSequence: number,
    batchSequence: number,
    xs: number[],
  ): void => {
    sessions.applyPoseUpdate({
      type: 'pose_update',
      session_id: session.sessionId,
      publisher_id: session.publisherId,
      sequence: poseSequence,
      timestamp: `2026-07-10T00:00:0${poseSequence}Z`,
      pose: { translation_m: [0, 0, 0], rotation_xyzw: [0, 0, 0, 1] },
    });
    const record = sessions.listSessions()[0];
    store.syncSession(record);
    const payload = Buffer.alloc(xs.length * POINT_STRIDE_BYTES);
    xs.forEach((x, index) => payload.writeFloatLE(x, index * POINT_STRIDE_BYTES));
    const accepted = sessions.preparePointBatch(
      {
        type: 'point_batch_header',
        session_id: session.sessionId,
        publisher_id: session.publisherId,
        sequence: batchSequence,
        timestamp: `2026-07-10T00:00:0${batchSequence}Z`,
        pose_sequence: poseSequence,
        point_count: xs.length,
        point_format: POINT_FORMAT,
        encoding: 'binary_le',
        compression: 'none',
        stride_bytes: POINT_STRIDE_BYTES,
      },
      payload,
    );
    store.storeAcceptedBatchDurably(accepted, {
      ...record,
      pointBatches: record.pointBatches + 1,
      totalPoints: record.totalPoints + xs.length,
      lastSequence: batchSequence,
      lastSeenAt: accepted.header.timestamp,
    });
    sessions.commitPointBatch(accepted);
  };

  storeBatch(chunkStore, sessionStore, 1, 2, [0, 0.03]);
  injectCrash = true;
  // The batch is in the log but was never fused or counted.
  assert.throws(() => storeBatch(chunkStore, sessionStore, 3, 4, [0.03]), /durably commit batch 4/);
  chunkStore.close(); // no flush: resident chunks are lost, as in a crash

  const recovered = new ChunkStore({ rootDir, chunkSizeMeters: 1, fuseVoxelMeters: 0.04, log: () => {} });
  const [restoredSession] = recovered.loadSessions();
  assert.equal(restoredSession.lastSequence, 4, 'counters caught up from the log');
  assert.equal(restoredSession.totalPoints, 3);
  assert.equal(restoredSession.pointBatches, 2);
  const [world] = recovered.readSessionWorldChunks(session.sessionId);
  assert.ok(Math.abs(world.readFloatLE(0) - 0.02) < 1e-6, 'both logged batches fused exactly once');
  const [chunkMeta] = recovered.listSessionChunks(session.sessionId);
  assert.equal(chunkMeta.appliedSequence, 4, 'recovery checkpointed the replayed chunk');
  assert.equal(recovered.getSessionLogSummary(session.sessionId).dirtyChunks, 0);

  // A second restart has nothing to replay and must not double-count.
  recovered.close();
  const again = new ChunkStore({ rootDir, chunkSizeMeters: 1, fuseVoxelMeters: 0.04, log: () => {} });
  const [worldAgain] = again.readSessionWorldChunks(session.sessionId);
  assert.ok(Math.abs(worldAgain.readFloatLE(0) - 0.02) < 1e-6);
  assert.equal(again.loadSessions()[0].totalPoints, 3);

  const restoredStore = new SessionStore();
  restoredStore.restoreSessions(again.loadSessions());
  restoredStore.resumeSession({
    type: 'resume_session',
    protocol_version: 1,
    session_id: session.sessionId,
    publisher_id: session.publisherId,
    last_client_sequence: 4,
  });
  storeBatch(again, restoredStore, 5, 6, [0.03]);
  const [afterRestart] = again.readSessionWorldChunks(session.sessionId);
  assert.ok(Math.abs(afterRestart.readFloatLE(0) - 0.0225) < 1e-6);
  again.close();
});

test('replay skips batches a chunk already holds from a partial flush', () => {
  const rootDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-log-partial-'));
  const sessionStore = new SessionStore();
  // Threshold 2: the first batch (2 points) persists its chunk immediately with
  // applied_sequence 2; the second (1 point) stays resident only.
  const chunkStore = new ChunkStore({
    rootDir,
    chunkSizeMeters: 1,
    fuseVoxelMeters: 0.04,
    flushPointThreshold: 2,
    log: () => {},
  });
  const session = sessionStore.createSession({
    type: 'create_session',
    protocol_version: 1,
    session_id: 'partial-session',
    publisher_id: 'partial-publisher',
    started_at: '2026-07-10T00:00:00Z',
    frame_id: 'map',
    units: 'meters',
  });
  chunkStore.syncSession(session);
  const storeBatch = (poseSequence: number, batchSequence: number, xs: number[]): void => {
    sessionStore.applyPoseUpdate({
      type: 'pose_update',
      session_id: session.sessionId,
      publisher_id: session.publisherId,
      sequence: poseSequence,
      timestamp: `2026-07-10T00:00:0${poseSequence}Z`,
      pose: { translation_m: [0, 0, 0], rotation_xyzw: [0, 0, 0, 1] },
    });
    const payload = Buffer.alloc(xs.length * POINT_STRIDE_BYTES);
    xs.forEach((x, index) => payload.writeFloatLE(x, index * POINT_STRIDE_BYTES));
    const accepted = sessionStore.preparePointBatch(
      {
        type: 'point_batch_header',
        session_id: session.sessionId,
        publisher_id: session.publisherId,
        sequence: batchSequence,
        timestamp: `2026-07-10T00:00:0${batchSequence}Z`,
        pose_sequence: poseSequence,
        point_count: xs.length,
        point_format: POINT_FORMAT,
        encoding: 'binary_le',
        compression: 'none',
        stride_bytes: POINT_STRIDE_BYTES,
      },
      payload,
    );
    chunkStore.storeAcceptedBatchDurably(accepted, {
      ...session,
      pointBatches: session.pointBatches + 1,
      totalPoints: session.totalPoints + xs.length,
      lastSequence: batchSequence,
      lastSeenAt: accepted.header.timestamp,
    });
    sessionStore.commitPointBatch(accepted);
  };

  storeBatch(1, 2, [0, 0.03]);
  storeBatch(3, 4, [0.03]);
  assert.equal(chunkStore.listSessionChunks(session.sessionId)[0].appliedSequence, 2);
  assert.equal(chunkStore.getSessionLogSummary(session.sessionId).checkpointOffset, 0, 'no checkpoint yet');
  chunkStore.close(); // crash: no checkpoint, so replay starts at offset 0

  const recovered = new ChunkStore({ rootDir, chunkSizeMeters: 1, fuseVoxelMeters: 0.04, log: () => {} });
  const [world] = recovered.readSessionWorldChunks(session.sessionId);
  // Mean of {0, 0.03, 0.03} is 0.02; reapplying batch 2 would give 0.018.
  assert.ok(Math.abs(world.readFloatLE(0) - 0.02) < 1e-6, 'batch 2 skipped, batch 4 applied');
  const summary = recovered.getSessionLogSummary(session.sessionId);
  assert.equal(summary.checkpointOffset, summary.logBytes, 'recovery checkpointed to the log end');
  recovered.close();
});

test('checkpoint sweep advances only once every snapshot-era dirty chunk is persisted', () => {
  const rootDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-sweep-'));
  const sessionStore = new SessionStore();
  const chunkStore = new ChunkStore({ rootDir, chunkSizeMeters: 1, fuseVoxelMeters: 0.04, log: () => {} });
  const session = sessionStore.createSession({
    type: 'create_session',
    protocol_version: 1,
    session_id: 'sweep-session',
    publisher_id: 'sweep-publisher',
    started_at: '2026-07-10T00:00:00Z',
    frame_id: 'map',
    units: 'meters',
  });
  chunkStore.syncSession(session);
  sessionStore.applyPoseUpdate({
    type: 'pose_update',
    session_id: session.sessionId,
    publisher_id: session.publisherId,
    sequence: 1,
    timestamp: '2026-07-10T00:00:01Z',
    pose: { translation_m: [0, 0, 0], rotation_xyzw: [0, 0, 0, 1] },
  });
  // Three points in three different 1 m chunks.
  const payload = Buffer.alloc(3 * POINT_STRIDE_BYTES);
  [0.5, 1.5, 2.5].forEach((x, index) => payload.writeFloatLE(x, index * POINT_STRIDE_BYTES));
  const accepted = sessionStore.preparePointBatch(
    {
      type: 'point_batch_header',
      session_id: session.sessionId,
      publisher_id: session.publisherId,
      sequence: 2,
      timestamp: '2026-07-10T00:00:02Z',
      pose_sequence: 1,
      point_count: 3,
      point_format: POINT_FORMAT,
      encoding: 'binary_le',
      compression: 'none',
      stride_bytes: POINT_STRIDE_BYTES,
    },
    payload,
  );
  chunkStore.storeAcceptedBatchDurably(accepted, { ...session, lastSequence: 2, totalPoints: 3, pointBatches: 1 });
  sessionStore.commitPointBatch(accepted);

  assert.equal(chunkStore.getSessionLogSummary(session.sessionId).dirtyChunks, 3);
  assert.equal(chunkStore.checkpointSession(session.sessionId, 1), false);
  let summary = chunkStore.getSessionLogSummary(session.sessionId);
  assert.equal(summary.dirtyChunks, 2);
  assert.equal(summary.sweepPending, 2);
  assert.equal(summary.checkpointOffset, 0, 'sweep incomplete: checkpoint unchanged');
  assert.equal(chunkStore.checkpointSession(session.sessionId, 1), false);
  assert.equal(chunkStore.checkpointSession(session.sessionId, 1), true);
  summary = chunkStore.getSessionLogSummary(session.sessionId);
  assert.equal(summary.dirtyChunks, 0);
  assert.equal(summary.checkpointOffset, summary.logBytes);
  assert.ok(summary.logBytes > 0);
  chunkStore.close();
});

test('rejects excessive chunk fan-out before mutating the store', () => {
  const rootDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-chunk-limit-'));
  const sessionStore = new SessionStore();
  const chunkStore = new ChunkStore({
    rootDir,
    chunkSizeMeters: 1,
    maxChunksPerBatch: 1,
  });
  const session = sessionStore.createSession({
    type: 'create_session',
    protocol_version: 1,
    session_id: 'chunk-limit-session',
    publisher_id: 'chunk-limit-publisher',
    started_at: '2026-07-10T00:00:00Z',
    frame_id: 'map',
    units: 'meters',
  });
  sessionStore.applyPoseUpdate({
    type: 'pose_update',
    session_id: session.sessionId,
    publisher_id: session.publisherId,
    sequence: 1,
    timestamp: '2026-07-10T00:00:01Z',
    pose: { translation_m: [0, 0, 0], rotation_xyzw: [0, 0, 0, 1] },
  });
  const payload = Buffer.alloc(2 * POINT_STRIDE_BYTES);
  payload.writeFloatLE(0.5, 0);
  payload.writeFloatLE(2.5, POINT_STRIDE_BYTES);
  const accepted = sessionStore.preparePointBatch(
    {
      type: 'point_batch_header',
      session_id: session.sessionId,
      publisher_id: session.publisherId,
      sequence: 2,
      timestamp: '2026-07-10T00:00:02Z',
      pose_sequence: 1,
      point_count: 2,
      point_format: POINT_FORMAT,
      encoding: 'binary_le',
      compression: 'none',
      stride_bytes: POINT_STRIDE_BYTES,
    },
    payload,
  );

  assert.throws(() => chunkStore.storeAcceptedBatch(accepted), /configured 1 chunk limit/);
  assert.equal(chunkStore.readSessionWorldChunks(session.sessionId).length, 0);
  chunkStore.close();
});

test('pose corrections are applied on rebuild, on live fusion, and after a restart', () => {
  const rootDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-corr-store-'));
  const sessionStore = new SessionStore();
  let chunkStore = new ChunkStore({ rootDir, chunkSizeMeters: 1, fuseVoxelMeters: 0.04, log: () => {} });
  const session = sessionStore.createSession({
    type: 'create_session',
    protocol_version: 1,
    session_id: 'corr',
    publisher_id: 'corr-pub',
    started_at: '2026-07-10T00:00:00Z',
    frame_id: 'map',
    units: 'meters',
  });
  chunkStore.syncSession(session);
  const storeBatch = (poseSequence: number, batchSequence: number): void => {
    sessionStore.applyPoseUpdate({
      type: 'pose_update',
      session_id: 'corr',
      publisher_id: 'corr-pub',
      sequence: poseSequence,
      timestamp: `2026-07-10T00:00:0${poseSequence}Z`,
      pose: { translation_m: [0, 0, 0], rotation_xyzw: [0, 0, 0, 1] },
    });
    const payload = Buffer.alloc(POINT_STRIDE_BYTES);
    payload.writeFloatLE(0.5, 0);
    payload.writeFloatLE(0.5, 4);
    payload.writeFloatLE(0.5, 8);
    const accepted = sessionStore.preparePointBatch(
      {
        type: 'point_batch_header',
        session_id: 'corr',
        publisher_id: 'corr-pub',
        sequence: batchSequence,
        timestamp: `2026-07-10T00:00:0${batchSequence}Z`,
        pose_sequence: poseSequence,
        point_count: 1,
        point_format: POINT_FORMAT,
        encoding: 'binary_le',
        compression: 'none',
        stride_bytes: POINT_STRIDE_BYTES,
      },
      payload,
    );
    chunkStore.storeAcceptedBatchDurably(accepted, { ...sessionStore.listSessions()[0], lastSequence: batchSequence });
    sessionStore.commitPointBatch(accepted);
  };
  const cellsOf = (): string => chunkStore.listSessionChunkKeys('corr').map((c) => c.chunkKey).sort().join(' ');

  storeBatch(1, 2);
  storeBatch(3, 4);
  assert.equal(cellsOf(), '0_0_0');

  // Rotate pose 3 by 90° about z and shift +2 m in x: (0.5,0.5,0.5) -> (1.5,0.5,0.5).
  const result = chunkStore.setPoseCorrections('corr', {
    session_id: 'corr',
    generated_at: '2026-07-10T00:00:10Z',
    poses: [{ pose_sequence: 3, pose: { translation_m: [2, 0, 0], rotation_xyzw: [0, 0, Math.SQRT1_2, Math.SQRT1_2] } }],
    tail: { translation_m: [0, 2, 0], rotation_xyzw: [0, 0, 0, 1] },
  });
  assert.equal(result.batches, 2);
  assert.equal(result.chunks, 2);
  assert.equal(cellsOf(), '0_0_0 1_0_0');
  const [corrected] = chunkStore.readSessionWorldChunks('corr').filter((b) => b.readFloatLE(0) > 1);
  assert.ok(Math.abs(corrected.readFloatLE(0) - 1.5) < 1e-6);
  assert.ok(Math.abs(corrected.readFloatLE(4) - 0.5) < 1e-6);

  // A live batch past the last corrected sequence gets the tail: (0.5,2.5,0.5).
  storeBatch(5, 6);
  assert.equal(cellsOf(), '0_0_0 0_2_0 1_0_0');

  // Restart: corrections come back from disk and still shape both replay and new batches.
  chunkStore.close();
  chunkStore = new ChunkStore({ rootDir, chunkSizeMeters: 1, fuseVoxelMeters: 0.04, log: () => {} });
  assert.equal(cellsOf(), '0_0_0 0_2_0 1_0_0');
  assert.equal(chunkStore.getPoseCorrections('corr')?.poses.length, 1);
  storeBatch(7, 8);
  assert.equal(cellsOf(), '0_0_0 0_2_0 1_0_0');

  // Removing them rebuilds from the raw logged poses: every point back in one cell.
  const raw = chunkStore.setPoseCorrections('corr', null);
  assert.equal(raw.batches, 4);
  assert.equal(cellsOf(), '0_0_0');
  assert.equal(chunkStore.getPoseCorrections('corr'), null);
  chunkStore.close();
});

test('a correction re-fuses only the batches and chunks it moves, matching a full rebuild', () => {
  const rootDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-partial-'));
  const sessionStore = new SessionStore();
  let chunkStore = new ChunkStore({ rootDir, chunkSizeMeters: 1, fuseVoxelMeters: 0.04, log: () => {} });
  const session = sessionStore.createSession({
    type: 'create_session',
    protocol_version: 1,
    session_id: 'partial',
    publisher_id: 'partial-pub',
    started_at: '2026-07-10T00:00:00Z',
    frame_id: 'map',
    units: 'meters',
  });
  chunkStore.syncSession(session);
  // Each batch is one local point (0.5, 0.5, 0.5) placed by its pose translation.
  const storeBatch = (poseSequence: number, batchSequence: number, tx: number): void => {
    sessionStore.applyPoseUpdate({
      type: 'pose_update',
      session_id: 'partial',
      publisher_id: 'partial-pub',
      sequence: poseSequence,
      timestamp: `2026-07-10T00:00:0${poseSequence}Z`,
      pose: { translation_m: [tx, 0, 0], rotation_xyzw: [0, 0, 0, 1] },
    });
    const payload = Buffer.alloc(POINT_STRIDE_BYTES);
    payload.writeFloatLE(0.5, 0);
    payload.writeFloatLE(0.5, 4);
    payload.writeFloatLE(0.5, 8);
    const accepted = sessionStore.preparePointBatch(
      {
        type: 'point_batch_header',
        session_id: 'partial',
        publisher_id: 'partial-pub',
        sequence: batchSequence,
        timestamp: `2026-07-10T00:00:0${batchSequence}Z`,
        pose_sequence: poseSequence,
        point_count: 1,
        point_format: POINT_FORMAT,
        encoding: 'binary_le',
        compression: 'none',
        stride_bytes: POINT_STRIDE_BYTES,
      },
      payload,
    );
    chunkStore.storeAcceptedBatchDurably(accepted, { ...sessionStore.listSessions()[0], lastSequence: batchSequence });
    sessionStore.commitPointBatch(accepted);
  };
  const cellsOf = (): string => chunkStore.listSessionChunkKeys('partial').map((c) => c.chunkKey).sort().join(' ');
  const worldOf = (): string =>
    chunkStore
      .readSessionWorldChunks('partial')
      .map((b) => b.toString('hex'))
      .sort()
      .join(',');
  const pose = (tx: number, ty = 0) => ({ translation_m: [tx, ty, 0] as [number, number, number], rotation_xyzw: [0, 0, 0, 1] as [number, number, number, number] });

  storeBatch(1, 2, 0); // chunk 0
  storeBatch(3, 4, 2); // chunk 2
  storeBatch(5, 6, 4); // chunk 4
  storeBatch(7, 8, 2); // chunk 2 again, shares it with batch 4
  assert.equal(cellsOf(), '0_0_0 2_0_0 4_0_0');

  // Move only pose 3 (batch 4) from chunk 2 to chunk 6. Chunk 2 must be rebuilt from
  // batch 8 alone; chunk 6 created; chunks 0 and 4 untouched.
  let result = chunkStore.setPoseCorrections('partial', {
    session_id: 'partial',
    generated_at: 'x',
    poses: [{ pose_sequence: 3, pose: pose(6) }],
  });
  assert.equal(result.mode, 'partial');
  assert.equal(result.chunks, 2, 'old chunk 2 + new chunk 6');
  assert.equal(result.batches, 2, 'batches 4 and 8 span the affected chunks');
  assert.equal(cellsOf(), '0_0_0 2_0_0 4_0_0 6_0_0');
  const chunk2 = chunkStore.deriveChunkLevel('partial', '2_0_0', 99);
  assert.equal(chunk2.byteLength, POINT_STRIDE_BYTES, 'chunk 2 holds only batch 8 now');
  assert.ok(Math.abs(chunk2.readFloatLE(0) - 2.5) < 1e-6);
  const partialWorld = worldOf();
  assert.deepEqual(chunkStore.rebuildSession('partial').mode, 'full');
  assert.equal(worldOf(), partialWorld, 'partial rebuild equals a full rebuild');

  // Below the re-fuse tolerance (default half a voxel): nothing happens.
  result = chunkStore.setPoseCorrections('partial', {
    session_id: 'partial',
    generated_at: 'x',
    poses: [{ pose_sequence: 3, pose: pose(6) }, { pose_sequence: 5, pose: pose(4.005) }],
  });
  assert.equal(result.mode, 'unchanged');

  // A tail moves every batch past the last corrected sequence (batches 6 and 8) by +1 y.
  result = chunkStore.setPoseCorrections('partial', {
    session_id: 'partial',
    generated_at: 'x',
    poses: [{ pose_sequence: 3, pose: pose(6) }],
    tail: pose(0, 1),
  });
  assert.equal(result.mode, 'partial');
  assert.equal(result.batches, 2);
  assert.equal(result.chunks, 4, 'two old cells vacated, two new cells filled');
  assert.equal(cellsOf(), '0_0_0 2_1_0 4_1_0 6_0_0');
  const tailWorld = worldOf();
  chunkStore.rebuildSession('partial');
  assert.equal(worldOf(), tailWorld);

  // Moving most batches falls back to a full rebuild; the index survives a restart.
  chunkStore.close();
  chunkStore = new ChunkStore({ rootDir, chunkSizeMeters: 1, fuseVoxelMeters: 0.04, log: () => {} });
  assert.equal(cellsOf(), '0_0_0 2_1_0 4_1_0 6_0_0');
  result = chunkStore.setPoseCorrections('partial', null);
  assert.equal(result.mode, 'full');
  assert.equal(cellsOf(), '0_0_0 2_0_0 4_0_0');
  chunkStore.close();
});

test('observation filter drops voxels the sensor kept looking at but rarely hit', () => {
  const rootDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-obs-'));
  const sessionStore = new SessionStore();
  let chunkStore = new ChunkStore({ rootDir, chunkSizeMeters: 1, fuseVoxelMeters: 0.04, log: () => {} });
  const session = sessionStore.createSession({
    type: 'create_session',
    protocol_version: 1,
    session_id: 'obs',
    publisher_id: 'obs-pub',
    started_at: '2026-07-10T00:00:00Z',
    frame_id: 'map',
    units: 'meters',
  });
  chunkStore.syncSession(session);
  let sequence = 0;
  // Stationary sensor at the origin, identity pose, level VLP-16 field of view.
  const storeBatch = (points: Array<[number, number, number]>): void => {
    const poseSequence = ++sequence;
    const batchSequence = ++sequence;
    sessionStore.applyPoseUpdate({
      type: 'pose_update',
      session_id: 'obs',
      publisher_id: 'obs-pub',
      sequence: poseSequence,
      timestamp: '2026-07-10T00:00:01Z',
      pose: { translation_m: [0, 0, 0], rotation_xyzw: [0, 0, 0, 1] },
    });
    const payload = Buffer.alloc(points.length * POINT_STRIDE_BYTES);
    points.forEach(([x, y, z], i) => {
      payload.writeFloatLE(x, i * POINT_STRIDE_BYTES);
      payload.writeFloatLE(y, i * POINT_STRIDE_BYTES + 4);
      payload.writeFloatLE(z, i * POINT_STRIDE_BYTES + 8);
    });
    const accepted = sessionStore.preparePointBatch(
      {
        type: 'point_batch_header',
        session_id: 'obs',
        publisher_id: 'obs-pub',
        sequence: batchSequence,
        timestamp: '2026-07-10T00:00:01Z',
        pose_sequence: poseSequence,
        point_count: points.length,
        point_format: POINT_FORMAT,
        encoding: 'binary_le',
        compression: 'none',
        stride_bytes: POINT_STRIDE_BYTES,
      },
      payload,
    );
    chunkStore.storeAcceptedBatchDurably(accepted, { ...sessionStore.listSessions()[0], lastSequence: batchSequence });
    sessionStore.commitPointBatch(accepted);
  };
  const finest = 99;
  const count = (chunkKey: string, filter?: { minHits: number; minRatio: number }): number =>
    chunkStore.deriveChunkLevel('obs', chunkKey, finest, filter).byteLength / POINT_STRIDE_BYTES;

  // Ten batches hit the wall at (5,0,0). Batch 3 also carries a flier in the same
  // chunk and batch 1 a point straight up, which the sensor's ±15° band never covers again.
  for (let i = 0; i < 10; i++) {
    const points: Array<[number, number, number]> = [[5.01, 0.01, 0.01]];
    if (i === 0) points.push([0.01, 0.01, 5.01]);
    if (i === 2) points.push([5.01, 0.51, 0.01]);
    storeBatch(points);
  }
  chunkStore.checkpointSession('obs');
  const chunks = new Map(chunkStore.listSessionChunks('obs').map((c) => [c.chunkKey, c]));
  assert.equal(chunks.get('5_0_0')?.opportunities, 10, 'wall chunk was in view for every batch');
  assert.equal(chunks.get('0_0_5')?.opportunities, 1, 'overhead chunk only counted when it got a point');

  assert.equal(count('5_0_0'), 2, 'unfiltered: wall voxel + flier');
  assert.equal(count('5_0_0', { minHits: 2, minRatio: 0 }), 1, 'min hits removes the flier');
  assert.equal(count('5_0_0', { minHits: 1, minRatio: 0.5 }), 1, 'flier ratio is 1/8');
  assert.equal(count('0_0_5', { minHits: 1, minRatio: 0.5 }), 1, 'a voxel with no chance to be re-seen keeps ratio 1');
  assert.equal(count('0_0_5', { minHits: 2, minRatio: 0 }), 0);
  assert.equal(count('5_0_0', { minHits: 1, minRatio: 0.9 }), 1, 'wall voxel: 10 hits over 10 opportunities');
  assert.equal(chunkStore.deriveChunkLevel('obs', '5_0_0', 0, { minHits: 2, minRatio: 0 }).byteLength, POINT_STRIDE_BYTES, 'coarse levels bin only the survivors');

  // Counters and baselines survive eviction, restart and a full rebuild.
  chunkStore.flushAll();
  assert.equal(count('5_0_0', { minHits: 1, minRatio: 0.5 }), 1, 'read back from the .acc sidecar');
  chunkStore.close();
  chunkStore = new ChunkStore({ rootDir, chunkSizeMeters: 1, fuseVoxelMeters: 0.04, log: () => {} });
  assert.equal(count('5_0_0'), 2);
  assert.equal(count('5_0_0', { minHits: 1, minRatio: 0.5 }), 1);
  chunkStore.rebuildSession('obs');
  assert.equal(count('5_0_0', { minHits: 1, minRatio: 0.5 }), 1, 'rebuild recounts opportunities');
  assert.equal(new Map(chunkStore.listSessionChunks('obs').map((c) => [c.chunkKey, c])).get('5_0_0')?.opportunities, 10);
  chunkStore.close();
});

test('deriveChunk reports new voxels since a version and a total a viewer can reconcile', () => {
  const rootDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-delta-'));
  const sessionStore = new SessionStore();
  const chunkStore = new ChunkStore({ rootDir, chunkSizeMeters: 1, fuseVoxelMeters: 0.04, numLevels: 3, log: () => {} });
  const session = sessionStore.createSession({
    type: 'create_session',
    protocol_version: 1,
    session_id: 'delta',
    publisher_id: 'delta-pub',
    started_at: '2026-07-10T00:00:00Z',
    frame_id: 'map',
    units: 'meters',
  });
  chunkStore.syncSession(session);
  let sequence = 0;
  const storeBatch = (points: Array<[number, number, number]>): void => {
    const poseSequence = ++sequence;
    const batchSequence = ++sequence;
    sessionStore.applyPoseUpdate({
      type: 'pose_update',
      session_id: 'delta',
      publisher_id: 'delta-pub',
      sequence: poseSequence,
      timestamp: '2026-07-10T00:00:01Z',
      pose: { translation_m: [0, 0, 0], rotation_xyzw: [0, 0, 0, 1] },
    });
    const payload = Buffer.alloc(points.length * POINT_STRIDE_BYTES);
    points.forEach(([x, y, z], i) => {
      payload.writeFloatLE(x, i * POINT_STRIDE_BYTES);
      payload.writeFloatLE(y, i * POINT_STRIDE_BYTES + 4);
      payload.writeFloatLE(z, i * POINT_STRIDE_BYTES + 8);
    });
    const accepted = sessionStore.preparePointBatch(
      {
        type: 'point_batch_header',
        session_id: 'delta',
        publisher_id: 'delta-pub',
        sequence: batchSequence,
        timestamp: '2026-07-10T00:00:01Z',
        pose_sequence: poseSequence,
        point_count: points.length,
        point_format: POINT_FORMAT,
        encoding: 'binary_le',
        compression: 'none',
        stride_bytes: POINT_STRIDE_BYTES,
      },
      payload,
    );
    chunkStore.storeAcceptedBatchDurably(accepted, { ...sessionStore.listSessions()[0], lastSequence: batchSequence });
    sessionStore.commitPointBatch(accepted);
  };
  const finest = 2; // 4 cm; level 1 = 8 cm; level 0 = 16 cm
  const n = (b: Buffer): number => b.byteLength / POINT_STRIDE_BYTES;

  // Three fine voxels, two of them inside the same 8 cm cell.
  storeBatch([[0.01, 0.01, 0.01], [0.05, 0.01, 0.01], [0.41, 0.41, 0.41]]);
  let key = chunkStore.deriveChunk('delta', '0_0_0', finest);
  assert.deepEqual([n(key.points), key.version, key.total], [3, 3, 3]);
  let coarse = chunkStore.deriveChunk('delta', '0_0_0', 1);
  assert.deepEqual([n(coarse.points), coarse.version, coarse.total], [2, 3, 2]);

  // A hit into an existing voxel: nothing new at any level, version unchanged.
  storeBatch([[0.012, 0.012, 0.012]]);
  let delta = chunkStore.deriveChunk('delta', '0_0_0', finest, undefined, key.version);
  assert.deepEqual([n(delta.points), delta.version, delta.total], [0, 3, 3]);

  // Two new fine voxels: one joins the existing 8 cm cell, one opens a new cell.
  storeBatch([[0.01, 0.05, 0.01], [0.81, 0.81, 0.81]]);
  delta = chunkStore.deriveChunk('delta', '0_0_0', finest, undefined, key.version);
  assert.deepEqual([n(delta.points), delta.version, delta.total], [2, 5, 5]);
  assert.ok(Math.abs(delta.points.readFloatLE(0) - 0.01) < 1e-6, 'delta is the tail in insertion order');
  assert.ok(Math.abs(delta.points.readFloatLE(POINT_STRIDE_BYTES) - 0.81) < 1e-6);
  const coarseDelta = chunkStore.deriveChunk('delta', '0_0_0', 1, undefined, coarse.version);
  assert.deepEqual([n(coarseDelta.points), coarseDelta.version, coarseDelta.total], [1, 5, 3], 'only the new 8 cm cell is sent');
  assert.equal(key.total + n(delta.points), delta.total, 'finest: holder count + delta == total');
  assert.equal(coarse.total + n(coarseDelta.points), coarseDelta.total, 'coarse: holder count + delta == total');

  // With a filter, a voxel that starts passing (2nd hit) is not "new" by index: the
  // totals disagree, which is the server's cue to send a keyframe.
  const filter = { minHits: 2, minRatio: 0 };
  const filteredKey = chunkStore.deriveChunk('delta', '0_0_0', finest, filter);
  assert.deepEqual([n(filteredKey.points), filteredKey.total], [1, 1], 'only the twice-hit voxel passes');
  storeBatch([[0.052, 0.012, 0.012]]); // second hit on voxel #1
  const filteredDelta = chunkStore.deriveChunk('delta', '0_0_0', finest, filter, filteredKey.version);
  assert.equal(n(filteredDelta.points), 0);
  assert.equal(filteredDelta.total, 2);
  assert.notEqual(filteredKey.total + n(filteredDelta.points), filteredDelta.total, 'divergence detected');

  // Same answers from disk (the .bin keeps insertion order; the filter path reads .acc).
  chunkStore.flushAll();
  const fromDisk = chunkStore.deriveChunk('delta', '0_0_0', finest, undefined, 3);
  assert.deepEqual([n(fromDisk.points), fromDisk.version, fromDisk.total], [2, 5, 5]);
  const fromDiskFiltered = chunkStore.deriveChunk('delta', '0_0_0', finest, filter);
  assert.equal(fromDiskFiltered.total, 2);
  chunkStore.close();
});

test('a spin that sees far is stored, also when it needs more chunks than are kept in memory', () => {
  const rootDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-far-spin-'));
  const sessionStore = new SessionStore();
  const chunkStore = new ChunkStore({ rootDir, chunkSizeMeters: 1, maxDirtyChunks: 8 });
  const session = sessionStore.createSession({
    type: 'create_session', protocol_version: 1, session_id: 'far', publisher_id: 'far', started_at: '2026-12-23T00:00:00Z',
    frame_id: 'map', units: 'meters',
  });
  const count = 1_000; // each point in a chunk of its own
  for (let spin = 0; spin < 2; spin += 1) {
    const common = { session_id: 'far', publisher_id: 'far', timestamp: '2026-12-23T00:00:01Z' };
    sessionStore.applyPoseUpdate({
      type: 'pose_update', ...common, sequence: 2 * spin + 1, pose: { translation_m: [0, 0, 0], rotation_xyzw: [0, 0, 0, 1] },
    });
    const payload = Buffer.alloc(count * POINT_STRIDE_BYTES);
    for (let i = 0; i < count; i += 1) payload.writeFloatLE(i + 0.5, i * POINT_STRIDE_BYTES);
    const accepted = sessionStore.preparePointBatch(
      {
        type: 'point_batch_header', ...common, sequence: 2 * spin + 2, pose_sequence: 2 * spin + 1, point_count: count,
        point_format: POINT_FORMAT, encoding: 'binary_le', compression: 'none', stride_bytes: POINT_STRIDE_BYTES,
        bounds_local: { min: [0.5, 0, 0], max: [count - 0.5, 0, 0] },
      },
      payload,
    );
    const { touchedKeys } = chunkStore.storeAcceptedBatchDurably(accepted, { ...session, lastSequence: 2 * spin + 2 });
    assert.equal([...touchedKeys].length, count);
    sessionStore.commitPointBatch(accepted);
  }
  chunkStore.flushSession('far');
  assert.equal(chunkStore.getSessionLogSummary('far').dirtyChunks, 0);
  chunkStore.close();
  fs.rmSync(rootDir, { recursive: true, force: true });
});
