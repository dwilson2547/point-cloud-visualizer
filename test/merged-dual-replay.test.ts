import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';

import { reservePort, startServer, stopServer } from './helpers.js';
import { replayMergedDual } from '../scripts/replay-merged-dual.js';
import { recordingFile } from '../src/recordings.js';
import { skipWithout } from './recordings.js';

// Merged-dual replay: the end-to-end regression for the dual-head pre-pipeline
// (scripts/replay-merged-dual.ts). Replays a real dual capture window (walk4,
// both sensors' journals, no IMU — the merge stage runs before deskew) through
// a sandboxed server and the real KISS-ICP worker, then asserts the result is
// USABLE, not just non-crashing:
//   - the pairing fuses ≥90% of the spins (both belts in one cloud),
//   - every spin's batch lands in the session (the ack-drain held),
//   - the trajectory is physically sane for a room-scale walk (no phantom
//     462 m paths / 174° rotations — the divergence signature that broke the
//     raw dual-head runs),
//   - the stored session contains every batch and closes.
// Skips when the walk4 journals are absent (data/ is per-host) or SKIP_DUAL=1.
// Runtime ~40 s.

const ROOT = path.resolve(import.meta.dirname, '..');
const JOURNAL_A = recordingFile('dual-room-walk4-2026-12-14', 'a');
const JOURNAL_B = recordingFile('dual-room-walk4-2026-12-14', 'b');
const SKIP =
  process.env.SKIP_DUAL === '1' || skipWithout(JOURNAL_A, JOURNAL_B);

test('merged dual replay produces a complete, room-scale-sane session', { skip: SKIP }, async () => {
  const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-merged-dual-'));
  try {
    const port = await reservePort();
    const server = await startServer(port, dataDir);
    try {
      const result = await replayMergedDual({
        journalAPath: JOURNAL_A,
        journalBPath: JOURNAL_B,
        serverUrl: `ws://127.0.0.1:${port}/ws/ingest`,
        replaySessionId: 'merged-dual-e2e',
        skipSeconds: 30,
        maxSeconds: 20,
      });

      const totalSpins = result.mergedSpins + result.aOnlySpins;
      // ~200 spins in 20 s at the sensors' 10 Hz; the window must produce a
      // real stream at all.
      assert.ok(totalSpins >= 150, `expected ≥150 merged spins in 20 s, got ${totalSpins}`);
      // The pairing must fuse both belts in ≥90% of the spins: fewer means the B
      // side is silently starving. Whether each got the RIGHT partner is checked in
      // spin-pairing.test.ts; a wrong one counts here too.
      assert.ok(
        result.mergedSpins / totalSpins >= 0.9,
        `only ${result.mergedSpins}/${totalSpins} spins carry both sensors`,
      );
      // B must actually contribute points, roughly half the merged cloud.
      assert.ok(
        result.pointsB > result.pointsA * 0.3,
        `B contributed ${result.pointsB} points vs A's ${result.pointsA} — fusion is lopsided`,
      );

      // Every pose finite; every trajectory sample sane.
      for (const s of result.trajectory) {
        assert.ok(Number.isFinite(s.t) && Number.isFinite(s.xyz[0]) && Number.isFinite(s.xyz[1]) && Number.isFinite(s.xyz[2]));
        assert.ok(Number.isFinite(s.q[0]) && Number.isFinite(s.q[1]) && Number.isFinite(s.q[2]) && Number.isFinite(s.q[3]));
        const qn = Math.hypot(s.q[0], s.q[1], s.q[2], s.q[3]);
        assert.ok(Math.abs(qn - 1) < 1e-3, `pose quaternion not unit: ${qn}`);
      }

      // Physics sanity for a 20 s deliberately-slow room walk: no phantom
      // paths (the 462 m/101 s divergence signature), no teleporting.
      assert.ok(result.pathLengthM < 10, `path ${result.pathLengthM} m in 20 s is not room-scale`);
      assert.ok(result.totalRotationDeg < 180, `rotation ${result.totalRotationDeg}° in 20 s is not room-scale`);
      assert.ok(result.netDisplacementM <= result.pathLengthM + 1e-6, 'net displacement exceeds path length');

      // The server stored everything: batch count == spins, session closed.
      await new Promise((resolve) => setTimeout(resolve, 500));
      const response = await fetch(`http://127.0.0.1:${port}/sessions`);
      assert.ok(response.ok);
      const sessions = (await response.json()) as {
        sessionId: string;
        pointBatches: number;
        totalPoints: number;
        closed: boolean;
      }[];
      const session = sessions.find((s) => s.sessionId === 'merged-dual-e2e');
      assert.ok(session, 'merged session present in server session list');
      assert.equal(session.pointBatches, totalSpins, 'every spin stored as a batch');
      assert.ok(session.totalPoints > 1_000_000, `stored ${session.totalPoints} points — too few for a 20 s dual window`);
      assert.equal(session.closed, true, 'session closed cleanly');
    } finally {
      await stopServer(server);
    }
  } finally {
    fs.rmSync(dataDir, { recursive: true, force: true });
  }
});
