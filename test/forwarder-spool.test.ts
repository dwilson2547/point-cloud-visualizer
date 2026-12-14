import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';

import { FrameSpool } from '../src/forwarder-spool.js';

// FrameSpool: the edge-side outage buffer. FIFO append/replay/commit semantics
// across rolling segment files, cap enforcement, and torn-tail discard. The
// WebSocket is faked — the spool only needs send(data, {binary}, cb) with
// in-order delivery.

interface FakeWs {
  sent: Buffer[];
  send(data: Buffer, options: { binary: boolean }, callback: (error?: Error) => void): void;
}

function fakeWs(): FakeWs {
  return {
    sent: [],
    send(data, _options, callback) {
      this.sent.push(data);
      callback();
    },
  };
}

function spoolDir(): string {
  return fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-spool-'));
}

function makeSpool(dir: string, maxBytes = 1024 * 1024): FrameSpool {
  return new FrameSpool(dir, 'test-session', maxBytes);
}

test('FrameSpool appends, replays FIFO and commits per segment', async () => {
  const dir = spoolDir();
  const spool = makeSpool(dir);
  spool.append(Buffer.from('first'));
  spool.append(Buffer.from('second'));
  spool.append(Buffer.from('third'));
  assert.equal(spool.appended, 3);
  assert.equal(spool.size, 3 * 4 + 16);

  const ws = fakeWs() as unknown as import('ws').WebSocket;
  const result = await spool.replayOldest(ws);
  assert.ok(result);
  assert.equal(result!.sentRecords, 3);
  assert.deepEqual((ws as unknown as FakeWs).sent.map((buffer) => buffer.toString()), [
    'first',
    'second',
    'third',
  ]);
  // Nothing is dropped until commit — a disconnect mid-replay re-sends.
  assert.equal(spool.size, 3 * 4 + 16);
  spool.commitReplayed();
  assert.equal(spool.size, 0);
  assert.equal(await spool.replayOldest(ws), null);
  spool.destroy();
});

test('FrameSpool rolls segments in order and replays them FIFO', async () => {
  const dir = spoolDir();
  const spool = makeSpool(dir, 1024 ** 3);
  const frames = Array.from({ length: 40_000 }, (_, index) => {
    const buffer = Buffer.alloc(1206);
    buffer.writeUInt16LE(index & 0xffff, 0);
    return buffer;
  });
  for (const frame of frames) {
    spool.append(frame);
  }
  // 40k records × 1210 B ≈ 48 MB → multiple 16 MB segments.
  const ws = fakeWs() as unknown as import('ws').WebSocket;
  const received: number[] = [];
  (ws as unknown as FakeWs).send = (data, _options, callback) => {
    received.push(data.readUInt16LE(0));
    callback();
  };
  let segments = 0;
  for (;;) {
    const result = await spool.replayOldest(ws);
    if (!result) {
      break;
    }
    assert.ok(result.sentRecords > 0);
    spool.commitReplayed();
    segments += 1;
  }
  assert.ok(segments >= 2, `expected multiple segments, got ${segments}`);
  // FIFO order across segments: 0, 1, 2, ... wrapping the u16.
  const expected = frames.map((_, index) => index & 0xffff);
  assert.deepEqual(received, expected);
  spool.destroy();
});

test('FrameSpool drops new frames once the cap is reached and keeps the prefix', async () => {
  const dir = spoolDir();
  const spool = makeSpool(dir, 16); // room for exactly one 8-byte record
  assert.equal(spool.append(Buffer.alloc(8)), true);
  assert.equal(spool.append(Buffer.from('bb')), false); // would exceed the cap
  assert.equal(spool.dropped, 1);
  const ws = fakeWs() as unknown as import('ws').WebSocket;
  const result = await spool.replayOldest(ws);
  assert.equal(result!.sentRecords, 1);
  assert.deepEqual((ws as unknown as FakeWs).sent, [Buffer.alloc(8)]);
  spool.commitReplayed();
  assert.equal(spool.size, 0);
  // Space again after the commit.
  assert.equal(spool.append(Buffer.from('cc')), true);
  spool.destroy();
});

test('FrameSpool detects a torn tail and a fresh run appends to a new segment', async () => {
  const dir = spoolDir();
  // Simulate a crashed previous run: a valid record followed by a partial one.
  const good = Buffer.from('good-payload');
  const prefix = Buffer.alloc(4);
  prefix.writeUInt32LE(good.byteLength, 0);
  fs.writeFileSync(
    path.join(dir, 'test-session-000000.spoolseg'),
    Buffer.concat([prefix, good, Buffer.from([0x40, 0x00, 0x00])]),
  );
  const spool = makeSpool(dir);
  assert.equal(spool.size, 4 + good.byteLength + 3);
  // New data from the restarted run must not land in the torn segment.
  spool.append(Buffer.from('fresh'));
  const ws = fakeWs() as unknown as import('ws').WebSocket;
  const first = await spool.replayOldest(ws);
  assert.equal(first!.sentRecords, 1);
  assert.equal(first!.tornBytes, 3);
  assert.deepEqual((ws as unknown as FakeWs).sent, [good]);
  spool.commitReplayed();
  const second = await spool.replayOldest(ws);
  assert.equal(second!.sentRecords, 1);
  assert.deepEqual((ws as unknown as FakeWs).sent, [good, Buffer.from('fresh')]);
  spool.commitReplayed();
  assert.equal(spool.size, 0);
  assert.equal(await spool.replayOldest(ws), null);
  spool.destroy();
});

test('FrameSpool destroy removes its files only', () => {
  const dir = spoolDir();
  const spool = makeSpool(dir);
  spool.append(Buffer.from('x'));
  const other = path.join(dir, 'other-session-000000.spoolseg');
  fs.writeFileSync(other, Buffer.alloc(10));
  spool.destroy();
  assert.ok(!fs.existsSync(path.join(dir, 'test-session-000000.spoolseg')));
  assert.ok(fs.existsSync(other), 'files from other sessions are untouched');
});
