import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';

import { cutRecording } from '../scripts/cut-recording.js';
import { RawJournalWriter, readRawJournal } from '../src/raw-journal.js';

const S = 1_000_000;

function recording(dir: string, name: string, startUs: number, clock: (s: number) => number): string {
  const file = path.join(dir, name);
  const writer = new RawJournalWriter(file, { create_raw_capture: { session_id: name }, tagged: true } as never);
  for (let s = 0; s < 20; s += 1) {
    const packet = Buffer.alloc(1207, s);
    packet[0] = 1;
    packet.writeUInt32LE(clock(s), 1201);
    writer.writeFrame(packet, startUs + s * S);
  }
  writer.close();
  return file;
}

test('cuts both recordings by the clock of the first, and leaves the frames as they were', (t) => {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'cut-'));
  t.after(() => fs.rmSync(dir, { recursive: true }));
  const a = recording(dir, 'a.raw', 100 * S, (s) => s * S);
  const b = recording(dir, 'b.raw', 103 * S, (s) => s * S); // began 3 s later
  const [outA, outB] = [path.join(dir, 'x-a.raw'), path.join(dir, 'x-b.raw')];
  assert.equal(cutRecording(a, outA, 5, 10), 5);
  assert.equal(cutRecording(b, outB, 5, 10, a), 5);
  const [cutA, cutB] = [readRawJournal(outA), readRawJournal(outB)];
  assert.deepEqual(cutA.frames.map((f) => f.wallUs / S), [105, 106, 107, 108, 109]);
  assert.deepEqual(cutB.frames.map((f) => f.wallUs / S), [105, 106, 107, 108, 109]);
  assert.deepEqual(cutA.frames[0].payload, readRawJournal(a).frames[5].payload);
  assert.equal(cutA.header.tagged, true);
});

test('refuses to overwrite, an empty cut, and one after the lidar clock starts over', (t) => {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'cut-'));
  t.after(() => fs.rmSync(dir, { recursive: true }));
  const a = recording(dir, 'a.raw', 100 * S, (s) => (s < 8 ? 3592 + s : s - 8) * S);
  const out = path.join(dir, 'out.raw');
  assert.throws(() => cutRecording(a, a, 0, 5), /there already/);
  assert.throws(() => cutRecording(a, out, 50, 60), /nothing between/);
  assert.throws(() => cutRecording(a, out, 12, 15), /starts over/);
  assert.equal(cutRecording(a, out, 5, 12), 7); // the clock starting over inside the cut is fine
});
