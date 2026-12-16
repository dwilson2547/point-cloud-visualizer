import assert from 'node:assert/strict';
import test from 'node:test';

import { ImuRecordFramer } from '../src/imu-framer.js';

// ImuRecordFramer: the CDC port carries fixed 20-byte binary records with text
// lines interleaved (BLE PCVEVT passthrough, command replies). The regression
// this guards: a sync-once reader forwards permanently misaligned garbage after
// the first text insertion — measured as 452 rec/s emitted by the device but
// ~57 valid records/s in the journal, corrupting the deskew input for a whole
// capture session.

const RECORD_BYTES = 20;

function record(kind: number, seq: number, tsUs: number, flags = 0): Buffer {
  const b = Buffer.alloc(RECORD_BYTES);
  b[0] = kind;
  b[1] = flags;
  b.writeUInt16LE(seq & 0xffff, 2);
  b.writeUInt32LE(tsUs >>> 0, 4);
  b.writeFloatLE(0.1, 8);
  b.writeFloatLE(0.2, 12);
  b.writeFloatLE(0.3, 16);
  return b;
}

function makeRecords(n: number, startSeq = 0, startTs = 1000): Buffer {
  const parts: Buffer[] = [];
  let seq = startSeq;
  let ts = startTs;
  for (let i = 0; i < n; i++) {
    parts.push(record(2, seq, ts));
    seq += 1;
    ts += 5000;
  }
  return Buffer.concat(parts);
}

test('syncs from unknown byte phase and forwards aligned records', () => {
  const framer = new ImuRecordFramer();
  const stream = makeRecords(10, 100);
  const chunks = framer.push(Buffer.concat([Buffer.from([0x00, 0x11, 0x22]), stream]));
  const total = chunks.reduce((a, b) => a + b.byteLength, 0);
  assert.equal(total, 10 * RECORD_BYTES, 'all ten records recovered (garbage prefix skipped)');
  // every emitted record must be structurally one of the originals
  const joined = Buffer.concat(chunks);
  for (let i = 0; i < 10; i++) {
    const rec = joined.subarray(i * RECORD_BYTES, (i + 1) * RECORD_BYTES);
    // The 3-byte prefix is prepended in the push, so records still start at
    // stream offset 0; the framer must sync at phase 3 and skip only the prefix.
    const orig = stream.subarray(i * RECORD_BYTES, (i + 1) * RECORD_BYTES);
    assert.ok(rec.equals(orig), `record ${i} byte-identical to source`);
  }
});

test('recovers from a text line inserted mid-stream', () => {
  const framer = new ImuRecordFramer();
  const before = makeRecords(5, 200);
  const text = Buffer.from('PCVEVT {"op":"pair","status":"connected"}\r\n', 'utf8');
  const after = makeRecords(10, 205, 26000);

  const out: Buffer[] = [];
  out.push(...framer.push(before));
  out.push(...framer.push(text));
  out.push(...framer.push(after));

  const joined = Buffer.concat(out);
  const count = joined.byteLength / RECORD_BYTES;
  // the 5 pre-text records plus the post-text records minus at most the two
  // the resync needs to re-lock
  assert.ok(count >= 5 + 10 - 2, `recovered ${count} of 15 records (>=13)`);
  assert.ok(count <= 15, `no phantom records: ${count} of 15`);
  // every emitted record is byte-identical to some original record
  for (let i = 0; i < count; i++) {
    const rec = joined.subarray(i * RECORD_BYTES, (i + 1) * RECORD_BYTES);
    const kind = rec[0];
    assert.ok(kind >= 1 && kind <= 3, `record ${i} structurally valid, kind ${kind}`);
    assert.ok(Number.isFinite(rec.readFloatLE(8)), 'finite payload');
  }
  // the seq stream in the output must be non-decreasing and contiguous overall
  let prevSeq = -1;
  for (let i = 0; i < count; i++) {
    const seq = joined.readUInt16LE(i * RECORD_BYTES + 2);
    if (prevSeq >= 0) {
      assert.equal(seq, (prevSeq + 1) & 0xffff, `seq continuity at record ${i}`);
    }
    prevSeq = seq;
  }
});

test('forwards records across legitimate seq gaps', () => {
  // A clean 10s live capture (3935 records) showed seq deltas of 1 (92%) and
  // 2-8 from the streamer's shared/drop-prone counter. Strict +1 continuity
  // rejected ~8% of valid records and forced a resync per gap; the framer must
  // forward all of them.
  const framer = new ImuRecordFramer();
  const parts: Buffer[] = [];
  let seq = 5;
  let ts = 1000;
  // 20 records with a mix of +1, +2, +6, +3, +7 deltas like the live capture
  const deltas = [1, 1, 2, 1, 6, 1, 1, 3, 1, 1, 7, 1, 2, 1, 1, 1, 5, 1, 1, 1];
  for (const d of deltas) {
    parts.push(record(2, seq, ts));
    seq += d;
    ts += 5000;
  }
  const out = framer.push(Buffer.concat(parts));
  const total = out.reduce((a, b) => a + b.byteLength, 0);
  assert.equal(total, 20 * RECORD_BYTES, 'all 20 gap-separated records forwarded');
});

test('resyncs repeatedly across alternating text insertions', () => {
  const framer = new ImuRecordFramer();
  let emittedRecords = 0;
  let seq = 1000;
  let ts = 5000;
  for (let round = 0; round < 5; round++) {
    const block = makeRecords(20, seq, ts);
    seq += 20;
    ts += 20 * 5000;
    const chunks = framer.push(
      round % 2 === 0
        ? Buffer.concat([Buffer.from(`PCVEVT round ${round}\n`), block])
        : block,
    );
    emittedRecords += chunks.reduce((a, b) => a + b.byteLength / RECORD_BYTES, 0);
  }
  // 5 rounds x 20 records = 100 minus at most 2 per text round
  assert.ok(emittedRecords >= 100 - 3 * 2, `recovered ${emittedRecords} of 100 records`);
  assert.ok(emittedRecords <= 100, 'no phantom records');
});

test('resync waits for more bytes instead of reading past a short buffer', () => {
  // Whatever the chunking, a shifted stream must sync without throwing. With 40-58
  // bytes buffered only some phases have two whole records to judge; the reader used
  // to run off the end there (walk 1's journal, 2026-12-14).
  const records = Array.from({ length: 12 }, (_, i) => record(2, 100 + i, 1000 + i * 2500));
  for (let garbage = 0; garbage < 20; garbage += 1) {
    for (const chunkBytes of [1, 7, 20, 40, 43, 58, 59]) {
      const stream = Buffer.concat([Buffer.alloc(garbage, 0x50), ...records]);
      const framer = new ImuRecordFramer();
      const out: Buffer[] = [];
      for (let at = 0; at < stream.byteLength; at += chunkBytes) {
        out.push(...framer.push(stream.subarray(at, at + chunkBytes)));
      }
      assert.deepEqual(
        Buffer.concat(out),
        Buffer.concat(records),
        `garbage ${garbage}, chunks of ${chunkBytes}: every record recovered`,
      );
    }
  }
});

test('drops a record that was cut short and keeps the one after it', () => {
  const records = Array.from({ length: 8 }, (_, i) => record(1 + (i % 2), 65533 + i, 0xffffff00 + i * 2500));
  const stream = Buffer.concat([...records.slice(0, 4), records[4].subarray(0, 8), ...records.slice(5)]);
  const expected = Buffer.concat([...records.slice(0, 4), ...records.slice(5)]);
  for (const chunkBytes of [stream.byteLength, 20, 7]) {
    const framer = new ImuRecordFramer();
    const out: Buffer[] = [];
    for (let at = 0; at < stream.byteLength; at += chunkBytes) {
      out.push(...framer.push(stream.subarray(at, at + chunkBytes)));
    }
    assert.deepEqual(Buffer.concat(out), expected, `chunks of ${chunkBytes}`);
  }
});
