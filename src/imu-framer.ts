// IMU record framing for the CDC stream: the BNO085 streamer emits fixed 20-byte
// binary records, but the same USB CDC port also carries text lines (firmware
// BLE event passthrough `PCVEVT {...}`, the `PCVSRC=` command replies, boot
// noise). A text insertion shifts the record phase, so framing must stay
// validated for the life of the stream — a sync-once reader forwards
// permanently misaligned garbage after the first text line (measured on the
// 2026-12-14 dual-room walk: device emitting 452 rec/s with ~zero drops while
// the journal received ~57 valid records/s and a 55% corrupt sidecar).
//
// The framer:
//   - starts at unknown byte phase, resyncs on a run of structurally valid
//     consecutive records (kind 1-3, flags <= 3, seq +1, finite floats),
//   - keeps validating every record while forwarding whole aligned blocks,
//   - on the first invalid record (text, corruption, serial glitch) drops back
//     into resync and recovers within two records of clean data.
import { IMU_RECORD_BYTES } from './protocol.js';

// The streamer's seq counter is shared/drop-prone: a clean 10s live capture
// (3935 records) shows seq deltas of 1 (92%), but also 2-8 from legitimately
// skipped numbers. Continuity therefore accepts any forward gap up to
// MAX_SEQ_DELTA (wrap-aware) instead of strict +1 — strict +1 rejected ~8% of
// perfectly valid records and forced a resync per gap.
const MAX_SEQ_DELTA = 16;

// The stream sometimes loses the last 12 bytes of a record (13 times in walk 1), so
// the next record's header lands where this one's floats belong. Read as floats
// those bytes are finite and wildly wrong (2.7e31 m/s²), which one sample is enough
// to wreck the gravity filter with. No real reading looks like a header that
// continues this record's sequence number and clock.
const CUT_AT = 8;
const MAX_HEADER_GAP_US = 1_000_000;

function cutShort(buffer: Buffer, offset: number): boolean {
  const next = offset + CUT_AT;
  return (
    buffer[next] >= 1 &&
    buffer[next] <= 3 &&
    buffer[next + 1] <= 3 &&
    seqGapAcceptable(buffer.readUInt16LE(offset + 2), buffer.readUInt16LE(next + 2)) &&
    ((buffer.readUInt32LE(next + 4) - buffer.readUInt32LE(offset + 4)) >>> 0) < MAX_HEADER_GAP_US
  );
}

function seqGapAcceptable(prevSeq: number, nextSeq: number): boolean {
  const delta = (nextSeq - prevSeq) & 0xffff;
  return delta >= 1 && delta <= MAX_SEQ_DELTA;
}

export class ImuRecordFramer {
  private remainder: Buffer = Buffer.alloc(0);
  private synced = false;
  private lastSeq = -1;

  constructor(private readonly onSync: () => void = () => {}) {}

  private static validRecordAt(buffer: Buffer, offset: number): boolean {
    const kind = buffer[offset];
    if (kind < 1 || kind > 3 || buffer[offset + 1] > 3) return false;
    if (
      !Number.isFinite(buffer.readFloatLE(offset + 8)) ||
      !Number.isFinite(buffer.readFloatLE(offset + 12)) ||
      !Number.isFinite(buffer.readFloatLE(offset + 16))
    ) {
      return false;
    }
    return !cutShort(buffer, offset);
  }

  private resync(): void {
    for (;;) {
      for (let phase = 0; phase < IMU_RECORD_BYTES; phase += 1) {
        // Judging a phase takes two whole records. With fewer bytes than that,
        // keep them all and wait: sliding now would drop phases never looked at.
        if (this.remainder.byteLength < phase + 2 * IMU_RECORD_BYTES) return;
        if (
          ImuRecordFramer.validRecordAt(this.remainder, phase) &&
          ImuRecordFramer.validRecordAt(this.remainder, phase + IMU_RECORD_BYTES) &&
          seqGapAcceptable(
            this.remainder.readUInt16LE(phase + 2),
            this.remainder.readUInt16LE(phase + IMU_RECORD_BYTES + 2),
          )
        ) {
          this.remainder = this.remainder.subarray(phase);
          if (!this.synced) {
            this.synced = true;
            this.onSync();
          }
          return;
        }
      }
      // No phase matched in this window: slide forward by one record span and
      // rescan. Sliding (rather than keeping only a tail) matters after a text
      // insertion — the bytes after the text are valid records that a tail-drop
      // would eat wholesale (observed in testing: a 47-byte text line made one
      // tail-drop discard 200 bytes of clean records).
      this.remainder = this.remainder.subarray(IMU_RECORD_BYTES);
    }
  }

  /** Feed a raw chunk; returns whole aligned record blocks (possibly empty). */
  push(chunk: Buffer): Buffer[] {
    this.remainder = Buffer.concat([this.remainder, chunk]);
    if (!this.synced) {
      this.resync();
      if (!this.synced) {
        return [];
      }
    }
    const out: Buffer[] = [];
    while (this.remainder.byteLength >= IMU_RECORD_BYTES) {
      // validate the block record-by-record; the longest valid prefix is emitted
      let good = 0;
      while (
        good + IMU_RECORD_BYTES <= this.remainder.byteLength &&
        ImuRecordFramer.validRecordAt(this.remainder, good) &&
        (this.lastSeq < 0 ||
          seqGapAcceptable(this.lastSeq, this.remainder.readUInt16LE(good + 2)))
      ) {
        good += IMU_RECORD_BYTES;
        this.lastSeq = this.remainder.readUInt16LE(good - IMU_RECORD_BYTES + 2);
      }
      if (good > 0) {
        out.push(Buffer.from(this.remainder.subarray(0, good)));
        this.remainder = Buffer.from(this.remainder.subarray(good));
      }
      if (this.remainder.byteLength >= IMU_RECORD_BYTES) {
        // the next record failed validation: text/corruption — resync
        this.synced = false;
        this.lastSeq = -1;
        this.resync();
        if (!this.synced) {
          break;
        }
      }
    }
    return out;
  }
}
