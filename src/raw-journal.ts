// Raw capture journal: the lossless record of everything a raw-capture ingest
// connection received, so any capture can be replayed through the raw inlet
// (scripts/replay-raw-capture.ts) and re-run against new odometry/fusion code
// without the sensor. This is the offline development loop for
// docs/vlp16-moving-odometry.md and the basis of capture playback.
//
// File layout (<dataDir>/log/<sessionId>.raw), little-endian:
//   Header (24 bytes): u32 magic 'PCVJ', u16 version, u16 header-JSON length
//                      hi, u32 header-JSON length lo, u32 reserved
//     then header JSON bytes (the create_session raw_capture config, so a
//     replay reconstructs the session; the journal is incomplete and refused
//     by the reader without it)
//   Frame records: u32 magic 'PCVF', u32 payload length, u64 wall-clock µs,
//     u32 crc32(payload), then payload
// The payload is exactly the wire frame as the server received it — for
// IMU-tagged connections the tagged envelope ([u8 kind][data]), for bare
// connections the untagged packet. Torn tails (crash mid-write) are detected
// by CRC and truncated on read.

import fs from 'node:fs';
import path from 'node:path';
import zlib from 'node:zlib';

import { inSensorOrder } from './sensor-order.js';

export const JOURNAL_MAGIC = 0x4a564350; // 'PCVJ'
export const FRAME_MAGIC = 0x46564350; // 'PCVF'
const JOURNAL_VERSION = 1;
const HEADER_FIXED_BYTES = 24;
const FRAME_FIXED_BYTES = 24;

export interface JournalHeader {
  // The create_session message's raw_capture block, verbatim (sensor,
  // calibration, odometry options, imu declaration). The replay rewrites
  // session_id/publisher_id but keeps the rest.
  create_raw_capture: Record<string, unknown>;
  // True when the connection's frames were tagged envelopes (raw_capture.imu
  // was declared). The replay must speak the same framing.
  tagged: boolean;
}

// Append-only writer; frames are buffered and flushed eagerly (the raw path
// is ~9 Mbps, not worth batching), fsync on close.
export class RawJournalWriter {
  private readonly fd: number;
  private closed = false;
  // Whole frames in the file: what the forwarder may forget (session_ack received_frames).
  frames = 0;
  bytes = 0; // where the next record starts

  constructor(readonly filePath: string, header: JournalHeader) {
    fs.mkdirSync(path.dirname(filePath), { recursive: true });
    this.fd = fs.openSync(filePath, 'a');
    const size = fs.fstatSync(this.fd).size;
    if (size > 0) {
      // Reopen after a reconnect (raw-capture resume): validate the existing
      // header and keep appending — one journal per capture, even across
      // forwarder reconnects. A mismatched raw_capture config means the
      // forwarder was restarted with different flags mid-session; the replay
      // would use the original header, so refuse rather than silently mix.
      const file = fs.readFileSync(filePath);
      const existing = parseJournalHeader(file);
      const existingCapture = JSON.stringify(existing.create_raw_capture);
      const newCapture = JSON.stringify(header.create_raw_capture);
      if (existingCapture !== newCapture) {
        fs.closeSync(this.fd);
        throw new Error(
          `raw journal ${filePath}: reopen with a different raw_capture config (had ${existingCapture}, got ${newCapture})`,
        );
      }
      this.frames = framesOf(file).frames.length;
      this.bytes = size;
      return;
    }
    const json = Buffer.from(JSON.stringify(header), 'utf8');
    const out = Buffer.allocUnsafe(HEADER_FIXED_BYTES);
    out.writeUInt32LE(JOURNAL_MAGIC, 0);
    out.writeUInt16LE(JOURNAL_VERSION, 4);
    out.writeUInt16LE(json.byteLength >>> 16, 6);
    out.writeUInt32LE(json.byteLength & 0xffffffff, 8);
    out.writeUInt32LE(0, 12);
    out.writeUInt32LE(0, 16);
    out.writeUInt32LE(0, 20);
    fs.writeSync(this.fd, Buffer.concat([out, json]));
    this.bytes = out.byteLength + json.byteLength;
  }

  // `payload` is the wire frame as received (envelope or bare packet). Throws when it could
  // not be written whole (disk full); it does not count then, and the sender has to keep it.
  writeFrame(payload: Buffer, wallUs: number): void {
    if (this.closed) {
      return;
    }
    const frame = Buffer.allocUnsafe(FRAME_FIXED_BYTES);
    frame.writeUInt32LE(FRAME_MAGIC, 0);
    frame.writeUInt32LE(payload.byteLength, 4);
    frame.writeBigUInt64LE(BigInt(wallUs), 8);
    frame.writeUInt32LE(zlib.crc32(payload), 16);
    frame.writeUInt32LE(0, 20);
    const record = Buffer.concat([frame, payload]);
    let written = 0;
    try {
      while (written < record.byteLength) written += fs.writeSync(this.fd, record, written);
    } finally {
      this.bytes += written;
    }
    this.frames += 1;
  }

  close(): void {
    if (this.closed) {
      return;
    }
    this.closed = true;
    fs.fsyncSync(this.fd);
    fs.closeSync(this.fd);
  }
}

export interface JournalFrame {
  payload: Buffer;
  wallUs: number;
}

export interface Journal {
  header: JournalHeader;
  frames: JournalFrame[];
  truncatedBytes: number; // discarded torn/corrupt tail, if any
  // Frames that did not arrive in the order they were measured, and are put back in it here
  // (src/sensor-order.ts), and frames that had arrived twice.
  reordered: number;
  repeated: number;
}

// Header validation + parse shared by the reader and the append-on-reopen
// writer path.
export function parseJournalHeader(file: Buffer, filePath = '<journal>'): JournalHeader {
  if (file.byteLength < HEADER_FIXED_BYTES || file.readUInt32LE(0) !== JOURNAL_MAGIC) {
    throw new Error(`raw journal ${filePath} has no valid header`);
  }
  const version = file.readUInt16LE(4);
  if (version !== JOURNAL_VERSION) {
    throw new Error(`raw journal ${filePath}: unsupported version ${version}`);
  }
  const headerBytes = journalHeaderBytes(file);
  if (headerBytes > file.byteLength) {
    throw new Error(`raw journal ${filePath}: truncated header`);
  }
  return JSON.parse(file.subarray(HEADER_FIXED_BYTES, headerBytes).toString('utf8')) as JournalHeader;
}

function journalHeaderBytes(file: Buffer): number {
  return HEADER_FIXED_BYTES + ((file.readUInt16LE(6) << 16) >>> 0) + file.readUInt32LE(8);
}

// The frame record at `offset`, or why there is none: 'partial' when the file ends before
// the record does, 'corrupt' when these bytes are not a whole record.
function frameAt(file: Buffer, offset: number): { frame: JournalFrame; end: number } | 'partial' | 'corrupt' {
  if (offset + FRAME_FIXED_BYTES > file.byteLength) return 'partial';
  if (file.readUInt32LE(offset) !== FRAME_MAGIC) return 'corrupt';
  const start = offset + FRAME_FIXED_BYTES;
  const end = start + file.readUInt32LE(offset + 4);
  if (end > file.byteLength) return 'partial';
  const payload = Buffer.from(file.subarray(start, end));
  if (zlib.crc32(payload) !== file.readUInt32LE(offset + 16)) return 'corrupt';
  return { frame: { payload, wallUs: Number(file.readBigUInt64LE(offset + 8)) }, end };
}

export function readRawJournal(filePath: string): Journal {
  const file = fs.readFileSync(filePath);
  const header = parseJournalHeader(file, filePath);
  const { frames, truncatedBytes } = framesOf(file);
  const { frames: ordered, moved, repeated } = inSensorOrder(frames, header.tagged);
  if (moved + repeated > 0) {
    console.error(`${filePath}: put ${moved} frames back in order, left out ${repeated} repeated ones`);
  }
  return { header, frames: ordered, truncatedBytes, reordered: moved, repeated };
}

// Every whole frame, as it arrived.
function framesOf(file: Buffer): { frames: JournalFrame[]; truncatedBytes: number } {
  const frames: JournalFrame[] = [];
  let offset = journalHeaderBytes(file);
  let truncated = 0;
  while (offset < file.byteLength) {
    const next = frameAt(file, offset);
    if (next === 'partial') {
      truncated += file.byteLength - offset; // torn tail
      break;
    }
    if (next === 'corrupt') {
      if (file.readUInt32LE(offset) === FRAME_MAGIC) {
        // A whole record that fails its checksum; skip it.
        const length = FRAME_FIXED_BYTES + file.readUInt32LE(offset + 4);
        truncated += length;
        offset += length;
      } else {
        // Out of sync: keep scanning forward for the next frame magic so a
        // single torn record does not discard the rest of the journal.
        truncated += 1;
        offset += 1;
      }
      continue;
    }
    frames.push(next.frame);
    offset = next.end;
  }
  return { frames, truncatedBytes: truncated };
}

// No frame on the wire comes near this; a length beyond it is a damaged record.
const MAX_FRAME_BYTES = 1 << 20;

// Follows a journal while its server is still writing it (src/live-join.ts). Each read()
// returns the frames added since the last one; a record that is not completely there yet
// waits for the next read. It only ever reads the file, so nothing here can harm a
// recording.
export class JournalTail {
  readonly header: JournalHeader;
  discardedBytes = 0;
  unreadBytes = 0; // what the last read() left behind, whole frames or not
  private readonly fd: number;
  private offset: number;
  private inSync: boolean;

  // Throws while the header is not there yet (a server that is just creating the file).
  // `fromEnd` starts at what is written from now on instead of at the first frame, `from` at
  // a record's first byte.
  constructor(filePath: string, options: { fromEnd?: boolean; from?: number } = {}) {
    this.fd = fs.openSync(filePath, 'r');
    try {
      const size = fs.fstatSync(this.fd).size;
      const head = this.readAt(0, Math.min(size, 1 << 20));
      this.header = parseJournalHeader(head, filePath);
      this.offset = options.from ?? (options.fromEnd ? Math.max(size, journalHeaderBytes(head)) : journalHeaderBytes(head));
      // The end of the file may be in the middle of a record.
      this.inSync = !options.fromEnd;
    } catch (error) {
      fs.closeSync(this.fd);
      throw error;
    }
  }

  // The next whole frames, from at most maxBytes of the file (one frame at least).
  read(maxBytes: number): JournalFrame[] {
    const available = fs.fstatSync(this.fd).size - this.offset;
    this.unreadBytes = available;
    if (available < FRAME_FIXED_BYTES) return [];
    const block = this.readAt(this.offset, Math.min(available, Math.max(maxBytes, FRAME_FIXED_BYTES + MAX_FRAME_BYTES)));
    const frames: JournalFrame[] = [];
    let at = 0;
    while (at + FRAME_FIXED_BYTES <= block.byteLength && at < maxBytes) {
      let next = frameAt(block, at);
      if (next === 'partial' && block.readUInt32LE(at + 4) > MAX_FRAME_BYTES) next = 'corrupt';
      if (next === 'partial') break;
      if (next === 'corrupt') {
        // One byte at a time, also past a bad checksum: after a crash the server writes on
        // behind the torn record, so good records can start inside what this one claims.
        if (this.inSync) this.discardedBytes += 1;
        at += 1;
        continue;
      }
      this.inSync = true;
      frames.push(next.frame);
      at = next.end;
    }
    this.offset += at;
    this.unreadBytes -= at;
    return frames;
  }

  close(): void {
    fs.closeSync(this.fd);
  }

  private readAt(position: number, length: number): Buffer {
    const block = Buffer.allocUnsafe(length);
    return block.subarray(0, fs.readSync(this.fd, block, 0, length, position));
  }
}
