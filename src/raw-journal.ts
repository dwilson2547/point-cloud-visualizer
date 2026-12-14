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

  constructor(filePath: string, header: JournalHeader) {
    fs.mkdirSync(path.dirname(filePath), { recursive: true });
    this.fd = fs.openSync(filePath, 'a');
    const size = fs.fstatSync(this.fd).size;
    if (size > 0) {
      // Reopen after a reconnect (raw-capture resume): validate the existing
      // header and keep appending — one journal per capture, even across
      // forwarder reconnects. A mismatched raw_capture config means the
      // forwarder was restarted with different flags mid-session; the replay
      // would use the original header, so refuse rather than silently mix.
      const existing = parseJournalHeader(fs.readFileSync(filePath));
      const existingCapture = JSON.stringify(existing.create_raw_capture);
      const newCapture = JSON.stringify(header.create_raw_capture);
      if (existingCapture !== newCapture) {
        fs.closeSync(this.fd);
        throw new Error(
          `raw journal ${filePath}: reopen with a different raw_capture config (had ${existingCapture}, got ${newCapture})`,
        );
      }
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
  }

  // `payload` is the wire frame as received (envelope or bare packet).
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
    fs.writeSync(this.fd, Buffer.concat([frame, payload]));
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
  const jsonLength = ((file.readUInt16LE(6) << 16) >>> 0) + file.readUInt32LE(8);
  if (HEADER_FIXED_BYTES + jsonLength > file.byteLength) {
    throw new Error(`raw journal ${filePath}: truncated header`);
  }
  return JSON.parse(
    file.subarray(HEADER_FIXED_BYTES, HEADER_FIXED_BYTES + jsonLength).toString('utf8'),
  ) as JournalHeader;
}

export function readRawJournal(filePath: string): Journal {
  const file = fs.readFileSync(filePath);
  const header = parseJournalHeader(file, filePath);
  const jsonLength = ((file.readUInt16LE(6) << 16) >>> 0) + file.readUInt32LE(8);
  const frames: JournalFrame[] = [];
  let offset = HEADER_FIXED_BYTES + jsonLength;
  let truncated = 0;
  while (offset + FRAME_FIXED_BYTES <= file.byteLength) {
    if (file.readUInt32LE(offset) !== FRAME_MAGIC) {
      // Out of sync: keep scanning forward for the next frame magic so a
      // single torn record does not discard the rest of the journal.
      truncated += 1;
      offset += 1;
      continue;
    }
    const length = file.readUInt32LE(offset + 4);
    const wallUs = Number(file.readBigUInt64LE(offset + 8));
    const crc = file.readUInt32LE(offset + 16);
    const start = offset + FRAME_FIXED_BYTES;
    if (start + length > file.byteLength) {
      truncated += file.byteLength - offset;
      break; // torn tail
    }
    const payload = Buffer.from(file.subarray(start, start + length));
    if (zlib.crc32(payload) !== crc) {
      truncated += FRAME_FIXED_BYTES + length;
      offset = start + length;
      continue; // corrupt frame; skip it
    }
    frames.push({ payload, wallUs });
    offset = start + length;
  }
  if (offset < file.byteLength) {
    truncated += file.byteLength - offset;
  }
  return { header, frames, truncatedBytes: truncated };
}
