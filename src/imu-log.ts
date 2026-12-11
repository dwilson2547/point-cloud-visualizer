// Per-session IMU sidecar (.imu): a 16-byte header then fixed 20-byte records, one
// per sample, exactly as they arrived — log-lossless like the batch log, so fusion
// (docs/vlp16-moving-odometry.md) can be rebuilt or replayed from the log later.
// The raw capture inlet appends; nothing consumes it yet in v1.
//
// Header (16 bytes, little-endian):
//   u32 magic 'IMU1'
//   u16 version (1)
//   u16 recordBytes (20)
//   u32 zero
//   u32 zero
//
// Record (20 bytes, little-endian) — matches firmware/bno085-streamer's USB CDC
// stream and the raw-capture wire envelope (docs/protocol-v1.md § raw capture):
//   u8  kind   1 = accelerometer (m/s²), 2 = gyroscope (rad/s), 3 = device status
//   u8  flags  0 in v1 (bit 0 reserved for PPS/clock-health)
//   u16 seq    device record counter; wraps at 65536
//   u32 ts_us  device monotonic clock, µs since boot; wraps ~71.6 min (consumers
//              must be wrap-aware)
//   f32 x, y, z

import fs from 'node:fs';
import path from 'node:path';

export const IMU_LOG_MAGIC = 0x31554d49; // 'IMU1'
export const IMU_LOG_VERSION = 1;
export const IMU_LOG_HEADER_BYTES = 16;
export const IMU_KIND_ACCEL = 1;
export const IMU_KIND_GYRO = 2;
export const IMU_KIND_STATUS = 3;

export interface ImuRecord {
  kind: number;
  flags: number;
  seq: number;
  tsUs: number;
  x: number;
  y: number;
  z: number;
}

export function encodeImuRecord(record: ImuRecord, into: Buffer, offset = 0): void {
  into[offset] = record.kind;
  into[offset + 1] = record.flags;
  into.writeUInt16LE(record.seq & 0xffff, offset + 2);
  into.writeUInt32LE(record.tsUs >>> 0, offset + 4);
  into.writeFloatLE(record.x, offset + 8);
  into.writeFloatLE(record.y, offset + 12);
  into.writeFloatLE(record.z, offset + 16);
}

export function decodeImuRecord(from: Buffer, offset = 0): ImuRecord {
  return {
    kind: from[offset],
    flags: from[offset + 1],
    seq: from.readUInt16LE(offset + 2),
    tsUs: from.readUInt32LE(offset + 4),
    x: from.readFloatLE(offset + 8),
    y: from.readFloatLE(offset + 12),
    z: from.readFloatLE(offset + 16),
  };
}

// Append-only writer. Records are batched into an internal buffer and flushed every
// `FLUSH_RECORDS` records (or on close with an fsync): IMU arrives at up to ~800
// records/s, so a per-record fsync (the batch log's durability model) would be
// wasteful — a crash loses at most the unflushed tail of a stream that is itself
// replayable from the sensor's own ring of truth.
export class ImuLogWriter {
  private static readonly FLUSH_RECORDS = 128;
  private readonly fd: number;
  private readonly buffer: Buffer;
  private fill = 0;
  private closed = false;

  constructor(filePath: string) {
    fs.mkdirSync(path.dirname(filePath), { recursive: true });
    this.fd = fs.openSync(filePath, 'a');
    if (fs.fstatSync(this.fd).size === 0) {
      const header = Buffer.alloc(IMU_LOG_HEADER_BYTES);
      header.writeUInt32LE(IMU_LOG_MAGIC, 0);
      header.writeUInt16LE(IMU_LOG_VERSION, 4);
      header.writeUInt16LE(20, 6);
      header.writeUInt32LE(0, 8);
      header.writeUInt32LE(0, 12);
      fs.writeSync(this.fd, header);
    }
    this.buffer = Buffer.allocUnsafe(ImuLogWriter.FLUSH_RECORDS * 20);
  }

  // `records` must be a whole number of 20-byte records.
  append(records: Buffer): void {
    if (this.closed) {
      throw new Error('imu log writer is closed');
    }
    let offset = 0;
    while (offset < records.byteLength) {
      const bytes = Math.min(this.buffer.byteLength - this.fill, records.byteLength - offset);
      records.copy(this.buffer, this.fill, offset, offset + bytes);
      this.fill += bytes;
      offset += bytes;
      if (this.fill === this.buffer.byteLength) {
        this.flush();
      }
    }
  }

  flush(): void {
    if (this.fill > 0) {
      fs.writeSync(this.fd, this.buffer, 0, this.fill);
      this.fill = 0;
    }
  }

  close(): void {
    if (this.closed) {
      return;
    }
    this.flush();
    fs.fsyncSync(this.fd);
    fs.closeSync(this.fd);
    this.closed = true;
  }
}

export interface ImuLogContents {
  version: number;
  records: ImuRecord[];
}

// Full read, for tests and the future fusion path (a session is minutes of data at
// ~160 KB/min, so a whole-file read is fine).
export function readImuLog(filePath: string): ImuLogContents {
  const file = fs.readFileSync(filePath);
  if (file.byteLength < IMU_LOG_HEADER_BYTES) {
    throw new Error('imu log shorter than its header');
  }
  if (file.readUInt32LE(0) !== IMU_LOG_MAGIC) {
    throw new Error('imu log header magic mismatch');
  }
  const version = file.readUInt16LE(4);
  const recordBytes = file.readUInt16LE(6);
  if (version !== IMU_LOG_VERSION || recordBytes !== 20) {
    throw new Error(`unsupported imu log version ${version} recordBytes ${recordBytes}`);
  }
  const body = file.subarray(IMU_LOG_HEADER_BYTES);
  if (body.byteLength % recordBytes !== 0) {
    throw new Error('imu log has a torn tail');
  }
  const records: ImuRecord[] = [];
  for (let offset = 0; offset < body.byteLength; offset += recordBytes) {
    records.push(decodeImuRecord(body, offset));
  }
  return { version, records };
}
