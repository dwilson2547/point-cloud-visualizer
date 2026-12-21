// Edge-side spool buffer for the raw forwarder (docs/nuc-capture-relay.md).
// When the server connection is down, wire frames — the exact bytes that would
// have gone over the WebSocket, tagged envelope or bare packet — are appended
// to segment files on the capture host's buffer SSD. On reconnect the
// forwarder resumes the session and replays the segments FIFO, so a wifi
// outage becomes an arrival-time gap instead of lost sensor data.
//
// Design: a directory of fixed-capacity segment files
// (<base>-<NNNNNN>.spoolseg, SEGMENT_MAX_BYTES each). Prefix-drops (the
// ack-gated replay commit) are whole-file deletes — no in-file offset state to
// persist, so a forwarder crash mid-replay re-sends at most the one segment in
// flight, never a duplicate beyond it. Each process appends only to segments
// it created, so a torn tail from a crash mid-append can only ever end a
// segment, never corrupt the middle of the stream.
//
// Overflow policy (the user's rule): once the segments reach --spool-max-gb
// total, NEW frames are dropped and counted; the buffered prefix stays
// contiguous. Durability: segments are fsynced on roll and every second, so a
// power cut loses at most ~1 s of the active segment's tail.
//
// Segment layout: repeated [u32 payload length][payload] records, FIFO order.

import fs from 'node:fs';
import path from 'node:path';
import type { WebSocket } from 'ws';

const LENGTH_BYTES = 4;
const SEGMENT_MAX_BYTES = 16 * 1024 * 1024;
const FLUSH_BYTES = 8 * 1024 * 1024;
// Pacing granularity for the replay: ~3 spins of VLP-16 packets. Bursts stay
// well under the server's 20-spin queue so a drain-paced replay never drops.
const PACE_BYTES = 256 * 1024;
const READ_BYTES = 256 * 1024;

export class FrameSpool {
  private segmentSeq = 0;
  private segmentFd: number | null = null;
  private segmentBytes = 0;
  private bytes = 0;
  private lastFsync = 0;
  private replayedFile: string | null = null;
  appended = 0;
  replayed = 0;
  dropped = 0;

  constructor(
    private readonly dir: string,
    private readonly baseName: string,
    private readonly maxBytes: number,
  ) {
    // Account for segments a previous run left behind: the cap and the size
    // reported to the operator cover the whole spool, not just this process's
    // appends.
    for (const name of this.listSegments()) {
      this.bytes += fs.statSync(path.join(this.dir, name)).size;
    }
  }

  get size(): number {
    return this.bytes;
  }

  private segmentPath(seq: number): string {
    return path.join(this.dir, `${this.baseName}-${String(seq).padStart(6, '0')}.spoolseg`);
  }

  private listSegments(): string[] {
    try {
      return fs
        .readdirSync(this.dir)
        .filter((name) => name.startsWith(`${this.baseName}-`) && name.endsWith('.spoolseg'))
        .sort();
    } catch {
      return [];
    }
  }

  // Append to the newest segment, rolling when full. Only segments created by
  // this process are appended to — a previous run's torn tail ends its own
  // segment; new data starts clean.
  append(payload: Buffer): boolean {
    if (this.bytes + LENGTH_BYTES + payload.byteLength > this.maxBytes) {
      this.dropped += 1;
      return false;
    }
    if (this.segmentFd === null) {
      fs.mkdirSync(this.dir, { recursive: true });
      const existing = this.listSegments();
      this.segmentSeq = existing.length
        ? Number(existing[existing.length - 1].slice(this.baseName.length + 1, this.baseName.length + 7)) + 1
        : 0;
      this.rollSegment();
    } else if (this.segmentBytes + LENGTH_BYTES + payload.byteLength > SEGMENT_MAX_BYTES) {
      this.rollSegment();
    }
    const prefix = Buffer.allocUnsafe(LENGTH_BYTES);
    prefix.writeUInt32LE(payload.byteLength, 0);
    fs.writeSync(this.segmentFd!, Buffer.concat([prefix, payload]));
    this.segmentBytes += LENGTH_BYTES + payload.byteLength;
    this.bytes += LENGTH_BYTES + payload.byteLength;
    this.appended += 1;
    const now = Date.now();
    if (now - this.lastFsync > 1000) {
      fs.fsyncSync(this.segmentFd!);
      this.lastFsync = now;
    }
    return true;
  }

  private rollSegment(): void {
    if (this.segmentFd !== null) {
      fs.fsyncSync(this.segmentFd);
      fs.closeSync(this.segmentFd);
    }
    this.segmentFd = fs.openSync(this.segmentPath(this.segmentSeq), 'a');
    this.segmentBytes = 0;
    this.segmentSeq += 1;
  }

  // Sends the OLDEST segment's records over the WebSocket (flush-gated) and
  // remembers it for commitReplayed(). Resolves null when the spool is empty.
  // A torn tail (crash mid-append in a previous run) ends the segment early
  // and is reported; the file is deleted with the commit either way.
  //
  // `pace`, when given, is awaited after each FLUSH_BYTES gate: the forwarder
  // passes a wait-for-next-ack so a replay throttles itself to the server's
  // odometry rate instead of blasting frames and having spins dropped from
  // processing ("odometry worker is N spins behind").
  async replayOldest(
    ws: WebSocket,
    pace?: () => Promise<void>,
  ): Promise<{ sentRecords: number; tornBytes: number } | null> {
    const segments = this.listSegments();
    if (segments.length === 0) {
      return null;
    }
    const file = path.join(this.dir, segments[0]);
    const fd = fs.openSync(file, 'r');
    this.replayedFile = file;
    let carry = Buffer.alloc(0);
    let sentRecords = 0;
    let tornBytes = 0;
    let sinceFlush = 0;
    let sincePace = 0;
    let flush: Promise<void> | null = null;
    const readBuf = Buffer.allocUnsafe(READ_BYTES);
    try {
      for (;;) {
        const bytesRead = fs.readSync(fd, readBuf, 0, READ_BYTES, null);
        if (bytesRead === 0) {
          if (carry.byteLength > 0) {
            tornBytes = carry.byteLength;
          }
          break;
        }
        carry =
          carry.byteLength === 0
            ? Buffer.from(readBuf.subarray(0, bytesRead))
            : Buffer.concat([carry, readBuf.subarray(0, bytesRead)]);
        let offset = 0;
        while (offset + LENGTH_BYTES <= carry.byteLength) {
          const length = carry.readUInt32LE(offset);
          if (length > SEGMENT_MAX_BYTES) {
            // Garbage header — with writeSync-atomic appends this can only be
            // a crash-torn tail; stop here rather than resync mid-stream.
            tornBytes = carry.byteLength - offset;
            carry = Buffer.alloc(0);
            break;
          }
          if (offset + LENGTH_BYTES + length > carry.byteLength) {
            break; // record split across reads — keep reading
          }
          const payload = carry.subarray(offset + LENGTH_BYTES, offset + LENGTH_BYTES + length);
          flush = new Promise<void>((resolve, reject) => {
            ws.send(payload, { binary: true }, (error) => (error ? reject(error) : resolve()));
          });
          // When the link breaks every send fails, but only the last one is waited for. The
          // others would end the process as unhandled rejections.
          flush.catch(() => {});
          offset += LENGTH_BYTES + length;
          sentRecords += 1;
          this.replayed += 1;
          sinceFlush += LENGTH_BYTES + length;
          sincePace += LENGTH_BYTES + length;
          if (sincePace >= PACE_BYTES && pace) {
            // Drain-gate: the caller's pace resolves once the server's ack
            // stream goes quiet, i.e. its worker has processed the burst —
            // the replay self-throttles to the worker's rate.
            await flush;
            sinceFlush = 0;
            await pace();
            sincePace = 0;
          } else if (sinceFlush >= FLUSH_BYTES) {
            await flush;
            sinceFlush = 0;
          }
        }
        if (carry.byteLength === 0) {
          break;
        }
        carry = Buffer.from(carry.subarray(offset));
        if (bytesRead < READ_BYTES && carry.byteLength > 0) {
          // EOF with an unterminated record: torn tail.
          tornBytes = carry.byteLength;
          break;
        }
      }
      if (flush) {
        await flush;
      }
    } finally {
      fs.closeSync(fd);
    }
    return { sentRecords, tornBytes };
  }

  // Delete the segment last returned by replayOldest(). Only call after the
  // server has acked its receipt.
  commitReplayed(): void {
    if (this.replayedFile === null) {
      return;
    }
    try {
      const size = fs.statSync(this.replayedFile).size;
      fs.rmSync(this.replayedFile, { force: true });
      this.bytes = Math.max(0, this.bytes - size);
    } finally {
      this.replayedFile = null;
    }
  }

  // Remove every spool file (clean shutdown — undelivered frames are
  // intentionally discarded with the session).
  destroy(): void {
    if (this.segmentFd !== null) {
      fs.fsyncSync(this.segmentFd);
      fs.closeSync(this.segmentFd);
      this.segmentFd = null;
    }
    for (const name of this.listSegments()) {
      fs.rmSync(path.join(this.dir, name), { force: true });
    }
    this.bytes = 0;
  }
}
