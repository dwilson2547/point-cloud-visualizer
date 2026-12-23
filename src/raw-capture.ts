import type { LaserCalibration } from './vlp32-calibration.js';
import { SpinAssembler, type Spin } from './spin-assembler.js';
import { OdomWorker, type OdomPoseResult } from './odom-worker.js';
import { ImuLogWriter, decodeImuRecord } from './imu-log.js';
import { JournalTail, type RawJournalWriter } from './raw-journal.js';
import type { Pose, PointBatchHeaderMessage, PoseUpdateMessage } from './protocol.js';
import {
  POINT_FORMAT,
  POINT_STRIDE_BYTES,
  RAW_FRAME_KIND_IMU,
  RAW_FRAME_KIND_PACKET,
  IMU_RECORD_BYTES,
} from './protocol.js';

// One raw-capture ingest connection: raw packets in, pose-tagged batches out through
// the same durable path as publisher-supplied batches. The connection owner (server.ts)
// supplies the session operations; this module owns spin assembly, the odometry worker
// and the wire payload construction, so the protocol surface stays in one place.
//
// When the connection declared an IMU stream, binary frames arrive as tagged
// envelopes ([u8 kind][payload]) and IMU records are appended to the session's .imu
// sidecar; otherwise frames are bare VLP-16 packets exactly as before.

// 1.5 m: measured optimum for handheld walks (docs/vlp16-moving-odometry.md
// range-gate sweep on batterywalk3) — the operator's body sits ~1.0–1.5 m behind
// the rig, and those self-returns, rigid with the sensor, bias ICP consistently
// and smear into the fused scene. Cuts past ~1.75 m start removing the wall
// geometry registration needs as constraints, so 1.5 keeps both sides.
const DEFAULT_MIN_RANGE = 0.5;
const DEFAULT_MAX_RANGE = 100.0;
const DEFAULT_MINIMUM_POINTS = 1_000;
// Spins in memory, waiting for the odometry. When there are more, new frames stay in the
// recording and are read back from it once there is room: the map comes later, nothing is
// left out. (Until 2026-12-23 the spins beyond this were thrown away.)
const MAX_QUEUED_SPINS = process.env.MAX_QUEUED_SPINS ? Number(process.env.MAX_QUEUED_SPINS) : 100;
const BACKLOG_READ_BYTES = 256 * 1024; // about three spins
const IMU_HEALTH_INTERVAL_MS = 10_000;
// Well below the 150 ms without an ack after which the forwarder takes its data as arrived.
const RECORDING_TELL_MS = 50;
const SEQ_MODULUS = 0x1_0000;
const SEQ_GAP_CEILING = 0x8000; // a "gap" larger than this is a wrap artifact, not a drop
// Gyro records covering a spin's tail arrive AFTER the packets that completed the
// spin (same link, a few ms of arrival skew — worse over WiFi). Hold each spin
// this long before registration so the worker's gyro buffer covers its window;
// the cap bounds the hold when the IMU stream is dead (the spin then falls back
// to raw registration, reported in the health line).
const DESKEW_IMU_ARRIVAL_MARGIN_MS = 60;
const DESKEW_IMU_ARRIVAL_CAP_MS = 150;

// Spins handed to the odometry worker and not yet published. Two lets the worker register the
// next spin while this thread fuses the last one; one after the other, the two do not fit in a
// spin's 100 ms on a Wyse 5070 (docs/wyse-5070-server-node.md).
const MAX_IN_FLIGHT_SPINS = 2;

const sleep = (ms: number): Promise<void> => new Promise((resolve) => setTimeout(resolve, ms));

export interface RawCaptureHooks {
  // sessionStore.applyPoseUpdate (+ the storage sync the WS path performs)
  applyPose(message: PoseUpdateMessage): void;
  // The accepted-batch path shared with publisher batches (log + fuse + fan-out +
  // point_batch_ack on this connection).
  acceptBatch(header: PointBatchHeaderMessage, payload: Buffer): void;
  // Called while a capture that is only recorded receives data, every RECORDING_TELL_MS at
  // most: it has no batches to ack or to show that it is alive.
  recording(): void;
  // The map cannot go on (the worker died, a batch could not be stored). Called once. The
  // recording does go on: the capture then behaves like one that is only recorded.
  fail(message: string): void;
}

export class RawCapture {
  private readonly assembler: SpinAssembler;
  private readonly worker: OdomWorker | null;
  private readonly sessionId: string;
  private readonly publisherId: string;
  private readonly hooks: RawCaptureHooks;
  private sequence: number;
  private submitTail: Promise<unknown> = Promise.resolve(); // spins go to the worker in order
  private tail: Promise<void> = Promise.resolve(); // and are published in the same order
  private queued = 0;
  private backlog: Promise<void> | null = null; // reading frames back from the recording
  private failed = false;
  private closed = false;
  private inFlight = 0;
  private slotFree: (() => void) | null = null;
  private readonly imuLog: ImuLogWriter | null;
  private imuLastSeq: number | null = null;
  private imuLastHealthMs = 0;
  private recordingToldMs = 0;
  private imuLastWallMs = 0; // wall time of the last IMU payload (drives the deskew hold)
  malformedPackets = 0;
  malformedFrames = 0;
  spins = 0;
  imuRecords = 0;
  imuGaps = 0;
  imuDeskewed = 0;
  imuGravityAligned = 0;
  gatedSpins = 0;

  constructor(options: {
    sessionId: string;
    publisherId: string;
    lastSequence: number;
    calibration: LaserCalibration[];
    minimumPoints: number;
    // null: only record (journal and IMU log); no spins, no odometry, no map.
    worker: OdomWorker | null;
    hooks: RawCaptureHooks;
    // When set, binary frames are tagged envelopes and IMU records go to this
    // sidecar (the server passes chunkStore.sessionImuLogPath(sessionId)).
    imuLogPath?: string;
    // When set, the connection's raw capture journal (src/raw-journal.ts): every
    // received frame is recorded losslessly for offline replay (the server passes
    // chunkStore.sessionRawJournalPath(sessionId) with a header built from the
    // create_session raw_capture block).
    journal?: RawJournalWriter;
  }) {
    this.sessionId = options.sessionId;
    this.publisherId = options.publisherId;
    this.sequence = options.lastSequence;
    this.hooks = options.hooks;
    this.assembler = new SpinAssembler(options.calibration, options.minimumPoints);
    this.worker = options.worker;
    this.imuLog = options.imuLogPath ? new ImuLogWriter(options.imuLogPath) : null;
    this.journal = options.journal ?? null;
    this.worker?.ready().catch((error: Error) => this.fail(error.message));
  }

  private readonly journal: RawJournalWriter | null;

  // Frames of this capture that are safely in the recording.
  get receivedFrames(): number {
    return this.journal?.frames ?? 0;
  }

  // Frames that are in the recording and not in the map yet.
  get behind(): boolean {
    return !this.failed && (this.backlog !== null || this.queued > 0);
  }

  // Entry point for every binary frame on the connection (server.ts). Tagged when
  // an IMU stream was declared, bare packets otherwise. Everything is journaled
  // as received before routing. Throws when it could not be; the frame was not taken then.
  addFrame(frame: Buffer): void {
    const nowMs = Date.now();
    const from = this.journal?.bytes ?? 0;
    this.journal?.writeFrame(frame, nowMs * 1000);
    if ((!this.worker || this.failed) && nowMs - this.recordingToldMs >= RECORDING_TELL_MS) {
      this.recordingToldMs = nowMs;
      this.hooks.recording();
    }
    if (this.backlog) return; // it comes to this frame by itself
    if (this.journal && !this.failed && this.queued >= MAX_QUEUED_SPINS) {
      this.backlog = this.readBack(this.journal, from);
      return;
    }
    this.processFrame(frame);
  }

  private processFrame(frame: Buffer): void {
    if (!this.imuLog) {
      this.addPacket(frame);
      return;
    }
    if (frame.byteLength === 0) {
      this.malformedFrames += 1;
      return;
    }
    const kind = frame[0];
    const payload = frame.subarray(1);
    if (kind === RAW_FRAME_KIND_PACKET) {
      this.addPacket(payload);
      return;
    }
    if (kind === RAW_FRAME_KIND_IMU) {
      this.addImuRecords(payload);
      return;
    }
    this.malformedFrames += 1;
  }

  // Goes on from byte `from` of the recording until it has caught up with what comes in.
  private async readBack(journal: RawJournalWriter, from: number): Promise<void> {
    const startedMs = Date.now();
    let toldMs = startedMs;
    console.log(`raw capture ${this.sessionId}: the map is behind; reading on from the recording`);
    let tail: JournalTail | null = null;
    try {
      await Promise.resolve(); // so that `backlog` is set before anything here can clear it
      tail = new JournalTail(journal.filePath, { from });
      while (!this.closed) {
        if (!this.failed && this.queued >= MAX_QUEUED_SPINS) {
          await new Promise<void>((resolve) => (this.roomInQueue = resolve));
          continue;
        }
        const frames = tail.read(BACKLOG_READ_BYTES);
        for (const { payload } of frames) this.processFrame(payload);
        // No await since the read, so nothing has come in: live frames can go on from here.
        if (tail.unreadBytes === 0) break;
        const nowMs = Date.now();
        if (nowMs - toldMs >= IMU_HEALTH_INTERVAL_MS) {
          toldMs = nowMs;
          const mb = (tail.unreadBytes / 1e6).toFixed(1);
          console.log(`raw capture ${this.sessionId}: the map is behind, ${mb} MB of the recording still to do`);
        }
        await new Promise<void>((resolve) => setImmediate(resolve)); // let new frames in
      }
      const seconds = ((Date.now() - startedMs) / 1000).toFixed(0);
      console.log(`raw capture ${this.sessionId}: the map has caught up after ${seconds} s, nothing left out`);
    } catch (error) {
      this.fail(`reading back from the recording: ${error instanceof Error ? error.message : String(error)}`);
    } finally {
      this.backlog = null;
      tail?.close();
    }
  }

  private roomInQueue: (() => void) | null = null;

  private fail(message: string): void {
    if (this.failed || this.closed) return;
    this.failed = true;
    this.hooks.fail(message);
  }

  addPacket(packet: Buffer): void {
    const { worker } = this;
    if (!worker || this.failed) return;
    let spins: Spin[];
    try {
      spins = this.assembler.addPacket(packet);
    } catch {
      this.malformedPackets += 1;
      return;
    }
    for (const spin of spins) {
      const arrivalWallMs = Date.now();
      this.queued += 1;
      const submitted = this.submitTail.then(() => this.submitSpin(worker, spin, arrivalWallMs));
      this.submitTail = submitted;
      this.tail = this.tail
        .then(async () => {
          const { result } = await submitted;
          const pose = await this.whileWorkerIsFed(worker, result);
          if (!this.failed && !this.closed) this.publishSpin(pose);
        })
        .catch((error: unknown) => {
          this.fail(error instanceof Error ? error.message : String(error));
        })
        .finally(() => {
          this.queued -= 1;
          this.inFlight -= 1;
          this.slotFree?.();
          if (this.queued <= MAX_QUEUED_SPINS / 2 || this.failed) this.roomInQueue?.();
        });
    }
  }

  // IMU records: validate the length is whole records, track sequence gaps (the
  // device counter is u16 and wrap-aware), append losslessly, log health periodically.
  private addImuRecords(payload: Buffer): void {
    if (payload.byteLength % IMU_RECORD_BYTES !== 0) {
      this.malformedFrames += 1;
      return;
    }
    for (let offset = 0; offset < payload.byteLength; offset += IMU_RECORD_BYTES) {
      const record = decodeImuRecord(payload, offset);
      if (this.imuLastSeq !== null) {
        const expected = (this.imuLastSeq + 1) % SEQ_MODULUS;
        if (record.seq !== expected) {
          const gap = (record.seq - expected + SEQ_MODULUS) % SEQ_MODULUS;
          if (gap < SEQ_GAP_CEILING) {
            this.imuGaps += gap;
          }
        }
      }
      this.imuLastSeq = record.seq;
      this.imuRecords += 1;
    }
    this.imuLog?.append(payload);
    // Gyro samples for the configured deskew path (no-op when not configured).
    this.worker?.sendImu(payload);
    this.imuLastWallMs = Date.now();
    const now = Date.now();
    if (this.imuLastHealthMs === 0) {
      // Baseline for the rate estimate; the first health line comes 10 s in.
      this.imuLastHealthMs = now;
      return;
    }
    if (now - this.imuLastHealthMs >= IMU_HEALTH_INTERVAL_MS) {
      const elapsedS = (now - this.imuLastHealthMs) / 1000;
      const rate = Math.round((this.imuRecords / elapsedS) * 10) / 10;
      const deskew = this.worker?.imuDeskewConfigured
        ? `, imu deskew ${this.imuDeskewed}/${this.spins} spins`
        : '';
      const gravity = this.worker?.imuGravityConfigured
        ? `, gravity ${this.imuGravityAligned}/${this.spins} spins`
        : '';
      const gated = this.worker?.imuDeskewConfigured ? `, gated ${this.gatedSpins}` : '';
      console.log(
        `raw capture ${this.sessionId}: imu ${this.imuRecords} records (${rate}/s), ${this.imuGaps} gaps, ${this.malformedFrames} malformed frames${deskew}${gravity}${gated}`,
      );
      this.imuLastHealthMs = now;
    }
  }

  close(): void {
    this.closed = true;
    this.roomInQueue?.();
    this.worker?.close();
    this.imuLog?.close();
    this.journal?.close();
  }

  // Resolves when every frame received so far is in the map. The close path
  // awaits this before marking the session closed: the publisher cannot know the
  // final sequence while spins are still inside the worker round-trip.
  async drain(): Promise<void> {
    while (this.backlog) await this.backlog;
    await this.tail;
  }

  // Hands one spin to the worker once a place is free. The result is wrapped, so that the
  // next spin waits for the hand-over and not for the pose.
  private async submitSpin(
    worker: OdomWorker,
    spin: Spin,
    arrivalWallMs: number,
  ): Promise<{ result: Promise<OdomPoseResult> }> {
    // With gyro deskew configured, give the IMU stream time to cover the spin's
    // tail (see DESKEW_IMU_ARRIVAL_MARGIN_MS) before the worker integrates.
    if (worker.imuDeskewConfigured && this.imuLastWallMs > 0) {
      const target = arrivalWallMs + DESKEW_IMU_ARRIVAL_MARGIN_MS;
      const cap = arrivalWallMs + DESKEW_IMU_ARRIVAL_CAP_MS;
      while (this.imuLastWallMs < target && Date.now() < cap) {
        await sleep(10);
      }
    }
    while (this.inFlight >= MAX_IN_FLIGHT_SPINS) {
      await new Promise<void>((resolve) => {
        this.slotFree = resolve;
      });
    }
    this.inFlight += 1;
    const result = worker.registerSpin(spin.points, spin.timestamps, {
      t0Us: spin.timestampUs,
      durationUs: spin.durationUs,
    });
    // Its failure is reported when this spin's turn to publish comes.
    result.catch(() => undefined);
    return { result };
  }

  // The pose for a spin, once the worker also has the whole of the next spin (if one is
  // waiting): publishing blocks this thread, and with it the rest of that write.
  private async whileWorkerIsFed(worker: OdomWorker, result: Promise<OdomPoseResult>): Promise<OdomPoseResult> {
    const pose = await result;
    await worker.spinWritten();
    return pose;
  }

  private publishSpin(result: OdomPoseResult): void {
    if (result.imuDeskew) {
      this.imuDeskewed += 1;
    }
    if (result.imuGravity) {
      this.imuGravityAligned += 1;
    }
    if (result.gated) {
      this.gatedSpins += 1;
    }
    const { payload, bounds } = encodeDeskewed(result.deskewed);
    const count = payload.byteLength / POINT_STRIDE_BYTES;
    if (count === 0) {
      return;
    }
    const timestamp = new Date().toISOString();
    const poseSequence = ++this.sequence;
    const batchSequence = ++this.sequence;
    this.hooks.applyPose({
      type: 'pose_update',
      session_id: this.sessionId,
      publisher_id: this.publisherId,
      sequence: poseSequence,
      timestamp,
      pose: {
        translation_m: result.translationM,
        rotation_xyzw: result.rotationXyzw,
      },
    });
    this.hooks.acceptBatch(
      {
        type: 'point_batch_header',
        session_id: this.sessionId,
        publisher_id: this.publisherId,
        sequence: batchSequence,
        timestamp,
        pose_sequence: poseSequence,
        point_count: count,
        point_format: POINT_FORMAT,
        encoding: 'binary_le',
        compression: 'none',
        stride_bytes: POINT_STRIDE_BYTES,
        bounds_local: bounds,
        imu_deskew: result.imuDeskew,
        imu_gravity: result.imuGravity,
        gated: result.gated,
        ...(result.gyroBias ? { gyro_bias: result.gyroBias } : {}),
      },
      payload,
    );
    this.spins += 1;
  }
}

// Same wire colouring as the standalone KISS-ICP publisher's v1 path: shade by range,
// so the deskewed point order (which KISS-ICP's range filter changes) never matters.
// Non-finite rows are dropped (count comes from the payload, mirroring the publisher).
// Exported for the merged-dual replay publisher (scripts/replay-merged-dual.ts),
// which feeds worker-odometered clouds through the same durable batch path.
export function encodeDeskewed(points: Float32Array): {
  payload: Buffer;
  bounds: { min: [number, number, number]; max: [number, number, number] };
} {
  const total = points.length / 3;
  const keep: number[] = [];
  for (let i = 0; i < total; i += 1) {
    if (
      Number.isFinite(points[i * 3]) &&
      Number.isFinite(points[i * 3 + 1]) &&
      Number.isFinite(points[i * 3 + 2])
    ) {
      keep.push(i);
    }
  }
  const count = keep.length;
  const payload = Buffer.allocUnsafe(count * POINT_STRIDE_BYTES);
  let maxRange = 0;
  for (const i of keep) {
    maxRange = Math.max(
      maxRange,
      Math.hypot(points[i * 3], points[i * 3 + 1], points[i * 3 + 2]),
    );
  }
  const scale = maxRange > 0 ? 255 / maxRange : 0;
  const min: [number, number, number] = [Infinity, Infinity, Infinity];
  const max: [number, number, number] = [-Infinity, -Infinity, -Infinity];
  for (let j = 0; j < count; j += 1) {
    const i = keep[j];
    const x = points[i * 3];
    const y = points[i * 3 + 1];
    const z = points[i * 3 + 2];
    const shade = Math.min(220, Math.max(48, 255 - Math.hypot(x, y, z) * scale));
    const offset = j * POINT_STRIDE_BYTES;
    payload.writeFloatLE(x, offset);
    payload.writeFloatLE(y, offset + 4);
    payload.writeFloatLE(z, offset + 8);
    const g = Math.min(255, Math.round(shade) + 20);
    payload[offset + 12] = Math.round(shade);
    payload[offset + 13] = g;
    payload[offset + 14] = 255 - Math.round(shade / 2);
    payload.writeUInt16LE(g * 257, offset + 15);
    payload[offset + 17] = 0;
    min[0] = Math.min(min[0], x);
    min[1] = Math.min(min[1], y);
    min[2] = Math.min(min[2], z);
    max[0] = Math.max(max[0], x);
    max[1] = Math.max(max[1], y);
    max[2] = Math.max(max[2], z);
  }
  return { payload, bounds: { min, max } };
}

export const RAW_CAPTURE_DEFAULTS = {
  minRange: DEFAULT_MIN_RANGE,
  maxRange: DEFAULT_MAX_RANGE,
  minimumPoints: DEFAULT_MINIMUM_POINTS,
};
