import type { LaserCalibration } from './vlp32-calibration.js';
import { SpinAssembler, type Spin } from './spin-assembler.js';
import { OdomWorker } from './odom-worker.js';
import type { Pose, PointBatchHeaderMessage, PoseUpdateMessage } from './protocol.js';
import { POINT_FORMAT, POINT_STRIDE_BYTES } from './protocol.js';

// One raw-capture ingest connection: raw packets in, pose-tagged batches out through
// the same durable path as publisher-supplied batches. The connection owner (server.ts)
// supplies the session operations; this module owns spin assembly, the odometry worker
// and the wire payload construction, so the protocol surface stays in one place.

const DEFAULT_MIN_RANGE = 1.0;
const DEFAULT_MAX_RANGE = 100.0;
const DEFAULT_MINIMUM_POINTS = 1_000;
const MAX_QUEUED_SPINS = 20;

export interface RawCaptureHooks {
  // sessionStore.applyPoseUpdate (+ the storage sync the WS path performs)
  applyPose(message: PoseUpdateMessage): void;
  // The accepted-batch path shared with publisher batches (log + fuse + fan-out +
  // point_batch_ack on this connection).
  acceptBatch(header: PointBatchHeaderMessage, payload: Buffer): void;
  // Fatal problem on this connection (worker death, payload construction failure).
  fail(message: string): void;
}

export class RawCapture {
  private readonly assembler: SpinAssembler;
  private readonly worker: OdomWorker;
  private readonly sessionId: string;
  private readonly publisherId: string;
  private readonly hooks: RawCaptureHooks;
  private sequence: number;
  private tail: Promise<void> = Promise.resolve();
  private queued = 0;
  malformedPackets = 0;
  spins = 0;

  constructor(options: {
    sessionId: string;
    publisherId: string;
    lastSequence: number;
    calibration: LaserCalibration[];
    minimumPoints: number;
    worker: OdomWorker;
    hooks: RawCaptureHooks;
  }) {
    this.sessionId = options.sessionId;
    this.publisherId = options.publisherId;
    this.sequence = options.lastSequence;
    this.hooks = options.hooks;
    this.assembler = new SpinAssembler(options.calibration, options.minimumPoints);
    this.worker = options.worker;
    this.worker.ready().catch((error: Error) => this.hooks.fail(error.message));
  }

  addPacket(packet: Buffer): void {
    let spins: Spin[];
    try {
      spins = this.assembler.addPacket(packet);
    } catch {
      this.malformedPackets += 1;
      return;
    }
    for (const spin of spins) {
      if (this.queued >= MAX_QUEUED_SPINS) {
        // Never expected with a healthy worker (spins arrive at ~10/s); dropping keeps
        // the socket responsive instead of buffering an unbounded backlog.
        console.error(
          `raw capture ${this.sessionId}: odometry worker is ${this.queued} spins behind; dropping spin`,
        );
        continue;
      }
      this.queued += 1;
      this.tail = this.tail
        .then(() => this.publishSpin(spin))
        .catch((error: unknown) => {
          this.hooks.fail(error instanceof Error ? error.message : String(error));
        })
        .finally(() => {
          this.queued -= 1;
        });
    }
  }

  close(): void {
    this.worker.close();
  }

  // Resolves when every already-queued spin has been published. The close path
  // awaits this before marking the session closed: the publisher cannot know the
  // final sequence while spins are still inside the worker round-trip.
  drain(): Promise<void> {
    return this.tail;
  }

  private async publishSpin(spin: Spin): Promise<void> {
    const result = await this.worker.registerSpin(spin.points, spin.timestamps);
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
      },
      payload,
    );
    this.spins += 1;
  }
}

// Same wire colouring as the standalone KISS-ICP publisher's v1 path: shade by range,
// so the deskewed point order (which KISS-ICP's range filter changes) never matters.
// Non-finite rows are dropped (count comes from the payload, mirroring the publisher).
function encodeDeskewed(points: Float32Array): {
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
