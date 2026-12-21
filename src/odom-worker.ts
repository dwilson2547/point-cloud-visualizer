import { spawn, type ChildProcess } from 'node:child_process';
import path from 'node:path';

import type { Quaternion } from './dual-head-extrinsics.js';

// Bridge to the Python KISS-ICP odometry worker (clients/kiss-icp/pcv_kiss_icp/odom_worker.py).
// Framing on the child's stdin/stdout (see that file for the full protocol):
//   stdin:  JSON line {"type":"spin","n":N,"t0_us":T0,"duration_us":D} + N*3 float32 LE xyz
//           + N float32 LE timestamps
//           JSON line {"type":"imu","n":K} + K*20-byte IMU records (deskew sessions only)
//   stdout: JSON line {"type":"pose",...,"deskewed_n":M,"imu_deskew":B} + M*3 float32 LE xyz
// The worker is single-threaded and replies strictly in order, so requests may be written
// ahead of the replies: each response resolves the oldest pending request.

export interface OdomPoseResult {
  translationM: [number, number, number];
  rotationXyzw: [number, number, number, number];
  deskewed: Float32Array; // (M*3), sensor frame, range-filtered and deskewed
  // True when this spin's within-spin rotation was corrected from IMU gyro data
  // (only meaningful when the worker was configured with imuDeskew).
  imuDeskew: boolean;
  // True when this spin's frame was levelled to the gravity reference (only
  // meaningful when the worker was configured with imuGravity and the filter
  // is warm).
  imuGravity: boolean;
  // True when the ICP correction was rejected by the IMU-prior gate and the
  // spin was placed at the prediction instead (coast mode).
  gated: boolean;
  // The worker's current gyro-bias estimate (rad/s, sensor frame) when the
  // deskew path runs the bias estimator; undefined otherwise.
  gyroBias?: [number, number, number];
}

// Fusion constants for the IMU-assisted deskew (RawCaptureConfig.odometry.imu_deskew).
export interface ImuDeskewOptions {
  yawAxis?: 'x' | 'y' | 'z';
  sign?: number;
  offsetUs?: number;
  biasTauMs?: number;
  biasStationaryRadS?: number;
}

// Gravity alignment (RawCaptureConfig.odometry.imu_gravity): an accelerometer EMA
// levels each spin's frame to the gravity vector before registration. Independent
// of deskew (accel vs gyro) but shares the same forwarded record stream.
export interface ImuGravityOptions {
  timeConstantMs?: number;
}

export class OdomWorker {
  private readonly child: ChildProcess;
  private readyPromise: Promise<void>;
  private readonly pending: Array<{ resolve: (result: OdomPoseResult) => void; reject: (error: Error) => void }> = [];
  private lastSpinWritten: Promise<void> = Promise.resolve();
  private buffer = Buffer.alloc(0);
  private expectBytes = 0; // binary bytes still owed after the current pose header
  private currentHeader: {
    translation_m: number[];
    rotation_xyzw: number[];
    deskewed_n: number;
    imu_deskew: boolean;
    imu_gravity: boolean;
    gated: boolean;
    gyro_bias?: number[] | null;
  } | null = null;
  private closed = false;

  private readonly imuDeskew: ImuDeskewOptions | null;
  private readonly imuGravity: ImuGravityOptions | null;

  constructor(
    command: string[],
    options: {
      cwd?: string;
      minRange: number;
      maxRange: number;
      voxelSize?: number;
      // Merged-dual odometry consumes clouds already gyro-deskewed per sensor;
      // set to disable KISS-ICP's internal deskew (double correction otherwise).
      noKissDeskew?: boolean;
      // When set, the worker gets an "imu" block in init and gyro records via
      // sendImu, and disables KISS-ICP's internal deskew (see odom_worker.py).
      imuDeskew?: ImuDeskewOptions;
      // When set, the worker also gets an "imu_gravity" block in init and accel
      // records via sendImu; each spin's frame is levelled to the gravity EMA.
      imuGravity?: ImuGravityOptions;
      // Mount rotation, IMU axes -> lidar axes (xyzw). Applies to both the gyro
      // and the gravity reference; omitted = axes aligned (the single head).
      lidarFromImuXyzw?: Quaternion;
    },
  ) {
    this.imuDeskew = options.imuDeskew ?? null;
    this.imuGravity = options.imuGravity ?? null;
    // libuv resolves a relative executable against the CHILD's cwd, not the parent's,
    // so a relative worker path must be absolutised against ours before spawning.
    const executable = command[0].includes('/') ? path.resolve(command[0]) : command[0];
    this.child = spawn(executable, command.slice(1), {
      cwd: options.cwd,
      stdio: ['pipe', 'pipe', 'pipe'],
    });
    this.child.on('error', (error) => this.fail(new Error(`odometry worker failed to start: ${error.message}`)));
    this.child.on('exit', (code, signal) => {
      if (!this.closed) {
        this.fail(new Error(`odometry worker exited unexpectedly (code=${code} signal=${signal})`));
      }
    });
    this.child.stderr?.on('data', (chunk: Buffer) => {
      const text = chunk.toString('utf8').trim();
      if (text) {
        console.error(`odometry worker: ${text}`);
      }
    });
    const stdin = this.child.stdin;
    if (!stdin) {
      throw new Error('odometry worker stdin unavailable');
    }
    stdin.on('error', () => {
      // EPIPE when the worker died; the exit handler reports the cause.
    });
    this.child.stdout?.on('data', (chunk: Buffer) => this.onData(chunk));

    this.readyPromise = new Promise<void>((resolve, reject) => {
      this.resolveReady = resolve;
      this.rejectReady = reject;
    });
    stdin.write(
      JSON.stringify({
        type: 'init',
        min_range: options.minRange,
        max_range: options.maxRange,
        ...(options.voxelSize !== undefined ? { voxel_size: options.voxelSize } : {}),
        ...(options.noKissDeskew ? { no_deskew: true } : {}),
        ...(this.imuDeskew
          ? {
              imu: {
                yaw_axis: this.imuDeskew.yawAxis ?? 'z',
                sign: this.imuDeskew.sign ?? 1,
                offset_us: this.imuDeskew.offsetUs ?? 0,
                bias_tau_ms: this.imuDeskew.biasTauMs ?? 10_000,
                ...(this.imuDeskew.biasStationaryRadS !== undefined
                  ? { bias_stationary_rad_s: this.imuDeskew.biasStationaryRadS }
                  : {}),
              },
            }
          : {}),
        ...(this.imuGravity ? { imu_gravity: { tau_ms: this.imuGravity.timeConstantMs ?? 1500 } } : {}),
        ...(options.lidarFromImuXyzw ? { lidar_from_imu_xyzw: options.lidarFromImuXyzw } : {}),
      }) + '\n',
    );
  }

  private resolveReady: (() => void) | null = null;
  private rejectReady: ((error: Error) => void) | null = null;

  ready(): Promise<void> {
    return this.readyPromise;
  }

  // True when this worker was configured for IMU-assisted deskew (used by the
  // capture to report per-spin coverage meaningfully).
  get imuDeskewConfigured(): boolean {
    return this.imuDeskew !== null;
  }

  get imuGravityConfigured(): boolean {
    return this.imuGravity !== null;
  }

  private fail(error: Error): void {
    this.closed = true;
    for (const request of this.pending.splice(0)) {
      request.reject(error);
    }
    this.rejectReady?.(error);
    this.resolveReady = null;
    this.rejectReady = null;
  }

  private onData(chunk: Buffer): void {
    this.buffer = Buffer.concat([this.buffer, chunk]);
    for (;;) {
      if (this.currentHeader) {
        // Also with no points at all: a spin may have none within the range limits.
        if (this.buffer.length < this.expectBytes) {
          return;
        }
        const blob = this.buffer.subarray(0, this.expectBytes);
        this.buffer = this.buffer.subarray(this.expectBytes);
        this.expectBytes = 0;
        const header = this.currentHeader;
        this.currentHeader = null;
        const request = this.pending.shift();
        if (request) {
          request.resolve({
            translationM: [header.translation_m[0], header.translation_m[1], header.translation_m[2]],
            rotationXyzw: [
              header.rotation_xyzw[0],
              header.rotation_xyzw[1],
              header.rotation_xyzw[2],
              header.rotation_xyzw[3],
            ],
            deskewed: new Float32Array(
              blob.buffer.slice(blob.byteOffset, blob.byteOffset + blob.length),
              0,
              blob.length / 4,
            ),
            imuDeskew: header.imu_deskew,
            imuGravity: header.imu_gravity,
            gated: header.gated,
            ...(header.gyro_bias
              ? {
                  gyroBias: [
                    header.gyro_bias[0],
                    header.gyro_bias[1],
                    header.gyro_bias[2],
                  ] as [number, number, number],
                }
              : {}),
          });
        }
        continue;
      }
      const newline = this.buffer.indexOf(0x0a);
      if (newline === -1) {
        return;
      }
      const line = this.buffer.subarray(0, newline).toString('utf8');
      this.buffer = this.buffer.subarray(newline + 1);
      if (!line.trim()) {
        continue;
      }
      const message = JSON.parse(line) as {
        type: string;
        translation_m?: number[];
        rotation_xyzw?: number[];
        deskewed_n?: number;
        imu_deskew?: boolean;
        imu_gravity?: boolean;
        gated?: boolean;
        gyro_bias?: number[] | null;
      };
      if (message.type === 'ready') {
        this.resolveReady?.();
        this.resolveReady = null;
        this.rejectReady = null;
        continue;
      }
      if (message.type === 'pose') {
        this.currentHeader = {
          translation_m: message.translation_m ?? [0, 0, 0],
          rotation_xyzw: message.rotation_xyzw ?? [0, 0, 0, 1],
          deskewed_n: message.deskewed_n ?? 0,
          imu_deskew: message.imu_deskew ?? false,
          imu_gravity: message.imu_gravity ?? false,
          gated: message.gated ?? false,
          gyro_bias: message.gyro_bias ?? undefined,
        };
        this.expectBytes = this.currentHeader.deskewed_n * 12;
        continue;
      }
      this.fail(new Error(`unexpected odometry worker message type ${message.type}`));
      return;
    }
  }

  // Register one spin; resolves with the worker's pose for it. Spins are answered (and
  // therefore published) in the order of these calls. A call may be made before the previous
  // one is answered: the worker then starts on it as soon as it is free.
  // timing carries the spin's absolute sensor-clock window, which the worker needs
  // to map points onto the IMU clock when deskew is configured.
  registerSpin(
    points: Float64Array,
    timestamps: Float64Array,
    timing?: { t0Us: number; durationUs: number },
  ): Promise<OdomPoseResult> {
    const stdin = this.child.stdin;
    if (!stdin || this.closed) {
      return Promise.reject(new Error('odometry worker is not running'));
    }
    const count = points.length / 3;
    const wire = new Float32Array(count * 4); // the host is little-endian, like the wire
    wire.set(points, 0);
    wire.set(timestamps, count * 3);
    const request = new Promise<OdomPoseResult>((resolve, reject) => {
      this.pending.push({ resolve, reject });
    });
    stdin.write(
      JSON.stringify({
        type: 'spin',
        n: count,
        ...(timing && this.imuDeskew
          ? { t0_us: timing.t0Us, duration_us: timing.durationUs }
          : {}),
      }) + '\n',
    );
    this.lastSpinWritten = new Promise((resolve) => {
      // Called with an error when the worker died; the exit handler reports that.
      stdin.write(Buffer.from(wire.buffer), () => resolve());
    });
    return request;
  }

  // Resolves once the last registered spin has left this process. A spin is larger than the
  // pipe's buffer, so while this thread is busy the worker sits waiting for the rest of it.
  spinWritten(): Promise<void> {
    return this.lastSpinWritten;
  }

  // Forward raw IMU records (already validated whole-record payloads) to the worker.
  // Fire-and-forget: the worker just buffers gyro/accel samples; stdin FIFO ordering
  // keeps records that precede a spin ahead of that spin's message. Sent when either
  // deskew (gyro) or gravity (accel) is configured — the worker picks what it needs.
  sendImu(records: Buffer): void {
    const stdin = this.child.stdin;
    if (!stdin || this.closed || (!this.imuDeskew && !this.imuGravity) || records.byteLength === 0) {
      return;
    }
    stdin.write(JSON.stringify({ type: 'imu', n: records.byteLength / 20 }) + '\n');
    stdin.write(records);
  }

  close(): void {
    this.closed = true;
    this.child.stdin?.end();
    this.child.kill('SIGTERM');
  }
}
