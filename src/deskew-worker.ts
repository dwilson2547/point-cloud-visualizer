// Deskew-only worker bridge (merged-dual pipeline): speaks the odom worker's
// deskew request without touching its registration machinery. One instance
// serves BOTH sensors' clouds against the same buffered gyro stream — the
// per-call offset_us is the sensor->IMU clock offset measured for that sensor
// (clients/kiss-icp/pcv_kiss_icp/deskew.py, docs/dual-vlp16-head.md: "merged
// fusion needs pairing + per-sensor deskew, not common time").
//
// Wire: line-JSON headers + raw binary, mirroring odom_worker.py:
//   init   {type:'init', imu:{yaw_axis, sign, offset_us, bias_tau_ms, ...}, lidar_from_imu_xyzw?}
//   imu    {type:'imu', n} + n*20-byte records
//   deskew {type:'deskew', n, t0_us, duration_us, offset_us?, lidar_from_imu_xyzw?}
//          + n*12 xyz + n*4 ts
//   <-     {type:'deskewed', deskewed_n, applied} + deskewed_n*12 xyz float32

import { spawn, type ChildProcess } from 'node:child_process';
import path from 'node:path';

import type { Quaternion } from './dual-head-extrinsics.js';

export interface DeskewWorkerOptions {
  cwd: string;
  python?: string;
  yawAxis?: 'x' | 'y' | 'z';
  sign?: number;
  // Default sensor->IMU offset (µs); overridable per deskew call.
  offsetUs?: number;
  biasTauMs?: number;
  // Default mount rotation, IMU axes -> lidar axes (xyzw; omitted = aligned);
  // overridable per deskew call.
  lidarFromImuXyzw?: Quaternion;
}

export interface DeskewResult {
  points: Float32Array; // (n*3), corrected (or unchanged when not applied)
  applied: boolean; // false when the gyro did not cover the window
}

export class DeskewWorker {
  private child: ChildProcess;
  private readyPromise: Promise<void>;
  private tail: Promise<unknown> = Promise.resolve();
  private buffer: Buffer = Buffer.alloc(0);
  private expectBytes = 0;
  private currentHeader: { deskewed_n: number; applied: boolean } | null = null;

  constructor(options: DeskewWorkerOptions) {
    const python = options.python ?? 'clients/kiss-icp/.venv/bin/python';
    const executable = python.includes('/') ? path.resolve(python) : python;
    this.child = spawn(executable, ['-m', 'pcv_kiss_icp.odom_worker'], {
      cwd: options.cwd,
      stdio: ['pipe', 'pipe', 'pipe'],
    });
    this.child.on('exit', (code, signal) => {
      // Surface crashes to in-flight requests via fail().
      this.fail(new Error(`deskew worker exited (code=${code} signal=${signal})`));
    });
    this.child.stderr?.on('data', (chunk: Buffer) => {
      const text = chunk.toString('utf8').trim();
      if (text) console.error(`deskew worker: ${text}`);
    });
    const stdin = this.child.stdin;
    if (!stdin) throw new Error('deskew worker stdin unavailable');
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
        min_range: 0,
        max_range: Number.MAX_SAFE_INTEGER,
        imu: {
          yaw_axis: options.yawAxis ?? 'z',
          sign: options.sign ?? 1,
          offset_us: options.offsetUs ?? 0,
          bias_tau_ms: options.biasTauMs ?? 10_000,
        },
        ...(options.lidarFromImuXyzw ? { lidar_from_imu_xyzw: options.lidarFromImuXyzw } : {}),
      }) + '\n',
    );
  }

  private resolveReady: (() => void) | null = null;
  private rejectReady: ((error: Error) => void) | null = null;
  private pendingResolve: ((result: DeskewResult) => void) | null = null;
  private pendingReject: ((error: Error) => void) | null = null;
  private closed = false;

  ready(): Promise<void> {
    return this.readyPromise;
  }

  private fail(error: Error): void {
    if (this.closed) return;
    this.closed = true;
    this.rejectReady?.(error);
    this.resolveReady = null;
    this.rejectReady = null;
    this.pendingReject?.(error);
    this.pendingResolve = null;
    this.pendingReject = null;
  }

  private onData(chunk: Buffer): void {
    this.buffer = Buffer.concat([this.buffer, chunk]);
    while (true) {
      if (this.expectBytes > 0) {
        if (this.buffer.byteLength < this.expectBytes) return;
        const payload = this.buffer.subarray(0, this.expectBytes);
        this.buffer = this.buffer.subarray(this.expectBytes);
        this.expectBytes = 0;
        const header = this.currentHeader;
        this.currentHeader = null;
        if (header && this.pendingResolve) {
          const points = new Float32Array(payload.byteLength / 4);
          for (let i = 0; i < points.length; i += 1) {
            points[i] = payload.readFloatLE(i * 4);
          }
          const resolve = this.pendingResolve;
          this.pendingResolve = null;
          this.pendingReject = null;
          resolve({ points, applied: header.applied });
        }
        continue;
      }
      const newline = this.buffer.indexOf(0x0a);
      if (newline === -1) return;
      const line = this.buffer.subarray(0, newline).toString('utf8').trim();
      this.buffer = this.buffer.subarray(newline + 1);
      if (!line) continue;
      let message: { type: string; deskewed_n?: number; applied?: boolean };
      try {
        message = JSON.parse(line);
      } catch {
        this.fail(new Error(`deskew worker sent unparseable line: ${line.slice(0, 120)}`));
        return;
      }
      if (message.type === 'ready') {
        this.resolveReady?.();
        this.resolveReady = null;
        this.rejectReady = null;
      } else if (message.type === 'deskewed') {
        this.currentHeader = {
          deskewed_n: message.deskewed_n ?? 0,
          applied: message.applied ?? false,
        };
        this.expectBytes = this.currentHeader.deskewed_n * 12;
      } else {
        this.fail(new Error(`unexpected deskew worker message type ${message.type}`));
        return;
      }
    }
  }

  /** Feed whole 20-byte IMU records (any kinds; the worker filters gyro). */
  sendImu(records: Buffer): void {
    const stdin = this.child.stdin;
    if (!stdin || this.closed || records.byteLength === 0) return;
    stdin.write(JSON.stringify({ type: 'imu', n: records.byteLength / 20 }) + '\n');
    stdin.write(records);
  }

  /**
   * Deskew one cloud. t0Us/durationUs describe the cloud's sensor-clock window;
   * offsetUs and lidarFromImuXyzw override the configured sensor->IMU clock
   * offset and mount rotation for this call (the merged pipeline passes A's and
   * B's own values for their clouds).
   */
  deskew(
    points: Float64Array,
    timestamps: Float64Array,
    timing: { t0Us: number; durationUs: number; offsetUs?: number; lidarFromImuXyzw?: Quaternion },
  ): Promise<DeskewResult> {
    const stdin = this.child.stdin;
    const count = points.length / 3;
    if (!stdin || this.closed) {
      return Promise.reject(new Error('deskew worker is not running'));
    }
    const wire = Buffer.alloc(count * 12 + count * 4);
    for (let i = 0; i < count * 3; i += 1) {
      wire.writeFloatLE(points[i], i * 4);
    }
    for (let i = 0; i < count; i += 1) {
      wire.writeFloatLE(timestamps[i], count * 12 + i * 4);
    }
    const request = this.tail.then(
      () =>
        new Promise<DeskewResult>((resolve, reject) => {
          this.pendingResolve = resolve;
          this.pendingReject = reject;
          stdin.write(
            JSON.stringify({
              type: 'deskew',
              n: count,
              t0_us: timing.t0Us,
              duration_us: timing.durationUs,
              ...(timing.offsetUs !== undefined ? { offset_us: timing.offsetUs } : {}),
              ...(timing.lidarFromImuXyzw ? { lidar_from_imu_xyzw: timing.lidarFromImuXyzw } : {}),
            }) + '\n',
          );
          stdin.write(wire);
        }),
    );
    this.tail = request.then(
      () => undefined,
      () => undefined,
    );
    return request as Promise<DeskewResult>;
  }

  close(): void {
    if (!this.closed) {
      this.closed = true;
      this.child.kill('SIGTERM');
    }
  }
}
