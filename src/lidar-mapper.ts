import { captureSettings, startOdometry, type CaptureSettings } from './capture-settings.js';
import { ImuRecordFramer } from './imu-framer.js';
import { IMU_KIND_GYRO, decodeImuRecord } from './imu-log.js';
import type { PlacedCloud } from './map-publisher.js';
import type { OdomPoseResult, OdomWorker } from './odom-worker.js';
import { IMU_RECORD_BYTES, RAW_FRAME_KIND_IMU, RAW_FRAME_KIND_PACKET, type RawCaptureConfig } from './protocol.js';
import type { JournalFrame, JournalHeader } from './raw-journal.js';
import { SpinAssembler, type Spin } from './spin-assembler.js';

// A spin waits until the gyro readings for its end have come. With this many newer spins and
// still none, the IMU has stopped, and it goes without.
const GYRO_WAIT_SPINS = 10;
// Spins with the odometry: one it works on, one it can start on straight away.
const MAX_REGISTERING = 2;

export interface MapSink {
  send(cloud: PlacedCloud): Promise<void>; // resolves when there is room for the next
}

export interface MapperCounts {
  frames: number;
  spins: number; // all of them are in the map, except the empty ones
  empty: number; // no points within the range limits
  gyro: number; // corrected with the gyro
  gated: number;
  malformed: number; // packets no spin can be made from
}

// ⬜ Not used by anything yet: it waits for the broker (docs/decisions/0011).
//
// Makes the map of one lidar from its recording. What it does depends on the frames and their
// order only, never on when they come or how busy the machine is, so a map made during the walk
// and one made afterwards are the same.
export class LidarMapper {
  readonly counts: MapperCounts = { frames: 0, spins: 0, empty: 0, gyro: 0, gated: 0, malformed: 0 };
  private readonly settings: CaptureSettings;
  private readonly assembler: SpinAssembler;
  private readonly imuFramer = new ImuRecordFramer();
  private readonly waiting: Spin[] = [];
  private readonly registering: Promise<void>[] = [];
  private stored: Promise<void> = Promise.resolve();
  private newestGyroUs: number | null = null; // on the IMU's clock

  constructor(header: JournalHeader, private readonly map: MapSink) {
    this.settings = captureSettings(header.create_raw_capture as unknown as RawCaptureConfig);
    this.assembler = new SpinAssembler(this.settings.calibration, this.settings.minimumPoints);
  }

  // Resolves when everything was given to the map; rejects when the odometry or the map fails.
  async run(blocks: AsyncIterable<JournalFrame[]>): Promise<MapperCounts> {
    const worker = startOdometry(this.settings);
    try {
      await worker.ready();
      for await (const block of blocks) {
        for (const { payload } of block) {
          this.counts.frames += 1;
          this.take(payload, worker);
          while (this.waiting.length > 0 && this.canGo(this.waiting[0])) await this.register(this.waiting.shift()!, worker);
        }
      }
      for (const spin of this.waiting.splice(0)) await this.register(spin, worker);
      await this.stored;
    } finally {
      worker.close();
    }
    return this.counts;
  }

  private take(frame: Buffer, worker: OdomWorker): void {
    if (!this.settings.hasImu) return this.addPacket(frame);
    if (frame[0] === RAW_FRAME_KIND_PACKET) return this.addPacket(frame.subarray(1));
    if (frame[0] !== RAW_FRAME_KIND_IMU) {
      this.counts.malformed += 1;
      return;
    }
    for (const records of this.imuFramer.push(frame.subarray(1))) {
      worker.sendImu(records);
      for (let at = 0; at < records.byteLength; at += IMU_RECORD_BYTES) {
        const record = decodeImuRecord(records, at);
        if (record.kind === IMU_KIND_GYRO) this.newestGyroUs = record.tsUs;
      }
    }
  }

  private addPacket(packet: Buffer): void {
    try {
      this.waiting.push(...this.assembler.addPacket(packet));
    } catch {
      this.counts.malformed += 1;
    }
  }

  private canGo(spin: Spin): boolean {
    const { deskewOffsetUs } = this.settings;
    if (deskewOffsetUs === null || this.waiting.length > GYRO_WAIT_SPINS) return true;
    if (this.newestGyroUs === null) return false;
    // The IMU's clock is a 32-bit count of µs, so "later" is within the half of it ahead.
    const range = 2 ** 32;
    const aheadUs = this.newestGyroUs - (spin.timestampUs + spin.durationUs + deskewOffsetUs);
    return ((aheadUs % range) + range) % range < range / 2;
  }

  private async register(spin: Spin, worker: OdomWorker): Promise<void> {
    if (this.registering.length >= MAX_REGISTERING) await this.registering.shift();
    const result = worker.registerSpin(spin.points, spin.timestamps, { t0Us: spin.timestampUs, durationUs: spin.durationUs });
    const stored = Promise.all([result, this.stored]).then(([pose]) => this.publish(pose));
    stored.catch(() => {}); // it is awaited above, or at the end
    this.stored = stored;
    this.registering.push(stored);
  }

  private async publish(result: OdomPoseResult): Promise<void> {
    this.counts.spins += 1;
    if (result.imuDeskew) this.counts.gyro += 1;
    if (result.gated) this.counts.gated += 1;
    if (result.deskewed.length === 0) this.counts.empty += 1;
    await this.map.send({
      points: result.deskewed,
      pose: { translation_m: result.translationM, rotation_xyzw: result.rotationXyzw },
      about: {
        imu_deskew: result.imuDeskew,
        imu_gravity: result.imuGravity,
        gated: result.gated,
        ...(result.gyroBias ? { gyro_bias: result.gyroBias } : {}),
      },
    });
  }
}
