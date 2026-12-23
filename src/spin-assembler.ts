import type { LaserCalibration } from './vlp32-calibration.js';

// Spin assembly for the raw VLP-16 inlet: packets → firings → complete revolutions.
// A faithful port of clients/kiss-icp/pcv_kiss_icp/vlp16.py (validated on real
// hardware 2026-07-17 and on the 2026-12-11 house walk) so the server-side raw
// path reproduces the Python client's spin semantics exactly, including the
// top-of-hour timestamp rollover and the discard-before-sync behaviour.

export const VLP16_PACKET_BYTES = 1206;
const BLOCK_COUNT = 12;
const BLOCK_BYTES = 100;
const LASERS_PER_FIRING = 16;
const FIRINGS_PER_BLOCK = 2;
const DISTANCE_SCALE_METERS = 0.002;
const FIRING_INTERVAL_US = 55.296;
const BLOCK_INTERVAL_US = FIRING_INTERVAL_US * FIRINGS_PER_BLOCK;
const LASER_INTERVAL_US = 2.304;
export const TOP_OF_HOUR_US = 3_600_000_000;

export interface Firing {
  azimuthDegrees: number;
  points: Float64Array; // (n*3), sensor frame
  intensities: Uint8Array;
  timestampsUs: Float64Array;
}

export interface Spin {
  points: Float64Array; // (n*3), sensor frame, in firing order
  intensities: Uint8Array;
  timestamps: Float64Array; // normalised 0..1 across the spin (KISS-ICP deskew input)
  timestampUs: number; // absolute start of the spin, sensor clock (µs, rollover-corrected)
  durationUs: number; // end - start on the same clock; 0 when the spin has no time spread
}

export function parseVlp16Firings(
  packet: Buffer,
  calibration: LaserCalibration[],
  timestampEpochUs: number,
): Firing[] {
  if (packet.byteLength !== VLP16_PACKET_BYTES) {
    throw new Error(`Expected ${VLP16_PACKET_BYTES}-byte VLP-16 packet, got ${packet.byteLength}`);
  }
  if (calibration.length !== LASERS_PER_FIRING) {
    throw new Error(`Expected ${LASERS_PER_FIRING} laser calibration entries`);
  }

  const packetTimeUs = timestampEpochUs + packet.readUInt32LE(1200);
  const blockAzimuths: number[] = [];
  for (let blockIndex = 0; blockIndex < BLOCK_COUNT; blockIndex += 1) {
    const blockOffset = blockIndex * BLOCK_BYTES;
    if (packet[blockOffset] !== 0xff || packet[blockOffset + 1] !== 0xee) {
      throw new Error(`Invalid data block flag at block ${blockIndex}`);
    }
    blockAzimuths.push(packet.readUInt16LE(blockOffset + 2) / 100);
  }

  const firings: Firing[] = [];
  let previousDelta = 0;
  for (let blockIndex = 0; blockIndex < BLOCK_COUNT; blockIndex += 1) {
    const azimuthDegrees = blockAzimuths[blockIndex];
    let deltaDegrees: number;
    if (blockIndex + 1 < BLOCK_COUNT) {
      deltaDegrees = (blockAzimuths[blockIndex + 1] - azimuthDegrees + 360) % 360;
      if (deltaDegrees < 10) {
        previousDelta = deltaDegrees;
      }
    } else {
      deltaDegrees = previousDelta;
    }

    const blockOffset = blockIndex * BLOCK_BYTES;
    for (let firingIndex = 0; firingIndex < FIRINGS_PER_BLOCK; firingIndex += 1) {
      const firingAzimuthDegrees =
        (azimuthDegrees + (deltaDegrees * firingIndex) / FIRINGS_PER_BLOCK) % 360;
      const maxPoints = LASERS_PER_FIRING;
      const points = new Float64Array(maxPoints * 3);
      const intensities = new Uint8Array(maxPoints);
      const timestamps = new Float64Array(maxPoints);
      let count = 0;
      for (let laserIndex = 0; laserIndex < LASERS_PER_FIRING; laserIndex += 1) {
        const channelIndex = firingIndex * LASERS_PER_FIRING + laserIndex;
        const channelOffset = blockOffset + 4 + channelIndex * 3;
        const distanceRaw = packet.readUInt16LE(channelOffset);
        if (distanceRaw === 0) {
          continue;
        }
        const laser = calibration[laserIndex];
        const distance = distanceRaw * DISTANCE_SCALE_METERS + (laser.distanceOffsetMeters ?? 0);
        if (distance <= 0) {
          continue;
        }
        const azimuth = degreesToRadians(firingAzimuthDegrees + (laser.rotationalDegrees ?? 0));
        const vertical = degreesToRadians(laser.verticalDegrees);
        const xy = distance * Math.cos(vertical);
        // VLP-16 azimuth sweeps clockwise from above; negate Y so the frame stays right-handed.
        points[count * 3] = xy * Math.cos(azimuth);
        points[count * 3 + 1] = -xy * Math.sin(azimuth);
        points[count * 3 + 2] = distance * Math.sin(vertical) + (laser.heightOffsetMeters ?? 0);
        intensities[count] = packet[channelOffset + 2];
        timestamps[count] =
          packetTimeUs +
          blockIndex * BLOCK_INTERVAL_US +
          firingIndex * FIRING_INTERVAL_US +
          laserIndex * LASER_INTERVAL_US;
        count += 1;
      }
      firings.push({
        azimuthDegrees: firingAzimuthDegrees,
        points: points.subarray(0, count * 3),
        intensities: intensities.subarray(0, count),
        timestampsUs: timestamps.subarray(0, count),
      });
    }
  }
  return firings;
}

function packetTimestampUs(packet: Buffer): number {
  if (packet.byteLength !== VLP16_PACKET_BYTES) {
    throw new Error(`Expected ${VLP16_PACKET_BYTES}-byte VLP-16 packet, got ${packet.byteLength}`);
  }
  return packet.readUInt32LE(1200);
}

// Emits a spin when the azimuth wraps past 360→0. The first partial revolution is
// discarded (the assembler only becomes "synchronized" at the first wrap), matching
// the Python client: a mid-revolution join never produces a torn spin.
export class SpinAssembler {
  private readonly calibration: LaserCalibration[];
  private readonly minimumPoints: number;
  private synchronized = false;
  private previousAzimuth: number | null = null;
  private points: Float64Array[] = [];
  private intensities: Uint8Array[] = [];
  private timestampsUs: Float64Array[] = [];
  private timestampEpochUs = 0;
  private previousPacketTimestampUs: number | null = null;

  constructor(calibration: LaserCalibration[], minimumPoints: number) {
    if (calibration.length !== LASERS_PER_FIRING) {
      throw new Error(`Expected ${LASERS_PER_FIRING} laser calibration entries`);
    }
    this.calibration = calibration;
    this.minimumPoints = minimumPoints;
  }

  addPacket(packet: Buffer): Spin[] {
    const rawTimestamp = packetTimestampUs(packet);
    let timestampEpochUs = this.timestampEpochUs;
    if (
      this.previousPacketTimestampUs !== null &&
      rawTimestamp + TOP_OF_HOUR_US / 2 < this.previousPacketTimestampUs
    ) {
      timestampEpochUs += TOP_OF_HOUR_US;
    }

    const firings = parseVlp16Firings(packet, this.calibration, timestampEpochUs);
    this.timestampEpochUs = timestampEpochUs;
    this.previousPacketTimestampUs = rawTimestamp;

    const completed: Spin[] = [];
    for (const firing of firings) {
      const wrapped = this.previousAzimuth !== null && firing.azimuthDegrees + 180 < this.previousAzimuth;
      if (wrapped) {
        if (this.synchronized) {
          const spin = this.finishSpin();
          if (spin !== null) {
            completed.push(spin);
          }
        } else {
          this.synchronized = true;
          this.clear();
        }
      }
      if (this.synchronized && firing.points.length > 0) {
        this.points.push(firing.points);
        this.intensities.push(firing.intensities);
        this.timestampsUs.push(firing.timestampsUs);
      }
      this.previousAzimuth = firing.azimuthDegrees;
    }
    return completed;
  }

  private finishSpin(): Spin | null {
    if (this.points.length === 0) {
      this.clear();
      return null;
    }
    const count = this.points.reduce((total, part) => total + part.length / 3, 0);
    const points = new Float64Array(count * 3);
    const intensities = new Uint8Array(count);
    const timestampsUs = new Float64Array(count);
    let pointOffset = 0;
    let scalarOffset = 0;
    for (let i = 0; i < this.points.length; i += 1) {
      points.set(this.points[i], pointOffset);
      intensities.set(this.intensities[i], scalarOffset);
      timestampsUs.set(this.timestampsUs[i], scalarOffset);
      pointOffset += this.points[i].length;
      scalarOffset += this.intensities[i].length;
    }
    this.clear();
    if (count < this.minimumPoints) {
      return null;
    }

    let start = Number.POSITIVE_INFINITY;
    let end = Number.NEGATIVE_INFINITY;
    for (let i = 0; i < count; i += 1) {
      start = Math.min(start, timestampsUs[i]);
      end = Math.max(end, timestampsUs[i]);
    }
    const duration = end - start;
    const timestamps = new Float64Array(count);
    if (duration > 0) {
      for (let i = 0; i < count; i += 1) {
        timestamps[i] = (timestampsUs[i] - start) / duration;
      }
    } else {
      for (let i = 0; i < count; i += 1) {
        timestamps[i] = i / count;
      }
    }
    return { points, intensities, timestamps, timestampUs: start, durationUs: Math.max(duration, 0) };
  }

  private clear(): void {
    this.points = [];
    this.intensities = [];
    this.timestampsUs = [];
  }
}

function degreesToRadians(value: number): number {
  return (value * Math.PI) / 180;
}
