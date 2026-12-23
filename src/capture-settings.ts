// What a capture's raw_capture block (docs/protocol-v1.md) means for making a map of it.
import path from 'node:path';

import { isUnitQuaternion } from './dual-head-extrinsics.js';
import { OdomWorker } from './odom-worker.js';
import { RAW_IMU_FORMAT, type CreateSessionMessage } from './protocol.js';
import { RAW_CAPTURE_DEFAULTS } from './raw-capture.js';
import type { LaserCalibration } from './vlp32-calibration.js';

export interface CaptureSettings {
  calibration: LaserCalibration[];
  minimumPoints: number;
  hasImu: boolean; // frames are tagged then
  // Lidar clock to IMU clock; null when the gyro does not correct the spins.
  deskewOffsetUs: number | null;
  command: string[];
  odometry: ConstructorParameters<typeof OdomWorker>[1];
}

export const startOdometry = ({ command, odometry }: CaptureSettings): OdomWorker => new OdomWorker(command, odometry);

// Throws when the block cannot be used.
export function captureSettings(config: CreateSessionMessage['raw_capture']): CaptureSettings {
  if (!config || config.sensor !== 'vlp16') {
    throw new Error('raw_capture sensor must be "vlp16"');
  }
  if (config.imu && config.imu.format !== RAW_IMU_FORMAT) {
    throw new Error(`raw_capture imu format must be "${RAW_IMU_FORMAT}"`);
  }
  const lidarFromImuXyzw = config.imu?.lidar_from_imu_xyzw;
  if (lidarFromImuXyzw !== undefined && !isUnitQuaternion(lidarFromImuXyzw)) {
    throw new Error('raw_capture imu.lidar_from_imu_xyzw must be a unit quaternion [x, y, z, w]');
  }
  const { imu_deskew: deskew, imu_gravity: gravity, ...odometry } = config.odometry ?? {};
  if (deskew && !config.imu) {
    throw new Error('raw_capture odometry.imu_deskew requires raw_capture.imu');
  }
  if (gravity && !config.imu) {
    throw new Error('raw_capture odometry.imu_gravity requires raw_capture.imu');
  }
  return {
    calibration: validateWireCalibration(config.calibration?.lasers),
    minimumPoints: odometry.minimum_points ?? RAW_CAPTURE_DEFAULTS.minimumPoints,
    hasImu: Boolean(config.imu),
    deskewOffsetUs: deskew ? (deskew.offset_us ?? 0) : null,
    command: odometry.worker_command ?? [
      process.env.ODOM_WORKER_PYTHON ?? 'clients/kiss-icp/.venv/bin/python', '-m', 'pcv_kiss_icp.odom_worker',
    ],
    odometry: {
      cwd: odometry.worker_cwd ?? path.resolve('clients/kiss-icp'),
      minRange: odometry.min_range ?? RAW_CAPTURE_DEFAULTS.minRange,
      maxRange: odometry.max_range ?? RAW_CAPTURE_DEFAULTS.maxRange,
      voxelSize: odometry.voxel_size,
      ...(deskew
        ? {
            // The wire's names are snake_case; optional properties would hide a mismatch.
            imuDeskew: {
              yawAxis: deskew.yaw_axis ?? 'z',
              sign: deskew.sign ?? 1,
              offsetUs: deskew.offset_us ?? 0,
              ...(deskew.bias_tau_ms !== undefined ? { biasTauMs: deskew.bias_tau_ms } : {}),
              ...(deskew.bias_stationary_rad_s !== undefined ? { biasStationaryRadS: deskew.bias_stationary_rad_s } : {}),
            },
          }
        : {}),
      ...(gravity ? { imuGravity: { timeConstantMs: gravity.time_constant_ms ?? 1500 } } : {}),
      ...(lidarFromImuXyzw ? { lidarFromImuXyzw } : {}),
    },
  };
}

function validateWireCalibration(lasers: unknown): LaserCalibration[] {
  if (!Array.isArray(lasers) || lasers.length !== 16) {
    throw new Error('raw_capture calibration must contain exactly 16 laser entries');
  }
  const result: LaserCalibration[] = [];
  for (let index = 0; index < lasers.length; index += 1) {
    const laser = lasers[index] as Record<string, unknown>;
    const laserId = laser?.laserId;
    const verticalDegrees = laser?.verticalDegrees;
    if (laserId !== index) {
      throw new Error(`raw_capture calibration is missing laserId ${index}`);
    }
    if (typeof verticalDegrees !== 'number' || !Number.isFinite(verticalDegrees)) {
      throw new Error(`raw_capture laser ${index} needs a finite verticalDegrees`);
    }
    const rotationalDegrees = laser?.rotationalDegrees;
    const distanceOffsetMeters = laser?.distanceOffsetMeters;
    if (
      (rotationalDegrees !== undefined && (typeof rotationalDegrees !== 'number' || !Number.isFinite(rotationalDegrees))) ||
      (distanceOffsetMeters !== undefined && (typeof distanceOffsetMeters !== 'number' || !Number.isFinite(distanceOffsetMeters)))
    ) {
      throw new Error(`raw_capture laser ${index} has non-finite corrections`);
    }
    result.push({
      laserId: index,
      verticalDegrees,
      ...(rotationalDegrees !== undefined ? { rotationalDegrees } : {}),
      ...(distanceOffsetMeters !== undefined ? { distanceOffsetMeters } : {}),
    });
  }
  return result;
}
