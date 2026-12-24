use std::f64::consts::FRAC_PI_8;

use serde::{Deserialize, Serialize};

pub type Quaternion = [f64; 4]; // [x, y, z, w]

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DualHeadExtrinsics {
    pub rotation_xyzw: Quaternion,
    pub translation_m: [f64; 3],
    #[serde(default)]
    pub source: Option<String>,
}

/// Measured v1 printed head A<-B extrinsic (mean of 7 fits over 2026-12-14 room walks).
pub fn measured_dual_head_ab() -> DualHeadExtrinsics {
    DualHeadExtrinsics {
        rotation_xyzw: [-0.70529, -0.01009, -0.00072, 0.70884],
        translation_m: [-0.0022, 0.1139, -0.1039],
        source: Some("range-image fit over dual-room-walk 1-4, 2026-12-14 captures".into()),
    }
}

/// Nominal A<-IMU mount rotation: Rx(-45°).
pub fn nominal_a_from_imu_xyzw() -> Quaternion {
    [-FRAC_PI_8.sin(), 0.0, 0.0, FRAC_PI_8.cos()]
}

/// Server-owned rig configuration (extrinsics + optional per-sensor transport offsets).
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct RigExtrinsicsConfig {
    pub a_from_b: DualHeadExtrinsics,
    pub a_from_imu_xyzw: Quaternion,
    pub imu_position_m: [f64; 3],
    /// Optional systematic transport latency offsets (µs) subtracted from edge
    /// CLOCK_MONOTONIC arrival times before clock-offset solving (e.g. USB 2.0 NIC skew).
    pub lidar_a_time_offset_us: i64,
    pub lidar_b_time_offset_us: i64,
    pub imu_time_offset_us: i64,
}

impl Default for RigExtrinsicsConfig {
    fn default() -> Self {
        Self {
            a_from_b: measured_dual_head_ab(),
            a_from_imu_xyzw: nominal_a_from_imu_xyzw(),
            imu_position_m: [0.0, 0.0, 0.0],
            lidar_a_time_offset_us: 0,
            lidar_b_time_offset_us: 0,
            imu_time_offset_us: 0,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct ExtrinsicMatrix {
    /// 3x3 row-major rotation matrix.
    pub r: [f64; 9],
    /// Translation (metres).
    pub t: [f64; 3],
}

pub fn quaternion_to_matrix(xyzw: Quaternion) -> [f64; 9] {
    let norm = (xyzw[0] * xyzw[0] + xyzw[1] * xyzw[1] + xyzw[2] * xyzw[2] + xyzw[3] * xyzw[3]).sqrt();
    let (x, y, z, w) = if norm > 0.0 {
        (xyzw[0] / norm, xyzw[1] / norm, xyzw[2] / norm, xyzw[3] / norm)
    } else {
        (0.0, 0.0, 0.0, 1.0)
    };
    [
        1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w),
        2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
        2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y),
    ]
}

impl ExtrinsicMatrix {
    pub fn from_extrinsics(x: &DualHeadExtrinsics) -> Self {
        Self {
            r: quaternion_to_matrix(x.rotation_xyzw),
            t: x.translation_m,
        }
    }

    pub fn from_rotation_only(xyzw: Quaternion) -> Self {
        Self {
            r: quaternion_to_matrix(xyzw),
            t: [0.0, 0.0, 0.0],
        }
    }

    #[inline]
    pub fn transform_point(&self, px: f64, py: f64, pz: f64) -> [f64; 3] {
        let r = &self.r;
        let t = &self.t;
        [
            r[0] * px + r[1] * py + r[2] * pz + t[0],
            r[3] * px + r[4] * py + r[5] * pz + t[1],
            r[6] * px + r[7] * py + r[8] * pz + t[2],
        ]
    }
}

pub fn conjugate_quaternion(q: Quaternion) -> Quaternion {
    [-q[0], -q[1], -q[2], q[3]]
}
