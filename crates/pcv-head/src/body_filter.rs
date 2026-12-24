/// Exact port of `src/body-filter.ts`: removes the operator carrying the rig
/// using an upright cylinder aligned to low-passed accelerometer + gyro gravity.

pub const IMU_RECORD_BYTES: usize = 20;
const ACCEL_KIND: u8 = 1;
const GYRO_KIND: u8 = 2;
const TS_MODULUS: i64 = 1i64 << 32;
const MAX_GAP_US: i64 = 1_000_000;

#[derive(Debug, Clone, Copy)]
pub struct BodyCylinder {
    pub axis_point_m: [f64; 3],
    pub radius_m: f64,
    pub bottom_m: f64,
    pub top_m: f64,
}

pub const DEFAULT_BODY_CYLINDER: BodyCylinder = BodyCylinder {
    axis_point_m: [-0.42, 0.46, 0.0],
    radius_m: 0.45,
    bottom_m: -1.45,
    top_m: 0.6,
};

fn step_us(last: u32, ts: u32) -> i64 {
    let d = ((ts as i64) - (last as i64)).rem_euclid(TS_MODULUS);
    if d >= TS_MODULUS / 2 {
        d - TS_MODULUS
    } else {
        d
    }
}

pub struct GravityEstimate {
    tau_us: f64,
    g: Option<[f64; 3]>,
    last_accel_us: Option<u32>,
    last_gyro_us: Option<u32>,
    seen_us: f64,
}

impl Default for GravityEstimate {
    fn default() -> Self {
        Self::new(1_000_000.0)
    }
}

impl GravityEstimate {
    pub fn new(tau_us: f64) -> Self {
        Self {
            tau_us,
            g: None,
            last_accel_us: None,
            last_gyro_us: None,
            seen_us: 0.0,
        }
    }

    pub fn add(&mut self, records: &[u8]) {
        let mut o = 0;
        while o + IMU_RECORD_BYTES <= records.len() {
            let kind = records[o];
            if kind == ACCEL_KIND || kind == GYRO_KIND {
                let ts = u32::from_le_bytes([records[o + 4], records[o + 5], records[o + 6], records[o + 7]]);
                let x = f32::from_le_bytes([records[o + 8], records[o + 9], records[o + 10], records[o + 11]]) as f64;
                let y = f32::from_le_bytes([records[o + 12], records[o + 13], records[o + 14], records[o + 15]]) as f64;
                let z = f32::from_le_bytes([records[o + 16], records[o + 17], records[o + 18], records[o + 19]]) as f64;
                if x.is_finite() && y.is_finite() && z.is_finite() {
                    if kind == ACCEL_KIND {
                        self.add_accel(ts, [x, y, z]);
                    } else {
                        self.add_gyro(ts, [x, y, z]);
                    }
                }
            }
            o += IMU_RECORD_BYTES;
        }
    }

    fn add_accel(&mut self, ts: u32, a: [f64; 3]) {
        let (Some(g), Some(last)) = (&mut self.g, self.last_accel_us) else {
            self.g = Some(a);
            self.last_accel_us = Some(ts);
            return;
        };
        let dt = step_us(last, ts);
        if dt <= 0 {
            return;
        }
        self.last_accel_us = Some(ts);
        if dt > MAX_GAP_US {
            *g = a;
            self.seen_us = 0.0;
            self.last_gyro_us = None;
            return;
        }
        let alpha = ((dt as f64) / self.tau_us).min(1.0);
        for i in 0..3 {
            g[i] += alpha * (a[i] - g[i]);
        }
        self.seen_us += dt as f64;
    }

    fn add_gyro(&mut self, ts: u32, w: [f64; 3]) {
        let Some(g) = &mut self.g else {
            return;
        };
        let Some(last) = self.last_gyro_us else {
            self.last_gyro_us = Some(ts);
            return;
        };
        let dt = step_us(last, ts);
        if dt <= 0 {
            return;
        }
        self.last_gyro_us = Some(ts);
        if dt > MAX_GAP_US {
            return;
        }
        let s = (dt as f64) / 1e6;
        let (wx, wy, wz) = (w[0] * s, w[1] * s, w[2] * s);
        let (gx, gy, gz) = (g[0], g[1], g[2]);
        let n0 = (gx * gx + gy * gy + gz * gz).sqrt();
        let rx = gx - (wy * gz - wz * gy);
        let ry = gy - (wz * gx - wx * gz);
        let rz = gz - (wx * gy - wy * gx);
        let n1 = (rx * rx + ry * ry + rz * rz).sqrt();
        if n0 > 1e-6 && n1 > 1e-6 {
            let k = n0 / n1;
            *g = [rx * k, ry * k, rz * k];
        }
    }

    pub fn up(&self) -> Option<[f64; 3]> {
        let g = self.g?;
        if self.seen_us < self.tau_us {
            return None;
        }
        let n = (g[0] * g[0] + g[1] * g[1] + g[2] * g[2]).sqrt();
        if !(4.9..=14.7).contains(&n) {
            return None;
        }
        Some([g[0] / n, g[1] / n, g[2] / n])
    }
}

pub fn remove_body(
    points: &[f64],
    intensities: &[u8],
    timestamps: &[f64],
    up: [f64; 3],
    body: &BodyCylinder,
) -> (Vec<f64>, Vec<u8>, Vec<f64>, usize) {
    let [ux, uy, uz] = up;
    let [px, py, pz] = body.axis_point_m;
    let h = px * ux + py * uy + pz * uz;
    let cx = px - h * ux;
    let cy = py - h * uy;
    let cz = pz - h * uz;
    let r2 = body.radius_m * body.radius_m;

    let n = timestamps.len();
    let mut out_pts = Vec::with_capacity(points.len());
    let mut out_int = Vec::with_capacity(n);
    let mut out_ts = Vec::with_capacity(n);
    let mut removed = 0usize;

    for i in 0..n {
        let x = points[3 * i];
        let y = points[3 * i + 1];
        let z = points[3 * i + 2];
        let height = x * ux + y * uy + z * uz;
        let inside = if height > body.bottom_m && height < body.top_m {
            let dx = x - cx;
            let dy = y - cy;
            let dz = z - cz;
            let along = dx * ux + dy * uy + dz * uz;
            (dx * dx + dy * dy + dz * dz - along * along) < r2
        } else {
            false
        };
        if inside {
            removed += 1;
        } else {
            out_pts.extend_from_slice(&[x, y, z]);
            out_int.push(intensities[i]);
            out_ts.push(timestamps[i]);
        }
    }

    (out_pts, out_int, out_ts, removed)
}
