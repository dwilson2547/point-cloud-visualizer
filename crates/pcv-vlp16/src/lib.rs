use std::f64::consts::PI;

use serde::{Deserialize, Serialize};
use thiserror::Error;

pub const VLP16_PACKET_BYTES: usize = 1206;
pub const LASERS_PER_FIRING: usize = 16;
pub const TOP_OF_HOUR_US: f64 = 3_600_000_000.0;
pub const DEFAULT_MINIMUM_POINTS: usize = 1000;

const BLOCK_COUNT: usize = 12;
const BLOCK_BYTES: usize = 100;
const FIRINGS_PER_BLOCK: usize = 2;
const DISTANCE_SCALE_METERS: f64 = 0.002;
const FIRING_INTERVAL_US: f64 = 55.296;
const BLOCK_INTERVAL_US: f64 = FIRING_INTERVAL_US * (FIRINGS_PER_BLOCK as f64);
const LASER_INTERVAL_US: f64 = 2.304;

/// VLP-16 factory vertical angles (degrees), ordered by laser ID 0..15.
pub const VLP16_VERTICAL_DEGREES: [f64; LASERS_PER_FIRING] = [
    -15.0, 1.0, -13.0, 3.0, -11.0, 5.0, -9.0, 7.0,
    -7.0, 9.0, -5.0, 11.0, -3.0, 13.0, -1.0, 15.0,
];

/// VLP-16 user manual (63-9243) Table 9-1 vertical height offsets (metres), by laser ID 0..15.
pub const VLP16_LASER_HEIGHTS_M: [f64; LASERS_PER_FIRING] = [
    0.0112, -0.0007, 0.0097, -0.0022, 0.0081, -0.0037, 0.0066, -0.0051,
    0.0051, -0.0066, 0.0037, -0.0081, 0.0022, -0.0097, 0.0007, -0.0112,
];

#[derive(Debug, Error)]
pub enum Vlp16Error {
    #[error("expected {VLP16_PACKET_BYTES}-byte VLP-16 packet, got {0}")]
    InvalidLength(usize),
    #[error("invalid data block flag at block {0}")]
    InvalidBlockFlag(usize),
    #[error("expected {LASERS_PER_FIRING} laser calibration entries, got {0}")]
    InvalidCalibrationCount(usize),
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct LaserCalibration {
    pub laser_id: usize,
    pub vertical_degrees: f64,
    #[serde(default)]
    pub rotational_degrees: f64,
    #[serde(default)]
    pub distance_offset_meters: f64,
    #[serde(default)]
    pub height_offset_meters: f64,
}

impl LaserCalibration {
    pub fn default_vlp16(with_heights: bool) -> Vec<Self> {
        (0..LASERS_PER_FIRING)
            .map(|id| Self {
                laser_id: id,
                vertical_degrees: VLP16_VERTICAL_DEGREES[id],
                rotational_degrees: 0.0,
                distance_offset_meters: 0.0,
                height_offset_meters: if with_heights {
                    VLP16_LASER_HEIGHTS_M[id]
                } else {
                    0.0
                },
            })
            .collect()
    }
}

#[derive(Debug, Clone)]
pub struct Firing {
    pub azimuth_degrees: f64,
    /// Interleaved [x0, y0, z0, x1, y1, z1, ...] in right-handed sensor frame (m).
    pub points: Vec<f64>,
    pub intensities: Vec<u8>,
    pub timestamps_us: Vec<f64>,
}

#[derive(Debug, Clone)]
pub struct Spin {
    /// Interleaved [x, y, z, ...] in sensor frame, firing order.
    pub points: Vec<f64>,
    pub intensities: Vec<u8>,
    /// Normalized 0..1 timestamps across the spin.
    pub timestamps: Vec<f64>,
    /// Rollover-corrected start of the spin on the lidar's µs clock.
    pub timestamp_us: f64,
    /// End minus start (µs); 0 if single-timestamp.
    pub duration_us: f64,
}

impl Spin {
    pub fn point_count(&self) -> usize {
        self.intensities.len()
    }
}

#[inline]
pub fn packet_timestamp_us(packet: &[u8]) -> Result<u32, Vlp16Error> {
    if packet.len() != VLP16_PACKET_BYTES {
        return Err(Vlp16Error::InvalidLength(packet.len()));
    }
    Ok(u32::from_le_bytes([
        packet[1200],
        packet[1201],
        packet[1202],
        packet[1203],
    ]))
}

pub fn parse_vlp16_firings(
    packet: &[u8],
    calibration: &[LaserCalibration],
    timestamp_epoch_us: f64,
) -> Result<Vec<Firing>, Vlp16Error> {
    if packet.len() != VLP16_PACKET_BYTES {
        return Err(Vlp16Error::InvalidLength(packet.len()));
    }
    if calibration.len() != LASERS_PER_FIRING {
        return Err(Vlp16Error::InvalidCalibrationCount(calibration.len()));
    }

    let raw_ts = u32::from_le_bytes([packet[1200], packet[1201], packet[1202], packet[1203]]) as f64;
    let packet_time_us = timestamp_epoch_us + raw_ts;

    let mut block_azimuths = [0.0f64; BLOCK_COUNT];
    for (b, az) in block_azimuths.iter_mut().enumerate() {
        let off = b * BLOCK_BYTES;
        if packet[off] != 0xff || packet[off + 1] != 0xee {
            return Err(Vlp16Error::InvalidBlockFlag(b));
        }
        *az = u16::from_le_bytes([packet[off + 2], packet[off + 3]]) as f64 / 100.0;
    }

    let mut cos_v = [0.0f64; LASERS_PER_FIRING];
    let mut sin_v = [0.0f64; LASERS_PER_FIRING];
    for (i, c) in calibration.iter().enumerate() {
        let vr = c.vertical_degrees * (PI / 180.0);
        cos_v[i] = vr.cos();
        sin_v[i] = vr.sin();
    }

    let mut firings = Vec::with_capacity(BLOCK_COUNT * FIRINGS_PER_BLOCK);
    let mut previous_delta = 0.0f64;

    for b in 0..BLOCK_COUNT {
        let az = block_azimuths[b];
        let delta = if b + 1 < BLOCK_COUNT {
            let d = (block_azimuths[b + 1] - az + 360.0) % 360.0;
            if d < 10.0 {
                previous_delta = d;
            }
            d
        } else {
            previous_delta
        };

        let block_off = b * BLOCK_BYTES;
        for f in 0..FIRINGS_PER_BLOCK {
            let firing_az = (az + (delta * (f as f64)) / (FIRINGS_PER_BLOCK as f64)) % 360.0;
            let mut points = Vec::with_capacity(LASERS_PER_FIRING * 3);
            let mut intensities = Vec::with_capacity(LASERS_PER_FIRING);
            let mut timestamps_us = Vec::with_capacity(LASERS_PER_FIRING);

            for l in 0..LASERS_PER_FIRING {
                let ch = f * LASERS_PER_FIRING + l;
                let ch_off = block_off + 4 + ch * 3;
                let dist_raw = u16::from_le_bytes([packet[ch_off], packet[ch_off + 1]]);
                if dist_raw == 0 {
                    continue;
                }
                let cal = &calibration[l];
                let distance = (dist_raw as f64) * DISTANCE_SCALE_METERS + cal.distance_offset_meters;
                if distance <= 0.0 {
                    continue;
                }
                let az_rad = (firing_az + cal.rotational_degrees) * (PI / 180.0);
                let xy = distance * cos_v[l];
                // VLP-16 azimuth sweeps CW from above; negate Y to stay right-handed.
                points.push(xy * az_rad.cos());
                points.push(-xy * az_rad.sin());
                points.push(distance * sin_v[l] + cal.height_offset_meters);
                intensities.push(packet[ch_off + 2]);
                timestamps_us.push(
                    packet_time_us
                        + (b as f64) * BLOCK_INTERVAL_US
                        + (f as f64) * FIRING_INTERVAL_US
                        + (l as f64) * LASER_INTERVAL_US,
                );
            }

            firings.push(Firing {
                azimuth_degrees: firing_az,
                points,
                intensities,
                timestamps_us,
            });
        }
    }

    Ok(firings)
}

/// Assembles complete 360° VLP-16 spins (wrapping past 360->0), discarding the
/// first partial revolution and handling top-of-hour 3,600,000,000 µs rollovers.
pub struct SpinAssembler {
    calibration: Vec<LaserCalibration>,
    minimum_points: usize,
    synchronized: bool,
    previous_azimuth: Option<f64>,
    points: Vec<f64>,
    intensities: Vec<u8>,
    timestamps_us: Vec<f64>,
    timestamp_epoch_us: f64,
    previous_packet_ts_us: Option<u32>,
}

impl SpinAssembler {
    pub fn new(calibration: Vec<LaserCalibration>, minimum_points: usize) -> Result<Self, Vlp16Error> {
        if calibration.len() != LASERS_PER_FIRING {
            return Err(Vlp16Error::InvalidCalibrationCount(calibration.len()));
        }
        Ok(Self {
            calibration,
            minimum_points,
            synchronized: false,
            previous_azimuth: None,
            points: Vec::with_capacity(30_000 * 3),
            intensities: Vec::with_capacity(30_000),
            timestamps_us: Vec::with_capacity(30_000),
            timestamp_epoch_us: 0.0,
            previous_packet_ts_us: None,
        })
    }

    pub fn add_packet(&mut self, packet: &[u8]) -> Result<Vec<Spin>, Vlp16Error> {
        let raw_ts = packet_timestamp_us(packet)?;
        let mut epoch = self.timestamp_epoch_us;
        if let Some(prev) = self.previous_packet_ts_us {
            if (raw_ts as f64) + TOP_OF_HOUR_US / 2.0 < (prev as f64) {
                epoch += TOP_OF_HOUR_US;
            }
        }

        let firings = parse_vlp16_firings(packet, &self.calibration, epoch)?;
        self.timestamp_epoch_us = epoch;
        self.previous_packet_ts_us = Some(raw_ts);

        let mut completed = Vec::new();
        for firing in firings {
            let wrapped = self
                .previous_azimuth
                .is_some_and(|prev| firing.azimuth_degrees + 180.0 < prev);
            if wrapped {
                if self.synchronized {
                    if let Some(spin) = self.finish_spin() {
                        completed.push(spin);
                    }
                } else {
                    self.synchronized = true;
                    self.clear();
                }
            }
            if self.synchronized && !firing.intensities.is_empty() {
                self.points.extend_from_slice(&firing.points);
                self.intensities.extend_from_slice(&firing.intensities);
                self.timestamps_us.extend_from_slice(&firing.timestamps_us);
            }
            self.previous_azimuth = Some(firing.azimuth_degrees);
        }

        Ok(completed)
    }

    fn finish_spin(&mut self) -> Option<Spin> {
        let count = self.intensities.len();
        if count < self.minimum_points {
            self.clear();
            return None;
        }
        let points = std::mem::take(&mut self.points);
        let intensities = std::mem::take(&mut self.intensities);
        let ts_us = std::mem::take(&mut self.timestamps_us);
        self.points.reserve(count * 3);
        self.intensities.reserve(count);
        self.timestamps_us.reserve(count);

        let t0 = ts_us[0];
        let t_end = *ts_us.last().unwrap_or(&t0);
        let duration_us = (t_end - t0).max(0.0);
        let timestamps = if duration_us > 0.0 {
            ts_us.iter().map(|&t| (t - t0) / duration_us).collect()
        } else {
            vec![0.0; count]
        };

        Some(Spin {
            points,
            intensities,
            timestamps,
            timestamp_us: t0,
            duration_us,
        })
    }

    fn clear(&mut self) {
        self.points.clear();
        self.intensities.clear();
        self.timestamps_us.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synthetic_packet(start_az_deg: f64, step_deg: f64, ts_us: u32, dist_m: f64) -> [u8; VLP16_PACKET_BYTES] {
        let mut pkt = [0u8; VLP16_PACKET_BYTES];
        let dist_raw = (dist_m / DISTANCE_SCALE_METERS).round() as u16;
        for b in 0..BLOCK_COUNT {
            let off = b * BLOCK_BYTES;
            pkt[off] = 0xff;
            pkt[off + 1] = 0xee;
            let az = ((start_az_deg + (b as f64) * step_deg) % 360.0 * 100.0).round() as u16;
            pkt[off + 2..off + 4].copy_from_slice(&az.to_le_bytes());
            for ch in 0..32 {
                let co = off + 4 + ch * 3;
                pkt[co..co + 2].copy_from_slice(&dist_raw.to_le_bytes());
                pkt[co + 2] = 100;
            }
        }
        pkt[1200..1204].copy_from_slice(&ts_us.to_le_bytes());
        pkt
    }

    #[test]
    fn cw_chirality_negates_y_at_90_deg() {
        let cal = LaserCalibration::default_vlp16(false);
        let pkt = synthetic_packet(90.0, 0.2, 1000, 10.0);
        let firings = parse_vlp16_firings(&pkt, &cal, 0.0).unwrap();
        let x = firings[0].points[14 * 3];
        let y = firings[0].points[14 * 3 + 1];
        assert!(x.abs() < 1e-4, "expected x≈0 at 90°, got {x}");
        assert!(y < -9.99, "expected negative y (CW right-handed) at 90°, got {y}");
    }

    #[test]
    fn spin_assembler_discards_first_partial_and_handles_hour_wrap() {
        let cal = LaserCalibration::default_vlp16(false);
        let mut asm = SpinAssembler::new(cal, 100).unwrap();

        let mut spins = Vec::new();
        let mut az = 200.0;
        let mut ts: u32 = 3_599_900_000;
        for _ in 0..180 {
            let pkt = synthetic_packet(az, 0.5, ts, 5.0);
            spins.extend(asm.add_packet(&pkt).unwrap());
            az = (az + 6.0) % 360.0;
            ts = ts.wrapping_add(1330) % (TOP_OF_HOUR_US as u32);
        }
        assert!(spins.len() >= 2, "expected at least 2 complete spins");
        // Hour rollover occurs mid-spin 0, so spin 0 ends past TOP_OF_HOUR_US and spin 1 starts past it.
        assert!(spins[0].timestamp_us + spins[0].duration_us >= TOP_OF_HOUR_US);
        assert!(spins[1].timestamp_us >= TOP_OF_HOUR_US, "expected rollover-corrected timestamp on spin 1");
        assert!((spins[0].timestamps[0] - 0.0).abs() < 1e-9);
        assert!((spins[0].timestamps.last().unwrap() - 1.0).abs() < 1e-9);
    }
}
