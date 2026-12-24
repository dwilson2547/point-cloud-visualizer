use std::fs::File;
use std::io::{BufReader, Read};
use std::path::Path;

use anyhow::{anyhow, Context, Result};
use bytes::Bytes;
use pcv_proto::v2::{RawFrame, SensorSource};

const JOURNAL_MAGIC: u32 = 0x4a56_4350; // 'PCVJ'
const FRAME_MAGIC: u32 = 0x4656_4350;   // 'PCVF'
const RAW_FRAME_KIND_PACKET: u8 = 0x01;
const RAW_FRAME_KIND_IMU: u8 = 0x02;

#[derive(Debug)]
pub struct V1TimedFrame {
    pub wall_us: u64,
    pub source: SensorSource,
    pub payload: Bytes,
}

#[derive(Debug)]
pub struct V1JournalData {
    pub imu_offset_us: Option<f64>,
    pub frames: Vec<V1TimedFrame>,
}

/// Reads a v1 `.raw` capture journal (`a.raw` or `b.raw`) into unified `V1TimedFrame`s.
pub fn read_v1_raw(path: &Path, lidar_source: SensorSource) -> Result<V1JournalData> {
    let f = File::open(path).with_context(|| format!("opening {}", path.display()))?;
    let mut r = BufReader::with_capacity(1024 * 1024, f);

    let mut hdr = [0u8; 24];
    r.read_exact(&mut hdr)?;
    let magic = u32::from_le_bytes([hdr[0], hdr[1], hdr[2], hdr[3]]);
    if magic != JOURNAL_MAGIC {
        return Err(anyhow!("{}: bad magic 0x{magic:08x}", path.display()));
    }
    let json_len_hi = u16::from_le_bytes([hdr[6], hdr[7]]) as usize;
    let json_len_lo = u32::from_le_bytes([hdr[8], hdr[9], hdr[10], hdr[11]]) as usize;
    let json_len = (json_len_hi << 16) | json_len_lo;

    let mut json_buf = vec![0u8; json_len];
    r.read_exact(&mut json_buf)?;
    let header_val: serde_json::Value = serde_json::from_slice(&json_buf)?;
    let tagged = header_val
        .get("tagged")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let imu_offset_us = header_val
        .pointer("/create_raw_capture/imu/offset_us")
        .or_else(|| header_val.pointer("/create_raw_capture/imu/offsetUs"))
        .and_then(|v| v.as_f64());

    let mut frames = Vec::new();
    let mut fhdr = [0u8; 24];
    while r.read_exact(&mut fhdr).is_ok() {
        let fm = u32::from_le_bytes([fhdr[0], fhdr[1], fhdr[2], fhdr[3]]);
        if fm != FRAME_MAGIC {
            break; // torn tail
        }
        let plen = u32::from_le_bytes([fhdr[4], fhdr[5], fhdr[6], fhdr[7]]) as usize;
        let wall_us = u64::from_le_bytes([
            fhdr[8], fhdr[9], fhdr[10], fhdr[11], fhdr[12], fhdr[13], fhdr[14], fhdr[15],
        ]);
        let mut payload = vec![0u8; plen];
        if r.read_exact(&mut payload).is_err() {
            break; // torn tail
        }

        if tagged {
            if payload.is_empty() {
                continue;
            }
            match payload[0] {
                RAW_FRAME_KIND_PACKET => {
                    frames.push(V1TimedFrame {
                        wall_us,
                        source: lidar_source,
                        payload: Bytes::copy_from_slice(&payload[1..]),
                    });
                }
                RAW_FRAME_KIND_IMU => {
                    frames.push(V1TimedFrame {
                        wall_us,
                        source: SensorSource::Imu,
                        payload: Bytes::copy_from_slice(&payload[1..]),
                    });
                }
                _ => {}
            }
        } else {
            frames.push(V1TimedFrame {
                wall_us,
                source: lidar_source,
                payload: Bytes::from(payload),
            });
        }
    }

    reorder_lidar_frames(&mut frames);

    Ok(V1JournalData {
        imu_offset_us,
        frames,
    })
}

/// Repair out-of-order VLP-16 packets recorded by the v1 forwarder by sorting each
/// lidar's packets according to their internal 32-bit microsecond clock (unwrapping
/// 3600 s hourly rollovers) and mapping them back onto the sorted arrival-time slots.
fn reorder_lidar_frames(frames: &mut [V1TimedFrame]) {
    const HOUR_US: i64 = 3_600_000_000;
    const HALF_HOUR_US: i64 = HOUR_US / 2;

    let mut lidar_indices = Vec::new();
    let mut wall_slots = Vec::new();
    let mut keyed: Vec<(i64, usize, Bytes)> = Vec::new();

    // Find a reference sensor timestamp from the first valid VLP-16 packet.
    let mut prev_unwrapped: Option<i64> = None;

    for (idx, f) in frames.iter().enumerate() {
        if f.source == SensorSource::Imu || f.payload.len() < 1206 {
            continue;
        }
        let raw_ts = u32::from_le_bytes([
            f.payload[1200],
            f.payload[1201],
            f.payload[1202],
            f.payload[1203],
        ]) as i64;
        let unwrapped = match prev_unwrapped {
            None => raw_ts,
            Some(prev) => {
                let mut cand = (prev / HOUR_US) * HOUR_US + raw_ts;
                if cand - prev > HALF_HOUR_US {
                    cand -= HOUR_US;
                } else if prev - cand > HALF_HOUR_US {
                    cand += HOUR_US;
                }
                cand
            }
        };
        prev_unwrapped = Some(unwrapped);
        lidar_indices.push(idx);
        wall_slots.push(f.wall_us);
        keyed.push((unwrapped, idx, f.payload.clone()));
    }

    if keyed.len() <= 1 {
        return;
    }

    wall_slots.sort_unstable();
    keyed.sort_by_key(|(ts, orig_idx, _)| (*ts, *orig_idx));

    for ((&dst_idx, &slot_wall), (_, _, payload)) in
        lidar_indices.iter().zip(wall_slots.iter()).zip(keyed.into_iter())
    {
        frames[dst_idx].wall_us = slot_wall;
        frames[dst_idx].payload = payload;
    }
}

/// Merge `a.raw` + `b.raw` by `wall_us` and chunk into `batch_ms` `RawBatch`es.
pub fn build_batches_from_v1_dir(
    dir: &Path,
    capture_id: &str,
    batch_ms: u64,
    max_seconds: Option<f64>,
) -> Result<(Option<f64>, Vec<pcv_proto::v2::RawBatch>)> {
    let a = read_v1_raw(&dir.join("a.raw"), SensorSource::LidarA)?;
    let b = read_v1_raw(&dir.join("b.raw"), SensorSource::LidarB)?;
    let imu_offset = a.imu_offset_us.or(b.imu_offset_us);

    let mut all = Vec::with_capacity(a.frames.len() + b.frames.len());
    all.extend(a.frames);
    all.extend(b.frames);
    all.sort_by_key(|f| f.wall_us);

    if all.is_empty() {
        return Ok((imu_offset, Vec::new()));
    }
    let t0 = all[0].wall_us;
    let max_us = max_seconds.map(|s| t0 + (s * 1_000_000.0) as u64);
    let step_us = batch_ms * 1000;

    let mut batches = Vec::new();
    let mut seq = 0u64;
    let mut cur_start = all[0].wall_us;
    let mut cur_frames = Vec::new();

    for f in all {
        if let Some(lim) = max_us {
            if f.wall_us > lim {
                break;
            }
        }
        if f.wall_us >= cur_start + step_us && !cur_frames.is_empty() {
            batches.push(pcv_proto::v2::RawBatch {
                capture_id: capture_id.to_string(),
                batch_seq: seq,
                wall_start_us: cur_start,
                frames: std::mem::take(&mut cur_frames),
            });
            seq += 1;
            cur_start = f.wall_us;
        }
        let off = f.wall_us.saturating_sub(cur_start).min(u32::MAX as u64) as u32;
        cur_frames.push(RawFrame {
            source: f.source as i32,
            rx_offset_us: off,
            payload: f.payload,
        });
    }
    if !cur_frames.is_empty() {
        batches.push(pcv_proto::v2::RawBatch {
            capture_id: capture_id.to_string(),
            batch_seq: seq,
            wall_start_us: cur_start,
            frames: cur_frames,
        });
    }

    Ok((imu_offset, batches))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fake_vlp16_pkt(ts_us: u32) -> Bytes {
        let mut buf = vec![0u8; 1206];
        buf[1200..1204].copy_from_slice(&ts_us.to_le_bytes());
        Bytes::from(buf)
    }

    fn pkt_ts(f: &V1TimedFrame) -> u32 {
        u32::from_le_bytes([
            f.payload[1200],
            f.payload[1201],
            f.payload[1202],
            f.payload[1203],
        ])
    }

    #[test]
    fn reorders_shuffled_vlp16_packets_across_hourly_rollover() {
        let mut frames = vec![
            V1TimedFrame {
                wall_us: 1000,
                source: SensorSource::LidarB,
                payload: fake_vlp16_pkt(3_599_999_000),
            },
            V1TimedFrame {
                wall_us: 2000,
                source: SensorSource::LidarB,
                payload: fake_vlp16_pkt(1_000), // rolled over, arrived early
            },
            V1TimedFrame {
                wall_us: 3000,
                source: SensorSource::LidarB,
                payload: fake_vlp16_pkt(3_599_999_500), // arrived late
            },
        ];
        reorder_lidar_frames(&mut frames);
        let ts: Vec<u32> = frames.iter().map(pkt_ts).collect();
        let walls: Vec<u64> = frames.iter().map(|f| f.wall_us).collect();
        assert_eq!(ts, vec![3_599_999_000, 3_599_999_500, 1_000]);
        assert_eq!(walls, vec![1000, 2000, 3000]);
    }
}
