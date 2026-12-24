use std::collections::VecDeque;

use anyhow::Result;
use bytes::Bytes;
use pcv_head::body_filter::{remove_body, BodyCylinder, GravityEstimate, DEFAULT_BODY_CYLINDER, IMU_RECORD_BYTES};
use pcv_head::extrinsics::{ExtrinsicMatrix, RigExtrinsicsConfig};
use pcv_head::pairing::{merge_uncorrected, ImuClockOffset, LidarClocks, LidarId, LivePairer, SpinPair, TimedSpin};
use pcv_proto::v2::{PlacedCloud, RawBatch, SensorSource};
use pcv_vlp16::{packet_timestamp_us, LaserCalibration, SpinAssembler, DEFAULT_MINIMUM_POINTS};

use crate::rko_worker::{RkoWorker, RkoWorkerConfig};

const IMU_MODULUS_US: f64 = 4_294_967_296.0; // 2^32

pub struct PipelineOptions {
    pub extrinsics: RigExtrinsicsConfig,
    pub with_heights: bool,
    pub remove_body: bool,
    pub body_cylinder: BodyCylinder,
    pub explicit_imu_offset_us: Option<f64>,
    pub rko_cfg: RkoWorkerConfig,
}

#[derive(Debug, Default, Clone)]
pub struct PipelineStats {
    pub batches_processed: u64,
    pub spins_emitted: u64,
    pub spins_merged_ab: u64,
    pub spins_a_only: u64,
    pub spins_gated: u64,
    pub imu_missing_warnings: u64,
}

/// Unified dual-lidar + IMU -> RKO-LIO -> PlacedCloud pipeline.
/// Identical code path for live JetStream consumption and offline file replay.
pub struct MapperPipeline {
    capture_id: String,
    map_run_id: String,
    opts: PipelineOptions,
    a_from_b: ExtrinsicMatrix,
    asm_a: SpinAssembler,
    asm_b: SpinAssembler,
    clocks: LidarClocks,
    imu_clock: ImuClockOffset,
    pairer: LivePairer,
    gravity: GravityEstimate,
    pending_pairs: VecDeque<SpinPair>,
    pending_imu_bytes: Vec<u8>,
    newest_imu_ts_us: Option<u32>,
    resolved_imu_offset_us: Option<f64>,
    worker: Option<RkoWorker>,
    spin_seq: u64,
    pub stats: PipelineStats,
}

impl MapperPipeline {
    pub fn new(capture_id: String, map_run_id: String, opts: PipelineOptions) -> Result<Self> {
        let cal_a = LaserCalibration::default_vlp16(opts.with_heights);
        let cal_b = LaserCalibration::default_vlp16(opts.with_heights);
        let a_from_b = ExtrinsicMatrix::from_extrinsics(&opts.extrinsics.a_from_b);
        let resolved_imu_offset_us = opts.explicit_imu_offset_us;

        Ok(Self {
            capture_id,
            map_run_id,
            opts,
            a_from_b,
            asm_a: SpinAssembler::new(cal_a, DEFAULT_MINIMUM_POINTS)?,
            asm_b: SpinAssembler::new(cal_b, DEFAULT_MINIMUM_POINTS)?,
            clocks: LidarClocks::new(),
            imu_clock: ImuClockOffset::new(8),
            pairer: LivePairer::new(),
            gravity: GravityEstimate::default(),
            pending_pairs: VecDeque::new(),
            pending_imu_bytes: Vec::with_capacity(64 * 1024),
            newest_imu_ts_us: None,
            resolved_imu_offset_us,
            worker: None,
            spin_seq: 0,
            stats: PipelineStats::default(),
        })
    }

    pub fn set_explicit_imu_offset_us(&mut self, offset_us: f64) {
        if self.resolved_imu_offset_us.is_none() {
            self.resolved_imu_offset_us = Some(offset_us);
        }
    }

    /// Feed one `RawBatch` and return any newly placed clouds.
    pub fn feed_batch(&mut self, batch: &RawBatch) -> Result<Vec<PlacedCloud>> {
        self.stats.batches_processed += 1;
        let base_us = batch.wall_start_us as i64;
        let mut latest_ms: i64 = base_us / 1000;

        for frame in &batch.frames {
            let rx_us = base_us + (frame.rx_offset_us as i64);
            latest_ms = latest_ms.max(rx_us / 1000);

            match SensorSource::try_from(frame.source) {
                Ok(SensorSource::LidarA) => {
                    let corr_us = (rx_us - self.opts.extrinsics.lidar_a_time_offset_us) as f64;
                    if let Ok(pkt_ts) = packet_timestamp_us(&frame.payload) {
                        self.clocks.add(LidarId::A, corr_us, pkt_ts as f64);
                        self.imu_clock.add_lidar_a(corr_us, pkt_ts as f64);
                    }
                    if let Ok(spins) = self.asm_a.add_packet(&frame.payload) {
                        for spin in spins {
                            self.pairer.add_a(TimedSpin { spin, arrival_us: corr_us });
                        }
                    }
                }
                Ok(SensorSource::LidarB) => {
                    let corr_us = (rx_us - self.opts.extrinsics.lidar_b_time_offset_us) as f64;
                    if let Ok(pkt_ts) = packet_timestamp_us(&frame.payload) {
                        if self.clocks.add(LidarId::B, corr_us, pkt_ts as f64) {
                            tracing::warn!("lidar B clock restarted; clearing stale B spins");
                            self.pairer.forget_b();
                        }
                    }
                    self.pairer.heard_b(latest_ms);
                    if let Ok(spins) = self.asm_b.add_packet(&frame.payload) {
                        for spin in spins {
                            self.pairer.add_b(TimedSpin { spin, arrival_us: corr_us });
                        }
                    }
                }
                Ok(SensorSource::Imu) => {
                    let corr_us = (rx_us - self.opts.extrinsics.imu_time_offset_us) as f64;
                    self.ingest_imu_bytes(&frame.payload, corr_us)?;
                }
                _ => {}
            }
        }

        self.collect_ready_pairs(latest_ms, false);
        self.drain_pending_pairs(false)
    }

    /// Flush all remaining buffered pairs at capture end.
    pub fn finish(&mut self) -> Result<Vec<PlacedCloud>> {
        self.collect_ready_pairs(i64::MAX / 4, true);
        self.drain_pending_pairs(true)
    }

    fn ingest_imu_bytes(&mut self, data: &[u8], corr_us: f64) -> Result<()> {
        let usable = (data.len() / IMU_RECORD_BYTES) * IMU_RECORD_BYTES;
        if usable == 0 {
            return Ok(());
        }
        let slice = &data[..usable];
        self.gravity.add(slice);

        // Extract newest 32-bit IMU timestamp for lead gating + clock offset solver.
        for rec in slice.chunks_exact(IMU_RECORD_BYTES) {
            let ts = u32::from_le_bytes([rec[4], rec[5], rec[6], rec[7]]);
            self.newest_imu_ts_us = Some(ts);
            self.imu_clock.add_imu(corr_us, ts as f64);
        }

        if let Some(worker) = &mut self.worker {
            worker.send_imu(slice)?;
        } else {
            self.pending_imu_bytes.extend_from_slice(slice);
        }
        Ok(())
    }

    fn collect_ready_pairs(&mut self, now_ms: i64, no_more: bool) {
        let diff = self.clocks.difference_us();
        while let Some(pair) = self.pairer.next(diff, now_ms, no_more) {
            self.pending_pairs.push_back(pair);
        }
    }

    fn ensure_worker(&mut self) -> Result<Option<f64>> {
        if self.resolved_imu_offset_us.is_none() {
            if let Some(est) = self.imu_clock.offset_us() {
                tracing::info!(imu_offset_us = est, "solved online IMU<->LidarA clock offset");
                self.resolved_imu_offset_us = Some(est);
            }
        }
        let Some(offset_us) = self.resolved_imu_offset_us else {
            return Ok(None);
        };
        if self.worker.is_none() {
            let mut w = RkoWorker::spawn_and_init(&self.opts.rko_cfg, offset_us)?;
            if !self.pending_imu_bytes.is_empty() {
                w.send_imu(&self.pending_imu_bytes)?;
                self.pending_imu_bytes.clear();
            }
            self.worker = Some(w);
        }
        Ok(Some(offset_us))
    }

    fn imu_reaches(&self, target_imu_us: f64) -> bool {
        let Some(newest) = self.newest_imu_ts_us else {
            return false;
        };
        let ahead = ((newest as f64) - target_imu_us).rem_euclid(IMU_MODULUS_US);
        ahead < IMU_MODULUS_US / 2.0
    }

    fn drain_pending_pairs(&mut self, flush_all: bool) -> Result<Vec<PlacedCloud>> {
        let mut out = Vec::new();
        let Some(offset_us) = self.ensure_worker()? else {
            if self.pending_pairs.len() >= 15 {
                self.stats.imu_missing_warnings += 1;
                if self.stats.imu_missing_warnings <= 5
                    || self.stats.imu_missing_warnings % 50 == 0
                {
                    tracing::warn!(
                        capture_id = %self.capture_id,
                        pending_spins = self.pending_pairs.len(),
                        warnings = self.stats.imu_missing_warnings,
                        "IMU_MISSING: no IMU data received yet — odometry has not started"
                    );
                }
            }
            return Ok(out);
        };

        while let Some(front) = self.pending_pairs.front() {
            let end_a_us = front.a.spin.timestamp_us
                + front
                    .a
                    .spin
                    .duration_us
                    .max(front.b.as_ref().map_or(0.0, |b| front.lag_us + b.spin.duration_us));
            let target_imu_us = end_a_us + offset_us;

            // Wait until IMU records cover the end of this spin, unless flushing at EOF
            // or the backlog exceeds 15 spins (~1.5s, meaning IMU has stalled).
            if !flush_all && !self.imu_reaches(target_imu_us) && self.pending_pairs.len() < 15 {
                break;
            }
            if !self.imu_reaches(target_imu_us) && !flush_all {
                self.stats.imu_missing_warnings += 1;
                if self.stats.imu_missing_warnings <= 5 || self.stats.imu_missing_warnings % 50 == 0 {
                    tracing::warn!(
                        capture_id = %self.capture_id,
                        warnings = self.stats.imu_missing_warnings,
                        "IMU_MISSING: IMU feed lagging >1.5s behind lidar spins"
                    );
                }
            }

            let pair = self.pending_pairs.pop_front().unwrap();
            let merged = merge_uncorrected(&pair, &self.a_from_b, self.opts.extrinsics.a_from_imu_xyzw);
            if merged.has_b {
                self.stats.spins_merged_ab += 1;
            } else {
                self.stats.spins_a_only += 1;
            }

            let (pts, _ints, ts) = if self.opts.remove_body {
                if let Some(up) = self.gravity.up() {
                    let (p, i, t, _) = remove_body(
                        &merged.points,
                        &merged.intensities,
                        &merged.timestamps,
                        up,
                        &self.opts.body_cylinder,
                    );
                    (p, i, t)
                } else {
                    (merged.points, merged.intensities, merged.timestamps)
                }
            } else {
                (merged.points, merged.intensities, merged.timestamps)
            };

            let worker = self.worker.as_mut().unwrap();
            let res = worker.register_spin(&pts, &ts, merged.t0_us, merged.duration_us)?;

            let seq = self.spin_seq;
            self.spin_seq += 1;

            if res.gated || res.deskewed_xyz_f32.is_empty() {
                self.stats.spins_gated += 1;
                continue;
            }

            let n_pts = res.deskewed_xyz_f32.len() / 3;
            let max_r = res
                .deskewed_xyz_f32
                .chunks_exact(3)
                .map(|c| (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt())
                .fold(1.0_f32, f32::max);
            let mut xyzi = Vec::with_capacity(n_pts * 16);
            for chunk in res.deskewed_xyz_f32.chunks_exact(3) {
                let r = (chunk[0] * chunk[0] + chunk[1] * chunk[1] + chunk[2] * chunk[2]).sqrt();
                let shade = (255.0 * (1.0 - r / max_r)).clamp(48.0, 220.0);
                xyzi.extend_from_slice(&chunk[0].to_le_bytes());
                xyzi.extend_from_slice(&chunk[1].to_le_bytes());
                xyzi.extend_from_slice(&chunk[2].to_le_bytes());
                xyzi.extend_from_slice(&shade.to_le_bytes());
            }

            self.stats.spins_emitted += 1;
            out.push(PlacedCloud {
                capture_id: self.capture_id.clone(),
                spin_seq: seq,
                timestamp_us: (merged.t0_us + merged.duration_us).max(0.0) as u64,
                pose_t: res.translation_m.to_vec(),
                pose_q: res.rotation_xyzw.to_vec(),
                point_count: n_pts as u32,
                points_xyzi_f32le: Bytes::from(xyzi),
                map_run_id: self.map_run_id.clone(),
            });
        }

        Ok(out)
    }
}

pub fn default_body_cylinder() -> BodyCylinder {
    DEFAULT_BODY_CYLINDER
}
