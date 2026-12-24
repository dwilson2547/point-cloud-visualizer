use std::collections::{BTreeMap, VecDeque};

use pcv_vlp16::{Spin, TOP_OF_HOUR_US};

use crate::extrinsics::{conjugate_quaternion, ExtrinsicMatrix, Quaternion};

const SLICE_US: i64 = 250_000;
const MINIMUM_SLICES: usize = 12;
const KEPT_SLICES: usize = 240; // 1 minute
const DRIFT_US: f64 = 20_000.0;
const CLOCK_JUMP_US: f64 = 5_000_000.0;
pub const MAX_PAIR_LAG_SPINS: f64 = 0.6;
const B_SILENT_MS: i64 = 1_500;
const MAX_WAITING_SPINS: usize = 20;
const MAX_KEPT_B_SPINS: usize = 120;
const NOMINAL_PERIOD_US: f64 = 100_000.0; // 600 rpm

const IMU_MODULUS_US: f64 = 4_294_967_296.0; // 2^32

#[inline]
pub fn within_half_hour(us: f64) -> f64 {
    us - (us / TOP_OF_HOUR_US).round() * TOP_OF_HOUR_US
}

#[inline]
pub fn within_half_u32(us: f64) -> f64 {
    us - (us / IMU_MODULUS_US).round() * IMU_MODULUS_US
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LidarId {
    A,
    B,
}

#[derive(Debug, Clone, Copy)]
struct PacketClock {
    at_us: f64,
    clock_us: f64,
}

pub fn lidar_restarted(last_at_us: f64, last_clock_us: f64, next_at_us: f64, next_clock_us: f64) -> bool {
    if last_clock_us - next_clock_us <= CLOCK_JUMP_US {
        return false;
    }
    let elapsed_if_wrapped = next_clock_us + TOP_OF_HOUR_US - last_clock_us;
    elapsed_if_wrapped > (next_at_us - last_at_us) + CLOCK_JUMP_US
}

#[derive(Default)]
struct SlicePair {
    a: Option<f64>,
    b: Option<f64>,
}

/// Online estimator of B's lidar clock minus A's lidar clock (mod 1 hour),
/// faithful to `src/live-pairing.ts::LidarClocks`.
pub struct LidarClocks {
    last_a: Option<PacketClock>,
    last_b: Option<PacketClock>,
    ref_a: Option<f64>,
    ref_b: Option<f64>,
    slices: BTreeMap<i64, SlicePair>,
    known: Option<(f64, f64)>, // (difference_us, delay_us) relative to refs
    checked_slice: Option<i64>,
}

impl Default for LidarClocks {
    fn default() -> Self {
        Self::new()
    }
}

impl LidarClocks {
    pub fn new() -> Self {
        Self {
            last_a: None,
            last_b: None,
            ref_a: None,
            ref_b: None,
            slices: BTreeMap::new(),
            known: None,
            checked_slice: None,
        }
    }

    /// Returns `true` if this lidar restarted (caller should forget stale B spins).
    pub fn add(&mut self, lidar: LidarId, at_us: f64, clock_us: f64) -> bool {
        let last = match lidar {
            LidarId::A => self.last_a,
            LidarId::B => self.last_b,
        };
        let restarted = last.is_some_and(|l| lidar_restarted(l.at_us, l.clock_us, at_us, clock_us));
        if restarted {
            self.forget();
        }
        let pkt = PacketClock { at_us, clock_us };
        match lidar {
            LidarId::A => self.last_a = Some(pkt),
            LidarId::B => self.last_b = Some(pkt),
        }

        let reference = match lidar {
            LidarId::A => *self.ref_a.get_or_insert(at_us - clock_us),
            LidarId::B => *self.ref_b.get_or_insert(at_us - clock_us),
        };
        let delay_us = within_half_hour(at_us - clock_us - reference);
        let key = (at_us / (SLICE_US as f64)).floor() as i64;
        let entry = self.slices.entry(key).or_default();
        match lidar {
            LidarId::A => entry.a = Some(entry.a.map_or(delay_us, |v| v.min(delay_us))),
            LidarId::B => entry.b = Some(entry.b.map_or(delay_us, |v| v.min(delay_us))),
        }
        while self.slices.len() > KEPT_SLICES {
            self.slices.pop_first();
        }
        restarted
    }

    pub fn difference_us(&mut self) -> Option<f64> {
        let newest = *self.slices.keys().next_back()?;
        if self.checked_slice != Some(newest) {
            self.checked_slice = Some(newest);
            self.measure(newest);
        }
        let (diff, _) = self.known?;
        Some(within_half_hour(self.ref_a? - self.ref_b? + diff))
    }

    fn measure(&mut self, newest: i64) {
        let mut pairs: Vec<(f64, f64)> = Vec::new();
        for (&k, s) in &self.slices {
            if k != newest {
                if let (Some(a), Some(b)) = (s.a, s.b) {
                    pairs.push((a - b, a + b));
                }
            }
        }
        let mut use_list = pairs.clone();
        if let Some((diff, prev_delay)) = self.known {
            let agreeing: Vec<(f64, f64)> = pairs
                .iter()
                .copied()
                .filter(|(d, _)| (d - diff).abs() <= DRIFT_US)
                .collect();
            let shortest_agree = agreeing
                .iter()
                .map(|(_, dl)| *dl)
                .fold(f64::INFINITY, f64::min);
            let delay_us = prev_delay.min(shortest_agree);
            self.known = Some((diff, delay_us));
            let quicker: Vec<(f64, f64)> = pairs
                .iter()
                .copied()
                .filter(|(_, dl)| *dl < delay_us - DRIFT_US)
                .collect();
            if quicker.len() >= MINIMUM_SLICES {
                use_list = quicker;
            } else {
                use_list = agreeing;
            }
        }
        if use_list.len() < MINIMUM_SLICES {
            return;
        }
        let mut diffs: Vec<f64> = use_list.iter().map(|(d, _)| *d).collect();
        diffs.sort_by(|a, b| a.total_cmp(b));
        let med = diffs[diffs.len() / 2];
        let shortest = pairs
            .iter()
            .filter(|(d, _)| (d - med).abs() <= DRIFT_US)
            .map(|(_, dl)| *dl)
            .fold(f64::INFINITY, f64::min);
        self.known = Some((med, shortest));
    }

    fn forget(&mut self) {
        self.ref_a = None;
        self.ref_b = None;
        self.slices.clear();
        self.known = None;
        self.checked_slice = None;
    }
}

/// Online estimator of `imu_offset_us = imu_clock_us - lidar_a_clock_us` using
/// the same 250 ms minimum-delay slice algorithm as `LidarClocks`.
pub struct ImuClockOffset {
    ref_a: Option<f64>,
    ref_i: Option<f64>,
    slices: BTreeMap<i64, SlicePair>,
    known_offset_us: Option<f64>,
    min_slices: usize,
}

impl ImuClockOffset {
    pub fn new(min_slices: usize) -> Self {
        Self {
            ref_a: None,
            ref_i: None,
            slices: BTreeMap::new(),
            known_offset_us: None,
            min_slices: min_slices.max(2),
        }
    }

    pub fn add_lidar_a(&mut self, at_us: f64, lidar_ts_us: f64) {
        let r = *self.ref_a.get_or_insert(at_us - lidar_ts_us);
        let delay = within_half_hour(at_us - lidar_ts_us - r);
        let key = (at_us / (SLICE_US as f64)).floor() as i64;
        let entry = self.slices.entry(key).or_default();
        entry.a = Some(entry.a.map_or(delay, |v| v.min(delay)));
        while self.slices.len() > KEPT_SLICES {
            self.slices.pop_first();
        }
    }

    pub fn add_imu(&mut self, at_us: f64, imu_ts_us: f64) {
        let r = *self.ref_i.get_or_insert(at_us - imu_ts_us);
        let delay = within_half_u32(at_us - imu_ts_us - r);
        let key = (at_us / (SLICE_US as f64)).floor() as i64;
        let entry = self.slices.entry(key).or_default();
        entry.b = Some(entry.b.map_or(delay, |v| v.min(delay)));
        while self.slices.len() > KEPT_SLICES {
            self.slices.pop_first();
        }
    }

    /// Returns `imu_ts - lidar_a_ts` (µs) once enough slices have been seen.
    pub fn offset_us(&mut self) -> Option<f64> {
        if let Some(v) = self.known_offset_us {
            return Some(v);
        }
        let newest = *self.slices.keys().next_back()?;
        let mut diffs = Vec::new();
        for (&k, s) in &self.slices {
            if k != newest {
                if let (Some(a), Some(i)) = (s.a, s.b) {
                    // delay_a - delay_i = (at - ts_a) - (at - ts_i) = ts_i - ts_a
                    diffs.push(a - i);
                }
            }
        }
        if diffs.len() < self.min_slices {
            return None;
        }
        diffs.sort_by(|a, b| a.total_cmp(b));
        let med = diffs[diffs.len() / 2];
        let off = (self.ref_a? - self.ref_i?) + med;
        self.known_offset_us = Some(off);
        Some(off)
    }
}

#[derive(Debug, Clone)]
pub struct TimedSpin {
    pub spin: Spin,
    pub arrival_us: f64,
}

#[derive(Debug, Clone)]
pub struct SpinPair {
    pub a: TimedSpin,
    pub b: Option<TimedSpin>,
    pub lag_us: f64,
}

fn pair_lag_us(a: &TimedSpin, b: &TimedSpin, clock_diff_us: f64) -> f64 {
    within_half_hour(b.spin.timestamp_us - clock_diff_us - a.spin.timestamp_us)
}

/// Streaming A/B spin pairer, faithful to `src/live-pairing.ts::LivePairer`.
pub struct LivePairer {
    a: VecDeque<TimedSpin>,
    b: VecDeque<TimedSpin>,
    b_heard_ms: i64,
    last_start_us: Option<f64>,
    periods_us: VecDeque<f64>,
}

impl Default for LivePairer {
    fn default() -> Self {
        Self::new()
    }
}

impl LivePairer {
    pub fn new() -> Self {
        Self {
            a: VecDeque::new(),
            b: VecDeque::new(),
            b_heard_ms: i64::MIN / 2,
            last_start_us: None,
            periods_us: VecDeque::new(),
        }
    }

    pub fn add_a(&mut self, spin: TimedSpin) {
        if let Some(last) = self.last_start_us {
            let p = spin.spin.timestamp_us - last;
            if p > 0.0 && p < 1_000_000.0 {
                self.periods_us.push_back(p);
                if self.periods_us.len() > 9 {
                    self.periods_us.pop_front();
                }
            }
        }
        self.last_start_us = Some(spin.spin.timestamp_us);
        self.a.push_back(spin);
    }

    pub fn add_b(&mut self, spin: TimedSpin) {
        self.b.push_back(spin);
        if self.b.len() > MAX_KEPT_B_SPINS {
            self.b.pop_front();
        }
    }

    pub fn heard_b(&mut self, now_ms: i64) {
        self.b_heard_ms = now_ms;
    }

    pub fn forget_b(&mut self) {
        self.b.clear();
    }

    pub fn waiting(&self) -> usize {
        self.a.len()
    }

    pub fn next(&mut self, clock_diff_us: Option<f64>, now_ms: i64, no_more: bool) -> Option<SpinPair> {
        let a_ref = self.a.front()?;
        let Some(diff) = clock_diff_us else {
            let a = self.a.pop_front().unwrap();
            return Some(SpinPair { a, b: None, lag_us: 0.0 });
        };

        let limit_us = MAX_PAIR_LAG_SPINS * self.period_us();
        while let Some(b0) = self.b.front() {
            if pair_lag_us(a_ref, b0, diff) < -limit_us {
                self.b.pop_front();
            } else {
                break;
            }
        }

        let mut best_idx: Option<usize> = None;
        let mut best_lag_us = limit_us;
        let mut certain = false;
        for (k, b_spin) in self.b.iter().enumerate() {
            let lag = pair_lag_us(a_ref, b_spin, diff);
            if lag.abs() <= best_lag_us.abs() {
                best_idx = Some(k);
                best_lag_us = lag;
            }
            if lag >= 0.0 {
                certain = true;
                break;
            }
        }

        let b_is_coming = (now_ms - self.b_heard_ms) < B_SILENT_MS && self.a.len() <= MAX_WAITING_SPINS;
        if !certain && b_is_coming && !no_more {
            return None;
        }

        let a = self.a.pop_front().unwrap();
        let Some(idx) = best_idx else {
            return Some(SpinPair { a, b: None, lag_us: 0.0 });
        };
        let mut chosen = None;
        for _ in 0..=idx {
            chosen = self.b.pop_front();
        }
        Some(SpinPair {
            a,
            b: chosen,
            lag_us: best_lag_us,
        })
    }

    fn period_us(&self) -> f64 {
        if self.periods_us.is_empty() {
            return NOMINAL_PERIOD_US;
        }
        let mut sorted: Vec<f64> = self.periods_us.iter().copied().collect();
        sorted.sort_by(|a, b| a.total_cmp(b));
        sorted[sorted.len() / 2]
    }
}

#[derive(Debug, Clone)]
pub struct MergedCloud {
    /// Interleaved [x, y, z, ...] in IMU axes, origin at Lidar A (uncorrected for RKO-LIO).
    pub points: Vec<f64>,
    pub intensities: Vec<u8>,
    /// Normalized 0..1 across `[t0_us, t0_us + duration_us]`.
    pub timestamps: Vec<f64>,
    pub t0_us: f64,
    pub duration_us: f64,
    pub has_b: bool,
}

/// Exact port of `scripts/rko-walk.ts::mergeUncorrected`:
/// Transforms B into A's frame via `a_from_b`, then rotates the merged cloud into
/// IMU axes via `conj(a_from_imu)` (origin stays at Lidar A), with per-point
/// timestamps normalized over the combined spin span.
pub fn merge_uncorrected(
    pair: &SpinPair,
    a_from_b: &ExtrinsicMatrix,
    a_from_imu_xyzw: Quaternion,
) -> MergedCloud {
    let start_us = 0.0f64.min(pair.lag_us);
    let end_us = pair
        .a
        .spin
        .duration_us
        .max(pair.b.as_ref().map_or(0.0, |b| pair.lag_us + b.spin.duration_us));
    let span_us = (end_us - start_us).max(1.0);

    let n_a = pair.a.spin.point_count();
    let n_b = pair.b.as_ref().map_or(0, |b| b.spin.point_count());
    let total = n_a + n_b;

    let imu_from_a = ExtrinsicMatrix::from_rotation_only(conjugate_quaternion(a_from_imu_xyzw));

    let mut points = Vec::with_capacity(total * 3);
    let mut intensities = Vec::with_capacity(total);
    let mut timestamps = Vec::with_capacity(total);

    for i in 0..n_a {
        let p = imu_from_a.transform_point(
            pair.a.spin.points[3 * i],
            pair.a.spin.points[3 * i + 1],
            pair.a.spin.points[3 * i + 2],
        );
        points.extend_from_slice(&p);
        intensities.push(pair.a.spin.intensities[i]);
        timestamps.push((pair.a.spin.timestamps[i] * pair.a.spin.duration_us - start_us) / span_us);
    }

    if let Some(b) = &pair.b {
        for i in 0..n_b {
            let p_a = a_from_b.transform_point(
                b.spin.points[3 * i],
                b.spin.points[3 * i + 1],
                b.spin.points[3 * i + 2],
            );
            let p_imu = imu_from_a.transform_point(p_a[0], p_a[1], p_a[2]);
            points.extend_from_slice(&p_imu);
            intensities.push(b.spin.intensities[i]);
            timestamps.push((pair.lag_us + b.spin.timestamps[i] * b.spin.duration_us - start_us) / span_us);
        }
    }

    MergedCloud {
        points,
        intensities,
        timestamps,
        t0_us: pair.a.spin.timestamp_us + start_us,
        duration_us: span_us,
        has_b: pair.b.is_some(),
    }
}
