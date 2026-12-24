pub mod body_filter;
pub mod extrinsics;
pub mod pairing;

#[cfg(test)]
mod tests {
    use super::body_filter::{remove_body, DEFAULT_BODY_CYLINDER};
    use super::extrinsics::{measured_dual_head_ab, nominal_a_from_imu_xyzw, ExtrinsicMatrix};
    use super::pairing::{merge_uncorrected, LidarClocks, LidarId, LivePairer, TimedSpin};
    use pcv_vlp16::Spin;

    #[test]
    fn lidar_clocks_converges_on_known_offset() {
        let mut clocks = LidarClocks::new();
        let true_diff = 123_456.0; // B clock - A clock
        for s in 0..20 {
            let at_us = (s as f64) * 250_000.0 + 10_000.0;
            let ts_a = at_us % 3_600_000_000.0;
            let ts_b = (ts_a + true_diff) % 3_600_000_000.0;
            assert!(!clocks.add(LidarId::A, at_us, ts_a));
            assert!(!clocks.add(LidarId::B, at_us + 500.0, ts_b));
        }
        let est = clocks.difference_us().expect("should converge after 20 slices");
        assert!((est - true_diff).abs() < 1000.0, "expected ~{true_diff}, got {est}");
    }

    #[test]
    fn live_pairer_and_merge_combines_a_and_b() {
        let mut pairer = LivePairer::new();
        let spin_a = Spin {
            points: vec![1.0, 0.0, 0.0],
            intensities: vec![100],
            timestamps: vec![0.0],
            timestamp_us: 1_000_000.0,
            duration_us: 100_000.0,
        };
        let spin_b = Spin {
            points: vec![0.0, 1.0, 0.0],
            intensities: vec![120],
            timestamps: vec![0.5],
            timestamp_us: 1_020_000.0,
            duration_us: 100_000.0,
        };
        pairer.heard_b(1000);
        pairer.add_a(TimedSpin { spin: spin_a, arrival_us: 1_100_000.0 });
        pairer.add_b(TimedSpin { spin: spin_b, arrival_us: 1_120_000.0 });

        let pair = pairer.next(Some(0.0), 1000, true).expect("pair ready");
        assert!(pair.b.is_some());
        assert!((pair.lag_us - 20_000.0).abs() < 1e-6);

        let merged = merge_uncorrected(
            &pair,
            &ExtrinsicMatrix::from_extrinsics(&measured_dual_head_ab()),
            nominal_a_from_imu_xyzw(),
        );
        assert_eq!(merged.timestamps.len(), 2);
        assert!(merged.has_b);
    }

    #[test]
    fn body_filter_drops_point_inside_operator_cylinder() {
        let pts = vec![
            -0.42, 0.46, 0.0, // right on operator axis -> drop
            5.0, 0.0, 0.0,    // 5m away -> keep
        ];
        let ints = vec![50, 80];
        let ts = vec![0.0, 1.0];
        let (out_pts, out_int, out_ts, removed) =
            remove_body(&pts, &ints, &ts, [0.0, 0.0, 1.0], &DEFAULT_BODY_CYLINDER);
        assert_eq!(removed, 1);
        assert_eq!(out_int, vec![80]);
        assert_eq!(out_ts, vec![1.0]);
        assert_eq!(out_pts, vec![5.0, 0.0, 0.0]);
    }
}
