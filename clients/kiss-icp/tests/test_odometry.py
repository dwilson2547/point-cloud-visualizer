import numpy as np

from kiss_icp.config import load_config
from kiss_icp.kiss_icp import KissICP


def test_kiss_icp_accepts_successive_synthetic_frames() -> None:
    rng = np.random.default_rng(42)
    frame = rng.uniform([-5.0, -5.0, -1.0], [5.0, 5.0, 3.0], size=(5_000, 3))
    timestamps = np.linspace(0.0, 1.0, frame.shape[0], endpoint=False)
    config = load_config(None)
    config.data.min_range = 0.0
    config.data.max_range = 20.0
    config.mapping.voxel_size = 0.2
    odometry = KissICP(config)

    odometry.register_frame(frame, timestamps)
    odometry.register_frame(frame - np.asarray([0.1, 0.0, 0.0]), timestamps)

    assert np.isfinite(odometry.last_pose).all()
    assert odometry.last_pose.shape == (4, 4)


def test_gravity_aligner_tracks_fast_tilt_with_gyro() -> None:
    import struct
    from pcv_kiss_icp.gravity import ACCEL_KIND, GYRO_KIND, GravityAligner

    aligner = GravityAligner(tau_ms=1500.0)
    recs = bytearray()
    # Warm up for 2.0s at 100 Hz with gravity along +z
    for i in range(201):
        recs += struct.pack("<BBHIfff", ACCEL_KIND, 0, i, i * 10_000, 0.0, 0.0, 9.81)
    # Then rotate 45 deg around +x over 0.2s (pi/4 rad in 0.2s = 5*pi/4 rad/s) without new accel
    dt_us = 10_000
    wx = (np.pi / 4.0) / 0.2
    for j in range(1, 21):
        ts = 200 * 10_000 + j * dt_us
        recs += struct.pack("<BBHIfff", GYRO_KIND, 0, j, ts, wx, 0.0, 0.0)
    aligner.add_records(bytes(recs))
    assert aligner.warm

    # A point along [0, 0, 1] in sensor frame should be rotated by ~45 deg when levelled
    pt = np.array([[0.0, 0.0, 1.0]], dtype=np.float64)
    levelled = aligner.align(pt)
    assert levelled is not None
    # After +45 deg sensor rotation around +x, sensor [0, 0, 1] points to
    # [0, -sin(45), cos(45)] in the world frame (19 gyro steps after seeding _last_gyro_ts).
    assert abs(levelled[0, 1]) > 0.65
    assert levelled[0, 1] < 0.0
    assert np.isclose(levelled[0, 2], np.cos(np.deg2rad(42.75)), atol=0.05)


def test_restore_gravity_tilt_bounds_roll_pitch_preserving_yaw() -> None:
    from pcv_kiss_icp.imu_prior import _restore_gravity_tilt, rodrigues

    yaw = np.deg2rad(60.0)
    r_yaw = rodrigues(np.array([0.0, 0.0, yaw]))
    r_tilt = rodrigues(np.array([np.deg2rad(20.0), 0.0, 0.0]))
    r = r_tilt @ r_yaw

    restored = _restore_gravity_tilt(r, decay=0.2, max_tilt_deg=3.0)
    tilt_deg = float(np.degrees(np.arccos(np.clip(restored[2, 2], -1.0, 1.0))))
    assert tilt_deg <= 3.0 + 1e-6
    restored_yaw = float(np.arctan2(restored[1, 0] - restored[0, 1], restored[0, 0] + restored[1, 1]))
    assert np.isclose(restored_yaw, yaw, atol=1e-4)


