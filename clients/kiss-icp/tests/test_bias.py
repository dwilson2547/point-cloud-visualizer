import os
import subprocess
import sys
import json

import numpy as np
import pytest

import pcv_kiss_icp

from pcv_kiss_icp.bias import GyroBiasEstimator
from pcv_kiss_icp.deskew import GyroDeskewer, IMU_RECORD_BYTES

WORKER_CWD = os.path.dirname(os.path.dirname(os.path.abspath(pcv_kiss_icp.__file__)))

HZ = 200.0
DT = 1.0 / HZ
RECORD_DTYPE = np.dtype(
    [
        ("kind", "u1"),
        ("flags", "u1"),
        ("seq", "<u2"),
        ("ts_us", "<u4"),
        ("x", "<f4"),
        ("y", "<f4"),
        ("z", "<f4"),
    ]
)


def gyro_records(rates_xyz, t0_us=0, dt=DT):
    """Wire gyro records: rates_xyz is a (3, n) sequence of per-axis samples."""
    rates = np.asarray(rates_xyz, dtype=np.float64)
    if rates.ndim == 1:
        rates = rates[:, None] * np.ones((1, 1))
    n = rates.shape[1]
    t = t0_us + np.arange(n) * int(dt * 1e6)
    records = np.zeros(n, dtype=RECORD_DTYPE)
    records["kind"] = 2
    records["seq"] = np.arange(n) % 65536
    records["ts_us"] = t.astype("<u4")
    for i, ax in enumerate("xyz"):
        records[ax] = rates[i]
    return records


def feed(deskewer, records, chunk=100):
    for i in range(0, len(records), chunk):
        deskewer.add_records(records[i : i + chunk].tobytes())


def test_zupt_converges_on_parked_records():
    rng = np.random.default_rng(7)
    truth = np.array([0.0026, -0.0010, 0.00196])  # rad/s, the measured rig bias
    n = int(40_000)  # 200 s of samples
    noise = rng.normal(0.0, 0.003, size=(n, 3))
    rates = truth[None, :] + noise
    est = GyroBiasEstimator(tau_s=10.0)
    times = np.arange(n) * (DT * 1e6)
    # feed in batches like add_records does
    for i in range(0, n, 500):
        est.add_samples(times[i : i + 500], rates[i : i + 500])
    assert est.observations > 10
    assert np.allclose(est.bias, truth, atol=2e-4), est.bias


def test_moving_records_do_not_update_bias():
    est = GyroBiasEstimator()
    n = 6000  # 30 s
    times = np.arange(n) * (DT * 1e6)
    rates = np.zeros((n, 3))
    rates[:, 2] = 0.5  # turning hard: way over the stationary threshold
    for i in range(0, n, 500):
        est.add_samples(times[i : i + 500], rates[i : i + 500])
    assert est.observations == 0
    assert np.all(est.bias == 0.0)


def test_slow_sweep_with_gait_wobble_does_not_update_bias():
    # Mean below the motion threshold (a slow deliberate sweep) but std above
    # its threshold (gait wobble): the composed gate must reject it — the
    # 2026-12-15 journal's single mean-passing walking window failed exactly
    # this way.
    rng = np.random.default_rng(11)
    n = 6000
    times = np.arange(n) * (DT * 1e6)
    rates = np.zeros((n, 3))
    rates[:, 2] = 0.004  # slow sweep, under the 0.01 mean threshold
    rates[:, 0] = rng.normal(0.0, 0.15, size=n)  # gait wobble on x
    est = GyroBiasEstimator()
    for i in range(0, n, 500):
        est.add_samples(times[i : i + 500], rates[i : i + 500])
    assert est.observations == 0
    assert np.all(est.bias == 0.0)


def test_windows_do_not_overlap_per_batch():
    # 5 s of stationary samples fed at 10 Hz batch cadence: the trailing window
    # is the same second re-tested ten times, but observations must fire at
    # most once per window_s — a misdetected second costs ONE EMA pull.
    est = GyroBiasEstimator(tau_s=10.0)
    n = 1000  # 5 s at 200 Hz
    times = np.arange(n) * (DT * 1e6)
    rates = np.zeros((n, 3))
    for i in range(0, n, 50):  # 0.25 s batches, ~20 batches
        est.add_samples(times[i : i + 50], rates[i : i + 50])
    assert est.observations <= 6, est.observations


def test_first_observation_seeds_directly():
    est = GyroBiasEstimator(tau_s=10.0)
    est.observe(np.array([0.001, -0.002, 0.003]))
    assert np.allclose(est.bias, [0.001, -0.002, 0.003])
    est.observe(np.array([0.002, -0.002, 0.003]))
    # moved by alpha = window/(tau+window) toward the new observation
    alpha = 1.0 / 11.0
    assert np.allclose(est.bias, [0.001 + alpha * 0.001, -0.002, 0.003])


DEG = np.pi / 180.0


def feed_seconds(est, means_dps, start_s=0):
    """One second of samples per row of per-axis mean rates (°/s), with motor-like noise."""
    rng = np.random.default_rng(start_s)
    n = int(HZ)
    for k, mean in enumerate(means_dps):
        times = (start_s + k) * 1e6 + np.arange(n) * (DT * 1e6)
        rates = np.asarray(mean) * DEG + rng.normal(0.0, 0.005, size=(n, 3))
        for i in range(0, n, 20):
            est.add_samples(times[i : i + 20], rates[i : i + 20])
    return start_s + len(means_dps)


@pytest.mark.parametrize("bias_dps", [(0.0, 0.0, 0.75), (-0.8, 0.5, -0.9), (2.0, -2.0, 2.0)])
def test_parked_rig_learns_a_bias_above_the_motion_threshold(bias_dps):
    # An ICM-42688-P is typically ±0.5 °/s off; the threshold is 0.57 °/s.
    est = GyroBiasEstimator()
    feed_seconds(est, [bias_dps] * 10)
    assert np.allclose(est.bias / DEG, bias_dps, atol=0.05), est.bias / DEG


def test_steady_slow_turning_is_not_a_bias():
    # Yaw means of consecutive steady seconds while walking (2026-12-15, t=43..47):
    # every std passes the gate, but no two seconds read the same.
    est = GyroBiasEstimator()
    feed_seconds(est, [(-0.13, -0.05, z) for z in (1.17, 1.07, 1.40, 0.88, 1.65, 1.17, 1.07, 1.40)])
    assert est.observations == 0
    assert np.all(est.bias == 0.0)


def test_movement_restarts_the_run():
    est = GyroBiasEstimator()
    t = feed_seconds(est, [(0.0, 0.0, 1.0)] * 4)
    t = feed_seconds(est, [(0.0, 0.0, 20.0)], t)
    t = feed_seconds(est, [(0.0, 0.0, 1.0)] * 4, t)
    assert est.observations == 0
    feed_seconds(est, [(0.0, 0.0, 1.0)] * 3, t)
    assert abs(est.bias[2] / DEG - 1.0) < 0.05


def test_parking_replaces_a_wrong_first_guess():
    # Turning at -0.9 °/s cancels a +0.9 °/s bias, so the raw mean is ~0 and looks parked.
    est = GyroBiasEstimator()
    t = feed_seconds(est, [(0.0, 0.0, 0.0)] * 2)
    assert est.observations > 0 and abs(est.bias[2] / DEG) < 0.05
    feed_seconds(est, [(0.0, 0.0, 0.9)] * 8, t)
    assert abs(est.bias[2] / DEG - 0.9) < 0.05


def test_threshold_is_measured_from_the_learned_bias():
    # The same cancelling turn after the bias is known must not pull it toward zero.
    est = GyroBiasEstimator()
    t = feed_seconds(est, [(0.0, 0.0, 0.9)] * 10)
    learned = est.bias.copy()
    feed_seconds(est, [(0.0, 0.0, z) for z in (0.0, 0.2, 0.05, 0.25)], t)
    assert np.allclose(est.bias, learned)


def test_slow_turning_cannot_drag_the_estimate_along():
    # Each second reads 0.35 or 0.55 °/s above the estimate: always within the
    # threshold of it, never two alike.
    est = GyroBiasEstimator()
    t = feed_seconds(est, [(0.0, 0.0, 0.0)] * 10)
    for k in range(60):
        t = feed_seconds(est, [(0.0, 0.0, est.bias[2] / DEG + 0.35 + 0.2 * (k % 2))], t)
    assert abs(est.bias[2]) < 0.01


def test_first_park_corrects_a_first_guess_that_is_slightly_off():
    est = GyroBiasEstimator()
    t = feed_seconds(est, [(0.0, 0.0, 0.5)])
    assert abs(est.bias[2] / DEG - 0.5) < 0.1
    feed_seconds(est, [(0.0, 0.0, 1.0)] * 7, t)
    assert abs(est.bias[2] / DEG - 1.0) < 0.05


def test_missing_samples_break_a_run():
    est = GyroBiasEstimator()
    t = feed_seconds(est, [(0.0, 0.0, 1.0)] * 4)
    t = feed_seconds(est, [(0.0, 0.0, 1.0)] * 3, t + 30)
    assert est.observations == 0
    feed_seconds(est, [(0.0, 0.0, 1.0)] * 4, t)
    assert abs(est.bias[2] / DEG - 1.0) < 0.05


def test_steady_pan_does_not_replace_a_parked_estimate():
    est = GyroBiasEstimator()
    t = feed_seconds(est, [(0.0, 0.0, 0.1)] * 60)
    feed_seconds(est, [(0.0, 0.0, 2.0)] * 8, t)
    assert abs(est.bias[2] / DEG - 0.1) < 0.05


def test_long_park_replaces_an_estimate_learned_while_turning():
    est = GyroBiasEstimator()
    t = feed_seconds(est, [(0.0, 0.0, 2.0)] * 7)
    assert abs(est.bias[2] / DEG - 2.0) < 0.05
    feed_seconds(est, [(0.0, 0.0, 0.1)] * 18, t)
    assert abs(est.bias[2] / DEG - 0.1) < 0.05


def test_configured_threshold_above_the_cap_still_works():
    est = GyroBiasEstimator(stationary_rad_s=0.08)
    feed_seconds(est, [(0.0, 0.0, 3.5)] * 3)
    assert abs(est.bias[2] / DEG - 3.5) < 0.1


def test_warns_when_steady_seconds_never_agree(capfd):
    est = GyroBiasEstimator()
    feed_seconds(est, [(0.0, 0.0, 1.0 + 0.3 * (k % 2)) for k in range(30)])
    assert est.observations == 0
    assert capfd.readouterr().err.count("gyro bias:") == 1


def test_gap_between_batches_counts_on_the_timeline():
    est = GyroBiasEstimator()
    # two 0.5 s batches separated by a 30 s dead gap: window span must exceed
    # min_window_s only within a batch, never across the gap
    a = np.arange(100) * 5000.0  # 0.5 s at 200 Hz
    est.add_samples(a, np.zeros((100, 3)))
    est.add_samples(a + int(30e6), np.zeros((100, 3)))
    # 100 samples at 200 Hz = 0.5 s < 0.8 s min window -> no observation yet
    assert est.observations == 0
    b = np.arange(200) * 5000.0 + int(30e6)
    est.add_samples(b[:0], np.zeros((0, 3)))
    est.add_samples(np.arange(200) * 5000.0 + int(30e6), np.zeros((200, 3)))
    assert est.observations == 1


def test_deskewer_subtracts_bias_from_rotation_between():
    truth = np.array([0.0, 0.0, 0.00196])  # rad/s yaw bias (sign +1)
    n = 12_000  # 60 s at 200 Hz
    records = gyro_records([np.zeros(n), np.zeros(n), np.full(n, truth[2])])
    # no bias estimator: integral picks up bias*dt
    plain = GyroDeskewer(yaw_axis="z", sign=1.0, offset_us=0.0)
    feed(plain, records)
    t_a, t_b = 0.0, 1.0e6  # IMU-clock µs inside the buffer
    # offset 0: sensor time == imu time for this test
    with_bias = GyroDeskewer(yaw_axis="z", sign=1.0, offset_us=0.0, bias=GyroBiasEstimator())
    feed(with_bias, records)
    r_plain = plain.rotation_between(t_a, t_b)
    r_bias = with_bias.rotation_between(t_a, t_b)
    assert r_plain is not None and r_bias is not None
    assert abs(r_plain[2] - truth[2] * 1.0) < 1e-5  # 1 s of raw bias
    assert abs(r_bias[2]) < 2e-4  # bias removed to estimator accuracy


def test_deskew_with_bias_returns_near_identity_for_parked_rig():
    # A parked rig with biased gyro: without correction each point rotates by
    # bias*spin_duration; with the estimator converged, deskew is identity.
    truth = np.array([0.0, 0.0, 0.00196])
    n = 24_000  # 120 s at 200 Hz
    records = gyro_records([np.zeros(n), np.zeros(n), np.full(n, truth[2])])
    rng = np.random.default_rng(3)
    points = rng.uniform([-4.0, -4.0, -1.0], [4.0, 4.0, 2.0], size=(2000, 3))
    timestamps = np.linspace(0.0, 1.0, 2000, endpoint=False)

    plain = GyroDeskewer(yaw_axis="z", sign=1.0, offset_us=0.0)
    feed(plain, records)
    corrected_plain = plain.deskew(points, timestamps, t0_us=0.0, duration_us=100_000.0)

    fixed = GyroDeskewer(yaw_axis="z", sign=1.0, offset_us=0.0, bias=GyroBiasEstimator())
    feed(fixed, records)
    corrected_fixed = fixed.deskew(points, timestamps, t0_us=0.0, duration_us=100_000.0)

    assert corrected_plain is not None and corrected_fixed is not None
    err_plain = np.abs(corrected_plain - points).max()
    err_fixed = np.abs(corrected_fixed - points).max()
    assert err_fixed < 0.5 * err_plain  # bias removal shrinks the artefact
    assert err_fixed < 0.05  # and is small in absolute terms


def test_worker_wire_reports_gyro_bias():
    # End-to-end over the worker's stdin/stdout protocol: park-biased gyro, one
    # spin, and the pose header must report a converged bias.
    python = sys.executable
    proc = subprocess.Popen(
        [python, "-m", "pcv_kiss_icp.odom_worker"],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        cwd=WORKER_CWD,
    )
    try:
        init = {
            "type": "init",
            "min_range": 0.0,
            "max_range": 50.0,
            "voxel_size": 0.2,
            "imu": {"yaw_axis": "z", "sign": 1, "offset_us": 0, "bias_tau_ms": 2000},
        }
        proc.stdin.write((json.dumps(init) + "\n").encode())
        proc.stdin.flush()
        assert json.loads(proc.stdout.readline().decode())["type"] == "ready"

        truth = np.array([0.0, 0.0, 0.00196])
        n = 20_000  # 100 s at 200 Hz
        records = gyro_records([np.zeros(n), np.zeros(n), np.full(n, truth[2])])
        blob = records.tobytes()
        proc.stdin.write((json.dumps({"type": "imu", "n": len(records)}) + "\n").encode())
        proc.stdin.write(blob)

        rng = np.random.default_rng(5)
        points = rng.uniform([-8.0, -8.0, -1.0], [8.0, 8.0, 3.0], size=(1500, 3))
        xyz = np.ascontiguousarray(points, dtype="<f4").tobytes()
        ts = np.ascontiguousarray(
            np.linspace(0.0, 1.0, 1500, endpoint=False), dtype="<f4"
        ).tobytes()
        spin = {"type": "spin", "n": 1500, "t0_us": 0.0, "duration_us": 100_000.0}
        proc.stdin.write((json.dumps(spin) + "\n").encode())
        proc.stdin.write(xyz)
        proc.stdin.write(ts)
        proc.stdin.flush()

        header = json.loads(proc.stdout.readline().decode())
        assert header["type"] == "pose"
        assert header["gyro_bias"] is not None
        assert abs(header["gyro_bias"][2] - truth[2]) < 2e-4, header["gyro_bias"]
    finally:
        proc.kill()
        proc.wait(timeout=5)
