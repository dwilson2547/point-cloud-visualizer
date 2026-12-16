"""IMU mount rotation: a tilted lidar must see the gyro and gravity in its own axes."""

import io
import json
import subprocess
import sys

import numpy as np
import pytest

from pcv_kiss_icp.bias import GyroBiasEstimator
from pcv_kiss_icp.deskew import GyroDeskewer, mount_matrix
from pcv_kiss_icp.gravity import _RECORD_DTYPE
from pcv_kiss_icp.imu_prior import rodrigues

S, C = np.sin(np.pi / 8), np.cos(np.pi / 8)
A_FROM_IMU = [-S, 0.0, 0.0, C]  # dual head, sensor A: Rx(-45)
B_FROM_IMU = [S, 0.0, 0.0, C]  # dual head, sensor B: Rx(+45)


def records(kind, xyz, n=400, step_us=2500):
    out = np.zeros(n, dtype=_RECORD_DTYPE)
    out["kind"] = kind
    out["seq"] = np.arange(n)
    out["ts_us"] = np.arange(n) * step_us
    for axis, value in zip("xyz", xyz):
        out[axis] = value
    return out.tobytes()


def scan_while_turning(rate_lidar, points, timestamps, duration_s):
    """What a lidar turning at `rate_lidar` records of static `points` (its start frame)."""
    return np.stack(
        [rodrigues(rate_lidar * t * duration_s).T @ p for p, t in zip(points, timestamps)]
    )


@pytest.mark.parametrize("mount", [A_FROM_IMU, B_FROM_IMU])
def test_deskew_undoes_a_level_turn_seen_by_a_tilted_lidar(mount):
    # The head yaws about vertical: pure z on the level IMU, but split over y and z
    # on a lidar leaning 45 deg.
    rate_imu = np.array([0.0, 0.0, 1.5])
    rng = np.random.default_rng(1)
    static = rng.uniform(-3, 3, (200, 3))
    ts = np.linspace(0, 1, 200)
    observed = scan_while_turning(mount_matrix(mount) @ rate_imu, static, ts, 0.1)

    deskewer = GyroDeskewer(lidar_from_imu=mount_matrix(mount))
    deskewer.add_records(records(2, rate_imu))
    fixed = deskewer.deskew(observed, ts, t0_us=10_000, duration_us=100_000)
    assert np.abs(fixed - static).max() < 1e-3

    # Treating IMU axes as lidar axes (the old behaviour) leaves most of the smear.
    aligned = GyroDeskewer()
    aligned.add_records(records(2, rate_imu))
    wrong = aligned.deskew(observed, ts, t0_us=10_000, duration_us=100_000)
    assert np.abs(wrong - static).max() > 0.1


def test_per_call_mount_overrides_the_default():
    blob = records(2, [0.0, 0.0, 1.0])
    points, ts = np.array([[2.0, 0.5, 1.0]]).repeat(5, 0), np.linspace(0, 1, 5)
    shared = GyroDeskewer(lidar_from_imu=mount_matrix(A_FROM_IMU))
    shared.add_records(blob)
    own = GyroDeskewer(lidar_from_imu=mount_matrix(B_FROM_IMU))
    own.add_records(blob)
    args = dict(t0_us=0, duration_us=100_000)
    np.testing.assert_allclose(
        shared.deskew(points, ts, lidar_from_imu=mount_matrix(B_FROM_IMU), **args),
        own.deskew(points, ts, **args),
    )


def test_prior_rotation_is_in_lidar_axes_and_bias_stays_in_imu_axes():
    deskewer = GyroDeskewer(
        bias=GyroBiasEstimator(), lidar_from_imu=mount_matrix(A_FROM_IMU)
    )
    deskewer.add_records(records(2, [0.0, 0.0, 1.0]))
    deskewer.bias.bias = np.array([0.0, 0.0, 0.2])  # on the IMU's z
    got = deskewer.rotation_between(0, 500_000)
    np.testing.assert_allclose(got, mount_matrix(A_FROM_IMU) @ [0, 0, 0.8 * 0.5], atol=1e-9)


def run_worker(mount_xyzw):
    """Walk a head around a room and register it with the real worker.

    The head yaws, tips and moves. The lidar sits on it at `mount_xyzw`, or square to
    it for None; the IMU data is the same either way. Returns (pose header, frame)
    per spin.
    """
    rng = np.random.default_rng(3)
    size = np.array([6.0, 5.0, 2.6])
    room = rng.uniform(0, 1, (6000, 3))
    room[np.arange(6000), np.arange(6000) % 3] = rng.integers(0, 2, 6000)  # onto the walls
    room = (room - 0.5) * size

    def pose(t):  # upright and still for 0.5 s, then moving; the filter warms up at 1.5 s
        m = max(0.0, t - 0.5)
        tip = rodrigues(np.array([0.10 * np.sin(1.7 * m), 0.15 * np.sin(1.1 * m), 0.0]))
        return rodrigues(np.array([0.0, 0.0, 0.5 * m])) @ tip, np.array([0.15 * m, 0.05 * m, 0.0])

    def imu_records(t0, n=40, dt=0.0025):
        out = np.zeros(2 * n, dtype=_RECORD_DTYPE)
        for i in range(n):
            t = t0 + i * dt
            r, ahead = pose(t)[0], pose(t + 1e-4)[0]
            w = r.T @ (ahead - r) / 1e-4
            for k, (kind, v) in enumerate(
                [(1, r.T @ [0, 0, 9.81]), (2, [w[2, 1], w[0, 2], w[1, 0]])]
            ):
                out[2 * i + k] = (kind, 0, 2 * i + k, round(t * 1e6), *v)
        return out

    lidar_from_imu = np.eye(3) if mount_xyzw is None else mount_matrix(mount_xyzw)
    wire = io.BytesIO()

    def send(message, payload=b""):
        wire.write((json.dumps(message) + "\n").encode() + payload)

    send({
        "type": "init", "min_range": 0.1, "max_range": 20.0, "voxel_size": 0.1,
        "imu": {"yaw_axis": "z", "sign": 1, "offset_us": 0}, "imu_gravity": {"tau_ms": 1500},
        **({"lidar_from_imu_xyzw": mount_xyzw} if mount_xyzw else {}),
    })
    for spin in range(45):
        t = spin * 0.1
        blob = imu_records(t)
        send({"type": "imu", "n": len(blob)}, blob.tobytes())
        r, at = pose(t)
        points = ((room - at) @ r) @ lidar_from_imu.T
        send(
            {"type": "spin", "n": len(points), "t0_us": t * 1e6, "duration_us": 90_000},
            points.astype("<f4").tobytes() + np.zeros(len(points), "<f4").tobytes(),
        )
    done = subprocess.run(
        [sys.executable, "-m", "pcv_kiss_icp.odom_worker"],
        input=wire.getvalue(), capture_output=True, check=True,
    )
    out, spins = io.BytesIO(done.stdout), []
    while line := out.readline():
        header = json.loads(line)
        if header["type"] == "pose":
            n = header["deskewed_n"]
            spins.append((header, np.frombuffer(out.read(n * 12), "<f4").reshape(-1, 3)))
    return spins


def test_tilted_lidar_tracks_like_an_upright_one():
    upright = run_worker(None)
    assert len(upright) == 45
    assert not upright[0][0]["imu_gravity"] and upright[-1][0]["imu_gravity"]  # cold, then warm
    for mount in (A_FROM_IMU, B_FROM_IMU):
        for k, ((a, frame_a), (b, frame_b)) in enumerate(zip(upright, run_worker(mount))):
            np.testing.assert_allclose(b["translation_m"], a["translation_m"], atol=2e-3, err_msg=f"spin {k}")
            dot = abs(np.dot(b["rotation_xyzw"], a["rotation_xyzw"]))
            assert 2 * np.degrees(np.arccos(min(1.0, dot))) < 0.1, f"spin {k}"
            np.testing.assert_allclose(frame_b, frame_a, atol=1e-4)


def test_omitted_mount_changes_nothing():
    blob = records(2, [0.3, -0.2, 0.9])
    points, ts = np.random.default_rng(2).uniform(-3, 3, (50, 3)), np.linspace(0, 1, 50)
    plain, identity = GyroDeskewer(), GyroDeskewer(lidar_from_imu=np.eye(3))
    plain.add_records(blob)
    identity.add_records(blob)
    np.testing.assert_allclose(
        plain.deskew(points, ts, 0, 100_000), identity.deskew(points, ts, 0, 100_000)
    )


def test_mount_matrix_rejects_garbage():
    assert mount_matrix(None) is None
    for bad in ([0, 0, 0, 0], [0, 0, 1], [0, 0, float("nan"), 1]):
        with pytest.raises(ValueError):
            mount_matrix(bad)
