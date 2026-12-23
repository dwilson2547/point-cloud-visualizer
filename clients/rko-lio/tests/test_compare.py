import json
import struct

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from pcv_rko_lio.compare import LOG_MAGIC, Sharpness, read_log, score
from test_worker import hit

rng = np.random.default_rng(1)


def seen_from(pose, n=6000):
    rays = rng.normal(size=(n, 3))
    rays /= np.linalg.norm(rays, axis=1, keepdims=True)
    return rays * hit(np.tile(pose[:3, 3], (n, 1)), rays @ pose[:3, :3].T)[:, None] + rng.normal(0, 0.005, (n, 3))


def pose_at(x, y, yaw):
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_euler("z", yaw, degrees=True).as_matrix()
    pose[:3, 3] = x, y, 0
    return pose


def there_and_back(drift):
    """Out and back to 0.2 m from the start, with the odometry `drift` metres off by the end."""
    n = 80
    for i in range(n):
        s = min(1.0, max(0, i - 20) / (n - 40))
        true = pose_at(np.sin(np.pi * s) + 0.2 * s, 0.1 * s, 20 * s)
        claimed = true.copy()
        claimed[1, 3] += drift * s
        yield claimed, seen_from(true)


def test_return_error_is_the_drift_not_the_distance_from_the_start():
    exact, off = score(there_and_back(0.0)), score(there_and_back(0.3))
    assert exact.return_error_m < 0.015
    assert exact.true_end_to_start_m == pytest.approx(np.hypot(0.2, 0.1), abs=0.015)
    assert off.return_error_m == pytest.approx(0.3, abs=0.02)
    assert off.true_end_to_start_m == pytest.approx(exact.true_end_to_start_m, abs=0.02)
    assert off.cells_per_1000 > exact.cells_per_1000


def test_poses_that_wander_at_rest_do_not_move_the_real_end():
    def wandering():
        for i, (pose, points) in enumerate(there_and_back(0.0)):
            pose = pose.copy()
            if i >= 60:  # parked again, and the odometry drifts off by 10 cm
                pose[0, 3] += 0.1 * (i - 60) / 19
            yield pose, points

    exact, off = score(there_and_back(0.0)), score(wandering())
    assert off.true_end_to_start_m == pytest.approx(exact.true_end_to_start_m, abs=0.005)
    assert off.return_error_m == pytest.approx(0.05, abs=0.015)  # the middle of the drift
    assert off.rest_wander_m == pytest.approx(0.1, abs=0.005)
    assert exact.rest_wander_m == pytest.approx(0, abs=1e-9)


def test_a_walk_that_ends_elsewhere_gets_no_return_error():
    def one_way():
        for i in range(60):
            pose = pose_at(0, 0, 0)
            yield pose, seen_from(pose) if i < 30 else rng.uniform(-3, 3, (6000, 3)) * [1, 1, 0.05] + [0, 0, 5]

    result = score(one_way())
    assert np.isnan(result.return_error_m) and np.isnan(result.true_end_to_start_m)


def test_wall_thickness():
    sharp = Sharpness()
    wall = rng.uniform(0, 2, (100_000, 3))
    wall[:, 2] = 0.125 + rng.normal(0, 0.012, len(wall))
    for part in np.array_split(wall, 450):  # more than one round of adding up
        sharp.add(part)
    assert sharp.result()[1] == pytest.approx(0.012, abs=0.001)


def test_too_short_a_walk_is_an_error():
    with pytest.raises(ValueError, match="at least"):
        score((np.eye(4), np.zeros((5, 3))) for _ in range(10))


def record(points, encode):
    head = json.dumps({"sequence": 1, **encode, "pose": {"translation_m": [1, 2, 3], "rotation_xyzw": [0, 0, 0, 1]}}).encode()
    return struct.pack("<IIII", LOG_MAGIC, len(head), len(points), 0) + head + points


def test_reading_both_point_formats_and_a_cut_off_end(tmp_path):
    full = np.zeros(2, dtype=[("xyz", "<f4", 3), ("rest", "V6")])
    full["xyz"] = [[1, 2, 3], [4, 5, 6]]
    short = np.zeros(1, dtype=[("xyz", "<i2", 3), ("i", "u1")])
    short["xyz"] = [[250, -500, 0]]
    a = record(full.tobytes(), {"point_format": "xyz_rgb_i_v1"})
    b = record(short.tobytes(), {"point_format": "xyzi_q4_v2"})
    path = tmp_path / "x.log"
    path.write_bytes(a + b + a[:-5])
    spins = list(read_log(path))
    assert len(spins) == 2
    np.testing.assert_allclose(spins[0][1], [[1, 2, 3], [4, 5, 6]])
    np.testing.assert_allclose(spins[1][1], [[1, -2, 0]])
    np.testing.assert_allclose(spins[0][0][:3, 3], [1, 2, 3])
    path.write_bytes(a + a[:40])  # cut off inside the header
    assert len(list(read_log(path))) == 1
    path.write_bytes(a + b"\0" * 20)
    with pytest.raises(ValueError, match="damaged"):
        list(read_log(path))
