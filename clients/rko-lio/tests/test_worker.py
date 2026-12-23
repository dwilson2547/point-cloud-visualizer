"""RKO-LIO itself, on a made-up room: a box with two pillars, seen by a lidar that moves."""

import json
import signal
import subprocess
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from pcv_rko_lio.imu import ACCEL_KIND, GYRO_KIND, RECORD_DTYPE
from pcv_rko_lio.worker import Odometry, parse_params, quaternion_xyzw
from test_imu import records

SPIN_US = 100_000
OFFSET_US = 77_180.0
GRAVITY = np.array([0, 0, 9.8107])
STILL_S = 1.5


def position(t):
    """Still at first, then a smooth walk of a few metres."""
    s = max(0.0, t - STILL_S)
    ramp = s * s / (s + 1)
    return np.array([0.8 * np.sin(0.8 * ramp), 0.6 * (1 - np.cos(0.8 * ramp)), 0.05 * np.sin(2 * ramp)])


def attitude(t):
    s = max(0.0, t - STILL_S)
    ramp = s * s / (s + 1)
    return Rotation.from_euler("zyx", [0.7 * ramp, 0.1 * np.sin(ramp), 0.08 * np.sin(1.3 * ramp)])


def imu_records(start_s, end_s):
    ta = np.arange(int(start_s * 1e6), int(end_s * 1e6), 4000)
    tg = np.arange(int(start_s * 1e6) + 500, int(end_s * 1e6), 5000)
    h = 1e-3
    accel = [
        attitude(t).inv().apply((position(t + h) - 2 * position(t) + position(t - h)) / h**2 + GRAVITY)
        for t in ta / 1e6
    ]
    gyro = [(attitude(t - h).inv() * attitude(t + h)).as_rotvec() / (2 * h) for t in tg / 1e6]
    both = np.concatenate([records(ACCEL_KIND, ta, accel), records(GYRO_KIND, tg, gyro)])
    return both[np.argsort(np.concatenate([ta, tg]), kind="stable")].tobytes()


def hit(origin, direction):
    """Distance to the walls of a 6 x 5 x 2.6 m room, or a pillar in it."""
    low, high = np.array([-2.5, -2.0, -1.2]), np.array([3.5, 3.0, 1.4])
    direction = np.where(np.abs(direction) < 1e-9, 1e-9, direction)
    with np.errstate(divide="ignore", invalid="ignore"):
        wall = np.where(direction > 0, (high - origin) / direction, (low - origin) / direction)
        best = np.nanmin(wall, axis=1)
        for corner, size in (((2.0, 1.8), 0.4), ((-1.8, -1.2), 0.5)):
            a = (np.array(corner) - origin[:, :2]) / direction[:, :2]
            b = (np.array(corner) + size - origin[:, :2]) / direction[:, :2]
            near, far = np.minimum(a, b).max(axis=1), np.maximum(a, b).min(axis=1)
            best = np.where((near > 0) & (near < far), np.minimum(best, near), best)
    return best


def spin(start_s, beams=24, columns=500):
    """Points as measured: each from where the lidar was at that moment, not corrected.

    The beams go in random directions, not in fixed rings. On bare walls like these the rings
    lie on the map's rings wherever the lidar is, and point-to-point matching (RKO-LIO's, and
    KISS-ICP's) then holds on to them: up to 0.26 m and 7 deg off with 24 rings, against
    0.01 m and 0.3 deg. That is worth knowing, but it is not what these tests are about.
    """
    rng = np.random.default_rng(int(start_s * 1000))
    times = np.repeat(np.arange(columns) / columns, beams)
    azimuth = 2 * np.pi * times
    elevation = np.arcsin(rng.uniform(-0.82, 0.82, beams * columns))
    rays = np.stack([np.cos(elevation) * np.cos(azimuth), np.cos(elevation) * np.sin(azimuth), np.sin(elevation)], axis=1)
    at = start_s + times * SPIN_US / 1e6
    column_t = at[::beams]
    turn = Rotation.concatenate([attitude(t) for t in column_t])[np.repeat(np.arange(columns), beams)]
    origin = np.repeat([position(t) for t in column_t], beams, axis=0)
    return rays * hit(origin, turn.apply(rays))[:, None], times


def walk(odometry, spins, first_s=-0.1):
    odometry.imu.add(imu_records(first_s, spins * SPIN_US / 1e6 + 0.1))
    out = []
    for i in range(spins):
        points, times = spin(i * SPIN_US / 1e6)
        out.append(odometry.register(points, times, i * SPIN_US - OFFSET_US, SPIN_US))
    return out


@pytest.fixture(scope="module")
def walked():
    return walk(Odometry({"min_range": 0.3}, OFFSET_US, np.zeros(3)), 70)


def test_it_follows_the_walk(walked):
    for i in (30, 50, 69):
        end = (i + 1) * SPIN_US / 1e6  # poses are for the end of a spin
        pose = walked[i][0]
        assert np.linalg.norm(pose[:3, 3] - position(end)) < 0.02
        assert np.degrees((attitude(end).inv() * Rotation.from_matrix(pose[:3, :3])).magnitude()) < 0.6
    assert all(covered and not refused for _, _, covered, refused in walked)


def test_the_points_that_come_back_belong_to_the_pose(walked):
    # Placed by their pose they must lie on the room's walls, although the rig turned
    # and moved within the spin.
    low, high = np.array([-2.5, -2.0, -1.2]), np.array([3.5, 3.0, 1.4])
    pose, cloud, _, _ = walked[60]
    world = cloud @ pose[:3, :3].T + pose[:3, 3]
    to_wall = np.minimum(np.abs(world - low), np.abs(world - high)).min(axis=1)
    assert np.quantile(to_wall, 0.75) < 0.04  # the rest may be on a pillar


def test_a_tilted_start_still_gives_a_level_map():
    odometry = Odometry({}, 0.0, np.zeros(3))
    tilt = Rotation.from_euler("x", 12, degrees=True)
    t = np.arange(0, 1_500_000, 4000)
    odometry.imu.add(
        np.concatenate(
            [
                records(ACCEL_KIND, t, np.tile(tilt.inv().apply(GRAVITY), (len(t), 1))),
                records(GYRO_KIND, [], np.empty((0, 3))),
            ]
        ).tobytes()
    )
    odometry.imu.add(records(GYRO_KIND, t + 1_500_000, np.zeros((len(t), 3))).tobytes())
    odometry.imu.add(records(ACCEL_KIND, t + 1_500_000, np.tile(tilt.inv().apply(GRAVITY), (len(t), 1))).tobytes())
    points, times = spin(0)
    _, cloud, _, refused = odometry.register(tilt.inv().apply(points), times, 1_600_000, SPIN_US)
    assert not refused
    assert np.abs(cloud[:, 2].min() - -1.2) < 0.03 and np.abs(cloud[:, 2].max() - 1.4) < 0.03


def test_spins_before_the_imu_are_left_out():
    odometry = Odometry({"min_range": 0.3}, OFFSET_US, np.zeros(3))
    out = walk(odometry, 6, first_s=0.25)
    assert [refused for *_, refused in out] == [True, True, True, False, False, False]
    assert [covered for _, _, covered, _ in out][:3] == [False] * 3


def test_a_spin_it_cannot_use_leaves_the_pose_alone():
    odometry = Odometry({"min_range": 0.3}, OFFSET_US, np.zeros(3))
    before = walk(odometry, 5)[-1][0]
    pose, cloud, _, refused = odometry.register(np.empty((0, 3)), np.empty(0), 5 * SPIN_US - OFFSET_US, SPIN_US)
    assert refused and len(cloud) == 0
    np.testing.assert_allclose(pose, before)
    # And it goes on from there.
    odometry.imu.add(imu_records(0.6, 0.9))
    points, times = spin(0.6)
    assert not odometry.register(points, times, 6 * SPIN_US - OFFSET_US, SPIN_US)[3]


def test_an_imu_that_stops_is_reported():
    odometry = Odometry({"min_range": 0.3}, OFFSET_US, np.zeros(3))
    walk(odometry, 5)
    points, times = spin(0.9)
    assert not odometry.register(points, times, 9 * SPIN_US - OFFSET_US, SPIN_US)[2]


def test_spins_that_come_before_any_record_was_sent_are_left_out():
    odometry = Odometry({"min_range": 0.3}, OFFSET_US, np.zeros(3))
    points, times = spin(0)
    assert odometry.register(points, times, -OFFSET_US, SPIN_US)[2:] == (False, True)
    odometry.imu.add(imu_records(0.1, 0.6))
    points, times = spin(0.2)
    assert odometry.register(points, times, 2 * SPIN_US - OFFSET_US, SPIN_US)[2:] == (True, False)


def test_a_dropout_inside_a_spin_is_reported():
    # 80 ms without records at the start of the last spin, in one kind or in both.
    for kinds in ((ACCEL_KIND,), (GYRO_KIND,), (ACCEL_KIND, GYRO_KIND)):
        odometry = Odometry({"min_range": 0.3}, OFFSET_US, np.zeros(3))
        both = np.frombuffer(imu_records(0, 0.8), dtype=RECORD_DTYPE)
        lost = np.isin(both["kind"], kinds) & (both["ts_us"] > 400_000) & (both["ts_us"] < 480_000)
        odometry.imu.add(both[~lost].tobytes())
        covered = []
        for i in range(1, 6):
            points, times = spin(i / 10)
            covered.append(odometry.register(points, times, i * SPIN_US - OFFSET_US, SPIN_US)[2])
        assert covered == [True, True, True, False, True], kinds


def test_params():
    assert parse_params(["voxel_size=0.3", "double_downsample=true", "max_iterations=20"]) == {
        "voxel_size": 0.3,
        "double_downsample": True,
        "max_iterations": 20,
    }
    for bad in ("voxelsize=1", "deskew=yes", "voxel_size=big", "initialization_phase=true"):
        with pytest.raises(ValueError):
            parse_params([bad])


@pytest.mark.parametrize("rotvec", [[0, 0, 0], [0.3, -0.2, 1], [np.pi, 0, 0], [0, 3.1, 0.3]])
def test_quaternion(rotvec):
    r = Rotation.from_rotvec(rotvec)
    assert (Rotation.from_quat(quaternion_xyzw(r.as_matrix())).inv() * r).magnitude() < 1e-7


def run_worker(messages: bytes, *args):
    return subprocess.run(
        [sys.executable, "-m", "pcv_rko_lio.worker", *args], input=messages, capture_output=True, timeout=60
    )


def test_a_hangup_does_not_end_the_worker():
    worker = subprocess.Popen(
        [sys.executable, "-m", "pcv_rko_lio.worker"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL
    )
    worker.stdin.write(line({"type": "init", "imu": {"offset_us": 0}}))
    worker.stdin.flush()
    assert json.loads(worker.stdout.readline()) == {"type": "ready"}
    worker.send_signal(signal.SIGHUP)
    worker.communicate(timeout=20)  # closes its input, which is how it is to end
    assert worker.returncode == 0


def line(message):
    return (json.dumps(message) + "\n").encode()


def test_the_pipe_carries_the_protocol_and_nothing_else():
    # RKO-LIO logs to stdout from C++; a single such line would break the reader.
    imu = imu_records(-0.1, 0.6)
    messages = line({"type": "init", "min_range": 0.3, "max_range": 50, "imu": {"offset_us": OFFSET_US}})
    messages += line({"type": "imu", "n": len(imu) // 20}) + imu
    for i in range(3):
        points, times = spin(i * SPIN_US / 1e6)
        messages += line({"type": "spin", "n": len(points), "t0_us": i * SPIN_US - OFFSET_US, "duration_us": SPIN_US})
        messages += points.astype("<f4").tobytes() + times.astype("<f4").tobytes()
    done = run_worker(messages, "--param", "voxel_size=0.2")
    assert done.returncode == 0, done.stderr.decode()
    ready, _, rest = done.stdout.partition(b"\n")
    assert json.loads(ready) == {"type": "ready"}
    for _ in range(3):
        head, _, rest = rest.partition(b"\n")
        pose = json.loads(head)
        assert pose["type"] == "pose" and pose["deskewed_n"] > 5000 and not pose["gated"]
        rest = rest[pose["deskewed_n"] * 12 :]
    assert rest == b""
    assert b"'voxel_size': 0.2" in done.stderr
    assert b"Odometry map frame initialized" in done.stderr  # it did log, and not into the protocol


@pytest.mark.parametrize(
    "messages, reason",
    [
        (line({"type": "init", "min_range": 0.5, "max_range": 100}), b"clock offset"),
        (line({"type": "spin", "n": 0}), b"before init"),
        (line({"type": "init", "imu": {"offset_us": 0}}) + line({"type": "imu", "n": 5}) + b"short", b"stream ended"),
    ],
)
def test_a_bad_stream_ends_the_worker_with_a_reason(messages, reason):
    done = run_worker(messages)
    assert done.returncode != 0
    assert reason in done.stderr
