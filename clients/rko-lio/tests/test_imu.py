import numpy as np
import pytest

from pcv_rko_lio.imu import ACCEL_KIND, CLOCK_START_US, GYRO_KIND, RECORD_DTYPE, ImuBuffer, rotation_to_z


def records(kind, times_us, values):
    out = np.zeros(len(times_us), dtype=RECORD_DTYPE)
    out["kind"] = kind
    out["ts_us"] = np.asarray(times_us, dtype=np.int64) % 2**32
    out["xyz"] = values
    return out


def stream(accel_of, gyro_of, start_us=0, seconds=2.0):
    ta = start_us + np.arange(0, seconds * 1e6, 4000).astype(np.int64)
    tg = start_us + np.arange(1000, seconds * 1e6, 5000).astype(np.int64)
    both = np.concatenate(
        [
            records(ACCEL_KIND, ta, [accel_of((t - start_us) / 1e6) for t in ta]),
            records(GYRO_KIND, tg, [gyro_of((t - start_us) / 1e6) for t in tg]),
        ]
    )
    return both[np.argsort(np.concatenate([ta, tg]), kind="stable")].tobytes()


def test_accelerometer_is_interpolated_to_the_gyro_times():
    imu = ImuBuffer()
    imu.add(stream(lambda t: [t, 0, 9.8], lambda t: [0, 0, t]))
    t, accel, gyro = imu.take(0, CLOCK_START_US + 1_000_000)
    assert len(t) == 200
    assert np.all(np.diff(t) == 5000)
    np.testing.assert_allclose(accel[:, 0], (t - CLOCK_START_US) / 1e6, atol=1e-5)
    np.testing.assert_allclose(gyro[:, 2], (t - CLOCK_START_US) / 1e6, atol=1e-5)


def test_every_sample_is_given_out_once():
    whole, pieces = ImuBuffer(), ImuBuffer()
    blob = stream(lambda t: [t, 0, 9.8], lambda t: [0, 0, 1])
    whole.add(blob)
    pieces.add(blob)
    all_t = whole.take(0, CLOCK_START_US + 1_500_000)[0]
    edges = CLOCK_START_US + np.arange(0, 1_600_001, 100_000)
    got = np.concatenate([pieces.take(lo, hi)[0] for lo, hi in zip(edges[:-1], edges[1:])])
    np.testing.assert_array_equal(got[got <= all_t[-1]], all_t)


def test_the_clock_goes_on_through_the_wrap():
    start = 2**32 - 1_000_000
    imu = ImuBuffer()
    imu.add(stream(lambda t: [0, 0, 9.8], lambda t: [0, 0, 0], start_us=start))
    t, _, _ = imu.take(0, float("inf"))
    assert np.all(np.diff(t) == 5000)
    # A lidar time from after the wrap, given on the wrapping counter.
    assert imu.to_clock(500_000) == CLOCK_START_US + 1_500_000


def test_a_record_out_of_order_does_not_jump_the_clock():
    imu = ImuBuffer()
    imu.add(records(ACCEL_KIND, [0, 8000, 4000, 12000], np.tile([0, 0, 9.8], (4, 1))).tobytes())
    imu.add(records(GYRO_KIND, [10000], [[0, 0, 1]]).tobytes())
    t, _, _ = imu.take(0, float("inf"))
    assert t.tolist() == [CLOCK_START_US + 10000]


def test_at_rest_gives_tilt_and_biases_despite_vibration():
    # As measured on the parked rig: motors at 0.7 m/s² and 0.08 rad/s, and 9.70 instead of 9.81.
    shake = lambda t: np.sin(2 * np.pi * 47 * t)
    up = np.array([0.1, -0.2, 1.0]) / np.linalg.norm([0.1, -0.2, 1.0])
    imu = ImuBuffer()
    imu.add(stream(lambda t: 9.70 * up + 0.9 * shake(t), lambda t: [0.004 + 0.1 * shake(t), 0, 0]))
    start = imu.start(CLOCK_START_US + 100_000)
    assert start.at_rest
    np.testing.assert_allclose(start.level_from_imu @ up, [0, 0, 1], atol=0.01)
    np.testing.assert_allclose(start.accel_bias, -0.11 * up, atol=0.03)
    np.testing.assert_allclose(start.gyro_bias, [0.004, 0, 0], atol=0.003)


@pytest.mark.parametrize(
    "accel, gyro",
    [
        (lambda t: [0, 0, 9.8], lambda t: [0, 0, 0.3]),  # turning steadily
        (lambda t: [0, 0, 9.8], lambda t: [0, 0, 0.3 * np.sin(2 * np.pi * t)]),  # to and fro: averages to zero
        (lambda t: [np.sin(2 * np.pi * 1.5 * t), 0, 9.8], lambda t: [0, 0, 0]),  # stepping
    ],
)
def test_while_carried_no_bias_is_invented(accel, gyro):
    imu = ImuBuffer()
    imu.add(stream(accel, gyro))
    start = imu.start(CLOCK_START_US + 1_000_000)
    assert not start.at_rest
    assert not start.accel_bias.any() and not start.gyro_bias.any()


def test_without_records_it_starts_level_and_says_nothing():
    imu = ImuBuffer()
    start = imu.start(0)
    assert not start.at_rest
    np.testing.assert_array_equal(start.level_from_imu, np.eye(3))
    assert imu.to_clock(0) is None
    assert len(imu.take(0, 1e12)[0]) == 0


def test_a_torn_block_is_an_error():
    with pytest.raises(ValueError, match="whole number"):
        ImuBuffer().add(b"\0" * 30)


@pytest.mark.parametrize("up", [[0, 0, 1], [0.6, 0, 0.8], [0, -1, 0], [0.1, 0.2, -0.97], [0, 0, -1]])
def test_rotation_to_z(up):
    up = np.array(up, dtype=float) / np.linalg.norm(up)
    r = rotation_to_z(up)
    np.testing.assert_allclose(r @ up, [0, 0, 1], atol=1e-9)
    np.testing.assert_allclose(r @ r.T, np.eye(3), atol=1e-9)
    assert np.linalg.det(r) == pytest.approx(1)
