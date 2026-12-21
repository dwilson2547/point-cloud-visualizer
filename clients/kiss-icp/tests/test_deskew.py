"""The gyro buffer: only the records a spin covers count, wherever they are in the buffer."""

import numpy as np
import pytest

from pcv_kiss_icp.deskew import _MAX_BUFFERED_RECORDS, GyroDeskewer
from pcv_kiss_icp.gravity import _RECORD_DTYPE
from pcv_kiss_icp.imu_prior import rodrigues

STEP_US = 2500
SPIN_US = 100_000.0
POINTS = np.array([[2.0, 0.5, 0.1], [-1.0, 3.0, 0.4], [0.5, -2.0, 1.0], [4.0, 1.0, -0.5]])
TIMES = np.array([0.0, 0.3, 0.7, 1.0])


def rates_at(times_us):
    t = np.asarray(times_us, dtype=np.float64) / 1e6
    return np.stack([0.3 * np.sin(t), 0.2 * np.cos(1.7 * t), 0.8 * np.sin(0.6 * t)], axis=1)


def gyro(first, count, start_us=0):
    """Records first..first+count of one long stream whose sensor clock starts at start_us."""
    times = (first + np.arange(count)) * STEP_US
    out = np.zeros(count, dtype=_RECORD_DTYPE)
    out["kind"] = 2
    out["ts_us"] = (start_us + times) % (1 << 32)
    out["x"], out["y"], out["z"] = rates_at(times).T
    return out.tobytes()


def turned(from_us, to_us):
    """The rotation vector between two stream times: a fine integral of rates_at."""
    t = np.linspace(from_us, to_us, 2001)
    r = rates_at(t)
    return (0.5 * (r[:-1] + r[1:]) * (np.diff(t) / 1e6)[:, None]).sum(axis=0)


# The clock wraps inside the buffer in the second case; the buffer has dropped its oldest
# records in both.
@pytest.mark.parametrize("start_us", [0, (1 << 32) - 45_000_000])
def test_a_spin_anywhere_in_a_full_buffer_is_corrected_by_its_own_records(start_us):
    deskewer = GyroDeskewer()
    total = _MAX_BUFFERED_RECORDS + 5000
    for first in range(0, total, 40):
        deskewer.add_records(gyro(first, 40, start_us))
    assert deskewer.buffered == _MAX_BUFFERED_RECORDS

    oldest_us, newest_us = 5000 * STEP_US, (total - 1) * STEP_US
    for t0 in (oldest_us, oldest_us + 20_000_300.0, newest_us - SPIN_US):
        wire_t0 = (start_us + t0) % (1 << 32)
        expected = np.stack(
            [rodrigues(turned(t0, t0 + k * SPIN_US)) @ p for k, p in zip(TIMES, POINTS)]
        )
        np.testing.assert_allclose(deskewer.deskew(POINTS, TIMES, wire_t0, SPIN_US), expected, atol=1e-5)
        np.testing.assert_allclose(
            deskewer.rotation_between(wire_t0, wire_t0 + SPIN_US), turned(t0, t0 + SPIN_US), atol=1e-6
        )

    # Not covered: the records were dropped, or have not arrived.
    for t0 in (oldest_us - 1000.0, newest_us - SPIN_US + 1000.0):
        wire_t0 = (start_us + t0) % (1 << 32)
        assert deskewer.deskew(POINTS, TIMES, wire_t0, SPIN_US) is None
        assert deskewer.rotation_between(wire_t0, wire_t0 + SPIN_US) is None


def test_a_gap_refuses_only_the_spins_it_touches():
    deskewer = GyroDeskewer()
    deskewer.add_records(gyro(0, 400))
    deskewer.add_records(gyro(520, 400))  # 300 ms without records from 1.0 s
    assert deskewer.deskew(POINTS, TIMES, 950_000.0, SPIN_US) is None
    assert deskewer.deskew(POINTS, TIMES, 500_000.0, SPIN_US) is not None
    assert deskewer.deskew(POINTS, TIMES, 1_500_000.0, SPIN_US) is not None
