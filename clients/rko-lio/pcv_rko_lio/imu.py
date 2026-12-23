"""The BNO085 record stream as RKO-LIO wants it: gyro and accelerometer at one time, SI units,
nanoseconds on a clock that does not wrap, with the bias and tilt it had at rest taken out.

The sensor sends the two separately (about 200 Hz gyro, 250 Hz accelerometer), so the
accelerometer is interpolated to the gyro's times.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

IMU_RECORD_BYTES = 20
RECORD_DTYPE = np.dtype(
    [("kind", "u1"), ("flags", "u1"), ("seq", "<u2"), ("ts_us", "<u4"), ("xyz", "<f4", 3)]
)
ACCEL_KIND = 1
GYRO_KIND = 2
TS_MODULUS = 2**32
STANDARD_GRAVITY = 9.8107  # what RKO-LIO uses (rko_lio/core/util.hpp)
# Records of a kind come every 4-5 ms, 13 ms apart at most on the walks so far. A longer hole than
# this is a dropout, and is not to be filled in.
MAX_IMU_GAP_US = 50_000
# RKO-LIO reads a time of 0 as "nothing yet", so the first record is put at 1000 s.
CLOCK_START_US = 1_000_000_000

# At rest or carried, told from 0.2 s averages: the lidars' motors shake the parked rig by
# 0.7 m/s² and 0.08 rad/s, as much as a careful walk does, but that averages out and a walk does
# not (walk-2026-12-20-221715).
REST_PIECES = 5
REST_GYRO_RAD_S = 0.03
REST_ACCEL_SPREAD = 0.15  # m/s², largest distance of a piece's average from the whole


@dataclass
class Start:
    """How the IMU sat when the walk began."""

    level_from_imu: np.ndarray  # 3x3, turns its axes so that up is +z
    accel_bias: np.ndarray  # m/s², IMU axes
    gyro_bias: np.ndarray  # rad/s, IMU axes
    at_rest: bool  # False: carried already, so only the tilt is estimated


class ImuBuffer:
    def __init__(self) -> None:
        self._first_ts: int | None = None
        self._last_us: int = 0  # unwrapped time of the newest record of either kind
        self._last_ts: int = 0
        self._accel_t: list[np.ndarray] = []
        self._accel: list[np.ndarray] = []
        self._gyro_t: list[np.ndarray] = []
        self._gyro: list[np.ndarray] = []

    def add(self, blob: bytes) -> None:
        if len(blob) % IMU_RECORD_BYTES != 0:
            raise ValueError(f"{len(blob)} bytes is not a whole number of IMU records")
        records = np.frombuffer(blob, dtype=RECORD_DTYPE)
        records = records[np.isfinite(records["xyz"]).all(axis=1)]
        if records.size == 0:
            return
        if self._first_ts is None:
            self._first_ts = self._last_ts = int(records["ts_us"][0])
            self._last_us = CLOCK_START_US
        # Signed steps, so a record slightly behind the one before is not 71 minutes ahead.
        ts = records["ts_us"].astype(np.int64)
        steps = np.diff(ts, prepend=self._last_ts)
        steps = (steps + TS_MODULUS // 2) % TS_MODULUS - TS_MODULUS // 2
        times = self._last_us + np.cumsum(steps)
        self._last_us = int(times[-1])
        self._last_ts = int(ts[-1])
        for kind, t_list, v_list in (
            (ACCEL_KIND, self._accel_t, self._accel),
            (GYRO_KIND, self._gyro_t, self._gyro),
        ):
            chosen = records["kind"] == kind
            if chosen.any():
                t_list.append(times[chosen])
                v_list.append(records["xyz"][chosen].astype(np.float64))

    def to_clock(self, imu_us: float) -> float | None:
        """A time on the IMU's wrapping counter, on this buffer's clock: the reading nearest to
        the first record, so it must be asked within half a wrap (35 min) of that. None while
        there are no records."""
        if self._first_ts is None:
            return None
        step = (imu_us - self._first_ts + TS_MODULUS / 2) % TS_MODULUS - TS_MODULUS / 2
        return CLOCK_START_US + step

    def begins_us(self) -> float:
        """When gyro and accelerometer are first both there."""
        if not self._accel_t or not self._gyro_t:
            return float("inf")
        return float(max(self._accel_t[0][0], self._gyro_t[0][0]))

    def _sorted(self, t_list: list[np.ndarray], v_list: list[np.ndarray]) -> tuple[np.ndarray, np.ndarray]:
        if not t_list:
            return np.empty(0, dtype=np.int64), np.empty((0, 3))
        t, first = np.unique(np.concatenate(t_list), return_index=True)
        return t, np.concatenate(v_list)[first]

    def take(self, after_us: float, until_us: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Samples with after < t <= until: times (µs), acceleration, angular velocity. Forgets
        what is older than that, but for the readings interpolation still needs."""
        accel_t, accel = self._sorted(self._accel_t, self._accel)
        gyro_t, gyro = self._sorted(self._gyro_t, self._gyro)
        if accel_t.size == 0:
            return np.empty(0, dtype=np.int64), np.empty((0, 3)), np.empty((0, 3))
        # Only between two accelerometer readings that are close together: a straight line through
        # a dropout would pass for measurements.
        after = np.searchsorted(accel_t, gyro_t)
        between = (gyro_t >= accel_t[0]) & (gyro_t <= accel_t[-1])
        after = np.clip(after, 1, max(1, len(accel_t) - 1))
        if len(accel_t) > 1:
            between &= accel_t[after] - accel_t[after - 1] < MAX_IMU_GAP_US
        chosen = (gyro_t > after_us) & (gyro_t <= until_us) & between
        t = gyro_t[chosen]
        accel_at = np.stack([np.interp(t, accel_t, accel[:, i]) for i in range(3)], axis=1)
        keep = max(0, int(np.searchsorted(accel_t, until_us)) - 1)
        self._accel_t, self._accel = [accel_t[keep:]], [accel[keep:]]
        later = gyro_t > until_us
        self._gyro_t, self._gyro = [gyro_t[later]], [gyro[later]]
        return t, accel_at, gyro[chosen]

    def start(self, until_us: float, window_us: float = 1_000_000) -> Start:
        """Tilt, and biases when it is at rest, from the second around `until_us` (or the
        nearest there is). Without an accelerometer reading: level, no bias."""
        accel_t, accel = self._sorted(self._accel_t, self._accel)
        gyro_t, gyro = self._sorted(self._gyro_t, self._gyro)
        if accel_t.size == 0:
            return Start(np.eye(3), np.zeros(3), np.zeros(3), False)
        end = float(np.clip(until_us, accel_t[0] + window_us, max(accel_t[-1], accel_t[0] + window_us)))
        accel_in = (accel_t > end - window_us) & (accel_t <= end)
        gyro_in = (gyro_t > end - window_us) & (gyro_t <= end)
        if not accel_in.any():
            accel_in = np.ones_like(accel_in)
        mean_accel = accel[accel_in].mean(axis=0)
        size = float(np.linalg.norm(mean_accel))
        if not 4.9 < size < 14.7:
            return Start(np.eye(3), np.zeros(3), np.zeros(3), False)
        up = mean_accel / size
        edges = np.linspace(end - window_us, end, REST_PIECES + 1)
        pieces = [
            (accel[(accel_t > lo) & (accel_t <= hi)], gyro[(gyro_t > lo) & (gyro_t <= hi)])
            for lo, hi in zip(edges[:-1], edges[1:])
        ]
        at_rest = all(
            len(a) >= 5
            and len(g) >= 5
            and float(np.linalg.norm(g.mean(axis=0))) < REST_GYRO_RAD_S
            and float(np.linalg.norm(a.mean(axis=0) - mean_accel)) < REST_ACCEL_SPREAD
            for a, g in pieces
        )
        if not at_rest:
            return Start(rotation_to_z(up), np.zeros(3), np.zeros(3), False)
        # At rest it must read 1 g along up; which way the rest of the bias points cannot be told
        # from the tilt here.
        return Start(rotation_to_z(up), mean_accel - STANDARD_GRAVITY * up, gyro[gyro_in].mean(axis=0), True)


def rotation_to_z(up: np.ndarray) -> np.ndarray:
    """The smallest rotation that takes the unit vector `up` to +z."""
    x, y, z = up
    if z < -0.999999:
        return np.diag([1.0, -1.0, -1.0])
    cross = np.array([[0, 0, -x], [0, 0, -y], [x, y, 0]])  # hat(up x z)
    return np.eye(3) + cross + cross @ cross / (1 + z)
