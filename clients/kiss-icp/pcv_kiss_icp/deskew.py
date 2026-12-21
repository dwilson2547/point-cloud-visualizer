"""IMU-gyro deskew for the odometry worker.

Buffers yaw-axis gyro records from the BNO085 streamer (20-byte wire records, kind 2)
and, per spin, undoes the rig's within-spin rotation so every point lands in the
spin-start frame before registration. KISS-ICP's own deskew is disabled while this
runs (its delta-extrapolated compensation would double-correct).

Clocks: the lidar spin window arrives on the sensor clock (absolute µs,
rollover-corrected upstream), the IMU timestamps are u32 µs that wrap every ~71.6
minutes. Records are buffered in arrival order, so consecutive-sample deltas are
computed modulo 2^32 and the buffer is unwrapped from its first sample. Point times
are mapped onto that unwrapped frame with the same modulus, which keeps the deskew
correct across wraps as long as the buffer actually covers the spin window — the
coverage check rejects it otherwise and the caller falls back to the raw frame.

Axes: the gyro measures in the IMU's own axes, the points are in the lidar's.
`lidar_from_imu` is the fixed mount rotation between them. It is identity on the
single head (IMU bolted axis-aligned) and about 45 deg on the dual head, where both
lidars are tilted and the IMU is not (docs/dual-vlp16-head.md).
"""

from __future__ import annotations

from bisect import bisect_left, bisect_right

import numpy as np

from .bias import GyroBiasEstimator

IMU_RECORD_BYTES = 20
GYRO_KIND = 2
_TS_MODULUS = 1 << 32
# ~1 minute at 400 Hz: far more than a spin window, small enough to trim forever.
_MAX_BUFFERED_RECORDS = 24_000
# A gyro gap larger than this inside the spin window means the integration would be
# guesswork (dropped records); refuse the deskew for that spin instead.
_MAX_INNER_GAP_S = 0.25

# kind, flags, seq, ts_us, x, y, z — the wire record shared with the streamer firmware.
_RECORD_DTYPE = np.dtype(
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


# Rodrigues rotation of many points, each by its own rotation vector: the
# deskew applies per-point rotations (one per timestamp within the spin), so the
# axis-angle expansion is vectorised rather than built as N 3x3 matrices.
def _rotate_points(vec: np.ndarray, points: np.ndarray) -> np.ndarray:
    angle = np.linalg.norm(vec, axis=1)
    out = points.astype(np.float64, copy=True)
    small = angle < 1e-12
    if small.all():
        return out
    active = ~small
    a = angle[active]
    k = vec[active] / a[:, None]
    p = points[active].astype(np.float64)
    kxp = np.stack(
        [
            k[:, 1] * p[:, 2] - k[:, 2] * p[:, 1],
            k[:, 2] * p[:, 0] - k[:, 0] * p[:, 2],
            k[:, 0] * p[:, 1] - k[:, 1] * p[:, 0],
        ],
        axis=1,
    )
    kdp = np.einsum("ij,ij->i", k, p)
    cos_a = np.cos(a)
    sin_a = np.sin(a)
    out[active] = (
        p * cos_a[:, None] + kxp * sin_a[:, None] + k * kdp[:, None] * (1.0 - cos_a)[:, None]
    )
    return out


def mount_matrix(xyzw) -> np.ndarray | None:
    """Rotation matrix (lidar <- imu) from a wire quaternion; None means aligned."""
    if xyzw is None:
        return None
    q = np.asarray(xyzw, dtype=np.float64)
    norm = float(np.linalg.norm(q)) if q.shape == (4,) else 0.0
    if not np.isfinite(norm) or norm < 1e-6:
        raise ValueError(f"lidar_from_imu_xyzw must be a finite quaternion, got {xyzw!r}")
    x, y, z, w = q / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


class GyroDeskewer:
    def __init__(
        self,
        yaw_axis: str = "z",
        sign: float = 1.0,
        offset_us: float = 0.0,
        bias: GyroBiasEstimator | None = None,
        lidar_from_imu: np.ndarray | None = None,
    ):
        if yaw_axis not in "xyz":
            raise ValueError(f"yaw_axis must be x, y or z, got {yaw_axis!r}")
        self._sign = float(sign)
        self._offset_us = float(offset_us)
        self._bias = bias
        self._mount = lidar_from_imu  # 3x3, None = IMU axes are the lidar axes
        self._times: list[float] = []  # raw u32 µs, arrival order
        self._clock: list[float] = []  # the same times unwrapped: µs since the first record ever
        self._all_rates: list[tuple[float, float, float]] = []  # 3-axis gyro, rad/s, sign included

    @property
    def buffered(self) -> int:
        return len(self._times)

    @property
    def bias(self) -> GyroBiasEstimator | None:
        return self._bias

    # Buffer slice [lo, hi) from the last record at or before `start` to the first at or
    # after `end` (both on the _clock timeline and inside the buffer). Only these records are
    # integrated: the buffer spans a minute, and converting all of it for every spin cost a
    # Wyse 5070 a third of the time between two spins.
    def _window(self, start: float, end: float) -> tuple[int, int]:
        return bisect_right(self._clock, start) - 1, bisect_left(self._clock, end) + 1

    # Trapezoid integral of all three gyro axes over records [lo, hi), starting at zero, with
    # the times it is known at. The current bias estimate is subtracted: it converges over
    # seconds to minutes while the buffer spans about a minute, so per-sample staleness is well
    # under the 0.011° a spin window of the measured 0.112 °/s bias accumulates.
    def _integrate(self, lo: int, hi: int) -> tuple[np.ndarray, np.ndarray]:
        clock = np.asarray(self._clock[lo:hi], dtype=np.float64)
        rates = np.asarray(self._all_rates[lo:hi], dtype=np.float64)
        if self._bias is not None:
            rates = rates - self._bias.bias
        integral = np.zeros((hi - lo, 3), dtype=np.float64)
        np.cumsum(
            0.5 * (rates[:-1] + rates[1:]) * (np.diff(clock) / 1e6)[:, None],
            axis=0,
            out=integral[1:],
        )
        return clock, integral

    def add_records(self, blob: bytes) -> None:
        if len(blob) % IMU_RECORD_BYTES != 0:
            return
        records = np.frombuffer(blob, dtype=_RECORD_DTYPE)
        gyro = records[records["kind"] == GYRO_KIND]
        if gyro.size == 0:
            return
        for t in gyro["ts_us"]:
            ts = float(t)
            self._clock.append(
                self._clock[-1] + (ts - self._times[-1]) % _TS_MODULUS if self._times else 0.0
            )
            self._times.append(ts)
        # The full 3-axis rates, buffered in the IMU's own axes (the bias estimate
        # lives there too); all axes share the calibrated sign. The mount rotation
        # into a lidar's axes is applied to the integrals, so one buffer can serve
        # two lidars with different mounts.
        self._all_rates.extend(
            (self._sign * float(r[0]), self._sign * float(r[1]), self._sign * float(r[2]))
            for r in zip(gyro["x"], gyro["y"], gyro["z"])
        )
        if self._bias is not None:
            self._bias.add_samples(
                gyro["ts_us"].astype(np.float64),
                np.stack(
                    [self._sign * gyro["x"], self._sign * gyro["y"], self._sign * gyro["z"]],
                    axis=1,
                ).astype(np.float64),
            )
        excess = len(self._times) - _MAX_BUFFERED_RECORDS
        if excess > 0:
            del self._times[:excess]
            del self._clock[:excess]
            del self._all_rates[:excess]

    # Returns the rotation-corrected points (spin-start frame), or None when the
    # buffered gyro does not cover the spin's time window (or the window is empty).
    def deskew(
        self,
        points: np.ndarray,
        timestamps: np.ndarray,
        t0_us: float,
        duration_us: float,
        offset_us: float | None = None,
        lidar_from_imu: np.ndarray | None = None,
    ) -> np.ndarray | None:
        if duration_us <= 0 or len(self._times) < 2 or points.shape[0] == 0:
            return None

        span = self._clock[-1] - self._clock[0]
        if span <= 0:
            return None

        # Point times: sensor clock -> IMU clock (offset) -> µs after the first buffered record.
        # offset_us overrides the configured offset per call — the merged-dual
        # pipeline deskews BOTH sensors' clouds against this one gyro buffer,
        # each with its own measured sensor->IMU clock offset.
        off = self._offset_us if offset_us is None else float(offset_us)
        point_us = t0_us + np.asarray(timestamps, dtype=np.float64) * duration_us
        point_us = (point_us + off - self._times[0]) % _TS_MODULUS
        # A modulo distance larger than half the modulus means "before the buffer".
        point_us = np.where(point_us > _TS_MODULUS / 2, point_us - _TS_MODULUS, point_us)
        first = float(point_us.min())
        last = float(point_us.max())
        if first < 0 or last > span:
            return None

        # Trapezoid integral of ALL THREE gyro axes over the unwrapped clock —
        # the rig's rotation vector since the buffer start (the yaw-only integral
        # was the original deskew; handheld rigs pitch and roll within a spin as
        # hard as they yaw, and every uncorrected tilt smeared its sweep into a
        # facet of the fused scene — the "dodecahedron" room captures). The sign
        # is applied at ingest (_all_rates), so the integral is the rig's own
        # rotation; R(v) applied to the observed point recovers the spin-start
        # frame (the same convention the yaw-only path used: Rz for pure yaw).
        if first == last:
            return points.copy()
        lo, hi = self._window(self._clock[0] + first, self._clock[0] + last)
        clock, integral = self._integrate(lo, hi)
        if np.diff(clock).max() > _MAX_INNER_GAP_S * 1e6:
            return None
        point_us += self._clock[0]
        first += self._clock[0]
        vec = np.empty((points.shape[0], 3), dtype=np.float64)
        for k in range(3):
            vec[:, k] = np.interp(point_us, clock, integral[:, k]) - np.interp(first, clock, integral[:, k])
        # IMU axes -> this lidar's axes. R·integral(w) = integral(R·w) for a fixed R,
        # so rotating the integral is exact.
        mount = self._mount if lidar_from_imu is None else lidar_from_imu
        if mount is not None:
            vec = vec @ mount.T
        return _rotate_points(vec, points)

    # Rotation accumulated between two absolute sensor-clock times (µs), in the
    # lidar's frame at the first time — the IMU-propagated prior the estimator uses
    # between spins. Full 3-axis strapdown integral (handheld rigs tilt, not just
    # yaw); the rotation vector is integrated with the trapezoid rule, accurate
    # for the per-spin windows (~100 ms, a few degrees) this serves.
    # Returns a rotation vector (rad), or None when the gyro does not cover the
    # window (caller falls back to the constant-velocity prior).
    def rotation_between(self, t_a_us: float, t_b_us: float) -> np.ndarray | None:
        if t_b_us <= t_a_us or len(self._times) < 2:
            return None
        a = (t_a_us + self._offset_us - self._times[0]) % _TS_MODULUS
        b = (t_b_us + self._offset_us - self._times[0]) % _TS_MODULUS
        a = a - _TS_MODULUS if a > _TS_MODULUS / 2 else a
        b = b - _TS_MODULUS if b > _TS_MODULUS / 2 else b
        if a < 0 or b <= a or b > self._clock[-1] - self._clock[0]:
            return None

        a += self._clock[0]
        b += self._clock[0]
        clock, integral = self._integrate(*self._window(a, b))
        ia = np.array([np.interp(a, clock, integral[:, k]) for k in range(3)])
        ib = np.array([np.interp(b, clock, integral[:, k]) for k in range(3)])
        vec = ib - ia
        return vec if self._mount is None else self._mount @ vec
