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
"""

from __future__ import annotations

import numpy as np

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


class GyroDeskewer:
    def __init__(self, yaw_axis: str = "z", sign: float = 1.0, offset_us: float = 0.0):
        if yaw_axis not in "xyz":
            raise ValueError(f"yaw_axis must be x, y or z, got {yaw_axis!r}")
        self._axis = "xyz".index(yaw_axis)
        self._sign = float(sign)
        self._offset_us = float(offset_us)
        self._times: list[float] = []  # raw u32 µs, arrival order
        self._rates: list[float] = []  # yaw-axis gyro, rad/s (deskew)
        self._all_rates: list[tuple[float, float, float]] = []  # full 3-axis (estimator prior)

    @property
    def buffered(self) -> int:
        return len(self._times)

    def add_records(self, blob: bytes) -> None:
        if len(blob) % IMU_RECORD_BYTES != 0:
            return
        records = np.frombuffer(blob, dtype=_RECORD_DTYPE)
        gyro = records[records["kind"] == GYRO_KIND]
        if gyro.size == 0:
            return
        self._times.extend(float(t) for t in gyro["ts_us"])
        self._rates.extend(float(r) for r in gyro["xyz"[self._axis]])
        # The full 3-axis rates: all axes share the calibrated sign (the right-handed
        # BNO085 frame matches the lidar frame — the yaw calibration pins z, and x/y
        # follow from the rigid, axis-aligned mount).
        self._all_rates.extend(
            (self._sign * float(r[0]), self._sign * float(r[1]), self._sign * float(r[2]))
            for r in zip(gyro["x"], gyro["y"], gyro["z"])
        )
        excess = len(self._times) - _MAX_BUFFERED_RECORDS
        if excess > 0:
            del self._times[:excess]
            del self._rates[:excess]
            del self._all_rates[:excess]

    # Returns the rotation-corrected points (spin-start frame), or None when the
    # buffered gyro does not cover the spin's time window (or the window is empty).
    def deskew(
        self,
        points: np.ndarray,
        timestamps: np.ndarray,
        t0_us: float,
        duration_us: float,
    ) -> np.ndarray | None:
        if duration_us <= 0 or len(self._times) < 2 or points.shape[0] == 0:
            return None

        raw = np.asarray(self._times, dtype=np.float64)
        rates = np.asarray(self._rates, dtype=np.float64)
        # Unwrap relative to the first buffered sample (deltas are modulo-2^32).
        steps_us = np.diff(raw) % _TS_MODULUS
        unwrapped = np.empty_like(raw)
        unwrapped[0] = 0.0
        np.cumsum(steps_us, out=unwrapped[1:])
        span = unwrapped[-1]
        if span <= 0:
            return None

        # Point times: sensor clock -> IMU clock (offset) -> unwrapped buffer frame.
        point_us = t0_us + np.asarray(timestamps, dtype=np.float64) * duration_us
        point_us = (point_us + self._offset_us - raw[0]) % _TS_MODULUS
        # A modulo distance larger than half the modulus means "before the buffer".
        point_us = np.where(point_us > _TS_MODULUS / 2, point_us - _TS_MODULUS, point_us)
        first = float(point_us.min())
        last = float(point_us.max())
        if first < 0 or last > span:
            return None

        # Trapezoid integral of the yaw rate over the buffered samples.
        dt = steps_us / 1e6
        if first == last:
            return points.copy()
        lo = int(np.searchsorted(unwrapped, first, side="right")) - 1
        hi = int(np.searchsorted(unwrapped, last, side="left")) + 1
        if dt[lo : max(lo + 1, hi - 1)].max() > _MAX_INNER_GAP_S:
            return None
        integral = np.empty_like(unwrapped)
        integral[0] = 0.0
        np.cumsum(0.5 * (rates[:-1] + rates[1:]) * dt, out=integral[1:])

        # Rotation accumulated since the spin's first point, in the lidar frame.
        theta = self._sign * np.interp(point_us, unwrapped, integral)
        theta -= np.interp(first, unwrapped, integral)

        cos_t = np.cos(theta)
        sin_t = np.sin(theta)
        corrected = points.copy()
        x = points[:, 0]
        y = points[:, 1]
        # Rz(theta) * p: a static world point appears in the sensor frame rotated by
        # -theta while the rig rotates +theta since the spin's first point, so the
        # inverse rotation recovers the spin-start frame.
        corrected[:, 0] = x * cos_t - y * sin_t
        corrected[:, 1] = x * sin_t + y * cos_t
        return corrected

    # Rotation accumulated between two absolute sensor-clock times (µs), in the
    # body frame of the first time — the IMU-propagated prior the estimator uses
    # between spins. Full 3-axis strapdown integral (handheld rigs tilt, not just
    # yaw); the rotation vector is integrated with the trapezoid rule, accurate
    # for the per-spin windows (~100 ms, a few degrees) this serves.
    # Returns a rotation vector (rad), or None when the gyro does not cover the
    # window (caller falls back to the constant-velocity prior).
    def rotation_between(self, t_a_us: float, t_b_us: float) -> np.ndarray | None:
        if t_b_us <= t_a_us or len(self._times) < 2:
            return None
        raw = np.asarray(self._times, dtype=np.float64)
        rates = np.asarray(self._all_rates, dtype=np.float64)
        steps_us = np.diff(raw) % _TS_MODULUS
        unwrapped = np.empty_like(raw)
        unwrapped[0] = 0.0
        np.cumsum(steps_us, out=unwrapped[1:])

        a = (t_a_us + self._offset_us - raw[0]) % _TS_MODULUS
        b = (t_b_us + self._offset_us - raw[0]) % _TS_MODULUS
        a = a - _TS_MODULUS if a > _TS_MODULUS / 2 else a
        b = b - _TS_MODULUS if b > _TS_MODULUS / 2 else b
        if a < 0 or b > unwrapped[-1]:
            return None

        # Per-sample trapezoid integrals of all three axes over the unwrapped clock.
        dt = steps_us / 1e6
        integral = np.empty((len(raw), 3), dtype=np.float64)
        integral[0] = 0.0
        np.cumsum(
            0.5 * (rates[:-1] + rates[1:]) * dt[:, None],
            axis=0,
            out=integral[1:],
        )
        ia = np.array([np.interp(a, unwrapped, integral[:, k]) for k in range(3)])
        ib = np.array([np.interp(b, unwrapped, integral[:, k]) for k in range(3)])
        return ib - ia
