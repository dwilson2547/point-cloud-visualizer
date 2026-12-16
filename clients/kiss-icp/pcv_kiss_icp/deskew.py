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
        self._axis = "xyz".index(yaw_axis)
        self._sign = float(sign)
        self._offset_us = float(offset_us)
        self._bias = bias
        self._mount = lidar_from_imu  # 3x3, None = IMU axes are the lidar axes
        self._times: list[float] = []  # raw u32 µs, arrival order
        self._rates: list[float] = []  # yaw-axis gyro, rad/s (deskew)
        self._all_rates: list[tuple[float, float, float]] = []  # full 3-axis (estimator prior)

    @property
    def buffered(self) -> int:
        return len(self._times)

    @property
    def bias(self) -> GyroBiasEstimator | None:
        return self._bias

    # The buffered rates with the current bias estimate subtracted: the strapdown
    # reference the integrals below consume. The bias converges over seconds to
    # minutes while the buffer spans ~a minute, so per-sample staleness is well
    # under the 0.011° a spin window of the measured 0.112 °/s bias accumulates.
    def _corrected_rates(self) -> np.ndarray:
        rates3 = np.asarray(self._all_rates, dtype=np.float64)  # (N, 3), sign included
        if self._bias is not None:
            rates3 = rates3 - self._bias.bias
        return rates3

    def add_records(self, blob: bytes) -> None:
        if len(blob) % IMU_RECORD_BYTES != 0:
            return
        records = np.frombuffer(blob, dtype=_RECORD_DTYPE)
        gyro = records[records["kind"] == GYRO_KIND]
        if gyro.size == 0:
            return
        self._times.extend(float(t) for t in gyro["ts_us"])
        self._rates.extend(float(r) for r in gyro["xyz"[self._axis]])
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
        offset_us: float | None = None,
        lidar_from_imu: np.ndarray | None = None,
    ) -> np.ndarray | None:
        if duration_us <= 0 or len(self._times) < 2 or points.shape[0] == 0:
            return None

        raw = np.asarray(self._times, dtype=np.float64)
        # Unwrap relative to the first buffered sample (deltas are modulo-2^32).
        steps_us = np.diff(raw) % _TS_MODULUS
        unwrapped = np.empty_like(raw)
        unwrapped[0] = 0.0
        np.cumsum(steps_us, out=unwrapped[1:])
        span = unwrapped[-1]
        if span <= 0:
            return None

        # Point times: sensor clock -> IMU clock (offset) -> unwrapped buffer frame.
        # offset_us overrides the configured offset per call — the merged-dual
        # pipeline deskews BOTH sensors' clouds against this one gyro buffer,
        # each with its own measured sensor->IMU clock offset.
        off = self._offset_us if offset_us is None else float(offset_us)
        point_us = t0_us + np.asarray(timestamps, dtype=np.float64) * duration_us
        point_us = (point_us + off - raw[0]) % _TS_MODULUS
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
        dt = steps_us / 1e6
        if first == last:
            return points.copy()
        lo = int(np.searchsorted(unwrapped, first, side="right")) - 1
        hi = int(np.searchsorted(unwrapped, last, side="left")) + 1
        if dt[lo : max(lo + 1, hi - 1)].max() > _MAX_INNER_GAP_S:
            return None
        rates3 = self._corrected_rates()  # bias-subtracted, sign included
        integral = np.empty((len(raw), 3), dtype=np.float64)
        integral[0] = 0.0
        np.cumsum(
            0.5 * (rates3[:-1] + rates3[1:]) * dt[:, None],
            axis=0,
            out=integral[1:],
        )
        base = np.array([np.interp(first, unwrapped, integral[:, k]) for k in range(3)])
        vec = np.empty((points.shape[0], 3), dtype=np.float64)
        for k in range(3):
            vec[:, k] = np.interp(point_us, unwrapped, integral[:, k]) - base[k]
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
        raw = np.asarray(self._times, dtype=np.float64)
        rates = self._corrected_rates()  # bias-subtracted, sign included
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
        vec = ib - ia
        return vec if self._mount is None else self._mount @ vec
