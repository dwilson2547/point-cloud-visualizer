"""Gravity alignment for the odometry worker.

Low-passes the accelerometer stream (BNO085 wire records, kind 1) into a gravity
reference and, per spin, rotates the frame so the reference maps to +z — every
spin is registered in a gravity-levelled frame. This keeps "up" consistent across
the session (the scan matcher no longer guesses pitch/roll from scan shape) and
hands scene labeling a free vertical axis.

The filter is an exponential moving average over device-ordered samples with
alpha = dt / tau (clamped to 1), so replay pacing does not change its state — only
sample order and timestamps matter. Spins arriving before the filter has seen
tau-worth of accelerometer data are returned unaligned (the caller falls back to
the raw frame and reports imu_gravity: false).
"""

from __future__ import annotations

import numpy as np

ACCEL_KIND = 1
_TS_MODULUS = 1 << 32


class GravityAligner:
    def __init__(self, tau_ms: float = 1500.0):
        if tau_ms <= 0:
            raise ValueError(f"tau_ms must be positive, got {tau_ms}")
        self._tau_us = float(tau_ms) * 1000.0
        self._g: np.ndarray | None = None  # EMA of the accel vector, m/s^2
        self._last_ts: float | None = None  # raw u32 µs of the last applied sample
        self._seen_us = 0.0  # total accel stream time folded into the filter

    @property
    def warm(self) -> bool:
        return self._seen_us >= self._tau_us

    def add_records(self, blob: bytes) -> None:
        if len(blob) % 20 != 0:
            return
        records = np.frombuffer(blob, dtype=_RECORD_DTYPE)
        accel = records[records["kind"] == ACCEL_KIND]
        if accel.size == 0:
            return
        for ts, x, y, z in zip(accel["ts_us"], accel["x"], accel["y"], accel["z"]):
            ts = float(ts)
            if self._g is None:
                self._g = np.array([float(x), float(y), float(z)])
                self._last_ts = ts
                continue
            dt = (ts - self._last_ts) % _TS_MODULUS
            self._last_ts = ts
            if dt <= 0 or dt > 1_000_000:  # drop absurd gaps instead of trusting them
                continue
            self._seen_us += dt
            alpha = min(1.0, dt / self._tau_us)
            self._g = (1.0 - alpha) * self._g + alpha * np.array(
                [float(x), float(y), float(z)]
            )

    # Returns the gravity-levelled copy of `points`, or None while the filter is
    # still warming up (caller registers the raw frame instead).
    def align(self, points: np.ndarray) -> np.ndarray | None:
        if self._g is None or not self.warm:
            return None
        g = self._g
        norm = float(np.linalg.norm(g))
        if norm < 1.0:  # free-fall / garbage: no usable reference
            return None
        u = g / norm
        # Minimal rotation mapping the gravity direction onto +z (Rodrigues).
        v = np.array([u[1], -u[0], 0.0])  # u x z_hat
        s = float(np.linalg.norm(v))
        c = float(u[2])
        if s < 1e-9:  # already level (either pole)
            if c > 0:
                return points
            # upside down: 180° about x — degenerate for this rig, refuse
            return None
        k = v / s
        kx = np.array([0.0, -k[2], k[1]])
        ky = np.array([k[2], 0.0, -k[0]])
        kz = np.array([-k[1], k[0], 0.0])
        kmat = np.array([kx, ky, kz])
        # Rodrigues about unit axis k by angle theta (sin = s, cos = c): maps u to z_hat.
        rotation = np.eye(3) + kmat * s + kmat @ kmat * (1.0 - c)
        corrected = points.copy()
        corrected[:, :3] = points[:, :3] @ rotation.T
        return corrected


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
