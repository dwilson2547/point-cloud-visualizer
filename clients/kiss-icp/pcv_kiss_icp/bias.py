"""Online gyro-bias estimation for the odometry worker.

The BNO085's raw gyro carries a constant per-axis bias (measured on the
2026-12-15 basement capture: x −0.149, y −0.057, z +0.112 °/s while parked,
stable to 1% over 11 minutes). The estimator integrates that gyro
(deskew + between-spin prior), so the bias integrates too: 0.112 °/s over a
683 s walk is +76.5° of pure yaw error — matching the 85° sustained yaw
correction the pose-graph optimizer needed on that capture's final ascent.

The fix is the classic strapdown one: estimate the bias while the rig is
STATIONARY (zero angular-rate update, ZUPT) and subtract it before every
integration. Stationary detection runs on the same gyro stream the deskewer
buffers: a trailing window is stationary when every axis's window MEAN is
within the motion threshold of a reference AND every axis's window STD is
below its own threshold. Means matter because the lidar's motor vibrates a
parked rig hard enough that gyro x can show a 0.06 rad/s std while its mean
stays at the bias (the vibration averages out); stds matter because a slow
deliberate sweep — the operator's scanning technique — keeps window means
small while gait wobble keeps window stds large.

The reference starts at zero, and a sensor whose bias is larger than the
threshold would never get an estimate that way (ICM-42688-P: ±0.5 °/s typical
against a 0.57 °/s threshold). So the reference is set by a RUN: several steady
windows in a row with the same mean. A bias is constant and a hand-held turn is
not. The std gate alone cannot tell them apart: on the recorded walks about one
moving second in ten is as steady as a parked one.

The first run sets both the estimate and the reference. After that the
reference stays put, so slow turning cannot drag the estimate along with it,
and only a much longer run (replace_windows) that reads something else moves it.
A machine-steady turn slower than max_bias_rad_s (a motorised turntable) before
the first park would be mistaken for a bias.

Each stationary window becomes ONE bias observation
(windows are non-overlapping: observations fire at most once per window_s
of timeline — re-testing a sliding window per 10 Hz batch would multiply a
single misdetected second into ten EMA pulls) fed to a slow EMA. The EMA
time constant bounds how fast a misdetected window can inject error, while
a parked minute — the capture runbook's standard start — converges the
estimate to within a few percent.

Bias is estimated in the sensor's signed frame (the same sign convention
the deskewer applies at ingest), so it subtracts directly from the buffered
rates. ICP-feedback bias refinement (correcting a mid-walk temperature
drift) is deliberately NOT here: per-spin ICP corrections are far noisier
than the 0.011° a 100 ms window of this bias accumulates, so that feedback
would inject scan-matching noise into the reference. Revisit only if a
capture ever shows mid-walk bias drift the parked-start estimate misses.
"""

from __future__ import annotations

import sys

import numpy as np

_TS_MODULUS = 1 << 32
_WARN_STEADY_WINDOWS = 20


class GyroBiasEstimator:
    def __init__(
        self,
        tau_s: float = 10.0,
        stationary_rad_s: float = 0.01,
        window_s: float = 1.0,
        min_window_s: float = 0.8,
        stationary_std_rad_s: float = 0.09,
        run_windows: int = 5,
        run_agree_rad_s: float = 0.00175,  # 0.1 °/s, largest minus smallest mean
        replace_windows: int = 15,
        max_bias_rad_s: float = 0.052,  # 3 °/s
    ):
        if tau_s <= 0.0:
            raise ValueError(f"tau_s must be positive, got {tau_s!r}")
        if stationary_rad_s <= 0.0:
            raise ValueError(f"stationary_rad_s must be positive, got {stationary_rad_s!r}")
        if stationary_std_rad_s <= 0.0:
            raise ValueError(f"stationary_std_rad_s must be positive, got {stationary_std_rad_s!r}")
        if window_s <= 0.0 or min_window_s > window_s:
            raise ValueError(f"window_s must be positive and >= min_window_s, got {window_s!r}")
        if run_windows < 2:
            raise ValueError(f"run_windows must be at least 2, got {run_windows!r}")
        if replace_windows < run_windows:
            raise ValueError(f"replace_windows must be >= run_windows, got {replace_windows!r}")
        self._tau_s = float(tau_s)
        self._stationary_rad_s = float(stationary_rad_s)
        self._stationary_std_rad_s = float(stationary_std_rad_s)
        self._window_s = float(window_s)
        self._min_window_s = float(min_window_s)
        self._run_windows = int(run_windows)
        self._run_agree_rad_s = float(run_agree_rad_s)
        self._replace_windows = int(replace_windows)
        # A configured threshold above the cap would otherwise never be reached.
        self._max_bias_rad_s = max(float(max_bias_rad_s), self._stationary_rad_s)
        self._reference = np.zeros(3, dtype=np.float64)  # what the motion threshold is measured from
        self._confirmed = False  # the reference came from a run
        self._run: list[np.ndarray] = []  # means of the latest steady windows in a row
        self._steady = 0  # steady windows in a row, for the warning
        self._elsewhere = 0  # windows in a row whose run reads something other than the reference
        self.bias = np.zeros(3, dtype=np.float64)  # rad/s, signed sensor frame
        self._times: list[float] = []  # unwrapped µs on the estimator's own timeline
        self._rates: list[tuple[float, float, float]] = []
        self._last_raw: float | None = None  # last raw u32 µs seen (batch-gap math)
        self._last_obs_us: float | None = None  # timeline position of the last window test
        self._observations = 0

    @property
    def observations(self) -> int:
        return self._observations

    # Feed one batch of gyro samples exactly as the deskewer sees them: times are
    # raw u32 µs (wrapping), rates are sign-corrected 3-axis rad/s.
    def add_samples(self, times_us: np.ndarray, rates: np.ndarray) -> None:
        if len(times_us) == 0:
            return
        raw = np.asarray(times_us, dtype=np.float64)
        steps = np.diff(raw) % _TS_MODULUS
        # Batch boundary: the gap to the previous batch's last sample counts on
        # the timeline too (a stationary window must not span a dead stream).
        base = self._times[-1] if self._times else 0.0
        if self._last_raw is not None:
            base += (raw[0] - self._last_raw) % _TS_MODULUS
        unwrapped = np.empty_like(raw)
        unwrapped[0] = base
        np.cumsum(steps, out=unwrapped[1:])
        # cumsum starts at zero; the batch's position on the timeline is base.
        unwrapped[1:] += base
        self._last_raw = float(raw[-1])
        self._times.extend(float(t) for t in unwrapped)
        self._rates.extend((float(r[0]), float(r[1]), float(r[2])) for r in rates)

        # Trim behind the trailing window; then test it when it is long enough.
        window_us = self._window_s * 1e6
        cutoff = self._times[-1] - window_us
        if self._times[0] < cutoff:
            drop = int(np.searchsorted(self._times, cutoff))
            del self._times[:drop]
            del self._rates[:drop]
        span_us = self._times[-1] - self._times[0]
        if span_us < self._min_window_s * 1e6:
            return
        # Non-overlapping windows: at most one test per window_s of timeline,
        # so a single misdetected second of slow motion costs a single EMA pull
        # instead of one per 10 Hz batch re-testing the same sliding window.
        if self._last_obs_us is not None and self._times[-1] - self._last_obs_us < window_us:
            return
        samples = np.asarray(self._rates, dtype=np.float64)
        mean = np.mean(samples, axis=0)
        if self._last_obs_us is not None and self._times[-1] - self._last_obs_us > 2 * window_us:
            self._break_run()  # samples are missing: the rig may have moved
        self._last_obs_us = self._times[-1]
        self._test_window(mean, samples.std(axis=0))

    def _break_run(self) -> None:
        self._run = []
        self._steady = 0
        self._elsewhere = 0

    def _test_window(self, mean: np.ndarray, std: np.ndarray) -> None:
        if np.any(std >= self._stationary_std_rad_s) or np.any(np.abs(mean) >= self._max_bias_rad_s):
            self._break_run()
            return
        self._steady += 1
        self._run = [*self._run, mean][-self._run_windows :]
        agrees = (
            len(self._run) == self._run_windows
            and np.ptp(self._run, axis=0).max() < self._run_agree_rad_s
        )
        near = np.all(np.abs(mean - self._reference) < self._stationary_rad_s)
        self._elsewhere = self._elsewhere + 1 if agrees and not near else 0
        # The run's own windows count toward the replacement length.
        replace = self._elsewhere > self._replace_windows - self._run_windows
        if agrees and (replace or not self._confirmed):
            self._reference = np.mean(self._run, axis=0)
            self._confirmed = True
            self._elsewhere = 0
            self._observations += 1
            self.bias = self._reference.copy()
        elif near:
            self.observe(mean)
        if self._steady == _WARN_STEADY_WINDOWS and self._observations == 0:
            print(
                f"gyro bias: {self._steady} steady seconds in a row but never {self._run_windows} alike, "
                f"so no offset is known (last mean {np.round(np.degrees(mean), 2).tolist()} deg/s); "
                f"the gyro is used uncorrected",
                file=sys.stderr,
                flush=True,
            )

    # One stationary-window observation: the window's mean rate per axis IS the
    # bias (true rotation is zero, vibration averages out). EMA toward it.
    def observe(self, mean_rates: np.ndarray) -> None:
        self._observations += 1
        # First observation seeds directly; afterwards the EMA smooths.
        if self._observations == 1:
            self.bias = np.asarray(mean_rates, dtype=np.float64).copy()
            return
        alpha = self._window_s / (self._tau_s + self._window_s)
        self.bias = self.bias + alpha * (np.asarray(mean_rates, dtype=np.float64) - self.bias)
