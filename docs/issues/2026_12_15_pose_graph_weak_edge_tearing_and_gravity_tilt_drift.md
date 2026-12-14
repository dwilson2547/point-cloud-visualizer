# Weak odometry edges tear pose graphs and lagged accel EMA lets 6-DOF ICP drift in roll/pitch/Z

**Date:** 2026-12-15  
**Component:** `alignment/pcv_align/graph.py` (`AlignConfig`), `clients/kiss-icp/pcv_kiss_icp/gravity.py` (`GravityAligner`), `clients/kiss-icp/pcv_kiss_icp/imu_prior.py` (`_restore_gravity_tilt`, `register_frame_with_prior`), `clients/kiss-icp/pcv_kiss_icp/odom_worker.py` (`main`)  
**Severity:** High — produced 1.185 m / 83.3° alignment tears in doorways/stairwells and up to 31.8° roll / 28.0° pitch / 1.4 m Z drift on `basement1-bias4`.

---

## Observed symptom

On `basement1-bias4` (a ~10-minute two-floor walk including stairwell and basement):

- `pcv-align` produced local discontinuities of **1.185 m / 83.3°** at `kf 344->345` (batch 3694) and **0.681 m / 49.0°** at `kf 351->352` (batch 3767).
- `basement1-bias4.log` accumulated up to **31.8° roll / 28.0° pitch** and **~1.4 m Z drift**, with single-spin ICP jumps up to **34° / 0.337 m**.

---

## Root cause

### 1. Unfloored odometry-edge information matrices in `pcv-align`

`IncrementalAligner` and `graph.py` scaled odometry-edge stiffness solely from `get_information_matrix_from_point_clouds`. Low-density doorway/stairwell keyframes (`2,797` points at batch 3694) had information ~10× below median, so Open3D's pose-graph optimizer dumped loop-closure tension onto those weak edges, tearing the trajectory.

### 2. Accel-only gravity EMA lag + unconstrained 6-DOF ICP

`GravityAligner` used an accelerometer-only EMA (`tau = 1500 ms`), which lagged quick handheld tilts by 20–30°. Meanwhile `KissICP` solved unconstrained 6-DOF poses with a permissive `20° / 0.5 m` gate, allowing single-spin ICP jumps and gradual roll/pitch accumulation that tilted the world frame and drove Z drift.

---

## Troubleshooting steps taken

1. **Inspected `pcv-align` edge residuals on `basement1-bias4`** — identified that `kf 344->345` and `kf 351->352` had ~10× lower information matrix diagonals than median keyframes.
2. **Analyzed `basement1-bias4.log` pose roll/pitch/Z vs gyro/accel** — observed 20–30° lag in the accel-only EMA during quick tilts and 34° / 0.337 m single-spin ICP jumps passing the `20° / 0.5 m` gate.

---

## Fix

### `alignment/pcv_align/graph.py` — floor odometry-edge stiffness

Added `AlignConfig.min_odom_info_diag = 5000.0` (2× on rotation) to floor odometry-edge information matrices. Re-aligning `basement1-bias4` (`--min-fitness 0.45`, 209 loops) cut the worst alignment discontinuity from **1.185 m** to **0.204 m** and closed the end pose to `[-0.10, 0.01, 0.13] m`.

### `clients/kiss-icp/pcv_kiss_icp/gravity.py`, `imu_prior.py`, `odom_worker.py` — complementary gravity filter and tilt restoration

- Updated `GravityAligner` to a gyro + accel complementary filter so quick tilts are tracked immediately without EMA lag.
- Added `_restore_gravity_tilt` (`imu_prior.py`), decaying residual tilt toward 0° and clamping to ±3° when `imu_gravity` is active.
- Tightened the default ICP-vs-gyro gate from `20.0° / 0.5 m` to `8.0° / 0.25 m`.

---

## Files changed

- `alignment/pcv_align/graph.py` — `AlignConfig.min_odom_info_diag`
- `clients/kiss-icp/pcv_kiss_icp/gravity.py` — `GravityAligner`
- `clients/kiss-icp/pcv_kiss_icp/imu_prior.py` — `_restore_gravity_tilt`, `register_frame_with_prior`
- `clients/kiss-icp/pcv_kiss_icp/odom_worker.py` — default gate `8.0° / 0.25 m`
