# Dual-head transform had the hinge on the wrong axis, and the gyro was applied in the wrong frame

**Date:** 2026-12-16
**Component:** `src/dual-head-extrinsics.ts`, `alignment/pcv_align/dual_calibrate.py`, gyro deskew and gravity alignment (`clients/kiss-icp`)
**Severity:** High — sensor B's points were merged about 119° away from where they belong, and deskew made fast turns worse instead of better.

---

## Observed symptom

Calibrating the dual head never converged, and merged clouds did not line up. Nothing failed: the replay
paired spins, stored every batch and produced a room-scale trajectory.

## Root cause

**Hinge axis.** The two lidars tilt 90° apart about a hinge line. The code took that line as each
sensor's y axis (`Ry(-90°)`); as bolted it is x (`Rx(-90°)`). The CAD numbers are identical for both, so
they could not show the mistake, and the "nominal" had been marked verified on the strength of them.

**IMU frame.** The IMU sits level on the head and the lidars lean 45°. Deskew and gravity alignment used
its readings as if the axes were parallel. That was right for the old single upright lidar and wrong for
both dual-head lidars.

Both survived because the checks in place (pairing rate, batch count, path length) pass for any rigid
transform.

## How it was found

Project both lidars into one range image and count the directions where they report the same range. It
needs no odometry and no map.

| transform (walk 4, 110 s) | agreement |
|---|---|
| hinge on y (old) | 0.078 |
| hinge on x, nominal | 0.715 |
| hinge on x, measured | 0.774 |

| deskew (walk 1, turning faster than 25°/s) | agreement |
|---|---|
| none | 0.682 |
| IMU axes taken as lidar axes (old) | 0.643 |
| IMU mount applied | 0.838 |

Odometry totals are not a substitute: path and net displacement on these walks move by tens of percent
on tiny input changes.

Measure where both lidars see the room. Early in walk 4 the rig is parked with part of each belt blank,
and a wrong transform can score on almost no shared directions; the test requires 50,000.

## Fix

- `NOMINAL_DUAL_HEAD_AB` corrected, `MEASURED_DUAL_HEAD_AB` added and used by the merged replay.
- `lidar_from_imu_xyzw` carries the IMU mount from the forwarder (`--lidar-from-imu-xyzw`) through the
  protocol to deskew and gravity alignment. Omitted means parallel axes, so single-head captures and old
  recordings behave as before.
- `test/dual-head-extrinsics.test.ts` runs the agreement check on the recorded walk;
  `clients/kiss-icp/tests/test_mount.py` covers the mount math; `alignment/tests/test_dual_calibrate.py`
  checks that the Python and TypeScript nominals match.

## Still open

- The IMU's heading on the plate is known to about ±10° (walk 1). A capture with deliberate pitch and
  roll would pin it.
- The fit that produced the measured transform was a one-off script and is not in the repo.
