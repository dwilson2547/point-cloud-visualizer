# Opening the ESP32 CDC port after `measure-deskew-offset` resets `micros()` and invalidates `imu_deskew.offset_us`

**Date:** 2026-12-15  
**Component:** `scripts/measure-deskew-offset.ts`, `src/vlp16-forwarder.ts`, `scripts/replay-raw-capture.ts`  
**Severity:** High — caused the first ~93 s of `vlp16-basement1-2026-12-15` to run un-deskewed (84.5% coverage instead of 99.9%) and degraded initial alignment.

---

## Observed symptom

In `vlp16-basement1-2026-12-15`, the first ~93 s of spins had `imu_deskew: false` (84.5% coverage overall), initially misattributed to a "warm-up" period. Re-running `pcv-align` on the live capture only accepted 127 loops with up to `7.00 m` correction.

---

## Root cause

### ESP32 USB CDC reset on port open shifts `micros()` relative to the pre-measured offset

Re-deriving `offset_us` directly from `vlp16-basement1-2026-12-15.raw` (comparing the last lidar packet sensor timestamp against the last gyro record, both wall-stamped) showed the true offset was stable at **`-13,481,337 µs`** across the entire capture. However, the live `create_session` config carried **`-106,795,212 µs`** — wrong by **`+93.3 s`**.

When `src/vlp16-forwarder.ts` opened the ESP32-S3 USB CDC port after `scripts/measure-deskew-offset.ts` released it, the CDC open/DTR transition reset the ESP32, restarting `micros()` at 0 and invalidating the pre-measured constant.

---

## Troubleshooting steps taken

1. **Compared wall-clock timestamps of LiDAR packets and IMU records inside `vlp16-basement1-2026-12-15.raw`** — ruled out a buffer warm-up delay; proved `offset_us` was constant at `-13,481,337 µs` from start to finish, 93.3 s away from the configured `-106,795,212 µs`.
2. **Replayed the journal with `--imu-deskew-offset-us -13481337`** — deskew coverage jumped from `84.5%` to **`99.9%`** from the first spin, `pcv-align` accepted `205` loops (up from `127`) with max correction `3.05 m` (down from `7.00 m`), and ray-clean retention rose from `28.3%` to `39.4%`.

---

## Fix

### `scripts/replay-raw-capture.ts` — add `--imu-deskew-offset-us` override

Added `--imu-deskew-offset-us` to override `raw_capture.odometry.imu_deskew.offset_us` at replay time so captures with a stale offset can be rescued without re-capturing.

*(Follow-up noted in `CHANGELOG.md` 0.9.7: have the forwarder self-measure the offset at startup instead of trusting a pre-passed constant from a separate process.)*

---

## Files changed

- `scripts/replay-raw-capture.ts` — `--imu-deskew-offset-us` CLI flag
