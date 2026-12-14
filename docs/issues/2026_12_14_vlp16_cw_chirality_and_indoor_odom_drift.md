# VLP-16 CCW azimuth reflection, 1 m voxel size, and 1.5 m min-range cause ~1 m indoor wall drift and smeared reconstructions

**Date:** 2026-12-14  
**Component:** `src/spin-assembler.ts` (`parseVlp16Firings`), `src/vlp16-packet.ts` (`parseVlp16Packet`), `clients/kiss-icp/pcv_kiss_icp/vlp16.py` (`parse_packet`), `clients/kiss-icp/pcv_kiss_icp/odom_worker.py` (`main`), `src/raw-capture.ts` (`RawCapture.publishSpin`)  
**Severity:** Critical — walls in indoor and handheld captures were off by >1 m, drifted >20°/s even when stationary, and 11% of spins were dropped.

---

## Observed symptom

On real indoor recordings (`roomwave2-3axisb.raw` and `vlp16-batterywalk3-2026-12-13.raw`), reconstructed walls were smeared or offset by large margins:

- `roomwave2-3axisb.log` (stationary start and end, handheld waving in the middle): `end_pos = [0.41, -0.42, 0.95] m`, stationary start-vs-end wall error `med = 1.071 m`, `p90 = 1.596 m`, `rmse = 1.190 m`, and `1,380 / 1,551` spins retained (171 dropped).
- `vlp16-batterywalk3-2026-12-13` / `batterywalk3-prior4`: trajectory Z spanned `[-0.14, 9.43] m` and `ICP` corrections against the IMU prior had `med = 0.73° / 0.035 m`, `p90 = 3.32° / 0.106 m`.

---

## Root cause

### 1. VLP-16 point cloud was mirror-flipped (`y -> -y`), negating IMU X and Z

The VLP-16 sweeps **clockwise** when viewed from above, but all three packet parsers computed `(xy * cos(az), xy * sin(az), z)` (CCW). That reflected every scan across the X axis (`y -> -y`), making the LiDAR frame left-handed.

Least-squares regression of LiDAR angular velocity against BNO085 gyro in `roomwave2-3axisb.raw` measured `diag(-0.948, +0.977, -1.029)` — X and Z were negated relative to the IMU while Y was positive. With `sign: 1`, 3-axis gyro deskew **doubled** within-spin roll and yaw skew instead of removing it, and the IMU prior predicted X and Z rotations in the opposite direction.

### 2. Highway-scale `voxel_size = 1.0 m` and `DEFAULT_MIN_RANGE = 1.5 m`

- `odom_worker.py` defaulted `config.mapping.voxel_size` to `max_range / 100.0 = 1.0 m`, turning indoor room walls into 1 m blocks.
- `src/raw-capture.ts` defaulted `DEFAULT_MIN_RANGE` to `1.5 m`, which discarded `14,297 / 21,968` points per spin (65%, median range `1.17 m`) in `roomwave2-3axisb.raw`. Combined with `voxel_size = 1.0 m`, KISS-ICP drifted even during the first 55 s when the rig was stationary.

### 3. Spin-start/end prior mismatch and per-queued-spin sleep

- `odom_worker.py` integrated `rotation_between(prev_spin_end_us, spin_end_us)` even though `GyroDeskewer.deskew()` transforms points into the **spin-start** frame (`t0_us`).
- `RawCapture.publishSpin` in `src/raw-capture.ts` slept until `Date.now() + 60 ms` *per queued spin* instead of `arrivalWallMs + 60 ms`. Combined with ICP time, this exceeded the 100 ms spin period, filled `MAX_QUEUED_SPINS = 20`, and dropped ~11% of spins.

---

## Troubleshooting steps taken

1. **Checked IMU timestamps and `offset_us` in `roomwave2-3axisb.raw`** — confirmed `offset_us` (`-797804997`) matched wall-clock alignment within ~6 ms (`norm corr = +0.558` at `0 ms` lag).
2. **Re-ran KISS-ICP on `roomwave2-3axisb.raw` with `min_range=0.5, voxel_size=0.2`** — stationary pose std dropped to `0.001 m`, revealing the 3×3 LiDAR-vs-IMU rotation matrix was `diag(-0.948, +0.977, -1.029)`.
3. **Tested `y -> -y` (`CW` azimuth)** — LiDAR-vs-IMU matrix became `diag(+0.982, +0.967, +1.008)` (`+I`), and stationary wall error on `roomwave2-3axisb.raw` dropped from `1.071 m` median to **`0.035 m`** (`3.5 cm`).

---

## Fix

### `src/spin-assembler.ts`, `src/vlp16-packet.ts`, `clients/kiss-icp/pcv_kiss_icp/vlp16.py` — negate Y for clockwise azimuth

```ts
points[count * 3] = xy * Math.cos(azimuth);
points[count * 3 + 1] = -xy * Math.sin(azimuth);
points[count * 3 + 2] = distance * Math.sin(vertical);
```

### `clients/kiss-icp/pcv_kiss_icp/odom_worker.py` — cap default `voxel_size` and align prior to `t0_us`

- Capped default `config.mapping.voxel_size` to `min(0.25, config.data.max_range / 100.0)`.
- Integrated `deskewer.rotation_between(prev_spin_end_us, spin_start_us)` to match `deskew()`'s spin-start frame.

### `src/raw-capture.ts` — restore `DEFAULT_MIN_RANGE = 0.5` and anchor IMU arrival wait

- Set `DEFAULT_MIN_RANGE = 0.5` (handheld walking captures with operator behind the rig pass `--min-range 1.5`).
- Anchored `DESKEW_IMU_ARRIVAL_MARGIN_MS` to `arrivalWallMs` captured when the spin is queued rather than `Date.now()` inside `publishSpin`.

---

## Files changed

- `src/spin-assembler.ts` — `parseVlp16Firings`
- `src/vlp16-packet.ts` — `parseVlp16Packet`
- `clients/kiss-icp/pcv_kiss_icp/vlp16.py` — `parse_packet`
- `clients/kiss-icp/pcv_kiss_icp/odom_worker.py` — `main`
- `src/raw-capture.ts` — `DEFAULT_MIN_RANGE`, `RawCapture.addPacket`, `RawCapture.publishSpin`
- `test/spin-assembler.test.ts` — `parseVlp16Firings` Y-sign assertion
