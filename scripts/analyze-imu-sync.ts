// Offline IMU↔lidar synchronization analysis for a raw capture session
// (docs/vlp16-moving-odometry.md § Fusion plan, step 1).
//
// Reads the session's .imu sidecar (device-clock IMU records) and batch log
// (wall-clock publish timestamps + KISS-ICP poses) and produces the rig's
// fusion constants:
//   - which gyro axis is the lidar's yaw axis, and its sign,
//   - the constant offset between the ESP32 clock and the server wall clock
//     (the bridge the deskew stage uses to map per-point lidar µs to IMU µs),
//   - correlation quality, so a bad estimate is visible rather than silent.
//
// Usage: npx tsx scripts/analyze-imu-sync.ts --session-id <id> [--data-dir data]
//
// Method: the lidar path gives a yaw series sampled once per spin (~10 Hz) on
// the server wall clock; the IMU gives 200 Hz gyro rate on the ESP32 clock.
// Both are resampled onto a 50 Hz relative-time grid and cross-correlated
// over ±2 s of lag; the peak picks the axis, the sign and the offset.
// Publish-time jitter (worker turnaround + queueing) averages out over the
// capture.

import fs from 'node:fs';
import path from 'node:path';

import { readImuLog, IMU_KIND_ACCEL, IMU_KIND_GYRO } from '../src/imu-log.js';
import { replayLog } from '../src/batch-log.js';

const DEG = 57.29577951308232;

function parseArgs(argv: string[]): { sessionId: string; dataDir: string } {
  const values = new Map<string, string>();
  for (let i = 0; i < argv.length; i += 2) {
    values.set(argv[i], argv[i + 1] ?? '');
  }
  const sessionId = values.get('--session-id');
  if (!sessionId) {
    throw new Error('usage: analyze-imu-sync.ts --session-id <id> [--data-dir data]');
  }
  return { sessionId, dataDir: values.get('--data-dir') ?? 'data' };
}

function quaternionYawDeg(q: [number, number, number, number]): number {
  const [x, y, z, w] = q;
  return DEG * Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
}

function loadLidar(logPath: string): Array<{ t: number; yawDeg: number }> {
  const out: Array<{ t: number; yawDeg: number }> = [];
  replayLog(logPath, 0, (record) => {
    const t = Date.parse(record.header.timestamp);
    if (Number.isFinite(t)) {
      out.push({ t, yawDeg: quaternionYawDeg(record.header.pose.rotation_xyzw) });
    }
  });
  return out;
}

// Linear resample of (relative µs, value) pairs onto a fixed grid.
function resample(series: Array<{ t: number; v: number }>, dtUs: number, count: number): Float64Array {
  const out = new Float64Array(count);
  let index = 0;
  for (let i = 0; i < count; i += 1) {
    const t = i * dtUs;
    while (index + 1 < series.length && series[index + 1].t < t) index += 1;
    if (index + 1 >= series.length) {
      out[i] = series[series.length - 1]?.v ?? 0;
      continue;
    }
    const a = series[index];
    const b = series[index + 1];
    const span = b.t - a.t;
    const alpha = span > 0 ? (t - a.t) / span : 0;
    out[i] = a.v + (b.v - a.v) * Math.min(1, Math.max(0, alpha));
  }
  return out;
}

function differentiate(samples: Float64Array, dtSec: number): Float64Array {
  const out = new Float64Array(samples.length);
  for (let i = 1; i < samples.length - 1; i += 1) {
    out[i] = (samples[i + 1] - samples[i - 1]) / (2 * dtSec);
  }
  if (samples.length > 2) {
    out[0] = out[1];
    out[samples.length - 1] = out[samples.length - 2];
  }
  return out;
}

// Pearson correlation of a[i] against b[i + lag], over the valid index range.
function corr(a: Float64Array, b: Float64Array, lag: number): number {
  const lo = Math.max(0, -lag);
  const hi = Math.min(a.length, b.length - lag);
  const n = hi - lo;
  if (n < 20) return 0;
  let sa = 0;
  let sb = 0;
  let saa = 0;
  let sbb = 0;
  let sab = 0;
  for (let i = lo; i < hi; i += 1) {
    const x = a[i];
    const y = b[i + lag];
    sa += x;
    sb += y;
    saa += x * x;
    sbb += y * y;
    sab += x * y;
  }
  const cov = sab / n - (sa / n) * (sb / n);
  const varA = saa / n - (sa / n) ** 2;
  const varB = sbb / n - (sb / n) ** 2;
  if (varA <= 0 || varB <= 0) return 0;
  return cov / Math.sqrt(varA * varB);
}

function mean(values: number[]): number {
  return values.length ? values.reduce((a, b) => a + b, 0) / values.length : 0;
}

function main(): void {
  const options = parseArgs(process.argv.slice(2));
  const imuPath = path.join(options.dataDir, 'log', `${options.sessionId}.imu`);
  const logPath = path.join(options.dataDir, 'log', `${options.sessionId}.log`);
  if (!fs.existsSync(imuPath) || !fs.existsSync(logPath)) {
    throw new Error(`session ${options.sessionId} needs both .imu and .log under ${options.dataDir}/log`);
  }
  const imu = readImuLog(imuPath);
  const spins = loadLidar(logPath);
  if (imu.records.length < 500 || spins.length < 50) {
    throw new Error(`not enough data: ${imu.records.length} imu records, ${spins.length} spins`);
  }
  console.log(`session ${options.sessionId}: ${imu.records.length} imu records, ${spins.length} spins`);

  const gyro: Record<'x' | 'y' | 'z', Array<{ t: number; v: number }>> = { x: [], y: [], z: [] };
  for (const r of imu.records) {
    if (r.kind === IMU_KIND_GYRO) {
      gyro.x.push({ t: r.tsUs, v: r.x });
      gyro.y.push({ t: r.tsUs, v: r.y });
      gyro.z.push({ t: r.tsUs, v: r.z });
    }
  }
  const accel = imu.records.filter((r) => r.kind === IMU_KIND_ACCEL);

  // Relative-time series: µs since each source's first sample.
  const imuT0 = gyro.x[0].t;
  const lidarT0 = spins[0].t * 1000;
  const imuSpan = gyro.x[gyro.x.length - 1].t - imuT0;
  const lidarSpan = (spins[spins.length - 1].t - spins[0].t) * 1000;
  const dtUs = 20_000; // 50 Hz grid
  const count = Math.floor(Math.min(imuSpan, lidarSpan) / dtUs);
  const dtSec = dtUs / 1e6;
  console.log(`  imu span ${(imuSpan / 1e6).toFixed(1)}s, lidar span ${(lidarSpan / 1e6).toFixed(1)}s, analysis window ${(count * dtSec) | 0}s`);

  const lidarYaw = resample(
    spins.map((s) => ({ t: s.t * 1000 - lidarT0, v: s.yawDeg })),
    dtUs,
    count,
  );
  const lidarRate = differentiate(lidarYaw, dtSec); // deg/s

  // Motion masks: the captures are mostly stationary, which buries a short
  // rotation segment in the correlation baseline. The IMU's active samples
  // define the mask; for each lag the lidar series is read at the shifted
  // position, so a correct alignment puts the lidar's motion right where the
  // mask is.
  const gyroMag = resample(
    gyro.x.map((s, i) => ({
      t: s.t - imuT0,
      v: Math.hypot(s.v, gyro.y[i].v, gyro.z[i].v),
    })),
    dtUs,
    count,
  );
  const motionThreshold = 0.15; // rad/s on any axis
  const mask: boolean[] = new Array(count).fill(false);
  for (let i = 0; i < count; i += 1) {
    if (gyroMag[i] > motionThreshold) {
      for (let j = Math.max(0, i - Math.ceil(3e6 / dtUs)); j <= Math.min(count - 1, i + Math.ceil(3e6 / dtUs)); j += 1) {
        mask[j] = true;
      }
    }
  }
  const maskCount = mask.filter(Boolean).length;
  console.log(`  imu motion window: ${maskCount * dtSec | 0}s of active samples (padded)`);

  function maskedCorr(a: Float64Array, b: Float64Array, lag: number): number {
    const lo = Math.max(0, -lag);
    const hi = Math.min(a.length, b.length - lag);
    let n = 0;
    let sa = 0;
    let sb = 0;
    let saa = 0;
    let sbb = 0;
    let sab = 0;
    for (let i = lo; i < hi; i += 1) {
      if (!mask[i]) continue;
      const x = a[i];
      const y = b[i + lag];
      sa += x;
      sb += y;
      saa += x * x;
      sbb += y * y;
      sab += x * y;
      n += 1;
    }
    if (n < 40) return 0;
    const cov = sab / n - (sa / n) * (sb / n);
    const varA = saa / n - (sa / n) ** 2;
    const varB = sbb / n - (sb / n) ** 2;
    if (varA <= 0 || varB <= 0) return 0;
    return cov / Math.sqrt(varA * varB);
  }

  let best: { axis: 'x' | 'y' | 'z'; sign: 1 | -1; lagSamples: number; correlation: number } | null = null;
  const perAxis: Array<{ axis: string; sign: number; lag: number; corr: number }> = [];
  for (const axis of ['x', 'y', 'z'] as const) {
    const bias = mean(gyro[axis].map((s) => s.v));
    const rate = resample(
      gyro[axis].map((s) => ({ t: s.t - imuT0, v: (s.v - bias) * DEG })),
      dtUs,
      count,
    );
    let axisBest: { sign: 1 | -1; lagSamples: number; correlation: number } | null = null;
    for (const sign of [1, -1] as const) {
      const signed = rate.map((v) => sign * v);
      const maxLag = Math.floor(60_000_000 / dtUs); // ±60 s: the IMU source can join long after session start
      for (let lag = -maxLag; lag <= maxLag; lag += 1) {
        const c = maskedCorr(signed, lidarRate, lag);
        if (!axisBest || Math.abs(c) > Math.abs(axisBest.correlation)) {
          axisBest = { sign, lagSamples: lag, correlation: c };
        }
      }
    }
    if (axisBest) {
      perAxis.push({ axis, sign: axisBest.sign, lag: axisBest.lagSamples, corr: axisBest.correlation });
      if (!best || Math.abs(axisBest.correlation) > Math.abs(best.correlation)) {
        best = { axis, sign: axisBest.sign, lagSamples: axisBest.lagSamples, correlation: axisBest.correlation };
      }
    }
  }
  console.log(`  per-axis correlation best: ${perAxis.map((e) => `${e.axis}${e.sign > 0 ? '+' : '-'}: ${e.corr.toFixed(3)} @ ${(e.lag * dtSec * 1000).toFixed(0)}ms`).join(', ')}`);

  // Integral excursion is the robust axis call: integrate each gyro axis over
  // the capture; the axis whose angle swings the furthest is the rotation
  // (yaw) axis — correlation on a short motion window can lock a spurious
  // axis or lag, but a tilt axis cannot integrate to a large excursion while
  // the rig rotates about the (gravity-aligned) vertical.
  const excursions: Record<string, number> = {};
  for (const axis of ['x', 'y', 'z'] as const) {
    const sorted = [...gyro[axis]].sort((a, b) => a.t - b.t);
    let angle = 0;
    let min = 0;
    let max = 0;
    for (let i = 1; i < sorted.length; i += 1) {
      const dt = (sorted[i].t - sorted[i - 1].t) / 1e6;
      if (dt > 0 && dt < 0.05) angle += sorted[i].v * dt * DEG;
      min = Math.min(min, angle);
      max = Math.max(max, angle);
    }
    excursions[axis] = max - min;
  }
  const integralAxis = (['x', 'y', 'z'] as const).reduce((a, b) => (excursions[b] > excursions[a] ? b : a));
  console.log(`  integral excursion: x ${excursions.x.toFixed(1)}°, y ${excursions.y.toFixed(1)}°, z ${excursions.z.toFixed(1)}° -> yaw axis is gyro ${integralAxis}`);
  if (best && best.axis !== integralAxis && excursions[integralAxis] > 2 * excursions[best.axis]) {
    console.log(`  NOTE: correlation picked ${best.axis} but the integral excursion says ${integralAxis}; preferring the integral (see the gravity vector) and using ${integralAxis}'s correlation row for the lag.`);
    const row = perAxis.find((e) => e.axis === integralAxis);
    if (row) {
      best = { axis: integralAxis, sign: row.sign as 1 | -1, lagSamples: row.lag, correlation: row.corr };
    }
  }
  if (!best || Math.abs(best.correlation) < 0.3) {
    throw new Error(
      `weak correlation (${best?.correlation.toFixed(3)}) — this capture has too little motion contrast; use one with a rotation segment`,
    );
  }

  // Lag convention: a[i] (gyro, relative IMU time) pairs with b[i + lag]
  // (lidar rate, relative wall time). So a wall-clock instant w (relative to
  // the first spin) corresponds to IMU-relative time w + lag*dt. The deskew
  // stage anchors per-point lidar µs to wall µs through the spin publish
  // stamps, then crosses onto the IMU clock with this lag.
  const lagSeconds = best.lagSamples * dtSec;
  console.log('\n== fusion constants ==');
  console.log(`yaw axis: gyro ${best.axis}, sign ${best.sign === 1 ? '+' : '-'}`);
  console.log(
    `gyro bias on ${best.axis}: ${mean(gyro[best.axis].map((s) => s.v)).toFixed(5)} rad/s`,
  );
  console.log(`alignment lag: imu_rel_us = wall_rel_us + ${(lagSeconds * 1000).toFixed(0)} ms`);
  console.log(`  (an IMU record at device tsUs covers wall time ${'${'}imuT0 + (tsUs − imuT0) − lagSeconds·1e6${'}'} µs, relative to the first spin's publish)`);
  console.log(
    `peak |correlation|: ${Math.abs(best.correlation).toFixed(3)} (${best.correlation > 0 ? 'in phase with +sign' : 'anti phase'}) over the ${maskCount * dtSec | 0}s motion window`,
  );

  // Gravity vector over the still half of the capture (below-median |yaw rate|).
  const rates = gyro[best.axis].map((s) => Math.abs(s.v)).sort((a, b) => a - b);
  const stillThreshold = rates[Math.floor(rates.length / 2)];
  let gi = 0;
  const stillAccel: number[][] = [];
  for (const r of accel) {
    while (gi < gyro[best.axis].length && gyro[best.axis][gi].t < r.tsUs) gi += 1;
    if (gi < gyro[best.axis].length && Math.abs(gyro[best.axis][gi].v) <= stillThreshold) {
      stillAccel.push([r.x, r.y, r.z]);
    }
  }
  if (stillAccel.length) {
    const g = [0, 0, 0].map((_, k) => mean(stillAccel.map((s) => s[k])));
    console.log(
      `gravity (still half): (${g.map((v) => v.toFixed(3)).join(', ')}) m/s^2, |g| = ${Math.hypot(...g).toFixed(3)}`,
    );
  }
}

main();
