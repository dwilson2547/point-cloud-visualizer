// Recording stub odometry worker for tests: speaks the odom_worker.py pipe protocol
// (including the "imu" message and spin timing fields) and appends one JSON line per
// event to $PCV_ODOM_STUB_LOG so tests can assert exactly what the server sent.
// Replies with an identity pose, the points passed through, and imu_deskew=true when
// init carried an imu block and the spin carried timing. Pure buffer parsing —
// readline would corrupt the binary payloads.

import fs from 'node:fs';

const logPath = process.env.PCV_ODOM_STUB_LOG;
let buffer = Buffer.alloc(0);
let expectBytes = 0;
let expectKind = '';
let currentCount = 0;
let pendingPoints = null;
let initImu = null;

function log(event) {
  if (logPath) {
    fs.appendFileSync(logPath, JSON.stringify(event) + '\n');
  }
}

process.stdin.on('data', (chunk) => {
  buffer = Buffer.concat([buffer, chunk]);
  for (;;) {
    if (expectBytes > 0) {
      if (buffer.length < expectBytes) {
        return;
      }
      const blob = buffer.subarray(0, expectBytes);
      buffer = buffer.subarray(expectBytes);
      expectBytes = 0;
      const kind = expectKind;
      expectKind = '';
      if (kind === 'imu') {
        log({ event: 'imu', n: currentCount, bytes: blob.length });
        currentCount = 0;
        continue;
      }
      const n = currentCount;
      const points = blob.subarray(0, n * 12);
      currentCount = 0;
      process.stdout.write(
        JSON.stringify({
          type: 'pose',
          translation_m: [0, 0, 0],
          rotation_xyzw: [0, 0, 0, 1],
          deskewed_n: n,
          imu_deskew: pendingPoints,
        }) + '\n',
      );
      process.stdout.write(points);
      pendingPoints = null;
      continue;
    }
    const newline = buffer.indexOf(0x0a);
    if (newline === -1) {
      return;
    }
    const line = buffer.subarray(0, newline).toString('utf8');
    buffer = buffer.subarray(newline + 1);
    if (!line.trim()) {
      continue;
    }
    const message = JSON.parse(line);
    if (message.type === 'init') {
      initImu = message.imu ?? null;
      log({
        event: 'init',
        min_range: message.min_range,
        max_range: message.max_range,
        imu: initImu,
        imu_gravity: message.imu_gravity ?? null,
        lidar_from_imu_xyzw: message.lidar_from_imu_xyzw ?? null,
      });
      process.stdout.write(JSON.stringify({ type: 'ready' }) + '\n');
      continue;
    }
    if (message.type === 'imu') {
      currentCount = message.n;
      expectKind = 'imu';
      expectBytes = currentCount * 20;
      continue;
    }
    if (message.type === 'spin') {
      currentCount = message.n;
      expectKind = 'spin';
      expectBytes = currentCount * 12 + currentCount * 4;
      pendingPoints = Boolean(initImu && message.t0_us !== undefined);
      log({ event: 'spin', n: currentCount, t0_us: message.t0_us, duration_us: message.duration_us });
      continue;
    }
    throw new Error(`stub odometry worker: unknown message type ${message.type}`);
  }
});
