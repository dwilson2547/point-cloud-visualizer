// Stub odometry worker for tests: speaks the odom_worker.py pipe protocol but
// answers every spin with an identity pose and passes the points through unchanged.
// Used by test/raw-capture.test.ts so the raw inlet can be exercised without the
// kiss-icp venv. `--delay <ms>` makes it slow; `--count` puts the number of the spin in x,
// so a second worker for the same capture shows. Pure buffer parsing — readline would corrupt the binary payloads.

const delayMs = process.argv.includes('--delay') ? Number(process.argv[process.argv.indexOf('--delay') + 1]) : 0;
const counting = process.argv.includes('--count');
let spins = 0;
let buffer = Buffer.alloc(0);
let expectBytes = 0;

process.stdin.on('data', (chunk) => {
  buffer = Buffer.concat([buffer, chunk]);
  for (;;) {
    if (expectBytes > 0) {
      if (buffer.length < expectBytes) {
        return;
      }
      const blob = buffer.subarray(0, expectBytes); // n*12 xyz + n*4 timestamps
      buffer = buffer.subarray(expectBytes);
      expectBytes = 0;
      const n = currentCount;
      currentCount = 0;
      const points = blob.subarray(0, n * 12);
      if (delayMs > 0) Atomics.wait(new Int32Array(new SharedArrayBuffer(4)), 0, 0, delayMs);
      process.stdout.write(
        JSON.stringify({
          type: 'pose',
          translation_m: [counting ? spins++ : 0, 0, 0],
          rotation_xyzw: [0, 0, 0, 1],
          deskewed_n: n,
        }) + '\n',
      );
      process.stdout.write(points);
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
      process.stdout.write(JSON.stringify({ type: 'ready' }) + '\n');
      continue;
    }
    if (message.type === 'spin') {
      currentCount = message.n;
      expectBytes = currentCount * 12 + currentCount * 4;
      continue;
    }
    throw new Error(`stub odometry worker: unknown message type ${message.type}`);
  }
});

let currentCount = 0;
