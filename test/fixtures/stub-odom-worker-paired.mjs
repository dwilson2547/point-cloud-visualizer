// Stub odometry worker for tests: holds each answer until the next spin has arrived too, so
// it only makes progress when spins are written ahead of the replies. The x translation is
// the spin's index. With "die" as argument it exits once it holds two spins.

let buffer = Buffer.alloc(0);
let count = 0; // points of the spin being read, 0 between messages
let index = 0;
const held = [];

function answer({ n, points, x }) {
  process.stdout.write(
    JSON.stringify({ type: 'pose', translation_m: [x, 0, 0], rotation_xyzw: [0, 0, 0, 1], deskewed_n: n }) + '\n',
  );
  process.stdout.write(points);
}

process.stdin.on('data', (chunk) => {
  buffer = Buffer.concat([buffer, chunk]);
  for (;;) {
    if (count > 0) {
      if (buffer.length < count * 16) {
        return;
      }
      held.push({ n: count, points: Buffer.from(buffer.subarray(0, count * 12)), x: index });
      buffer = buffer.subarray(count * 16);
      count = 0;
      index += 1;
      if (held.length === 2) {
        if (process.argv[2] === 'die') {
          process.exit(3);
        }
        answer(held.shift());
      }
      continue;
    }
    const newline = buffer.indexOf(0x0a);
    if (newline === -1) {
      return;
    }
    const message = JSON.parse(buffer.subarray(0, newline).toString('utf8'));
    buffer = buffer.subarray(newline + 1);
    if (message.type === 'init') {
      process.stdout.write(JSON.stringify({ type: 'ready' }) + '\n');
    } else if (message.type === 'spin') {
      count = message.n;
    }
  }
});
