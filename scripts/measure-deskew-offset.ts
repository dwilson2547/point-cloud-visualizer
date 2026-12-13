// Measure the deskew clock offset for the next capture session, live.
//
// The deskew path maps lidar sensor time onto IMU time (imu_us = lidar_us +
// offset_us), but both clocks reset independently — the sensor at power-up, the
// ESP32 at boot — so the offset must be re-measured per capture session. This
// tool sniffs one sensor packet and one IMU record against wall time and prints
// the ready-to-paste forwarder flags.
//
// Run it BEFORE starting the forwarder (it binds the same ports):
//   1. sensor streaming + UDP relay running (Windows side)
//   2. IMU relay (re)started — it dials this tool's listener instead of the
//      forwarder, so start it after this tool prints "waiting"
//
// Usage:
//   npx tsx scripts/measure-deskew-offset.ts [--udp-port 2368] [--imu-port 9870] \
//     [--imu-serial /dev/ttyACM0] [--yaw-axis z] [--sign 1] [--wait-secs 30]
//
// The IMU source is either --imu-serial (direct USB CDC — the capture host owns the
// device, e.g. the NUC relay) or the tcp listener (the WSL relay setup, where the
// Windows serial relay dials in).
//
// --yaw-axis/--sign are the rig calibration constants (scripts/analyze-imu-sync.ts);
// they persist across power cycles — only the offset is per-session. The offset is
// valid for the current sensor power-cycle and until the lidar's top-of-hour
// counter wraps (a wrap mid-capture degrades to raw-registration fallback, it does
// not corrupt the session).

import dgram from 'node:dgram';
import fs from 'node:fs';
import { execFileSync } from 'node:child_process';
import net from 'node:net';
import process from 'node:process';

interface Options {
  udpPort: number;
  imuPort: number;
  imuSerial?: string;
  yawAxis: string;
  sign: number;
  waitSecs: number;
}

function parseArgs(argv: string[]): Options {
  const values = new Map<string, string>();
  for (let i = 0; i < argv.length; i += 2) values.set(argv[i], argv[i + 1] ?? '');
  const number = (flag: string, fallback: number): number => {
    const raw = values.get(flag);
    const parsed = raw ? Number(raw) : NaN;
    return Number.isFinite(parsed) && parsed > 0 ? parsed : fallback;
  };
  const axis = values.get('--yaw-axis') ?? 'z';
  if (!['x', 'y', 'z'].includes(axis)) throw new Error(`--yaw-axis must be x, y or z, got ${axis}`);
  return {
    udpPort: number('--udp-port', 2368),
    imuPort: number('--imu-port', 9870),
    imuSerial: values.get('--imu-serial') || undefined,
    yawAxis: axis,
    sign: number('--sign', 1),
    waitSecs: number('--wait-secs', 30),
  };
}

// The IMU stream can open mid-record; accept a timestamp only after a run of
// consecutive seq +1 records with plausible values (the forwarder's resync rule).
function findRecordPhase(buffer: Buffer): number {
  const RECORD_BYTES = 20;
  if (buffer.byteLength < 2 * RECORD_BYTES) return -1;
  for (let phase = 0; phase < RECORD_BYTES; phase += 1) {
    if (
      plausible(buffer, phase) &&
      plausible(buffer, phase + RECORD_BYTES) &&
      buffer.readUInt16LE(phase + 2) === ((buffer.readUInt16LE(phase + RECORD_BYTES + 2) - 1) & 0xffff)
    ) {
      return phase;
    }
  }
  return -1;
}

function plausible(buffer: Buffer, offset: number): boolean {
  const kind = buffer[offset];
  if (kind < 1 || kind > 3 || buffer[offset + 1] > 3) return false;
  return (
    Number.isFinite(buffer.readFloatLE(offset + 8)) &&
    Number.isFinite(buffer.readFloatLE(offset + 12)) &&
    Number.isFinite(buffer.readFloatLE(offset + 16))
  );
}

function main(): void {
  const options = parseArgs(process.argv.slice(2));
  let sensor: { tsUs: number; wallUs: number } | null = null;
  let imu: { tsUs: number; wallUs: number } | null = null;

  const udp = dgram.createSocket('udp4');
  udp.on('message', (packet: Buffer) => {
    if (sensor || packet.byteLength !== 1206) return;
    sensor = { tsUs: packet.readUInt32LE(1200), wallUs: Date.now() * 1000 };
    udp.close();
    check();
  });
  udp.on('error', (error: Error) => {
    console.error(`udp bind ${options.udpPort} failed: ${error.message} (is the forwarder already running?)`);
    process.exit(1);
  });
  udp.bind(options.udpPort);

  let imuBuffer = Buffer.alloc(0);
  const consume = (chunk: Buffer): void => {
    imuBuffer = Buffer.concat([imuBuffer, chunk]);
    const phase = findRecordPhase(imuBuffer);
    if (imu || phase === -1 || imuBuffer.byteLength < phase + 2 * 20) return;
    imu = { tsUs: imuBuffer.readUInt32LE(phase + 4), wallUs: Date.now() * 1000 };
    tcp?.close();
    check();
  };
  let tcp: net.Server | null = null;
  if (options.imuSerial) {
    // USB CDC needs no baud configuration; the device file is just a byte pipe
    // (same approach as the forwarder's --imu-serial path) — but the tty's
    // default termios has IXON on, which swallows 0x13/0x11 bytes in the binary
    // stream (input pauses, records tear). Raw mode first, always.
    if (process.platform !== 'win32') {
      try {
        execFileSync('stty', ['-F', options.imuSerial, 'raw', '-echo', '-ixon', '-ixoff'], {
          stdio: 'ignore',
        });
      } catch (error) {
        console.error(`imu serial: could not set raw termios (${(error as Error).message}) — continuing`);
      }
    }
    const stream = fs.createReadStream(options.imuSerial);
    stream.on('open', () => console.log(`imu source: serial ${options.imuSerial}`));
    stream.on('data', consume);
    stream.on('error', (error: Error) => {
      console.error(`imu serial error: ${error.message}`);
      process.exit(3);
    });
  } else {
    tcp = net.createServer((socket) => {
      socket.on('data', consume);
    });
    tcp.on('error', (error: Error) => {
      console.error(`tcp listen ${options.imuPort} failed: ${error.message} (is the forwarder already running?)`);
      process.exit(1);
    });
    tcp.listen(options.imuPort, '0.0.0.0');
  }

  console.log(
    `waiting for one sensor packet (udp ${options.udpPort}) and one IMU record (${options.imuSerial ? `serial ${options.imuSerial}` : `tcp ${options.imuPort}`})…`,
  );
  if (!options.imuSerial) {
    console.log('if the IMU relay is stale, (re)start it now: it dials this tool until it exits');
  }

  const deadline = Date.now() + options.waitSecs * 1000;
  const timer = setInterval(() => {
    if (Date.now() > deadline) {
      console.error(`timeout after ${options.waitSecs}s — got ${sensor ? 'sensor' : 'no sensor'}, ${imu ? 'imu' : 'no imu'}`);
      process.exit(2);
    }
  }, 500);
  timer.unref();

  function check(): void {
    if (!sensor || !imu) return;
    clearInterval(timer);
    // The two samples land at different wall moments; shift the IMU timestamp to
    // the packet's moment (both clocks tick at ~1 µs/µs; sub-second skew is noise).
    const offsetUs = Math.round(imu.tsUs - imu.wallUs + sensor.wallUs - sensor.tsUs);
    console.log(`sensor ts ${sensor.tsUs} µs @ wall ${sensor.wallUs}`);
    console.log(`imu    ts ${imu.tsUs} µs @ wall ${imu.wallUs}`);
    console.log(`\nimu_us = lidar_us + ${offsetUs}`);
    console.log(
      `\nforwarder flags:\n  --imu-deskew-yaw-axis ${options.yawAxis} --imu-deskew-sign ${options.sign} --imu-deskew-offset-us ${offsetUs}`,
    );
    process.exit(0);
  }
}

main();
