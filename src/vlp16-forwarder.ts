// Thin raw-packet forwarder: the Phase-2 client. Binds the sensor's UDP port and
// forwards every packet as a binary WebSocket frame to the server's raw capture
// inlet, which assembles spins and runs odometry itself (docs/protocol-v1.md § raw
// capture). The capture host needs nothing but this process and a route to the
// server — no odometry stack, no calibration math, no Python.
//
// With --imu-serial <path> or --imu-tcp <host:port> the forwarder also carries the
// BNO085 stream (firmware/bno085_streamer) alongside the packets: binary frames
// become tagged envelopes ([u8 kind][payload]) and create_session declares
// raw_capture.imu, so the server appends every record to the session's .imu sidecar.
//
// With all of --imu-deskew-yaw-axis/--imu-deskew-sign/--imu-deskew-offset-us (an IMU
// source required) the session additionally enables gyro-based deskew: the server
// streams gyro records to the odometry worker, which integrates them per spin
// (docs/vlp16-moving-odometry.md). Constants come from scripts/analyze-imu-sync.ts.
// On the dual head also pass --lidar-from-imu-xyzw: its lidars are tilted 45 deg
// and its IMU is not (docs/dual-vlp16-head.md).
//
// No frame is ever left out (docs/nuc-capture-relay.md): each is kept until the server has
// it in its recording (src/forwarder-outbox.ts). With --spool-dir that also covers a server
// or a link that goes away: the forwarder reconnects and goes on with the next frame the
// server is missing. When stopped it first delivers what is left. What it cannot deliver
// stays on the disk; `--deliver <session-id> --spool-dir <dir> --server-url <url>` sends it.

import fs from 'node:fs';
import net from 'node:net';
import path from 'node:path';
import { execFileSync } from 'node:child_process';
import { createSocket } from 'node:dgram';
import process from 'node:process';
import { WebSocket } from 'ws';

import { Outbox } from './forwarder-outbox.js';
import { RAW_FRAME_KIND_IMU, RAW_FRAME_KIND_PACKET, RAW_IMU_FORMAT, IMU_RECORD_BYTES } from './protocol.js';
import { ImuRecordFramer } from './imu-framer.js';
import { isUnitQuaternion, type Quaternion } from './dual-head-extrinsics.js';

interface Options {
  serverUrl: string;
  sessionId: string;
  publisherId: string;
  udpPort: number;
  // Optional local address to bind the UDP socket to (defaults to all interfaces).
  // Dual-lidar capture: each forwarder binds its own sensor NIC's address so the
  // two streams cannot cross-contaminate — a VLP-16 whose host.addr reverted to
  // broadcast (docs/issues/2026_07_17_vlp16_host_dest_not_persisted.md) is then a
  // clean "no packets on this channel", not a silent mix into the other session.
  udpBindAddress?: string;
  calibrationFile: string;
  frameId: string;
  minRange?: number;
  maxRange?: number;
  voxelSize?: number;
  minimumPoints?: number;
  // IMU source: a serial device (USB CDC, e.g. /dev/ttyACM0 — no baud needed) or
  // a TCP endpoint (scripts/windows-imu-serial-relay.ps1 on the Windows side).
  imuSerial?: string;
  imuTcp?: string;
  // IMU-assisted deskew (raw_capture.odometry.imu_deskew): gyro integration
  // per spin in the worker. All three must be set together.
  imuDeskewYawAxis?: 'x' | 'y' | 'z';
  imuDeskewSign?: number;
  imuDeskewOffsetUs?: number;
  // Gravity alignment (raw_capture.odometry.imu_gravity): accel EMA levels each
  // spin's frame. Presence enables it.
  imuGravityTauMs?: number;
  // Mount rotation IMU axes -> this lidar's axes (raw_capture.imu.
  // lidar_from_imu_xyzw). Needed on the dual head; omitted = aligned.
  lidarFromImuXyzw?: Quaternion;
  // Where frames wait that do not fit in memory. Without it a lost connection ends the capture.
  spoolDir?: string;
  // Once stopped, how long to go on trying to deliver what is left.
  stopWaitSecs: number;
  // Only deliver what an earlier capture of this session left on the disk.
  deliver: boolean;
}

function parseArgs(argv: string[]): Options {
  const values = new Map<string, string>();
  for (let i = 0; i < argv.length; i += 2) {
    values.set(argv[i], argv[i + 1] ?? '');
  }
  const deliver = values.get('--deliver');
  const need = (flag: string): string => {
    const value = values.get(flag);
    if (!value) {
      throw new Error(`missing ${flag}`);
    }
    return value;
  };
  const optional = (flag: string): number | undefined => {
    const value = values.get(flag);
    return value !== undefined && value !== '' ? Number(value) : undefined;
  };
  const imuDeskewYawAxis = values.get('--imu-deskew-yaw-axis') || undefined;
  if (imuDeskewYawAxis && !['x', 'y', 'z'].includes(imuDeskewYawAxis)) {
    throw new Error(`--imu-deskew-yaw-axis must be x, y or z, got ${imuDeskewYawAxis}`);
  }
  const mount = values.get('--lidar-from-imu-xyzw');
  const lidarFromImuXyzw = mount ? mount.split(',').map(Number) : undefined;
  if (lidarFromImuXyzw && !isUnitQuaternion(lidarFromImuXyzw)) {
    throw new Error(`--lidar-from-imu-xyzw must be a unit quaternion x,y,z,w, got ${mount}`);
  }
  return {
    serverUrl: values.get('--server-url') ?? 'ws://localhost:8080/ws/ingest',
    sessionId: deliver || need('--session-id'),
    publisherId: values.get('--publisher-id') ?? 'vlp16-raw',
    udpPort: values.get('--udp-port') ? Number(values.get('--udp-port')) : 2368,
    udpBindAddress: values.get('--udp-bind-address') || undefined,
    calibrationFile: deliver ? '' : need('--calibration-file'),
    frameId: values.get('--frame-id') ?? 'raw_vlp16',
    minRange: optional('--min-range'),
    maxRange: optional('--max-range'),
    voxelSize: optional('--voxel-size'),
    minimumPoints: optional('--minimum-points'),
    imuSerial: values.get('--imu-serial') || undefined,
    imuTcp: values.get('--imu-tcp') || undefined,
    // IMU-assisted deskew constants (scripts/analyze-imu-sync.ts); all three
    // together enable deskew and require an IMU source above.
    imuDeskewYawAxis: imuDeskewYawAxis as 'x' | 'y' | 'z' | undefined,
    imuDeskewSign: optional('--imu-deskew-sign'),
    imuDeskewOffsetUs: optional('--imu-deskew-offset-us'),
    imuGravityTauMs: optional('--imu-gravity-tau-ms'),
    lidarFromImuXyzw,
    spoolDir: deliver ? need('--spool-dir') : values.get('--spool-dir') || undefined,
    stopWaitSecs: optional('--stop-wait-secs') ?? 600,
    deliver: Boolean(deliver),
  };
}

// Packets the system threw away because nobody read them in time; 0 where it does not say.
function kernelDrops(port: number): number {
  try {
    const wanted = `:${port.toString(16).toUpperCase().padStart(4, '0')}`;
    const rows = fs.readFileSync('/proc/net/udp', 'utf8').trim().split('\n').slice(1);
    return rows
      .map((row) => row.trim().split(/\s+/))
      .filter((columns) => columns[1].endsWith(wanted))
      .reduce((sum, columns) => sum + Number(columns.at(-1)), 0);
  } catch {
    return 0;
  }
}

// Goes with frames that stay on the disk, to continue their session later.
interface SavedCapture {
  publisherId: string;
  rawCapture: Record<string, unknown>;
  numberOffset: number;
}

const UDP_BUFFER_BYTES = 8 * 1024 * 1024; // the system may allow less: net.core.rmem_max
const PING_EVERY_MS = 500;
// Sent and not through yet, at most: the rest waits in the outbox, not in the socket.
const SOCKET_BYTES = 1024 * 1024;
// No sign of life from the server for this long: the link is dead, whatever TCP believes.
const SILENT_MS = 20_000;
const CLOSE_ACK_MS = 5_000;
const LAST_PACKETS_MS = 300;

function main(): void {
  const options = parseArgs(process.argv.slice(2));
  const savedPath = path.join(options.spoolDir ?? '.', `${options.sessionId}.undelivered.json`);
  const saved = options.deliver ? (JSON.parse(fs.readFileSync(savedPath, 'utf8')) as SavedCapture) : null;
  const calibration = saved ? null : JSON.parse(fs.readFileSync(options.calibrationFile, 'utf8'));
  // Room for seconds of packets while this process is busy; the default holds about 0.1 s.
  const socket = createSocket({ type: 'udp4', recvBufferSize: UDP_BUFFER_BYTES });

  // Assigned by connect() (possibly repeatedly, on reconnects).
  let ws: WebSocket;

  const publisherId = saved?.publisherId ?? options.publisherId;
  let forwarded = 0;
  let acked = 0;
  let lastLogged = 0;
  let imuSent = 0;
  // The server owns the sequence space in raw mode; track it from the acks so
  // close_session can supply the exact next sequence the session store asserts.
  let lastSequence = 0;
  let closing = false;
  const hasImu = Boolean(options.imuSerial || options.imuTcp);
  const outbox = saved
    ? Outbox.saved(options.spoolDir!, options.sessionId)
    : new Outbox(options.spoolDir ?? '/nonexistent', options.sessionId, (message) => console.error(`outbox: ${message}`));
  let sessionEstablished = saved !== null;
  let createSent = false;
  let linked = false; // the server has acknowledged the session on this connection
  let next = 0; // the frame to send next on this connection
  let numberOffset = saved?.numberOffset ?? 0; // our number of a frame minus the server's
  let sourcesOpen = false;
  let reconnectDelayMs = 1000;
  let heardMs = 0;
  let lastBuffered = 0;
  let closeSent = false;

  // The single way out: every wire frame (tagged envelope or bare packet) goes through the
  // outbox, so the order is the order of arrival here, whatever the link does.
  function emit(payload: Buffer): void {
    if (closing) return;
    outbox.add(payload);
    pump();
  }

  function pump(): void {
    if (!linked || ws.readyState !== WebSocket.OPEN) return;
    while (next < outbox.end && ws.bufferedAmount < SOCKET_BYTES) {
      let frame: Buffer;
      try {
        frame = outbox.frame(next);
      } catch (error) {
        // An empty frame in its place keeps the numbers right for all the others.
        console.error(`LOST frame ${next}: ${(error as Error).message}`);
        frame = Buffer.alloc(0);
      }
      ws.send(frame, { binary: true }, () => {});
      next += 1;
    }
    if (closing && !closeSent && outbox.unconfirmed === 0) {
      closeSent = true;
      ws.send(
        JSON.stringify({
          type: 'close_session',
          session_id: options.sessionId,
          publisher_id: publisherId,
          sequence: lastSequence + 1,
        }),
      );
      setTimeout(delivered, CLOSE_ACK_MS); // a server from before close_ack
    }
  }

  // The server answers a ping after it has recorded everything that was sent before it.
  function ping(): void {
    if (ws.readyState === WebSocket.OPEN && linked) ws.ping(String(next));
    if (ws.bufferedAmount !== lastBuffered) heardMs = Date.now(); // it still takes data
    lastBuffered = ws.bufferedAmount;
    if (ws.readyState !== WebSocket.CLOSED && Date.now() - heardMs > SILENT_MS) {
      console.error(`no answer from the server for ${SILENT_MS / 1000} s`);
      ws.terminate();
    }
  }

  function status(): string {
    const waiting = outbox.unconfirmed;
    const lost = kernelDrops(options.udpPort);
    if (lost > 0) console.error(`LOST ${lost} packets before they got here: the system's UDP buffer was full`);
    return `, ${waiting} frames not confirmed, ${(outbox.bytesOnDisk / 1e6).toFixed(1)} MB on the disk`;
  }

  function delivered(): void {
    fs.rmSync(savedPath, { force: true });
    console.log(`everything is delivered: ${outbox.end - numberOffset} frames`);
    process.exit(0);
  }

  // What is not delivered yet has to outlive this process.
  function save(): boolean {
    if (!options.spoolDir || outbox.unconfirmed === 0) return outbox.unconfirmed === 0;
    const whole = outbox.saveAll();
    const capture: SavedCapture = { publisherId, rawCapture: rawCaptureBlock(), numberOffset };
    try {
      fs.mkdirSync(options.spoolDir, { recursive: true });
      fs.writeFileSync(savedPath, JSON.stringify(capture));
    } catch (error) {
      console.error(`could not write ${savedPath}: ${(error as Error).message}`);
      return false;
    }
    return whole;
  }

  // Identical construction on create and resume: the server's journal
  // append-on-reopen verifies the raw_capture block matches the original.
  function rawCaptureBlock(): Record<string, unknown> {
    if (saved) return saved.rawCapture;
    return {
      sensor: 'vlp16',
      calibration,
      ...(hasImu
        ? {
            imu: {
              format: RAW_IMU_FORMAT,
              ...(options.lidarFromImuXyzw ? { lidar_from_imu_xyzw: options.lidarFromImuXyzw } : {}),
            },
          }
        : {}),
      odometry: {
        ...(options.minRange !== undefined ? { min_range: options.minRange } : {}),
        ...(options.maxRange !== undefined ? { max_range: options.maxRange } : {}),
        ...(options.voxelSize !== undefined ? { voxel_size: options.voxelSize } : {}),
        ...(options.minimumPoints !== undefined ? { minimum_points: options.minimumPoints } : {}),
        ...(hasDeskew
          ? {
              imu_deskew: {
                yaw_axis: options.imuDeskewYawAxis,
                sign: options.imuDeskewSign,
                offset_us: options.imuDeskewOffsetUs,
              },
            }
          : {}),
        ...(options.imuGravityTauMs !== undefined ? { imu_gravity: { time_constant_ms: options.imuGravityTauMs } } : {}),
      },
    };
  }

  function onServerMessage(data: unknown, isBinary: boolean): void {
    if (isBinary) {
      return;
    }
    const message = JSON.parse(String(data)) as {
      type: string;
      message?: string;
      sequence?: number;
      server_sequence?: number;
      received_frames?: number;
    };
    if (message.type === 'session_ack') {
      const resumed = sessionEstablished;
      sessionEstablished = true;
      reconnectDelayMs = 1000;
      if (message.received_frames === undefined) {
        next = outbox.start; // a server from before 2026-12-23: some may get there twice
      } else {
        const missing = message.received_frames + numberOffset;
        if (missing < outbox.start) {
          // Confirmed once, and gone from the server since.
          console.error(`the server has lost ${outbox.start - missing} frames that it had recorded`);
          numberOffset = outbox.start - message.received_frames;
        }
        next = Math.min(Math.max(missing, outbox.start), outbox.end);
        outbox.confirm(next);
      }
      linked = true;
      lastSequence = Math.max(lastSequence, message.server_sequence ?? 0);
      if (!sourcesOpen && !closing) {
        sourcesOpen = true;
        console.log(
          `session ${options.sessionId} accepted — forwarding UDP ${options.udpBindAddress ?? '*'}:${options.udpPort}`,
        );
        if (options.udpBindAddress) {
          socket.bind(options.udpPort, options.udpBindAddress);
        } else {
          socket.bind(options.udpPort);
        }
        if (hasImu) {
          openImuSource();
        }
      } else if (resumed) {
        console.log(`session ${options.sessionId} resumed; ${outbox.end - next} frames to send again or for the first time`);
      }
      pump();
      return;
    }
    if (message.type === 'point_batch_ack') {
      acked += 1;
      if (typeof message.sequence === 'number') {
        lastSequence = message.sequence;
      }
      return;
    }
    if (message.type === 'close_ack') {
      delivered();
      return;
    }
    if (message.type === 'error') {
      console.error(`server error: ${message.message}`);
      const text = message.message ?? '';
      if (createSent && text.includes('already exists')) {
        sessionEstablished = true; // made on a connection that broke before we heard of it
      } else if (sessionEstablished && text.includes('Unknown session')) {
        sessionEstablished = false; // the server has a new data folder: start it there again
      } else if (!options.spoolDir || !sessionEstablished) {
        process.exit(1);
      }
      ws.close();
    }
  }

  function connect(): void {
    ws = new WebSocket(options.serverUrl, { perMessageDeflate: false, handshakeTimeout: 10_000 });
    ws.binaryType = 'nodebuffer';
    heardMs = Date.now();
    lastBuffered = 0;
    const connection = ws;
    ws.on('pong', (data) => {
      if (connection !== ws || !linked) return;
      heardMs = Date.now();
      outbox.confirm(Number(data.toString()));
      pump();
    });
    ws.on('open', () => {
      if (sessionEstablished) {
        ws.send(
          JSON.stringify({
            type: 'resume_session',
            protocol_version: 1,
            session_id: options.sessionId,
            publisher_id: publisherId,
            last_client_sequence: 0, // the frames are counted, not this
            raw_capture: rawCaptureBlock(),
          }),
        );
      } else {
        createSent = true;
        ws.send(
          JSON.stringify({
            type: 'create_session',
            protocol_version: 1,
            session_id: options.sessionId,
            publisher_id: publisherId,
            started_at: new Date().toISOString(),
            frame_id: options.frameId,
            units: 'meters',
            raw_capture: rawCaptureBlock(),
          }),
        );
      }
    });
    ws.on('message', onServerMessage);
    ws.on('error', (error: Error) => {
      console.error(`server connection error: ${error.message}`);
    });
    ws.on('close', () => {
      linked = false;
      if (closeSent) {
        delivered(); // all of it was confirmed before the session was closed
        return;
      }
      if (!options.spoolDir || (!sessionEstablished && !createSent)) {
        console.error('server closed the connection');
        process.exit(1);
      }
      console.error(
        `server connection lost, reconnecting in ${Math.round(reconnectDelayMs / 1000)} s; frames wait under ${options.spoolDir}`,
      );
      if (closing) save();
      setTimeout(connect, reconnectDelayMs);
      reconnectDelayMs = Math.min(reconnectDelayMs * 2, 5000);
    });
  }

  const hasDeskew = Boolean(
    options.imuDeskewYawAxis || options.imuDeskewSign !== undefined || options.imuDeskewOffsetUs !== undefined,
  );
  if (options.lidarFromImuXyzw && !hasImu) {
    throw new Error('--lidar-from-imu-xyzw requires --imu-serial or --imu-tcp');
  }
  if (hasDeskew && !hasImu) {
    throw new Error('--imu-deskew-* requires --imu-serial or --imu-tcp');
  }
  if (options.imuGravityTauMs !== undefined && !hasImu) {
    throw new Error('--imu-gravity-tau-ms requires --imu-serial or --imu-tcp');
  }
  if (hasDeskew && !(options.imuDeskewYawAxis && options.imuDeskewSign !== undefined && options.imuDeskewOffsetUs !== undefined)) {
    throw new Error('deskew needs all three: --imu-deskew-yaw-axis, --imu-deskew-sign, --imu-deskew-offset-us');
  }

  // IMU stream: the device-side source can open mid-record (the Windows serial
  // relay attaches to an already-streaming CDC port), so every connect starts at
  // an unknown byte phase — and text lines (BLE PCVEVT passthrough, command
  // replies) share the port, so framing must stay validated for the stream's
  // life. ImuRecordFramer handles sync, continuous validation and resync.
  const imuFramer = new ImuRecordFramer(() => console.log('imu source: record stream synced'));

  function onImuChunk(chunk: Buffer): void {
    for (const records of imuFramer.push(chunk)) {
      emit(Buffer.concat([Buffer.from([RAW_FRAME_KIND_IMU]), records]));
      imuSent += records.byteLength / IMU_RECORD_BYTES;
    }
  }

  function openImuSource(): void {
    if (options.imuTcp) {
      // The capture host listens; the device side connects (on this machine the
      // Windows serial relay, scripts/windows-imu-serial-relay.ps1, dials in).
      const separator = options.imuTcp.lastIndexOf(':');
      const host = options.imuTcp.slice(0, separator) || '0.0.0.0';
      const port = Number(options.imuTcp.slice(separator + 1));
      const server = net.createServer({ allowHalfOpen: true });
      server.on('connection', (socket) => {
        console.log(`imu source: tcp connection on ${options.imuTcp}`);
        socket.on('data', onImuChunk);
        socket.on('error', (error: Error) => {
          console.error(`imu tcp source error: ${error.message}`);
          socket.destroy();
        });
        socket.on('close', () => {
          if (!closing) {
            console.error('imu tcp source closed (device or relay went away)');
          }
        });
      });
      server.on('error', (error: Error) => {
        console.error(`imu tcp listener error: ${error.message}`);
      });
      server.listen(port, host);
      return;
    }
    if (options.imuSerial) {
      // USB CDC needs no baud configuration; the device file is just a byte pipe.
      // The tty's default termios is NOT raw: IXON software flow control treats
      // 0x13/0x11 bytes in the binary stream as XOFF/XON — input pauses and bytes
      // drop wholesale (the "garbled Linux serial" trap; it also retroactively
      // explains the 0.4.0-era "usbipd CDC corruption"). Raw mode first, always.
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
      stream.on('data', (chunk) => onImuChunk(chunk as Buffer));
      stream.on('error', (error: Error) => {
        console.error(`imu serial source error: ${error.message}`);
      });
    }
  }

  socket.on('message', (packet) => {
    emit(hasImu ? Buffer.concat([Buffer.from([RAW_FRAME_KIND_PACKET]), packet]) : packet);
    forwarded += 1;
    if (forwarded - lastLogged >= 7500) {
      // ~10 s of packets at the VLP-16's 753 pps.
      console.log(
        `forwarded ${forwarded} packets, ${acked} spins acked${hasImu ? `, ${imuSent} imu records` : ''}${status()}`,
      );
      lastLogged = forwarded;
    }
  });

  // Stop listening, deliver what is left, close the session. The server finishes the map by
  // itself. A second signal, or too long without a server, leaves the rest on the disk.
  let stopping = false;
  const shutdown = (): void => {
    if (stopping) {
      giveUp();
      return;
    }
    stopping = true;
    // What the lidar sent until now may still be in the system's buffer.
    setTimeout(finish, sourcesOpen ? LAST_PACKETS_MS : 0);
  };
  const finish = (): void => {
    closing = true;
    if (sourcesOpen) socket.close();
    if (!sessionEstablished && outbox.end === 0) process.exit(0);
    if (outbox.unconfirmed > 0) {
      console.log(`stopping: ${outbox.unconfirmed} frames still to deliver`);
      if (!linked) save();
    }
    setTimeout(giveUp, options.stopWaitSecs * 1000);
    pump();
  };
  const giveUp = (): void => {
    const left = outbox.unconfirmed;
    if (left === 0) process.exit(0);
    if (save()) {
      console.error(
        `${left} frames are NOT delivered. They are kept in ${options.spoolDir}; send them with ` +
          `--deliver ${options.sessionId} --spool-dir ${options.spoolDir} --server-url ${options.serverUrl}`,
      );
    } else {
      console.error(`${left} frames are NOT delivered and could not be saved`);
    }
    process.exit(1);
  };
  process.on('SIGINT', shutdown);
  process.on('SIGTERM', shutdown);

  connect();
  setInterval(ping, PING_EVERY_MS);
  setInterval(pump, 20);
  if (saved) shutdown();
}

main();
