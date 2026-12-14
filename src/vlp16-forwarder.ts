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
//
// With --spool-dir the forwarder becomes outage-tolerant (docs/nuc-capture-relay.md):
// a lost server connection no longer ends the capture — frames spool to the buffer
// SSD, the session auto-resumes over a fresh WebSocket (the server appends to the
// same raw journal), and the spool replays ack-gated before live data.

import fs from 'node:fs';
import net from 'node:net';
import { execFileSync } from 'node:child_process';
import { createSocket } from 'node:dgram';
import process from 'node:process';
import { WebSocket } from 'ws';

import { FrameSpool } from './forwarder-spool.js';
import { RAW_FRAME_KIND_IMU, RAW_FRAME_KIND_PACKET, RAW_IMU_FORMAT, IMU_RECORD_BYTES } from './protocol.js';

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
  // Outage buffering (docs/nuc-capture-relay.md): with --spool-dir the
  // forwarder survives a lost server connection — frames spool to the buffer
  // SSD while disconnected, the session auto-resumes on reconnect (the server
  // appends to the same raw journal), and the spool replays before live data.
  // Without it the process exits on disconnect and drops frames, as before.
  spoolDir?: string;
  spoolMaxGb?: number;
}

function parseArgs(argv: string[]): Options {
  const values = new Map<string, string>();
  for (let i = 0; i < argv.length; i += 2) {
    values.set(argv[i], argv[i + 1] ?? '');
  }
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
  return {
    serverUrl: values.get('--server-url') ?? 'ws://localhost:8080/ws/ingest',
    sessionId: need('--session-id'),
    publisherId: values.get('--publisher-id') ?? 'vlp16-raw',
    udpPort: values.get('--udp-port') ? Number(values.get('--udp-port')) : 2368,
    udpBindAddress: values.get('--udp-bind-address') || undefined,
    calibrationFile: need('--calibration-file'),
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
    spoolDir: values.get('--spool-dir') || undefined,
    spoolMaxGb: optional('--spool-max-gb'),
  };
}

function main(): void {
  const options = parseArgs(process.argv.slice(2));
  const calibration = JSON.parse(fs.readFileSync(options.calibrationFile, 'utf8'));
  const socket = createSocket('udp4');

  // Assigned by connect() (possibly repeatedly, on reconnects).
  let ws: WebSocket;

  let forwarded = 0;
  let acked = 0;
  let lastLogged = 0;
  let imuSent = 0;
  // The server owns the sequence space in raw mode; track it from the acks so
  // close_session can supply the exact next sequence the session store asserts.
  let lastSequence = 0;
  let closing = false;
  const hasImu = Boolean(options.imuSerial || options.imuTcp);
  // --- Outage buffering state (docs/nuc-capture-relay.md) ---
  // With --spool-dir a lost server connection no longer ends the capture:
  // frames go to the SSD spool, the session resumes over a fresh WebSocket, and
  // the spool replays (ack-gated, FIFO) before live frames. Without it the
  // forwarder keeps its old behavior: exit on disconnect, drop frames.
  const spool = options.spoolDir
    ? new FrameSpool(
        options.spoolDir,
        options.sessionId,
        Math.floor((options.spoolMaxGb ?? 16) * 1024 ** 3),
      )
    : null;
  let wsOpen = false;
  let sessionEstablished = false;
  let sourcesOpen = false;
  let replaying = false;
  let reconnectDelayMs = 1000;
  let resumeErrors = 0;
  let ackWaiter: (() => void) | null = null;
  const LIVE_QUEUE_MAX_BYTES = 256 * 1024 * 1024;
  const liveQueue: Buffer[] = [];
  let liveQueueBytes = 0;
  let liveQueueDropped = 0;

  function spoolStats(): string {
    if (!spool) {
      return '';
    }
    return `, spool ${(spool.size / 1e6).toFixed(1)} MB, dropped ${spool.dropped + liveQueueDropped}`;
  }

  // The single egress point: every wire frame (tagged envelope or bare packet)
  // goes through here so ordering is preserved across outages. During a spool
  // replay, live frames queue in bounded RAM behind the older spooled frames.
  function emit(payload: Buffer): void {
    if (wsOpen && !replaying) {
      ws.send(payload, { binary: true });
      return;
    }
    if (!spool) {
      return; // no buffering: disconnected frames drop, as before
    }
    if (replaying) {
      if (liveQueueBytes + payload.byteLength > LIVE_QUEUE_MAX_BYTES) {
        liveQueueDropped += 1;
        return;
      }
      liveQueue.push(payload);
      liveQueueBytes += payload.byteLength;
      return;
    }
    spool.append(payload); // cap reached → counted inside the spool
  }

  function waitForAck(timeoutMs: number): Promise<boolean> {
    return new Promise((resolve) => {
      const timer = setTimeout(() => {
        ackWaiter = null;
        resolve(false);
      }, timeoutMs);
      ackWaiter = () => {
        clearTimeout(timer);
        ackWaiter = null;
        resolve(true);
      };
    });
  }

  // Resolves once no ack has arrived for quietMs (the server drained what we
  // sent — its journaling is synchronous on receipt, so a quiet ack stream
  // after a segment flush means the whole segment is journaled), or at the
  // overall deadline (an IMU-only tail acks nothing; an open connection has
  // the data regardless).
  function waitForAckQuiet(quietMs: number, deadlineMs: number): Promise<void> {
    return new Promise((resolve) => {
      let quiet: NodeJS.Timeout;
      const done = (): void => {
        clearTimeout(quiet);
        clearTimeout(deadline);
        ackWaiter = null;
        resolve();
      };
      ackWaiter = () => {
        clearTimeout(quiet);
        quiet = setTimeout(done, quietMs);
      };
      const deadline = setTimeout(done, deadlineMs);
      quiet = setTimeout(done, quietMs);
    });
  }

  // Identical construction on create and resume: the server's journal
  // append-on-reopen verifies the raw_capture block matches the original.
  function rawCaptureBlock(): Record<string, unknown> {
    return {
      sensor: 'vlp16',
      calibration,
      ...(hasImu ? { imu: { format: RAW_IMU_FORMAT } } : {}),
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

  // Replays the spool segment by segment: each 16 MB segment is sent, then
  // committed (deleted) only after the server's ack stream has gone quiet —
  // its journaling is synchronous on receipt, so a disconnect at that point
  // can lose at most the in-flight segment, never create a duplicate.
  async function startReplay(): Promise<void> {
    if (replaying || !spool || spool.size === 0) {
      return;
    }
    replaying = true;
    const startBytes = spool.size;
    console.log(`spool: replaying ${(startBytes / 1e6).toFixed(1)} MB`);
    try {
      while (wsOpen && !closing) {
        // Drain-paced: each burst waits for the worker's ack stream to go
        // quiet before the next, so a replay self-throttles to the server's
        // odometry rate instead of overrunning the spin queue (spins dropped
        // from processing, though never from the journal).
        const result = await spool.replayOldest(ws, () => waitForAckQuiet(150, 15_000));
        if (!result) {
          break;
        }
        if (result.sentRecords > 0) {
          await waitForAckQuiet(300, 10_000);
        }
        spool.commitReplayed();
        if (result.tornBytes > 0) {
          console.warn(`spool: discarded ${result.tornBytes} B torn tail from a previous run`);
        }
      }
    } catch (error) {
      // Connection dropped mid-replay: the close handler schedules the
      // reconnect; already-committed segments are gone and the remainder
      // replays after the next resume.
      console.error(`spool: replay interrupted (${(error as Error).message})`);
      return;
    } finally {
      replaying = false;
    }
    // Live frames held during the replay now go out, oldest first, paced by
    // the same drain gate so the flush cannot overrun the worker either.
    if (liveQueue.length > 0) {
      const queued = liveQueue.length;
      let sincePace = 0;
      let flush: Promise<void> | null = null;
      try {
        for (const frame of liveQueue) {
          flush = new Promise<void>((resolve, reject) => {
            ws.send(frame, { binary: true }, (error) => (error ? reject(error) : resolve()));
          });
          sincePace += frame.byteLength;
          if (sincePace >= 256 * 1024) {
            await flush;
            sincePace = 0;
            await waitForAckQuiet(150, 15_000);
          }
        }
        if (flush && sincePace > 0) {
          await flush;
        }
        liveQueue.length = 0;
        liveQueueBytes = 0;
        console.log(`spool: replay complete, flushed ${queued} live frames held during replay`);
      } catch (error) {
        console.error(`spool: live-queue flush failed (${(error as Error).message}) — ${liveQueue.length} frames lost`);
        liveQueue.length = 0;
        liveQueueBytes = 0;
      }
    } else {
      console.log('spool: replay complete');
    }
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
    };
    if (message.type === 'session_ack') {
      sessionEstablished = true;
      reconnectDelayMs = 1000;
      resumeErrors = 0;
      lastSequence = Math.max(lastSequence, message.server_sequence ?? 0);
      if (!sourcesOpen) {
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
      } else {
        console.log(`session ${options.sessionId} resumed at server sequence ${lastSequence}`);
      }
      if (spool && spool.size > 0) {
        void startReplay();
      }
      return;
    }
    if (message.type === 'point_batch_ack') {
      acked += 1;
      if (typeof message.sequence === 'number') {
        lastSequence = message.sequence;
      }
      if (ackWaiter) {
        ackWaiter();
      }
      return;
    }
    if (message.type === 'error' && !closing) {
      console.error(`server error: ${message.message}`);
      if (spool && sessionEstablished) {
        // Reconnect loop territory (e.g. resume raced the server noticing the
        // old socket died). After repeated resume failures — a server restart
        // lost the session — fall back to a fresh create; the spool replays
        // into it either way.
        resumeErrors += 1;
        if (resumeErrors >= 3) {
          console.error('resume kept failing — creating a fresh session');
          sessionEstablished = false;
          lastSequence = 0;
        }
        ws.close();
        return;
      }
      process.exit(1);
    }
  }

  function connect(): void {
    ws = new WebSocket(options.serverUrl, { perMessageDeflate: false });
    ws.binaryType = 'nodebuffer';
    ws.on('open', () => {
      wsOpen = true;
      if (sessionEstablished) {
        ws.send(
          JSON.stringify({
            type: 'resume_session',
            protocol_version: 1,
            session_id: options.sessionId,
            publisher_id: options.publisherId,
            last_client_sequence: lastSequence,
            raw_capture: rawCaptureBlock(),
          }),
        );
      } else {
        ws.send(
          JSON.stringify({
            type: 'create_session',
            protocol_version: 1,
            session_id: options.sessionId,
            publisher_id: options.publisherId,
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
      if (!closing) {
        console.error(`server connection error: ${error.message}`);
      }
    });
    ws.on('close', () => {
      wsOpen = false;
      if (closing) {
        return;
      }
      if (!spool || !sessionEstablished) {
        console.error('server closed the connection');
        process.exit(1);
      }
      console.error(
        `server connection lost — buffering under ${options.spoolDir}, reconnecting in ${Math.round(reconnectDelayMs / 1000)}s`,
      );
      setTimeout(connect, reconnectDelayMs);
      reconnectDelayMs = Math.min(reconnectDelayMs * 2, 15000);
    });
  }

  const hasDeskew = Boolean(
    options.imuDeskewYawAxis || options.imuDeskewSign !== undefined || options.imuDeskewOffsetUs !== undefined,
  );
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
  // an unknown byte phase. Resync before forwarding: scan the phase 0-19 for a
  // run of structurally valid consecutive records (kind 1-3, flags ≤3, seq +1,
  // finite floats), then forward whole records from that boundary on.
  let imuRemainder: Buffer = Buffer.alloc(0);
  let imuSynced = false;

  function validRecordAt(buffer: Buffer, offset: number): boolean {
    const kind = buffer[offset];
    if (kind < 1 || kind > 3 || buffer[offset + 1] > 3) return false;
    if (
      !Number.isFinite(buffer.readFloatLE(offset + 8)) ||
      !Number.isFinite(buffer.readFloatLE(offset + 12)) ||
      !Number.isFinite(buffer.readFloatLE(offset + 16))
    ) {
      return false;
    }
    return true;
  }

  function resyncImu(): void {
    // Need at least two candidate records to validate seq continuity.
    while (imuRemainder.byteLength >= 2 * IMU_RECORD_BYTES) {
      for (let phase = 0; phase < IMU_RECORD_BYTES; phase += 1) {
        if (
          validRecordAt(imuRemainder, phase) &&
          validRecordAt(imuRemainder, phase + IMU_RECORD_BYTES) &&
          imuRemainder.readUInt16LE(phase + 2) ===
            ((imuRemainder.readUInt16LE(phase + IMU_RECORD_BYTES + 2) - 1) & 0xffff)
        ) {
          imuRemainder = imuRemainder.subarray(phase);
          imuSynced = true;
          return;
        }
      }
      // No phase matched: drop all but a tail that can still complete a record.
      imuRemainder = imuRemainder.subarray(imuRemainder.byteLength - IMU_RECORD_BYTES);
    }
  }

  function onImuChunk(chunk: Buffer): void {
    imuRemainder = Buffer.concat([imuRemainder, chunk]);
    if (!imuSynced) {
      resyncImu();
      if (!imuSynced) {
        return;
      }
      console.log('imu source: record stream synced');
    }
    const whole = imuRemainder.byteLength - (imuRemainder.byteLength % IMU_RECORD_BYTES);
    if (whole === 0) {
      return;
    }
    const records = imuRemainder.subarray(0, whole);
    imuRemainder = Buffer.from(imuRemainder.subarray(whole));
    emit(Buffer.concat([Buffer.from([RAW_FRAME_KIND_IMU]), records]));
    imuSent += whole / IMU_RECORD_BYTES;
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
        `forwarded ${forwarded} packets, ${acked} spins acked${hasImu ? `, ${imuSent} imu records` : ''}${spoolStats()}`,
      );
      lastLogged = forwarded;
    }
  });

  const shutdown = (): void => {
    if (closing) {
      return;
    }
    closing = true;
    // Stop forwarding, then ask the server to close. The server drains its own spin
    // queue and closes the session authoritatively, so this can be sent immediately —
    // no need to wait for the last acks to land.
    socket.close();
    if (wsOpen) {
      ws.send(
        JSON.stringify({
          type: 'close_session',
          session_id: options.sessionId,
          publisher_id: options.publisherId,
          sequence: lastSequence + 1,
        }),
      );
    }
    if (spool && spool.size > 0) {
      console.log(
        `spool: discarding ${(spool.size / 1e6).toFixed(1)} MB of undelivered frames with the closed session`,
      );
    }
    spool?.destroy();
    setTimeout(() => process.exit(0), 400);
  };
  process.on('SIGINT', shutdown);
  process.on('SIGTERM', shutdown);

  connect();
}

main();
