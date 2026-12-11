// Thin raw-packet forwarder: the Phase-2 client. Binds the sensor's UDP port and
// forwards every packet as a binary WebSocket frame to the server's raw capture
// inlet, which assembles spins and runs odometry itself (docs/protocol-v1.md § raw
// capture). The capture host needs nothing but this process and a route to the
// server — no odometry stack, no calibration math, no Python.

import fs from 'node:fs';
import { createSocket } from 'node:dgram';
import process from 'node:process';
import { WebSocket } from 'ws';

interface Options {
  serverUrl: string;
  sessionId: string;
  publisherId: string;
  udpPort: number;
  calibrationFile: string;
  frameId: string;
  minRange?: number;
  maxRange?: number;
  voxelSize?: number;
  minimumPoints?: number;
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
  return {
    serverUrl: values.get('--server-url') ?? 'ws://localhost:8080/ws/ingest',
    sessionId: need('--session-id'),
    publisherId: values.get('--publisher-id') ?? 'vlp16-raw',
    udpPort: values.get('--udp-port') ? Number(values.get('--udp-port')) : 2368,
    calibrationFile: need('--calibration-file'),
    frameId: values.get('--frame-id') ?? 'raw_vlp16',
    minRange: optional('--min-range'),
    maxRange: optional('--max-range'),
    voxelSize: optional('--voxel-size'),
    minimumPoints: optional('--minimum-points'),
  };
}

function main(): void {
  const options = parseArgs(process.argv.slice(2));
  const calibration = JSON.parse(fs.readFileSync(options.calibrationFile, 'utf8'));
  const socket = createSocket('udp4');
  const ws = new WebSocket(options.serverUrl, { perMessageDeflate: false });
  ws.binaryType = 'nodebuffer';

  let forwarded = 0;
  let acked = 0;
  let lastLogged = 0;
  // The server owns the sequence space in raw mode; track it from the acks so
  // close_session can supply the exact next sequence the session store asserts.
  let lastSequence = 0;
  let closing = false;

  ws.on('open', () => {
    ws.send(
      JSON.stringify({
        type: 'create_session',
        protocol_version: 1,
        session_id: options.sessionId,
        publisher_id: options.publisherId,
        started_at: new Date().toISOString(),
        frame_id: options.frameId,
        units: 'meters',
        raw_capture: {
          sensor: 'vlp16',
          calibration,
          odometry: {
            ...(options.minRange !== undefined ? { min_range: options.minRange } : {}),
            ...(options.maxRange !== undefined ? { max_range: options.maxRange } : {}),
            ...(options.voxelSize !== undefined ? { voxel_size: options.voxelSize } : {}),
            ...(options.minimumPoints !== undefined ? { minimum_points: options.minimumPoints } : {}),
          },
        },
      }),
    );
  });

  ws.on('message', (data, isBinary) => {
    if (isBinary) {
      return;
    }
    const message = JSON.parse(data.toString()) as {
      type: string;
      message?: string;
      sequence?: number;
      server_sequence?: number;
    };
    if (message.type === 'session_ack') {
      lastSequence = message.server_sequence ?? 0;
      console.log(`session ${options.sessionId} accepted — forwarding UDP ${options.udpPort}`);
      socket.bind(options.udpPort);
      return;
    }
    if (message.type === 'point_batch_ack') {
      acked += 1;
      if (typeof message.sequence === 'number') {
        lastSequence = message.sequence;
      }
      return;
    }
    if (message.type === 'error' && !closing) {
      console.error(`server error: ${message.message}`);
      process.exit(1);
    }
  });

  socket.on('message', (packet) => {
    if (ws.readyState !== WebSocket.OPEN) {
      return;
    }
    ws.send(packet, { binary: true });
    forwarded += 1;
    if (forwarded - lastLogged >= 7500) {
      // ~10 s of packets at the VLP-16's 753 pps.
      console.log(`forwarded ${forwarded} packets, ${acked} spins acked`);
      lastLogged = forwarded;
    }
  });

  ws.on('close', () => {
    console.error('server closed the connection');
    process.exit(1);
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
    if (ws.readyState === WebSocket.OPEN) {
      ws.send(
        JSON.stringify({
          type: 'close_session',
          session_id: options.sessionId,
          publisher_id: options.publisherId,
          sequence: lastSequence + 1,
        }),
      );
    }
    setTimeout(() => process.exit(0), 400);
  };
  process.on('SIGINT', shutdown);
  process.on('SIGTERM', shutdown);
}

main();
