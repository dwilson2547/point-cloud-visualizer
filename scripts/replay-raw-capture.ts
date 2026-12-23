// Replay a raw capture journal through the server's raw inlet — the offline
// development loop for odometry/fusion changes (docs/vlp16-moving-odometry.md):
// a journaled capture (src/raw-journal.ts) is re-run exactly as the live
// forwarder ran it, without the sensor, so new deskew/alignment code can be
// validated against the same bytes repeatedly.
//
// Usage:
//   npx tsx scripts/replay-raw-capture.ts --session-id <id> [--data-dir <server data folder>] \
//     [--replay-session-id <id>] [--server-url ws://localhost:8080/ws/ingest] \
//     [--speed 1] [--worker-command <path>] [--no-imu-deskew]
//
// Frames are paced by their recorded wall-clock stamps (÷ speed); the
// create_session block is rebuilt from the journal header, so the replay speaks
// the same framing (tagged/bare) and odometry options as the original
// connection. `--worker-command` overrides the odometry worker for tests or
// experimental fusion builds. `--no-imu-deskew` strips the deskew constants from
// the rebuilt config — the A/B companion replay for measuring what deskew bought.

import fs from 'node:fs';
import path from 'node:path';
import process from 'node:process';
import { WebSocket } from 'ws';

import { readRawJournal } from '../src/raw-journal.js';
import { journalOf } from '../src/recordings.js';

export interface ReplayOptions {
  journalPath: string;
  serverUrl: string;
  replaySessionId: string;
  speed: number;
  workerCommand?: string[];
  // Strip raw_capture.odometry.imu_deskew from the journal's config: replay the
  // same bytes through KISS-ICP's own deskew instead of the gyro path.
  noImuDeskew?: boolean;
  // Add raw_capture.odometry.imu_gravity to the journal's config (works on
  // captures taken without it): the A/B companion for the gravity path.
  imuGravityTauMs?: number;
  // Override raw_capture.odometry.min_range / max_range: the range gate sweep
  // (docs/vlp16-moving-odometry.md) replays the same journal with different
  // close-range cuts without re-capturing.
  minRange?: number;
  maxRange?: number;
  // Override raw_capture.odometry.imu_deskew.offset_us: rescue a capture whose
  // live-measured offset went stale (e.g. the ESP32 CDC-reset between the
  // measure tool and the forwarder restarting its micros() clock). The true
  // value is computable from the journal itself (last packet sensor ts vs last
  // gyro ts, both wall-stamped).
  deskewOffsetUs?: number;
  // Stop after replaying this many seconds of journal time (wall-clock span of
  // the frames). Bounded test replays of real captures.
  maxSeconds?: number;
  // Start this many seconds into the journal (skip the stationary prefix).
  skipSeconds?: number;
}

export interface ReplayResult {
  frames: number;
  spinsAcked: number;
  wallSeconds: number;
}

const sleep = (ms: number): Promise<void> => new Promise((resolve) => setTimeout(resolve, ms));

export async function replayRawCapture(options: ReplayOptions): Promise<ReplayResult> {
  const journal = readRawJournal(options.journalPath);
  if (journal.truncatedBytes > 0) {
    console.warn(`journal had ${journal.truncatedBytes} discarded tail/corrupt bytes`);
  }
  if (journal.frames.length === 0) {
    throw new Error('journal contains no frames');
  }
  const rawCapture = { ...(journal.header.create_raw_capture as Record<string, unknown>) };
  if (options.workerCommand) {
    rawCapture.odometry = {
      ...((rawCapture.odometry as Record<string, unknown>) ?? {}),
      worker_command: options.workerCommand,
    };
  }
  if (options.noImuDeskew && rawCapture.odometry && (rawCapture.odometry as Record<string, unknown>).imu_deskew) {
    const odometry = { ...(rawCapture.odometry as Record<string, unknown>) };
    delete odometry.imu_deskew;
    rawCapture.odometry = odometry;
  }
  if (options.imuGravityTauMs !== undefined) {
    const odometry = { ...((rawCapture.odometry as Record<string, unknown>) ?? {}) };
    odometry.imu_gravity = { time_constant_ms: options.imuGravityTauMs };
    rawCapture.odometry = odometry;
  }
  if (options.minRange !== undefined || options.maxRange !== undefined) {
    const odometry = { ...((rawCapture.odometry as Record<string, unknown>) ?? {}) };
    if (options.minRange !== undefined) odometry.min_range = options.minRange;
    if (options.maxRange !== undefined) odometry.max_range = options.maxRange;
    rawCapture.odometry = odometry;
  }
  if (options.deskewOffsetUs !== undefined) {
    const odometry = { ...((rawCapture.odometry as Record<string, unknown>) ?? {}) };
    const deskew = { ...((odometry.imu_deskew as Record<string, unknown>) ?? {}) };
    deskew.offset_us = options.deskewOffsetUs;
    odometry.imu_deskew = deskew;
    rawCapture.odometry = odometry;
  }
  const ws = new WebSocket(options.serverUrl, { perMessageDeflate: false });
  ws.binaryType = 'nodebuffer';
  const started = Date.now();
  let spinsAcked = 0;
  let lastSequence = 0;

  await new Promise<void>((resolve, reject) => {
    ws.once('error', (error: Error) => reject(error));
    ws.once('open', () => {
      ws.send(
        JSON.stringify({
          type: 'create_session',
          protocol_version: 1,
          session_id: options.replaySessionId,
          publisher_id: 'raw-replay',
          started_at: new Date().toISOString(),
          frame_id: 'raw_replay',
          units: 'meters',
          raw_capture: rawCapture as never,
        }),
      );
      ws.on('message', (data: Buffer, isBinary: boolean) => {
        if (isBinary) return;
        const message = JSON.parse(data.toString()) as {
          type: string;
          sequence?: number;
          server_sequence?: number;
          message?: string;
        };
        if (message.type === 'session_ack') {
          lastSequence = message.server_sequence ?? 0;
          resolve();
        } else if (message.type === 'point_batch_ack') {
          spinsAcked += 1;
          if (typeof message.sequence === 'number') {
            lastSequence = message.sequence;
          }
        } else if (message.type === 'error') {
          reject(new Error(`server error: ${message.message}`));
        }
      });
    });
    ws.once('close', () => reject(new Error('server closed the connection before ack')));
  });

  const journalStartUs = journal.frames[0].wallUs;
  const inWindow = (f: { wallUs: number }) => {
    const t = (f.wallUs - journalStartUs) / 1e6;
    return t >= (options.skipSeconds ?? 0) && (!options.maxSeconds || t <= options.skipSeconds! + options.maxSeconds);
  };
  const windowFrames = journal.frames.filter(inWindow);
  if (windowFrames.length === 0) {
    throw new Error('empty replay window');
  }
  const maxFrames = windowFrames.length;
  let lastWallUs = windowFrames[0].wallUs;
  for (const frame of windowFrames) {
    const deltaUs = Math.max(0, frame.wallUs - lastWallUs);
    lastWallUs = frame.wallUs;
    const delayMs = deltaUs / 1000 / options.speed;
    if (delayMs > 0.5) {
      await sleep(delayMs);
    }
    if (ws.readyState !== WebSocket.OPEN) {
      throw new Error('connection lost during replay');
    }
    ws.send(frame.payload, { binary: true });
  }

  // Let the server drain in-flight spins, then close authoritatively.
  await new Promise<void>((resolve) => {
    ws.send(
      JSON.stringify({
        type: 'close_session',
        session_id: options.replaySessionId,
        publisher_id: 'raw-replay',
        sequence: lastSequence + 1,
      }),
    );
    const drain = (): void => {
      if (spinsAckedKnownStable()) {
        ws.close();
        resolve();
      } else {
        setTimeout(drain, 100);
      }
    };
    let acksSeen = spinsAcked;
    const spinsAckedKnownStable = (): boolean => {
      if (ws.readyState !== WebSocket.OPEN) {
        return true;
      }
      if (spinsAcked === acksSeen) {
        return true;
      }
      acksSeen = spinsAcked;
      return false;
    };
    setTimeout(drain, 400);
  });

  return {
    frames: journal.frames.length,
    spinsAcked,
    wallSeconds: (Date.now() - started) / 1000,
  };
}

function parseArgs(argv: string[]): ReplayOptions & { done?: boolean } {
  const values = new Map<string, string>();
  for (let i = 0; i < argv.length; i += 2) {
    values.set(argv[i], argv[i + 1] ?? '');
  }
  const sessionId = values.get('--session-id');
  if (!sessionId) {
    throw new Error(
      'usage: replay-raw-capture.ts --session-id <id> [--data-dir <server data folder>] [--replay-session-id <id>] [--server-url <url>] [--speed 1] [--max-seconds <s>] [--worker-command <path>]',
    );
  }
  const workerCommand = values.get('--worker-command');
  return {
    journalPath: journalOf(sessionId, values.get('--data-dir')),
    serverUrl: values.get('--server-url') ?? 'ws://localhost:8080/ws/ingest',
    replaySessionId: values.get('--replay-session-id') ?? `${sessionId}-replay`,
    speed: values.get('--speed') ? Number(values.get('--speed')) : 1,
    maxSeconds: values.get('--max-seconds') ? Number(values.get('--max-seconds')) : undefined,
    skipSeconds: values.get('--skip-seconds') ? Number(values.get('--skip-seconds')) : undefined,
    noImuDeskew: argv.includes('--no-imu-deskew'),
    ...(values.get('--imu-gravity-tau-ms') ? { imuGravityTauMs: Number(values.get('--imu-gravity-tau-ms')) } : {}),
    ...(values.get('--min-range') ? { minRange: Number(values.get('--min-range')) } : {}),
    ...(values.get('--max-range') ? { maxRange: Number(values.get('--max-range')) } : {}),
    ...(values.get('--imu-deskew-offset-us') ? { deskewOffsetUs: Number(values.get('--imu-deskew-offset-us')) } : {}),
    ...(workerCommand ? { workerCommand: [process.execPath, workerCommand] } : {}),
  };
}

if (process.argv[1] && path.resolve(process.argv[1]).endsWith(path.join('scripts', 'replay-raw-capture.ts'))) {
  const options = parseArgs(process.argv.slice(2));
  if (!fs.existsSync(options.journalPath)) {
    throw new Error(`no journal at ${options.journalPath}`);
  }
  replayRawCapture(options)
    .then((result) => {
      console.log(
        `replayed ${result.frames} frames -> ${result.spinsAcked} spins acked in ${result.wallSeconds.toFixed(1)}s (session ${options.replaySessionId})`,
      );
    })
    .catch((error: Error) => {
      console.error(error.message);
      process.exit(1);
    });
}
