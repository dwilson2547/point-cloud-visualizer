import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';

import { connect, messagesOf, reservePort, startServer, stopServer } from './helpers.js';
import { JournalTail, RawJournalWriter, readRawJournal } from '../src/raw-journal.js';
import { replayRawCapture } from '../scripts/replay-raw-capture.js';
import { IMU_RECORD_BYTES, RAW_FRAME_KIND_IMU, RAW_FRAME_KIND_PACKET } from '../src/protocol.js';
import { encodeImuRecord, IMU_KIND_ACCEL } from '../src/imu-log.js';

// Raw capture journaling + replay: a raw capture records every received frame
// to <session>.raw, and replaying the journal through the inlet reproduces the
// same session content without the sensor.

function wireCalibration(): { lasers: { laserId: number; verticalDegrees: number }[] } {
  return {
    lasers: Array.from({ length: 16 }, (_, index) => ({ laserId: index, verticalDegrees: 0 })),
  };
}

function packet(azimuthDegrees: number, timestampUs: number): Buffer {
  const data = Buffer.alloc(1206);
  for (let blockIndex = 0; blockIndex < 12; blockIndex += 1) {
    const offset = blockIndex * 100;
    data.writeUInt16LE(0xeeff, offset);
    data.writeUInt16LE(Math.trunc(((azimuthDegrees + blockIndex) % 360) * 100), offset + 2);
    for (let channelIndex = 0; channelIndex < 32; channelIndex += 1) {
      const channelOffset = offset + 4 + channelIndex * 3;
      data.writeUInt16LE(500, channelOffset);
      data[channelOffset + 2] = 64;
    }
  }
  data.writeUInt32LE(timestampUs, 1200);
  return data;
}

interface SessionSummary {
  sessionId: string;
  totalPoints: number;
  pointBatches: number;
  closed: boolean;
}

async function sessionsOf(port: number, sessionId: string): Promise<SessionSummary | undefined> {
  const sessions = (await (await fetch(`http://127.0.0.1:${port}/sessions`)).json()) as SessionSummary[];
  return sessions.find((entry) => entry.sessionId === sessionId);
}

test('a raw capture journals every frame and replays to an equivalent session', async (t) => {
  const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-journal-'));
  const port = await reservePort();
  const server = await startServer(port, dataDir, { RECORDINGS_DIR: path.join(dataDir, 'recordings') });
  t.after(async () => {
    await stopServer(server);
    fs.rmSync(dataDir, { recursive: true, force: true });
  });

  const ws = await connect(`ws://127.0.0.1:${port}/ws/ingest`, 'journal-ingest');
  const messages = messagesOf(ws);
  ws.send(
    JSON.stringify({
      type: 'create_session',
      protocol_version: 1,
      session_id: 'journaled',
      publisher_id: 'raw-forwarder',
      started_at: '2026-12-13T00:00:00Z',
      frame_id: 'raw',
      units: 'meters',
      raw_capture: {
        sensor: 'vlp16',
        calibration: wireCalibration(),
        odometry: {
          minimum_points: 100,
          worker_command: [process.execPath, 'test/fixtures/stub-odom-worker.mjs'],
          worker_cwd: process.cwd(),
        },
        imu: { format: 'bno085_v1' },
      },
    }),
  );
  const ack = await messages.nextJson();
  assert.equal(ack.type, 'session_ack');

  // One full revolution of tagged packets plus IMU records.
  const azimuths = [300, 340, 5, 80, 160, 240, 320, 5, 80];
  for (const [index, azimuth] of azimuths.entries()) {
    ws.send(
      Buffer.concat([Buffer.from([RAW_FRAME_KIND_PACKET]), packet(azimuth, 1_000_000 + index * 1_500)]),
      { binary: true },
    );
    const imu = Buffer.alloc(IMU_RECORD_BYTES);
    encodeImuRecord(
      { kind: IMU_KIND_ACCEL, flags: 0, seq: index, tsUs: 500 + index * 1500, x: 0, y: 0, z: 9.81 },
      imu,
    );
    ws.send(Buffer.concat([Buffer.from([RAW_FRAME_KIND_IMU]), imu]), { binary: true });
  }
  const batchAck = await messages.nextJson();
  assert.equal(batchAck.type, 'point_batch_ack');
  const original = await sessionsOf(port, 'journaled');
  assert.ok(original, 'original session exists');
  assert.equal(original.pointBatches, 1);

  // close authoritatively so the journal flushes.
  ws.send(
    JSON.stringify({
      type: 'close_session',
      session_id: 'journaled',
      publisher_id: 'raw-forwarder',
      sequence: Number(batchAck.sequence) + 1,
    }),
  );
  await new Promise((resolve) => setTimeout(resolve, 200));
  ws.close();

  // The journal holds the create config and every frame.
  const journalPath = path.join(dataDir, 'log', 'journaled.raw');
  assert.ok(fs.existsSync(journalPath), 'journal written');
  const journal = readRawJournal(journalPath);
  assert.equal(journal.truncatedBytes, 0);
  assert.equal(journal.header.tagged, true);
  assert.equal(journal.header.create_raw_capture.sensor, 'vlp16');
  assert.equal(journal.frames.length, azimuths.length * 2);
  assert.equal(journal.frames[0].payload[0], RAW_FRAME_KIND_PACKET);
  assert.equal(journal.frames[1].payload[0], RAW_FRAME_KIND_IMU);

  // The recordings folder has the same file, and not the replay below.
  const recordings = path.join(dataDir, 'recordings');
  assert.equal(fs.statSync(path.join(recordings, 'journaled', 'a.raw')).ino, fs.statSync(journalPath).ino);

  // Replay through the same server: same bytes, new session, same result.
  const result = await replayRawCapture({
    journalPath,
    serverUrl: `ws://127.0.0.1:${port}/ws/ingest`,
    replaySessionId: 'journaled-replay',
    speed: 20,
  });
  assert.equal(result.spinsAcked, 1);
  const replayed = await sessionsOf(port, 'journaled-replay');
  assert.ok(replayed, 'replayed session exists');
  assert.equal(replayed.closed, true);
  assert.equal(replayed.pointBatches, original.pointBatches);
  assert.equal(replayed.totalPoints, original.totalPoints);

  // The replayed session carries its own journal and IMU sidecar.
  assert.ok(fs.existsSync(path.join(dataDir, 'log', 'journaled-replay.raw')));
  assert.deepEqual(fs.readdirSync(recordings), ['journaled']);
  assert.ok(fs.existsSync(path.join(dataDir, 'log', 'journaled-replay.imu')));
});

test('RawJournalWriter reopens an existing journal with the same config and appends', () => {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-journal-reopen-'));
  const journalPath = path.join(dir, 'session.raw');
  const header = { create_raw_capture: { sensor: 'vlp16', odometry: {} }, tagged: false };
  const first = new RawJournalWriter(journalPath, header);
  first.writeFrame(Buffer.from('frame-one'), 1);
  first.writeFrame(Buffer.from('frame-two'), 2);
  first.close();

  // A reconnect reopens the same file (raw-capture resume) and appends.
  const second = new RawJournalWriter(journalPath, header);
  second.writeFrame(Buffer.from('frame-three'), 3);
  second.close();

  const journal = readRawJournal(journalPath);
  assert.equal(journal.frames.length, 3);
  assert.deepEqual(journal.frames.map((frame) => frame.payload.toString()), [
    'frame-one',
    'frame-two',
    'frame-three',
  ]);
  fs.rmSync(dir, { recursive: true, force: true });
});

test('RawJournalWriter refuses to reopen a journal with a different capture config', () => {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-journal-mismatch-'));
  const journalPath = path.join(dir, 'session.raw');
  const original = new RawJournalWriter(journalPath, {
    create_raw_capture: { sensor: 'vlp16', odometry: { min_range: 0.5 } },
    tagged: false,
  });
  original.writeFrame(Buffer.from('frame-one'), 1);
  original.close();

  assert.throws(
    () =>
      new RawJournalWriter(journalPath, {
        create_raw_capture: { sensor: 'vlp16', odometry: { min_range: 0.8 } },
        tagged: false,
      }),
    /different raw_capture config/,
  );
  // The journal is untouched by the refused reopen.
  assert.equal(readRawJournal(journalPath).frames.length, 1);
  fs.rmSync(dir, { recursive: true, force: true });
});

// Following a journal while it is written (src/live-join.ts).
function journalFile(t: { after(fn: () => void): void }): string {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-tail-'));
  t.after(() => fs.rmSync(dir, { recursive: true, force: true }));
  return path.join(dir, 'walk.raw');
}
const payloads = (frames: { payload: Buffer }[]): string[] => frames.map((f) => f.payload.toString());

test('following a journal gives every frame once, whole, however it arrives', (t) => {
  const file = journalFile(t);
  const written = Array.from({ length: 40 }, (_, i) => `frame ${i} ${'x'.repeat(i * 7)}`);
  const whole = `${file}.whole`;
  const writer = new RawJournalWriter(whole, { create_raw_capture: { sensor: 'x' }, tagged: true });
  written.forEach((text, i) => writer.writeFrame(Buffer.from(text), 1_000 + i));
  writer.close();
  const bytes = fs.readFileSync(whole);

  assert.throws(() => new JournalTail(file)); // not there yet
  fs.writeFileSync(file, bytes.subarray(0, 30));
  assert.throws(() => new JournalTail(file), /truncated header/);
  const headerEnd = bytes.length - written.reduce((n, text) => n + 24 + text.length, 0);
  fs.writeFileSync(file, bytes.subarray(0, headerEnd));
  const tail = new JournalTail(file);
  t.after(() => tail.close());
  assert.deepEqual(tail.header, { create_raw_capture: { sensor: 'x' }, tagged: true });
  const got: { payload: Buffer; wallUs: number }[] = [];
  for (let at = headerEnd; at < bytes.length; at += 37) {
    fs.appendFileSync(file, bytes.subarray(at, Math.min(at + 37, bytes.length)));
    got.push(...tail.read(100));
  }
  for (let more = tail.read(100); more.length > 0; more = tail.read(100)) got.push(...more);
  assert.deepEqual(payloads(got), written);
  assert.deepEqual(got.map((f) => f.wallUs), written.map((_, i) => 1_000 + i));
  assert.equal(tail.discardedBytes, 0);
  assert.equal(tail.unreadBytes, 0);
});

test('following a journal goes on behind a record that a crash cut short', (t) => {
  const file = journalFile(t);
  const header = { create_raw_capture: {}, tagged: false };
  const first = new RawJournalWriter(file, header);
  first.writeFrame(Buffer.from('one'), 1);
  first.writeFrame(Buffer.from('cut short here'), 2);
  first.close();
  fs.truncateSync(file, fs.statSync(file).size - 5);
  const tail = new JournalTail(file);
  t.after(() => tail.close());
  assert.deepEqual(payloads(tail.read(1_000)), ['one']);
  assert.deepEqual(tail.read(1_000), []); // may still be completed
  const second = new RawJournalWriter(file, header); // the server is back
  second.writeFrame(Buffer.from('two'), 3);
  second.writeFrame(Buffer.from('three'), 4);
  second.close();
  const got: string[] = [];
  for (let i = 0; i < 3; i += 1) got.push(...payloads(tail.read(1_000)));
  assert.deepEqual(got, ['two', 'three']);
  assert.ok(tail.discardedBytes > 0);
});

test('following a journal from its end skips what was there, also half a record', (t) => {
  const file = journalFile(t);
  const writer = new RawJournalWriter(file, { create_raw_capture: {}, tagged: false });
  writer.writeFrame(Buffer.from('old'), 1);
  const cut = fs.statSync(file).size + 10;
  writer.writeFrame(Buffer.from('being written'), 2);
  const rest = fs.readFileSync(file).subarray(cut);
  fs.truncateSync(file, cut);
  const tail = new JournalTail(file, { fromEnd: true });
  t.after(() => tail.close());
  fs.appendFileSync(file, rest);
  writer.writeFrame(Buffer.from('new'), 3);
  writer.close();
  assert.deepEqual(payloads(tail.read(1_000)), ['new']);
  assert.equal(tail.discardedBytes, 0); // nothing was lost
});
