// Cuts a stretch out of a raw recording, for a reference walk that is small enough to keep on every
// machine (docs/reference-walks.md). Frames are copied as they are; only whole ones, nothing re-encoded.
//
//   npx tsx scripts/cut-recording.ts <from.raw> <to.raw> <start s> <end s> [<recording that sets time zero>]
//
// The two lidars' recordings begin at different moments, so B is cut by A's clock: give A as the last argument.

import fs from 'node:fs';
import path from 'node:path';
import process from 'node:process';

import { lidarPacket } from '../src/dual-head-join.js';
import { readRawJournal, RawJournalWriter } from '../src/raw-journal.js';
import { VLP16_PACKET_BYTES } from '../src/spin-assembler.js';

export function cutRecording(from: string, to: string, startS: number, endS: number, zeroFrom = from): number {
  if (!(startS >= 0 && endS > startS)) throw new Error(`cannot cut from ${startS} to ${endS} s`);
  if (fs.existsSync(to)) throw new Error(`${to} is there already`);
  const { header, frames } = readRawJournal(from);
  const zeroUs = (zeroFrom === from ? frames : readRawJournal(zeroFrom).frames)[0].wallUs;
  const [startUs, endUs] = [zeroUs + startS * 1e6, zeroUs + endS * 1e6];
  const kept = frames.filter((f) => f.wallUs >= startUs && f.wallUs < endUs);
  if (kept.length === 0) throw new Error(`${from} has nothing between ${startS} and ${endS} s`);

  // The IMU offset in the header is for the hour the recording began in. A cut that begins after the lidar's
  // clock started over would be an hour off.
  let last = 0;
  for (const frame of frames) {
    if (frame.wallUs >= startUs) break;
    const packet = lidarPacket(frame.payload, header.tagged);
    if (packet?.byteLength !== VLP16_PACKET_BYTES) continue;
    const clock = packet.readUInt32LE(1200);
    if (clock < last - 5e6) throw new Error('the lidar clock starts over before that stretch; cut from an earlier start');
    last = clock;
  }

  const writer = new RawJournalWriter(to, header);
  for (const frame of kept) writer.writeFrame(frame.payload, frame.wallUs);
  writer.close();
  return kept.length;
}

if (process.argv[1] && path.basename(process.argv[1]) === 'cut-recording.ts') {
  const [from, to, start, end, zeroFrom] = process.argv.slice(2);
  if (!end) {
    console.error('usage: cut-recording.ts <from.raw> <to.raw> <start s> <end s> [<recording that sets time zero>]');
    process.exit(1);
  }
  console.log(`${cutRecording(from, to, Number(start), Number(end), zeroFrom)} frames`);
}
