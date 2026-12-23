// Puts a recording back in the order the sensors measured it.
//
// Until 2026-12-23 the forwarder could mix live frames into the ones it resent after a lost
// connection, and could send a stretch twice (docs/issues/2026_12_23_data_dropped_when_behind.md).
// Those recordings are complete, only shuffled. Every packet carries its sensor's clock, so
// the order can be had back. The file on disk is never changed.

import { IMU_KIND_ACCEL, IMU_KIND_STATUS } from './imu-log.js';
import { IMU_RECORD_BYTES, RAW_FRAME_KIND_IMU, RAW_FRAME_KIND_PACKET } from './protocol.js';

const PACKET_BYTES = 1206;
const HOUR_US = 3_600_000_000;
const PACKET_US = 1_327; // between two packets of a VLP-16
const IMU_CLOCK = 2 ** 32;
const SEQ = 0x1_0000;

interface Frame {
  payload: Buffer;
  wallUs: number;
}

interface Placed<T> {
  frame: T;
  us: number; // the sensor's clock without its wraps
}

export interface Reordered<T> {
  frames: T[];
  moved: number;
  repeated: number; // received twice, kept once
}

const wrapped = (us: number, range: number): number => {
  const rest = ((us % range) + range) % range;
  return rest >= range / 2 ? rest - range : rest;
};

// A frame that is older than the ones before it either fills a hole they left, or repeats
// one of them. Anything else is a sensor whose clock started again: from there on the order
// of arrival is all there is.
function sorted<T extends Frame>(
  frames: T[],
  clock: (frame: T) => number,
  range: number,
  fits: (before: Placed<T> | undefined, frame: Placed<T>, after: Placed<T>) => boolean,
): { frames: T[]; moved: number; repeated: number } {
  const done: T[] = [];
  let run: Placed<T>[] = [];
  let moved = 0;
  let repeated = 0;
  for (const frame of frames) {
    const last = run.at(-1);
    const placed = { frame, us: last ? last.us + wrapped(clock(frame) - (last.us % range), range) : clock(frame) };
    if (!last || placed.us > last.us) {
      run.push(placed);
      continue;
    }
    let at = run.length; // of the first frame that is not older
    while (at > 0 && run[at - 1].us >= placed.us) at -= 1;
    const same = run[at];
    if (same.us === placed.us) {
      if (same.frame.payload.equals(frame.payload)) repeated += 1;
      else run.splice(at + 1, 0, placed);
    } else if (fits(run[at - 1], placed, same)) {
      run.splice(at, 0, placed);
      moved += 1;
    } else {
      for (const { frame: kept } of run) done.push(kept);
      run = [{ frame, us: clock(frame) }];
    }
  }
  for (const { frame: kept } of run) done.push(kept);
  return { frames: done, moved, repeated };
}

function startsWithRecords(payload: Buffer): boolean {
  for (let at = 1; at < payload.byteLength; at += IMU_RECORD_BYTES) {
    if (payload[at] < IMU_KIND_ACCEL || payload[at] > IMU_KIND_STATUS || payload[at + 1] !== 0) return false;
  }
  return true;
}

const imuSeq = (payload: Buffer, record: number): number => payload.readUInt16LE(1 + record * IMU_RECORD_BYTES + IMU_SEQ_AT);
const lastRecord = (payload: Buffer): number => (payload.byteLength - 1) / IMU_RECORD_BYTES - 1;

// Byte offsets inside a record (src/imu-log.ts).
const IMU_SEQ_AT = 2;
const IMU_TS_AT = 4;

export function inSensorOrder<T extends Frame>(frames: T[], tagged: boolean): Reordered<T> {
  const packetAt = tagged ? 1 : 0;
  const isPacket = ({ payload }: T): boolean =>
    payload.byteLength === packetAt + PACKET_BYTES && (!tagged || payload[0] === RAW_FRAME_KIND_PACKET);
  const isImu = ({ payload }: T): boolean =>
    tagged && payload[0] === RAW_FRAME_KIND_IMU && payload.byteLength > 1 && (payload.byteLength - 1) % IMU_RECORD_BYTES === 0;

  const packets = sorted(
    frames.filter(isPacket),
    ({ payload }) => payload.readUInt32LE(packetAt + 1200),
    HOUR_US,
    (before, frame, after) =>
      before !== undefined && after.us - before.us > 1.5 * PACKET_US && frame.us - before.us > PACKET_US / 2,
  );
  // The forwarder of 2026-12-14 lost track of where records start (docs/issues/2026_12_15_*), so one
  // can start anywhere in its blocks. src/imu-framer.ts finds them; there is no order to read here.
  const imuFrames = frames.filter(isImu);
  const imu = !imuFrames.every(({ payload }) => startsWithRecords(payload)) ? { frames: imuFrames, moved: 0, repeated: 0 } : sorted(
    imuFrames,
    ({ payload }) => payload.readUInt32LE(1 + IMU_TS_AT),
    IMU_CLOCK,
    (before, frame, after) => {
      if (!before) return false;
      // Its numbers have to lie between those of its neighbours.
      const from = imuSeq(before.frame.payload, lastRecord(before.frame.payload));
      const ahead = (seq: number): number => (seq - from + SEQ) % SEQ;
      const first = ahead(imuSeq(frame.frame.payload, 0));
      const last = ahead(imuSeq(frame.frame.payload, lastRecord(frame.frame.payload)));
      return first > 0 && first <= last && last < ahead(imuSeq(after.frame.payload, 0));
    },
  );
  const moved = packets.moved + imu.moved;
  const repeated = packets.repeated + imu.repeated;
  if (moved + repeated === 0) return { frames, moved, repeated };

  // Each kind goes back into the places its own frames arrived in, so arrival times keep rising.
  const next = { packet: 0, imu: 0 };
  const ordered: T[] = [];
  for (const slot of frames) {
    const from = isPacket(slot) ? packets.frames[next.packet++] : isImu(slot) ? imu.frames[next.imu++] : slot;
    if (from) ordered.push(from === slot ? slot : { ...from, wallUs: slot.wallUs });
  }
  return { frames: ordered, moved, repeated };
}
