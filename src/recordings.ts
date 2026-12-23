// The one place for recordings, the same on every machine (docs/recordings.md):
//
//   ~/pcv-recordings/<recording>/a.raw    lidar A, and the IMU
//   ~/pcv-recordings/<recording>/b.raw    lidar B, when there was one
//
// A server that records keeps writing to its own data folder. With RECORDINGS_DIR set it also gives the file its
// name here, as a hard link: the same bytes, no copy, and nothing to do when the capture ends.

import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';

export type Lidar = 'a' | 'b';

export const recordingsDir = (): string => process.env.PCV_RECORDINGS ?? path.join(os.homedir(), 'pcv-recordings');

export const recordingFile = (recording: string, lidar: Lidar, dir = recordingsDir()): string =>
  path.join(dir, recording, `${lidar}.raw`);

/** `walk-2026-12-20-221715-b` is lidar b of `walk-2026-12-20-221715`; a session without -a or -b had one lidar. */
export function recordingOf(sessionId: string): { recording: string; lidar: Lidar } {
  const paired = /^(.+)-([ab])$/.exec(sessionId);
  return paired ? { recording: paired[1], lidar: paired[2] as Lidar } : { recording: sessionId, lidar: 'a' };
}

/**
 * Gives a raw file its name in the recordings folder. The same file again is fine; another file under that name is
 * an error, and neither is touched.
 */
export function linkRecording(rawFile: string, sessionId: string, dir: string): string {
  const { recording, lidar } = recordingOf(sessionId);
  const target = recordingFile(recording, lidar, dir);
  fs.mkdirSync(path.dirname(target), { recursive: true });
  try {
    fs.linkSync(rawFile, target);
  } catch (error) {
    if ((error as NodeJS.ErrnoException).code !== 'EEXIST') throw error;
    const [have, want] = [fs.statSync(target), fs.statSync(rawFile)];
    if (have.ino !== want.ino || have.dev !== want.dev) throw new Error(`${target} exists and is another recording`);
  }
  return target;
}

/** Where a session's raw file is: in a server's data folder when one is given, or else in the recordings folder. */
export function journalOf(sessionId: string, dataDir?: string): string {
  if (dataDir !== undefined) return path.join(dataDir, 'log', `${sessionId}.raw`);
  const { recording, lidar } = recordingOf(sessionId);
  return recordingFile(recording, lidar);
}

/** Recordings by name, with the lidars each has. */
export function listRecordings(dir = recordingsDir()): Map<string, Lidar[]> {
  const found = new Map<string, Lidar[]>();
  if (!fs.existsSync(dir)) return found;
  for (const name of fs.readdirSync(dir).sort()) {
    const lidars = (['a', 'b'] as const).filter((lidar) => fs.existsSync(recordingFile(name, lidar, dir)));
    if (lidars.length > 0) found.set(name, lidars);
  }
  return found;
}
