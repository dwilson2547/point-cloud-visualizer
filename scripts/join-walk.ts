// The short way to make one joined map from both lidars, on the machine that recorded
// the walk (the travel server: one server process and data folder per lidar).
//
//   join-walk                 the newest walk
//   join-walk 2217            the walk whose name contains "2217"
//   join-walk --list          every walk, and which are joined
//   join-walk --again [walk]  join it once more, under a new name
//   join-walk --min-range 0.8 cut returns nearer than 0.8 m to a lidar (default: the
//                             capture's, 0.5 m), to keep the person carrying the rig out
//   join-walk --remove-body   drop the person carrying the rig from every spin before odometry
//                             (src/body-filter.ts; sized for the 1.75 m operator of Dec 2026)
//   join-walk --voxel-size 0.1 match each spin against a finer map (default 0.25 m). This is
//                             KISS-ICP's own map for finding the pose; what the server stores
//                             and shows stays at its 4 cm
//   join-walk --calibration heights  with Velodyne's height for each laser, into
//                             <walk>-joined-heights (default: plain; src/head-calibration.ts)
//
// The work is done by scripts/replay-merged-dual.ts; this picks the recordings, refuses
// while something is recording, and shows progress. Installed as a command by linking
// scripts/join-walk into /usr/local/bin.
//
// The recordings are in ~/pcv-recordings (docs/recordings.md; PCV_RECORDINGS for another folder).

import os from 'node:os';
import path from 'node:path';
import process from 'node:process';

import { DEFAULT_BODY_CYLINDER } from '../src/body-filter.js';
import { CALIBRATION_NAMES, DEFAULT_CALIBRATION, calibrationNamed, mapSuffix, type HeadCalibration } from '../src/head-calibration.js';
import { listRecordings, recordingFile, recordingsDir, type Lidar } from '../src/recordings.js';
import { replayMergedDual } from './replay-merged-dual.js';

const PORT_A = 8080;
const PORT_B = 8081;
// A session that got data this recently and is not closed is still being written.
const ACTIVE_MS = 60_000;

export interface SessionInfo {
  sessionId: string;
  closed: boolean;
  lastSeenAt: string;
  pointBatches: number;
}

export interface Walk {
  name: string;
  joined: string[]; // finished joined maps
  spins: number; // roughly how many the joined map will have
}

export interface Request {
  list: boolean;
  again: boolean;
  match?: string;
  minRange?: number;
  removeBody?: boolean;
  voxelSize?: number;
  calibration?: HeadCalibration;
}

export type Plan = { walk: Walk; outputId: string } | { refuse: string };

export function parseRequest(argv: string[]): Request {
  const request: Request = { list: false, again: false };
  for (let i = 0; i < argv.length; i += 1) {
    const arg = argv[i];
    if (arg === '--list' || arg === '-l') request.list = true;
    else if (arg === '--again') request.again = true;
    else if (arg === '--remove-body') request.removeBody = true;
    else if (arg === '--min-range') {
      const metres = Number(argv[(i += 1)]);
      if (!Number.isFinite(metres) || metres < 0 || metres > 5) throw new Error('--min-range takes metres, e.g. --min-range 0.8');
      request.minRange = metres;
    } else if (arg === '--voxel-size') {
      const metres = Number(argv[(i += 1)]);
      if (!(metres >= 0.05 && metres <= 2)) throw new Error('--voxel-size takes metres from 0.05 to 2, e.g. --voxel-size 0.1');
      request.voxelSize = metres;
    } else if (arg === '--calibration') request.calibration = calibrationNamed(argv[(i += 1)]);
    else if (arg.startsWith('-')) {
      throw new Error(
        `usage: join-walk [--list] [--again] [--min-range <m>] [--voxel-size <m>] [--remove-body] [--calibration ${CALIBRATION_NAMES}] [part of the walk name]`,
      );
    }
    else if (request.match !== undefined) throw new Error('give one walk at a time');
    else request.match = arg;
  }
  return request;
}

// Walks with a raw recording from both lidars, oldest first. Names start with the date
// and time, so they sort by age.
export function findWalks(recordings: Map<string, Lidar[]>, sessions: SessionInfo[]): Walk[] {
  const spins = new Map(sessions.map((s) => [s.sessionId, s.pointBatches]));
  return [...recordings]
    .filter(([, lidars]) => lidars.includes('a') && lidars.includes('b'))
    .map(([name]) => name)
    .sort()
    .map((name) => ({
      name,
      joined: sessions.filter((s) => s.closed && isJoinOf(s.sessionId, name)).map((s) => s.sessionId),
      spins: Math.max(spins.get(`${name}-a`) ?? 0, spins.get(`${name}-b`) ?? 0),
    }));
}

function isJoinOf(sessionId: string, walk: string): boolean {
  return /^-joined(-heights)?(-\d+)?$/.test(sessionId.startsWith(walk) ? sessionId.slice(walk.length) : '');
}

export function plan(request: Request, walks: Walk[], sessions: SessionInfo[], nowMs: number): Plan {
  const active = sessions.filter((s) => !s.closed && nowMs - Date.parse(s.lastSeenAt) < ACTIVE_MS);
  if (active.length > 0) {
    const names = active.map((s) => s.sessionId).join(', ');
    return active.some((s) => /-joined(-heights)?(-\d+)?$/.test(s.sessionId))
      ? { refuse: `A join is already running: ${names}` }
      : { refuse: `Still recording: ${names}. Stop the capture first, then run this again.` };
  }
  const { match } = request;
  // Only the rig's own names sort by age. Older recordings and the test walks have to be asked for.
  const candidates = walks.filter((w) => (match === undefined ? /^walk-\d{4}-/.test(w.name) : w.name.includes(match)));
  const walk = candidates.at(-1);
  if (!walk) {
    return {
      refuse: match === undefined ? `No walk with recordings from both lidars in ${recordingsDir()}.` : `No walk with "${match}" in its name in ${recordingsDir()}. See: join-walk --list`,
    };
  }
  if (match !== undefined && candidates.length > 1) {
    return { refuse: `"${match}" fits more than one walk:\n${candidates.map((w) => `  ${w.name}`).join('\n')}` };
  }
  const base = `${walk.name}-joined${mapSuffix(request.calibration ?? DEFAULT_CALIBRATION)}`;
  // A map made with the other calibration is not in the way of this one.
  const done = walk.joined.filter((name) => name.replace(/-\d+$/, '') === base);
  if (done.length > 0 && !request.again) {
    return { refuse: `${walk.name} is already joined: ${done.join(', ')}\nTo do it once more, add --again` };
  }
  // A join that was stopped half way leaves its name behind, so take the next free one.
  const taken = new Set(sessions.map((s) => s.sessionId));
  let outputId = base;
  for (let n = 2; taken.has(outputId); n += 1) outputId = `${base}-${n}`;
  return { walk, outputId };
}

async function fetchSessions(port: number): Promise<SessionInfo[]> {
  let response: Response;
  try {
    response = await fetch(`http://localhost:${port}/sessions`);
  } catch {
    throw new Error(`The server on port ${port} does not answer. Try: sudo systemctl restart pcv-server@${port}`);
  }
  if (!response.ok) throw new Error(`The server on port ${port} answered ${response.status}.`);
  return (await response.json()) as SessionInfo[];
}

function minutes(seconds: number): string {
  return `${Math.floor(seconds / 60)}:${String(Math.round(seconds % 60)).padStart(2, '0')}`;
}

async function main(): Promise<void> {
  const request = parseRequest(process.argv.slice(2));
  const sessions = [...(await fetchSessions(PORT_A)), ...(await fetchSessions(PORT_B))];
  const walks = findWalks(listRecordings(), sessions);
  if (request.list) {
    for (const w of walks) console.log(`${w.name}  ${w.joined.length > 0 ? `joined: ${w.joined.join(', ')}` : 'not joined'}`);
    if (walks.length === 0) console.log(`No walk with recordings from both lidars in ${recordingsDir()}.`);
    return;
  }
  const next = plan(request, walks, sessions, Date.now());
  if ('refuse' in next) throw new Error(next.refuse);
  const { walk, outputId } = next;

  // A lost ssh connection must not end the join.
  process.on('SIGHUP', () => {});
  process.stdout.on('error', () => {});
  process.stderr.on('error', () => {});

  const total = walk.spins > 0 ? ` of about ${walk.spins}` : '';
  const cut =
    (request.minRange !== undefined ? `, cutting returns nearer than ${request.minRange} m` : '') +
    (request.voxelSize !== undefined ? `, matching with ${request.voxelSize} m voxels` : '') +
    (request.removeBody ? ', removing the person carrying the rig' : '') +
    (request.calibration ? `, with the calibration "${request.calibration.name}"` : '');
  console.log(`Joining ${walk.name}${cut}. Reading both recordings first.`);
  const started = Date.now();
  const progress = setInterval(() => {
    void fetchSessions(PORT_A)
      .then((all) => {
        const done = all.find((s) => s.sessionId === outputId)?.pointBatches ?? 0;
        if (done > 0) console.log(`  ${done}${total} spins, ${minutes((Date.now() - started) / 1000)}`);
      })
      .catch(() => {});
  }, 15_000);
  try {
    const result = await replayMergedDual({
      journalAPath: recordingFile(walk.name, 'a'),
      journalBPath: recordingFile(walk.name, 'b'),
      serverUrl: `ws://localhost:${PORT_A}/ws/ingest`,
      replaySessionId: outputId,
      ...(request.minRange !== undefined ? { minRange: request.minRange } : {}),
      ...(request.voxelSize !== undefined ? { voxelSize: request.voxelSize } : {}),
      ...(request.removeBody ? { removeBody: DEFAULT_BODY_CYLINDER } : {}),
      ...(request.calibration ? { calibration: request.calibration } : {}),
    });
    console.log(
      `Done in ${minutes((Date.now() - started) / 1000)}: ${result.mergedSpins} spins from both lidars, ` +
        `${result.aOnlySpins} from A alone, path ${result.pathLengthM.toFixed(1)} m, ` +
        `end ${result.netDisplacementM.toFixed(2)} m from the start.`,
    );
    if (request.removeBody) {
      const share = (100 * result.bodyPointsRemoved) / Math.max(1, result.pointsA + result.pointsB);
      console.log(
        `Removed ${result.bodyPointsRemoved} points of the person carrying the rig (${share.toFixed(1)} %); ` +
          `${result.bodySpinsUncut} spins at the start left uncut while the accelerometer settled.`,
      );
    }
    console.log(`http://${os.hostname()}.local:${PORT_A}/?session_id=${outputId}`);
  } finally {
    clearInterval(progress);
  }
}

if (process.argv[1] && path.basename(process.argv[1]) === 'join-walk.ts') {
  main().catch((error: Error) => {
    console.error(error.message);
    process.exit(1);
  });
}
