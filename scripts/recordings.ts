// Recordings between machines, and old ones into place (docs/recordings.md).
//
//   recordings list
//   recordings pull <host> [part of the name]   copy from another machine's folder to this one
//   recordings push <host> [part of the name]   the other way
//   recordings collect <folder>                 name the raw files of a server's log folder here (no copy)
//
// pull and push compare checksums on both sides afterwards, and never overwrite.

import { execFileSync, spawnSync } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import process from 'node:process';

import { linkRecording, listRecordings, recordingsDir } from '../src/recordings.js';

const USAGE = 'usage: recordings list | pull <host> [part of the name] | push <host> [part of the name] | collect <folder>';
// Session names carry the date they were recorded; replays and experiments made from them do not.
const DATED = /\d{4}-\d{2}-\d{2}/;

export function collect(from: string, dir: string): { linked: string[]; left: string[] } {
  const [linked, left]: [string[], string[]] = [[], []];
  for (const file of fs.readdirSync(from).filter((f) => f.endsWith('.raw')).sort()) {
    const id = file.slice(0, -'.raw'.length);
    if (!DATED.test(id) || /-(replay|joined.*)$/.test(id)) left.push(id);
    else {
      linkRecording(path.join(from, file), id, dir);
      linked.push(id);
    }
  }
  return { linked, left };
}

const quote = (text: string): string => `'${text.replaceAll("'", "'\\''")}'`;

function here(command: string): string {
  return execFileSync('bash', ['-c', command], { encoding: 'utf8', maxBuffer: 1e8 });
}

function transfer(direction: 'pull' | 'push', host: string, match: string): void {
  if (host.startsWith('-')) throw new Error(USAGE);
  const there = (command: string): string => execFileSync('ssh', [host, command], { encoding: 'utf8', maxBuffer: 1e8 });
  const local = recordingsDir();
  const remote = 'pcv-recordings'; // in the home folder, on every machine
  const [source, target] = direction === 'pull' ? [there, here] : [here, there];
  const [sourceDir, targetDir] = direction === 'pull' ? [remote, local] : [local, remote];
  const names = source(`cd ${quote(sourceDir)} && ls -d */ 2>/dev/null || true`)
    .split('\n').map((n) => n.replace(/\/$/, '')).filter((n) => n !== '' && n.includes(match));
  if (names.length === 0) throw new Error(`No recording${match ? ` with "${match}" in its name` : ''} in ${sourceDir} on ${direction === 'pull' ? host : 'this machine'}.`);
  target(`mkdir -p ${quote(targetDir)}`);
  const paths = names.map((n) => (direction === 'pull' ? `${host}:${remote}/${n}` : path.join(local, n)));
  const to = direction === 'pull' ? `${local}/` : `${host}:${remote}/`;
  console.log(`${direction === 'pull' ? 'Copying from' : 'Copying to'} ${host}: ${names.join(', ')}`);
  const copied = spawnSync('rsync', ['-a', '--ignore-existing', '--info=progress2', ...paths, to], { stdio: 'inherit' });
  if (copied.status !== 0) throw new Error('rsync failed; run it again to go on');
  const sums = `find ${names.map(quote).join(' ')} -name '*.raw' -type f -print0 | sort -z | xargs -0 sha256sum`;
  const [a, b] = [source(`cd ${quote(sourceDir)} && ${sums}`), target(`cd ${quote(targetDir)} && ${sums}`)];
  const have = new Set(b.split('\n'));
  const wrong = a.split('\n').filter((line) => !have.has(line)).map((line) => line.slice(66));
  if (wrong.length > 0) {
    throw new Error(`Not the same on both machines: ${wrong.join(', ')}\nWas it still recording when it was copied? Delete the wrong copy and run this again.`);
  }
  console.log(`${names.length} recording${names.length === 1 ? '' : 's'}, checksums the same on both machines.`);
}

function main(): void {
  const [command, first, second, extra] = process.argv.slice(2);
  if (command === 'list' && first === undefined) {
    for (const [name, lidars] of listRecordings()) console.log(`${name}  ${lidars.join(' ')}`);
  } else if ((command === 'pull' || command === 'push') && first !== undefined && extra === undefined) {
    transfer(command, first, second ?? '');
  } else if (command === 'collect' && first !== undefined && second === undefined) {
    const { linked, left } = collect(path.resolve(process.env.INIT_CWD ?? '.', first), recordingsDir());
    console.log(`In ${recordingsDir()} now: ${linked.join(', ') || 'nothing'}`);
    if (left.length > 0) console.log(`Left out, as replays or without a date in the name: ${left.join(', ')}`);
  } else throw new Error(USAGE);
}

if (process.argv[1] && path.basename(process.argv[1]) === 'recordings.ts') {
  try {
    main();
  } catch (error) {
    console.error((error as Error).message);
    process.exit(1);
  }
}
