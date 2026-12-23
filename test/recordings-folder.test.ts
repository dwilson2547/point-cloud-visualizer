import assert from 'node:assert/strict';
import { execFileSync, spawnSync } from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test, { type TestContext } from 'node:test';

import { collect } from '../scripts/recordings.js';
import { linkRecording, listRecordings, recordingOf } from '../src/recordings.js';

const ROOT = path.resolve(import.meta.dirname, '..');

function temp(t: TestContext): string {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-recordings-'));
  t.after(() => fs.rmSync(dir, { recursive: true }));
  return dir;
}

test('a session name says which recording and which lidar', () => {
  assert.deepEqual(recordingOf('walk-2026-12-20-221715-b'), { recording: 'walk-2026-12-20-221715', lidar: 'b' });
  assert.deepEqual(recordingOf('vlp16-batterywalk3-2026-12-13'), { recording: 'vlp16-batterywalk3-2026-12-13', lidar: 'a' });
});

test('a capture has its name in the folder from the start, and what is written later is in it too', (t) => {
  const dir = temp(t);
  const raw = path.join(dir, 'server.raw');
  fs.writeFileSync(raw, 'one');
  const target = linkRecording(raw, 'walk-1-a', path.join(dir, 'recordings'));
  fs.appendFileSync(raw, ' two');
  assert.equal(fs.readFileSync(target, 'utf8'), 'one two');
  assert.equal(linkRecording(raw, 'walk-1-a', path.join(dir, 'recordings')), target); // a reconnect
  assert.deepEqual([...listRecordings(path.join(dir, 'recordings'))], [['walk-1', ['a']]]);
});

test('never replaces another recording', (t) => {
  const dir = temp(t);
  for (const name of ['x.raw', 'y.raw']) fs.writeFileSync(path.join(dir, name), name);
  linkRecording(path.join(dir, 'x.raw'), 'walk-1-a', dir);
  assert.throws(() => linkRecording(path.join(dir, 'y.raw'), 'walk-1-a', dir), /another recording/);
  assert.equal(fs.readFileSync(path.join(dir, 'walk-1', 'a.raw'), 'utf8'), 'x.raw');
});

test('collect takes recordings and leaves replays', (t) => {
  const dir = temp(t);
  const from = path.join(dir, 'log');
  fs.mkdirSync(from);
  for (const id of ['walk-2026-12-20-1-a', 'walk-2026-12-20-1-b', 'walk-2026-12-20-1-a-replay', 'batterywalk3-prior4']) {
    fs.writeFileSync(path.join(from, `${id}.raw`), id);
  }
  fs.writeFileSync(path.join(from, 'walk-2026-12-20-1-a.log'), '');
  const { linked, left } = collect(from, path.join(dir, 'recordings'));
  assert.deepEqual(linked, ['walk-2026-12-20-1-a', 'walk-2026-12-20-1-b']);
  assert.deepEqual(left, ['batterywalk3-prior4', 'walk-2026-12-20-1-a-replay']);
  assert.deepEqual([...listRecordings(path.join(dir, 'recordings'))], [['walk-2026-12-20-1', ['a', 'b']]]);
});

test('pull copies, checks both sides, does not overwrite, and says when they differ', { skip: !hasRsync() }, (t) => {
  const dir = temp(t);
  const [far, near, bin] = ['far', 'near', 'bin'].map((name) => path.join(dir, name));
  fs.mkdirSync(path.join(far, 'pcv-recordings', "walk 1's"), { recursive: true });
  fs.mkdirSync(bin);
  fs.writeFileSync(path.join(far, 'pcv-recordings', "walk 1's", 'a.raw'), 'right');
  // An ssh that stays on this machine, with the other one's home folder.
  fs.writeFileSync(path.join(bin, 'ssh'), `#!/bin/bash\nshift\ncd ${far}\nexec bash -c "$*"\n`, { mode: 0o755 });
  const run = (...args: string[]) =>
    spawnSync(process.execPath, ['--import', 'tsx', 'scripts/recordings.ts', ...args], {
      cwd: ROOT, encoding: 'utf8', env: { ...process.env, PCV_RECORDINGS: near, PATH: `${bin}:${process.env.PATH}` },
    });
  const first = run('pull', 'other');
  assert.equal(first.status, 0, first.stderr);
  assert.match(first.stdout, /checksums the same/);
  const copy = path.join(near, "walk 1's", 'a.raw');
  assert.equal(fs.readFileSync(copy, 'utf8'), 'right');
  fs.writeFileSync(copy, 'cut');
  const second = run('pull', 'other');
  assert.equal(second.status, 1);
  assert.match(second.stderr, /Not the same on both machines: .*a\.raw/);
  assert.equal(fs.readFileSync(copy, 'utf8'), 'cut');
  assert.match(run('pull', 'other', 'nope').stderr, /No recording with "nope"/);
  assert.match(run('pull').stderr, /usage/);
});

function hasRsync(): boolean {
  try {
    execFileSync('rsync', ['--version'], { stdio: 'ignore' });
    return true;
  } catch {
    return false;
  }
}
