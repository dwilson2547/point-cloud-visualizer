import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test, { type TestContext } from 'node:test';

import { Outbox } from '../src/forwarder-outbox.js';

function tempDir(t: TestContext): string {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-outbox-'));
  t.after(() => fs.rmSync(dir, { recursive: true, force: true }));
  return dir;
}
const frame = (i: number, bytes = 1206): Buffer => {
  const data = Buffer.alloc(bytes);
  data.writeUInt32LE(i);
  return data;
};
const numbers = (outbox: Outbox, from = outbox.start): number[] =>
  Array.from({ length: outbox.end - from }, (_, i) => outbox.frame(from + i).readUInt32LE());
const range = (from: number, to: number): number[] => Array.from({ length: to - from }, (_, i) => from + i);

test('every frame keeps its number, in memory and on the disk', (t) => {
  const dir = tempDir(t);
  const outbox = new Outbox(dir, 'walk-a', assert.fail, 100_000);
  for (let i = 0; i < 40_000; i += 1) outbox.add(frame(i)); // 48 MB: several files
  assert.ok(fs.readdirSync(dir).length >= 3);
  assert.deepEqual(numbers(outbox), range(0, 40_000));
});

test('confirmed frames go, and only those', (t) => {
  const dir = tempDir(t);
  const outbox = new Outbox(dir, 'walk-a', assert.fail, 100_000);
  for (let i = 0; i < 30_000; i += 1) outbox.add(frame(i));
  const files = fs.readdirSync(dir).length;
  outbox.confirm(20_000);
  assert.ok(fs.readdirSync(dir).length < files);
  assert.deepEqual(numbers(outbox, 20_000), range(20_000, 30_000));
  outbox.confirm(10_000); // an old answer
  assert.equal(outbox.unconfirmed, 10_000);
  outbox.confirm(30_000);
  assert.equal(outbox.unconfirmed, 0);
  assert.deepEqual(fs.readdirSync(dir), []);
  outbox.add(frame(30_000));
  assert.deepEqual(numbers(outbox), [30_000]);
});

test('a disk that cannot be written costs no frame', (t) => {
  const dir = tempDir(t);
  const blocked = path.join(dir, 'not-a-folder');
  fs.writeFileSync(blocked, '');
  const said: string[] = [];
  const outbox = new Outbox(blocked, 'walk-a', (message) => said.push(message), 10_000);
  for (let i = 0; i < 1_000; i += 1) outbox.add(frame(i));
  assert.equal(said.length, 1); // and not once per frame
  assert.match(said[0], /cannot write to .* in memory/);
  assert.equal(outbox.saveAll(), false);
  assert.deepEqual(numbers(outbox), range(0, 1_000));
  fs.rmSync(blocked);
  assert.equal(outbox.saveAll(), true); // it is back
  assert.deepEqual(numbers(outbox), range(0, 1_000));
});

test('a later process finds what was saved, with its numbers', (t) => {
  const dir = tempDir(t);
  const outbox = new Outbox(dir, 'walk-a', assert.fail, 100_000);
  for (let i = 0; i < 20_000; i += 1) outbox.add(frame(i));
  outbox.confirm(15_000);
  assert.equal(outbox.saveAll(), true);
  fs.writeFileSync(path.join(dir, 'walk-b-0000000000.outbox'), 'of another lidar');
  const later = Outbox.saved(dir, 'walk-a');
  assert.equal(later.end, 20_000);
  assert.ok(later.start <= 15_000);
  assert.deepEqual(numbers(later, 15_000), range(15_000, 20_000));
});
