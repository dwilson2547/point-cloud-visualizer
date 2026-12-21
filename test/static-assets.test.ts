import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { test } from 'node:test';

import { reservePort, startServer, stopServer } from './helpers.js';

const projectDir = path.resolve(import.meta.dirname, '..');

// The compiled server sits one directory deeper than src/, and once answered 404 for the
// viewer and the phone page while /healthz was fine.
for (const [name, entry] of [
  ['from source', ['--import', 'tsx', 'src/server.ts']],
  ['compiled', ['dist/src/server.js']],
] as const) {
  test(`the server ${name} serves the viewer and the phone page`, async (t) => {
    if (name === 'compiled') {
      execFileSync(process.execPath, ['node_modules/typescript/bin/tsc', '-p', 'tsconfig.json'], { cwd: projectDir });
    }
    const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcv-static-'));
    const port = await reservePort();
    const child = await startServer(port, dataDir, {}, [...entry]);
    t.after(async () => {
      await stopServer(child);
      fs.rmSync(dataDir, { recursive: true, force: true });
    });
    for (const page of ['/', '/viewer.js', '/phone/index.html']) {
      assert.equal((await fetch(`http://127.0.0.1:${port}${page}`)).status, 200, page);
    }
    assert.equal((await fetch(`http://127.0.0.1:${port}/..%2fpackage.json`)).status, 404);
  });
}
