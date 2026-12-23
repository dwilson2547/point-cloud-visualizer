// Tests that need a recording or a Python worker, neither of which is in git. `npm test` skips them and
// says what was missing; `npm run e2e` sets PCV_REQUIRE_RECORDINGS, and there a missing file is a failure.

import fs from 'node:fs';
import path from 'node:path';

const ROOT = path.resolve(import.meta.dirname, '..');

export const REFERENCE_DIR = process.env.PCV_REFERENCE_DIR ?? path.join(ROOT, 'data', 'reference');
export const REQUIRED = process.env.PCV_REQUIRE_RECORDINGS === '1';

/** For a test's `skip`: false when every file is there, or else the reason. */
export function skipWithout(...files: string[]): string | false {
  const missing = files.filter((file) => !fs.existsSync(file));
  if (missing.length === 0) return false;
  const reason = `missing: ${missing.map((file) => path.relative(ROOT, file)).join(', ')}`;
  if (REQUIRED) throw new Error(`${reason} (docs/reference-walks.md)`);
  return reason;
}
