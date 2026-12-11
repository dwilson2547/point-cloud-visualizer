// Measure the serve-time observation filter over fused sessions (docs/observation-filter.md).
// Usage: npx tsx scripts/measure-filter.ts <dataDir> <session> [session...]
//
// Reads the .acc sidecars directly (version-aware: v3 records are 80 B with the ring
// count, v2 are 72 B without) plus the chunks table, and reports — per session — the
// two populations the filter must separate:
//   solid voxels  (n >= 10): repeatedly hit — the ratio must KEEP these
//   one-off voxels (n == 1): fliers and single grazes — the ratio should REMOVE these
// for the chunk-level baseline (opportunities - o0 + 1), and for the ring-aware
// counter (ro x stride) when v3 ring counts are present.
import fs from 'node:fs';
import path from 'node:path';
import { DatabaseSync } from 'node:sqlite';

const ACCUMULATOR_MAGIC = 0x41564350;
const ACCUMULATOR_HEADER_BYTES = 16;
const RING_SWEEP_STRIDE = Number(process.env.RING_SWEEP_STRIDE ?? '2');

const [, , dataDir, ...sessions] = process.argv;
if (!dataDir || sessions.length === 0) {
  console.error('usage: npx tsx scripts/measure-filter.ts <dataDir> <session> [session...]');
  process.exit(1);
}

const RATIOS = [0.1, 0.25, 0.5];
const database = new DatabaseSync(path.join(dataDir, 'metadata.sqlite'));

for (const sessionId of sessions) {
  const rows = database
    .prepare('SELECT chunk_key, opportunities FROM chunks WHERE session_id = ?')
    .all(sessionId) as Array<{ chunk_key: string; opportunities: number }>;
  let solid = 0;
  let oneOff = 0;
  let ringCounted = 0;
  const solidLost = { chunk: new Map<number, number>(), ring: new Map<number, number>() };
  const oneOffKept = { chunk: new Map<number, number>(), ring: new Map<number, number>() };
  const bump = (target: Map<number, number>, key: number): void => {
    target.set(key, (target.get(key) ?? 0) + 1);
  };

  for (const row of rows) {
    const file = path.join(dataDir, 'chunks', sessionId, `${row.chunk_key}.acc`);
    let data: Buffer;
    try {
      data = fs.readFileSync(file);
    } catch {
      continue;
    }
    if (data.byteLength < ACCUMULATOR_HEADER_BYTES || data.readUInt32LE(0) !== ACCUMULATOR_MAGIC) {
      continue;
    }
    const version = data.readUInt32LE(4);
    const stride = version >= 3 ? 80 : 72;
    const opportunities = Number(row.opportunities);
    for (let o = ACCUMULATOR_HEADER_BYTES; o + stride <= data.byteLength; o += stride) {
      const n = data.readDoubleLE(o + 56);
      const o0 = data.readDoubleLE(o + 64);
      const ro = version >= 3 ? data.readDoubleLE(o + 72) : 0;
      if (ro > 0) ringCounted += 1;
      const chunkSeen = Math.max(1, opportunities - o0 + 1);
      const ringSeen = ro > 0 ? Math.max(1, ro * RING_SWEEP_STRIDE) : chunkSeen;
      if (n >= 10) {
        solid += 1;
        for (const ratio of RATIOS) {
          if (n / chunkSeen < ratio) bump(solidLost.chunk, ratio);
          if (n / ringSeen < ratio) bump(solidLost.ring, ratio);
        }
      } else if (n === 1) {
        oneOff += 1;
        for (const ratio of RATIOS) {
          if (n / chunkSeen >= ratio) bump(oneOffKept.chunk, ratio);
          if (n / ringSeen >= ratio) bump(oneOffKept.ring, ratio);
        }
      }
    }
  }

  console.log(`\n${sessionId}: solid (n>=10) ${solid}, one-off (n=1) ${oneOff}, ring-counted ${ringCounted}`);
  for (const ratio of RATIOS) {
    const pct = (part: number, whole: number): string => (whole ? ((100 * part) / whole).toFixed(1) : '—');
    console.log(
      `  min ratio ${ratio}:  solid lost  chunk ${pct(solidLost.chunk.get(ratio) ?? 0, solid)}%` +
        ` ring ${pct(solidLost.ring.get(ratio) ?? 0, solid)}%` +
        `   |  one-off kept  chunk ${pct(oneOffKept.chunk.get(ratio) ?? 0, oneOff)}%` +
        ` ring ${pct(oneOffKept.ring.get(ratio) ?? 0, oneOff)}%`,
    );
  }
}
database.close();
