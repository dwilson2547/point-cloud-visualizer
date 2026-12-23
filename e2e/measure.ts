// Prints the scores of reference walks without judging them, to choose limits or to try a setting:
//
//   npx tsx e2e/measure.ts [<walk>[,...]] [<engine>[,...]] [<voxel size>[,...]] [<calibration>[,...]]

import process from 'node:process';

import { calibrationNamed } from '../src/head-calibration.js';
import { runWalk, type Engine } from './run-walk.js';

const [walks = 'room,walk1,house', engines = 'kiss,rko', voxels = '0.1,0.25', calibrations = 'plain'] = process.argv.slice(2);
for (const walk of walks.split(',')) {
  for (const voxel of voxels.split(',')) {
    for (const [engine, calibration] of engines.split(',').flatMap((e) => calibrations.split(',').map((c) => [e, c]))) {
      const s = await runWalk(walk, engine as Engine, Number(voxel), calibrationNamed(calibration));
      const cm = (m: number | null): string => (m === null ? '-' : `${(100 * m).toFixed(1)} cm`);
      console.log(
        `${walk} ${engine} ${voxel} m ${calibration}: return error ${cm(s.return_error_m)} ${s.return_error_deg?.toFixed(2) ?? '-'} deg, ` +
          `wander ${cm(s.rest_wander_m)}, real end ${cm(s.true_end_to_start_m)}, fit ${s.match_share.toFixed(2)}, wall ${s.wall_mm.toFixed(1)} mm, ` +
          `cells ${s.cells_per_1000.toFixed(2)}, heading ${s.heading_deg.toFixed(1)}, path ${s.path_m.toFixed(1)} m, ` +
          `jitter ${s.jitter_mm.toFixed(1)}, spins ${s.spins}/${s.stored}, body ${s.bodyPointsRemoved}, ${s.seconds} s`,
      );
    }
  }
}
