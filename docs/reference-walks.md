# End-to-end tests on recorded walks

`npm test` checks the parts. These take real recordings the whole way: both lidars and the IMU, operator removal,
odometry, a real server, and the map it stored. They fail when that map gets worse.

```bash
npm run e2e        # before pushing a change to the pipeline: 8.5 min on the laptop
npm run e2e:full   # every walk, engine and voxel size: before changing a default
```

Nothing is skipped here: a missing recording or Python worker is a failure. `npm test` still skips those tests, and
names the file it missed.

## The recordings

They are ordinary recordings in `~/pcv-recordings` ([`recordings.md`](recordings.md)), not in git, with their checksums in
`e2e/recordings.sha256`. On a machine without them:

```bash
for r in test- dual-room-walk-2026-12-14 dual-room-walk4 vlp16-batterywalk3 walk-2026-12-20-221715; do
  scripts/recordings pull daniel@5070n1.local $r
done
clients/rko-lio/setup.sh     # also scores the maps; clients/kiss-icp/setup.sh for the other engine
```

| | from | what it is for |
|---|---|---|
| `room` (`test-room`) | `walk-2026-12-20-221715`, first 75 s | parked, then turning through a room; does not come back |
| `walk1` (`test-walk1`) | `dual-room-walk-2026-12-14`, 137-302 s of A | parked, a walk, and parked again 2 cm from the start |
| `house` | `walk-2026-12-20-221715`, all 262 s | two full turns through the house; ends 0.23 m from the start. Only in `e2e:full` |

**`walk1` has poor IMU data** (checked 2026-12-23). Its blocks were cut in the middle of records, which the reader repairs, but by
their numbers 27,000 of about 85,000 records are not in it. ⚠ Not known whether they were lost or the firmware of that day skipped
numbers. Use it to see whether a change breaks something, not to choose between engines. The recordings from 2026-12-20 on
miss 0 to 4 records each.

To add one, begin and end parked for at least 2 s in the same place, and cut both lidars by A's clock:

```bash
cd ~/pcv-recordings && mkdir test-<name> && cd -
R=~/pcv-recordings
npx tsx scripts/cut-recording.ts $R/<walk>/a.raw $R/test-<name>/a.raw 0 90
npx tsx scripts/cut-recording.ts $R/<walk>/b.raw $R/test-<name>/b.raw 0 90 $R/<walk>/a.raw
npx tsx e2e/measure.ts test-<name>       # both engines at 0.10 and 0.25 m, without judging
```

Then add its rows to `e2e/limits.ts`, its checksums, and `scripts/recordings push` it to the other machines.

## The limits

Rows with `calibration: 'heights'` are the same walks with Velodyne's laser heights; `npm run e2e` runs them on `walk1`, `e2e:full` on all.

`e2e/limits.ts` has what each walk scored on 2026-12-22 and how far a change may take it. Runs with the same code gave the
same score (KISS-ICP on `walk1` differed once, by under 1 % in wall thickness and 0.2° in heading), so the limits are
close: spins and operator points exact, walls and cells within 3 %, heading 1.5°, return error 1.5 cm and 0.75°.

A failure means the map changed, not always that it got worse. If the change is meant and `e2e:full` shows it is better,
update the numbers in the same commit and say why. Do not widen a limit to get a pass.

Checked with planted bugs (2026-12-22): the mount between the lidars 1° off, and the gyro 50 ms late. Each fails all four
walk tests. The return error alone missed both; the operator points and the walls caught them.

## What it does not cover

- Live capture: nothing here talks to a lidar, the 3040 or the live view.
- Whether a map is *right*. Return error looks at the end of a walk only.
- Fast movement and plain hallways. There is no such recording yet.
