# RKO-LIO: a second way to map a recorded walk

`rko-walk` makes a map from the same two recordings as `join-walk`, with
[RKO-LIO](https://github.com/PRBonn/rko_lio) (MIT, version 0.4.3) in place of KISS-ICP. It is there to compare
the two. It is a separate piece: it imports code from the KISS-ICP join, and nothing there knows about it.

RKO-LIO also matches each spin to the map by ICP, but it takes the accelerometer in as well as the gyro: for the
starting guess, for the deskew (with the rig's speed, where ours corrects rotation only), and to keep the map level.

## Use

```bash
ssh daniel@5070n1.local rko-walk          # the newest walk; the map is <walk>-rko on port 8080
```

| | |
|---|---|
| `rko-walk 2217` | the walk with `2217` in its name |
| `rko-walk --keep-body` | leave the person carrying the rig in (removed by default, as `join-walk --remove-body`) |
| `rko-walk --param voxel_size=0.15` | any RKO-LIO setting, more than once if needed |
| `rko-walk --skip 90 --seconds 20 --dry-run` | part of a walk, without storing it |
| `rko-walk --trajectory path.json` | the path as well; times are from the end of the first spin |
| `rko-walk --imu-position x,y,z` | see "Not measured" |

Stop the capture first. The 262 s walk `walk-2026-12-20-221715` took 7 min 3 s and 1.1 GB at most on the 5070 (one
process of the two, the larger; measured 2026-12-22). A new machine needs `clients/rko-lio/setup.sh` once (Python 3.11 or newer).

Compare maps, on the machine that has them:

```bash
cd ~/workspace/tools/point-cloud-visualizer/clients/rko-lio
.venv/bin/python -m pcv_rko_lio.compare <walk>-joined-4 <walk>-rko
```

Only compare maps with the same points in them: `join-walk --remove-body` with `rko-walk`, the same `--min-range`.

## What came out (2026-12-22, verified)

One walk, `walk-2026-12-20-221715`: 262 s through a house, the rig parked at both ends.

**The end of that walk really is 0.22 m from its start.** Matching the last parked spins straight onto the first gives
0.22 m whichever of 7 starting guesses it gets. So the "0.22 m end to start" in
[`dual-vlp16-head.md`](dual-vlp16-head.md) is where the rig was put down, not drift; the join's own error was about
0.02 m. Score a walk by the *return error* of `compare.py`, not by the distance from the start. It is good to about
0.01 m and 1°.

The scorer was corrected later on 2026-12-22: it took the parked poses from the odometry itself, which wander by up to
0.13 m even at rest. The table directly below has the corrected numbers. The table of repeated runs was scored the old way;
its slips of 0.2 m and more are far above the difference (0.01 m on this walk).

Both engines at both voxel sizes, each a stored map made on the 5070 with the operator removed:

| | KISS-ICP 0.25 m | RKO-LIO 0.25 m | KISS-ICP 0.10 m | RKO-LIO 0.10 m |
|---|---|---|---|---|
| map (`walk-2026-12-20-221715` + ...) | `-joined-4` | `-rko-2` | `-joined-5` | `-rko` |
| return error | 0.021 m, 1.2° | 0.025 m, 0.8° | 0.030 m, 1.8° | 0.017 m, 1.8° |
| wall thickness (one standard deviation) | 15.1 mm | 14.3 mm | 12.2 mm | 11.0 mm |
| 5 cm cells per 1,000 points | 5.8 | 5.4 | 4.7 | 4.5 |
| jitter | 7.0 mm | 8.1 mm | 3.1 mm | 4.1 mm |

Same recording, operator cylinder, range limits and voxel size. What cannot be made the same: RKO-LIO deskews with its own motion
estimate, pairs points up to a fixed 0.5 m where KISS-ICP adapts that distance, and leaves out the 5 spins before the IMU starts.

A second walk, `walk1` of [`reference-walks.md`](reference-walks.md) (165 s, 7 m, parked at both ends), same settings:

| | KISS-ICP 0.25 m | RKO-LIO 0.25 m | KISS-ICP 0.10 m | RKO-LIO 0.10 m |
|---|---|---|---|---|
| return error | 0.073 m, 2.5° | 0.022 m, 0.8° | 0.045 m, 2.9° | 0.001 m, 0.3° |
| wander at rest | 0.13 m | 0.09 m | 0.03 m | 0.02 m |
| wall thickness | 12.8 mm | 12.6 mm | 11.3 mm | 11.6 mm |

RKO-LIO came back closer at both sizes. Two walks are still few: a 1° error put into the mount on purpose moved these return
errors by 0.01-0.02 m, once for the better, so differences of that size mean nothing.

**One good run says little.** Either engine now and then slips 6-10° in heading on this walk and comes back 0.2-0.4 m
off. So each setting was run from up to five starts (all while parked), and with only every 2nd or 3rd spin of the moving
part, which is like moving two or three times as fast between spins:

| | all spins: runs without a slip | every 2nd or 3rd spin | wall thickness |
|---|---|---|---|
| KISS-ICP, 0.25 m (`join-walk`'s default) | 4 of 5 | 4 of 4 | 14-15 mm |
| KISS-ICP, 0.15 m | 0 of 4 | 2 of 4 | 12-13 mm |
| **KISS-ICP, 0.10 m** | 5 of 5 (0.03 m off) | 4 of 4 | 12 mm |
| RKO-LIO, 0.25 m | 5 of 5 | 4 of 4 | 14-15 mm |
| RKO-LIO, 0.20 m | 1 of 5 | not run | 13 mm |
| RKO-LIO, 0.15 m | 5 of 5 | 2 of 4 | 12 mm |
| **RKO-LIO, 0.10 m** (the default here) | 5 of 5 (0.01 m off) | 4 of 4 | 11 mm |
| RKO-LIO's own defaults (1 m, thinned twice) | 0 of 1, lost completely | | |

- Most of the gain is the finer voxels, not the engine. KISS-ICP with 0.10 m does nearly as well.
  `join-walk` still uses 0.25 m; `--voxel-size 0.1` changes it.
- At 0.10 m RKO-LIO took about half of KISS-ICP's time in the same test on the laptop.
- This is one calm walk. RKO-LIO should gain most in fast turns and plain hallways, and there is no recording of that yet.
- With 0.20 m voxels, RKO-LIO drifts between 155 and 175 s, on the straight 8 m through the house, and the heading
  goes on the way back into the first room, at about 240 s.

## A weak spot of both engines

Both match points to points. On bare walls a ring of the lidar lies on the map's ring wherever the lidar is, and that
holds the match back. In a simulated empty room with 24 fixed rings and perfect data RKO-LIO was up to 0.26 m and 7° off;
with the beams in random directions, 0.01 m and 0.3° (`clients/rko-lio/tests/test_worker.py`). KISS-ICP was not
simulated ⚠ unverified. It may be behind the slips above ⚠ unverified. Tilting the rig a little while walking moves the rings.

## How it is put together

- `scripts/rko-walk.ts` pairs the spins as `join-walk` does and puts both clouds into the IMU's axes, **not deskewed** and
  with the time of every point: RKO-LIO deskews itself, and doing it first would correct twice.
- `clients/rko-lio/pcv_rko_lio/worker.py` speaks the KISS-ICP worker's protocol, so `src/odom-worker.ts` drives it
  unchanged. Poses are for the end of a spin. RKO-LIO logs to stdout, which is the protocol; the worker moves that to stderr.
- `imu.py` puts the gyro (200 Hz) and accelerometer (250 Hz) at the same times. When the rig is parked at the start it
  takes the tilt and biases from one second there. The accelerometer reads 9.70 m/s² at rest; uncorrected, RKO-LIO
  takes the 0.11 for motion. **Leave the rig parked for the first two seconds.** Otherwise it only takes the tilt.

## Spins left out

The house walk with 5 of its 2,618 spins left out, six different sets (2026-12-23). Return error, cm:

| | | sets that went wrong |
|---|---|---|
| KISS-ICP, 0.25 m | 2.0, 1.2, 1.5, 1.0, **27.3**, **35.5** | 2 of 6 |
| KISS-ICP, 0.10 m | 2.7, 2.6, 2.9, 2.7, **19.3**, **19.3** | 2 of 6 |
| RKO-LIO, 0.25 m | 2.4, 1.9, 1.1, 1.7, **29.2**, **35.0** | 2 of 6 |
| RKO-LIO, 0.10 m | 1.6, 1.3, 1.6, 1.3, 1.4, 1.4 | 0 of 6 |

One run says little about a setting: a change that looks better or worse by 20 cm may only have tipped the walk over the same
edge. RKO-LIO at 0.10 m is the only one that held, on this one walk.

## Where the IMU sits

From the user's CAD (2026-12-23), measured from sensor A, x forward, y left, z up in A's own tilted axes:
**(0, +56.8, −57.3) mm, roll −45°**. In the IMU's axes, which `--imu-position` takes, that is `0,0.0807,-0.0004`:
81 mm to the left of A and level with it.
Measured from A's optical centre (user, 2026-12-23).

Checked against the accelerometer and the walked path (the house walk and `test-walk1` together, three window
lengths): x 16 to 23, y 79 to 86, z −5 to −36 mm, each ± 9 to 15. That agrees sideways and is loose in height.

**The default is still zero**, because the right position did not make better maps. Return error, cm:

| | zero | CAD position | CAD, turning rate over ±4 readings | over ±8 |
|---|---|---|---|---|
| house, 0.10 m | 1.4 | 1.2 | 1.5 | 1.6 |
| house, 0.25 m | 2.5 | 1.1 | 1.3 | 34.7 |
| `test-walk1`, 0.10 m | 0.1 | **15.7** | 0.5 | 0.2 |
| `test-walk1`, 0.25 m | 2.2 | 2.6 | 2.7 | 2.3 |

RKO-LIO takes the angular acceleration from two gyro readings 5 ms apart and multiplies it by the distance. With
the lidars' motors shaking the rig that adds 0.2 to 0.3 m/s² while parked. Taking it over more readings (tried in a scratch copy,
not in the code) repaired `test-walk1`, so that noise is the likely cause. The 34.7 is unexplained. Try again on
a walk with fast turns, where the position should matter more.
