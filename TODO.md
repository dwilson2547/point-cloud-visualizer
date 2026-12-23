# TODO

Open work only. What is done is in `CHANGELOG.md` and the docs. Checked against the code on 2026-12-22.

## Next: which odometry (`docs/rko-lio.md`, `docs/reference-walks.md`)

RKO-LIO at 0.10 m came out ahead on both walks so far. Neither has fast turns or a plain hallway, so nothing is decided and
no default has changed.

- [ ] Record two or three more walks, one of them rough: fast turns, a plain hallway. Park the rig for at least 2 s at the
      start and at the end, in the same place.
- [ ] Run each through both engines at 0.10 and 0.25 m (`e2e/measure.ts`), and add a short cut of the rough one to
      `npm run e2e`.
- [ ] Then decide the engine and the voxel size. `join-walk` still matches with 0.25 m; 0.10 m gave walls 10-20 % thinner and
      took about 1.5 times as long on the 5070.
- [ ] The IMU's position is known from CAD and roughly confirmed, but using it made one map worse (`docs/rko-lio.md`, "Where the
      IMU sits"). Take the angular acceleration over more gyro readings, and test on a walk with fast turns.
- [ ] RKO-LIO at 0.10 m was the only setting that never slipped with a few spins missing (`docs/rko-lio.md`, "Spins left out"). See
      whether that holds on the next walks.
- [ ] Choose between the calibrations `plain` and `heights` on the next walks. `heights` gave slightly thinner walls on three
      (`docs/dual-vlp16-head.md`).

## Recordings that can lose data (`docs/phone-control.md`, `docs/recording-away-from-home.md`)

- [ ] Stop and shutdown while the server is out of reach drop what is not sent: the forwarder deletes its spool on close. A
      dropout is also held in memory until the connection is reported closed, not on the SSD. Send new frames to the spool
      once the socket backs up, keep the spool on Stop, and deliver it later. Then test a dropout of several minutes.
- [ ] ⚠ From reading the code, not tried: when a connection ends, frames the forwarder had already handed to it are lost,
      because only frames that come in after that go to the SSD. And a replayed segment counts as arrived after 300 ms without
      an ack, also when the link has only stalled. A ping that the server answers after the frames would tell for certain.
- [ ] Packets that were sent twice after a broken replay look like a lidar restart to `join-walk` and the live join. Drop the
      ones the recording already has.

## Live map on the 5070 (`docs/wyse-5070-server-node.md`)

- [ ] One live map from both lidars (`src/live-join.ts`): replayed on the 5070 on 2026-12-23, not installed. It keeps up
      at 0.25 m but turned 5 to 8° less than the full join. Find out why, then a real capture with the viewer open. Results and
      steps in `docs/dual-vlp16-head.md`.
- [ ] It falls behind after about 3 minutes with a viewer open (not without one, since `61f6ee7`): the viewer's map tile refresh
      (`refreshLiveBases`) grows with the map. Replay the same walk for its full 262 s with a viewer on each server.
- [ ] Gaps after a Wi-Fi dropout: the queue holds 100 spins (`MAX_QUEUED_SPINS`), about 10 s.

## Storage

- [ ] A cleaner for finished captures (user's idea, 2026-12-20: keep the finished scene, wipe or archive the rest; not
      decided). Measured on `walk-2026-12-20-221715`, both lidars, 262 s, GB per hour: batch logs (`.log`) 28.4, raw 6.8, map
      chunks 3.4. The logs can go once the final map is made: a replay of the raw rebuilds them, but alignment reads them, so
      not before. Raw, tested on 49 MB of B: `xz -6` leaves 43 %; with azimuth, distance and reflectivity stored separately and
      distances as differences per laser, 28 % (gzip 32 %). Try the raw of a whole session and one replay from the archive
      before anything is deleted.
- [ ] The 5070 has the old recordings twice: `~/pcv-data/data.zip` (29 GB) and unpacked beside it (47 GB). The tests use the
      unpacked ones. Compare them before deleting either.

## Hosts and checks

- [ ] Skull Canyon NUC as a spare worker: set up on 2026-12-22 (`ssh sls`), 2.3 times as fast as the 5070 on the house
      walk. Nothing sends it jobs by itself yet: copy a recording with `scripts/recordings` and run there.
- [ ] Wyse 3040: boot without the SSD. No failed units, nothing written under `/mnt/pcv-buffer`, and the SSD mounts when
      plugged in afterwards.
- [ ] Wyse 3040: pull the SSD while it is mounted, and check that the mount stops and the copy restarts on replug.
- [ ] Phone page: join a second network from it, and open it with the phone offline.
- [ ] `test/pipeline-runs.test.ts` fails where `python3` has no numpy (the laptop, 2026-12-22): `src/pipeline-runs.ts` starts the
      plain `python3`. Give it a setting for the interpreter, as `ODOM_WORKER_PYTHON` is for the odometry.
- [ ] Optional: DHCP reservations for the 5070 at home (`.126` cable, `.127` Wi-Fi), so the `5070n1` / `5070n1-wifi` SSH aliases
      keep working. `5070n1.local` works without them.

## Viewer

- [ ] The **connect** button (under **advanced**) has a second copy of the pipeline panel's code inside its click handler
      (`public/viewer.js`, since 0.9.17), so each click adds the panel's listeners and timers again. Found by reading; effect
      in use not tested.
