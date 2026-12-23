# Where recordings go

One place, the same on every machine:

```
~/pcv-recordings/<recording>/a.raw     lidar A, with the IMU's data in the same file
~/pcv-recordings/<recording>/b.raw     lidar B; missing when there was only one lidar
```

`<recording>` is the session's name without `-a` or `-b`: `walk-2026-12-20-221715`. `join-walk`, `rko-walk`, the replay
scripts and the tests all look here and nowhere else, and say so when a recording is missing. Raw recordings are the only
thing that cannot be made again. Maps can, and stay in the server's own folder (`~/pcv-live/<port>` on the 5070).

**A new capture gets here by itself.** The server gives the file it is writing a second name here (a hard link: no copy, no
extra space), from the first packet on. `RECORDINGS_DIR` in `deploy/pcv-server@.service` switches that on. Deleting one
of the two names leaves the recording under the other.

**Copying between machines.** Do not pick a folder by hand:

```bash
scripts/recordings list
scripts/recordings pull daniel@5070n1.local 2217      # from there to here; leave out the last part for everything
scripts/recordings push sls 2217                      # from here to there
```

Both compare checksums on the two machines afterwards and never overwrite. If they say the copies differ, the likely reason is
that the walk was still being recorded: delete the short copy and run it again.

**Old recordings** in a server's `log` folder: `scripts/recordings collect <folder>` gives them their name here, also as links.
It leaves out replays and anything without a date in its name.

`PCV_RECORDINGS` points the tools at another folder, for a test or an external disk.
The recordings show the inside of homes, and this repository is public: never put them in it.
