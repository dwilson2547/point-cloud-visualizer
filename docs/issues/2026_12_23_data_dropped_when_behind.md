# The pipeline left data out when something was slow or a link broke

**Date:** 2026-12-23
**Component:** `src/raw-capture.ts`, `src/server.ts`, `src/chunk-store.ts`, `src/vlp16-forwarder.ts`, `src/live-join.ts`
**Severity:** High. Live maps were wrong, and recordings could lose or shuffle packets.
**Status:** Fixed. The server is installed on the 5070. ⬜ The forwarder is not on the Wyse 3040 yet.

The rule since then: **a frame that was received is never left out. What is slow makes the map late.**

## Observed symptom

`walk-2026-12-23-112457`, 155 s through the house, faster than before. The live maps were unusable, and `rko-walk`
stopped with `Batch touches more than the configured 128 chunk limit`.

## Root causes

| where | what it did | on this walk |
|---|---|---|
| server, odometry queue | deleted every spin beyond 100 waiting ones | A 484, B 360 spins |
| server, chunk limit | refused a spin that reached more than 128 chunks, and closed the connection | once on B; also stopped `rko-walk` |
| server, new connection | deleted the waiting spins and started a new odometry at the origin, on top of the map so far | B jumped 4.5 m to the origin at 63.7 s |
| forwarder, resending | sent live frames in between the older ones | 4 s of B's recording in the wrong order, 2,330 packets moved back |
| forwarder, broken link | lost what it had handed to the connection | 17 packets of B (22 ms) |

Found in the code, not seen on this walk: the forwarder threw away frames when its spool (16 GB) or its memory queue
(256 MB) was full, when a flush after a replay failed, and all undelivered ones on Stop. The live join left pairs out to
catch up. The queue had been raised from 20 to 100 spins on 2026-12-14, which only moved the limit; the forwarder's part
was in `TODO.md` since 2026-12-22.

## Fix

- **Server:** beyond the queue, frames stay in the recording and are read back from it when there is room.
- **Server:** a capture belongs to its session, not its connection. A new connection continues the same odometry.
- **Server:** a failure of the odometry or the map ends the map (`THE LIVE MAP ENDS HERE` in the log), never the recording.
- **Server:** the chunk limit is 65,536, more than a spin of both lidars has points.
- **Forwarder:** every frame has a number and is kept until the server confirms that it is recorded (`src/forwarder-outbox.ts`,
  `docs/protocol-v1.md`). On Stop it delivers first; what it cannot deliver stays on the SSD.
- **Forwarder:** 8 MB for UDP packets instead of 0.2 MB. While testing, a disk write of about 0.1 s was enough to lose some.
  Packets the system still loses are reported (`LOST n packets`).
- **Live join:** no pair and no cloud is left out.
- **Reading a recording** puts shuffled packets in order and drops repeats (`src/sensor-order.ts`). The file is not changed.

## Validation

- `test/no-frame-lost.test.ts`: slow odometry, a connection replaced and cut, an odometry that dies, a link cut nine times while
  packets come in, and Stop without a server followed by `--deliver`. Every packet once and in order, every spin in the map.
- Both lidars of this walk replayed into the 5070 at real speed: A 1,552 of 1,552 spins, B 1,553 of 1,553. In the morning they
  had 1,068 and 1,163. The maps were done 1 to 1.5 minutes after the walk.

The walk joined afterwards, scored on the NUC (54 m, one full turn, operator removed, `plain`):

| | return error | walls | spins in the map |
|---|---|---|---|
| RKO-LIO 0.25 m | 1.1 cm, 0.8° | 16.0 mm | 1,548 |
| RKO-LIO 0.10 m | 1.4 cm, 1.1° | 15.8 mm | 1,548 |
| KISS-ICP 0.10 m | 3.0 cm, 1.2° | 15.2 mm | 1,552 |
| KISS-ICP 0.25 m | 10.5 cm, 3.9° | 16.3 mm | 1,552 |

RKO-LIO cannot place the first 4 spins, 0.4 s with the rig parked, because the IMU's data starts after them.

The first version of the reordering damaged `walk1`: it read IMU clocks in blocks that do not start with a record
(`2026_12_15_imu_framer_sync_once_text_corruption.md`) and moved 1,009 of them. `npm run e2e` caught it. IMU blocks are now left
alone unless every one of a recording starts with a record.

## Limits

- A server that is restarted during a walk starts its live map again at the origin. The recording is whole; use `join-walk`.
- With no server and a full SSD the forwarder keeps frames in memory, until that is full too.
- `src/vlp16-client.ts`, `src/vlp32-client.ts` and the standalone KISS-ICP publisher still drop packets when behind. The rig does
  not use them.
