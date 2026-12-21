---
title: Raw-journal wall stamps are arrival times, not capture times
date: 2026-12-15
tags: raw-journal,wall-clock,burst,ws,publisher-sequence,point-cloud-visualizer
source: tools/point-cloud-visualizer/docs/issues/2026_12_15_merged_pre-pipeline_triage.md
---

The raw journal's per-frame wallUs is the server's receive time, and buffering (NIC/driver/socket) flushes in bursts — measured on walk4: three whole 100 ms VLP-16 spins completed within 2 ms of wall time. Stamps run up to 3 s late on the dual-head walks, and by any amount after an outage the forwarder spooled through. So an interval derived as [arrival − duration, arrival] is wrong, and repairing it from arrival gaps (burst-grouping, used until 2026-12-17) still joined about 6% of the two lidars' spins to the wrong partner.

To line up two sensors from journals, use their own clocks. Take the difference of the newest timestamps from each whenever both are delivering, and the median of that over 20 s or more: shared delays cancel, and separate stalls are outvoted (0.1 ms from a gyro-based measurement on walk 1). Do it per packet, not per spin, or the phase between the two rotations ends up in the result. `lidarClockOffset` in `scripts/replay-merged-dual.ts` does this.

With only a few seconds of data, as in a live join, that median is up to 24 ms off. Take the packet with the smallest delay of each stream in 250 ms slices, and the median over the slices of the difference: 0.7 ms at most from 3 s on (walk-2026-12-20-221715, and simulated wandering delays). `LidarClocks` in `src/live-pairing.ts`. It cannot see one stream being later than the other all the time. Replaying a journal faster than it was recorded breaks both, because the arrival times shrink and the lidar clocks do not.

Companion traps from the same session: a WS publisher owns its sequence space — resetting the counter from lagging point_batch_acks rewinds it and the server rejects duplicates ("Expected sequence 159, received 150"); and closing a WS right after a burst of large sends drops everything still in the send buffer (75% loss measured) — drain on the server's acks before close_session.
