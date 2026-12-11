---
title: Raw-capture walks: do not run the alignment sidecar --watch on the same host during capture
date: 2026-12-11
tags: pcv,lidar,kiss-icp,alignment
source: tools/point-cloud-visualizer/docs/decisions/0010-raw-packet-inlet-with-server-side-odometry.md
---

During the 2026-12-11 raw-path walk (vlp16-raw-walk-2026-12-11), the alignment watch mode's incremental installs (ICP + pose-graph + a server re-fusion of the whole session each time) competed with the live KISS-ICP odometry worker for CPU. The worker fell past the 20-spin queue guard and the raw inlet dropped spins for the rest of the walk (82,500 packets -> 867 spins instead of ~1,100), and drift grew to 1.14 m vs 0.60 m on the earlier standalone-client walk with nothing else running. Stationary captures keep up fine (10.7 spins/s). Lesson: run alignment one-shot after the capture ends, or on another host; if live corrections are wanted, throttle the watch's install cadence. Source: walk session + alignment logs, 2026-12-11.
