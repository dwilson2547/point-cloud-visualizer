---
title: RKO-LIO voxel_size 0.25m drifts while 0.10m with 2 threads holds 1.04x real time on 5070n1
date: 2026-12-24
tags: rko-lio,slam,voxel-size,benchmark,5070
---

On 5070n1 (Wyse 5070, Intel Celeron J4105, 4 cores), running pcv-mapper at PCV_VOXEL_SIZE=0.25 (1 thread) produced ~0.20-0.23 m return error on the 155 s walk-p1-gate recording (1,548 spins), exceeding the 0.05 m accuracy target and showing sensitivity to 5 ms IMU clock shifts. Switching deploy/v2/pcv-mapper.service to PCV_VOXEL_SIZE=0.10 and PCV_RKO_THREADS=2 brought end-to-start distance to 0.088 m (true parked offset 0.078 m, ~0.01 m return error) in 161.09 s wall time (1.04x real time, ~6 s tail absorbed by JetStream). Rule: keep PCV_VOXEL_SIZE=0.10 and PCV_RKO_THREADS=2 on 5070n1; do not coarsen voxel_size to 0.25 m to chase throughput.
