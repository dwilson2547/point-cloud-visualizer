---
title: Raw-journal wall stamps are arrival times, not capture times
date: 2026-12-15
tags: raw-journal,wall-clock,burst,ws,publisher-sequence,point-cloud-visualizer
source: tools/point-cloud-visualizer/docs/issues/2026_12_15_merged_pre-pipeline_triage.md
---

The raw journal's per-frame wallUs is the server's receive time, and buffering (NIC/driver/socket) flushes in bursts — measured on walk4: three whole 100 ms VLP-16 spins completed within 2 ms of wall time. Any interval derived as [arrival − duration, arrival] is then shifted late by whole spin periods for every spin but the last in a burst. Fix by burst-grouping completions (wall gaps < 20 ms) and pushing earlier spins back by their sensor-clock separation from the burst's anchor: the crystals run at the same rate, so sensor-clock deltas are exact. General rule: pairing/alignment logic built on journal wall stamps must either tolerate burst skew or reconstruct intervals from the sensor clock.

Companion traps from the same session: a WS publisher owns its sequence space — resetting the counter from lagging point_batch_acks rewinds it and the server rejects duplicates ("Expected sequence 159, received 150"); and closing a WS right after a burst of large sends drops everything still in the send buffer (75% loss measured) — drain on the server's acks before close_session.
