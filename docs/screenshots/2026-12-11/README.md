# 2026-12-11 — first end-to-end live capture (VLP-16, tripod-mounted)

Taken from the live viewer while the sensor streamed session `vlp16-bench-2026-12-11-p3`
(the same-day sessions `…-11` and `…-p2` hold the earlier parts of the capture, 93M points
combined). VLP-16 on a tripod, 600 rpm, nominal calibration; ingest through the
Windows-side UDP relay into WSL2.

- `accumulated.png` — the fused voxel world + live overlay
- `live-frame.png` — live-frame mode, the newest ~120 ms of batches (a house cat was
  walking through the room during this capture — the frame mode exists precisely to
  make that kind of thing visible against the accumulation)
- `split.png` — both at once, shared camera
- `session-sidebar.png` — the session sidebar (added the same day): live sessions pinned
  to the top with a badge, click-to-switch. Shown during a synthetic live session
  (`synthetic-live-test`) alongside the day's three lidar sessions.

Compare future captures against this directory to see the viewer and the fusion change
over time.
