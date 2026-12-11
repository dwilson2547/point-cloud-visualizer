# Changelog

## [0.2.0] — 2026-12-11

First walking capture through the full pipeline: a 780-spin handheld VLP-16 walk (KISS-ICP
odometry, full spins, zero UDP drops at rest) streamed as 821 batches, then aligned by the
sidecar — 112 ICP-verified loop closures (best fitness 0.99, RMSE 7.5 cm), 0.60 m maximum
drift correction, re-fused live into 91 chunks. This closes 0.1.0's biggest known gap.

### Fixed

- Alignment sidecar venvs built from an Anaconda interpreter cannot import Open3D
  (RPATH drags in an old bundled libstdc++); rebuild with
  `PYTHON=/usr/bin/python3 bash alignment/setup.sh`
  ([`docs/issues/2026_12_11_alignment_venv_anaconda_libstdcxx_breaks_open3d.md`](docs/issues/2026_12_11_alignment_venv_anaconda_libstdcxx_breaks_open3d.md)).

## [0.1.0] — 2026-12-11

First full end-to-end working sample: a live VLP-16 (tripod-mounted, 600 rpm) streaming
over WebSocket into the server, durably logged, voxel-fused, and served to the browser
viewer — accumulated, live-frame, and split. Real-sensor capture at last, after a
synthetic-only and bench-mounted history; the first sessions hold 93M+ points.
Screenshots: [`docs/screenshots/2026-12-11/`](docs/screenshots/2026-12-11/).

### Added

- Ingest protocol v1: point batches + pose over WebSocket, with an append-only
  per-session batch log as the durability anchor (one fsync per accepted batch).
- Voxel fusion into bounded world chunks; view-driven LOD base layer refreshed by
  append-only deltas; live overlay culled per point per viewer, with opt-out and cap.
- Quantised wire formats (`xyzi_q4_v2`, `q8_chunk_v2`) and permessage-deflate.
- Observation counters and a serve-time artefact filter (viewer: min hits, min ratio).
- Alignment sidecar: keyframe pose graph, ICP-verified loop closures, incremental
  re-fusion, live watch mode.
- Publishers: VLP-16 and VLP-32 UDP clients, KISS-ICP odometry client, synthetic
  publisher; Apache Iggy consumer as a second ingest inlet.
- Viewer: spacing-sized round splats, eye-dome lighting, and the live-frame mode —
  the newest batches in a window, swap-able with the accumulated world or split
  side by side (`overlay_unculled` on `viewer_view`).
- Windows-side UDP relay for WSL2 capture hosts on Windows 10, where mirrored
  networking is unavailable ([`scripts/windows-udp-relay.ps1`](scripts/windows-udp-relay.ps1)).

### Fixed

- `npm start` target aligned with the compiled output layout
  ([`docs/issues/2026_07_26_compiled_server_start_path.md`](docs/issues/2026_07_26_compiled_server_start_path.md)).
- Windows firewall Public-profile silent UDP drop, Linux `rp_filter` broadcast drop,
  and WSL2 NAT isolation of the sensor subnet, all recorded with measured fixes under
  [`docs/issues/`](docs/issues/).

### Known gaps

- `range_h264_v1` ingest is proposed only — spec'd, not implemented.
- The VLP-16 client cannot resume a persisted session (the protocol's `resume_session`
  is server-side only), so a mid-capture server restart means a new session id.
