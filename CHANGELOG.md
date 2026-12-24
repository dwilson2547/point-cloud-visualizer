# Changelog

## [Unreleased]

### Derivation DAG: Multi-map refine, GPU timeline, normal-guided planes & DBSCAN object clustering (2026-12-24)

- **GPU timeline scrubbing (`q8_chunk_v3`)**: added per-voxel `first_spin`/`last_spin` + `trajectory.bin` (`PCVT`) so scrubbing replays frame-by-frame on the GPU without re-streaming geometry.
- **Slice A — Multi-map sessions & offline `0.10 m` refine**: sessions now hold multiple `maps/<map_run_id>/` directories alongside immutable `rig.pbseq` and per-map `placed.pbseq`. Live capture runs at `0.25 m` with headroom; `POST /sessions/:id/maps` runs `pcv-mapper --offline-pbseq` at `0.10 m` and the viewer switches maps in-place over WebSocket.
- **Slice B — `.pcvl` label layers & GPU attribute streaming**: added `VoxelLabels` (`.pcvl` + `.json`), `chunk_labels` WebSocket frames (`2 B/pt` aligned 1:1 with `q8_chunk_v3`), GPU `aLabel` shader coloring/visibility, and `#label-bar` class chips.
- **Normal-guided voxel region growing (`planes`)**: replaced initial global RANSAC (which produced 12 horizontal slices and 0 walls) with parallel 3×3 local PCA normals + curvature-ordered BFS + local 1 m² XY Z-envelope classification (`Floor`, `Wall`, `Ceiling`, `Plane`). Verified on `walk-2026-12-20-221715`: 2.08 s, 135 planes, 149.8K wall / 54.7K floor / 81.3K ceiling / 10.2K mid-height plane voxels.
- **DBSCAN object clustering (`clusters`)**: chains from `planes` (inheriting ancestor masks), excludes `Floor`/`Wall`/`Ceiling` + `plane_margin_m` while keeping mid-height `Plane` surfaces (beds/tables/counters), and segments individual objects into `.pcvl` + `clusters.json` with 15-color GPU palette cycling. Verified on `walk-2026-12-20-221715`: 1.06 s, 84 object clusters.
- **Repo cleanup**: removed retired v1 TypeScript server (`src/`, `test/`, `package.json`, `clients/kiss-icp/`, superseded v1 docs), rewrote `README.md` and `TODO.md` for v2, and added project-local `CLAUDE.md`.

### v2 Rust + NATS JetStream architecture & composable post-processing pipeline (2026-12-24)

- Replaced the dual-server v1 ingest/viewer stack with a single Rust + NATS JetStream + Protobuf pipeline (`pcv-edge-forwarder` on `3040tc-1`; `pcv-nats`, `pcv-archiver`, `pcv-mapper`, and `pcv-scene-server` on `5070n1:8080`) featuring live dual-VLP-16 + BNO085 fusion, range-colored blue-to-yellow `q8_chunk_v2` streaming, and BLE phone app `/healthz` compatibility.
- Added composable, chainable post-processing stages (`clean` 3D DDA ray-trace validation, `floater` neighborhood outlier cleanup, and binary `export` PLY) backed by serve-time `.pcvm` voxel masks and cached `ray_counts.pcvr` pass-through counts, with parent-run chaining and per-run layer toggles in the viewer Pipeline Rail.
- Verified on Wyse 5070 (`5070n1`) against real walks: `walk-2026-12-23-112457` (1,548 spins, 8.17M rays: `clean` 8.94 s, chained `floater` 882 ms, `export` 163 ms) and `walk-2026-12-20-221715` (2,613 spins, 10.88M rays: `clean` 9.59 s, chained `floater` 392 ms, cached re-sweep 105 ms).

Screenshot (post ray-trace + floater cleanup): `docs/screenshots/2026-12-24/v2-post-cleanup-re-construction.png`.

### No data is left out

- A server that is behind reads on from the recording; the map is late instead of incomplete. A new connection continues the
  same odometry, and a far-seeing spin no longer breaks the capture.
- The forwarder keeps every frame until the server has recorded it, also across Stop. `--spool-max-gb` is gone.
- Recordings that the old forwarder shuffled are put in order when they are read.

Details: `docs/issues/2026_12_23_data_dropped_when_behind.md`.

### A second odometry to compare with

- `rko-walk` maps a recorded walk with RKO-LIO, next to `join-walk`, which is unchanged.
- `pcv_rko_lio.compare` scores maps of the same walk. It measures where the walk really ended, so the distance
  from the start no longer passes for drift.

- `join-walk --voxel-size` sets KISS-ICP's matching voxels. The default is unchanged.

Details: `docs/rko-lio.md`.

### Velodyne's laser heights, as a second calibration

- `--calibration heights` on `join-walk`, `rko-walk`, `live-join` and `replay-merged-dual` puts each laser at the height the manual
  gives. The default, `plain`, is unchanged. Maps made with it end in `-heights`.
- `scripts/fit-head.ts` measures how the second lidar is turned on the head.

Details: `docs/dual-vlp16-head.md`, "Two calibrations".

### One place for recordings

- `~/pcv-recordings/<recording>/a.raw` and `b.raw`, on every machine. `join-walk`, `rko-walk`, the replays and the tests
  look there. A server with `RECORDINGS_DIR` set puts every new capture there by itself.
- `scripts/recordings` copies between machines and compares checksums.

Details: `docs/recordings.md`.

### End-to-end tests

- `npm run e2e` maps recorded walks with both pipelines and fails when a map gets worse. A missing recording is a
  failure there, not a skip.
- `compare` no longer lets the odometry's wander at rest move the "real" end of a walk.
- `scripts/cut-recording.ts` cuts a short walk out of a long recording.

Details: `docs/reference-walks.md`.

## [0.9.23] — 2026-12-21

### One live map from both lidars

- `src/live-join.ts` joins both lidars while they record and runs one odometry over the joined cloud. The map
  is the session `<walk>-joined-live`. Tested with replayed recordings; not installed on the 5070 yet.
- `RAW_ODOMETRY=off` makes a server only record raw captures. The default is unchanged.
- The viewer goes to the joined map when the opened recording has none of its own.
- A spin with no point inside the range limits no longer stops the live map for the rest of the capture.

Details: `docs/dual-vlp16-head.md`.

### The forwarder survives a second outage

- It no longer exits when the link breaks while it resends what it kept during the outage before
  (`docs/issues/2026_12_21_forwarder_exits_when_link_breaks_during_replay.md`). On the Wyse 3040 since 2026-12-21.

### Joining after a walk

- Works when the two lidars' clocks are more than half an hour apart, as after one of them restarted.
- `--deskew-offset-a-us` keeps the gyro axis and sign from a recording that has them without an offset.

## [0.9.22] — 2026-12-20

### Phone control runs on the Wyse 3040

- The phone page can start and stop a capture of both lidars with the IMU, and shows the rig's network,
  session and buffer disk. `edge/pcv-edge-ctl/install.sh` sets it up on the capture host.
- A capture started from the phone now gets IMU data. The control service and the forwarder were both
  waiting for the other to connect.
- The network name and address read correctly on NetworkManager hosts, and the scan no longer merges
  neighbouring access points.
- Long scan results and error messages reach the phone; the firmware used to drop them whole.
- "Open stitch view" opens the running session.
- Start says so when the pcv server cannot be reached.
- The page is at <https://pcv-edge.danwils.com> and keeps a copy on the phone for use without internet.
- The rig can be moved between WiFi networks. Joining one it already knew failed with "key-mgmt: property is
  missing". After a wrong password it returns to the network it was on.
- The page lists the pcv servers on the network the rig is on, and the rig uses the one picked there.
- WiFi names with accents, curly apostrophes or other scripts show correctly and can be joined.
- Lidar B records to a second server process on port 8081 when there is one.

Details: `docs/phone-control.md`.

### Joined map from both lidars

- `scripts/replay-merged-dual.ts` uses the IMU by itself when A's recording has it, and the map comes out level.
- The gyro now also gives the rotation between spins. A 262 s walk through a house returns to the room it
  started in; before, that room was drawn twice at an angle.
- Both clouds of a pair are corrected to the same moment. B was up to half a spin behind A.
- `--data-dir-b` for recordings kept in two folders, `--imu off` for the old behaviour without the gyro.

- `join-walk` on the recording machine joins the newest walk (`--list`, `--again`, or part of a walk's name).
- Joining assembles each spin when it is needed instead of the whole walk up front, so long walks fit in memory.
- A join stops with an error when the server goes away; it used to finish with an incomplete map.

Details: `docs/dual-vlp16-head.md`.

### Viewer aims at the map

- Opening a session could show an empty view: the camera aimed at whichever piece of map arrived first, and
  that could be a stray point far outside the building. It now aims again as the rest arrives, until the
  camera is moved.
- **recenter** ignores the few stray points around a map, and works after flying away from it.

### Server on the Wyse 5070

- `deploy/pcv-server@.service` runs one server process per lidar at boot, on ports 8080 and 8081.
- The compiled server (`npm start`) serves the viewer and the phone page. It answered 404 for both.
- The live map kept up with one recorded walk of over 4 minutes, replayed, with one lidar per process and no viewer open, and
  for about 3 minutes with one. **Not with every walk:** one through bigger rooms fell behind after 50 s
  (2026-12-23, `docs/wyse-5070-server-node.md`). Before, a one-minute walk ended 18 s behind. The odometry worker now gets the next spin while the last one is added to the map.
- Gyro deskew takes a fifth of the time on walks over a minute, with the same poses.
- Every packet was recorded in each replay checked. Numbers in `docs/wyse-5070-server-node.md`.

## [0.9.21] — 2026-12-17

### Merged dual replay: spins are paired by the lidars' own clocks

- The replay matched the two lidars' spins by when their data arrived, which joined the wrong ones after a
  stall: 479 of 7,829 pairs on the four recorded walks, and another 111 spins found no partner. It now
  works out the difference between the two lidar clocks from the recordings and matches by that. Every
  spin on all four walks gets its partner, starting within 5.5 ms of it.
- A spin whose partner is missing goes in alone. It used to take the next one, which could shift every pair
  after it.
- Per-point times in the merged cloud, and `t` in `--trajectory-out`, come from the lidar clocks too.
- The replay stops with an error if a lidar restarted inside the window, or if the recordings overlap for
  less than 10 s.

Details: "Pairing the spins" in `docs/dual-vlp16-head.md`.

## [0.9.20] — 2026-12-16

### Gyro bias: sensors with a larger offset are corrected too

- The bias estimator only looked at parked seconds reading under 0.57 °/s, so a sensor with a larger
  offset was never corrected, with no warning. The ICM-42688-P planned for the handheld is typically
  ±0.5 °/s off. It now also accepts five steady seconds in a row that read the same, up to 3 °/s.
- Once an offset is known, "parked" is judged relative to it instead of to zero, and only 15 such seconds
  can replace it with something further away.
- The worker now warns when the rig looks parked for 20 s and no offset could be learned.
- On seven recorded walks with up to 2 °/s added per axis, the final estimate is within 0.02 °/s on six and
  0.20 °/s on the seventh (`roomwave2`, 0.25 °/s before this change with nothing added).

Details: follow-up in `docs/issues/2026_12_15_gyro_yaw_bias.md`.

## [0.9.19] — 2026-12-16

### Dual head: correct lidar geometry and IMU rotation

- **Lidar transform**: the two lidars tilt about the sensors' x axis, not y. The nominal is corrected and
  the merged replay now uses a transform measured from the recorded walks. Agreement between the two
  lidars goes from 8% to 77% (walk 4).
- **IMU mount**: gyro and gravity readings are rotated into each lidar's axes before use. New optional
  `raw_capture.imu.lidar_from_imu_xyzw` and forwarder flag `--lidar-from-imu-xyzw`; dual-head captures
  need it, single-head ones do not. Agreement on fast turns goes from 64% to 84% (walk 1).
- **IMU reader**: no longer throws on a short unsynced buffer, which would have ended a live capture, and
  drops records that were cut short instead of passing on values like 1e31.
- **Merged replay**: recovers walk 1's IMU records on load, and feeds the gyro ahead of the spins so every
  spin is deskewed (it was 834 of 3,002).
- `dual_calibrate --json-out` writes the format `--extrinsic-json` reads.
- `hardware/carrier_v1/`: first carrier board design added. Not ready to order, see its README.

Write-up: `docs/issues/2026_12_16_dual_head_wrong_hinge_axis.md`.

## [0.9.18] — 2026-12-15

### Merged-dual pipeline: per-sensor gyro deskew (validation pending the recapture)

The merged pre-pipeline can now deskew each sensor's cloud in its own frame
against the shared IMU stream before the frozen-X_AB fusion: the odom worker
gained a deskew-only request (per-call `offset_us` override — one worker serves
both sensors' clock offsets), the merged replay feeds A's tagged-journal IMU
records paced with the spins (`--imu-journal`, `--deskew-offset-a-us`,
`--deskew-offset-b-us`), and the merged cloud registers with KISS-ICP's
internal deskew disabled (`no_deskew` init — no double correction). Verified
against the real worker with hand-computed constant-rate rotations
(`test/deskew-worker.test.ts`) and end-to-end on walk1 (honest coverage
fallbacks on the corrupt journal); the raw path is regression-identical. Real
validation lands with the calibration recapture.

## [0.9.17] — 2026-12-15

### Pipeline studio P1s: ALIGN actionable, trim UX, finalize, PLY export

- **ALIGN (P1-3)**: the card installs the alignment sidecar's corrections JSON
  (file picker → PUT, server validation errors inline on the card), offers
  "view raw" (uninstall + rebuild, confirm) with a client-held copy for
  one-click "restore" — the held JSON survives the uninstall GET-404 (a bug
  the browser verification caught: refreshRail clobbered it).
- **Trim UX (P1-4)**: shaded trim region on the scrub slider, apply/clear
  confirmations, and a HUD trim badge that is also the one-click undo (click →
  confirm → clear + rebuild).
- **Session input (P1-5)**: the free-text session_id connect field is demoted
  behind an "advanced" toggle; the sidebar is the connect path.
- **Finalize (P1-6)**: live session rows get a finalize button;
  `POST /sessions/:id/finalize` marks closed with the raw-capture close
  semantics.
- **Export (P1-7)**: an EXPORT stage (job) produces a downloadable PLY of the
  fused session (voxel centroids, honoring trim and corrections) via the clean
  script's traversal; `GET /exports/:file` serves artifacts with a
  traversal-refusing route; deleting the run deletes its file.
- Browser verification kept at `scripts/verify-pipeline-rail-p1.mjs` and
  `scripts/verify-pipeline-finalize.mjs`; HTTP-level lifecycle in
  `test/pipeline-runs.test.ts` (export + finalize coverage). Suite 71/0.

## [0.9.16] — 2026-12-15

### Pipeline studio P0s: stage-run model + the CLEAN run-and-tune loop

P0-1 (observability): `src/pipeline-runs.ts` — pipeline-run records under
`data/runs/<session>/`, a stage registry served at `GET /pipeline/stages`, and
`GET/POST /sessions/:id/runs`, `GET/DELETE /sessions/:id/runs/:runId`. Trim and
pose-corrections are listed as virtual runs (their lifecycle stays with the
existing endpoints), and a pre-registry mask surfaces as `clean-legacy`.

P0-2 (the silent checkbox dies): the CLEAN stage is a real server-side job
spawning `scripts/clean-session-rays.py` (new `--out-json` machine-readable
summary), one run per stage per session, completion broadcasting the existing
`session_rebuilt` re-fetch. The viewer gains a pipeline rail: TRIM/ALIGN
status cards, and a CLEAN card with params (min_hits, max_pass_ratio), honest
status ribbon, kept/removed bars, removed-%, run history, delete-with-confirm,
and a layer toggle that is DISABLED until a mask exists — the `ray clean`
checkbox (a silent no-op without a mask) is retired.

Tests: `test/pipeline-runs.test.ts` (real python job end-to-end: registry,
param validation, run lifecycle, artifact + summary, virtual runs, delete with
log-untouched invariant); browser verification kept reproducible at
`scripts/verify-pipeline-rail.mjs` (16 checks on a real replayed walk). Design:
`docs/pipeline-studio-ui-design.md`.

## [0.9.15] — 2026-12-15

### Merged-cloud pre-pipeline for the dual head (replay-based, sensors-off)

`scripts/replay-merged-dual.ts` + `src/dual-head-extrinsics.ts`: both journals' spins
assembled independently, paired by wall clock (burst-corrected), B transformed into A's
frame with the FROZEN X_AB (CAD nominal in code; calibrated replacement via
`--extrinsic-json`), one odometry worker per merged cloud, published through the standard
durable ingest path. Walk4 30 s window: 296/298 dual-fused spins, B ≈ 49% of points,
complete session persistence. End-to-end regression `test/merged-dual-replay.test.ts`
asserts ≥90% fusion, complete batch storage and room-scale physics sanity. Details and
measured numbers: docs/dual-vlp16-head.md.

## [0.9.14] — 2026-12-15

### Fixed

- IMU record framing no longer corrupts the journal after the first BLE text line —
  `ImuRecordFramer` (`src/imu-framer.ts`) replaces the forwarder's sync-once reader with
  continuously-validated framing (phase scan, validate-while-forwarding, slide-don't-drop
  resync, gap-tolerant seq continuity). Measured on walk1: device 452 rec/s vs journal
  ~57 valid/s and a 55% corrupt sidecar; on the clean 10s live capture with six spliced
  `PCVEVT` text lines it now recovers 3935/3935 records byte-identical to the pristine
  stream — see
  [docs/issues/2026_12_15_imu_framer_sync_once_text_corruption.md](docs/issues/2026_12_15_imu_framer_sync_once_text_corruption.md).

## [0.9.13] — 2026-12-15

### ESP32 BLE bridge: the control channel moves off the host radio

The NUC's Intel 8260 could not accept LE connections as a peripheral
(`HCI_ERR_CONN_FAILED_ESTABLISHMENT` from the phone AND a laptop; scans fine,
connects never — through every reset including a btusb firmware reload). The
BlueZ agent is parked (`edge/pcv-bt-agent/`) and the phone link now rides the
ESP32-S3 that is already in the rig handle:

- **Firmware** (`firmware/bno085_streamer`): NimBLE GATT server with the same
  service/characteristic UUIDs the agent exposed; service UUID in the ADV
  payload (the phone's filtered picker finds the rig); numeric-comparison
  pairing (auto-accepted headlessly — Just-Works-grade MITM resistance; pair
  at home, once); `startSecurity` forced on connect (Android never elevates on
  its own); commands relay to the host as `PCVEVT {json}` CDC lines (never
  interleaved with a torn IMU record — text only leaves while the tx buffer
  is empty), daemon status returns as `PCVSTS {json}`, security events as
  `_dbg` relay lines (visible in the daemon journal), and `PCVCLR` clears the
  bond store. Passkey label 471802 is retired — the SSP matrix never lets a
  fixed passkey engage with a phone (`DISPLAY_ONLY` × `DisplayYesNo` = Just
  Works, verified: no passkey event ever fired).
- **Daemon** (`edge/pcv-edge-ctl/pcv_edge_ctl.py`, stdlib-only): owns
  `/dev/ttyACM0`, splits IMU records from control lines on exact boundaries,
  re-serves IMU to the forwarder over TCP (`--imu-tcp 127.0.0.1:8765`), and
  dispatches phone commands through the agent's unchanged `handlers.py` /
  `status.py` (netplan wifi, forwarder unit start/stop, armed shutdown).
  systemd unit `pcv-edge-ctl.service` deployed on the NUC; `pcv-bt-agent`
  disabled.
- **Phone app** (`public/phone/`): status now arrives by notification (reads
  fail on this stack — see below), pairing-window tolerant connect flow, and
  a debug channel (stage/errors in the URL query, readable via uiautomator
  when web content is not exposed).

**Verified end to end**: advert, connect, numeric-comparison pairing (both
sides displayed 138208), persistent authenticated+encrypted bond, silent
re-encryption on reconnect, 1 Hz status notifications rendering in the app,
IMU re-serve through the daemon.

**Known blocker → resolved**: characteristic reads/writes were rejected
with "GATT operation failed for unknown reason" — Android's stale cached
GATT table from an early firmware flash; root cause and cache-drop fix in
`docs/issues/2026_12_14_ble_phone_control_triage.md` §3.

### Fixed — triage docs for the BLE bring-up cycle costs

Written up after the fact so the next radio/firmware fight starts from
evidence instead of re-deriving it
(`docs/issues/2026_12_14_ble_phone_control_triage.md` covers the BlueZ 5.64
flag/advert bugs, the Intel 8260's peripheral-connection failure, the Android
GATT cache, and the `wlan0`→`wlp3s0` config):

- [`2026_12_15_dbus_fast_variant_ay_requires_bytes.md`](docs/issues/2026_12_15_dbus_fast_variant_ay_requires_bytes.md)
  — dbus-fast 2.x requires `bytes` for `ay`; the agent crashed the moment a
  phone subscribed, killing pairing mid-handshake.
- [`2026_12_15_nimble26_api_signature_drift_silently_disables_callbacks.md`](docs/issues/2026_12_15_nimble26_api_signature_drift_silently_disables_callbacks.md)
  — wrong-named NimBLE 2.6 overrides compile as new methods and never run;
  includes the `.ino` auto-prototype/`GyroSource` ordering trap.
- [`2026_12_15_ble_ssp_fixed_passkey_never_engages_with_phone.md`](docs/issues/2026_12_15_ble_ssp_fixed_passkey_never_engages_with_phone.md)
  — `DISPLAY_ONLY` × a phone is always Just Works, so the 471802 passkey was
  dead; numeric comparison with headless auto-accept, forced
  `startSecurity` (Android never elevates on its own), and the phone app
  waits for the first notify instead of racing a read.
- [`2026_12_15_nimble_enc_char_properties_rejected_at_stack_level.md`](docs/issues/2026_12_15_nimble_enc_char_properties_rejected_at_stack_level.md)
  — per-char `*_ENC` flags rejected writes at the stack level even bonded
  and encrypted; plain properties + bond-enforced encryption instead.

## [0.9.12] — 2026-12-15

### BLE advert verified on-air; Android access path clarified

`pcv-edge` is now genuinely broadcasting — a scanning laptop sees the
advertisement. The remaining "registered but silent" symptoms were
operational, not code: a raw HCI `hciconfig hci0 leadv3` test beacon (used to
bypass BlueZ during debugging) left the adapter in a state where the agent's
`Powered` property set failed on restart; a clean stop/start cycle with the
raw beacon off restored normal BlueZ-managed advertising. Deployed agent on
the NUC is byte-identical to repo HEAD. Two lessons recorded in
`docs/phone-control.md`: `btmgmt info`'s `advertising` bit is not a reliable
on-air indicator for instance-based adverts, and never drive `hciconfig
leadv*` on an adapter BlueZ manages.

Android finding: Settings' pair screen does not list GATT-only peripherals —
the phone connects through the planned Web Bluetooth app (phase 3; HTTPS via
GitHub Pages + PWA), with `chrome://bluetooth-internals` as an interim manual
test path. Next: first phone drill through Chrome, then phase 2
(`wifi_set` + capture control, pending `pcv-forwarder.service`).

## [0.9.11] — 2026-12-15

### pcv-bt-agent live: BlueZ 5.64 GATT registration root-caused

The BLE control agent now registers and advertises on the NUC
(`pcv-edge`, service `9c02f0aa-…-5b01`), verified via `busctl` against
`org.bluez.LEAdvertisement1` with the unit active — the phone-control plan's
phase 1 hardware milestone (`docs/phone-control.md` status note).

Two defects in `edge/pcv-bt-agent` blocked `RegisterApplication`:

1. **Directional security flags** — BlueZ 5.64's `parse_chrc_flags()` rejects
   the generic `encrypt-authenticated` characteristic flag ("Invalid
   characteristic flag" in `journalctl -u bluetooth`); the status/command
   characteristics need `encrypt-authenticated-read` and
   `encrypt-authenticated-write` respectively.
2. **Advertisement as properties** — `org.bluez.LEAdvertisement1` members
   (Type, ServiceUUIDs, LocalName, IncludeTxPower) served as `@dbus_property`
   accessors, not a `GetAll` @method (which Properties.GetAll ignored,
   returning an empty `a{sv}`).

Agent tests: 18 passing. Next: the first real phone pairing drill
(numeric-comparison UX, range), then phase 2 (`wifi_set` + capture control,
pending the `pcv-forwarder.service` unit).

## [0.9.10] — 2026-12-15

### Forwarder outage buffering: SSD spool + raw-capture resume

The capture host streams over WiFi; until now every frame that arrived while the
server was unreachable was dropped, so one bad roaming handoff could gut a whole
walk. The edge now buffers through outages end-to-end:

1. **Server: raw-capture resume.** `resume_session` now accepts the `raw_capture`
   block and rebuilds the journal/assembler/ack pipeline at the persisted
   sequence (`src/server.ts`). `RawJournalWriter` (`src/raw-journal.ts`) reopens an
   existing `<session>.raw` and appends — one lossless journal per capture, across
   reconnects — refusing a reopen whose `raw_capture` config differs from the
   journal header (no silent mid-capture flag changes). Header parsing is
   extracted into `parseJournalHeader`, shared with the reader.
2. **Forwarder: SSD spool** (`src/forwarder-spool.ts`). With `--spool-dir` the
   forwarder survives a lost connection: frames append to rolling 16 MB segment
   files (`<session>-NNNNNN.spoolseg`), reconnects with exponential backoff
   (1→15 s), resumes the session, and replays the spool FIFO before live data
   (live frames queue in bounded RAM during the replay, preserving order). A
   segment is deleted only after the server's ack stream goes quiet — journaling
   is synchronous on receipt — so a disconnect mid-replay re-sends at most the
   in-flight segment. Overflow drops *new* frames (`--spool-max-gb`, default 16
   GB) per the flash-life rule; each process appends only to segments it created,
   so crash-torn tails self-heal into a fresh segment. Repeated resume failures
   (server restarted and lost the session) fall back to a fresh create after
   three attempts, spool intact.
3. **Runbook**: `docs/nuc-capture-relay.md` gains the outage-buffering section
   and the launch line now uses `--spool-dir /mnt/pcv-buffer/pcv-spool` (the
   NUC's scratch SSD, mounted ext4 label `pcv-buffer`).

Tests: `test/forwarder-spool.test.ts` (FIFO append/replay/commit, segment roll
ordering, cap-drop-keeps-prefix, torn-tail + fresh-segment restart, destroy
scope), `test/raw-capture-resume.test.ts` (disconnect → resume → same journal,
config-mismatch refused), and journal reopen cases in `test/raw-journal.test.ts`.

## [0.9.9] — 2026-12-15

### Pose-graph odometry stiffness floor, complementary gravity filter, and tilt restoration

Diagnosed two remaining sources of steps and drift on `basement1-bias4` — see
[docs/issues/2026_12_15_pose_graph_weak_edge_tearing_and_gravity_tilt_drift.md](docs/issues/2026_12_15_pose_graph_weak_edge_tearing_and_gravity_tilt_drift.md):

1. **Weak-edge tearing in `pcv-align`**: `IncrementalAligner` and `graph.py`
   scaled odometry-edge stiffness solely from `get_information_matrix_from_point_clouds`.
   Low-density doorway/stairwell keyframes (`kf 344->345` at batch 3694 with 2,797 pts,
   `kf 351->352` at batch 3767) had information ~10× below median, so Open3D's
   optimizer dumped loop-closure tension onto them (**1.185 m / 83.3°** and
   **0.681 m / 49.0°** tears). Added `AlignConfig.min_odom_info_diag = 5000.0`
   (2× on rotation) to floor odometry-edge information matrices. Re-aligning
   `basement1-bias4` (`--min-fitness 0.45`, 209 loops) cut the worst alignment
   discontinuity from **1.185 m** to **0.204 m** and closed the end pose to
   `[-0.10, 0.01, 0.13] m`; regenerated `basement1-bias4.raymask.bin` (`457,080`
   static voxels kept, `765,784` shot-throughs removed).
2. **6-DOF roll/pitch drift and lagged gravity levelling in `pcv_kiss_icp`**:
   `GravityAligner` used an accelerometer-only EMA (`tau 1500 ms`), which lagged
   quick tilts by up to 20–30°, while `KissICP` solved unconstrained 6-DOF poses
   with a `20° / 0.5 m` gate—accumulating up to **31.8° roll / 28.0° pitch** and
   **~1.4 m Z drift** in `basement1-bias4.log`, plus single-spin **34° / 0.337 m**
   ICP jumps. Updated `GravityAligner` (`gravity.py`) to a gyro + accel
   complementary filter, added `_restore_gravity_tilt` (`imu_prior.py`, decays
   residual tilt toward 0° and clamps to ±3° when `imu_gravity` is active), and
   tightened the default ICP-vs-gyro gate to `8.0° / 0.25 m`.

## [0.9.8] — 2026-12-15

### Gyro-bias estimation: the sustained yaw drift was a +0.112 °/s raw-gyro bias

The 0.9.7 rescue fixed deskew but the drift profile (corrected − logged, per
20 s bin) still showed a sustained **85° yaw correction** on the final ascent
and ~20° through the basement. Yaw propagation already existed (the gyro
prior between spins, the 20° ICP gate, coast mode — only 3 of 6,011 spins
gated), so the drift had to be in the gyro itself: parked-start/end windows
of the journal read a constant **z-gyro bias of +0.112 °/s** (x −0.149,
y −0.057), stable to 1% over 11 minutes. Integrated over the 683 s walk that
is **+76.5° of pure yaw error** — matching the optimizer's 85° correction.

`pcv_kiss_icp.bias.GyroBiasEstimator` (new) estimates the bias online: a
trailing gyro window whose per-axis MEANS are all below the motion threshold
counts as stationary (zero angular-rate update) and feeds a slow EMA
(tau 10 s default; the first observation seeds directly). Means, not standard
deviations — the lidar's motor vibrates a parked rig hard enough that gyro-x
stds reach 0.06 rad/s while its mean stays at the bias (the vibration
averages out). The estimate is subtracted from both integrals the estimator
consumes (within-spin deskew and the between-spin prior), and the current
bias is reported per batch in the log header (`gyro_bias`, rad/s sensor
frame) so convergence is inspectable offline. Config knobs:
`imu_deskew.bias_tau_ms`, `imu_deskew.bias_stationary_rad_s`; on by default
when deskew runs. ICP-feedback bias refinement was deliberately left out:
per-spin ICP corrections are noisier than the 0.011° a 100 ms window of this
bias accumulates, so that path would inject scan-matching noise into the
reference.

Verified three ways. **Offline against the journal:** 73 stationary
observations across the 683 s walk, every one inside the parked windows
(the composed mean+std gate rejects all 390+ walking/basement windows,
whose gait wobble keeps window stds at 0.09–0.17 rad/s against parked
0.02–0.06); the estimate holds flat through the walk and lands at
[−0.142, −0.051, +0.113] °/s against the parked truth [−0.149, −0.057,
+0.112]. Two estimator bugs found and fixed by this pass: the batch-base
timeline unwrapping ignored the cumsum's zero start (every batch after the
first collapsed onto the buffer origin), and re-testing the sliding window
once per 10 Hz batch multiplied a single misdetected second into ~10 EMA
pulls — windows are now non-overlapping (one observation per window_s).
**Full-journal replay (session basement1-bias4):** deskew 99.9%, gravity
99.8%, 0 gated — no regression; pcv-align accepted 244 loops (rescue: 205)
and the end-of-walk re-anchoring needed just 0.5° of net yaw correction
(rescue: 20.2°). **Scene consistency:** ray-clean retention 42.2% (rescue
39.4%, live 28.3%) with shot-throughs down to 42% of voxels (live: 55%).
Caveat: per-bin yaw-drift comparisons between the two graphs are not
meaningful (different loop sets anchor the mid-walk differently), and the
replay is not batch-deterministic (6,570 vs 6,226 batches across runs) —
the loop-count, closure-yaw and ray-clean numbers above are the comparable
ones.

Also: `tests/test_vlp16.py` asserted the pre-q4 18-byte wire stride — stale
since the quantised formats landed; updated to the 7-byte `xyzi_q4_v2`
contract and extended to decode the quantised points back.

## [0.9.7] — 2026-12-15

### Deskew-offset rescue: the 0.9.6 "warm-up" was a wrong offset, not a warm-up

The first ~93 s of vlp16-basement1-2026-12-15 ran un-deskewed — see
[docs/issues/2026_12_15_cdc_reopen_resets_esp32_and_invalidates_deskew_offset.md](docs/issues/2026_12_15_cdc_reopen_resets_esp32_and_invalidates_deskew_offset.md).
Re-deriving the offset from the journal itself (last lidar packet sensor timestamp vs last gyro
record, both wall-stamped) shows the true offset was stable at −13,481,337 µs
across the whole journal — but the live configuration carried −106,795,212 µs,
wrong by exactly +93.3 s. Suspected mechanism: the ESP32 CDC port resets when
the forwarder opens it after measure-deskew-offset releases it, restarting
`micros()` and invalidating the pre-measured constant.

`scripts/replay-raw-capture.ts` gained `--imu-deskew-offset-us` to override
`imu_deskew.offset_us` at replay time, so a capture with a stale offset can be
rescued without re-capturing.

**Rescue replay (session basement1-rescue, offset −13,481,337, min-range 1.5):**
deskew 99.9% from the first spin (was 84.5%), gravity 99.8%, 4 gated spins;
pcv-align accepted 205 loops with max correction 3.05 m (was 127 loops, 7.00 m);
the ray cleaner kept 39.4% of voxels (was 28.3%). Alignment and ray mask are
installed on the rescue session.

The follow-up fix is to have the forwarder self-measure the offset at startup
instead of trusting a pre-passed constant — every future capture is exposed to
the same CDC-reset flake until then.

## [0.9.6] — 2026-12-15

### Basement capture: characterized (vlp16-basement1-2026-12-15)

A deliberate ~10-minute walk including the stairwell and basement, to
characterize what broke the earlier house scan's basement portion.

**The estimator held.** Yaw tracked the gyro at 0.99× over 5,814° of rotation,
net error −67°, gravity 99.8%, and only 3 gated spins in 6,011. The basement
portion itself ran with 100% deskew coverage — instrumentation is not the
failure. The ray cleaner kept only 28.3% of voxels (61.5% on the house scan)
and shot-through removal hit 55%: the fingerprint of translation drift.

**What actually fails in the basement is z translation.** The pose z profile
oscillates ±0.9 m through the basement instead of settling at a level, and
pcv-align needed corrections up to 7 m (3 m on the house scan). Scan-matching
alone anchors z on floor/ceiling planes, and a low-ceilinged basement with
repetitive geometry is the degenerate case. Rotation is solved; translation,
especially z, is the remaining frontier — the case for a floor-plane
constraint in the estimator (or accelerometer-in-the-loop long-term).

**Also found: session-start deskew warm-up.** The first ~93 s of the capture
ran un-deskewed (IMU buffer still filling after the offset tool hands the
port over) — worth fixing independently of the basement question.

## [0.9.5] — 2026-12-15

### Loop closure on the chirality-fixed trajectory

`pcv-align` on `vlp16-batterywalk3-fixed` finally has a pose graph worth
trusting: **197 accepted closures** (was 75 on the pre-chirality diverged
trajectory, most of them wrong) with a **max correction of 3.03 m** (was
10.12 m — corrections that big were the alignment actively scattering rooms).
Fitness up to 0.88 at rmse 0.122 m on accepted revisits. Installed and
re-fused; combined with the ray-clean filter the viewer shows a coherent
floor plan.

Notes from the run:

- The fused extent (~110 m x) is dominated by long-range through-window
  returns plus residual translation drift — NOT by the closures (the raw,
  uncorrected rebuild spans the same extent). The ray-clean mask removes the
  window ghosts; translation drift over a walk remains scan-matching-only.
- Raw vs aligned: the corrections tighten revisit alignment without
  inflating the scene; the .log stays the source of truth either way.

## [0.9.4] — 2026-12-15

### Ray cleaning is now a live serve-time filter

The ray-traversal cleaner is no longer export-only. `--out-mask` writes a
non-destructive `data/poses/<id>.raymask.bin` (PCVR v1: shot-through voxels on
the 0.04 m fuse grid, grouped by chunk), and the server drops masked voxels at
derive time when a viewer checks **ray clean**. Tracing rays live at fuse time
was measured as far too slow (10 Hz ingest vs ~100 ms/batch of DDA in JS), so
the split is: the offline cleaner does the ray marching (numpy, once), the
server does the filtering (instant, cached, mtime-checked).

- `scripts/clean-session-rays.py --out-mask` — run at the server's fuse voxel
  size (`--voxel-size 0.04`); a mismatched size is ignored with a warning.
- The mask names only shot-through voxels — `min_hits` stays an independent
  live knob, so the two filters compose.
- `filter.ray_clean` on `viewer_view`; `#ray-clean` checkbox in the viewer.
- The `.log`, chunk files, and PLY/log exports are untouched: delete the mask
  file (or uncheck) and the raw view is back.
- Verified live on `vlp16-batterywalk3-fixed`: 749k → 586k points in view
  (−21.8 %, matching the cleaner's shot-through rate).

## [0.9.3] — 2026-12-15

### Estimator re-baseline on chirality-fixed data (no code change)

Every pre-0.9.1 estimator benchmark was measured on mirrored scans (the
VLP-16 CW chirality fix inverted the effective sign of LiDAR X/Z angular
rates against the BNO085), so the old conclusions are void. Re-measured on
`vlp16-batterywalk3-fixed` (same journal, fixed pipeline, durable
worker-state headers):

| metric | pre-chirality best | chirality-fixed |
|---|---|---|
| pose yaw path vs gyro truth (4,306°) | 1.56–1.8× (ICP wobble) | **0.98×** |
| net yaw error vs gyro | 248–1,751° | **−1°** |
| trajectory z span | 5.5–9.6 m | **2.96 m** (−0.30…2.66) |
| deskew / gravity coverage | not logged then | **100% / 99.7%**, 0 gated |

ICP now agrees with the gyro within 2%: the "ICP injects double the gyro's
rotation as noise" finding, the gate-angle sweep, and the planned partial-gain
correction fusion were all artifacts of the mirrored frame and are retired.
The estimator's remaining known gap is within-spin translation during fast
hand motion (gyro-invisible; accelerometer-in-the-loop territory).

## [0.9.2] — 2026-12-14

### Added

- **Timeline scrubber (`GET /sessions/:id/timeline?stride=N`)**: streams
  decimated `xyzi_q4_v2` batches (`PCVT` v1) with effective fused poses into a
  single GPU buffer for instant `setDrawRange` scrubbing, play/pause, stepping,
  and trajectory/sensor-pose visualization in `public/viewer.js` (also fixed
  TDZ initialization order for timeline objects — see
  [docs/issues/2026_12_14_viewer_timeline_tdz_blocks_sessions_list.md](docs/issues/2026_12_14_viewer_timeline_tdz_blocks_sessions_list.md)).
- **Non-destructive session trim (`GET|PUT|DELETE /sessions/:id/trim`)**:
  stores `{ min_sequence, max_sequence }` in `data/poses/<id>.trim.json`
  without modifying the lossless `.log`. `rebuildSession` and startup
  `recoverLogs` filter to the trimmed range while `/timeline` keeps the full
  capture available. UI controls (`set start`, `set end`, `apply trim`,
  `clear trim`) live on `#timeline-bar`.
- **Offline ray-traversal cleaner (`scripts/clean-session-rays.py`)**: casts
  rays from each batch's sensor pose to its endpoints and counts voxel
  pass-throughs to remove moving targets, transient returns, and window
  ghosts. Exports cleaned `.ply` or `.log` (`--out-ply`, `--out-log`).
- **Viewer `WASD` + `orbit`/`walk` navigation**: `W/A/S/D` + `Space`/`E` (up)
  and `C`/`Q` (down), `Shift` boost, plus an `orbit` / `walk` toggle for
  in-place click-and-drag look-around while moving through rooms.

### vlp16-batterywalk3-fixed (trimmed `..5502`) ray-clean results

- `2,751` batches → `332,069` occupied `0.06 m` voxels (`--ray-stride 4`)
- Kept static voxels: **`205,156` (`61.8%`)** (`26,495,132 / 27,912,079` points)
- Removed `< min_hits=2`: `45,442`; removed shot-through: **`81,471` (`24.5%`)**

## [0.9.1] — 2026-12-14

Fixed three root causes behind severe wall drift/smearing in indoor and moving
captures — see
[docs/issues/2026_12_14_vlp16_cw_chirality_and_indoor_odom_drift.md](docs/issues/2026_12_14_vlp16_cw_chirality_and_indoor_odom_drift.md):

### Fixed

- **VLP-16 clockwise azimuth (right-handed frame)**: the VLP-16 sweeps
  clockwise when viewed from above, but `src/spin-assembler.ts`,
  `src/vlp16-packet.ts`, and `clients/kiss-icp/pcv_kiss_icp/vlp16.py` computed
  `(cos(az), sin(az))` (CCW), mirror-flipping every scan (`y -> -y`). That
  reflection negated LiDAR X and Z angular velocities relative to the BNO085
  (`diag(-1, +1, -1)`), causing 3-axis gyro deskew to double within-spin
  roll/yaw skew and the IMU prior to predict opposite X/Z rotations. Negated
  `y = -xy * sin(az)` across all three parsers so LiDAR and IMU align to `+I`.
- **Indoor voxel resolution & min-range**: `odom_worker.py` defaulted
  `mapping.voxel_size` to `max_range / 100 = 1.0 m` (highway scale) and
  `src/raw-capture.ts` defaulted `DEFAULT_MIN_RANGE` to `1.5 m` (dropping 65%
  of room points in `roomwave2-3axisb`). Capped default `voxel_size` at
  `min(0.25, max_range / 100.0)` and restored `DEFAULT_MIN_RANGE = 0.5`
  (use `--min-range 1.5` for handheld walks with the operator behind the rig).
- **Spin-start prior & deskew queue hold**: `odom_worker.py` now integrates
  `rotation_between(prev_t0_us, spin_start_us)` to match `deskew()`'s
  spin-start frame, and `src/raw-capture.ts` anchors the
  `DESKEW_IMU_ARRIVAL_MARGIN_MS` wait to spin arrival time rather than
  `Date.now()`, eliminating the ~11% spin drop on `roomwave2-3axisb`.

### roomwave2-3axisb replay (`--min-range 0.5`, 1x)

| metric | before (0.9.0) | after (0.9.1) |
|---|---|---|
| batches acked / spins | 1,380 / 1,551 | **1,551 / 1,551** (0 dropped) |
| end pose `[x, y, z]` | `[0.41, -0.42, 0.95]` m | **`[0.04, -0.01, 0.00]` m** |
| stationary wall error (med / p90) | 1.071 / 1.596 m | **0.035 / 0.115 m** |

## [0.9.0] — 2026-12-14

Pitch and roll join the estimator. The room-wave captures ("a dodecahedron
rather than a box") exposed that the within-spin deskew only ever corrected
yaw — while the motion profile of a hand-waved rig is almost entirely pitch
and roll — and that the 3-axis prior fought the gravity leveller (the leveller
flattens each frame's tilt, the prior re-injects it, ICP cleans up the
difference badly every spin).

### Fixed

- **3-axis within-spin deskew**: per-point Rodrigues rotation from the
  trapezoid integral of all three gyro axes (validated synthetically on all
  axes at 0.05 mm; the yaw path is bit-identical for pure-yaw motion). The
  uncalibrated-gyro buffer built for the prior already carried all axes.
- **Prior/leveller coherence**: with gravity levelling active the IMU prior is
  projected onto the yaw axis — two levelled frames can only differ in yaw.
  The full 3-axis prior is only coherent without levelling.
- **Worker state is now durable**: `imu_deskew`, `imu_gravity`, `gated` are on
  the point-batch header and the batch-log record (absent in older logs) —
  pipeline health is inspectable offline, not only on the live health line.
  This was the tooling gap behind a wrong "deskew never ran" diagnosis (the
  old log schema never stored those flags; a known-good session read the same
  way).

### roomwave2 A/B (same journal, pitch/roll-heavy wave + deliberate 360°)

| metric | live (yaw-only deskew) | replay (3-axis) |
|---|---|---|
| pose yaw path (gyro truth 481°) | 866° | 750° |
| trajectory z | −0.82…1.07 m | −0.13…1.09 m |
| fused z extent | −4…8 m | −4…6 m |
| deskew coverage | n/a (not logged) | 100.0% |

Still not a crisp box — the remaining smear is within-spin **translation**
during fast waving (hand oscillation the gyro cannot see; needs the
accelerometer in the loop — Point-LIO) and ICP rotation wobble (partial-gain
fusion, next).

## [0.8.0] — 2026-12-14

The range gate that was configured all along is finally applied — and the sweep
found the operator has been in every map.

### Fixed

- `min_range`/`max_range` were accepted by the worker but never applied: KISS-ICP's
  preprocessor owns them and is an identity pass while its deskew is off (our gyro
  deskew replaces it). The worker now gates radius after deskew/levelling, cutting
  rig/operator self-returns from registration *and* from the emitted frame.
- `DEFAULT_MIN_RANGE` 1.0 → **1.5 m**, the measured optimum (see below).

### Added

- `--min-range` / `--max-range` on `scripts/replay-raw-capture.ts`: replay any
  journaled walk with a different range cut without re-capturing.

### The sweep (batterywalk3 journal, same everything but the cut)

22 % of the walk's points sit in a 1.0–1.25 m band — the operator's body behind
the rig. Cut at 1.0 m and the map is *worse* than unfiltered (a partial operator
ring confuses ICP more than a whole one); 1.5 m halves z std and yields a
physically plausible 2-floor z span; 1.75 m+ starts deleting the wall geometry
registration needs.

| variant | z std | z span | yaw path (gyro 4306°) |
|---|---|---|---|
| prior4 (no gate) | 3.26 m | 9.6 m | 4348° |
| **min15b (gate 1.5 m)** | **1.38 m** | **6.7 m** | 4401° |

Fused `batterywalk3-min15b`: 99.98 % one connected component, floor bands
separated instead of vertically smeared. The per-spin ICP correction median is
unchanged (~1.06°) across every cut — the operator shell biased ICP
consistently, not loudly.

## [0.7.0] — 2026-12-14

The IMU moves inside the odometry loop: the worker now uses the gyro as a
3-axis rotation prior between spins (replacing KISS-ICP's constant-velocity
initial guess), gates gross ICP corrections, and coasts on prediction when a
match is rejected — the divergence guard stock KISS-ICP lacks.

### Added

- `pcv_kiss_icp/imu_prior.py`: `register_frame_with_prior()` — the KISS-ICP
  registration loop with the IMU delta as initial guess. A correction is
  rejected when it exceeds `gate_angle_deg` (20°) or `gate_translation_m`
  (0.5 m); the pose then coasts on prediction and the local map is still
  updated at the predicted pose so the next spin matches against where we
  believe we are, not where a bad match dragged us.
- `GyroDeskewer.rotation_between()`: trapezoid integral of all three gyro axes
  over the unwrapped sensor clock — a full 3-axis rotation vector between two
  timestamps (per-axis `np.interp`, which is what killed the first replays:
  `np.interp` refuses 2-D `fp`, crashing the worker mid-walk at spin 1202).
- `gated` flag on worker pose headers, surfaced as a `gated N` counter in the
  raw-capture health line.
- `init.imu.gate_angle_deg` / `gate_translation_m` config knobs.

### Walk results (`batterywalk3-prior4`, same journal, gyro path truth 4306°)

| metric | const-velocity (0.6.2) | IMU prior (0.7.0) |
|---|---|---|
| yaw path | 7103° | 4348° |
| yaw net error vs gyro | 987° | 439° |
| z std | 1.73 m | 3.26 m |
| z min–max | −6.3 … 3.5 m | −0.1 … 9.4 m |
| gross divergence | floor lost (−21 m un-deskewed variant) | none — 12 gates tripped, each coasted |

Yaw path now tracks the gyro within 1 % (4348° vs 4306°): rotation is
essentially solved. The 0.6.2 z std looked better than it was — its yaw error
(7103° of spin vs 4306° actual) was cancelling against translation drift.
Post-alignment: 75 loop closures, max correction 10.12 m. Still ahead: gravity
constraint on pitch/roll and ray-cleared occupancy to finish the floor
separation.

## [0.6.2] — 2026-12-13

The first full house walk (`vlp16-batterywalk3-2026-12-13`: ~6 min, 3,740 spins,
57.5 M points, 200k IMU records, NUC relay on battery over WiFi) — and the
gyro-arrival hold that made it possible.

### Fixed

- Spin registration held ~60 ms for gyro arrival skew (capped 150 ms): spins were
  being registered the instant their last packet arrived, but the gyro covering the
  spin's tail lands a few ms later on the same link — the coverage check rejected
  ~half the spins over WiFi (diagnosed per-spin from the journal: windows ended
  1–7 ms past the newest buffered gyro sample). Walk coverage: 99.87 %.

### Walk results (A/B vs the same journal replayed without deskew)

| metric | gyro truth | deskew+gravity | gravity only |
|---|---|---|---|
| pose Z std | — | **1.73 m** | 5.82 m |
| pose Z range | — | **9.7 m** | 22.8 m (floor loss to −21 m) |
| tracked yaw path | 4,306° | **7,103°** | 10,153° |

Known follow-ups: the hold pushed the spin queue past its drop cap in bursts (~800 of
4,540 spins dropped live — the live numbers above are conservative); tune the margin
or queue depth. Net yaw drift (~1,000° over the walk) remains until loop closure /
Point-LIO.

## [0.6.1] — 2026-12-13

The NUC capture relay is born (first long-walk capture host), and the "flaky USB" saga
that chased it ends with one termios flag: binary IMU streams over USB serial garbled on
every Linux host because the tty's default IXON software flow control pauses input at
`0x13` (XOFF) bytes in the record stream and drops the overrun. Windows was always clean
because `System.IO.Ports` defaults to no handshake. This also retroactively exonerates
usbipd/vhci for the 0.4.0-era "CDC corruption" — the WSL tty was eating the stream
(`issues/2026_12_13_tty_ixon_eats_binary_serial_streams.md`).

### Fixed

- Forwarder and `measure-deskew-offset.ts` set raw termios (`stty -F <dev> raw -echo
  -ixon -ixoff`) before opening a serial IMU source — verified live on the NUC:
  ~150 B/s of garbage → 9080 B/s at 100% record validity, sustained.
- Firmware streamer: lossless flush retry (a partial write's tail stays buffered and is
  retried; whole-record drops only when genuinely stuck, counted + seq-gapped) and the
  stream rides the tinyusb software CDC (`build.usb_mode=0`, pinned in toolchain.env)
  for its ring buffers and backpressure.

### Added

- `docs/nuc-capture-relay.md`: the walk-capture host runbook — netplan/portproxy
  network setup, the measure-offset → launch → stop sequence, the lidar hour-rollover
  deskew caveat, and links to the issue docs.
- First NUC-relay captures: `vlp16-nucwalk2/3-2026-12-13` (deskew + gravity live; the
  nucwalk3 short walk: 1877 spins, 30.6 M points, 81k IMU records, 0 malformed).

## [0.6.0] — 2026-12-13

Gravity alignment: the accelerometer joins the fusion path. A device-time-ordered
EMA (default τ = 1.5 s) produces the gravity reference and each spin's frame is
levelled to it before registration — "up" becomes session-global instead of
guessed per scan, and the Phase-4 floor/wall/ceiling labeling gets its vertical
axis for free.

### Added

- `clients/kiss-icp/pcv_kiss_icp/gravity.py`: GravityAligner (u32-wrap-aware accel
  EMA, minimal Rodrigues levelling, cold-filter and free-fall fallbacks); composes
  with gyro deskew (deskew → level → register); pose header reports per-spin
  `imu_gravity`, health line reports `gravity A/M spins`.
- `raw_capture.odometry.imu_gravity {time_constant_ms}` (requires `raw_capture.imu`,
  independent of `imu_deskew`); forwarder `--imu-gravity-tau-ms`;
  `replay-raw-capture.ts --imu-gravity-tau-ms` injects it into journals captured
  without (the A/B companion).
- `measure-deskew-offset.ts --imu-serial <path>`: direct USB CDC source for capture
  hosts that own the IMU device (the NUC relay), alongside the TCP listener path.

### Verified

- Synthetic through the real worker: 10°/25° tilts reconstruct the world scene to
  float32 precision (5e-8 m), pure yaw is identity, cold-filter spins pass through
  raw; direct aligner checks across ±roll/±pitch pass.
- Live A/B on the `deskew2` journal (1578 spins): all-session pose Z std
  0.178 → **0.090 m**, range 1.18 → **0.68 m**; the still window costs a touch of
  roll jitter while the EMA warms (seed-with-average noted as the follow-up).

## [0.5.2] — 2026-12-13

First gyro-deskew A/B on live data. Capture `vlp16-deskew2-2026-12-13` (157 s, 1578
spins, 25.2 M points, IMU 0 gaps, 100 % deskew coverage after relay connect; the rig
was waved around handheld pending the thin client), replayed through the journal with
and without deskew:

- pose Z range 1.72 m → **1.18 m**, Z std 0.240 → **0.178 m**
- tracked yaw path 1138° → **566°** against a gyro truth of 399° (without deskew the
  tracking noise is 2.85× the true rotation — `analyze-imu-sync.ts` refuses that replay)
- the deskew-on replay reproduces the live session bit-for-bit (replay determinism on a
  157k-frame journal)

### Added

- Per-spin deskew coverage in the raw capture's 10 s IMU health line
  (`imu deskew N/M spins`) — a wrong clock offset shows up live instead of after replay.
- `replay-raw-capture.ts --no-imu-deskew`: strips the deskew constants from the
  journal's rebuilt config — the A/B companion replay.

### Notes

- Deskew clock constants are per-power-cycle (sensor and ESP32 clocks reset
  independently): re-measure before each capture session (sniff one packet's sensor
  ts and one IMU record's ts against wall time). This session: yaw = gyro z, sign +1,
  offset_us +2,724,560,322.
- Replay speed matters: at 20× the odometry worker falls behind and the spin queue
  drops (verified the hard way — 7 of 1578 spins acked). Replays for analysis run at 1×.

## [0.5.1] — 2026-12-13

Capture-host ergonomics for the deskew path: the forwarder can now launch a deskew
session, and the WSL2 bring-up that took hours to re-derive is written down.

### Added

- Forwarder `--imu-deskew-yaw-axis` / `--imu-deskew-sign` / `--imu-deskew-offset-us`
  (all three together, IMU source required): sets `raw_capture.odometry.imu_deskew`
  in the session, so live captures run gyro deskew without a hand-written
  create_session.
- `docs/wsl-capture-host.md`: the consolidated cold-start runbook for this dev box —
  sensor NIC static IP, firewall rule + the Private-profile flip that actually
  unlocks broadcast UDP, both Windows relays, server/forwarder commands (including
  the deskew flags), verification order, the three WSL-restart side effects, and a
  symptom→cause table linking the issue docs. Cross-linked from
  `docs/vlp16-getting-started.md`.

## [0.5.0] — 2026-12-13

IMU-assisted deskew, live in the odometry path: the gyro stream is now consumed, not
just banked. When a session declares `raw_capture.odometry.imu_deskew`
(`yaw_axis`/`sign`/`offset_us` from `scripts/analyze-imu-sync.ts`), the server forwards
gyro records to the Python worker, which integrates them per spin and undoes the rig's
within-spin rotation before registration — replacing KISS-ICP's scan-matching-derived
deskew with an independent measurement (the measured weakness of the walking captures).

### Added

- `clients/kiss-icp/pcv_kiss_icp/deskew.py`: gyro-buffering deskewer (u32-wrap-aware
  IMU clock, trapezoid integration, ~1 min sample buffer, coverage + gap guards — an
  uncovered spin falls back to raw registration rather than guessing).
- Worker protocol: `{"type":"imu","n":K}` + K×20-byte record frames; spins carry their
  sensor-clock window (`t0_us`/`duration_us`); the pose header reports per-spin
  `imu_deskew`. With `imu_deskew` configured the worker sets KISS-ICP's
  `config.data.deskew = False` — verified empirically that this neutralizes the
  internal compensation bit-identically (no double correction; corollary: constant
  timestamps with deskew *on* hard-abort the C++ extension).
- `raw_capture.odometry.imu_deskew` config (requires `raw_capture.imu`); the raw
  journal replays it, so deskew constants can be re-tuned offline against any capture.
- `test/imu-deskew.test.ts` + recording stub worker: config propagation, gyro
  forwarding and spin timing through the full server path.

### Verified

- Synthetic constant-rate rotation through the real venv worker (full pipe protocol,
  30°/s, 100 ms spin): the static scene reconstructs to 4.5e-7 m over a 0.22 m raw
  skew — including across a u32 clock wrap — and an uncovered window reports
  `imu_deskew: false` and falls back. 50/51 TS tests pass (1 pre-existing skip).

## [0.4.0] — 2026-12-12

IMU capture inlet: the first step of IMU-assisted KISS-ICP (`docs/vlp16-moving-odometry.md`).
A BNO085 rigidly mounted to the VLP-16 (the same chip, I2C recipe and `SparkFun_BNO08x`
library as the proven canstream dongle) is sampled by a Waveshare ESP32-S3-Zero at 200 Hz
per stream (SH-2 calibrated accel + gyro) and streamed as fixed 20-byte records over USB
CDC. The forwarder carries the records alongside the sensor packets — tagged binary
envelopes when `raw_capture.imu` is declared — and the server appends every record,
log-lossless, to the session's `.imu` sidecar with sequence-gap health stats. Nothing
consumes the IMU yet: the next step fuses it (gyro deskew + gravity-referenced tilt/Z, the
measured weaknesses of the walking captures — the first walk's ±0.5 m Z wobble when the
tripod was lifted).

### Added

- `firmware/bno085_streamer/`: ESP32-S3 firmware (20-byte CDC record protocol; the
  S3-Zero's pads are GPIO-numbered — wiring table verified live on hardware: SDA=GPIO7,
  SCL=GPIO8; I2C autodetection over every edge pin pair and both addresses at a safe
  100 kHz, reported in the status record, with a 400 kHz fast path and a 100 kHz/100 Hz
  fallback; flash instructions, pinned toolchain, dongle-inherited gotchas: power-on
  retry, report starvation signature). Compiles clean on
  `esp32:esp32:waveshare_esp32_s3_zero` and is verified streaming live: gravity ≈
  9.65 m/s² on a flat board, gyro quiet, zero sequence gaps.
- `raw_capture.imu` protocol block; tagged binary envelope framing on raw connections
  that declare an IMU (`RAW_FRAME_KIND_PACKET`/`RAW_FRAME_KIND_IMU`).
- `src/imu-log.ts`: versioned `.imu` sidecar (16-byte header + 20-byte records),
  writer with batched flushes and a full reader.
- Forwarder `--imu-serial` / `--imu-tcp` IMU sources (whole-record framing; the capture
  host listens for the Windows relay to dial in), with connect-time record-phase resync
  (the source can open mid-record; the forwarder scans for a valid consecutive-record run
  before forwarding, so the sidecar starts at a record boundary).
- `scripts/windows-imu-serial-relay.ps1`: COM→TCP bridge for the WSL2 NAT setup,
  mirroring the UDP relay; stale-buffer discard on open.
- First synchronized captures, verified live: 92 s with 579 spins acked (8.6 M points)
  and 22,079 IMU records at 0.005 % loss over the relay path, gravity 9.68 m/s² on a
  stationary rig. Two transport issues recorded on the way: usbipd's CDC path corrupts
  the byte stream under concurrent load (vhci_hcd -ECONNRESET flood) — the IMU now rides
  the Windows-native COM port + TCP relay — and the Windows Public-profile broadcast
  suppression regressed after a firewall reset; a Profile-Any allow rule does not restore
  reception, only the Private profile does.
- First synchronized motion capture (`vlp16-imu-move3-2026-12-13`): 38,016 IMU records
  (0 bad, 0 seq gaps) alongside 987 spins across a 68.7° yaw — the IMU's 39.2°/s rotation
  peak and the lidar's tracked yaw cross-validate in one session, and the lidar's ±0.8 m
  Z wobble during rotation (the measured scan-matching weakness) is now paired with the
  inertial truth that the fusion stage needs to correct it.

## [0.4.1] — 2026-12-13

Fusion tooling, phase 1: the offline development loop for IMU-assisted KISS-ICP. The
rig's constants now come from data (`scripts/analyze-imu-sync.ts`), and every capture
taken from now on is re-runnable without the sensor.

### Added

- `scripts/analyze-imu-sync.ts`: yaw-axis (integral excursion — the robust call over
  masked correlation, which locked a spurious axis on the short motion window),
  sign, wall↔device clock lag, gyro bias and the gravity vector from a capture's
  `.imu` sidecar + batch log. Run on the first motion capture: yaw = gyro z,
  correlation 0.411 at −8.76 s, |g| = 9.687 m/s² — and it quantified the fusion
  motivation: KISS-ICP's tracked yaw (+57.8°) diverged from the gyro's integrated
  rotation (−23.9°) during fast mixed motion.
- Raw capture journaling (`src/raw-journal.ts`): every frame a raw connection
  receives is recorded losslessly to `<session>.raw` with its create_session config.
- `scripts/replay-raw-capture.ts`: streams a journal through the raw inlet paced by
  its recorded stamps (speed factor, worker override) — a capture re-runs against
  new odometry/fusion code offline, and this is the basis of capture playback.
  Verified end-to-end: a journaled capture replayed at 20× produces an identical
  session (same batches and points, its own journal and `.imu` sidecar).

## [0.3.1] — 2026-12-11

Walker shell (`SELF_MIN_RANGE_M`): points closer to the batch pose than the shell radius never
fuse — the carrier's body, cables and mount, below the sensor's own reliable minimum range.
Measurement first: the raw capture path already crops them (the clean walk log has zero points
under 1 m — KISS-ICP's `min_range` at work), while the legacy identity-client bench session had
fused 23 M points inside 1 m (15 % of it) as a near-sensor fuzz ball. The shell is opt-in at
fusion, applies identically to live ingest, replay and rebuilds (the log stays lossless), and a
full rebuild of the bench session re-fused its 41,298 batches without the fuzz.

Also answers `docs/observation-filter.md`'s "Next" with data: ring-aware per-voxel opportunities
were built and measured against the fliers acceptance test and **rejected** (worse on both axes
than the chunk-level counter; no band tuning separates a flier from a wall voxel for a moving
sensor). The dynamics signal belongs to the ray-evidence pass, not opportunity counting.
`scripts/measure-filter.ts` measures the filter populations from the `.acc` sidecars.

### Added

- `SELF_MIN_RANGE_M` store option and env: fusion-time, log-lossless walker shell.

### Rejected

- Ring-aware per-voxel opportunities (candidate design, reverted before commit)
  ([`docs/issues/2026_12_11_ring_aware_opportunities_fail_the_fliers_acceptance.md`](docs/issues/2026_12_11_ring_aware_opportunities_fail_the_fliers_acceptance.md)).

## [0.3.0] — 2026-12-11

Raw capture mode: the thin-client architecture (decisions/0010). A capture host now runs one
small forwarder (`npm run forward:vlp16` — bind UDP, stream raw packets over WS) and the server
does the rest: spin assembly (a faithful TS port of the Python `SpinAssembler`), KISS-ICP
odometry in a per-session Python worker, and the same durable batch log + fusion path. Verified
live against the tripod sensor: 75.8 packets per spin (exact revolutions), one ack per spin,
sensor power-cycle transparent mid-capture, and a clean shutdown that drains in-flight spins
before marking the session closed.

### Added

- `create_session.raw_capture` protocol block (sensor type, wire calibration, odometry tuning);
  raw connections reject `pose_update`/`point_batch_header` — the server is the pose producer.
- `src/spin-assembler.ts` — spin assembly with unit tests matching the Python suite's semantics.
- `pcv_kiss_icp/odom_worker.py` — the KISS-ICP worker behind a compact stdin/stdout pipe protocol.
- `src/vlp16-forwarder.ts` — the thin capture-host client.
- `close_session` on raw connections closes authoritatively (drain, then mark closed): the
  forwarder cannot know the final sequence while spins are in the worker round-trip.
- `ODOM_WORKER_PYTHON` env for the worker interpreter; per-session `worker_command` for tests.

### Fixed

- Raw spins were double-acked (the shared accept path already acks); now one ack per spin.
- `child_process.spawn` resolves relative executables against the *child's* cwd — the worker
  command is absolutised first (surfaced live as `spawn ... ENOENT`).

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
