# Dual VLP-16 head — geometry, coverage, and inter-sensor calibration

The handheld rig's print head now carries two VLP-16s mounted ±45° out from the vertical center
line so their scan patterns form an X. This doc records the nominal inter-sensor transform derived
from the head's CAD construction, what the X geometry actually covers, and the plan for
calibrating the real (bolted, printed, slightly misaligned) transform from captured data instead of
trusting the nominal.

Related: [`vlp16-moving-odometry.md`](./vlp16-moving-odometry.md) (single-sensor pipeline this
builds on), [`alignment.md`](./alignment.md) (ICP machinery the calibration reuses),
[`decisions/0010`](./decisions/0010-raw-packet-inlet-with-server-side-odometry.md) (raw-capture
journaling that makes calibration replayable).

## Head geometry (from the CAD construction)

Construction as described (ⓘ per the user's CAD, 2026-12-xx — dimensions are the user's measured
values, not the sensor datasheet): a vertical center line rises from the origin; from its top,
lines descend at 45° on either side — a 2 mm clearance segment, then a 104.5 mm segment (measured
VLP-16 base diameter). The two descending lines form a right angle at the apex; each lidar's mount
face lies in the plane of its line, with the mounting floor raised 5 mm outward from that plane.

Nominal transform (verified — CAD measurements supplied by the user 2026-12-xx, cross-checked
against the VLP-16 manual; symmetric about the center line):

| quantity | value |
|---|---|
| base-plane centre separation (CAD, horizontal along the bisector) | **88.035 mm** (⇒ 62.24 mm per side from the apex) |
| sensor-origin separation (CAD) | **141.351 mm** (⇒ 99.98 mm per side from the apex) |
| VLP-16 base→point-cloud-origin height h | **37.7 mm** (VLP-16 user manual, ch. 9 "Sensor Origin and Frame of Reference": origin is 37.7 mm above the sensor base on the center axis) |
| relative rotation between the two sensor frames | **exactly 90° about the tilt axis** (both mount lines at 45° from the same vertical) |

The CAD numbers close against each other and the manual to 0.04 mm (62.24 + 37.7 = 99.94 vs
99.98 per side), which also confirms the symmetric right-angle-apex model the derivation assumed.

Expressed as the pose of sensor B in sensor A's frame (A = left unit, frame: x forward, y along the
tilt axis, z along the mount line):

```
R_AB = Ry(-90°)                          # exactly 90° about the tilt axis
t_AB = (-99.98, 0, -99.98) mm            # pure bisector offset; |t| = 141.351 mm
```

What the *real* head's deviations from this nominal are:

- the print/bolt misalignment is the thing to calibrate out (expected: small rotations ≲1–2° and
  mm-scale translations);
- the nominal is only an ICP seed — the calibration refines all six DOF from data, so the seed does
  not need to be perfect, and the misalignment is well within any convergence basin.

## What the X actually covers

A VLP-16's pattern is a ±15° elevation band about its spin plane (directions at 75–105° from its
axis). Tilted 45°, each unit's band is a great-circle belt tilted 45° from horizontal: it dips to
−60° elevation on its own outward side, rises to +60° on the opposite side, and crosses horizontal
at the tilt-axis azimuths. The two belts cross at the two azimuths along the tilt axis (the X
crossings), where both units see ±21.3° elevation — doubled point density on what is fore/aft of
the rig.

Consequences worth knowing (derived, verified by computation):

- **Mutual overlap is concentrated fore and aft** (roughly ±75° of azimuth around each tilt-axis
  direction, near-horizontal elevations). That is the geometry the inter-sensor calibration will
  register against — aim those sectors at cluttered walls during a calibration capture.
- **Horizontal blind bands on the flanks**: at the two azimuths in the mount-line plane, neither
  unit sees elevations within roughly ±20–30° of horizontal (A covers [−60,−30], B covers
  [+30,+60] there). A walk that rotates the rig fills this in; a rig swept only around the vertical
  leaves the flanks' eye-level geometry unseen.
- Combined vertical span at any single azimuth never exceeds the two crossing bands — this head
  buys density and the X-crossing overlap, not a wider elevation FOV.

## Calibration plan (data-driven, rides the existing stack)

Status: planned. KISS-ICP itself estimates odometry, not extrinsics — but the two things needed
for extrinsic estimation (per-sensor trajectories and dense per-sensor maps) are exactly what the
current pipeline already produces per session.

Prerequisites:

1. **Dual capture.** Two sensors, two NICs, two subnets on the NUC capture host (as-built and
   verified 2026-12-15):
   - `eno1` → original sensor — also a VLP-16 Lite-A (serial 11506214213574; discovered during
     bring-up — the repo long assumed a plain VLP-16), host `192.168.1.100/24`, sensor at
     `192.168.1.201`, forwarder binds `192.168.1.100:2368`.
   - `enxa0cec812adfa` (Realtek RTL8152 USB 10/100) → VLP-16 Lite-A (serial 11506214240286),
     host `192.168.2.100/24`, sensor re-IP'd to `192.168.2.201`, forwarder binds
     `192.168.2.100:2369`.
   - **Web-API settings need `POST /cgi/save` (data `submit`) to persist** — settings POSTs apply
     to RAM only. `net.addr` does not take effect live on the Lite: it stages for the next reboot,
     so the sequence is POST `setting/net` + POST `setting/host` → `/cgi/save` → power-cycle →
     verify. This retroactively resolves the July `host.addr` revert issue (the save route was
     never tried then). Both sensors' destinations are now flash-committed and verified across power-cycles
     (a 2026-12-15: boots at `192.168.1.201` streaming to `192.168.1.100:2368`; b: boots at
     `192.168.2.201` streaming to `192.168.2.100:2369`) — per-boot re-application is gone.
     `scripts/velodyne-bringup.sh check` verifies both, `save-a` re-applies+commits a if it
     ever needs it.
   - Forwarders keep `--udp-bind-address` as defense-in-depth: a sensor that somehow reverts to
     broadcast is a clean empty channel, not cross-contamination.
   - Two forwarder instances, two session IDs (`<walk>-a` / `<walk>-b`), same walk; the raw-capture
     journal (decisions/0010) makes both replayable. Data rate per VLP-16 is a few Mbit/s — the
     10/100 USB adapter has ~25× headroom; watch the forwarder's drop counters for flake.
2. **Per-sensor factory calibration files.** The repo's `vlp16-calibration.json` is nominal
   vertical angles; each unit has its own factory corrections downloadable from its web UI. Use
   one file per sensor, or the extrinsic estimate absorbs per-laser error it shouldn't.
3. **Two clocks.** The units' top-of-hour µs counters are independent; spin pairing between
   sessions goes by wall-clock arrival (or approximate boundary matching), and the IMU deskew
   offset (if used) is measured per sensor per capture — the constants do not carry over.

Estimation, in order:

1. **Map-to-map ICP (primary).** Replay both sessions through KISS-ICP (per-sensor odometry +
   keyframe maps, the `pcv_align` machinery). Both world frames start at their sensor's initial
   pose, so the map-to-map registration is *exactly* the extrinsic X_AB (no residual initial-pose
   term). Register B's map into A's map with coarse-to-fine point-to-plane ICP seeded with the
   nominal above. The bolt misalignment is far inside the convergence basin; this should converge
   to sub-degree accuracy on a house walk.
2. **Hand-eye cross-check (secondary).** The two trajectories are conjugate by the constant
   extrinsic (relative motions satisfy A = X·B·X⁻¹); solving the AX=XB system from relative-motion
   pairs gives an independent estimate that does not use the overlap geometry at all. Accept the
   result when the two agree within tolerance (≲1° / a few mm); disagreement flags map drift, not
   mount error.
3. **Verification.** Transform B's keyframe map by the estimated X into A's map: no double
   surfaces in the fore/aft overlap sectors; estimated translation within a few mm of the
   141.351 mm
   nominal separation. A quick stationary pre-check also exists: set the rig down, aim a tilt-axis
   sector at a cluttered wall, and register a single spin pair — crude but catches gross errors
   before any walk.

Runtime use after calibration: transform B's spins by X_AB at ingest and run one merged odometry
(2× points per scan in the union; KISS-ICP benefits), or keep per-sensor odometry and fuse with
X_AB at map time. The merged path is simpler and is the recommended default; revisit if the flank
blind bands starve the scan matcher in narrow spaces.

## Single vs dual — configs stay separate

The dual head does not overwrite the single-head workflow: sensor a's stream config is identical
to the historical single-sensor setup (data to `192.168.1.100:2368`, same netplan), so a single-head
capture is still "one forwarder against a". Dual capture is two forwarders with `-a`/`-b` session
IDs over the same walk. This is deliberate — a single-vs-dual comparison (map quality, odometry
stability, point density) is a planned measurement once the extrinsic is calibrated.

## Time sync between the sensors (no PPS available indoors)

Both units report `pps_state: "Absent"` and free-run their top-of-hour µs counters from power-up.
What that does and does not cost:

- **Calibration: unaffected.** Map-to-map registration never compares the two clocks.
- **Merged fusion: needs pairing + per-sensor deskew, not common time.** Each sensor's points are
  deskewed in its own frame against the shared IMU (two clock offsets, each measured per capture
  with the existing cross-correlation tool), producing frozen world snapshots that stitch
  consistently under the constant extrinsic regardless of inter-sensor skew. Spin pairing goes by
  host arrival wall-clock (same kernel clock for both NICs, ms-level). Residual skew at handheld
  speeds: ~5 ms ⇒ ~5 mm apparent displacement — averaged away by registration. A data-driven a↔b
  offset refinement (cross-correlating the two sessions' scan-matcher motion) is a planned
  sidecar addition.
- **Only stereo-velocity fusion needs real sync:** exploiting the 141 mm baseline for
  instantaneous velocity makes skew-induced displacement (v·τ) compete with the signal. Then
  hardware sync is warranted — and it does **not** need GPS indoors: only *common* time matters.
  The rig's ESP32-S3 can drive a shared 1 Hz PPS + GPRMC "GPS simulator" line to both sensors,
  locking both counters to the same second boundary at µs level. ⚠ Verify the Lite-A's PPS/NMEA
  electrical interface (pinout, levels) against the manual before designing the carrier PCB — the
  puck's GPS port is normally fed by a Garmin 18x LVC.

## Future: integration PCB (recorded, not started)

The eventual carrier board houses the BNO085 + ESP32-S3, breaks out sensor power, and collapses
cabling. Options weighed so far (user, 2026-12-15):

| option | shape | note |
|---|---|---|
| 2-port ethernet switch | both lidars on one L2, one ethernet uplink | needs b re-IP'd into a's subnet (trivial now that `/cgi/save` persists settings); one NIC on the host |
| USB hub + 2× USB-ethernet | one USB cable carries both lidar streams + IMU CDC | ~8 Mbit/s total, far under USB 2.0; keeps the two-subnet isolation; "one data cable" goal; the RTL8152 class adapters already proven on the bench |
| separate cables to the computer | current state | fine until the PCB exists |

Leaning USB-hub (one data cable + one power cable back to the computer); the PPS/GPRMC lines from
the sync section would ride the same board. Nothing decided — revisit at PCB design time.

## v2 print

The lip that fixes the bolt alignment is still worth printing overnight, but it is a robustness
improvement, not a blocker: with calibration in place the v1 head is usable now. A closer-to-nominal
mount shrinks the correction the ICP has to find and keeps the seed valid if the head is ever
bumped or rebuilt.

## Calibration sessions — measured findings (2026-12-14)

Three room-walk capture attempts against `pcv_align.dual_calibrate` (rigidity-gated hand-eye
primary, map ICP verification — see its module docstring for the architecture, which these
captures drove):

| capture | channels | rigid windows | M-consistency | verdict |
|---|---|---|---|---|
| walk1 | A deskewed (suspect offset), B raw | ~none | 180°/1.7 m | A's odometry diverged: 174° claimed rotation vs 0.9° real on the same rig; 462 m of phantom path in 101 s. `analyze-imu-sync`: gyro alive (225° integrated yaw), 0.000 correlation with lidar motion — tracking broken, not the IMU |
| walk3 | both raw | 24/268 | 21°/0.9 m | better but starved; tracking bursts on both sides (35° vs 3° windows) |
| walk4 (deliberately slow) | both raw | 125/568 | 28°/0.8 m | pace doubled the clean yield; drift disagreement still ~28° over the walk |

Conclusion: raw KISS-ICP on the dual head at room scale cannot produce calibration-grade
trajectories — the 100 ms spin smear at 1–3 m wall distances breaks tracking in bursts, and the
July single-sensor numbers (Z std 5.82 m raw vs 1.73 m deskewed) said the same thing. The CW
chirality fix (0.9.1) is verified live in all three parsers (dist rebuilt after the fix, worker
runs from repo source) and is mirror-invariant for single-sensor odometry anyway — not a factor.

**Next step — offline deskew reprocessing:** one IMU stream, two sensor clock offsets measured
offline (gyro-vs-scan-matcher cross-correlation per sensor), both raw journals replayed through
deskewed odometry, then recalibrate. Walk1's raw + `.imu` journals are the development dataset.
Production fixes this implies: (a) the CDC-reopen deskew-offset invalidation for A's live path
(the measure tool → forwarder reopen sequence resets the ESP32 clock base), (b) B's live deskew
from the same IMU server-side (the worker has both the IMU records and B's offset available in
the raw-capture pipeline).

## Why slow walking didn't fix it (measured, 2026-12-14)

The "walk slower" theory is wrong, and the automotive comparison clarifies why: scan matching
doesn't care about translation speed (a car at 45 mph has yaw rates of a few deg/s and glass-smooth
motion), it cares about *angular rate over the 100 ms spin*. A handheld rig's wrist-level
30–100°/s turns smear each scan by 3–10° at 1–2 m room ranges — tens of cm of intra-scan
distortion. Deskew removes exactly this, and the July A/B on the same sensor family measured it:
raw house walk Z std 5.82 m / 2.85× yaw inflation vs 1.73 m / clean with deskew. Raw handheld
needs deskew; pacing cannot substitute.

Additional measured findings from the walk4 batches:

- **walk1's deskew was invalid** — the measure-tool → forwarder sequence reopens `/dev/ttyACM0`,
  resetting the ESP32 clock base (the recorded CDC-reopen gotcha), so the offset measured
  immediately before was already dead when the forwarder applied it. `analyze-imu-sync`: gyro
  alive (225° integrated yaw) but 0.000 correlation with lidar motion at any lag. A wrong-offset
  deskewed channel is worse than raw — explains walk1's A being the worst diverger.
- **The dual head shadows its own sensors**: a 60° rigid dead azimuth sector (zero points across
  parked and walked batches, e.g. A's 240–300°) — mount, cable bundle, or forearm near the handle
  blocking the belt — and 73–77% of returns under 1.5 m vs 50% on the July single head. Narrows
  the matching margin; not the primary breaker. Candidate v2 print change: move the handle/grip
  out of the belt's dip, or accept the sector and note it.

## Status (2026-12-14, end of session)

Sensors powered down pending connectors + integration PCB — the two-box-plus-battery handheld
cable situation rules out live house walks until the hardware catches up. All remaining software
work is replay-based (the journals are lossless): no captures are needed to finish the extrinsic
calibration or build the merged-cloud runtime.

## IMU journal corruption root-caused and fixed (2026-12-15)

The "no captures needed" claim above has one casualty: **walk1's `.imu` sidecar is unusable**
(452 rec/s emitted by the device vs ~57 valid records/s in the journal, 55% of the sidecar
structurally corrupt, 100+ phantom clock resets). Walks 3/4 have no IMU at all. So offline
deskew reprocessing of walk1 — the calibration development dataset — is blocked until a
recapture; the merged-cloud runtime work (tagged B packets, `--imu-journal` injection,
frozen-X_AB fusion pre-pipeline) is still fully replay-based.

Root cause (measured, then fixed — full write-up in
`docs/issues/2026_12_15_imu_framer_sync_once_text_corruption.md`): the CDC port carries BLE
`PCVEVT`/`PCVSRC` text lines interleaved with the 20-byte binary records; the forwarder's IMU
reader framed records once at port open and never validated, so the first text line shifted the
phase permanently and everything after it was garbage. The 10s live capture (`/tmp/imu-live.bin`,
3935 records, 0 text) proved the device and link healthy.

Fix: `ImuRecordFramer` (`src/imu-framer.ts`, forwarder rewired to it) — phase-scan sync,
validate-while-forwarding, slide-don't-drop resync, gap-tolerant seq continuity (live deltas are
+1 for 92% but 2–8 occur legitimately; strict +1 rejected 8% of valid records). Verified against
the real live capture with six spliced text lines: **3935/3935 records recovered, byte-identical
to the pristine stream — text insertion costs zero records**. The next capture with this framer
will have a clean IMU journal; the calibration recapture (per-boot deskew offset measured after
the forwarder opens the port) then unblocks the hand-eye calibration path.

## Merged-cloud pre-pipeline: built and measured (2026-12-15, replay-based)

`scripts/replay-merged-dual.ts` implements the frozen-extrinsic fusion offline, replayable from
the existing journals (no sensors needed): both journals' spins assembled independently, paired
by wall clock, B's points transformed into A's frame with the frozen X_AB
(`src/dual-head-extrinsics.ts` — CAD nominal in code, calibrated replacement via
`--extrinsic-json`), ONE odometry worker over each merged cloud, and the fused batches + poses
published through the standard durable ingest path (the session is stored/viewable like any
other). `--trajectory-out` dumps the trajectory for calibration analysis.

Two replay-only traps found and fixed on the walk4 data:

- **Per-journal-relative windows starve the pairing**: the two forwarders boot at different wall
  times (walk4: B's journal starts 22.8 s after A's), so skip/max windows are ABSOLUTE wall time
  derived from A's first frame.
- **Arrival bursts corrupt the wall-interval estimates**: the journal's wall stamps are receive
  times, and buffering flushed three whole B spins within 2 ms (true period 100 ms) — the naive
  `[arrival − duration, arrival]` interval is shifted late by whole spin periods for every spin
  but the last in a burst, making 28% of B's spins unmatchable. The spin list is burst-grouped
  (gaps < 20 ms) and earlier spins are pushed back by their SENSOR-clock separation from the
  burst's anchor, reconstructing the true intervals. Pairing went 214/298 → 296/298.
- **The publisher owns its sequence space**: taking the sequence counter from point-batch acks
  rewinds it while acks lag in-flight sends ("Expected sequence 159, received 150"); the merged
  publisher keeps a monotonic local counter, and a full drain waits for the server's acks before
  close (a 500 ms close dropped 75% of the batches in flight).

Walk4, 30 s window (skip 30), raw (no deskew — walks 3/4 have no IMU), same KISS-ICP worker:

| run | spins | path | net | rotation |
|---|---|---|---|---|
| single-A | 298 | 1.58 m | 0.33 m | 38.2° |
| single-B | 297 | 1.03 m | 0.01 m | 24.7° |
| merged (nominal X_AB) | 296 dual + 2 A-only | 0.50 m | 0.00 m | 20.0° |

The merged numbers are NOT claimed as better tracking yet — the nominal X_AB is the CAD seed,
and the singles' disagreement (1.58 vs 1.03 m) confirms raw room-scale tracking itself is the
bursty stage (documented above). What is established: the fusion stage works mechanically
(99% pairing, B ≈ 49% of the merged points, complete session persistence, no phantom paths),
and the merged path is where the calibrated extrinsic slots in. The end-to-end regression
(`test/merged-dual-replay.test.ts`) runs this on the walk4 journals and asserts usable output:
≥90% dual-fused spins, complete batch storage, and room-scale physics sanity.

**Merged-pipeline deskew — built (2026-12-15, 0.9.18), validation pending the recapture.**
`replay-merged-dual.ts --imu-journal <A's .raw> --deskew-offset-a-us <µs> --deskew-offset-b-us <µs>`:
the IMU records come from A's tagged journal frames (paced with the spins so the worker's gyro
buffer keeps coverage), each sensor's cloud is deskewed IN ITS OWN FRAME against that one gyro
stream with its own clock offset (the worker grew a deskew-only request with a per-call
`offset_us` override — `deskew.py`), then B's deskewed cloud is transformed by the frozen X_AB
(composition is correct: deskew keeps points in B's spin-START frame), and the merged cloud is
registered with KISS-ICP's internal deskew disabled (init `no_deskew`) — no double correction.
Verified: unit test against the real worker (`test/deskew-worker.test.ts`: constant-rate rotation
matches hand-computed angles, the per-call offset override maps shifted windows, uncovered
windows fall back to raw), and the full pipeline runs end-to-end on walk1 (deskew A 40/288 —
the corrupt walk1 gyro mostly fails coverage as expected; B 0/286 with a placeholder offset —
honest fallbacks, garbage in raw out). Real-data validation waits on the calibration recapture;
the raw (no-IMU) path is regression-identical to the pre-change numbers.

Still pending for the merged pipeline: the calibrated X_AB to replace the nominal seed, and the
recapture's measured per-sensor offsets to feed the flags above.
