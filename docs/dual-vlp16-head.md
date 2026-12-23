# Dual VLP-16 head — geometry, coverage, and inter-sensor calibration

The handheld rig's print head now carries two VLP-16s mounted ±45° out from the vertical center
line so their scan patterns form an X. This doc records the transform between the two sensors (CAD
nominal and measured), how the IMU sits relative to them, what the X geometry covers, and how the
two streams are merged.

Related: [`vlp16-moving-odometry.md`](./vlp16-moving-odometry.md) (single-sensor pipeline this
builds on), [`alignment.md`](./alignment.md) (ICP machinery the calibration reuses),
[`decisions/0010`](./decisions/0010-raw-packet-inlet-with-server-side-odometry.md) (raw-capture
journaling that makes calibration replayable).

## Head geometry (from the CAD construction)

**A is the right-hand sensor, B the left**, as seen by the person carrying the rig (stated by the user 2026-12-23; the
recordings agree: on `walk-2026-12-20-221715` the rig moves along the IMU's +x, and B is on its +y side of A). In the IMU's
axes x is forward, y left, z up. A records on port 8080.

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

Pose of sensor B in sensor A's frame (`p_A = R_AB · p_B + t_AB`; sensor frame as the
`SpinAssembler` builds it: x = r·cos(azimuth), y = −r·sin(azimuth), z = spin axis, out of the base):

```
              rotation                                   translation (mm)
nominal       Rx(-90°)                                   (0, +99.98, -99.98)
measured      xyzw (-0.70529, -0.01009, -0.00072, 0.70884)  (-2.2, +113.9, -103.9)
```

The hinge the two units tilt about is each sensor's **x** axis. The CAD numbers do not say that: they
are the same for a head with the sensors turned 90° in their mounts, whose hinge is y. Recorded data
decides it (verified, walk 4 at 110 s: the two lidars agree on 77% of shared directions with the
measured transform, 72% with the nominal, 8% with a y hinge). The code had the y hinge until
2026-12-16: [`issues/2026_12_16_dual_head_wrong_hinge_axis.md`](./issues/2026_12_16_dual_head_wrong_hinge_axis.md).

Both sensors are Puck LITEs (user, 2026-12-23). The VLP-16 manual gives them the same origin height, beam angles and height
corrections as the standard VLP-16.

**The measured position is longer than the CAD's, and the CAD is probably right** ("Two calibrations", below). Refits on 2026-12-23 from parked stretches of
five recordings: about 105 to 116 mm sideways and 101 to 108 mm down on the well-conditioned ones, against 99.98. The base-plane centre separation
measured on the real head would settle it: 88.0 mm in the CAD.


The measured transform is the mean of 7 fits over the four 2026-12-14 room walks, which agree to
0.35° and 3.4 mm. Both live in `src/dual-head-extrinsics.ts`; the replay uses the measured one. Refit
after anything on the head is unbolted.

## Two calibrations

`src/head-calibration.ts` has them by name. The recordings are the same for both, so any walk can be mapped with either:

| | lasers | alignment | maps |
|---|---|---|---|
| `plain` (default) | all fire from the sensor's origin | measured, above | `<walk>-joined`, `<walk>-rko` |
| `heights` | Velodyne's height for each: +11.2 mm for the −15° laser to −11.2 mm for the +15° one (manual, table 9-1: "apply for greatest accuracy") | the same | `<walk>-joined-heights`, `<walk>-rko-heights` |

```bash
join-walk --calibration heights 2217
rko-walk --calibration heights 2217
```

`live-join` takes it too (its map keeps the name; the log says which). To change the default: `DEFAULT_CALIBRATION`. Not covered: the maps a
server makes by itself from one lidar are always plain.

Wall thickness, mm, matched at 0.10 m (2026-12-23):

| | house, RKO | room, KISS | room, RKO | walk1, KISS | walk1, RKO | mean |
|---|---|---|---|---|---|---|
| `plain` | 11.3 | 11.6 | 11.4 | 11.3 | 11.6 | 11.4 |
| **`heights`** | 10.8 | 11.4 | 11.8 | 9.8 | 11.3 | **11.0** |
| heights, CAD position, fitted rotation | 10.9 | 10.5 | 11.6 | 11.4 | 12.4 | 11.4 |
| heights, CAD position, hinge at 90°, fitted tilts | 10.6 | 11.1 | 11.6 | 11.4 | 12.7 | 11.5 |
| plain, CAD position, hinge at 90°, fitted tilts | 11.1 | 11.5 | 11.4 | 11.1 | 11.5 | 11.3 |

Half a millimetre between best and worst: the alignment cannot be chosen by this, so `heights` changes one thing only.

**What a walk can tell about the alignment** (`scripts/fit-head.ts`, on the house walk and `dual-room-walk`; the other
walks of 14 December have no IMU, and the two short ones of 20 December hardly move):

- B's turn about A's y and z: −0.8 to −1.0° and +0.9 to +1.2° from the CAD, the same in both walks and with both laser tables. So
  the sensors really sit about a degree askew.
- The hinge angle: loose. Quarters of one walk differ by 0.8 to 2.8°. On average 90.1° with `plain`, 91.0° with `heights`.
- B's position along y and z: not at all. The lidars share the walls ahead and behind, and hardly any floor, ceiling or side
  wall. Fitted anyway, the height between them slid by 50 mm or more from the first quarter of the house walk to the last. The 3.4 mm the 7
  original fits agreed to says they saw the same room, not that they are right. The tool therefore takes the position from the CAD.

After changing the mounts, record a walk with the IMU and run the tool; a tilt that moved shows there. To see the position, both
lidars need floor and ceiling in common: tip the rig well forward and back while standing still. ⚠ not tried.

## IMU mount

The BNO085 sits level on the head while each lidar leans 45°, so gyro and accelerometer readings must
be rotated into a lidar's axes before they can correct its points (`v_lidar = R · v_imu`):

| rotation | value (xyzw) | status |
|---|---|---|
| A ← IMU | `Rx(-45°)` = `-0.382683, 0, 0, 0.923880` | tilt verified against gravity on walk 1 (fits within 2°); heading on the plate within about ±10° of square |
| B ← IMU | `R_AB⁻¹ · (A ← IMU)` | derived, `bFromImu()` |

Pass it as `--lidar-from-imu-xyzw` to the forwarder; the merged replay applies both by itself. A
single upright lidar has no tilt and needs no mount.

With gravity levelling on, the odometry worker first turns the cloud into the IMU's axes, so a tilted
lidar starts, levels and tracks exactly like an upright one (verified on synthetic data,
`test_tilted_lidar_tracks_like_an_upright_one`; ⚠ unverified on a real dual-head capture with levelling).

Effect on walk 1 (verified; share of shared directions where the two lidars agree on range, 1,512
spin pairs, by how fast the rig was turning):

| deskew | under 10°/s | 10–25°/s | over 25°/s |
|---|---|---|---|
| none | 0.802 | 0.778 | 0.682 |
| IMU axes taken as lidar axes (before 2026-12-16) | 0.803 | 0.777 | 0.643 |
| with the mount | 0.804 | 0.823 | **0.838** |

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

## Capture setup

- **Dual capture.** Two sensors, two NICs, two subnets on the NUC capture host (as-built and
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
- **Per-sensor factory calibration files.** The repo's `vlp16-calibration.json` is nominal
   vertical angles; each unit has its own factory corrections downloadable from its web UI. Use
   one file per sensor, or the extrinsic estimate absorbs per-laser error it shouldn't.
- **Two clocks.** The units' top-of-hour µs counters are independent. The merged replay
   works out the difference between them from the two recordings and pairs spins by it; the IMU deskew
   offset (if used) is measured per sensor per capture — the constants do not carry over.

Runtime: B's spins are transformed by the measured X_AB and one odometry runs over the merged cloud
(`scripts/replay-merged-dual.ts` after a walk, `src/live-join.ts` during one). **The 5070 does not have the
live one yet** (2026-12-21): there each lidar still goes through its own odometry and gives its own map, on
ports 8080 and 8081. B's has no IMU behind it and can come apart (walk-2026-12-20-221715); the recording is
good all the same.

## The live joined map

`src/live-join.ts` makes one map of both lidars while they record. Built and tested on the desktop on
2026-12-21 with replayed recordings, and replayed to the 5070 at real speed on 2026-12-23 (below).
⚠ unverified: a live capture.

- The two servers run with `RAW_ODOMETRY=off`, so they only record. The joiner follows both `.raw` files as
  they grow and never writes to them. Whatever happens to it, the recordings are complete, and `join-walk`
  makes the full map from them.
- It pairs the spins, corrects both clouds with the gyro, joins them with the fixed alignment and runs one
  odometry. That code (`src/dual-head-join.ts`) is the same as for the join after a walk.
- The map is the session `<walk>-joined-live` on port 8080, with every fifth point. The viewer goes there by
  itself when the opened recording has no map of its own, which is what the phone's link opens.
- For the first 3 s only A is in it, until B's clock is matched. The same after B restarts, or when B
  is silent for 1.5 s.
- It leaves no pair out: when it falls behind, the map comes later. The two tables below are from before 2026-12-23, when it
  skipped pairs to catch up.
- It needs the IMU in A's recording. Without it, or once A restarts, there is no live map for that walk.

Replayed `walk-2026-12-20-221715` (262 s, 2,618 spins), compared with the full join afterwards:

| | spins left out | heading | start to end | cells per 1,000 points |
|---|---|---|---|---|
| join after the walk | 0 | −722.8° | 0.22 m | 31.1 |
| live, desktop, real speed | 6 | −724.3° | 0.23 m | 30.5 |
| live, desktop on 4 cores at 3.7x speed | 731 | −725.0° | 0.24 m | 39.9 (fewer spins, so not comparable) |

At real speed the map was 0.1 s behind. The last row stands in for the 5070, whose CPU took 3.5 to 3.9 times
as long for the same steps. That run shared the desktop with other work; three runs over the first 75 s on a
quiet one left out 8 to 13%.

**On the 5070** (2026-12-23, the same walk sent from the laptop at real speed for its full length, spare ports):

| matching voxels | viewer | spins left out | behind, at the end | heading |
|---|---|---|---|---|
| 0.25 m (default) | no | 7 | 0.1 s | −716.4° |
| 0.25 m | no | 4 | 0.1 s | −717.6° |
| 0.25 m | yes | 9 | 1.0 s | −715.2° |
| 0.10 m | no | 1,077 | 1.5 s | −723.5° |
| 0.10 m | yes | 1,276 | 29 s | −723.5° |

At 0.25 m it keeps up. At 0.10 m it does not. But all three maps at 0.25 m turned 5 to 8° less than the join afterwards
(−722.8°), and the one that could be scored ended 0.70 m off, against 0.02 m. Good enough to see where you have been, not
to measure in.

⚠ hypothesis: the missing spins. Leaving 5 of the 2,618 out of the join afterwards did the same in one of two tries at
each voxel size (0.25 m: 35 cm, −716.8°; 0.10 m: 19 cm, −719.1°). Against it: live, most were left out in the first
seconds, while the rig was parked. Not the cause: the operator, whom the live join leaves in (the join afterwards closes to 0.8 cm with
the body in), and lidar B coming in late (3.0 cm).

**Switching it on** (⚠ not done yet), in the clone on the 5070 after `git pull && npm run build`:

```bash
sudo cp deploy/pcv-live-join.service /etc/systemd/system/
sudo install -D -m 644 deploy/pcv-server-record-only.conf /etc/systemd/system/pcv-server@.service.d/record-only.conf
sudo systemctl daemon-reload
sudo systemctl restart pcv-server@8080 pcv-server@8081
sudo systemctl enable --now pcv-live-join
```

Back to two maps: remove `record-only.conf`, `sudo systemctl disable --now pcv-live-join`, then the
`daemon-reload` and `restart` lines again.

## Single vs dual — configs stay separate

The dual head does not overwrite the single-head workflow: sensor a's stream config is identical
to the historical single-sensor setup (data to `192.168.1.100:2368`, same netplan), so a single-head
capture is still "one forwarder against a". Dual capture is two forwarders with `-a`/`-b` session
IDs over the same walk. This is deliberate — a single-vs-dual comparison (map quality, odometry
stability, point density) is planned.

## Time sync between the sensors (no PPS available indoors)

Both units report `pps_state: "Absent"` and free-run their top-of-hour µs counters from power-up.
What that does and does not cost:

- **Calibration: unaffected.** Map-to-map registration never compares the two clocks.
- **Merged fusion: needs pairing + per-sensor deskew, not common time.** Each sensor's points are
  deskewed in its own frame against the shared IMU (two clock offsets, each measured per capture
  with the existing cross-correlation tool), producing frozen world snapshots that stitch
  consistently under the constant extrinsic regardless of inter-sensor skew. Spins are
  paired on the lidars' own clocks (see "Pairing the spins"). On the four recorded walks the two
  lidars turned in step, so paired spins start within 5.5 ms of each other: about 5 mm at 1 m/s. They
  are not synchronised: on walk-2026-12-20-221715 the pairs start 50-54 ms apart, half a spin. The
  rotation in between is corrected (both clouds go to the start of the earlier spin). The distance walked
  in between, 5 cm at 1 m/s, is not.
- **Only stereo-velocity fusion needs real sync:** exploiting the 141 mm baseline for
  instantaneous velocity makes skew-induced displacement (v·τ) compete with the signal. Then
  hardware sync is warranted — and it does **not** need GPS indoors: only *common* time matters.
  The rig's ESP32-S3 can drive a shared 1 Hz PPS + GPRMC "GPS simulator" line to both sensors,
  locking both counters to the same second boundary at µs level. ⚠ Verify the Lite-A's PPS/NMEA
  electrical interface (pinout, levels) against the manual before designing the carrier PCB — the
  puck's GPS port is normally fed by a Garmin 18x LVC.

## Integration PCB

`hardware/carrier_v1/` holds a first design: one USB-C cable for power, one for data, with a USB hub,
two USB-Ethernet bridges, the ESP32-S3 and an IMU on board. **Do not order it as is** — the known
defects are listed in its [README](../hardware/carrier_v1/README.md).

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

Conclusion: hand-eye calibration needs two good trajectories, and raw KISS-ICP on the dual head at
room scale does not produce them: the 100 ms spin smear at 1–3 m wall distances breaks tracking in
bursts. The extrinsic in use comes from fitting the two lidars' ranges to each other directly (see
"Head geometry"), which needs no odometry. `dual_calibrate` seeds its map-ICP check with the nominal,
which had the wrong hinge axis during these runs; the corrected version passes its synthetic self-test
and has not been re-run on the walks (⚠ unverified).

Walk 1's zero gyro correlation was the damaged journal, not the sensor or the offset (see "Which walks
have IMU data"): on the recovered records the gyro follows A's scan matching on every axis
(correlation 0.69–0.91, spin to spin).

## Why slow walking didn't fix it (measured, 2026-12-14)

The "walk slower" theory is wrong, and the automotive comparison clarifies why: scan matching
doesn't care about translation speed (a car at 45 mph has yaw rates of a few deg/s and glass-smooth
motion), it cares about *angular rate over the 100 ms spin*. A handheld rig's wrist-level
30–100°/s turns smear each scan by 3–10° at 1–2 m room ranges — tens of cm of intra-scan
distortion. Deskew removes exactly this, and the July A/B on the same sensor family measured it:
raw house walk Z std 5.82 m / 2.85× yaw inflation vs 1.73 m / clean with deskew. Raw handheld
needs deskew; pacing cannot substitute.

Returns are also close: 73–77% under 1.5 m on the dual head vs 50% on the July single head, which
narrows the matching margin. The head does not block its own view: while walking, every
azimuth/beam cell returns points (verified on the recorded walks). Blank sectors appear
only while the rig is parked, so they come from where it was set down.

## Which walks have IMU data

| capture | IMU | usable for |
|---|---|---|
| walk 1 | yes, after re-framing: 105,680 records, longest gyro gap 116 ms | deskew; both lidars run from 137 s on |
| walks 3, 4 | none | extrinsic, raw merging |

Walk 1's journal was written by a reader that lost the record boundaries
([issue](./issues/2026_12_15_imu_framer_sync_once_text_corruption.md)), but the bytes are all there
and `ImuRecordFramer` recovers them; the merged replay does this on load. Clock offsets measured from
the recovered records: A −147,711,114 µs, B −811,260,715 µs. The forwarder's recorded offset for A is
1.2 ms from that, so it was right at capture time.

## Merged-cloud pre-pipeline: built and measured (2026-12-15, replay-based)

`scripts/replay-merged-dual.ts` implements the frozen-extrinsic fusion offline, replayable from
the existing journals (no sensors needed): both journals' spins assembled independently, paired
by the lidars' clocks, B's points transformed into A's frame with the frozen X_AB
(`src/dual-head-extrinsics.ts` — the measured transform, or another via `--extrinsic-json`), ONE odometry worker over each merged cloud, and the fused batches + poses
published through the standard durable ingest path (the session is stored/viewable like any
other). `--trajectory-out` dumps the trajectory for calibration analysis.

Replay-only traps found and fixed on the walk4 data:

- **Per-journal-relative windows starve the pairing**: the two forwarders boot at different wall
  times (walk4: B's journal starts 22.8 s after A's), so skip/max windows are ABSOLUTE wall time
  derived from A's first frame.
- **The journal's wall stamps are arrival times**, up to 3 s late and bunched into bursts (three whole
  B spins within 2 ms). They pick the replay window and pace the gyro feed, nothing finer; see
  "Pairing the spins".
- **The publisher owns its sequence space**: taking the sequence counter from point-batch acks
  rewinds it while acks lag in-flight sends ("Expected sequence 159, received 150"); the merged
  publisher keeps a monotonic local counter, and a full drain waits for the server's acks before
  close (a 500 ms close dropped 75% of the batches in flight).

Raw odometry over the part of each walk where both lidars ran (verified, with the arrival-time pairing
used until 0.9.20):

| walk | spins | path: y hinge / nominal / measured | net: y hinge / nominal / measured |
|---|---|---|---|
| walk 1 | 1,624 | 32.6 / 39.2 / 33.8 m | 0.53 / 0.19 / 0.38 m |
| walk 3 | 1,183 | 17.2 / 13.8 / 14.1 m | 0.24 / 0.15 / 0.16 m |
| walk 4 | 1,770 | 29.3 / 26.7 / 27.7 m | 0.67 / 0.06 / 0.05 m |

**Do not tune on path or net displacement from these walks.** Both swing on tiny input changes: starting
walk 1 one second earlier gives 24.5 m instead of 33.8 m. Use the two-lidar agreement, which is stable
and does not involve odometry.

`test/merged-dual-replay.test.ts` replays walk 4 end to end and asserts ≥90% dual-fused spins,
complete batch storage and room-scale motion; `test/dual-head-extrinsics.test.ts` checks that the two
lidars agree under the measured transform and not under a y hinge.

### Per-sensor deskew

On by default when A's recording has the IMU; `--imu off` turns it off. Each cloud is deskewed in its own
frame from the one gyro stream, with its own clock offset and IMU mount, to the moment the earlier spin of
the pair began. Then B is moved into A's frame and the merged cloud is registered with KISS-ICP's internal
deskew off, starting from the gyro's rotation since the last spin. The map comes out in the IMU's level axes.
A's offset is the one in its recording, and B's is A's minus the difference between the lidars' clocks;
`--deskew-offset-a-us` and `--deskew-offset-b-us` override them. The gyro feed runs 5 s ahead of the spins:
the record covering a spin's end arrives up to 1.2 s late, and without the lead only 834 of walk 1's 3,002
spins were deskewed at all.

Until 2026-12-20 the gyro was used for the deskew only, and each cloud was corrected to the start of its own
spin. walk-2026-12-20-221715 (262 s through a house, back to the room it started in), all 2,618 spins with
both lidars (verified):

| | heading, gyro alone -739° | start to end | 5 cm cells per 1,000 points |
|---|---|---|---|
| A alone, live on the 5070, 98 spins dropped | -675° | 1.34 m | 40.0 |
| A alone, rebuilt from its raw recording, no drops | -682° | 1.86 m | 33.0 |
| joined, deskew only (before) | -660° | 2.92 m | 43.3 |
| + both to the common start | -675° | 2.38 m | 40.4 |
| + gyro between spins, each spin levelled | -723° | 0.23 m | 53.3 |
| **+ gyro between spins, not levelled (now)** | -723° | 0.22 m | **31.1** |

The rig was really put down 0.22 m from where it started, measured on 2026-12-22 by matching the last spins
straight onto the first ([`rko-lio.md`](rko-lio.md)). So "start to end" is best near 0.22 m, not near zero.

Fewer cells is a sharper map. The joined map is only slightly sharper than a complete A alone; what it gains is
the shape: it closes on the room it started in, where A alone still draws that room at more than one angle. Without the gyro between spins the first room is drawn twice at an angle.
Levelling every spin gives the right shape with blurred walls, so the merged run does not do it. A's live map
still does; whether it would be better without is not tested.

The table below is from before that change, with the gyro used for the deskew only.

Walk 1 from 137 s, 1,634 spins (verified):

| deskew | spins paired by | path | net | median error vs gyro, over 25°/s |
|---|---|---|---|---|
| none | arrival | 24.5 m | 0.43 m | 1.27° |
| no mount | arrival | 18.6 m | 0.38 m | 0.79° |
| mount | arrival | 20.1 m | 0.08 m | **0.60°** |
| none | sensor clock | 22.9 m | 0.41 m | 1.21° |
| no mount | sensor clock | 17.9 m | 0.05 m | 0.71° |
| mount | sensor clock | 19.4 m | 0.07 m | **0.57°** |

Deskew helps either way, and with the mount the fast turns follow the gyro best. The error column uses
the mount to compare axes; the two-lidar agreement under "IMU mount" is the independent check.

### Pairing the spins

`lidarClockOffset` takes the newest packet from each lidar at every moment both are delivering, and the
median difference of their timestamps. Delivery delays hit both streams nearly alike, so they cancel.
On walk 1 the result is 0.1 ms from the offset measured through the gyro (663,549,601 µs), and any 20 s
of any walk gives the same value within 1.3 ms. `pairSpins` then joins each A spin to the B spin that
started closest to it, at most 0.6 of a spin away; further than that the partner is missing and the A
spin goes in alone.

Until 0.9.20 spins were paired by arrival time, which joined the wrong ones whenever a stream stalled
(verified, all four walks, the part where both lidars ran):

| walk | A spins | arrival: wrong partner | arrival: no partner | clocks: no partner | starts apart | agreement where the partner changed |
|---|---|---|---|---|---|---|
| 1 | 1,641 | 88 | 34 | 0 | ≤ 4.9 ms | 72.7% → 78.8% |
| 2 | 3,316 | 225 | 46 | 0 | ≤ 3.2 ms | 80.1% → 80.2% |
| 3 | 1,204 | 50 | 12 | 0 | ≤ 5.5 ms | 76.8% → 82.1% |
| 4 | 1,779 | 116 | 19 | 0 | ≤ 4.2 ms | 79.9% → 79.9% |

Agreement is the share of B's ranges that match A's in the same direction. It does not use the clocks, so
it is an independent check. A wrong partner only shows while the rig turns. Where it turned faster than
10°/s, agreement goes from 61% to 78% on walk 1 (31 spins) and from 74% to 86% on walk 3 (15); on walks 2
and 4 the rig was nearly still in 324 of the 341 changed spins, and nothing changes there.

Tracking gains a little: on walk 1 the median error against the gyro over 25°/s goes from 0.56° to 0.54°
with deskew. Path and net displacement still say nothing: walk 2 without a gyro ends 0.19–1.75 m from its
start with the old pairing and 0.25–1.83 m with the new one, depending on which of six seconds the replay
starts at.

The replay stops with an error if a lidar restarted inside the window, since its clock then has no single
offset (replay each side separately), or if the recordings overlap for less than 10 s.
