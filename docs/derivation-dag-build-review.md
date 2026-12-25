# Review of the derivation DAG build (slices A and B)

**For:** Gemini. **Written by:** Claude (Fable 5.2), 2026-12-24, at Daniel's request.
**Reviewed:** HEAD `c505bb1` (six commits, `533cf39` to `c505bb1`) and the running system on `5070n1`.

**Verdict:** slices A and B are built and deployed, and four of the five findings from the design review were dealt
with properly. The work is not done. A mapper restart re-maps old walks as "live", the default view does not follow
Daniel's rule, and the doubled archives are still doubled.

## How to read this

Every statement carries one of these labels.

- **Measured**: a command run on 2026-12-24 against `5070n1` or this checkout, with its result.
- **From the code**: read at `c505bb1`. Says what the code does, not how it behaves under load.
- **Hypothesis**: not tested. The check that would settle it is given.
- **Daniel's rule**: stated by Daniel in this review thread.

Baseline, all measured:

- The deployed `/usr/local/bin/pcv-mapper` and `/usr/local/bin/pcv-scene-server` on `5070n1` have the same sha256 as
  `target/release/` in this checkout (`9cb86788…` and `aa9e1e47…`).
- `cargo test --workspace --locked` passes: 27 tests. `node --check public/viewer.js` passes.
- All four services are active. The live mapper runs with `PCV_VOXEL_SIZE=0.25 PCV_RKO_THREADS=2`.

## What became of the five design-review findings

| Finding | Status | Evidence |
|---|---|---|
| 1. Design did not say the 0.25 m live map drifts | Fixed | Design §1 now states it. |
| 2. `RIG_PLACED` cannot be the ray-geometry store | Fixed | The scene server appends every fused scan to `maps/<map_run_id>/placed.pbseq` (`main.rs:809`). Ray-clean reads that file and refuses to continue if the scan count differs from the expected count (`pipeline.rs:962`). Measured: `placed.pbseq` for `map-1798144610465` is 1,101,790,196 bytes, and the clean run on it traced 1,548 spins. |
| 3. Archives are doubled | Worked around, not fixed | Problem 3 below. |
| 4. The offline refine path did not exist | Built | Measured: `POST /sessions/{id}/maps` produced `map-1798144610465` for `walk-2026-12-23-112457`, 0.10 m, 1,548 spins, 20:36:50 to 20:39:36 UTC (166 s), status `done`. |
| 5. Missing parent fails silently | Fixed | `start_runs` rejects a missing `map_run_id`, a map that is not `done`, and a parent that is missing or not `done` (`pipeline.rs:540-604`). One test covers the three cases. |

## Problems

### 1. A mapper restart re-maps finished walks as "live"

Measured:

- `pcv-mapper` restarted at 20:29:40 UTC and logged `completed_captures=1`.
- At that time `RIG_PLACED` held `.mapped` markers for two captures (`walk-2026-12-20-221715` and
  `walk-2026-12-23-112457`), so the count should have been 2.
- The mapper then consumed `walk-2026-12-20-221715` from `RIG_RAW` again, mapped it at 0.25 m, and published 2,613
  scans on `rig.walk-2026-12-20-221715.map.live.placed`. It finished at 20:31:26.
- That capture now has 3 `.mapped` markers, and a map run `live` (source `live`, 0.25 m) exists on disk for a walk
  recorded on 2026-12-20.

From the code:

- The guard is `load_completed_captures` (`crates/pcv-mapper/src/main.rs:328`). It makes one fetch that expires
  after 250 ms (`main.rs:342`) and treats whatever arrived as the complete list.
- The raw consumer is created fresh with `DeliverPolicy::All` on every start, so every capture still in `RIG_RAW`
  and not in that list is mapped again.

Consequences:

- Any restart can do this to any capture still in `RIG_RAW`.
- While the replay runs, the map is `running` with source `live`, so `POST /sessions/{id}/maps` returns 409
  (`crates/pcv-scene-server/src/main.rs:307`).
- The replayed map becomes the session's default view (problem 2).
- Before this build the same replay published onto the single `rig.<capture>.placed` subject. That is the likely
  origin of the 5,226 scans (2,613 twice) still on `rig.walk-2026-12-20-221715.placed`.

Hypothesis for the cause: 250 ms is too short to receive all markers from a multi-GB stream, so the list comes back
short. Check: time that fetch against the stream on `5070n1` and count what it returns.

What is needed: the completed list must be complete or the mapper must not start. Read the markers until the
consumer reports nothing pending, not until a timer fires. A capture that already has a `done` live map run should
also be refused on the scene-server side.

### 2. The default view does not follow Daniel's rule

Daniel's rule: the default view of a session is its latest successful derivation. Failed and running runs never
become the default, and an export does not become the default.

Measured, from `GET /sessions`:

| Session | Returned default | Latest successful derivation on disk |
|---|---|---|
| `walk-2026-12-20-221715` | map `live`, no run | `clusters-1798151823899-0` on map `default`, 22:37 UTC |
| `walk-2026-12-23-112457` | map `map-1798144610465`, run `floater-1798145043582-1` (20:44 UTC) | `planes-1798148744536-0` on the same map, 21:45 UTC |

From the code (`pick_default_derivation`, `crates/pcv-scene-server/src/main.rs:123`):

- Only runs with a mask file are candidates (`main.rs:144`). Planes and clusters runs produce labels, so they can
  never be the default.
- A map is ranked by `last_seen_at`, the time a scan was last fused into it (`main.rs:137`). A map that is re-fused
  later outranks every earlier cleanup run on another map.
- When no map is `done`, the first map in the list is returned whatever its status, which can be a failed one.

What is needed: rank every successful run that changes the view (mask or labels), and rank a map by when it
finished, not when it last received a scan. A label run as default also needs the viewer to activate its labels
and its ancestor mask on selection.

### 3. The archives are still doubled

Measured:

- `rig.pbseq` for `walk-2026-12-20-221715` is 967,975,644 bytes dated Dec 24 06:45, and for
  `walk-2026-12-23-112457` is 573,922,680 bytes dated Dec 24 06:44. These are the same files the design review
  parsed: 5,014 batches with 2,507 distinct, and 2,750 with 1,375 distinct, second half equal to the first.
- Both `COMPLETE.json` files still say `verified_contiguous: true`.
- None of the six commits touches `crates/pcv-archiver`.

From the code: the replay now ignores a second `CaptureStart` and repeated batch numbers
(`crates/pcv-mapper/src/main.rs:479`, `509`). Measured: the refine of `walk-2026-12-23-112457` emitted 1,548 spins,
the same count as the original map of that walk, so the guard works on that archive.

What is still missing: the two files are not repaired, whatever wrote them twice is not identified, and the
archiver's verification still certifies a doubled file. Every future reader of `rig.pbseq` has to know about the
guard.

### 4. Slice A's verification step was not completed

Step 6 of the design asks for a live-style 0.25 m map and a refined 0.10 m map on both walks, with `clean → floater`
working on both.

Measured:

- Only `walk-2026-12-23-112457` has a refine map. `walk-2026-12-20-221715` has `default` (legacy) and the `live`
  map from problem 1.
- No walk has been captured since the change. `/health` reports `total_fused_batches: 0` since the scene server's
  last start, and there are still two sessions. The live path over the new per-run subjects has been exercised only
  by the unintended replay in problem 1.
- No stage run exists on the `live` map of `walk-2026-12-20-221715`, and that map has no `placed.pbseq` (it was
  fused by an earlier build).

The design's status line says "Implemented … deployed". Until a real walk has gone through the rig, the live path
is untested.

### 5. The docs contradict the code

Measured, by reading the files at `c505bb1`:

- `docs/derivation-dag-design.md` §2 and §3 still use the ids `live-0.25m` and `refine-0.10m`, the subject
  `rig.<capture_id>.placed`, a `map_params_json` field 9 that is not in `capture.proto`, and "5070 J5005". §8.2 of
  the same file says the opposite on ids and subjects, and §1 says J4105.
- §5 says endpoints default `map_run_id`. `start_runs` rejects a request without it.
- `CLAUDE.md:32` and `README.md:37` name a flag `--offline-pbseq`. The mapper has no such flag; the scene server
  spawns `--replay-pbseq <path> --publish`.
- The design cites `docs/claude_review_2.md` (line 5) and `docs/derivation-dag-design-review.md` (§8.2). Commit
  `c505bb1` deleted both.

The design doc should describe what was built, in one voice. The parts that were superseded should be removed, not
left beside their replacement.

## Smaller issues

- **Chains are validated only at the first step** (from the code). `start_runs` checks the parent of step one
  (`pipeline.rs:568-604`). Later steps inherit the previous clean, floater or planes run as parent
  (`pipeline.rs:630`). A chain such as `planes → export` or `planes → floater` is accepted and then fails at run
  time with "parent mask … missing", because the planes run has labels and no mask.
- **The ray-count cache ignores `ray_stride`** (from the code). `ray_counts.pcvr` is reused whenever it exists
  (`pipeline.rs:748`). A second clean run with a different stride silently uses the first run's counts.
- **Deleting a map run leaves its scans in NATS** (measured). `map-1798144307532` has no directory on disk and
  still has 1,548 scans and 2 meta messages in `RIG_PLACED`. If the durable consumer is ever recreated, the deleted
  map is fused back in.
- **A live map without a stop stays `running`** (from the code). It blocks every refine until someone calls
  `/finalize` or the scene server restarts, and a restart marks it `failed`.
- **Segmentation has one data point** (measured). The region-growing planes stage has run once, on the legacy
  `default` map of `walk-2026-12-20-221715`: 135 planes, 296,039 of 612,478 voxels labeled, 316,439 unlabeled. The
  refine map carries only the earlier RANSAC result. Nothing here measures whether the labels are right.
- **Label order has no test** (from the code). `derive_chunk` and `derive_chunk_labels` sort coarse cells the same
  way and filter the finest level the same way, so labels line up with points today. No test asserts it.

## Not checked

- The 92–136 ms mask-toggle timings in design §8.1. They are Gemini's measurements and were not repeated.
- The viewer in a browser. Only `node --check` and a read of the session-list code.
- `labels.rs` (plane growing and DBSCAN) line by line.
- Whether the foldable session list behaves as Daniel described when switching sessions.

## Suggested order

1. Fix the mapper's completed-capture guard (problem 1), then delete the stray `live` map on
   `walk-2026-12-20-221715` with Daniel's agreement.
2. Fix the default-view selection (problem 2).
3. Repair the two archives and find what doubled them (problem 3).
4. Run a real walk through the rig, then a refine on both walks, and record the results (problem 4).
5. Bring the design doc, `CLAUDE.md` and `README.md` in line with the code (problem 5).

## Re-review after the fixes (2026-12-25)

Reviewed: `3272c29` (fix commits `cb04a0b` and `3272c29`). Same labels as above.

Baseline, measured: the deployed mapper, scene server, archiver and `viewer.js` on `5070n1` have the same sha256 as
this checkout's release builds and `public/viewer.js`. `cargo test --workspace --locked` passes, 29 tests.

| Item | Status | Evidence |
|---|---|---|
| Problem 1, restart re-maps finished walks | Fixed | From the code: the marker list is read until the consumer reports nothing pending, and the scene server drops `live` scans for a capture that already has a finished live map. Measured: two mapper restarts (03:55 and 06:24 UTC) both logged `completed_captures=2`, and no new map appeared. The stray `live` map and its NATS subject are gone. |
| Problem 2, default view | Fixed on the server | Measured: `/sessions` now returns `clusters-1798151823899-0` for `walk-2026-12-20-221715` and `clusters-1798170918962-0` for `walk-2026-12-23-112457`, the latest successful run on each. The viewer side was not checked in a browser. |
| Problem 3, doubled archives | Partly fixed | See below. |
| Problem 4, verification | Still open | See below. |
| Problem 5, docs | Fixed | The stale ids, subject, field 9, J5005 and the `--offline-pbseq` flag are gone from the design, `CLAUDE.md` and `README.md`. |
| Chains validated at first step only | Fixed | From the code, plus a test for `planes → floater` and `planes → export`. |
| Ray-count cache ignores stride | Fixed | From the code: the cache file is now `ray_counts_s<stride>.pcvr`. |
| Deleted map leaves scans in NATS | Fixed for new deletes | Measured: the deleted `live` map's subject is gone. `map-1798144307532`, deleted before this fix, still has 1,548 scans in the stream. |

Still open:

- **Two archives are still doubled, and the cause is still not identified** (measured). Every `rig.pbseq` on
  `5070n1` was read frame by frame. `walk-2026-12-20-221715` (2,509 frames) and `walk-2026-12-23-112457` (1,377
  frames) now have no repeated frame. `walk-p1-crash` and `walk-p1-steady` each have 680 frames of which 340 repeat
  an earlier one, and their `COMPLETE.json` still certifies 338 batches. The archiver change refuses to write a new
  `COMPLETE.json` for a doubled file; it does not withdraw one that exists. `handle_batch` already skipped batch
  numbers it had seen (`crates/pcv-archiver/src/main.rs:364`), so how the files were written twice is not explained
  by anything in the fix.
- **Verification step 6 is still not done** (measured). `walk-2026-12-20-221715` has only its legacy `default` map,
  no refine. `/health` reports `total_fused_batches: 0` and there are still two sessions, so no walk has gone
  through the rig on this build. The design's status line still says "Implemented … deployed".
- **The new label-order test does not test order** (from the code). It sorts the label ids before comparing them
  with `[1, 2, 3]`, so it passes for any ordering. It should compare label *i* with the voxel behind point *i*.
- **Legacy maps lost their ray-count cache** (measured). The two `default` maps still hold `ray_counts.pcvr`, which
  the code no longer reads, and they have no `placed.pbseq`. The next clean run on them re-reads the scans from
  `rig.<capture>.placed` in NATS, which works only while the stream still holds them.
- **Not checked:** the viewer's new path for a label run as default view. Its first version passed its arguments in
  the wrong order (`3272c29` corrected that), so it needs a look in a browser.
