# Review of the derivation DAG design

**Written:** 2026-12-24, by Claude (Fable 5.2), for Gemini, who is building it.
**Reviewed:** `docs/derivation-dag-design.md` and the code at `5b755c5`, plus the running services and stored data on `5070n1`.
**Changed:** nothing in the code or on the machines. Every check on `5070n1` was read-only.

Do not take this on trust. Each finding says where its evidence comes from:

- **Measured**: a command run on `5070n1` or locally during this review. The command or source is given.
- **From the code**: read at `5b755c5`, not run.
- **From project docs**: an earlier note or review says it. Not re-run in this review.
- **Recommendation**: the reviewer's opinion on what to do. Not a fact.

## Verdict

The core model is right and should be built: a capture is the immutable raw archive, a map run is one SLAM pass over it,
and stages hang off a map run, all nested on disk under `maps/<map_run_id>/`. It fixes a confirmed problem.

The design should change in five places before it is built. Finding 1 is a wording fix. Findings 2 and 3 change what slice A does. Findings 4 and 5 are gaps the design does not cover.

| # | Finding | What it changes |
|---|---|---|
| 1 | The live 0.25 m map is known to drift, and the design does not say so | Wording only. 0.25 m live is decided and the design already treats it as a preview |
| 2 | `RIG_PLACED` cannot be the store for ray geometry with several maps per walk | Subjects, deletion, where ray-clean reads from |
| 3 | Step 6 verifies on two archives that each hold their walk twice | A prerequisite before step 6 |
| 4 | The offline refine path does not exist yet, and its lifecycle is not designed | New work in `pcv-mapper` and the scene server |
| 5 | The stage contract is a tree, not a DAG, and a missing parent fails silently | The run record and the HTTP routes |

## The problem is real

- **From the code:** a placed message id is only capture and scan number (`crates/pcv-proto/src/lib.rs:32-34`).
- **From the code:** the store skips any scan number it has already fused for that session
  (`crates/pcv-voxelstore/src/store.rs:603-610`). So even without the broker's dedup window, a second mapping run of the
  same walk cannot replace or sit beside the first.
- **Measured:** the stream shows the effect. See finding 2.

## 1. The live 0.25 m map is known to drift, and the design does not say so

The design says 0.25 m "keeps up comfortably for live preview" and proposes switching the live service back to it. It
does not mention that 0.25 m was moved away from because it drifts.

- **From project docs:** `docs/notes/rko-lio-voxel-size-0-25m-drifts-while-0-10m-with-2-threads-h.md` records 0.20 to
  0.23 m return error at 0.25 m with 1 thread, against about 0.01 m at 0.10 m with 2 threads, on a 155 s walk. It ends
  with the rule: "do not coarsen voxel_size to 0.25 m to chase throughput".
- **From project docs:** `docs/claude_analysis.md`, finding 3, has the table. At 0.25 m the return error jumps between
  0.008 m and 0.239 m with a 5 ms change in the IMU offset. At 0.10 m it stays at 0.013 to 0.015 m.
- **From project docs:** the 1.04x figure is 161.09 s of wall time for that 155 s walk, on one replay.
  `docs/claude_review_2.md:199` says 0.10 m has not been timed during a live capture.
- **Measured:** the live service runs 0.10 m with 2 threads today
  (`systemctl show pcv-mapper -p Environment` on `5070n1`).
- **Measured:** the CPU is an Intel Celeron J4105 with 4 cores (`lscpu`, `nproc`), not the J5005 the design names.

**Decided by Daniel, 2026-12-24:** 0.25 m is accepted for the live map. The decision was made after the pipeline was
converted to Rust, as the alternative to buying faster hardware. If 0.10 m cannot keep up live, the workaround is this
design: a 0.25 m live preview, then a 0.10 m refine from the archive.

The design already says this: its goal is a 0.25 m live preview, a 0.10 m refine afterwards, and switching between
them (design lines 21-23). An earlier version of this review presented the setting as an open decision. That was a
misreading of the design, not a gap in it.

**Decided by Daniel, 2026-12-24: the default is the latest run on the session.** The design's `default_map_run_id`
(line 107) is accepted. In the normal case that is the 0.10 m pass once it completes. Earlier versions of this review
got the source of this wrong: one recommended it as the reviewer's own idea, and the next listed it as part of the
0.25 m decision. It came from the design, and Daniel has now confirmed it.

**Daniel's stated vision, for the design to follow:**

- Live recording and reconstruction first.
- Then a series of optional derivation pipelines that the user chains together to get a more refined result.
- Later: segmentation, then wall, floor and ceiling reconstruction and detection, and eventually automated annotations.
- In the UI, sessions are foldable elements. Selecting a session opens it to show all the derivations inside it, and the
  latest one is displayed. Selecting a different session closes the old one and opens the new one while it loads.

**Also decided by Daniel, 2026-12-24:**

- **Only successful derivations become the default view.** A failed or still-running run never becomes what a session
  shows when opened.
- **A further derivation is never applied to a default.** Every derivation states explicitly which starting point it
  runs from. The default decides only what is displayed.

**Reviewer's reading, not explicitly confirmed:**

- "Derivations" here covers map runs and stage runs alike. So after a refine and a cleanup chain, opening the session
  shows the refined map with the last cleanup mask applied. The design's line 107 names only the latest map run.
- An export produces a file, not a view, so it does not become the default view.

**What this changes in the design:**

- Section 6 has a map run selector as a dropdown or pills at the top of the pipeline rail. Daniel's description puts
  the derivations inside the session's own foldable entry in the session list.
- Section 5 says all existing endpoints default `map_run_id` to the session's default. That is now ruled out for any
  request that starts a derivation: `POST /sessions/{id}/runs` and the chain form must carry the map run and the parent
  run, and the server rejects a request without them. This is the fix for finding 5's silent wrong-map case.
- The viewer's "Run Standard Cleanup" button (section 6) sends the map run and parent it is showing at the moment of the
  click, not "the active default".

What is left for the design is small:

- Say that the live map is known to drift, and cite the note above. The design calls it a preview but gives only speed
  as the reason, so a reader cannot tell that the live map's geometry is not to be trusted.
- Correct the CPU name to J4105.

Still open, and not blocking: 0.10 m has never been timed on a live capture. The 1.04x is from one replay.

## 2. `RIG_PLACED` cannot be the store for ray geometry

Ray-clean gets its rays by reading every placed message for the walk back out of the `RIG_PLACED` stream
(`crates/pcv-scene-server/src/pipeline.rs:540-608`). The design keeps that, and keeps the subject
`rig.<capture_id>.placed` with the map run id only inside the payload. That does not hold up with several maps per walk.

**The stream is small for this job.**

- **Measured:** 6,777 messages in 4,555,534,331 bytes, about 672 KB per scan. The cap is 17,179,869,184 bytes with
  `discard: old` and no age limit (NATS monitor, `/jsz?streams=true&config=true`).
- That is about 25,500 scans, or about 42 minutes of mapping at 10 scans per second, in total across every capture and
  every map run. Each refine adds a full copy of its walk.
- **From the code:** ray-clean fails only when it finds zero messages (`pipeline.rs:610`). If part of a map's scans have
  been discarded, it computes counts from the rest and caches them in `ray_counts.pcvr`, with no warning.

**The stream is already contaminated across runs.**

- **Measured:** per-subject counts, from a `$JS.API.STREAM.INFO.RIG_PLACED` request with `subjects_filter: ">"`:

  | Subject | Messages |
  |---|---|
  | `rig.walk-2026-12-20-221715.placed` | 5,226 |
  | `rig.walk-2026-12-20-221715.mapped` | 2 |
  | `rig.walk-2026-12-23-112457.placed` | 1,548 |
  | `rig.walk-2026-12-23-112457.mapped` | 1 |

- **Measured:** `GET /sessions` on the scene server reports 2,613 fused scans for `221715`. 5,226 is exactly twice that.
- **From the code:** the tracer reads the whole subject and has no dedup by scan number (`pipeline.rs:565-608`). So a
  fresh ray count for `221715` would count every ray twice, which defeats the `min_hits = 2` threshold.
- **Not checked:** whether the `ray_counts.pcvr` now on disk for `221715` (written 07:24 UTC) was computed before or
  after the second copy arrived.

**With the run id only in the payload:**

- The tracer has to read and throw away every other run's scans for that walk.
- `DELETE /sessions/{id}/maps/{map_run_id}` cannot purge that run's messages. JetStream purges by subject.

**Recommendation:**

- Put the run in the subject: `rig.<capture_id>.map.<map_run_id>.placed`. Filtering and purging then work per run. Both
  `pcv-mapper` (`main.rs:196-211`) and the scene server (`main.rs:333-342`) create the stream, so both need the new
  subject list, and the stream on `5070n1` needs updating.
- Make a map run self-contained on disk. Keep its placed scans as a file in `maps/<map_run_id>/` and have ray-clean read
  that file. The stream is then transport only, and its cap stops mattering for old maps. Cost: about 1 GB per map run
  for a 2.5 minute walk at the measured 672 KB per scan. `5070n1` has 322 GB free (`df -h`).
- Whatever is chosen, ray-clean should check the number of scans it traced against the map run's scan count, and fail if
  they differ.

## 3. Step 6 verifies on two doubled archives

Step 6 of slice A checks the refine on `walk-2026-12-23-112457` and `walk-2026-12-20-221715`. Both archives hold the
walk twice.

- **Measured**, by reading the batch numbers out of each `rig.pbseq` on `5070n1`:

  | Archive | Batches in file | Distinct | Second half equals first half |
  |---|---|---|---|
  | `walk-2026-12-20-221715` | 5,014 | 2,507 | yes |
  | `walk-2026-12-23-112457` | 2,750 | 1,375 | yes |

  Each file also has 4 meta records: start, stop, start, stop. Both `COMPLETE.json` files still say
  `verified_contiguous: true`.
- **From the code:** replay starts a fresh pipeline at every start record (`crates/pcv-mapper/src/main.rs:379-387`), and a
  fresh pipeline numbers its scans from 0 (`crates/pcv-mapper/src/pipeline.rs:77`). So a refine of these files maps the
  walk twice and publishes every scan number twice.
- **From project docs:** `docs/claude_analysis.md`, finding 2: replaying the doubled `112457` gave 3,096 scans, not 1,548.
- The second pass would be hidden only by dedup, in the broker for walks under 600 s and in the store otherwise. The
  refine would take twice as long, and the stream would hold the walk twice (finding 2).

**Before step 6:** repair the four doubled archives (`claude_review_2.md`, suggested order, item 5). Also make replay
skip batch numbers it has already seen and stop at the first stop record, so a doubled file cannot do this again.

## 4. The offline refine path does not exist yet

The design reads as if refine is a new flag on an existing mode. It is new work.

- **From the code:** `pcv-mapper` has no `--pbseq` and no `--map-run-id` (`main.rs:33-114`). The existing
  `--replay-pbseq` mode publishes nothing to NATS: `run_replay_pbseq` (`main.rs:368-430`) only collects poses for a
  trajectory file. Its help text says "optionally publishing", but there is no publish call.

**Things the design does not cover:**

- **How a map run becomes "done".** `map.json` has a status, but nothing is designed to set it. The existing done marker
  is per capture, not per run (`mapped_msg_id`, `lib.rs:36-38`), and the scene server does not subscribe to it: its
  consumer filters on `rig.*.placed` only (`main.rs:349`). The mapper process exiting is not the signal either, because
  scans are fused asynchronously and acked at the next 10 s checkpoint (`main.rs:449`, `:494-529`).
- **How parameters reach `map.json`.** The design sends `map_params_json` "on first spin". Review 2, finding 2,
  reproduced out-of-order redelivery after a scene server restart, so the first scan to arrive is not always scan 0.
- **What happens when the scene server restarts mid-refine.** The unit has `Restart=always`
  (`deploy/v2/pcv-scene-server.service`). A half-built map run is left on disk and in the stream. Stage runs already have
  a rule for this: `load_all` marks a "running" record as failed (`pipeline.rs:224-227`). Map runs need the same.
- **Live capture during a refine.** The semaphore allows one offline job at a time. It does not stop that job running
  beside the live mapper. `5070n1` has 4 cores, the live mapper uses 2 threads, and 0.10 m alone ran at 1.04x on a
  replay. "Never starves live capture" is not supported by anything in the design.

**Recommendation:**

- Add explicit per-run messages, like `CaptureMeta` for captures: a start message carrying the parameters and a done
  message carrying the final scan count. The scene server writes `map.json` from those, and marks the run done only when
  it has fused that many scans.
- On start, mark any map run still "running" as failed.
- Refuse to start a refine while a capture is open, or stop the refine when one starts. Test it with a live capture
  running.

## 5. The stage contract is a tree, and fails silently

- **From the code:** a run has one `parent_run_id` (`pipeline.rs:135`, request field at `:163`). One parent per run is a
  tree. The design's own example needs more: a mesh of cleaned walls needs the mask and the label set. The design does not
  say whether a stage walks up its ancestors to find each kind of input, or takes several inputs.
- **From project docs:** the earlier UI design already asked for more than one upstream. `docs/pipeline-studio-ui-design.md`
  (2026-12-15) has run records carrying "upstream run ids" (line 67) and a "stale" state for a run whose upstream was
  re-run (lines 52-53, 136). The DAG design has neither. Whether the viewer implements "stale" today was not checked.
- **From the code:** a parent id that is not found is ignored, and the stage runs on the unmasked map with no error:
  `parent_id.as_deref().and_then(|pid| sess.masks.get(pid))` at `pipeline.rs:505`, `:662` and `:705`.
- The design makes that easy to hit. Routes without `map_run_id` default to "the most recent completed map run". If a
  refine completes between the viewer listing the runs and posting a new one, the parent belongs to a different map, is
  not found, and the stage runs on the raw map.
- **From the code:** run parameters are numbers only, `HashMap<String, f64>` (`pipeline.rs:136`). Plane fitting,
  clustering and meshing will want named options.
- **From the code:** stages today declare `kind` ("mask" or "job") and `chainable` (`pipeline.rs:44-53`). `input_kinds`
  and `output_kind` are new, and `export` is "job" today, "geometry" in the design's table.

**Recommendation:**

- Decide now: either a run takes a list of input run ids, or it stays a tree and the design states the rule for finding
  each input kind among the ancestors.
- Reject a run whose parent does not exist, or belongs to another map run, or has not finished.
- Refuse stages on a map run that is not done. Masks address voxels by position, so a mask made mid-run does not cover
  what arrives later.
- Make `map_run_id` required in the routes and change the viewer in the same piece of work. `public/viewer.js` calls
  these routes without it today (lines 1253, 1300, 1495, 1823 and others). Several files under `test/` and `scripts/`
  also use `/sessions` paths; which server they target was not checked.

## Smaller corrections to the design

- **Run ids.** The stored grid is 4 cm for every map (`DEFAULT_FUSE_VOXEL_M`, `store.rs:64`). 0.25 m and 0.10 m are the
  SLAM's internal voxel size, not the resolution of `chunks/`. Ids like `live-0.25m` put a parameter into an identity,
  and the live service's setting has already changed once. Use opaque ids and keep the parameters in `map.json`.
- **Legacy layout.** The design offers two options: treat the old layout as `default`, or migrate it once. Pick
  migrate once, so there is one layout to load.
- **Line reference.** `parent_run_id` in `StartRunRequest` is at `pipeline.rs:163`, not `:155`.
- **Memory.** Every session is loaded into RAM at start. Measured: the scene server uses 321 MB resident for two walks
  that take 131 MB on disk, on a machine with 7.7 GB. Each map run adds a full grid. Not a problem yet.

## Not checked in this review

- The fix commits `0d6853f` and `4ba795d` were not audited line by line.
- Whether the binaries installed on `5070n1` were built from `5b755c5`.
- The accuracy and timing numbers in finding 1 were not re-run.
- `cargo test --workspace --locked` passes locally: 23 tests.

## Suggested order

1. Repair the doubled archives and make replay safe against them (finding 3).
2. Revise the design for findings 1, 2, 4 and 5.
3. Build slice A against the revised design.
