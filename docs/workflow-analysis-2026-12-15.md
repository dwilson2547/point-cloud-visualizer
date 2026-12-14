# Workflow Analysis — point-cloud-visualizer
**Date:** 2026-12-15
**Verdict:** FAILS BASELINE — as a live session **viewer** it is solid; as the **capture → trim → clean → analyze pipeline tool** the project is heading toward, the core workflow is broken: every processing step after "trim" lives outside the UI entirely (SSH + Python/TS CLIs with hand-typed flags), and the one processing control that is in the UI (the `ray clean` checkbox) silently no-ops when its out-of-band prerequisite has not been run.

**Scope note:** planning-phase analysis only, produced for the pipeline-studio UI design in
[`pipeline-studio-ui-design.md`](./pipeline-studio-ui-design.md). No code was changed.

## Summary
The viewer is a single dark-mode Three.js page (`public/index.html` + `public/viewer.js`, ~1.5k lines, no framework) that renders a live or recorded session with a view-driven LOD base layer, live overlay, HUD stats, and a session sidebar. It already contains the first two steps of the envisioned future workflow — timeline scrubbing with **trim start/end** (`PUT /sessions/:id/trim`) exists and works end-to-end, and a serve-time **ray-clean mask** toggle exists on paper. But everything downstream — running the ray-traversal cleaner, alignment/loop closure, and every future analysis pipeline (moving-target removal, ground/wall/ceiling detection, square-footage estimation) — is a CLI invocation the operator runs on the host (`scripts/clean-session-rays.py --out-mask`, `alignment/run.sh`, `--out-ply` exports). The UI has no concept of a *processing stage*: no way to see what has been run, no way to launch a run, no parameters to tune, no way to view a stage's intermediate output, and no feedback when an out-of-band run lands. The user's stated future — "record, trim, clean, then pick from a list of pipelines, view the result at any point, tune parameters, iterate until happy" — requires a new pipeline/layer model in both server and UI; today only ad-hoc precedents exist (pose corrections, ray mask, trim).

## Baseline Checklist Results

| Baseline item (ui-development skill) | Pass/Fail | Note |
|---|---|---|
| Searchable dropdowns for every foreign-key field | **Fail** | `session_id` is a raw text input in the controls bar (`public/index.html` `#session`). The sidebar list is clickable (mitigates), but there is no search/filter over sessions. |
| Inline validation errors | **Fail** | All errors surface as one line of HUD status text or `#tl-info` text; no inline field validation anywhere. Trim validation errors (e.g. `min > max`) are prevented client-side but server errors render as `trim error <status>` with no detail. |
| Immediate list refresh after mutation | **Pass** | Session sidebar polls every 2 s while open; `session_rebuilt` is broadcast over the view WS and the viewer clears and re-fetches the base layer. |
| Confirmation before destructive actions | **Fail** | `apply trim` (rebuilds the session's fused chunks) and `clear trim` fire on first click with no confirmation. |
| Empty states | **Fail** | Blank session list shows no guidance; blank cloud with a bad session ID shows only the HUD status line. Timeline does show `empty session` — the one passable empty state. |
| Loading states | **Fail** (partial) | Timeline shows `loading…`; base-layer fetch shows nothing distinguishable from "empty session"; sidebar refresh is invisible. |
| All backend fields exposed | **Fail** | Server exposes trim, pose-corrections, ray mask, rebuild, per-session log summary, storage summary — the UI exposes trim (in timeline mode only) and a ray-clean checkbox. Whether corrections/trim/mask are installed for the current session is not visible anywhere. |
| Dark mode by default | **Pass** | Native dark theme. |
| One navigation path per destination | Pass | Single page; no duplicate menus. |
| Linked entities visible inline | **Fail** | A session's derived artifacts (corrections, trim, mask) are not shown on the session; timeline mode is the only place trim is even mentioned. |

## Entity + Relationship Coverage

### Entity map (from `src/server.ts`, `src/session-store.ts`, `src/chunk-store.ts`, `src/pose-corrections.ts`)

| Entity | Fields | CRUD exposed in UI | CRUD missing from UI |
|---|---|---|---|
| Session | session_id, publisher_id, started_at, last_seen_at, closed, total_points, point_batches, last_sequence, last_pose_sequence, log summary | List, select/view | Rename, delete, annotate |
| Session trim | min_sequence, max_sequence | Read (timeline), put (apply), delete (clear) | Visualized region on the slider; visibility outside timeline mode |
| Pose corrections | poses[], tail, metadata (alignment sidecar) | — (invisible; only a `rebuilt` status flash) | Install/remove, view corrections, run alignment, compare before/after |
| Ray mask | voxel-size-keyed binary mask, written by CLI | Toggle-on/off at serve time | Run the cleaner, see mask presence/stats, tune `min_hits`/`max_pass_ratio`, regenerate |
| Timeline batches | per-batch seq, timestamp, pose, points (stride-decimated) | Scrub, play, step | Server-side time-slicing for long captures (deferred, see `docs/notes/timeline-scrubbing-server-chunks.md`) |
| Voxel filter params | min_hits, min_ratio | Adjust live | Persisted per session (reset on reload) |
| Viewer params | overlay, frame ms, splat size, EDL strength, nav mode | Adjust live | Persisted per user/session (reset on reload) |
| Pipeline runs (moving targets, planes, sq. footage) | — | — | **Entity does not exist yet** — the heart of the future vision |

### Relationship map

- Session → trim: 1:1, established from UI ✅, browsed ⚠️ (text only), removable ✅.
- Session → pose corrections: 1:1, established only via sidecar CLI ❌, browsed ❌, removable only via API ❌.
- Session → ray mask: 1:1, established only via CLI ❌ (and the UI toggle silently no-ops without it), browsed ❌, removable ❌.
- Session → pipeline runs / derived layers: does not exist ❌.

## Workflow Coverage by Persona

Personas: **Capture Operator** (walks the site with the VLP-16 + relay host), **Session Analyst** (trims, cleans, runs analysis pipelines, tunes parameters — the persona the future UI is for), **Viewer** (watches live or opens a finished session).

### Capture Operator

| Workflow | Status | Notes |
|---|---|---|
| Wants to start a recording session so the walk is captured | ⚠️ | No UI at all: session begins when the forwarder/publisher connects; session ID is minted out-of-band. Capture health is inferred from the HUD of whatever viewer happens to be connected. |
| Wants to monitor capture health live so a bad walk is caught early | ✅ | HUD (status, points, rate, seq) plus live/split view modes is exactly this. Good. |
| Wants to stop/close a session so it is finalized | ⚠️ | `closed` exists in the session model; no UI to close or verify closure. |
| Wants to review a just-finished capture and re-walk if bad | ⚠️ | Possible via timeline scrub, but entering timeline, choosing a stride, and judging quality is analyst work with no guidance. |

### Session Analyst

| Workflow | Status | Notes |
|---|---|---|
| Wants to open a recorded session so it can be processed | ⚠️ | Sidebar click works; raw-ID input is the fallback; no session metadata (duration, size, closed) shown beyond the list row. |
| Wants to scrub the recording so a moment can be inspected | ✅ | Timeline loads decimated batches client-side, 60 fps scrubbing, trajectory + sensor axes shown. Traced: toggle → `GET /sessions/:id/timeline?stride=N` → slider. Works. |
| Wants to set trim start/end so garbage lead-in/out is excluded | ✅ | `set start`/`set end` at the playhead, `apply trim` → `PUT /trim` → rebuild broadcast. Traced end-to-end. Works, with P1 gaps (below). |
| Wants to run the ray-tracing cleaner to eliminate noise on the trimmed output | ❌ | The cleaner is `scripts/clean-session-rays.py` run in a terminal on the host. The UI's `ray clean` checkbox only toggles a serve-time mask *if the CLI was run with exactly `--out-mask --voxel-size 0.04`*. No way to run it, see that it ran, tune `min_hits`/`max_pass_ratio`, or know why nothing changed. |
| Wants to run alignment/loop closure so the map is geometrically correct | ❌ | Sidecar CLI (`alignment/run.sh` + `pcv-align`). UI shows only a `rebuilt (N batches)` status flash. No before/after comparison, no correction inspection. |
| Wants to pick from a list of analysis pipelines (moving-target removal, ground/wall/ceiling detection, square-footage estimate) | ❌ | No such concept exists in server or UI. Nothing to trace. |
| Wants to view a pipeline stage's intermediate result so tuning is informed | ❌ | No stage outputs, no per-layer toggles beyond `ray clean`. |
| Wants to tune stage parameters and re-run until the output is good | ❌ | Parameters exist only as CLI flags; nothing is persisted per session. |
| Wants to export the final result (PLY/other) | ⚠️ | CLI-only (`--out-ply`, `--out-session`). Works, but is a terminal step out-of-band. |

### Viewer

| Workflow | Status | Notes |
|---|---|---|
| Wants to view the accumulated map with noise filtered | ✅ | min-hits/min-ratio knobs + overlay + EDL serve this well. |
| Wants to view a session someone else processed | ✅ | Session sidebar + rebuilt broadcast; derived artifacts apply automatically at serve time. |

## Anti-Pattern Audit Results

| Anti-pattern | Where | Detail | Severity |
|---|---|---|---|
| Silent failure | `ray clean` checkbox, controls bar | Toggle is a documented "no-op without a mask" — the user cannot distinguish "no noise to remove" from "prerequisite CLI never ran". No mask-presence indicator. | **P0** |
| Entire workflow outside the system | all processing | Clean/align/export require SSH to the host and hand-assembled CLI invocations; the UI is a viewer for results, not a tool for the workflow. | **P0** |
| Manual relationship wiring | ray mask ↔ session, corrections ↔ session | Artifacts are files in `data/poses/` named by convention; the UI can neither establish nor inspect the relationship. | **P1** |
| Raw ID/slug input | `session_id` field | Free-text session ID with `synthetic-demo` default; sidebar mitigates but the connect path still accepts typo'd IDs with no inline error. | **P1** |
| Context lost in linked state | trim | Applied trim is visible only inside timeline mode as `trim 123..456` text; the main accumulated view gives no hint the session is trimmed. | **P1** |
| No destructive-action confirmation | timeline bar | `apply trim`/`clear trim` rebuild the fused session on first click. | **P1** |
| Unbounded list, no filter | session sidebar | Will grow with every capture; no search, no sort, no grouping by closed/live. | **P2** |
| Client memory ceiling | timeline | Whole session (stride-decimated) loaded into one GPU buffer; the deferred server-side option is already specced in `docs/notes/timeline-scrubbing-server-chunks.md`. | **P2** |
| Control density / cryptic labels | controls bar | One flat row of ~15 short-label controls (`min hits`, `min ratio`, `frame ms`, `edl str`) with tooltips as the only explanation; no grouping by task. | **P2** |
| No parameter persistence | viewer + filter knobs | Every knob resets on reload; nothing is stored per session. | **P2** |

## Prioritized Gap List

### P0 — Workflow blockers

1. **Pipeline stage model (server + UI).** There is no entity for "a processing stage run against a session with parameters and an output". Without it, none of the future workflows (moving-target removal, ground/wall/ceiling detection, square footage) can exist in the UI. Correct behavior: a `pipeline_runs` concept — stage id, status, params, artifact — creatable/observable from the UI, with the ray-clean mask, pose corrections, and trim as its first three instances (they already have exactly this shape, ad hoc).
2. **Run-and-tune loop for the ray cleaner.** The `ray clean` checkbox silently no-ops without the CLI mask. Correct behavior: a Clean stage card that shows whether a mask exists, lets the analyst run the traversal server-side (the script already reads the same log the server owns), tune `min_hits`/`max_pass_ratio`, see the run's histogram (the script already computes it), and re-run — with the mask regenerated and viewers refreshed via the existing `session_rebuilt` broadcast.

### P1 — High friction

3. **Alignment invisible.** Corrections install/delete exist as HTTP endpoints the UI never calls. Correct behavior: an Align stage card (run sidecar, see corrected-vs-raw before/after toggle — the corrected poses are already both held server-side), or at minimum an installed-artifacts badge row on the session.
4. **Trim UX.** No visual trim region on the slider, no confirmation on apply/clear, no trim indicator outside timeline mode. Correct behavior: shaded region on the scrub slider, `trimmed` badge on the session, one-click undo (clear).
5. **Raw session ID input.** Correct behavior: connect via sidebar only (or a searchable combobox), retire the free-text field to an advanced affordance.
6. **Capture control absent.** No start/stop/close of a capture from the UI. Correct behavior: at minimum a "finalize session" action on the live session row; better, a capture panel that mints the session ID and shows ingest health.
7. **Export is CLI-only.** Correct behavior: an export action on the session (PLY), reusing the existing script logic server-side.

### P2 — Polish

8. **Session list growth** — search/filter, live/closed grouping.
9. **Control bar grouping** — group by task (view, filter, capture, process) as the processing UI grows.
10. **Parameter persistence** — persist viewer/filter knobs per session.
11. **Timeline memory ceiling** — adopt the specced server-side time-sliced chunks when captures exceed what the client buffer can hold.

## Recommendations

The P0s are structural, not cosmetic — they are the subject of the companion design
[`pipeline-studio-ui-design.md`](./pipeline-studio-ui-design.md), which specifies the stage/layer
model and the UI built on it. Concretely, against today's code:

- **P0-1:** add a `pipeline_run` record to `src/session-store.ts`/`data/` (stage, params, status,
  artifact path, timestamps) with HTTP `GET/POST /sessions/:id/pipeline-runs`, and migrate the trim,
  ray-mask and pose-correction artifacts to be listed by it. Serve-time application stays exactly
  as `src/chunk-store.ts` already does for masks/corrections — the model adds *observability*, not
  a new application path.
- **P0-2:** wrap `scripts/clean-session-rays.py` as a server-spawned job for the current session
  (it already reads the server's own log/trim/correction state), return the hit/pass-through
  histogram it computes as run output, and have the stage card render it with parameter sliders.
  Replace the `ray clean` checkbox with a layer toggle on the stage card.
- **P1-3:** drive `PUT/DELETE /sessions/:id/pose-corrections` from an Align stage card; the
  before/after view falls out of the existing `session_rebuilt` re-fetch plus a raw-poses toggle
  (`GET /sessions/:id/log` already carries the original poses).
- **P1-4/5:** shade the trim range on `#tl-slider`, add confirm to `apply/clear trim`, badge the
  session row with `trim`/`aligned`/`cleaned` chips, and demote the raw `#session` input behind the
  sidebar.
