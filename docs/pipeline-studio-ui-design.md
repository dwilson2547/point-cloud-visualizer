# Pipeline Studio — UI design for the processing future
**Date:** 2026-12-15
**Status:** P0s + P1s implemented (0.9.16-0.9.17): run-record + registry
skeleton (TRIM/ALIGN as runs), CLEAN as a real server-side job with the stage
rail card (params, ribbon, bars, layer toggle disabled until a mask exists,
history, delete), ALIGN actionable (install/view-raw/restore corrections),
trim UX (shaded region, confirmations, HUD badge as one-click undo), finalize
on live rows, and PLY EXPORT (job stage + download). Remaining from the
implementation order: CLASSIFY → DETECT → MEASURE, compare mode, capture panel
beyond finalize.
**Companion analysis:** [`workflow-analysis-2026-12-15.md`](./workflow-analysis-2026-12-15.md)

## Vision (from the operator's notes)

Capture a walk, trim it, then feed the result through a **modular pipeline of analysis stages**:
ray-tracing noise elimination first, then a growing list of stages — moving-target identification
and removal, ground/wall/ceiling detection, automatic square-footage estimation, and whatever comes
next. The user can **view the result at any stage**, **tune parameters**, re-run, and iterate until
the output is good. The UI's job is to make that loop live entirely on one screen.

## The one-sentence purpose

> A tool where an operator turns a raw capture walk into a clean, measured 3D model of a site
> without leaving the browser or knowing what a CLI is.

## Hero flow (80% of the time)

`open session → trim the walk → run/inspect Clean → run/inspect each analysis stage → export`

The hero surface stays the **3D viewport** — the point cloud is always the context. Processing is a
**stage rail** docked beside it, not a separate page. The design principle throughout: *the stage
list is the workflow*; each card is a step of it; the viewport shows whatever the user asks it to
show at that step.

## Core concept: stages, runs, layers

Three nouns, mapping one-to-one onto things the server already does ad hoc:

| Concept | Definition | Existing precedent in the codebase |
|---|---|---|
| **Stage** | A named analysis step in an ordered pipeline: `trim`, `align`, `clean`, `classify` (planes/ground), `detect` (moving targets), `measure` (sq. footage), `export`. Fixed, code-defined; UI renders them from a registry. | trim, ray mask, pose corrections are the first three stages wearing ad-hoc clothes |
| **Run** | One execution of a stage against a session with a parameter set; carries `status` (not-run / queued / running / done / failed), params, duration, and a pointer to its artifact. | `alignment/run.sh`, `clean-session-rays.py` invocations are untracked runs |
| **Layer** | A run's output as something the viewport can render and toggle: a voxel mask (ray clean), a pose remap (align), per-voxel labels with a color ramp (classify/detect), a measurement set (measure: sq. ft. per floor, wall areas). | serve-time ray mask application in `chunk-store.ts`; `session_rebuilt` broadcast |

Rules that keep the system modular:

- **Sessions are immutable inputs.** Every stage writes derived artifacts (mask files, label
  arrays, JSON measurements) keyed by session + stage + params hash. The lossless log is never
  modified — same doctrine as the existing trim/mask/corrections layers (`docs/observation-filter.md`,
  decision 0004). Nothing is ever "baked in"; a bad run is deleted, not undone.
- **Stages compose downstream**: `classify` runs on the output of `clean` (filtered voxel set),
  `measure` on the output of `classify`. Each run records which upstream run it consumed, so
  changing a Clean parameter shows exactly which downstream runs are now stale.
- **Every stage is the same shape in the UI**: status, last-run info, parameter controls, a
  view-this-layer toggle, and its own viewport affordances. A new pipeline (e.g. room segmentation)
  is a new card, not a new UI pattern.

## Server model (what the other agent will need)

Minimal, and deliberately a generalization of what exists rather than a rewrite:

1. **Stage registry** (`src/pipelines/`): id, order, parameter schema (name, type, default, range),
   a `run(sessionId, params, inputs) → artifact` implementation, and an optional `serve` hook.
   Stage 1 is a thin wrapper around `clean-session-rays.py` (it already reads the log, trim, and
   corrections correctly); `trim` and `align` wrap the existing endpoints.
2. **Run records**: `data/runs/<session>/<stage>/<run-id>.json` (params, status, timestamps,
   upstream run ids, artifact path, summary stats — for Clean, the hit/pass-through histogram the
   script already computes). HTTP: `GET /sessions/:id/runs`, `POST /sessions/:id/runs` (body:
   stage + params), `GET /sessions/:id/runs/:runId` (status polling / SSE), `DELETE …/runs/:runId`.
3. **Layer application**: masks and label arrays reuse the serve-time pattern from the ray mask
   (`data/poses/<id>.raymask.bin` and `chunk-store.ts:loadRayMask`) — a per-run artifact the viewer
   toggles; runs completing broadcast the existing `session_rebuilt`-style WS message so every
   viewer re-fetches. No binary layout changes are required to start: labels can ride as
   per-voxel metadata in a new artifact type, applied like the mask.
4. **Long runs are jobs**: the stage runner shells out to a subprocess (the Python scripts are
   already separate processes) with status polled from the run record. One run per stage per
   session at a time; concurrent viewers stay live throughout.

⚠ unverified: exact run durations for clean/classify on a 10-minute basement capture (the ingest
bench exists, the clean pass does not — `measure-deskew-offset.ts` and the 0.9.4 work measured
ingest, not offline analysis). The UI must assume minutes, not seconds, and show progress.

## UI design

Stack stays what it is — no framework, one page, dark theme. Three regions grow out of the
current layout; the viewport, HUD, and controls bar remain the live-view surface.

### 0. Retained viewport affordances (explicit non-goals to change)

The viewport's existing interaction model carries over untouched — it is part of the product,
not scaffolding:

- **Orbit / WASD walk navigation** (`viewer.js` "WASD / walk nav"): the `orbit`/`walk` toggle,
  W/A/S/D movement, Space/E up, Q/C down, Shift to boost (8 u/s vs 2.5 u/s).
- **Split viewport**, **EDL shading**, splat sizing, recenter, and the live/accum/frame modes.
- The stage rail must not break this: `viewer.js` already ignores WASD keys while focus is in
  an `INPUT`/`SELECT`/`TEXTAREA` (`isTypingTarget`), so the rail's parameter controls inherit the
  guard for free — new stage-card controls should stick to those element types (or extend the
  guard) so typing a `min_hits` value never walks the camera.

### 1. Session open → session context header

When a session is opened (sidebar click), a slim **context header** docks under the HUD:

```
basement1-4dof · 10 min · 28k pts/spin · [live] [trim ✓] [clean ✓ 2 runs] [align —]
```

Chips answer "what has been done to this session?" (the P1 visibility gap). Each chip is a shortcut
that scrolls the stage rail to that card. The session list gains a search field and live/closed
grouping, and the raw `session_id` text input is demoted out of the main controls bar.

### 2. The stage rail (hero interaction)

A dockable right/left panel — the processing home, replacing nothing, adding everything:

```
┌ PIPELINE ────────────────────────────────┐
│ 1 TRIM        ✓ seq 118..4022   [view]    │   ← opens timeline w/ shaded trim region
│ 2 ALIGN       — never run      [run]      │
│ 3 CLEAN       ✓ 2 runs        [▸]        │
│   ▸ params: min_hits 2 · pass_ratio 0.1  │
│     [histogram ▂▃▅▇▅▃▂]  removed 41%      │
│     layer: [on ✓]  last run 14:02, 96 s   │
│     [re-run with these params] [history] │
│ 4 CLASSIFY    ⚠ stale (clean changed)     │   ← ground/wall/ceiling, color legend
│ 5 DETECT      — moving targets           │
│ 6 MEASURE     — 0 m² · 0 walls           │   ← summary stats inline
│ 7 EXPORT      [PLY] [cleaned session]     │
└──────────────────────────────────────────┘
```

Card states and behaviors:

- **Status ribbon**: not-run / running (with progress + elapsed) / done / failed (with the run's
  error text inline) / stale (upstream re-ran). Stale is computed from the run's upstream pointers.
- **Parameters render from the stage's schema** — sliders/number inputs with defaults from the
  registry (the analyst never guesses units; tooltips carry the flag's docstring, e.g. Clean's
  `max_pass_ratio`).
- **[view] toggles the run's layer in the viewport** — the equivalent of today's `ray clean`
  checkbox, but per-stage, per-run, and honest about existence. For `classify`/`detect`, layer
  toggle = label color ramp + legend (ground=green, wall=blue, ceiling=yellow, mover=red).
- **Run history** per card: each run kept with its params and artifact; any past run's layer can be
  toggled for A/B comparison ("did min_hits 3 eat the wall?"), which is exactly the tuning loop the
  vision asks for.
- **[run] is a primary action with feedback**: card flips to running immediately (POST returns a
  run id; polling or the existing WS keeps it fresh), completion broadcasts to all viewers.
  Destructive actions (delete run, clear trim) get a confirm — the current first-click
  apply/clear-trim behavior is the anti-pattern to fix.

### 3. Trim (stage 1) — upgrade the existing timeline bar

Keep the timeline bar; add: a shaded region on `#tl-slider` between trim points, timestamps at the
handles, `apply`/`clear` confirmation, and a `trim` chip in the context header. The trim card in
the rail links into timeline mode. No model change — `PUT/DELETE /trim` is correct as is.

### 4. Compare mode (tuning aid)

A split-viewport mode (the infra already exists for live/accum split): **left = layer off, right =
layer on** (or run A vs run B). This is how parameter changes are judged; the split-mode plumbing
in `viewer.js` makes this cheap.

### 5. Measure & export (the payoff)

- `measure` renders overlays in-viewport: per-floor polygon outlines with m² labels, wall areas —
  numbers live in the card, geometry in the viewport, export in the run's artifact JSON.
- `export` offers PLY (exists in the clean script) and "cleaned session" (exists as `--out-session`),
  plus per-run artifact download (labels, measurements). Runs from the card; no SSH.

### Stage implementation order (each is independently shippable)

1. **Run-record + registry skeleton, with TRIM as the first stage** (wrap existing endpoints;
   the UI gets the rail, chips, and status model with almost no server change).
2. **CLEAN** (wrap `clean-session-rays.py`; histogram + params + layer toggle — retires the
   silent ray-clean checkbox).
3. **ALIGN** (wrap sidecar + pose-corrections endpoints; before/after compare via raw/corrected
   pose toggle).
4. **CLASSIFY → DETECT → MEASURE** (new Python stages; each new card exercises no new UI pattern).
5. **EXPORT** (wrap existing output flags).

## Workflow requirements (per workflow, for implementation time)

| Workflow | Data displayed | Actions | Empty state | Error state | Success feedback |
|---|---|---|---|---|---|
| Open session | context header chips, session stats | select via searchable sidebar | "no sessions yet — start a capture" guidance | sidebar keeps last list + reconnect note | chips render, viewport loads |
| Trim | timeline, shaded region, timestamps | set start/end, apply, clear, undo | "capture has no trim yet" | inline reason (e.g. min>max) | trim chip, rebuild broadcast handled |
| Run Clean | histogram, params, removed-% | run, tune, re-run, toggle layer, compare runs | "never run — defaults suggested" | run error text on card | layer applies live, card flips to ✓ |
| Classify/Detect | label legend, colored cloud, mover list | run, toggle layer, param tune | "run Clean first" (dependency shown) | as above | legend + stats inline |
| Measure | m² per floor, wall table, viewport outlines | run, view, export JSON | "needs classify output" | as above | numbers on card + viewport labels |
| Export | artifact list w/ size | download PLY / session / artifacts | "nothing to export yet" | inline error | download starts, artifact listed |

## Non-goals (for now)

- No multi-user/collaboration, no auth, no capture-host remote control (the forwarder already
  handles capture; a start/stop capture panel is a later stage).
- No timeline memory rework (server-side time slicing stays deferred unless captures outgrow the
  client buffer — specced in `docs/notes/timeline-scrubbing-server-chunks.md`).
- No framework migration; the rail is plain DOM like the rest of the page.
