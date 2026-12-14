# Viewer sessions list fails to load due to Temporal Dead Zone ReferenceError in `viewer.js`

**Date:** 2026-12-14  
**Component:** `public/viewer.js` — `animate`, `applyVisibility`, timeline initialization  
**Severity:** High — prevented the viewer from loading the sessions list or running WebSocket/render loops.

---

## Observed symptom

After adding the timeline scrubber UI, opening `http://localhost:8080` left the sessions sidebar empty and the HUD stuck on `disconnected`.

---

## Root cause

### `animate()` executed `applyVisibility()` before `timelineAccumPoints` was initialized

`animate()` was invoked immediately at script top level, which called `render()` → `renderRegion()` → `applyVisibility()`. `applyVisibility()` referenced `timelineAccumPoints` and `timelineFramePoints`, whose `const` declarations were placed further down in `public/viewer.js` (after `animate()`), throwing a Temporal Dead Zone `ReferenceError` and aborting module execution before `refreshSessions()` was reached.

---

## Troubleshooting steps taken

1. **Checked `GET /sessions` and syntax** — `node --check public/viewer.js` passed and `curl http://localhost:8080/sessions` returned `200 OK` with all 43 sessions, ruling out a backend or syntax failure.
2. **Inspected initialization order in `public/viewer.js`** — found `animate()` at line ~795 calling `applyVisibility()`, while `const timelineAccumPoints` was declared at line ~906.

---

## Fix

### `public/viewer.js` — hoist timeline Three.js object declarations above `applyVisibility()`

Moved `timelineGeometry`, `timelineAccumPoints`, `timelineFramePoints`, `timelineTrajGeometry`, `timelineTrajLine`, `timelineSensorAxes`, and the timeline state variables immediately below `let timelineActive = false;` before `applyVisibility()` and `animate()`.

---

## Files changed

- `public/viewer.js` — timeline Three.js object declarations
