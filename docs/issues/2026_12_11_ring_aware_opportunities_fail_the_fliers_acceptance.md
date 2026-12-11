# Ring-aware per-voxel opportunities do not pass the fliers acceptance test — the ratio knob cannot separate solid from one-off for a moving sensor, and the implementation was reverted

**Date:** 2026-12-11  
**Component:** `src/chunk-store.ts` — observation counters (candidate design, not shipped)  
**Severity:** None in production — the candidate was reverted before commit; this records the negative result so the "Next" item in `docs/observation-filter.md` is answered with data instead of re-derived later.

---

## Observed symptom

The ring-aware design (count a per-voxel opportunity only when a laser ring band covers the voxel, instead of the chunk-level field-of-view count) was implemented and run against the acceptance scenario named in `docs/observation-filter.md` (`pcv-align-demo --fliers 0.02 --azimuth-steps 1800`, plus a `--fliers 0` control). The acceptance criterion: at a ratio that removes ≥ 90 % of fliers, wall loss must drop well below the hit-count filter's.

Result (`scripts/measure-filter.ts`, ring sweep stride 2, both scenes ~540k voxels):

| min ratio | solid (n≥10) lost, ring vs chunk | one-off (n=1) kept, ring vs chunk |
|---|---|---|
| 0.10 | 4.6 % vs 0.0 % | 17.5 % vs 13.2 % |
| 0.25 | 46.2 % vs 30.9 % | 9.1 % vs 6.2 % |
| 0.50 | 76.5 % vs 64.6 % | 6.1 % vs 3.5 % |

The ring-aware counter is worse on both axes: it loses more solid voxels and keeps more one-offs.

---

## Root cause

### In-band-but-unhit is irreducible for a voxel-cell sensor; band tuning trades the two failure modes against each other

A hit lands anywhere in the 4 cm voxel cell (≈ 0.46° at 5 m), so a wall voxel counts ring opportunities over the whole band width while being hit over roughly the sub-band the beam actually resolved — with sub-tiling bands (0.35× the 2° ring spacing ≈ ±0.7°) about half of every band is "in-band, never hit". That alone caps a solid wall's ring ratio near 0.5 for a *moving* sensor, whose elevation to a fixed voxel shifts continuously. Widening the bands inflates opportunities for fliers (good) but also for walls (bad); tightening them does the reverse. At the limit, a flier's (n, ro) statistics converge with a wall voxel's — a flier is a wall-quality return that simply never repeats — so no band width separates them. The signal that does is `n` alone, i.e. the hit-count filter the store already has.

Two secondary findings from the same session:

- The acceptance scenario's published trajectories differ between runs (0.7 % voxel-set overlap between two `--fliers 0` runs), so the doc's original cross-session flier labelling ("voxels only in the fliers session") no longer works; `scripts/measure-filter.ts` therefore measures the n-based populations directly.
- The literal "half a ring spacing" band from the doc's sketch would *tile* the VLP-16's span (16 rings, 2° spacing) and degenerate into the chunk-level counter; sub-tiling bands were used instead.

---

## Troubleshooting steps taken

1. **Implemented the candidate** — per-voxel `ro` accumulator (`.acc` v3, 80-byte records), ring-band sweep piggybacked on the field-of-view pass (inheriting `fovSequence` idempotency), serve-time ratio preferring the ring count with the chunk baseline as fallback, `RING_SWEEP_STRIDE` cost control (measured ≈ 17 ms/batch on the ingest bench at stride 1, ~9 at stride 2).
2. **Unit-tested the mechanics** — a single-ring session where the on-ring wall survives `min ratio 0.5` that the chunk-level ratio (4/16) fails; persistence roundtrip; 45 tests green.
3. **Ran the real acceptance** — the synthetic fliers scenario against a throwaway server; measured both counters on the same data; the candidate failed on both axes.
4. **Reverted the implementation** — `src/chunk-store.ts`, `src/server.ts`, `test/chunk-store.test.ts` restored; the measurement script kept (version-aware, reads v2 and v3 sidecars) and the doc's "Next" section updated with the measured answer.

---

## Fix

None to ship. The dynamics problem (walker, moved objects, entity detection) moves entirely to the
ray-evidence pass (`observation-filter.md` "Next": log-odds free-space casting in the alignment
sidecar, post-loop-closure), where "seen through after being hit" — not "aimed at but rarely hit" —
is the signal. The near-sensor walker shell (self-occlusion filter) is unaffected and remains cheap.

---

## Files changed

- `scripts/measure-filter.ts` — new; version-aware .acc measurement of the filter populations
- `docs/observation-filter.md` — "Next" section: the ring-aware item is marked measured-and-rejected with the numbers
- (candidate implementation in `src/chunk-store.ts`, `src/server.ts`, `test/chunk-store.test.ts` reverted before commit)
