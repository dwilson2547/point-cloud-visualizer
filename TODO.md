# TODO — point-cloud-visualizer (v2)

Open work for the v2 Rust + NATS JetStream + Derivation DAG system.
Completed milestones live in [`CHANGELOG.md`](CHANGELOG.md).

## Up Next

- [ ] **Slice C — Derivation DAG UI polish & presets**
  - Visual lineage / chain indicator in the Pipeline Rail showing `map -> clean -> floater -> planes -> clusters`.
  - One-click preset button (e.g. "Standard Cleanup + Planes + Clusters") that queues the common chain on the active map.
  - Optional 3D wireframe bounding boxes + cluster size/label hover tooltip in `public/viewer.js` using `artifacts/<run_id>.clusters.json`.
- [ ] **Live capture end-to-end validation with multi-map layout**
  - Run a fresh live walk from `3040tc-1` → `5070n1` to verify `pcv-archiver` (`rig.pbseq`) + `pcv-mapper` (`0.25 m` live) + `pcv-scene-server` (`maps/default/`) + offline `0.10 m` refine on a newly recorded session.
- [ ] **Segmentation quality iterations (optional)**
  - Evaluate `planes` + `clusters` on a `0.10 m` refined map and on outdoor/multi-floor walks.
  - Consider merging co-planar wall fragments or splitting oversized furniture clusters (e.g. touching desk + chair) with surface-normal discontinuities or vertical slicing.
- [ ] **Loop closure / offline pose graph (`alignment/`)**
  - Wire `alignment/` as an optional map-level stage or post-refine pass if multi-room drift becomes visible on longer walks.
