# Derivation DAG Design: Captures, Map Runs, and Composable Stages

**Status:** Proposed design (2026-12-24)  
**Scope:** `pcv-proto`, `pcv-mapper`, `pcv-voxelstore`, `pcv-scene-server`, `public/viewer.js`  
**Resolves:** Finding 1 in `docs/claude_review_2.md` (0.25 m vs 0.10 m map collision) and establishes the stage contract for future segmentation/reconstruction pipelines.

---

## 1. Problem & Goal

Today a **capture** and a **map** are 1:1 in `pcv-scene-server` (`/home/daniel/pcv-scene-v2/<session_id>/chunks/`):

- Running `pcv-mapper` live at `0.10 m` on the 5070 J5005 runs at ~1.04× real time (verified on replay; slightly behind real time with no margin), whereas `0.25 m` keeps up comfortably for live preview.
- Re-mapping an existing capture at `0.10 m` currently fails for two reasons:
  1. `placed_msg_id` (`{capture_id}:placed:{spin_seq}` in `crates/pcv-proto/src/lib.rs:32`) collides with the broker's 600 s dedup window.
  2. `VoxelStore` keys chunks only by `session_id`, so a second map of the same walk cannot coexist with or replace the first without wiping the session.
- Downstream cleanup masks (`.pcvm`) are bound to a specific map's voxel grid. As we add floor/wall/ceiling detection, clustering, and 3D reconstruction, the order of operations and branching between derived runs will vary per recording.

**Goal:** Treat the immutable raw archive (`rig.pbseq`) as the **session (capture)**, make **SLAM mapping** the root derivation (`MapRun`), and allow arbitrary **stage DAGs** (`mask`, `labels`, `geometry`) to branch off any `MapRun` under the same session — so a user can:

1. Capture live at `0.25 m` with real-time headroom and sub-second preview.
2. Trigger a `0.10 m` (or alternate-parameter) `MapRun` after the fact from `rig.pbseq`.
3. Flip between `live-0.25m` and `refine-0.10m` inside the same session in the viewer.
4. Run a default cleanup preset (`cylinder exclusion` at map time → `ray-trace clean` → `floater cleanup`) or compose custom downstream chains (planes, clustering, meshing) per recording.

---

## 2. Core Data Model

```
Capture (session_id, immutable raw rig.pbseq in /home/daniel/pcv-recordings-v2/<id>/)
 └── MapRun (map_run_id, e.g. "live-0.25m" or "map-1798100000-0.10m")
      ├── chunks/*.pcvc       (v2 voxel grid with first_spin/last_spin)
      ├── trajectory.bin      (PCVT poses for GPU timeline scrubbing)
      ├── ray_counts.pcvr     (cached 3D DDA ray hit/pass counts for THIS map)
      ├── map.json            (MapRun metadata: params, status, spin counts, trim)
      ├── masks/<run_id>.pcvm (boolean keep/drop masks over THIS map's voxels)
      ├── labels/<run_id>.pcvl (future: u16/u32 class/cluster ID per voxel)
      ├── artifacts/<run_id>.* (future: planes.json, mesh.glb, cloud.ply)
      └── runs/<run_id>.json  (StageRun records forming a DAG via parent_run_id)
```

### Why `MapRun` is the root of each branch
A `.pcvm` mask addresses voxels by `(ChunkKey, local_key)` in a specific map's coordinate frame. Changing SLAM voxel size (`0.25 m` → `0.10 m`) shifts poses and voxel occupancy, so a mask from `live-0.25m` is invalid on `refine-0.10m`. Nesting `chunks/`, `trajectory.bin`, `ray_counts.pcvr`, `masks/`, `labels/`, and `runs/` under `maps/<map_run_id>/` makes that invariant structural: it is impossible to apply a mask or label set to the wrong map.

### Backward compatibility with existing sessions on disk
Existing sessions on `5070n1` (`walk-2026-12-20-221715`, `walk-2026-12-23-112457`) have `chunks/`, `trajectory.bin`, `masks/`, `runs/` directly under `<data_dir>/<session_id>/`. On startup, `VoxelStore::load_from_disk` treats a legacy top-level layout as `map_run_id = "default"` (or migrates it once into `maps/default/`), so existing data continues loading with zero manual work.

---

## 3. Proto & NATS Contract (`pcv-proto`, `pcv-mapper`, `pcv-scene-server`)

### `proto/pcv/v2/capture.proto`
Extend `PlacedCloud` (backwards-compatible proto3 additive fields):

```protobuf
message PlacedCloud {
  string          capture_id        = 1;
  uint64          spin_seq          = 2;
  uint64          timestamp_us      = 3;
  repeated double pose_t            = 4; // [tx, ty, tz] metres
  repeated double pose_q            = 5; // [qx, qy, qz, qw] unit quaternion
  uint32          point_count       = 6;
  bytes           points_xyzi_f32le = 7; // packed 16 B/point (x,y,z,intensity f32 LE)
  string          map_run_id        = 8; // empty -> "default" for legacy messages
  string          map_params_json   = 9; // optional, sent on first spin / metadata
}
```

### NATS subjects & message IDs (`crates/pcv-proto/src/lib.rs`)
- Keep `RIG_PLACED` stream subject `rig.<capture_id>.placed` (or `rig.<capture_id>.map.<map_run_id>.placed` — keeping `rig.<capture_id>.placed` with `map_run_id` inside the payload avoids changing stream subject filters).
- Update `placed_msg_id`:
  ```rust
  pub fn placed_msg_id(capture_id: &str, map_run_id: &str, spin_seq: u64) -> String {
      format!("{capture_id}:{map_run_id}:placed:{spin_seq}")
  }
  ```
  Each mapping run gets a unique `map_run_id` (e.g. `live-0.25m` for the live mapper, `map-<epoch_ms>` for offline refine runs), so re-mapping a capture never collides with the 600 s JetStream dedup window and never overwrites an earlier `MapRun`.

### Live default vs offline refine (`pcv-mapper`)
- **`pcv-mapper.service` (live):** Set `PCV_VOXEL_SIZE=0.25`, `PCV_RKO_THREADS=2`, `map_run_id = "live-0.25m"`. Guarantees real-time headroom on the 5070 J5005 during live walks.
- **Offline refine (`pcv-mapper --pbseq <path> --map-run-id <id> --voxel-size 0.10 ...`):** Spawned by `pcv-scene-server` (one job at a time via a semaphore so offline mapping never starves live capture) against `/home/daniel/pcv-recordings-v2/<capture_id>/rig.pbseq`. Publishes `PlacedCloud` messages tagged with the new `map_run_id` into `RIG_PLACED` (or streams directly into `VoxelStore` + writes `ray_counts.pcvr` on the fly — streaming directly to `RIG_PLACED` keeps ray-trace clean working identically for both live and offline maps).

---

## 4. Stage Artifact Contract (Ready for Segmentation & Reconstruction)

Every stage registered in `GET /pipeline/stages` declares its `input_kinds` and `output_kind`:

| `kind` | Produced by | On-disk artifact | Viewer / serve behavior |
|---|---|---|---|
| `map` | `pcv-mapper` (SLAM + cylinder exclusion) | `maps/<map_run_id>/{chunks,trajectory.bin,map.json}` | Selects active `MapRun` (`session_id` + `map_run_id`) |
| `mask` | `clean` (ray-trace), `floater`, future `streak` | `masks/<run_id>.pcvm` | Boolean keep/drop filter in `VoxelStore::derive_chunk` |
| `labels` | Future `planes` (floor/wall/ceiling RANSAC), `cluster` (DBSCAN/Euclidean) | `labels/<run_id>.pcvl` (chunk-indexed `u16` label ID + `labels/<run_id>.json` palette/names) | Served via `q8_chunk_v4` or parallel label attribute; viewer can color by label or toggle classes on GPU |
| `geometry` | `export` (`.ply`), future `mesh` / `plane_fit` | `artifacts/<run_id>.{ply,glb,json}` | Download link or Three.js overlay mesh/plane helper |

### Chaining & Presets
- `parent_run_id` already exists in `StartRunRequest` (`crates/pcv-scene-server/src/pipeline.rs:155`).
- Scope every `RunRecord` to `(session_id, map_run_id)` so a `StageRun` can only chain from a parent in the same `MapRun`.
- **Presets** (e.g. `"standard_clean"`: `clean(min_hits=2, max_pass_ratio=2.0)` → `floater(min_neighbors=3, radius=2)`) are just named `Vec<ChainStep>` templates sent to `POST /sessions/{id}/maps/{map_run_id}/runs` using the existing `chain` field.
- **Future segmentation chaining:** A `planes` or `cluster` stage reads the active `MapRun`'s chunks **filtered by `parent_run_id`'s `.pcvm` mask** (so floaters and transient body/walk-through points are already excluded before plane fitting or clustering), then emits a `.pcvl` label file (and optional `planes.json` geometry).

---

## 5. HTTP & WebSocket API Changes (`pcv-scene-server`)

All existing endpoints stay backward-compatible by defaulting `map_run_id` to the session's `default_map_run_id` (most recent completed `MapRun`, or `"live-0.25m"` during live capture):

- `GET /sessions` — returns each capture with `defaultMapRunId` and `maps: [{ mapRunId, voxelSize, status, pointBatches, createdAt }]`.
- `POST /sessions/{id}/maps` — launches an offline `pcv-mapper` job against `/home/daniel/pcv-recordings-v2/{id}/rig.pbseq` with `{ voxel_size, keep_body, heights, ... }`, returning `{ map_run_id, status: "running" }`.
- `DELETE /sessions/{id}/maps/{map_run_id}` — deletes one derived map branch without touching `rig.pbseq` or other map runs.
- `GET /sessions/{id}/trajectory?map_run_id=...`
- `GET`/`PUT`/`DELETE /sessions/{id}/trim?map_run_id=...`
- `GET`/`POST /sessions/{id}/runs?map_run_id=...`
- `WS /ws/view?session_id=...&map_run_id=...&lod=1&fmt=q8_chunk_v3` — `viewer_view` can also switch `map_run_id` on the same WebSocket connection (clears `vh.held`, sends new `viewer_session_state`, streams the new map's chunks immediately).

---

## 6. Viewer UI (`public/viewer.js`, `public/index.html`)

- **Session list** lists captures (`walk-2026-12-20-221715`), not duplicate map copies.
- **Map Run selector** at the top of the Pipeline Rail (and HUD): dropdown/pills showing available maps for the current capture (e.g. `live-0.25m` | `refine-0.10m`) plus a **`+ Refine 0.10 m`** button (or custom voxel size) when `rig.pbseq` is archived.
- Clicking another `MapRun` switches `activeMapRunId`, reloads `/trajectory` and `/runs` for that map, and sends a `viewer_view` with the new `map_run_id` — fast A/B comparison without losing camera position.
- **Default cleanup button** ("Run Standard Cleanup") runs `clean → floater` on the active `MapRun` in one click; individual stage cards remain available for parameter tuning and branching.

---

## 7. Implementation Plan (2 Vertical Slices)

### Slice A — Multi-Map Sessions & On-Demand `0.10 m` Refine (do first)
1. Add `map_run_id` (field 8) to `PlacedCloud` in `proto/pcv/v2/capture.proto` and update `placed_msg_id` in `pcv-proto`.
2. Key `VoxelStore` by `(session_id, map_run_id)` with disk layout `<data_dir>/<session_id>/maps/<map_run_id>/` and automatic fallback for legacy top-level session directories.
3. Scope `PipelineManager` (`runs/`, `masks/`, `ray_counts.pcvr`) by `(session_id, map_run_id)` and ensure masks reload lazily if a session is created after startup.
4. Add `POST /sessions/{id}/maps` to spawn `pcv-mapper --pbseq ... --map-run-id ... --voxel-size 0.10` (gated by a concurrency-1 semaphore), and switch `pcv-mapper.service` live default back to `PCV_VOXEL_SIZE=0.25`.
5. Add `map_run_id` switching + `+ Refine 0.10 m` button in `public/viewer.js`.
6. Verify on `5070n1`: live-style `0.25 m` and refined `0.10 m` coexist under `walk-2026-12-23-112457` and `walk-2026-12-20-221715`, A/B switch works without losing camera pose, and `clean → floater` works on both.

### Slice B — Label & Geometry Artifacts + First Segmentation Stage (do next)
1. Add `.pcvl` label storage + `labels` artifact kind to `pcv-voxelstore` and `pipeline.rs`.
2. Extend viewer shader/wire format to optionally color or toggle by voxel label ID on the GPU.
3. Implement first segmentation stage (e.g. RANSAC floor/wall/ceiling plane detection or Euclidean/DBSCAN clustering) consuming any parent `.pcvm` mask.
