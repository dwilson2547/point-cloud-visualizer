# Timeline scrubbing via server-side time-sliced chunks (Option 2)

If client-side batch-range playback (Option 1: `GET /sessions/:id/timeline` with
decimated `xyzi_q4_v2` batches in a single GPU buffer) hits browser memory or
load-time limits on multi-hour captures, the server-side alternative is:

1. **Track arrival sequence per voxel:** Add `first_sequence: number` to
   `VoxelAccumulator` in `src/chunk-store.ts` (and bump the `.acc` sidecar
   header version from `2` to `3`).
2. **Time-filtered LOD serving:** Add an optional `max_sequence?: number` to
   `ViewerViewMessage` (`src/protocol.ts`). When set, `deriveChunk` filters to
   voxels with `first_sequence <= max_sequence` (or replays `0..k` into a
   cached snapshot of the chunk store).
3. **Why deferred:** Requires changing the `.acc` binary layout and either
   re-deriving LOD chunks on every scrub or caching periodic chunk snapshots,
   whereas Option 1 gives 60 fps `setDrawRange` scrubbing with zero changes to
   the durable chunk store.
