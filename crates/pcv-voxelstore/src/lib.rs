pub mod colors;
pub mod formats;
pub mod labels;
pub mod lod;
pub mod mask;
pub mod store;

pub use colors::{
    linear_to_srgb8, quantise_weight, sample_hash, srgb8_to_linear, ColorReservoir, ColorSample,
    ResolvedColor, VoxelColors, CLUSTER_DIST, RESERVOIR_N,
};
pub use formats::{
    encode_q4_overlay, encode_q8_chunk, encode_q8_chunk_v3, encode_xyz_rgb_i_v1, range_rgb,
    ServeFormat, FORMAT_Q8_CHUNK_V2, FORMAT_Q8_CHUNK_V3, FORMAT_XYZI_Q4_V2, FORMAT_XYZ_RGB_I_V1,
    STRIDE_Q8_CHUNK_V2, STRIDE_Q8_CHUNK_V3, STRIDE_XYZI_Q4_V2, STRIDE_XYZ_RGB_I_V1,
};
pub use labels::{
    default_cluster_classes, default_plane_classes, segment_clusters, segment_planes,
    ClusterGeometry, ClusterSegmentSummary, LabelClass, PlaneGeometry, PlaneSegmentSummary,
    VoxelLabels, LABEL_CEILING, LABEL_FLOOR, LABEL_OTHER_PLANE, LABEL_UNLABELED, LABEL_WALL,
};
pub use lod::{
    build_frustum, frustum_contains_aabb, frustum_contains_point, level_for_voxel,
    nearest_distance_to_aabb, select_chunk_level, Aabb, Frustum, LodLadder, ViewCamera,
    DEFAULT_TARGET_PX,
};
pub use mask::{
    apply_floater_cleanup, apply_occlusion_threshold, apply_ray_threshold, export_ply,
    ExportPlySummary, FloaterCleanSummary, OcclusionCleanSummary, OcclusionCounts, OcclusionTracer,
    RayCleanSummary, RayCounts, RayTracer, VoxelMask,
};
pub use store::{
    deserialize_trajectory, dir_size_bytes, serialize_trajectory, write_checkpoints_to_disk,
    CheckpointTask, Chunk, ChunkKey, DerivedChunk, DerivedLabels, FuseResult, MapKey,
    ObservationFilter, SessionData, SessionSummary, TrajectoryPose, VoxelEntry, VoxelStore,
    DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS,
};

#[cfg(test)]
mod tests {
    use super::*;

    fn pack_xyzi(pts: &[(f32, f32, f32, f32)]) -> Vec<u8> {
        let mut out = Vec::with_capacity(pts.len() * 16);
        for &(x, y, z, i) in pts {
            out.extend_from_slice(&x.to_le_bytes());
            out.extend_from_slice(&y.to_le_bytes());
            out.extend_from_slice(&z.to_le_bytes());
            out.extend_from_slice(&i.to_le_bytes());
        }
        out
    }

    #[test]
    fn fuses_tracks_dirty_chunks_and_emits_q8_delta() {
        let mut store = VoxelStore::new(DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS);
        let id_q = [0.0, 0.0, 0.0, 1.0];

        let b0 = pack_xyzi(&[(0.10, 0.10, 0.10, 100.0), (0.11, 0.10, 0.10, 120.0), (2.50, 0.10, 0.10, 200.0)]);
        let r0 = store.fuse_placed_cloud("s1", "live", 0, 1_000_000, [0.0, 0.0, 0.0], id_q, &b0);
        assert_eq!(r0.accepted_points, 3);
        assert_eq!(r0.touched_keys.len(), 2); // (0,0,0) and (1,0,0)

        let key0 = ChunkKey { cx: 0, cy: 0, cz: 0 };
        let d0 = store
            .derive_chunk("s1", "live", key0, 3, &ObservationFilter::default(), None, ServeFormat::Q8ChunkV2)
            .unwrap();
        assert!(!d0.is_delta);
        assert_eq!(d0.point_count, 1); // first two points collapsed into same 4cm voxel
        assert_eq!(d0.version, 1);
        assert_eq!(d0.payload.len(), 7);

        // Second spin adds a new voxel ONLY in chunk (0,0,0) -> touched_keys has len 1, delta has 1 pt
        let b1 = pack_xyzi(&[(0.50, 0.50, 0.50, 180.0)]);
        let r1 = store.fuse_placed_cloud("s1", "live", 1, 1_100_000, [0.0, 0.0, 0.0], id_q, &b1);
        assert_eq!(r1.touched_keys, vec![key0]);

        let d1 = store
            .derive_chunk("s1", "live", key0, 3, &ObservationFilter::default(), Some(d0.version), ServeFormat::Q8ChunkV2)
            .unwrap();
        assert!(d1.is_delta);
        assert_eq!(d1.point_count, 1);
        assert_eq!(d1.version, 2);
    }

    #[test]
    fn checkpoint_and_reload_round_trip() {
        let tmp = tempfile::tempdir().unwrap();
        let mut store = VoxelStore::new(DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS);
        let b0 = pack_xyzi(&[(0.2, 0.3, 0.4, 150.0), (2.2, -0.3, 0.1, 90.0)]);
        store.fuse_placed_cloud("walk-test", "live", 0, 1_000_000, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0], &b0);

        let tasks = store.drain_dirty_checkpoints();
        assert_eq!(tasks.len(), 1);
        let written = write_checkpoints_to_disk(tmp.path(), &tasks).unwrap();
        assert!(written > 0);
        // Draining again with no new data yields nothing
        assert!(store.drain_dirty_checkpoints().is_empty());

        let mut store2 = VoxelStore::new(DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS);
        let loaded = store2.load_from_disk(tmp.path()).unwrap();
        assert_eq!(loaded, 2);
        assert_eq!(store2.get_map("walk-test", "live").unwrap().summary.total_points, 2);
    }

    #[test]
    fn frustum_culling_and_lod_selection() {
        let cam = ViewCamera {
            position: [0.0, 0.0, 0.0],
            forward: [1.0, 0.0, 0.0],
            up: [0.0, 0.0, 1.0],
            fov_y_rad: std::f64::consts::FRAC_PI_3,
            viewport_px: [1280.0, 720.0],
            near_m: 0.1,
            far_m: 100.0,
        };
        let frustum = build_frustum(&cam);
        let ladder = LodLadder { fuse_voxel_m: 0.04, num_levels: 4 };

        let near_box = Aabb { min: [2.0, -1.0, -1.0], max: [4.0, 1.0, 1.0] };
        let far_box = Aabb { min: [50.0, -1.0, -1.0], max: [52.0, 1.0, 1.0] };
        let behind_box = Aabb { min: [-10.0, -1.0, -1.0], max: [-8.0, 1.0, 1.0] };

        let l_near = select_chunk_level(&near_box, &frustum, &ladder, DEFAULT_TARGET_PX).unwrap();
        let l_far = select_chunk_level(&far_box, &frustum, &ladder, DEFAULT_TARGET_PX).unwrap();
        assert_eq!(l_near, 3);
        assert!(l_far < l_near);
        assert!(select_chunk_level(&behind_box, &frustum, &ladder, DEFAULT_TARGET_PX).is_none());
    }
}
