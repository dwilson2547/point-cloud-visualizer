# Camera, Color Projection, 3D Semantics & 3DGS Roadmap

> **Status:** ⬜ planned (tabled 2026-12-25 while core LiDAR mapping/tracking is refined).
> Hardware and performance claims below for the Wyse 3040 are verified from
> [`wyse-3040-capture-host.md`](./wyse-3040-capture-host.md); all camera/vision pipeline items are ⬜ planned.

## Why the v2 pipeline supports this cleanly

- **Metric 10 Hz trajectory:** `pcv-mapper` already outputs a gravity-aligned 6-DoF pose per spin (`PlacedCloud.pose_t`/`pose_q`, persisted trajectory), removing the need for COLMAP SfM on textureless indoor walls and fixing metric scale automatically.
- **RGB-ready wire formats:** the `pcv-voxelstore` point encoders (`q8_chunk_v2`/`v3`, `xyz_rgb_i_v1`) already carry `r, g, b` bytes per point, filled from intensity by `range_rgb()` today. The stored `VoxelEntry` holds no colour (checked 2026-12-26), so colour needs its own layer; chained derivation stages under `maps/<map_run_id>/runs/<run_id>/` are the place for it.
- **Decoupled NATS JetStream bus:** heavy GPU consumers (segmentation, 3DGS training) can run on a desktop GPU host against `5070n1.local` without adding load to the Wyse 3040 or `pcv-mapper`.

## Wyse 3040 capture constraints

All four USB ports on `3040tc-1` are occupied (`lidar-b` USB NIC, ESP32 IMU, USB Wi-Fi on the three USB 2.0 ports; buffer SSD on the front USB 3.0 port), and the host is an Atom x5-Z8350 with 1.8 GiB RAM.

- ⬜ **No 30 fps video or software encoding on the 3040.** Capture **2–4 fps hardware-MJPEG stills** from a wide-angle (90°–120° FOV), fast/global-shutter UVC camera with locked exposure/WB. At walking speed (~1 m/s), crisp 2–4 fps stills beat motion-blurred 30 fps video and stay around ~1–3 MB/s with minimal Atom CPU.
- ⬜ **Keep cameras off the USB 2.0 bus** shared with `lidar-b` and Wi-Fi; use a powered USB 3.0 hub on the front port alongside the buffer SSD.
- ⬜ **Timestamp in the same clock domain:** read V4L2 kernel `DQBUF` `CLOCK_MONOTONIC` timestamps so camera frames interpolate directly against `pcv-mapper`'s LiDAR/IMU trajectory.
- ⬜ **Separate NATS stream (`RIG_CAM`):** never mix camera JPEGs into `RIG_RAW`, keeping LiDAR/IMU batch sizes and mapper latency unaffected.

## Phased build order

### Phase 1 — Single rigid camera + `RIG_CAM` capture & calibration (⬜ planned)
- Mount one wide-angle UVC MJPEG camera rigidly to the dual-VLP-16 carrier.
- Add a lightweight V4L2 publisher (`pcv-cam-forwarder` or a dedicated thread) publishing 2–4 fps JPEGs + `CLOCK_MONOTONIC` timestamps to `RIG_CAM`.
- Extend `pcv-archiver` to write `cam_0/*.jpg` and `frames.jsonl` into the existing session archive directory.
- Calibrate once: camera intrinsics (`K`, distortion) via OpenCV checkerboard, and rigid camera-to-LiDAR extrinsics (`T_cam_lidar`).

### Phase 2 — Point color projection (⬜ planned)
- Interpolate camera poses from `pcv-mapper`'s trajectory at each frame's timestamp, project surviving voxels (post-`floater` mask) into nearest camera views with Z-buffer occlusion checks, and fuse the samples per voxel as designed in [`voxel-color-fusion.md`](./voxel-color-fusion.md) (a weighted two-slot estimate, not the last or nearest colour).
- **Calibration gate:** color projection doubles as the sharpest visual test of intrinsics, `T_cam_lidar`, and timestamp sync — any error shows up immediately as color ghosting on doorframes and edges.

### Phase 3 — 2D instance segmentation → 3D semantic labels (⬜ planned)
- Skip bare ResNet (whole-image classification only). Run an off-the-shelf 2D instance segmenter (**YOLOv11-seg** or **Grounded-SAM2**) on keyframes on a GPU host.
- Project 2D instance masks onto existing 3D `clusters` and `planes` with multi-view voting across frames to emit semantic 3D labels (`bed`, `tv`, `chair`, etc.) as a derivation DAG stage.

### Phase 4 — 3D Gaussian Splatting (⬜ planned)
- Export the session to COLMAP format: `cameras.txt` (intrinsics), `images.txt` (interpolated RKO-LIO poses × `T_cam_lidar`), and `points3D.ply` (cleaned LiDAR cloud).
- Train with `gsplat` / Nerfstudio `splatfacto` on a desktop GPU, initializing directly from the metric LiDAR cloud and poses to skip COLMAP SfM.
