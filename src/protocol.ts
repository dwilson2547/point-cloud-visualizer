export const PROTOCOL_VERSION = 1;
export const POINT_FORMAT = 'xyz_rgb_i_v1';
export const POINT_STRIDE_BYTES = 18;
export const VIEWER_ROLE = 'viewer';
export const INGEST_ROLE = 'ingest';

// Raw-capture wire envelope (docs/protocol-v1.md § raw capture). When the forwarder
// declares an IMU stream (raw_capture.imu), every binary frame on the connection is
// [u8 kind][payload] so one connection can carry sensor packets and IMU records:
export const RAW_FRAME_KIND_PACKET = 0x01; // payload: one VLP-16 data packet
export const RAW_FRAME_KIND_IMU = 0x02; // payload: whole 20-byte IMU records
// The one IMU transport v1 supports: a BNO085 (canstream dongle chip) sampled by an
// ESP32, streaming SH-2 calibrated accel/gyro as fixed records.
export const RAW_IMU_FORMAT = 'bno085_v1';
export const IMU_RECORD_BYTES = 20;

export type ConnectionRole = typeof VIEWER_ROLE | typeof INGEST_ROLE;

export interface SessionMetadata {
  project_id?: string;
  site_id?: string;
  room_id?: string;
  // Sensor field of view for the observation counters (docs/observation-filter.md).
  // Missing fields fall back to the server defaults (a level VLP-16).
  sensor_fov?: {
    elevation_min_deg?: number;
    elevation_max_deg?: number;
    max_range_m?: number;
  };
  [key: string]: unknown;
}

export interface Pose {
  translation_m: [number, number, number];
  rotation_xyzw: [number, number, number, number];
}

export interface CreateSessionMessage {
  type: 'create_session';
  protocol_version: number;
  session_id: string;
  publisher_id: string;
  started_at: string;
  frame_id: string;
  units: string;
  metadata?: SessionMetadata;
  // Raw capture mode: this connection forwards raw sensor packets as binary WS
  // frames and the server runs odometry itself (docs/protocol-v1.md § raw capture).
  // Without raw_capture, binary frames are point-batch payloads with poses supplied
  // by the publisher, as before.
  raw_capture?: RawCaptureConfig;
}

export interface RawCaptureConfig {
  sensor: 'vlp16';
  calibration: { lasers: { laserId: number; verticalDegrees: number; rotationalDegrees?: number; distanceOffsetMeters?: number }[] };
  odometry?: {
    min_range?: number;
    max_range?: number;
    voxel_size?: number;
    minimum_points?: number;
    // Overrides the worker command (default: ODOM_WORKER_PYTHON or
    // clients/kiss-icp/.venv/bin/python -m pcv_kiss_icp.odom_worker).
    // Array form so tests can point at a stub.
    worker_command?: string[];
    worker_cwd?: string;
    // IMU-assisted deskew: gyro records from the tagged IMU stream are integrated
    // per spin and used to undo within-spin rotation before registration, and
    // KISS-ICP's own (delta-extrapolated) deskew is disabled to avoid a double
    // correction. Requires raw_capture.imu. Constants come from
    // scripts/analyze-imu-sync.ts against a synchronised motion capture.
    imu_deskew?: {
      // Sensor axis whose gyro tracks yaw in the lidar frame (default 'z').
      yaw_axis?: 'x' | 'y' | 'z';
      // +1 or -1: multiplies the yaw-axis gyro to get lidar-frame yaw rate.
      sign?: number;
      // Clock offset: imu_us = lidar_us + offset_us.
      offset_us?: number;
      // Online gyro-bias estimation (on by default when imu_deskew runs): the
      // BNO085's raw gyro carries a constant per-axis bias (+0.112 °/s on the
      // rig's z, measured 2026-12-15) that otherwise integrates into the yaw
      // prior — 76.5° over an 11-minute walk. Estimated from stationary
      // (ZUPT) windows with this EMA time constant in ms (default 10000).
      bias_tau_ms?: number;
      // A trailing gyro window whose per-axis mean rates are all within this
      // (rad/s) of a reference counts as stationary and feeds the bias EMA
      // (default 0.01 — means, not stds: the lidar's motor vibrates a parked rig
      // hard enough that gyro x stds reach 0.06 rad/s while its mean stays at the
      // bias). The reference is zero until five steady seconds in a row read the
      // same, which is also how a bias larger than this is found.
      bias_stationary_rad_s?: number;
    };
    // Gravity alignment: low-pass the accelerometer into a gravity reference and
    // level each spin's frame to it before registration (fights pitch/roll drift
    // and Z-wobble, and gives scene labeling a consistent "up"). Independent of
    // imu_deskew (accel vs gyro); requires raw_capture.imu.
    imu_gravity?: {
      // EMA time constant in ms (default 1500 — gravity is the slow reference;
      // faster constants start tracking hand motion instead of gravity).
      time_constant_ms?: number;
    };
  };
  // External IMU carried alongside the packets. When present, binary frames are
  // tagged envelopes and every IMU record is appended to the session's .imu
  // sidecar (log-lossless) for the odometry fusion path.
  imu?: {
    format: typeof RAW_IMU_FORMAT;
    // Mount rotation of the IMU on this lidar, IMU axes -> lidar axes (xyzw).
    // Used by imu_deskew and imu_gravity; omitted = axes aligned. The dual head
    // needs it: its lidars are tilted 45 deg and its IMU is not.
    lidar_from_imu_xyzw?: [number, number, number, number];
  };
}

export interface ResumeSessionMessage {
  type: 'resume_session';
  protocol_version: number;
  session_id: string;
  publisher_id: string;
  last_client_sequence: number;
  // A raw-capture publisher (the forwarder) resumes with the same raw_capture
  // block so the server rebuilds the journal/assembler/ack pipeline and the
  // capture continues in the same journal file. Omitted by point publishers.
  raw_capture?: RawCaptureConfig;
}

export interface PoseUpdateMessage {
  type: 'pose_update';
  session_id: string;
  publisher_id: string;
  sequence: number;
  timestamp: string;
  pose: Pose;
}

export interface PointBatchHeaderMessage {
  type: 'point_batch_header';
  session_id: string;
  publisher_id: string;
  sequence: number;
  timestamp: string;
  pose_sequence: number;
  point_count: number;
  point_format: string;
  encoding: 'binary_le';
  compression: 'none';
  stride_bytes: number;
  bounds_local?: {
    min: [number, number, number];
    max: [number, number, number];
  };
  // Worker state for this batch (raw-capture odometry only): the IMU paths that
  // actually ran and whether the prior gated ICP. Logged per batch so pipeline
  // health is inspectable offline, not just on the live health line.
  imu_deskew?: boolean;
  imu_gravity?: boolean;
  gated?: boolean;
  // The worker's current gyro-bias estimate (rad/s, sensor frame) when the
  // deskew path runs the bias estimator — the reference deskew and the yaw
  // prior subtract. Logged per batch so a capture's bias convergence is
  // inspectable offline.
  gyro_bias?: [number, number, number];
}

export interface CloseSessionMessage {
  type: 'close_session';
  session_id: string;
  publisher_id: string;
  sequence: number;
}

export interface ViewerJoinMessage {
  type: 'viewer_join';
  session_id: string;
}

// Sent by an LOD-mode viewer (throttled, on camera settle) so the server can pick a
// per-chunk detail level and cull chunks outside the view. Camera is in the session
// world frame; forward/up need not be normalized or orthogonal.
export interface ViewerViewMessage {
  type: 'viewer_view';
  session_id: string;
  position: [number, number, number];
  forward: [number, number, number];
  up: [number, number, number];
  fov_y_rad: number;
  viewport_px: [number, number]; // width, height
  near_m: number;
  far_m: number;
  // Optional serve-time observation filter for the base layer: voxels with fewer
  // than min_hits samples, or a hits/opportunities ratio below min_ratio, are not
  // sent. Omitted or {1, 0} means unfiltered.
  filter?: {
    min_hits?: number;
    min_ratio?: number;
    // Drop voxels named by the session's ray-traversal mask (written by
    // scripts/clean-session-rays.py --out-mask). No-op when no mask exists.
    ray_clean?: boolean;
  };
  // Live overlay control. `overlay: false` stops chunk_update entirely for this
  // viewer; otherwise each batch is culled to the points inside this view and, when
  // `overlay_max_points` is set, decimated to at most that many. Default: on,
  // unlimited.
  overlay?: boolean;
  overlay_max_points?: number;
  // `overlay_unculled: true` skips the per-point frustum culling (the cap still
  // applies): a live-frame viewer wants whole batches even when its camera looks at
  // one wall. Default: culled.
  overlay_unculled?: boolean;
}

export type ClientControlMessage =
  | CreateSessionMessage
  | ResumeSessionMessage
  | PoseUpdateMessage
  | PointBatchHeaderMessage
  | CloseSessionMessage
  | ViewerJoinMessage
  | ViewerViewMessage;

export interface SessionAckMessage {
  type: 'session_ack';
  session_id: string;
  accepted: boolean;
  server_sequence: number;
  resume_from_sequence: number;
  // Raw captures: how many frames of this session are in the recording. A forwarder that
  // comes back goes on with exactly the next one.
  received_frames?: number;
  viewer_endpoint: string;
}

// Raw captures: close_session has arrived behind this many recorded frames. The map may
// still be catching up.
export interface CloseAckMessage {
  type: 'close_ack';
  session_id: string;
  received_frames: number;
}

export interface PointBatchAckMessage {
  type: 'point_batch_ack';
  session_id: string;
  sequence: number;
  accepted_points: number;
  rejected_points: number;
}

export interface ErrorMessage {
  type: 'error';
  code: string;
  message: string;
  session_id?: string;
  retryable: boolean;
}

export interface ViewerSessionStateMessage {
  type: 'viewer_session_state';
  session_id: string;
  point_batches: number;
  total_points: number;
  last_sequence: number;
  last_pose_sequence: number | null;
}

export interface ChunkUpdateMessage {
  type: 'chunk_update';
  session_id: string;
  sequence: number;
  pose_sequence: number;
  point_count: number;
  point_format: string;
  stride_bytes: number;
  timestamp: string;
  // World transform for this batch's local-frame points. Viewers apply this to
  // place points in the session world frame (the disk chunk store applies the
  // same transform on the persistence path).
  pose: Pose;
}

// Sent to a viewer on join, once per source chunk, to bootstrap the accumulated
// world cloud from disk. Points are already world-frame (no pose — unlike the live
// chunk_update deltas, which carry local-frame points plus a pose to transform by).
export interface ChunkBootstrapMessage {
  type: 'chunk_bootstrap';
  session_id: string;
  point_count: number;
  point_format: string;
  stride_bytes: number;
}

// Sent to an LOD-mode viewer to (re)place a chunk's points at a chosen detail level.
// Carries chunk_key + level (unlike the anonymous chunk_bootstrap) so the viewer keys a
// GPU buffer per chunk and swaps it on refine/coarsen. Binary payload (world-frame
// points) follows, like the other chunk messages.
export interface ChunkLodMessage {
  type: 'chunk_lod';
  session_id: string;
  chunk_key: string;
  level: number;
  // Voxel edge length at this level, metres: the spacing of the served points, which the
  // viewer uses to size splats so neighbouring points close the surface.
  spacing_m: number;
  // The chunk's fine voxel count this keyframe reflects; deltas continue from it.
  version: number;
  point_count: number;
  point_format: string;
  stride_bytes: number;
  // For chunk-relative formats (q8_chunk_v2): the chunk origin and metres per step.
  origin?: [number, number, number];
  quantum?: number;
}

// Appends points to a chunk the viewer already holds at this level (a keyframe sent
// earlier by chunk_lod). Fused chunks only ever gain voxels, so a refresh is the new
// voxels since the viewer's version rather than the whole chunk again; the server
// falls back to a keyframe when the viewer's content would otherwise diverge.
export interface ChunkDeltaMessage {
  type: 'chunk_delta';
  session_id: string;
  chunk_key: string;
  level: number;
  spacing_m: number;
  version: number;
  point_count: number;
  point_format: string;
  stride_bytes: number;
  origin?: [number, number, number];
  quantum?: number;
}

// Tells an LOD-mode viewer a chunk has left the view; the viewer frees its buffer.
export interface ChunkDropMessage {
  type: 'chunk_drop';
  session_id: string;
  chunk_key: string;
}

// The session's fused cloud was rebuilt from its log (pose corrections applied or
// removed). Every chunk the viewer holds is stale, including its live overlay; it
// clears everything and the server re-sends the base layer for the current view.
export interface SessionRebuiltMessage {
  type: 'session_rebuilt';
  session_id: string;
  batches: number;
  chunks: number;
}

export type ServerMessage =
  | SessionAckMessage
  | CloseAckMessage
  | PointBatchAckMessage
  | ErrorMessage
  | ViewerSessionStateMessage
  | ChunkUpdateMessage
  | ChunkBootstrapMessage
  | ChunkLodMessage
  | ChunkDeltaMessage
  | ChunkDropMessage
  | SessionRebuiltMessage;

export function parseClientMessage(input: string): ClientControlMessage {
  const parsed = JSON.parse(input) as { type?: string };
  if (!parsed.type) {
    throw new Error('Missing message type');
  }
  return parsed as ClientControlMessage;
}

export function makeError(
  code: string,
  message: string,
  retryable: boolean,
  sessionId?: string,
): ErrorMessage {
  return {
    type: 'error',
    code,
    message,
    session_id: sessionId,
    retryable,
  };
}
