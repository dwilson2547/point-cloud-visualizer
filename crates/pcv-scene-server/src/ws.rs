//! Per-viewer WebSocket state, LOD frustum refresh, and dirty-chunk-only live push.

use std::collections::HashMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, RwLock};

use axum::extract::ws::{Message, WebSocket};
use chrono::Utc;
use futures_util::{SinkExt, StreamExt};
use serde::{Deserialize, Serialize};
use tokio::sync::mpsc;

use pcv_voxelstore::{
    build_frustum, encode_q4_overlay, select_chunk_level, ChunkKey, DerivedChunk, DerivedLabels,
    Frustum, ObservationFilter, ServeFormat, ViewCamera, VoxelStore, DEFAULT_TARGET_PX,
    FORMAT_XYZI_Q4_V2, STRIDE_XYZI_Q4_V2,
};

pub static NEXT_VIEWER_ID: AtomicU64 = AtomicU64::new(1);

/// Outbound messages for a single WebSocket viewer.
/// `Pair` keeps JSON header + binary payload atomic so `try_send` never splits a frame pair.
#[derive(Debug, Clone)]
pub enum ViewerOut {
    Text(String),
    Pair(String, Vec<u8>),
}

#[derive(Debug, Clone)]
pub struct ViewerHandle {
    #[allow(dead_code)]
    pub id: u64,
    pub session_id: String,
    pub map_run_id: String,
    pub format: ServeFormat,
    pub lod_mode: bool,
    pub frustum: Option<Frustum>,
    pub filter: ObservationFilter,
    pub label_run_id: Option<String>,
    pub overlay: bool,
    pub overlay_max_points: Option<usize>,
    pub overlay_unculled: bool,
    /// Per-chunk `(level, version)` currently held by this viewer.
    pub held: HashMap<ChunkKey, (u8, usize)>,
    pub tx: mpsc::Sender<ViewerOut>,
    pub dropped_frames: u64,
}

impl ViewerHandle {
    pub fn try_send(&mut self, msg: ViewerOut) -> bool {
        match self.tx.try_send(msg) {
            Ok(()) => true,
            Err(mpsc::error::TrySendError::Full(_)) => {
                self.dropped_frames += 1;
                false
            }
            Err(mpsc::error::TrySendError::Closed(_)) => false,
        }
    }

    pub fn send_derived(&mut self, session_id: &str, map_run_id: &str, d: DerivedChunk) -> bool {
        let msg_type = if d.is_delta { "chunk_delta" } else { "chunk_lod" };
        let hdr = serde_json::json!({
            "type": msg_type,
            "session_id": session_id,
            "map_run_id": map_run_id,
            "chunk_key": d.chunk_key.as_wire_key(),
            "level": d.level,
            "spacing_m": d.spacing_m,
            "version": d.version,
            "point_count": d.point_count,
            "point_format": d.format.as_str(),
            "stride_bytes": d.format.stride_bytes(),
            "origin": d.origin,
            "quantum": d.quantum,
        });
        let ok = self.try_send(ViewerOut::Pair(hdr.to_string(), d.payload));
        if ok {
            self.held.insert(d.chunk_key, (d.level, d.version));
        }
        ok
    }

    pub fn send_labels(
        &mut self,
        session_id: &str,
        map_run_id: &str,
        label_run_id: &str,
        dl: DerivedLabels,
    ) -> bool {
        let hdr = serde_json::json!({
            "type": "chunk_labels",
            "session_id": session_id,
            "map_run_id": map_run_id,
            "chunk_key": dl.chunk_key.as_wire_key(),
            "level": dl.level,
            "version": dl.version,
            "label_run_id": label_run_id,
            "point_count": dl.point_count,
        });
        self.try_send(ViewerOut::Pair(hdr.to_string(), dl.payload))
    }

    /// Push live `chunk_update` overlay + ONLY dirty chunks touched by this spin (no O(map) scan).
    pub fn push_live_spin(
        &mut self,
        store: &VoxelStore,
        session_id: &str,
        map_run_id: &str,
        spin_seq: u64,
        timestamp_us: u64,
        pose_t: [f64; 3],
        pose_q: [f64; 4],
        points_xyzi_f32le: &[u8],
        touched_keys: &[ChunkKey],
    ) {
        if self.session_id != session_id || self.map_run_id != map_run_id {
            return;
        }

        // 0. Live trajectory pose for DVR-style timeline scrubbing during capture.
        let traj_msg = serde_json::json!({
            "type": "trajectory_point",
            "session_id": session_id,
            "map_run_id": map_run_id,
            "spin_seq": spin_seq,
            "timestamp_us": timestamp_us,
            "pose": {
                "translation_m": pose_t,
                "rotation_xyzw": pose_q,
            },
        });
        self.try_send(ViewerOut::Text(traj_msg.to_string()));

        // 1. Live overlay (if enabled).
        if self.overlay {
            let frustum_opt = if self.overlay_unculled {
                None
            } else {
                self.frustum.as_ref()
            };
            let (payload, count) = encode_q4_overlay(
                points_xyzi_f32le,
                pose_t,
                pose_q,
                frustum_opt,
                self.overlay_max_points,
            );
            if count > 0 {
                let hdr = serde_json::json!({
                    "type": "chunk_update",
                    "session_id": session_id,
                    "map_run_id": map_run_id,
                    "sequence": spin_seq,
                    "pose_sequence": spin_seq,
                    "point_count": count,
                    "point_format": FORMAT_XYZI_Q4_V2,
                    "stride_bytes": STRIDE_XYZI_Q4_V2,
                    "timestamp": Utc::now().to_rfc3339(),
                    "pose": {
                        "translation_m": pose_t,
                        "rotation_xyzw": pose_q,
                    },
                });
                self.try_send(ViewerOut::Pair(hdr.to_string(), payload));
            }
        }

        // 2. Dirty-chunk-only base layer refresh (O(touched_keys), never O(map)!).
        if !self.lod_mode {
            return;
        }
        let Some(frustum) = self.frustum.clone() else {
            return;
        };
        let Some(sess) = store.get_map(session_id, map_run_id) else {
            return;
        };

        for &key in touched_keys {
            let Some(chunk) = sess.chunks.get(&key) else {
                continue;
            };
            let Some(level) =
                select_chunk_level(&chunk.aabb, &frustum, &store.ladder, DEFAULT_TARGET_PX)
            else {
                continue;
            };
            let since_ver = self
                .held
                .get(&key)
                .and_then(|&(held_lvl, ver)| if held_lvl == level { Some(ver) } else { None });
            if let Some(derived) = store.derive_chunk(
                session_id,
                map_run_id,
                key,
                level,
                &self.filter,
                since_ver,
                self.format,
            ) {
                self.send_derived(session_id, map_run_id, derived);
            }
        }
    }

    /// Re-evaluate visible chunks for this viewer on `viewer_view` camera/filter update.
    pub fn apply_view(&mut self, store: &VoxelStore, msg: ViewerViewMsg) {
        let new_filter = match msg.filter {
            Some(f) => ObservationFilter {
                min_hits: f.min_hits.unwrap_or(1),
                min_ratio: f.min_ratio.unwrap_or(0.0),
                ray_clean: f.ray_clean.unwrap_or(false),
                mask_id: f.mask_id.filter(|s| !s.is_empty()),
            },
            None => ObservationFilter::default(),
        };
        let filter_changed = new_filter != self.filter;
        self.filter = new_filter;
        let new_label_run_id = msg.label_run_id.filter(|s| !s.is_empty());
        let label_changed = new_label_run_id != self.label_run_id;
        self.label_run_id = new_label_run_id;
        if let Some(ov) = msg.overlay {
            self.overlay = ov;
        }
        self.overlay_max_points = msg.overlay_max_points;
        self.overlay_unculled = msg.overlay_unculled.unwrap_or(false);

        let cam = ViewCamera {
            position: msg.position,
            forward: msg.forward,
            up: msg.up,
            fov_y_rad: msg.fov_y_rad,
            viewport_px: msg.viewport_px,
            near_m: msg.near_m,
            far_m: msg.far_m,
        };
        let frustum = build_frustum(&cam);
        self.frustum = Some(frustum.clone());

        let Some(sess) = store.get_map(&self.session_id, &self.map_run_id) else {
            return;
        };

        // Drop chunks that left the frustum.
        let mut to_drop = Vec::new();
        for &key in self.held.keys() {
            let visible = sess.chunks.get(&key).and_then(|ch| {
                select_chunk_level(&ch.aabb, &frustum, &store.ladder, DEFAULT_TARGET_PX)
            });
            if visible.is_none() {
                to_drop.push(key);
            }
        }
        for key in to_drop {
            self.held.remove(&key);
            let drop_msg = serde_json::json!({
                "type": "chunk_drop",
                "session_id": self.session_id,
                "map_run_id": self.map_run_id,
                "chunk_key": key.as_wire_key(),
            });
            self.try_send(ViewerOut::Text(drop_msg.to_string()));
        }

        // Send new / refined / coarsened / updated chunks in view, nearest-to-camera first.
        let mut visible_chunks: Vec<(ChunkKey, u8, f64)> = Vec::new();
        for (&key, ch) in &sess.chunks {
            if let Some(level) =
                select_chunk_level(&ch.aabb, &frustum, &store.ladder, DEFAULT_TARGET_PX)
            {
                let cx = 0.5 * (ch.aabb.min[0] + ch.aabb.max[0]) - cam.position[0];
                let cy = 0.5 * (ch.aabb.min[1] + ch.aabb.max[1]) - cam.position[1];
                let cz = 0.5 * (ch.aabb.min[2] + ch.aabb.max[2]) - cam.position[2];
                visible_chunks.push((key, level, cx * cx + cy * cy + cz * cz));
            }
        }
        visible_chunks.sort_by(|a, b| a.2.total_cmp(&b.2));

        for (key, level, _) in visible_chunks {
            let since_ver = if filter_changed {
                None
            } else {
                self.held.get(&key).and_then(|&(held_lvl, ver)| {
                    if held_lvl == level {
                        Some(ver)
                    } else {
                        None
                    }
                })
            };
            let sid = self.session_id.clone();
            let mid = self.map_run_id.clone();
            let sent_chunk = if let Some(derived) = store.derive_chunk(
                &sid,
                &mid,
                key,
                level,
                &self.filter,
                since_ver,
                self.format,
            ) {
                self.send_derived(&sid, &mid, derived)
            } else {
                false
            };
            if sent_chunk || label_changed {
                if let Some(lid) = self.label_run_id.clone() {
                    if let Some(dl) =
                        store.derive_chunk_labels(&sid, &mid, key, level, &self.filter, &lid)
                    {
                        self.send_labels(&sid, &mid, &lid, dl);
                    }
                }
            }
        }
    }
}

#[derive(Debug, Deserialize)]
struct ClientEnvelope {
    #[serde(rename = "type")]
    kind: String,
}

#[derive(Debug, Deserialize)]
struct ViewerFilterMsg {
    min_hits: Option<u32>,
    min_ratio: Option<f32>,
    ray_clean: Option<bool>,
    mask_id: Option<String>,
}

#[derive(Debug, Deserialize)]
pub struct ViewerViewMsg {
    pub session_id: Option<String>,
    pub map_run_id: Option<String>,
    pub position: [f64; 3],
    pub forward: [f64; 3],
    pub up: [f64; 3],
    pub fov_y_rad: f64,
    pub viewport_px: [f64; 2],
    pub near_m: f64,
    pub far_m: f64,
    filter: Option<ViewerFilterMsg>,
    pub label_run_id: Option<String>,
    overlay: Option<bool>,
    overlay_max_points: Option<usize>,
    overlay_unculled: Option<bool>,
}

#[derive(Debug, Serialize)]
struct ViewerSessionStateMsg<'a> {
    #[serde(rename = "type")]
    kind: &'static str,
    session_id: &'a str,
    map_run_id: &'a str,
    point_batches: u64,
    total_points: u64,
    last_sequence: u64,
    last_pose_sequence: Option<u64>,
}

fn send_session_state(
    tx: &mpsc::Sender<ViewerOut>,
    store: &VoxelStore,
    session_id: &str,
    map_run_id: &str,
) {
    let state_msg = if let Some(sess) = store.get_map(session_id, map_run_id) {
        ViewerSessionStateMsg {
            kind: "viewer_session_state",
            session_id,
            map_run_id,
            point_batches: sess.summary.point_batches,
            total_points: sess.summary.total_points,
            last_sequence: sess.summary.last_sequence,
            last_pose_sequence: sess.summary.last_pose_sequence,
        }
    } else {
        ViewerSessionStateMsg {
            kind: "viewer_session_state",
            session_id,
            map_run_id,
            point_batches: 0,
            total_points: 0,
            last_sequence: 0,
            last_pose_sequence: None,
        }
    };
    let _ = tx.try_send(ViewerOut::Text(serde_json::to_string(&state_msg).unwrap()));
}

pub async fn handle_viewer_ws(
    socket: WebSocket,
    session_id: String,
    map_run_id: Option<String>,
    lod_mode: bool,
    format: ServeFormat,
    store: Arc<RwLock<VoxelStore>>,
    viewers: Arc<RwLock<HashMap<u64, ViewerHandle>>>,
) {
    let viewer_id = NEXT_VIEWER_ID.fetch_add(1, Ordering::Relaxed);
    let (tx, mut rx) = mpsc::channel::<ViewerOut>(4096);

    let resolved_map_run_id = {
        let st = store.read().unwrap();
        map_run_id
            .filter(|s| !s.is_empty())
            .or_else(|| st.default_map_run_id(&session_id))
            .unwrap_or_else(|| "default".into())
    };

    let handle = ViewerHandle {
        id: viewer_id,
        session_id: session_id.clone(),
        map_run_id: resolved_map_run_id.clone(),
        format,
        lod_mode,
        frustum: None,
        filter: ObservationFilter::default(),
        label_run_id: None,
        overlay: true,
        overlay_max_points: None,
        overlay_unculled: false,
        held: HashMap::new(),
        tx: tx.clone(),
        dropped_frames: 0,
    };

    {
        let mut map = viewers.write().unwrap();
        map.insert(viewer_id, handle);
    }

    // Send initial viewer_session_state.
    {
        let st = store.read().unwrap();
        send_session_state(&tx, &st, &session_id, &resolved_map_run_id);
    }

    let (mut ws_sink, mut ws_stream) = socket.split();

    // Dedicated writer task so outbound sends never stall inbound view updates.
    let writer = tokio::spawn(async move {
        while let Some(item) = rx.recv().await {
            match item {
                ViewerOut::Text(s) => {
                    if ws_sink.send(Message::Text(s.into())).await.is_err() {
                        break;
                    }
                }
                ViewerOut::Pair(hdr, bin) => {
                    if ws_sink.send(Message::Text(hdr.into())).await.is_err() {
                        break;
                    }
                    if ws_sink.send(Message::Binary(bin.into())).await.is_err() {
                        break;
                    }
                }
            }
        }
    });

    while let Some(Ok(msg)) = ws_stream.next().await {
        match msg {
            Message::Text(text) => {
                if let Ok(env) = serde_json::from_str::<ClientEnvelope>(&text) {
                    if env.kind == "viewer_view" {
                        if let Ok(view_msg) = serde_json::from_str::<ViewerViewMsg>(&text) {
                            let st = store.read().unwrap();
                            let mut map = viewers.write().unwrap();
                            if let Some(vh) = map.get_mut(&viewer_id) {
                                let mut target_changed = false;
                                if let Some(ref sid) = view_msg.session_id {
                                    if sid != &vh.session_id {
                                        vh.session_id = sid.clone();
                                        vh.map_run_id = view_msg
                                            .map_run_id
                                            .clone()
                                            .filter(|s| !s.is_empty())
                                            .or_else(|| st.default_map_run_id(sid))
                                            .unwrap_or_else(|| "default".into());
                                        target_changed = true;
                                    }
                                }
                                if let Some(ref mid) = view_msg.map_run_id {
                                    if !mid.is_empty() && mid != &vh.map_run_id {
                                        vh.map_run_id = mid.clone();
                                        target_changed = true;
                                    }
                                }
                                if target_changed {
                                    vh.held.clear();
                                    send_session_state(&vh.tx, &st, &vh.session_id, &vh.map_run_id);
                                }
                                vh.apply_view(&st, view_msg);
                            }
                        }
                    }
                }
            }
            Message::Close(_) => break,
            _ => {}
        }
    }

    writer.abort();
    {
        let mut map = viewers.write().unwrap();
        map.remove(&viewer_id);
    }
}
