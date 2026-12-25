mod pipeline;
mod ws;

use std::collections::HashMap;
use std::fs::{File, OpenOptions};
use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, RwLock};
use std::time::Duration;

use anyhow::Result;
use async_nats::jetstream::{self, stream};
use axum::extract::{Path as AxumPath, Query, State, WebSocketUpgrade};
use axum::http::{header, StatusCode};
use axum::response::IntoResponse;
use axum::routing::{delete, get, post};
use axum::{Json, Router};
use clap::Parser;
use futures_util::StreamExt;
use prost::Message as _;
use serde::Deserialize;
use tower_http::cors::CorsLayer;
use tower_http::services::ServeDir;

use pcv_proto::v2::map_run_meta::Event as MapMetaEvent;
use pcv_proto::v2::{MapRunMeta, PlacedCloud};
use pcv_proto::NATS_STREAM_PLACED;
use pcv_voxelstore::{
    dir_size_bytes, write_checkpoints_to_disk, MapKey, ServeFormat, VoxelStore,
    DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS,
};

use crate::pipeline::{registered_stages, PipelineManager, RunRecord, StartRunRequest};
use crate::ws::{handle_viewer_ws, ViewerHandle, ViewerOut};

#[derive(Parser, Debug, Clone)]
#[command(name = "pcv-scene-server", about = "PCV v2 native voxel store + HTTP/WS viewer server")]
struct Cli {
    #[arg(long, env = "PCV_NATS_URL", default_value = "nats://127.0.0.1:4222")]
    nats_url: String,

    #[arg(long, env = "PCV_SCENE_LISTEN", default_value = "0.0.0.0:8088")]
    listen: SocketAddr,

    #[arg(long, env = "PCV_SCENE_DATA_DIR", default_value = "/home/daniel/pcv-scene-v2")]
    data_dir: PathBuf,

    #[arg(long, env = "PCV_RECORDINGS_DIR", default_value = "/home/daniel/pcv-recordings-v2")]
    recordings_dir: PathBuf,

    #[arg(long, env = "PCV_MAPPER_BIN", default_value = "/usr/local/bin/pcv-mapper")]
    mapper_bin: PathBuf,

    #[arg(
        long,
        env = "PCV_PUBLIC_DIR",
        default_value = "/home/daniel/workspace/tools/point-cloud-visualizer/public"
    )]
    public_dir: PathBuf,

    #[arg(long, env = "PCV_CHECKPOINT_SECS", default_value_t = 10)]
    checkpoint_secs: u64,
}

#[derive(Clone)]
struct AppState {
    store: Arc<RwLock<VoxelStore>>,
    viewers: Arc<RwLock<HashMap<u64, ViewerHandle>>>,
    pipeline: Arc<PipelineManager>,
    data_dir: PathBuf,
    recordings_dir: PathBuf,
    mapper_bin: PathBuf,
    nats_url: String,
    refine_sem: Arc<tokio::sync::Semaphore>,
    max_fuse_us: Arc<AtomicU64>,
    pending_acks: Arc<tokio::sync::Mutex<Vec<jetstream::Message>>>,
}

#[derive(Debug, Deserialize)]
struct WsViewQuery {
    session_id: Option<String>,
    map_run_id: Option<String>,
    lod: Option<String>,
    fmt: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
struct MapRunQuery {
    map_run_id: Option<String>,
}

#[derive(Debug, Deserialize)]
struct StartMapRunRequest {
    #[serde(default = "default_refine_voxel_size")]
    voxel_size: f64,
    #[serde(default = "default_refine_rko_threads")]
    rko_threads: usize,
    #[serde(default)]
    heights: bool,
    #[serde(default)]
    keep_body: bool,
}

fn default_refine_voxel_size() -> f64 {
    0.10
}

fn default_refine_rko_threads() -> usize {
    2
}

fn resolve_map_run_id(store: &VoxelStore, session_id: &str, requested: Option<&str>) -> Option<String> {
    if let Some(m) = requested.filter(|s| !s.is_empty()) {
        if store.get_map(session_id, m).is_some() {
            return Some(m.to_string());
        }
        return None;
    }
    store.default_map_run_id(session_id)
}

fn pick_default_derivation(
    maps: &[pcv_voxelstore::SessionSummary],
    runs_by_map: &HashMap<String, Vec<RunRecord>>,
) -> (Option<String>, Option<String>) {
    // Latest successful derivation on the session:
    // consider only maps with status == "done" and mask/label runs with status == "done".
    // Never default to failed/running runs or exports.
    let mut best_ts: Option<chrono::DateTime<chrono::Utc>> = None;
    let mut best_pair: (Option<String>, Option<String>) = (None, None);

    for m in maps {
        if m.status != "done" {
            continue;
        }
        let map_ts = m.finished_at.unwrap_or(m.last_seen_at);
        if best_ts.map_or(true, |b| map_ts >= b) {
            best_ts = Some(map_ts);
            best_pair = (Some(m.map_run_id.clone()), None);
        }
        if let Some(runs) = runs_by_map.get(&m.map_run_id) {
            for r in runs {
                if r.status == "done" && (r.mask_file.is_some() || r.label_file.is_some()) {
                    let r_ts = r.started_at
                        + chrono::Duration::milliseconds(r.duration_ms.unwrap_or(0) as i64);
                    if best_ts.map_or(true, |b| r_ts >= b) {
                        best_ts = Some(r_ts);
                        best_pair = (Some(m.map_run_id.clone()), Some(r.id.clone()));
                    }
                }
            }
        }
    }

    if best_pair.0.is_none() {
        // Fallback if no map is marked done yet (e.g. live capture currently running):
        // never fall back to a failed map.
        if let Some(m) = maps.iter().find(|m| m.status == "running") {
            best_pair = (Some(m.map_run_id.clone()), None);
        }
    }
    best_pair
}

async fn health_handler(State(state): State<AppState>) -> impl IntoResponse {
    let (sessions, maps, total_batches, avg_fuse_ms) = {
        let st = state.store.read().unwrap();
        (
            st.session_ids().len(),
            st.maps.len(),
            st.total_fused_batches,
            st.avg_fuse_ms(),
        )
    };
    let active_viewers = state.viewers.read().unwrap().len();
    let max_fuse_ms = state.max_fuse_us.load(Ordering::Relaxed) as f64 / 1000.0;
    let disk_bytes = dir_size_bytes(&state.data_dir);
    Json(serde_json::json!({
        "status": "ok",
        "instance": "pcv-scene-server-v2",
        "ingestFormats": ["nats-jetstream-v2"],
        "sessions": sessions,
        "maps": maps,
        "active_viewers": active_viewers,
        "total_fused_batches": total_batches,
        "avg_fuse_ms": avg_fuse_ms,
        "max_fuse_ms": max_fuse_ms,
        "disk_bytes": disk_bytes,
    }))
}

async fn sessions_handler(State(state): State<AppState>) -> impl IntoResponse {
    let session_ids = state.store.read().unwrap().session_ids();
    let mut out = Vec::with_capacity(session_ids.len());

    for sid in session_ids {
        let maps: Vec<pcv_voxelstore::SessionSummary> = {
            let st = state.store.read().unwrap();
            st.maps_for_session(&sid)
                .into_iter()
                .map(|d| d.summary.clone())
                .collect()
        };
        let mut runs_by_map: HashMap<String, Vec<RunRecord>> = HashMap::new();
        for m in &maps {
            runs_by_map.insert(
                m.map_run_id.clone(),
                state.pipeline.list_runs(&sid, &m.map_run_id),
            );
        }
        let (default_map_run_id, default_run_id) = pick_default_derivation(&maps, &runs_by_map);
        let has_archive = state
            .recordings_dir
            .join(&sid)
            .join("rig.pbseq")
            .exists();

        let primary = default_map_run_id
            .as_deref()
            .and_then(|mid| maps.iter().find(|m| m.map_run_id == mid))
            .or_else(|| maps.first());

        let maps_json: Vec<serde_json::Value> = maps
            .iter()
            .map(|m| {
                let mut v = serde_json::to_value(m).unwrap_or_default();
                if let Some(obj) = v.as_object_mut() {
                    let runs = runs_by_map.get(&m.map_run_id).cloned().unwrap_or_default();
                    obj.insert("runs".into(), serde_json::to_value(runs).unwrap_or_default());
                }
                v
            })
            .collect();

        let mut entry = serde_json::json!({
            "sessionId": sid,
            "session_id": sid,
            "hasArchive": has_archive,
            "has_archive": has_archive,
            "defaultMapRunId": default_map_run_id,
            "default_map_run_id": default_map_run_id,
            "defaultRunId": default_run_id,
            "default_run_id": default_run_id,
            "maps": maps_json,
        });
        if let (Some(obj), Some(p)) = (entry.as_object_mut(), primary) {
            obj.insert("pointBatches".into(), serde_json::json!(p.point_batches));
            obj.insert("totalPoints".into(), serde_json::json!(p.total_points));
            obj.insert("lastSequence".into(), serde_json::json!(p.last_sequence));
            obj.insert("status".into(), serde_json::json!(p.status));
            obj.insert("closed".into(), serde_json::json!(p.closed));
            obj.insert("startedAt".into(), serde_json::json!(p.started_at));
            obj.insert("lastSeenAt".into(), serde_json::json!(p.last_seen_at));
        }
        out.push(entry);
    }

    // Sort sessions newest-updated first.
    out.sort_by(|a, b| {
        let ta = a.get("lastSeenAt").and_then(|v| v.as_str()).unwrap_or("");
        let tb = b.get("lastSeenAt").and_then(|v| v.as_str()).unwrap_or("");
        tb.cmp(ta)
    });

    Json(out)
}

async fn list_maps_handler(
    State(state): State<AppState>,
    AxumPath(session_id): AxumPath<String>,
) -> impl IntoResponse {
    let maps: Vec<pcv_voxelstore::SessionSummary> = {
        let st = state.store.read().unwrap();
        st.maps_for_session(&session_id)
            .into_iter()
            .map(|d| d.summary.clone())
            .collect()
    };
    Json(serde_json::json!({ "session_id": session_id, "maps": maps }))
}

async fn start_map_run_handler(
    State(state): State<AppState>,
    AxumPath(session_id): AxumPath<String>,
    Json(req): Json<StartMapRunRequest>,
) -> impl IntoResponse {
    let archive_path = state
        .recordings_dir
        .join(&session_id)
        .join("rig.pbseq");
    if !archive_path.exists() {
        return (
            StatusCode::NOT_FOUND,
            Json(serde_json::json!({
                "error": format!("raw archive not found at {}", archive_path.display())
            })),
        );
    }

    if req.voxel_size <= 0.01 || req.voxel_size > 2.0 {
        return (
            StatusCode::BAD_REQUEST,
            Json(serde_json::json!({ "error": "voxel_size must be in (0.01, 2.0]" })),
        );
    }

    if state.store.read().unwrap().has_running_live_map() {
        return (
            StatusCode::CONFLICT,
            Json(serde_json::json!({
                "error": "live capture in progress; offline refine is blocked to protect live SLAM"
            })),
        );
    }

    let permit = match state.refine_sem.clone().try_acquire_owned() {
        Ok(p) => p,
        Err(_) => {
            return (
                StatusCode::CONFLICT,
                Json(serde_json::json!({
                    "error": "another offline refine is already running"
                })),
            );
        }
    };

    let map_run_id = format!("map-{}", chrono::Utc::now().timestamp_millis());
    let rko_threads = req.rko_threads.clamp(1, 8);
    let voxel_size = req.voxel_size;
    let heights = req.heights;
    let keep_body = req.keep_body;

    {
        let mut st = state.store.write().unwrap();
        st.on_map_run_start(
            &session_id,
            &map_run_id,
            Some(voxel_size),
            Some(rko_threads as u32),
            Some(heights),
            Some(keep_body),
            Some("refine".into()),
        );
    }
    broadcast_map_updated(&state.viewers, &session_id, &map_run_id, "running");

    let mapper_bin = state.mapper_bin.clone();
    let nats_url = state.nats_url.clone();
    let sid = session_id.clone();
    let mid = map_run_id.clone();
    let st_arc = state.store.clone();
    let viewers_arc = state.viewers.clone();
    let data_dir = state.data_dir.clone();

    tokio::spawn(async move {
        let _permit = permit;
        let mut cmd = tokio::process::Command::new(&mapper_bin);
        cmd.arg("--replay-pbseq")
            .arg(&archive_path)
            .arg("--publish")
            .arg("--nats-url")
            .arg(&nats_url)
            .arg("--map-run-id")
            .arg(&mid)
            .arg("--voxel-size")
            .arg(format!("{voxel_size}"))
            .arg("--rko-threads")
            .arg(format!("{rko_threads}"));
        if heights {
            cmd.arg("--heights");
        }
        if keep_body {
            cmd.arg("--keep-body");
        }
        tracing::info!(
            session_id = %sid,
            map_run_id = %mid,
            voxel_size,
            rko_threads,
            archive = %archive_path.display(),
            "spawning offline pcv-mapper refine"
        );
        let outcome = cmd.output().await;
        match outcome {
            Ok(out) if out.status.success() => {
                tracing::info!(
                    session_id = %sid,
                    map_run_id = %mid,
                    "offline pcv-mapper refine exited cleanly"
                );
            }
            Ok(out) => {
                let stderr = String::from_utf8_lossy(&out.stderr);
                let tail: String = stderr
                    .chars()
                    .rev()
                    .take(400)
                    .collect::<String>()
                    .chars()
                    .rev()
                    .collect();
                let err_msg = format!("pcv-mapper exited with {}: {}", out.status, tail.trim());
                tracing::error!(session_id = %sid, map_run_id = %mid, "{err_msg}");
                {
                    let mut st = st_arc.write().unwrap();
                    st.mark_map_failed(&sid, &mid, err_msg);
                }
                let tasks = st_arc.write().unwrap().drain_dirty_checkpoints();
                let _ = tokio::task::spawn_blocking(move || write_checkpoints_to_disk(&data_dir, &tasks)).await;
                broadcast_map_updated(&viewers_arc, &sid, &mid, "failed");
            }
            Err(e) => {
                let err_msg = format!("failed to spawn {}: {e}", mapper_bin.display());
                tracing::error!(session_id = %sid, map_run_id = %mid, "{err_msg}");
                {
                    let mut st = st_arc.write().unwrap();
                    st.mark_map_failed(&sid, &mid, err_msg);
                }
                let tasks = st_arc.write().unwrap().drain_dirty_checkpoints();
                let _ = tokio::task::spawn_blocking(move || write_checkpoints_to_disk(&data_dir, &tasks)).await;
                broadcast_map_updated(&viewers_arc, &sid, &mid, "failed");
            }
        }
    });

    (
        StatusCode::ACCEPTED,
        Json(serde_json::json!({
            "ok": true,
            "session_id": session_id,
            "map_run_id": map_run_id,
            "status": "running",
            "voxel_size": voxel_size,
            "rko_threads": rko_threads,
        })),
    )
}

async fn delete_map_run_handler(
    State(state): State<AppState>,
    AxumPath((session_id, map_run_id)): AxumPath<(String, String)>,
) -> impl IntoResponse {
    {
        let st = state.store.read().unwrap();
        let Some(sess) = st.get_map(&session_id, &map_run_id) else {
            return (
                StatusCode::NOT_FOUND,
                Json(serde_json::json!({ "error": "map run not found" })),
            );
        };
        if sess.summary.status == "running" {
            return (
                StatusCode::CONFLICT,
                Json(serde_json::json!({ "error": "cannot delete a running map run" })),
            );
        }
    }

    let removed = state
        .store
        .write()
        .unwrap()
        .remove_map(&session_id, &map_run_id);
    if !removed {
        return (
            StatusCode::NOT_FOUND,
            Json(serde_json::json!({ "error": "map run not found" })),
        );
    }
    let map_dir = state
        .data_dir
        .join(&session_id)
        .join("maps")
        .join(&map_run_id);
    let _ = std::fs::remove_dir_all(&map_dir);
    state.pipeline.delete_map_runs(&session_id, &map_run_id);

    // Best-effort purge of this map run's scans/meta from RIG_PLACED so recreating the
    // durable consumer never resurrects a deleted map run.
    let nats_url = state.nats_url.clone();
    let purge_filter = format!("rig.{session_id}.map.{map_run_id}.>");
    tokio::spawn(async move {
        if let Ok(client) = async_nats::connect(&nats_url).await {
            let js = jetstream::new(client);
            if let Ok(stream) = js.get_stream(NATS_STREAM_PLACED).await {
                let _ = stream.purge().filter(&purge_filter).await;
            }
        }
    });

    broadcast_map_updated(&state.viewers, &session_id, &map_run_id, "deleted");
    (
        StatusCode::OK,
        Json(serde_json::json!({ "ok": true, "session_id": session_id, "map_run_id": map_run_id })),
    )
}

async fn finalize_session_handler(
    State(state): State<AppState>,
    AxumPath(session_id): AxumPath<String>,
    Query(q): Query<MapRunQuery>,
) -> impl IntoResponse {
    let map_run_id = {
        let st = state.store.read().unwrap();
        resolve_map_run_id(&st, &session_id, q.map_run_id.as_deref())
    };
    let Some(mid) = map_run_id else {
        return (
            StatusCode::NOT_FOUND,
            Json(serde_json::json!({ "error": "session/map not found" })),
        );
    };
    let found = state
        .store
        .write()
        .unwrap()
        .finalize_session(&session_id, &mid);
    if !found {
        return (
            StatusCode::NOT_FOUND,
            Json(serde_json::json!({ "error": "session/map not found" })),
        );
    }
    let tasks = state.store.write().unwrap().drain_dirty_checkpoints();
    let dir = state.data_dir.clone();
    let _ = tokio::task::spawn_blocking(move || write_checkpoints_to_disk(&dir, &tasks)).await;
    (
        StatusCode::OK,
        Json(serde_json::json!({ "ok": true, "sessionId": session_id, "map_run_id": mid })),
    )
}

#[derive(Debug, Deserialize)]
struct TrimRequest {
    min_sequence: Option<u32>,
    max_sequence: Option<u32>,
    map_run_id: Option<String>,
}

async fn trajectory_handler(
    State(state): State<AppState>,
    AxumPath(session_id): AxumPath<String>,
    Query(q): Query<MapRunQuery>,
) -> impl IntoResponse {
    let bytes = {
        let st = state.store.read().unwrap();
        resolve_map_run_id(&st, &session_id, q.map_run_id.as_deref())
            .and_then(|mid| st.serialize_session_trajectory(&session_id, &mid))
    };
    match bytes {
        Some(data) => (
            StatusCode::OK,
            [(header::CONTENT_TYPE, "application/octet-stream")],
            data,
        )
            .into_response(),
        None => (
            StatusCode::NOT_FOUND,
            Json(serde_json::json!({ "error": "session/map not found" })),
        )
            .into_response(),
    }
}

async fn get_trim_handler(
    State(state): State<AppState>,
    AxumPath(session_id): AxumPath<String>,
    Query(q): Query<MapRunQuery>,
) -> impl IntoResponse {
    let st = state.store.read().unwrap();
    let Some(mid) = resolve_map_run_id(&st, &session_id, q.map_run_id.as_deref()) else {
        return Json(serde_json::json!({}));
    };
    let Some(sess) = st.get_map(&session_id, &mid) else {
        return Json(serde_json::json!({}));
    };
    let mut obj = serde_json::Map::new();
    obj.insert("map_run_id".into(), serde_json::json!(mid));
    if let Some(min_s) = sess.summary.trim_min_spin {
        obj.insert("min_sequence".into(), serde_json::json!(min_s));
    }
    if let Some(max_s) = sess.summary.trim_max_spin {
        obj.insert("max_sequence".into(), serde_json::json!(max_s));
    }
    Json(serde_json::Value::Object(obj))
}

async fn apply_trim_change(
    state: &AppState,
    session_id: &str,
    requested_map_run_id: Option<&str>,
    min_spin: Option<u32>,
    max_spin: Option<u32>,
) -> (StatusCode, Json<serde_json::Value>) {
    let (mid, batches) = {
        let mut st = state.store.write().unwrap();
        let Some(mid) = resolve_map_run_id(&st, session_id, requested_map_run_id) else {
            return (
                StatusCode::NOT_FOUND,
                Json(serde_json::json!({ "error": "session/map not found" })),
            );
        };
        if !st.set_trim(session_id, &mid, min_spin, max_spin) {
            return (
                StatusCode::NOT_FOUND,
                Json(serde_json::json!({ "error": "session/map not found" })),
            );
        }
        let b = st
            .get_map(session_id, &mid)
            .map(|s| s.summary.point_batches)
            .unwrap_or(0);
        (mid, b)
    };

    let tasks = state.store.write().unwrap().drain_dirty_checkpoints();
    let dir = state.data_dir.clone();
    let _ = tokio::task::spawn_blocking(move || write_checkpoints_to_disk(&dir, &tasks)).await;

    let msg = serde_json::json!({
        "type": "session_rebuilt",
        "session_id": session_id,
        "map_run_id": mid,
        "batches": batches,
    })
    .to_string();
    let mut vmap = state.viewers.write().unwrap();
    for vh in vmap.values_mut() {
        if vh.session_id == session_id && vh.map_run_id == mid {
            vh.held.clear();
            vh.try_send(ViewerOut::Text(msg.clone()));
        }
    }

    (
        StatusCode::OK,
        Json(serde_json::json!({
            "ok": true,
            "map_run_id": mid,
            "min_sequence": min_spin,
            "max_sequence": max_spin,
        })),
    )
}

async fn put_trim_handler(
    State(state): State<AppState>,
    AxumPath(session_id): AxumPath<String>,
    Query(q): Query<MapRunQuery>,
    Json(req): Json<TrimRequest>,
) -> impl IntoResponse {
    let mid = req.map_run_id.as_deref().or(q.map_run_id.as_deref());
    apply_trim_change(&state, &session_id, mid, req.min_sequence, req.max_sequence).await
}

async fn delete_trim_handler(
    State(state): State<AppState>,
    AxumPath(session_id): AxumPath<String>,
    Query(q): Query<MapRunQuery>,
) -> impl IntoResponse {
    apply_trim_change(&state, &session_id, q.map_run_id.as_deref(), None, None).await
}

async fn empty_corrections() -> impl IntoResponse {
    Json(serde_json::json!({ "corrections": [] }))
}

async fn pipeline_stages_handler() -> impl IntoResponse {
    Json(serde_json::json!({ "stages": registered_stages() }))
}

async fn list_runs_handler(
    State(state): State<AppState>,
    AxumPath(session_id): AxumPath<String>,
    Query(q): Query<MapRunQuery>,
) -> impl IntoResponse {
    let runs = if let Some(mid) = q.map_run_id.as_deref().filter(|s| !s.is_empty()) {
        state.pipeline.list_runs(&session_id, mid)
    } else {
        let map_ids: Vec<String> = {
            let st = state.store.read().unwrap();
            st.maps_for_session(&session_id)
                .into_iter()
                .map(|m| m.summary.map_run_id.clone())
                .collect()
        };
        let mut all = Vec::new();
        for mid in map_ids {
            all.extend(state.pipeline.list_runs(&session_id, &mid));
        }
        all.sort_by(|a, b| a.started_at.cmp(&b.started_at));
        all
    };
    Json(serde_json::json!({ "runs": runs }))
}

async fn get_run_handler(
    State(state): State<AppState>,
    AxumPath((session_id, run_id)): AxumPath<(String, String)>,
    Query(q): Query<MapRunQuery>,
) -> impl IntoResponse {
    let found = if let Some(mid) = q.map_run_id.as_deref().filter(|s| !s.is_empty()) {
        state.pipeline.get_run(&session_id, mid, &run_id)
    } else {
        let map_ids: Vec<String> = {
            let st = state.store.read().unwrap();
            st.maps_for_session(&session_id)
                .into_iter()
                .map(|m| m.summary.map_run_id.clone())
                .collect()
        };
        map_ids
            .into_iter()
            .find_map(|mid| state.pipeline.get_run(&session_id, &mid, &run_id))
    };
    match found {
        Some(r) => (StatusCode::OK, Json(serde_json::json!(r))),
        None => (
            StatusCode::NOT_FOUND,
            Json(serde_json::json!({ "error": "run not found" })),
        ),
    }
}

async fn start_run_handler(
    State(state): State<AppState>,
    AxumPath(session_id): AxumPath<String>,
    Json(req): Json<StartRunRequest>,
) -> impl IntoResponse {
    match state.pipeline.start_runs(
        session_id,
        req,
        state.store.clone(),
        state.viewers.clone(),
    ) {
        Ok(runs) => {
            if runs.len() == 1 {
                (StatusCode::ACCEPTED, Json(serde_json::json!(runs[0])))
            } else {
                (
                    StatusCode::ACCEPTED,
                    Json(serde_json::json!({ "runs": runs })),
                )
            }
        }
        Err(e) => (
            StatusCode::BAD_REQUEST,
            Json(serde_json::json!({ "error": format!("{e:#}") })),
        ),
    }
}

async fn delete_run_handler(
    State(state): State<AppState>,
    AxumPath((session_id, run_id)): AxumPath<(String, String)>,
    Query(q): Query<MapRunQuery>,
) -> impl IntoResponse {
    let mid = if let Some(m) = q.map_run_id.as_deref().filter(|s| !s.is_empty()) {
        Some(m.to_string())
    } else {
        let map_ids: Vec<String> = {
            let st = state.store.read().unwrap();
            st.maps_for_session(&session_id)
                .into_iter()
                .map(|m| m.summary.map_run_id.clone())
                .collect()
        };
        map_ids
            .into_iter()
            .find(|m| state.pipeline.get_run(&session_id, m, &run_id).is_some())
    };
    if let Some(m) = mid {
        if state
            .pipeline
            .delete_run(&session_id, &m, &run_id, &state.store)
        {
            return (StatusCode::OK, Json(serde_json::json!({ "ok": true })));
        }
    }
    (
        StatusCode::NOT_FOUND,
        Json(serde_json::json!({ "error": "run not found" })),
    )
}

async fn ws_view_handler(
    ws: WebSocketUpgrade,
    Query(q): Query<WsViewQuery>,
    State(state): State<AppState>,
) -> impl IntoResponse {
    let session_id = q.session_id.unwrap_or_else(|| "default".into());
    let map_run_id = q.map_run_id.filter(|s| !s.is_empty());
    let lod_mode = q.lod.as_deref() != Some("0");
    let format = ServeFormat::from_query(q.fmt.as_deref());
    let store = state.store.clone();
    let viewers = state.viewers.clone();
    ws.on_upgrade(move |socket| {
        handle_viewer_ws(socket, session_id, map_run_id, lod_mode, format, store, viewers)
    })
}

fn broadcast_map_updated(
    viewers: &Arc<RwLock<HashMap<u64, ViewerHandle>>>,
    session_id: &str,
    map_run_id: &str,
    status: &str,
) {
    let payload = serde_json::json!({
        "type": "map_run_updated",
        "session_id": session_id,
        "map_run_id": map_run_id,
        "status": status,
    })
    .to_string();
    if let Ok(mut map) = viewers.write() {
        for vh in map.values_mut() {
            vh.try_send(ViewerOut::Text(payload.clone()));
        }
    }
}

fn append_placed_pbseq(
    open_files: &mut HashMap<MapKey, File>,
    data_dir: &Path,
    session_id: &str,
    map_run_id: &str,
    raw_payload: &[u8],
) -> Result<()> {
    let key = MapKey::new(session_id, map_run_id);
    if !open_files.contains_key(&key) {
        let map_dir = data_dir.join(session_id).join("maps").join(map_run_id);
        std::fs::create_dir_all(&map_dir)?;
        let f = OpenOptions::new()
            .create(true)
            .append(true)
            .open(map_dir.join("placed.pbseq"))?;
        open_files.insert(key.clone(), f);
    }
    if let Some(f) = open_files.get_mut(&key) {
        pcv_proto::write_raw_frame(f, raw_payload)?;
    }
    Ok(())
}

async fn run_nats_consumer(cli: Cli, state: AppState) {
    loop {
        match run_nats_consumer_once(&cli, &state).await {
            Ok(()) => break,
            Err(e) => {
                tracing::warn!("NATS consumer disconnected ({e}); retrying in 2s...");
                tokio::time::sleep(Duration::from_secs(2)).await;
            }
        }
    }
}

async fn run_nats_consumer_once(cli: &Cli, state: &AppState) -> Result<()> {
    let client = async_nats::connect(&cli.nats_url).await?;
    let js = jetstream::new(client);

    let desired_subjects = vec![
        "rig.*.placed".into(),
        "rig.*.mapped".into(),
        "rig.*.map.*.placed".into(),
        "rig.*.map.*.meta".into(),
    ];
    let stream_cfg = stream::Config {
        name: NATS_STREAM_PLACED.into(),
        subjects: desired_subjects.clone(),
        storage: stream::StorageType::File,
        max_bytes: 16 * 1024 * 1024 * 1024,
        duplicate_window: Duration::from_secs(600),
        ..Default::default()
    };
    let stream = match js.get_stream(NATS_STREAM_PLACED).await {
        Ok(mut s) => {
            if let Ok(info) = s.info().await {
                if info.config.subjects != desired_subjects {
                    let mut cfg = info.config.clone();
                    cfg.subjects = desired_subjects;
                    let _ = js.update_stream(cfg).await;
                }
            }
            s
        }
        Err(_) => js.get_or_create_stream(stream_cfg).await?,
    };

    // Fresh durable name ("scene-server-v2") so filter_subject can broaden from
    // "rig.*.placed" to "rig.>" without colliding with the old durable consumer.
    let consumer = stream
        .get_or_create_consumer(
            "scene-server-v2",
            jetstream::consumer::pull::Config {
                durable_name: Some("scene-server-v2".into()),
                filter_subject: "rig.>".into(),
                deliver_policy: jetstream::consumer::DeliverPolicy::All,
                ack_policy: jetstream::consumer::AckPolicy::Explicit,
                ack_wait: Duration::from_secs(60),
                max_ack_pending: 256,
                ..Default::default()
            },
        )
        .await?;

    tracing::info!(nats_url = %cli.nats_url, "pcv-scene-server consuming RIG_PLACED (scene-server-v2)");
    let mut messages = consumer
        .stream()
        .max_messages_per_batch(16)
        .max_bytes_per_batch(16 * 1024 * 1024)
        .messages()
        .await?;

    let mut pbseq_files: HashMap<MapKey, File> = HashMap::new();

    while let Some(msg_res) = messages.next().await {
        let msg = match msg_res {
            Ok(m) => m,
            Err(e) => return Err(e.into()),
        };

        let subj = msg.subject.as_str();
        if subj.ends_with(".meta") {
            match MapRunMeta::decode(msg.payload.as_ref()) {
                Ok(meta) => match meta.event {
                    Some(MapMetaEvent::Start(s)) => {
                        let mid = if meta.map_run_id.is_empty() {
                            "default"
                        } else {
                            meta.map_run_id.as_str()
                        };
                        let rejected_dup_live = {
                            let mut st = state.store.write().unwrap();
                            if (mid == "live" || s.source == "live")
                                && st.has_done_live_map(&meta.capture_id)
                            {
                                true
                            } else {
                                st.on_map_run_start(
                                    &meta.capture_id,
                                    mid,
                                    (s.voxel_size > 0.0).then_some(s.voxel_size),
                                    (s.rko_threads > 0).then_some(s.rko_threads),
                                    Some(s.heights),
                                    Some(s.keep_body),
                                    (!s.source.is_empty()).then_some(s.source),
                                );
                                false
                            }
                        };
                        if rejected_dup_live {
                            tracing::warn!(
                                capture_id = %meta.capture_id,
                                map_run_id = %mid,
                                "refusing duplicate live MapRunStart: capture already has a done live map"
                            );
                        } else {
                            broadcast_map_updated(&state.viewers, &meta.capture_id, mid, "running");
                        }
                    }
                    Some(MapMetaEvent::Done(d)) => {
                        let mid = if meta.map_run_id.is_empty() {
                            "default"
                        } else {
                            meta.map_run_id.as_str()
                        };
                        pbseq_files.remove(&MapKey::new(&meta.capture_id, mid));
                        let transitioned_done = {
                            let mut st = state.store.write().unwrap();
                            st.on_map_run_done(
                                &meta.capture_id,
                                mid,
                                d.spin_count,
                                d.failed,
                                (!d.error.is_empty()).then_some(d.error),
                            )
                        };
                        let status = if d.failed {
                            "failed"
                        } else if transitioned_done {
                            "done"
                        } else {
                            "running"
                        };
                        broadcast_map_updated(&state.viewers, &meta.capture_id, mid, status);
                    }
                    None => {}
                },
                Err(e) => tracing::error!("invalid MapRunMeta protobuf: {e}"),
            }
            let _ = msg.ack().await;
            continue;
        }

        if !subj.ends_with(".placed") {
            let _ = msg.ack().await;
            continue;
        }

        let cloud = match PlacedCloud::decode(msg.payload.as_ref()) {
            Ok(c) => c,
            Err(e) => {
                tracing::error!("invalid PlacedCloud protobuf: {e}");
                let _ = msg.ack().await;
                continue;
            }
        };

        if cloud.pose_t.len() < 3 || cloud.pose_q.len() < 4 {
            let _ = msg.ack().await;
            continue;
        }
        let pose_t = [cloud.pose_t[0], cloud.pose_t[1], cloud.pose_t[2]];
        let pose_q = [cloud.pose_q[0], cloud.pose_q[1], cloud.pose_q[2], cloud.pose_q[3]];
        let map_run_id = if cloud.map_run_id.is_empty() {
            "default"
        } else {
            cloud.map_run_id.as_str()
        };

        if map_run_id == "live" && state.store.read().unwrap().has_done_live_map(&cloud.capture_id) {
            let _ = msg.ack().await;
            continue;
        }

        let fuse_res = {
            let mut st = state.store.write().unwrap();
            st.fuse_placed_cloud(
                &cloud.capture_id,
                map_run_id,
                cloud.spin_seq,
                cloud.timestamp_us,
                pose_t,
                pose_q,
                &cloud.points_xyzi_f32le,
            )
        };

        if fuse_res.skipped_duplicate {
            tracing::debug!(
                capture_id = %cloud.capture_id,
                map_run_id = %map_run_id,
                spin_seq = cloud.spin_seq,
                "skipping already-fused PlacedCloud spin_seq"
            );
            let _ = msg.ack().await;
            continue;
        }

        if let Err(e) = append_placed_pbseq(
            &mut pbseq_files,
            &state.data_dir,
            &cloud.capture_id,
            map_run_id,
            msg.payload.as_ref(),
        ) {
            tracing::warn!(
                capture_id = %cloud.capture_id,
                map_run_id = %map_run_id,
                "failed to append placed.pbseq: {e}"
            );
        }

        state.max_fuse_us.fetch_max(fuse_res.fuse_us, Ordering::Relaxed);

        // Push live overlay + dirty-chunk-only updates to viewers watching this (session, map).
        {
            let st = state.store.read().unwrap();
            let mut vmap = state.viewers.write().unwrap();
            for vh in vmap.values_mut() {
                if vh.session_id == cloud.capture_id && vh.map_run_id == map_run_id {
                    vh.push_live_spin(
                        &st,
                        &cloud.capture_id,
                        map_run_id,
                        cloud.spin_seq,
                        cloud.timestamp_us,
                        pose_t,
                        pose_q,
                        &cloud.points_xyzi_f32le,
                        &fuse_res.touched_keys,
                    );
                }
            }
        }

        if cloud.spin_seq % 200 == 0 {
            let avg_ms = state.store.read().unwrap().avg_fuse_ms();
            let n_viewers = state.viewers.read().unwrap().len();
            tracing::info!(
                capture_id = %cloud.capture_id,
                map_run_id = %map_run_id,
                spin_seq = cloud.spin_seq,
                touched_chunks = fuse_res.touched_keys.len(),
                fuse_ms = format!("{:.2}", fuse_res.fuse_us as f64 / 1000.0),
                avg_fuse_ms = format!("{:.2}", avg_ms),
                viewers = n_viewers,
                "fused PlacedCloud"
            );
        }

        // Defer JetStream ack until the background checkpointer persists the dirty chunks
        // and updated map.json to disk.
        state.pending_acks.lock().await.push(msg);
    }

    Ok(())
}

#[tokio::main]
async fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .init();

    let cli = Cli::parse();

    let mut store = VoxelStore::new(DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS);
    let loaded = store.load_from_disk(&cli.data_dir)?;
    let pipeline = Arc::new(PipelineManager::new(
        cli.data_dir.clone(),
        cli.nats_url.clone(),
    ));
    pipeline.load_all(&mut store);
    let exports_dir = pipeline.exports_dir();
    let _ = std::fs::create_dir_all(&exports_dir);
    tracing::info!(
        data_dir = %cli.data_dir.display(),
        loaded_chunks = loaded,
        sessions = store.session_ids().len(),
        maps = store.maps.len(),
        "loaded persisted voxel chunks and pipeline masks"
    );

    let state = AppState {
        store: Arc::new(RwLock::new(store)),
        viewers: Arc::new(RwLock::new(HashMap::new())),
        pipeline,
        data_dir: cli.data_dir.clone(),
        recordings_dir: cli.recordings_dir.clone(),
        mapper_bin: cli.mapper_bin.clone(),
        nats_url: cli.nats_url.clone(),
        refine_sem: Arc::new(tokio::sync::Semaphore::new(1)),
        max_fuse_us: Arc::new(AtomicU64::new(0)),
        pending_acks: Arc::new(tokio::sync::Mutex::new(Vec::new())),
    };

    // Background async checkpointer (compact .pcvc chunk snapshots + map.json).
    // Acks queued JetStream messages only after their fused chunks are durably written to disk.
    let ckpt_state = state.clone();
    let ckpt_interval = Duration::from_secs(cli.checkpoint_secs.max(1));
    tokio::spawn(async move {
        let mut ticker = tokio::time::interval(ckpt_interval);
        loop {
            ticker.tick().await;
            let to_ack = {
                let mut q = ckpt_state.pending_acks.lock().await;
                std::mem::take(&mut *q)
            };
            let tasks = ckpt_state.store.write().unwrap().drain_dirty_checkpoints();
            if tasks.is_empty() {
                for m in to_ack {
                    let _ = m.ack().await;
                }
                continue;
            }
            let dir = ckpt_state.data_dir.clone();
            match tokio::task::spawn_blocking(move || write_checkpoints_to_disk(&dir, &tasks)).await
            {
                Ok(Ok(bytes)) => {
                    tracing::debug!(
                        bytes_written = bytes,
                        acked = to_ack.len(),
                        "checkpointed dirty voxel chunks"
                    );
                    for m in to_ack {
                        let _ = m.ack().await;
                    }
                }
                Ok(Err(e)) => {
                    tracing::error!(
                        "checkpoint write error (leaving {} msgs unacked): {e}",
                        to_ack.len()
                    );
                }
                Err(e) => tracing::error!("checkpoint join error: {e}"),
            }
        }
    });

    // Background NATS JetStream RIG_PLACED consumer.
    let nats_cli = cli.clone();
    let nats_state = state.clone();
    tokio::spawn(async move {
        run_nats_consumer(nats_cli, nats_state).await;
    });

    let app = Router::new()
        .route("/health", get(health_handler))
        .route("/healthz", get(health_handler))
        .route("/sessions", get(sessions_handler))
        .route(
            "/sessions/{id}/maps",
            get(list_maps_handler).post(start_map_run_handler),
        )
        .route(
            "/sessions/{id}/maps/{map_run_id}",
            delete(delete_map_run_handler),
        )
        .route("/sessions/{id}/finalize", post(finalize_session_handler))
        .route("/sessions/{id}/trajectory", get(trajectory_handler))
        .route(
            "/sessions/{id}/trim",
            get(get_trim_handler)
                .put(put_trim_handler)
                .delete(delete_trim_handler),
        )
        .route("/sessions/{id}/pose-corrections", get(empty_corrections))
        .route("/pipeline/stages", get(pipeline_stages_handler))
        .route("/stages", get(pipeline_stages_handler))
        .route(
            "/sessions/{id}/runs",
            get(list_runs_handler).post(start_run_handler),
        )
        .route(
            "/sessions/{id}/runs/{run_id}",
            get(get_run_handler).delete(delete_run_handler),
        )
        .nest_service("/exports", ServeDir::new(&exports_dir))
        .route("/ws/view", get(ws_view_handler))
        .fallback_service(ServeDir::new(&cli.public_dir))
        .layer(CorsLayer::permissive())
        .with_state(state.clone());

    let listener = tokio::net::TcpListener::bind(cli.listen).await?;
    tracing::info!(
        listen = %cli.listen,
        public_dir = %cli.public_dir.display(),
        "pcv-scene-server listening"
    );

    axum::serve(listener, app)
        .with_graceful_shutdown(async move {
            let mut sigterm =
                tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate()).unwrap();
            tokio::select! {
                _ = tokio::signal::ctrl_c() => {}
                _ = sigterm.recv() => {}
            }
            tracing::info!("shutting down pcv-scene-server; flushing final checkpoints...");
            let tasks = state.store.write().unwrap().drain_dirty_checkpoints();
            let dir = state.data_dir.clone();
            let _ = tokio::task::spawn_blocking(move || write_checkpoints_to_disk(&dir, &tasks))
                .await;
        })
        .await?;

    Ok(())
}
