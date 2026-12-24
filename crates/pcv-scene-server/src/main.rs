mod pipeline;
mod ws;

use std::collections::HashMap;
use std::net::SocketAddr;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, RwLock};
use std::time::Duration;

use anyhow::Result;
use async_nats::jetstream::{self, stream};
use axum::extract::{Path, Query, State, WebSocketUpgrade};
use axum::http::{header, StatusCode};
use axum::response::IntoResponse;
use axum::routing::{get, post};
use axum::{Json, Router};
use clap::Parser;
use futures_util::StreamExt;
use prost::Message as _;
use serde::Deserialize;
use tower_http::cors::CorsLayer;
use tower_http::services::ServeDir;

use pcv_proto::v2::PlacedCloud;
use pcv_proto::NATS_STREAM_PLACED;
use pcv_voxelstore::{
    dir_size_bytes, write_checkpoints_to_disk, ServeFormat, VoxelStore, DEFAULT_CHUNK_SIZE_M,
    DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS,
};

use crate::pipeline::{registered_stages, PipelineManager, StartRunRequest};
use crate::ws::{handle_viewer_ws, ViewerHandle};

#[derive(Parser, Debug, Clone)]
#[command(name = "pcv-scene-server", about = "PCV v2 native voxel store + HTTP/WS viewer server")]
struct Cli {
    #[arg(long, env = "PCV_NATS_URL", default_value = "nats://127.0.0.1:4222")]
    nats_url: String,

    #[arg(long, env = "PCV_SCENE_LISTEN", default_value = "0.0.0.0:8088")]
    listen: SocketAddr,

    #[arg(long, env = "PCV_SCENE_DATA_DIR", default_value = "/home/daniel/pcv-scene-v2")]
    data_dir: PathBuf,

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
    max_fuse_us: Arc<AtomicU64>,
    pending_acks: Arc<tokio::sync::Mutex<Vec<jetstream::Message>>>,
}

#[derive(Debug, Deserialize)]
struct WsViewQuery {
    session_id: Option<String>,
    lod: Option<String>,
    fmt: Option<String>,
}

async fn health_handler(State(state): State<AppState>) -> impl IntoResponse {
    let (sessions, total_batches, avg_fuse_ms) = {
        let st = state.store.read().unwrap();
        (st.sessions.len(), st.total_fused_batches, st.avg_fuse_ms())
    };
    let active_viewers = state.viewers.read().unwrap().len();
    let max_fuse_ms = state.max_fuse_us.load(Ordering::Relaxed) as f64 / 1000.0;
    let disk_bytes = dir_size_bytes(&state.data_dir);
    Json(serde_json::json!({
        "status": "ok",
        "instance": "pcv-scene-server-v2",
        "ingestFormats": ["nats-jetstream-v2"],
        "sessions": sessions,
        "active_viewers": active_viewers,
        "total_fused_batches": total_batches,
        "avg_fuse_ms": avg_fuse_ms,
        "max_fuse_ms": max_fuse_ms,
        "disk_bytes": disk_bytes,
    }))
}

async fn sessions_handler(State(state): State<AppState>) -> impl IntoResponse {
    let list = state.store.read().unwrap().list_sessions();
    Json(list)
}

async fn finalize_session_handler(
    State(state): State<AppState>,
    Path(session_id): Path<String>,
) -> impl IntoResponse {
    let found = state.store.write().unwrap().finalize_session(&session_id);
    if !found {
        return (
            StatusCode::NOT_FOUND,
            Json(serde_json::json!({ "error": "session not found" })),
        );
    }
    let tasks = state.store.write().unwrap().drain_dirty_checkpoints();
    let dir = state.data_dir.clone();
    let _ = tokio::task::spawn_blocking(move || write_checkpoints_to_disk(&dir, &tasks)).await;
    (
        StatusCode::OK,
        Json(serde_json::json!({ "ok": true, "sessionId": session_id })),
    )
}

#[derive(Debug, Deserialize)]
struct TrimRequest {
    min_sequence: Option<u32>,
    max_sequence: Option<u32>,
}

async fn trajectory_handler(
    State(state): State<AppState>,
    Path(session_id): Path<String>,
) -> impl IntoResponse {
    let bytes = state
        .store
        .read()
        .unwrap()
        .serialize_session_trajectory(&session_id);
    match bytes {
        Some(data) => (
            StatusCode::OK,
            [(header::CONTENT_TYPE, "application/octet-stream")],
            data,
        )
            .into_response(),
        None => (
            StatusCode::NOT_FOUND,
            Json(serde_json::json!({ "error": "session not found" })),
        )
            .into_response(),
    }
}

async fn get_trim_handler(
    State(state): State<AppState>,
    Path(session_id): Path<String>,
) -> impl IntoResponse {
    let st = state.store.read().unwrap();
    let Some(sess) = st.sessions.get(&session_id) else {
        return Json(serde_json::json!({}));
    };
    let mut obj = serde_json::Map::new();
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
    min_spin: Option<u32>,
    max_spin: Option<u32>,
) -> (StatusCode, Json<serde_json::Value>) {
    let batches = {
        let mut st = state.store.write().unwrap();
        if !st.set_trim(session_id, min_spin, max_spin) {
            return (
                StatusCode::NOT_FOUND,
                Json(serde_json::json!({ "error": "session not found" })),
            );
        }
        st.sessions
            .get(session_id)
            .map(|s| s.summary.point_batches)
            .unwrap_or(0)
    };

    let tasks = state.store.write().unwrap().drain_dirty_checkpoints();
    let dir = state.data_dir.clone();
    let _ = tokio::task::spawn_blocking(move || write_checkpoints_to_disk(&dir, &tasks)).await;

    let msg = serde_json::json!({
        "type": "session_rebuilt",
        "session_id": session_id,
        "batches": batches,
    })
    .to_string();
    let mut vmap = state.viewers.write().unwrap();
    for vh in vmap.values_mut() {
        if vh.session_id == session_id {
            vh.held.clear();
            vh.try_send(crate::ws::ViewerOut::Text(msg.clone()));
        }
    }

    (
        StatusCode::OK,
        Json(serde_json::json!({
            "ok": true,
            "min_sequence": min_spin,
            "max_sequence": max_spin,
        })),
    )
}

async fn put_trim_handler(
    State(state): State<AppState>,
    Path(session_id): Path<String>,
    Json(req): Json<TrimRequest>,
) -> impl IntoResponse {
    apply_trim_change(&state, &session_id, req.min_sequence, req.max_sequence).await
}

async fn delete_trim_handler(
    State(state): State<AppState>,
    Path(session_id): Path<String>,
) -> impl IntoResponse {
    apply_trim_change(&state, &session_id, None, None).await
}

async fn empty_corrections() -> impl IntoResponse {
    Json(serde_json::json!({ "corrections": [] }))
}

async fn pipeline_stages_handler() -> impl IntoResponse {
    Json(serde_json::json!({ "stages": registered_stages() }))
}

async fn list_runs_handler(
    State(state): State<AppState>,
    Path(session_id): Path<String>,
) -> impl IntoResponse {
    let runs = state.pipeline.list_runs(&session_id);
    Json(serde_json::json!({ "runs": runs }))
}

async fn get_run_handler(
    State(state): State<AppState>,
    Path((session_id, run_id)): Path<(String, String)>,
) -> impl IntoResponse {
    match state.pipeline.get_run(&session_id, &run_id) {
        Some(r) => (StatusCode::OK, Json(serde_json::json!(r))),
        None => (
            StatusCode::NOT_FOUND,
            Json(serde_json::json!({ "error": "run not found" })),
        ),
    }
}

async fn start_run_handler(
    State(state): State<AppState>,
    Path(session_id): Path<String>,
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
    Path((session_id, run_id)): Path<(String, String)>,
) -> impl IntoResponse {
    if state.pipeline.delete_run(&session_id, &run_id, &state.store) {
        (StatusCode::OK, Json(serde_json::json!({ "ok": true })))
    } else {
        (
            StatusCode::NOT_FOUND,
            Json(serde_json::json!({ "error": "run not found" })),
        )
    }
}

async fn ws_view_handler(
    ws: WebSocketUpgrade,
    Query(q): Query<WsViewQuery>,
    State(state): State<AppState>,
) -> impl IntoResponse {
    let session_id = q.session_id.unwrap_or_else(|| "default".into());
    let lod_mode = q.lod.as_deref() != Some("0");
    let format = ServeFormat::from_query(q.fmt.as_deref());
    let store = state.store.clone();
    let viewers = state.viewers.clone();
    ws.on_upgrade(move |socket| handle_viewer_ws(socket, session_id, lod_mode, format, store, viewers))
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

    // Ensure RIG_PLACED stream exists even if scene-server starts before pcv-mapper.
    let stream = js
        .get_or_create_stream(stream::Config {
            name: NATS_STREAM_PLACED.into(),
            subjects: vec!["rig.*.placed".into(), "rig.*.mapped".into()],
            storage: stream::StorageType::File,
            max_bytes: 16 * 1024 * 1024 * 1024,
            duplicate_window: Duration::from_secs(600),
            ..Default::default()
        })
        .await?;

    let consumer = stream
        .get_or_create_consumer(
            "scene-server",
            jetstream::consumer::pull::Config {
                durable_name: Some("scene-server".into()),
                filter_subject: "rig.*.placed".into(),
                deliver_policy: jetstream::consumer::DeliverPolicy::All,
                ack_policy: jetstream::consumer::AckPolicy::Explicit,
                ack_wait: Duration::from_secs(60),
                max_ack_pending: 256,
                ..Default::default()
            },
        )
        .await?;

    tracing::info!(nats_url = %cli.nats_url, "pcv-scene-server consuming RIG_PLACED");
    let mut messages = consumer
        .stream()
        .max_messages_per_batch(16)
        .max_bytes_per_batch(16 * 1024 * 1024)
        .messages()
        .await?;

    while let Some(msg_res) = messages.next().await {
        let msg = match msg_res {
            Ok(m) => m,
            Err(e) => return Err(e.into()),
        };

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

        let fuse_res = {
            let mut st = state.store.write().unwrap();
            st.fuse_placed_cloud(
                &cloud.capture_id,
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
                spin_seq = cloud.spin_seq,
                "skipping already-fused PlacedCloud spin_seq"
            );
            let _ = msg.ack().await;
            continue;
        }

        state.max_fuse_us.fetch_max(fuse_res.fuse_us, Ordering::Relaxed);

        // Push live overlay + dirty-chunk-only updates to viewers watching this session.
        {
            let st = state.store.read().unwrap();
            let mut vmap = state.viewers.write().unwrap();
            for vh in vmap.values_mut() {
                if vh.session_id == cloud.capture_id {
                    vh.push_live_spin(
                        &st,
                        &cloud.capture_id,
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
                spin_seq = cloud.spin_seq,
                touched_chunks = fuse_res.touched_keys.len(),
                fuse_ms = format!("{:.2}", fuse_res.fuse_us as f64 / 1000.0),
                avg_fuse_ms = format!("{:.2}", avg_ms),
                viewers = n_viewers,
                "fused PlacedCloud"
            );
        }

        // Defer JetStream ack until the background checkpointer persists the dirty chunks
        // and updated summary.json to disk.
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
        sessions = store.sessions.len(),
        "loaded persisted voxel chunks and pipeline masks"
    );

    let state = AppState {
        store: Arc::new(RwLock::new(store)),
        viewers: Arc::new(RwLock::new(HashMap::new())),
        pipeline,
        data_dir: cli.data_dir.clone(),
        max_fuse_us: Arc::new(AtomicU64::new(0)),
        pending_acks: Arc::new(tokio::sync::Mutex::new(Vec::new())),
    };

    // Background async checkpointer (no .log batch log — compact .pcvc chunk snapshots only).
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
                    tracing::error!("checkpoint write error (leaving {} msgs unacked): {e}", to_ack.len());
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
