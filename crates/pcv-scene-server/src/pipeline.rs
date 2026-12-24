//! Composable, chainable post-processing pipeline runner for `pcv-scene-server`.
//!
//! Stages register a schema (`GET /pipeline/stages`) and execute asynchronously against a
//! session's `VoxelStore` (and `RIG_PLACED` JetStream stream when ray geometry is needed).
//! Every mask-producing stage (`clean`, `floater`, ...) accepts an optional `parent_run_id`,
//! inherits the parent's `.pcvm` voxel mask, and outputs a cumulative `.pcvm` mask applied
//! at serve time — enabling arbitrary per-recording chains without duplicating chunk files.

use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::{Arc, RwLock};
use std::time::{Duration, Instant};

use anyhow::{bail, Context, Result};
use async_nats::jetstream;
use async_nats::jetstream::consumer::pull::Config as PullConfig;
use async_nats::jetstream::consumer::{AckPolicy, DeliverPolicy};
use chrono::{DateTime, Utc};
use futures_util::StreamExt;
use prost::Message as ProstMessage;
use serde::{Deserialize, Serialize};
use serde_json::Value;

use pcv_proto::v2::PlacedCloud;
use pcv_proto::NATS_STREAM_PLACED;
use pcv_voxelstore::{
    apply_floater_cleanup, apply_ray_threshold, export_ply, RayCounts, RayTracer, VoxelMask,
    VoxelStore,
};

use crate::ws::{ViewerHandle, ViewerOut};

#[derive(Debug, Clone, Serialize)]
pub struct ParamSpec {
    pub name: &'static str,
    pub default: f64,
    pub min: f64,
    pub max: f64,
    pub step: f64,
    pub doc: &'static str,
}

#[derive(Debug, Clone, Serialize)]
pub struct StageSpec {
    pub id: &'static str,
    pub order: u32,
    pub label: &'static str,
    pub kind: &'static str,
    pub chainable: bool,
    pub doc: &'static str,
    pub params: Vec<ParamSpec>,
}

pub fn registered_stages() -> Vec<StageSpec> {
    vec![
        StageSpec {
            id: "clean",
            order: 1,
            label: "Ray-Trace Clean",
            kind: "mask",
            chainable: true,
            doc: "3D DDA ray-traversal validation: removes transient voxels shot through by later rays.",
            params: vec![
                ParamSpec {
                    name: "min_hits",
                    default: 2.0,
                    min: 1.0,
                    max: 20.0,
                    step: 1.0,
                    doc: "Minimum LiDAR hits required to keep a 4 cm voxel",
                },
                ParamSpec {
                    name: "max_pass_ratio",
                    default: 2.0,
                    min: 0.1,
                    max: 20.0,
                    step: 0.1,
                    doc: "Max allowed pass-through rays per hit before masking as transient",
                },
                ParamSpec {
                    name: "ray_stride",
                    default: 4.0,
                    min: 1.0,
                    max: 8.0,
                    step: 1.0,
                    doc: "Ray decimation stride on first trace (4 = every 4th point, 1 = all; cached to ray_counts.pcvr)",
                },
            ],
        },
        StageSpec {
            id: "floater",
            order: 2,
            label: "Floater Cleanup",
            kind: "mask",
            chainable: true,
            doc: "Removes isolated floating voxels with fewer than min_neighbors surviving neighbors.",
            params: vec![
                ParamSpec {
                    name: "radius_voxels",
                    default: 2.0,
                    min: 1.0,
                    max: 5.0,
                    step: 1.0,
                    doc: "Neighborhood search radius in 4 cm voxels (2 = 8 cm)",
                },
                ParamSpec {
                    name: "min_neighbors",
                    default: 3.0,
                    min: 1.0,
                    max: 26.0,
                    step: 1.0,
                    doc: "Minimum occupied neighbor voxels within radius to survive",
                },
            ],
        },
        StageSpec {
            id: "export",
            order: 3,
            label: "Export PLY",
            kind: "job",
            chainable: true,
            doc: "Exports the surviving point cloud (raw or from any chained mask run) as binary PLY.",
            params: vec![],
        },
    ]
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RunRecord {
    pub id: String,
    pub session_id: String,
    pub stage: String,
    #[serde(default)]
    pub parent_run_id: Option<String>,
    pub params: HashMap<String, f64>,
    pub status: String, // "running" | "done" | "failed"
    pub started_at: DateTime<Utc>,
    #[serde(default)]
    pub duration_ms: Option<u64>,
    #[serde(default)]
    pub summary: Option<Value>,
    #[serde(default)]
    pub error: Option<String>,
    #[serde(default)]
    pub mask_file: Option<String>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct ChainStep {
    pub stage: String,
    #[serde(default)]
    pub params: HashMap<String, f64>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct StartRunRequest {
    #[serde(default)]
    pub stage: Option<String>,
    #[serde(default)]
    pub params: HashMap<String, f64>,
    #[serde(default)]
    pub parent_run_id: Option<String>,
    #[serde(default)]
    pub chain: Option<Vec<ChainStep>>,
}

pub struct PipelineManager {
    pub data_dir: PathBuf,
    pub nats_url: String,
    pub runs: RwLock<HashMap<String, Vec<RunRecord>>>,
}

impl PipelineManager {
    pub fn new(data_dir: PathBuf, nats_url: String) -> Self {
        Self {
            data_dir,
            nats_url,
            runs: RwLock::new(HashMap::new()),
        }
    }

    pub fn exports_dir(&self) -> PathBuf {
        self.data_dir.join("exports")
    }

    fn runs_dir(&self, session_id: &str) -> PathBuf {
        self.data_dir.join(session_id).join("runs")
    }

    fn masks_dir(&self, session_id: &str) -> PathBuf {
        self.data_dir.join(session_id).join("masks")
    }

    fn ray_counts_path(&self, session_id: &str) -> PathBuf {
        self.data_dir.join(session_id).join("ray_counts.pcvr")
    }

    /// Reload all persisted run records and `.pcvm` masks from disk into `VoxelStore`.
    pub fn load_all(&self, store: &mut VoxelStore) {
        let Ok(entries) = fs::read_dir(&self.data_dir) else {
            return;
        };
        let mut all_runs: HashMap<String, Vec<RunRecord>> = HashMap::new();
        for entry in entries.flatten() {
            if !entry.path().is_dir() {
                continue;
            }
            let session_id = entry.file_name().to_string_lossy().to_string();
            if session_id == "exports" {
                continue;
            }
            let rdir = self.runs_dir(&session_id);
            let Ok(rentries) = fs::read_dir(&rdir) else {
                continue;
            };
            let mut sruns = Vec::new();
            for re in rentries.flatten() {
                if re.path().extension().and_then(|e| e.to_str()) != Some("json") {
                    continue;
                }
                if let Ok(txt) = fs::read_to_string(re.path()) {
                    if let Ok(mut rec) = serde_json::from_str::<RunRecord>(&txt) {
                        if rec.status == "running" {
                            rec.status = "failed".into();
                            rec.error = Some("interrupted by server restart".into());
                        }
                        if rec.status == "done" {
                            if let Some(mf) = &rec.mask_file {
                                let mpath = self.data_dir.join(&session_id).join(mf);
                                if let Ok(mask) = VoxelMask::load(&mpath) {
                                    if let Some(sess) = store.sessions.get_mut(&session_id) {
                                        sess.masks.insert(rec.id.clone(), mask);
                                    }
                                }
                            }
                        }
                        sruns.push(rec);
                    }
                }
            }
            sruns.sort_by(|a, b| b.started_at.cmp(&a.started_at));
            // Default mask = latest completed mask run.
            if let Some(sess) = store.sessions.get_mut(&session_id) {
                sess.default_mask_id = sruns
                    .iter()
                    .find(|r| r.status == "done" && r.mask_file.is_some())
                    .map(|r| r.id.clone());
            }
            if !sruns.is_empty() {
                all_runs.insert(session_id, sruns);
            }
        }
        *self.runs.write().unwrap() = all_runs;
    }

    pub fn list_runs(&self, session_id: &str) -> Vec<RunRecord> {
        self.runs
            .read()
            .unwrap()
            .get(session_id)
            .cloned()
            .unwrap_or_default()
    }

    pub fn get_run(&self, session_id: &str, run_id: &str) -> Option<RunRecord> {
        self.runs
            .read()
            .unwrap()
            .get(session_id)?
            .iter()
            .find(|r| r.id == run_id)
            .cloned()
    }

    fn save_run(&self, rec: &RunRecord) {
        let dir = self.runs_dir(&rec.session_id);
        let _ = fs::create_dir_all(&dir);
        let path = dir.join(format!("{}.json", rec.id));
        if let Ok(json) = serde_json::to_string_pretty(rec) {
            let tmp = path.with_extension("json.tmp");
            if fs::write(&tmp, json).is_ok() {
                let _ = fs::rename(&tmp, &path);
            }
        }
        let mut map = self.runs.write().unwrap();
        let list = map.entry(rec.session_id.clone()).or_default();
        if let Some(existing) = list.iter_mut().find(|r| r.id == rec.id) {
            *existing = rec.clone();
        } else {
            list.insert(0, rec.clone());
        }
    }

    pub fn delete_run(&self, session_id: &str, run_id: &str, store: &Arc<RwLock<VoxelStore>>) -> bool {
        let mut removed = None;
        {
            let mut map = self.runs.write().unwrap();
            if let Some(list) = map.get_mut(session_id) {
                if let Some(pos) = list.iter().position(|r| r.id == run_id) {
                    removed = Some(list.remove(pos));
                }
            }
        }
        let Some(rec) = removed else {
            return false;
        };
        let _ = fs::remove_file(self.runs_dir(session_id).join(format!("{run_id}.json")));
        if let Some(mf) = &rec.mask_file {
            let _ = fs::remove_file(self.data_dir.join(session_id).join(mf));
        }
        if let Some(file) = rec
            .summary
            .as_ref()
            .and_then(|s| s.get("file"))
            .and_then(|f| f.as_str())
        {
            let _ = fs::remove_file(self.exports_dir().join(file));
        }
        if let Ok(mut st) = store.write() {
            if let Some(sess) = st.sessions.get_mut(session_id) {
                sess.masks.remove(run_id);
                if sess.default_mask_id.as_deref() == Some(run_id) {
                    sess.default_mask_id = self
                        .list_runs(session_id)
                        .into_iter()
                        .find(|r| r.status == "done" && r.mask_file.is_some())
                        .map(|r| r.id);
                }
            }
        }
        true
    }

    /// Start a single stage run or a multi-stage chain asynchronously.
    /// Returns the first created `RunRecord` (or all records for a chain).
    pub fn start_runs(
        self: &Arc<Self>,
        session_id: String,
        req: StartRunRequest,
        store: Arc<RwLock<VoxelStore>>,
        viewers: Arc<RwLock<HashMap<u64, ViewerHandle>>>,
    ) -> Result<Vec<RunRecord>> {
        {
            let st = store.read().unwrap();
            if !st.sessions.contains_key(&session_id) {
                bail!("session not found: {session_id}");
            }
        }

        let steps: Vec<ChainStep> = if let Some(chain) = req.chain {
            if chain.is_empty() {
                bail!("chain must contain at least one stage");
            }
            chain
        } else if let Some(stage) = req.stage {
            vec![ChainStep {
                stage,
                params: req.params,
            }]
        } else {
            bail!("request must specify 'stage' or 'chain'");
        };

        let valid_ids: Vec<&str> = registered_stages().iter().map(|s| s.id).collect();
        for step in &steps {
            if !valid_ids.contains(&step.stage.as_str()) {
                bail!("unknown stage '{}'", step.stage);
            }
        }

        // Pre-allocate run IDs and parent links so the caller gets the full chain immediately.
        let now_ms = Utc::now().timestamp_millis();
        let mut records = Vec::with_capacity(steps.len());
        let mut prev_parent = req.parent_run_id.filter(|s| !s.is_empty());
        for (idx, step) in steps.iter().enumerate() {
            let id = format!("{}-{}-{}", step.stage, now_ms, idx);
            let rec = RunRecord {
                id: id.clone(),
                session_id: session_id.clone(),
                stage: step.stage.clone(),
                parent_run_id: prev_parent.clone(),
                params: step.params.clone(),
                status: "running".into(),
                started_at: Utc::now(),
                duration_ms: None,
                summary: None,
                error: None,
                mask_file: None,
            };
            self.save_run(&rec);
            // Export doesn't produce a mask, so only mask stages advance parent_run_id.
            if step.stage != "export" {
                prev_parent = Some(id);
            }
            records.push(rec);
        }

        let mgr = Arc::clone(self);
        let recs_bg = records.clone();
        tokio::spawn(async move {
            let mut failed_upstream = false;
            for mut rec in recs_bg {
                if failed_upstream {
                    rec.status = "failed".into();
                    rec.error = Some("skipped because upstream stage failed".into());
                    mgr.save_run(&rec);
                    continue;
                }
                let t0 = Instant::now();
                let res = mgr.execute_one(&rec, &store).await;
                rec.duration_ms = Some(t0.elapsed().as_millis() as u64);
                match res {
                    Ok((summary, mask_file)) => {
                        rec.status = "done".into();
                        rec.summary = Some(summary);
                        rec.mask_file = mask_file;
                        mgr.save_run(&rec);
                        broadcast_rebuilt(&viewers, &rec.session_id, &rec.id);
                        tracing::info!(
                            session_id = %rec.session_id,
                            run_id = %rec.id,
                            stage = %rec.stage,
                            duration_ms = rec.duration_ms.unwrap_or(0),
                            "pipeline stage completed"
                        );
                    }
                    Err(e) => {
                        rec.status = "failed".into();
                        rec.error = Some(format!("{e:#}"));
                        mgr.save_run(&rec);
                        failed_upstream = true;
                        tracing::error!(
                            session_id = %rec.session_id,
                            run_id = %rec.id,
                            stage = %rec.stage,
                            error = %e,
                            "pipeline stage failed"
                        );
                    }
                }
            }
        });

        Ok(records)
    }

    async fn execute_one(
        &self,
        rec: &RunRecord,
        store: &Arc<RwLock<VoxelStore>>,
    ) -> Result<(Value, Option<String>)> {
        match rec.stage.as_str() {
            "clean" => self.run_ray_clean(rec, store).await,
            "floater" => self.run_floater_clean(rec, store).await,
            "export" => self.run_export_ply(rec, store).await,
            other => bail!("unsupported stage {other}"),
        }
    }

    async fn run_ray_clean(
        &self,
        rec: &RunRecord,
        store: &Arc<RwLock<VoxelStore>>,
    ) -> Result<(Value, Option<String>)> {
        let min_hits = rec.params.get("min_hits").copied().unwrap_or(2.0).max(1.0) as u32;
        let max_pass_ratio = rec
            .params
            .get("max_pass_ratio")
            .copied()
            .unwrap_or(2.0)
            .max(0.0);
        let ray_stride = rec
            .params
            .get("ray_stride")
            .copied()
            .unwrap_or(4.0)
            .max(1.0) as usize;

        let pcvr_path = self.ray_counts_path(&rec.session_id);
        let ray_counts = if pcvr_path.exists() {
            let p = pcvr_path.clone();
            tokio::task::spawn_blocking(move || RayCounts::load(&p))
                .await
                .context("join ray count load")??
        } else {
            self.compute_and_cache_ray_counts(&rec.session_id, ray_stride, store, &pcvr_path)
                .await?
        };

        let store_bg = Arc::clone(store);
        let sid = rec.session_id.clone();
        let parent_id = rec.parent_run_id.clone();
        let run_id = rec.id.clone();
        let mask_rel = format!("masks/{run_id}.pcvm");
        let mask_path = self.masks_dir(&sid).join(format!("{run_id}.pcvm"));

        let summary = tokio::task::spawn_blocking(move || -> Result<Value> {
            let (mask, summary) = {
                let st = store_bg.read().unwrap();
                let sess = st
                    .sessions
                    .get(&sid)
                    .ok_or_else(|| anyhow::anyhow!("session disappeared: {sid}"))?;
                let parent_mask = parent_id.as_deref().and_then(|pid| sess.masks.get(pid));
                apply_ray_threshold(sess, &ray_counts, parent_mask, min_hits, max_pass_ratio)
            };
            mask.save_atomic(&mask_path)?;
            {
                let mut st = store_bg.write().unwrap();
                if let Some(sess) = st.sessions.get_mut(&sid) {
                    sess.masks.insert(run_id.clone(), mask);
                    sess.default_mask_id = Some(run_id);
                }
            }
            Ok(serde_json::to_value(summary)?)
        })
        .await
        .context("join ray threshold")??;

        Ok((summary, Some(mask_rel)))
    }

    async fn compute_and_cache_ray_counts(
        &self,
        session_id: &str,
        stride: usize,
        store: &Arc<RwLock<VoxelStore>>,
        pcvr_path: &Path,
    ) -> Result<RayCounts> {
        let tracer = Arc::new({
            let st = store.read().unwrap();
            let sess = st
                .sessions
                .get(session_id)
                .ok_or_else(|| anyhow::anyhow!("session not found: {session_id}"))?;
            RayTracer::from_session(sess, st.chunk_size_m, st.ladder.fuse_voxel_m)
        });

        let client = async_nats::connect(&self.nats_url)
            .await
            .context("connect to NATS for RIG_PLACED ray tracing")?;
        let js = jetstream::new(client);
        let stream = js
            .get_stream(NATS_STREAM_PLACED)
            .await
            .context("RIG_PLACED stream not found (and no cached ray_counts.pcvr on disk)")?;

        let subject = format!("rig.{session_id}.placed");
        let consumer = stream
            .create_consumer(PullConfig {
                deliver_policy: DeliverPolicy::All,
                ack_policy: AckPolicy::None,
                filter_subject: subject.clone(),
                ..Default::default()
            })
            .await
            .with_context(|| format!("create ephemeral consumer on {subject}"))?;

        let n_threads = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(4)
            .clamp(1, 8);
        let mut total_msgs = 0u64;
        loop {
            let mut batch = consumer
                .fetch()
                .max_messages(128)
                .expires(Duration::from_millis(600))
                .messages()
                .await?;
            let mut got = 0usize;
            let mut clouds: Vec<PlacedCloud> = Vec::with_capacity(128);
            while let Some(msg_res) = batch.next().await {
                let msg = msg_res.map_err(|e| anyhow::anyhow!("NATS fetch error: {e}"))?;
                if let Ok(cloud) = PlacedCloud::decode(msg.payload.as_ref()) {
                    clouds.push(cloud);
                }
                got += 1;
            }
            if got == 0 {
                break;
            }
            total_msgs += got as u64;
            let tr = Arc::clone(&tracer);
            tokio::task::spawn_blocking(move || {
                let chunk_len = (clouds.len() + n_threads - 1) / n_threads;
                std::thread::scope(|s| {
                    for slice in clouds.chunks(chunk_len.max(1)) {
                        let tr_ref = &tr;
                        s.spawn(move || {
                            for c in slice {
                                if c.pose_t.len() >= 3 && c.pose_q.len() >= 4 {
                                    tr_ref.trace_spin(
                                        [c.pose_t[0], c.pose_t[1], c.pose_t[2]],
                                        [c.pose_q[0], c.pose_q[1], c.pose_q[2], c.pose_q[3]],
                                        &c.points_xyzi_f32le,
                                        stride,
                                    );
                                }
                            }
                        });
                    }
                });
            })
            .await
            .context("join ray trace batch")?;
        }

        if total_msgs == 0 {
            bail!(
                "no PlacedCloud spins found in RIG_PLACED for '{session_id}' and no cached ray_counts.pcvr exists"
            );
        }

        let tracer = Arc::try_unwrap(tracer)
            .map_err(|_| anyhow::anyhow!("ray tracer still referenced"))?;
        let counts = tracer.finish();
        let save_path = pcvr_path.to_path_buf();
        let counts_out = tokio::task::spawn_blocking(move || -> Result<RayCounts> {
            counts.save_atomic(&save_path)?;
            Ok(counts)
        })
        .await
        .context("join save ray counts")??;

        Ok(counts_out)
    }

    async fn run_floater_clean(
        &self,
        rec: &RunRecord,
        store: &Arc<RwLock<VoxelStore>>,
    ) -> Result<(Value, Option<String>)> {
        let radius_voxels = rec
            .params
            .get("radius_voxels")
            .copied()
            .unwrap_or(2.0)
            .clamp(1.0, 5.0) as i32;
        let min_neighbors = rec
            .params
            .get("min_neighbors")
            .copied()
            .unwrap_or(3.0)
            .clamp(1.0, 26.0) as usize;

        let store_bg = Arc::clone(store);
        let sid = rec.session_id.clone();
        let parent_id = rec.parent_run_id.clone();
        let run_id = rec.id.clone();
        let mask_rel = format!("masks/{run_id}.pcvm");
        let mask_path = self.masks_dir(&sid).join(format!("{run_id}.pcvm"));

        let summary = tokio::task::spawn_blocking(move || -> Result<Value> {
            let (mask, summary) = {
                let st = store_bg.read().unwrap();
                let sess = st
                    .sessions
                    .get(&sid)
                    .ok_or_else(|| anyhow::anyhow!("session disappeared: {sid}"))?;
                let parent_mask = parent_id.as_deref().and_then(|pid| sess.masks.get(pid));
                apply_floater_cleanup(
                    sess,
                    st.chunk_size_m,
                    st.ladder.fuse_voxel_m,
                    parent_mask,
                    radius_voxels,
                    min_neighbors,
                )
            };
            mask.save_atomic(&mask_path)?;
            {
                let mut st = store_bg.write().unwrap();
                if let Some(sess) = st.sessions.get_mut(&sid) {
                    sess.masks.insert(run_id.clone(), mask);
                    sess.default_mask_id = Some(run_id);
                }
            }
            Ok(serde_json::to_value(summary)?)
        })
        .await
        .context("join floater cleanup")??;

        Ok((summary, Some(mask_rel)))
    }

    async fn run_export_ply(
        &self,
        rec: &RunRecord,
        store: &Arc<RwLock<VoxelStore>>,
    ) -> Result<(Value, Option<String>)> {
        let store_bg = Arc::clone(store);
        let sid = rec.session_id.clone();
        let parent_id = rec.parent_run_id.clone();
        let file_name = format!("{}-{}.ply", sid, rec.id);
        let out_path = self.exports_dir().join(&file_name);

        let summary = tokio::task::spawn_blocking(move || -> Result<Value> {
            let st = store_bg.read().unwrap();
            let sess = st
                .sessions
                .get(&sid)
                .ok_or_else(|| anyhow::anyhow!("session disappeared: {sid}"))?;
            let mask = parent_id.as_deref().and_then(|pid| sess.masks.get(pid));
            let summary = export_ply(sess, mask, &out_path, file_name)?;
            Ok(serde_json::to_value(summary)?)
        })
        .await
        .context("join export ply")??;

        Ok((summary, None))
    }
}

fn broadcast_rebuilt(
    viewers: &Arc<RwLock<HashMap<u64, ViewerHandle>>>,
    session_id: &str,
    run_id: &str,
) {
    let payload = serde_json::json!({
        "type": "session_rebuilt",
        "session_id": session_id,
        "run_id": run_id,
    })
    .to_string();
    if let Ok(mut map) = viewers.write() {
        for vh in map.values_mut() {
            if vh.session_id == session_id {
                vh.held.clear();
                vh.try_send(ViewerOut::Text(payload.clone()));
            }
        }
    }
}
