//! Composable, chainable post-processing pipeline runner for `pcv-scene-server`.
//!
//! Stages register a schema (`GET /pipeline/stages`) and execute asynchronously against a
//! session's `VoxelStore` (and `RIG_PLACED` JetStream stream when ray geometry is needed).
//! Every mask-producing stage (`clean`, `floater`, ...) accepts an optional `parent_run_id`,
//! inherits the parent's `.pcvm` voxel mask, and outputs a cumulative `.pcvm` mask applied
//! at serve time — enabling arbitrary per-recording chains without duplicating chunk files.

use std::collections::{HashMap, HashSet};
use std::fs::{self, File};
use std::io::BufReader;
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
use pcv_proto::{placed_subject, read_length_delimited, NATS_STREAM_PLACED};
use pcv_voxelstore::{
    apply_floater_cleanup, apply_occlusion_threshold, apply_ray_threshold, export_ply,
    segment_clusters, segment_planes, MapKey, OcclusionTracer, RayCounts, RayTracer, VoxelLabels,
    VoxelMask, VoxelStore,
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
    pub input_kinds: &'static [&'static str],
    pub output_kind: &'static str,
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
            input_kinds: &["map", "mask"],
            output_kind: "mask",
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
            input_kinds: &["map", "mask"],
            output_kind: "mask",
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
            id: "occlude",
            order: 3,
            label: "Ray-Occlusion Clean",
            kind: "mask",
            input_kinds: &["map", "mask"],
            output_kind: "mask",
            chainable: true,
            doc: "Two-pass solid-barrier ray occlusion: removes mirror/TV ghost points whose observing rays had to penetrate established walls or ceilings.",
            params: vec![
                ParamSpec {
                    name: "barrier_min_hits",
                    default: 3.0,
                    min: 1.0,
                    max: 20.0,
                    step: 1.0,
                    doc: "Minimum hits for a surviving voxel to act as an opaque solid barrier",
                },
                ParamSpec {
                    name: "clearance_m",
                    default: 0.28,
                    min: 0.08,
                    max: 1.0,
                    step: 0.04,
                    doc: "Distance before the hit point excluded from barrier checks so grazing rays do not self-occlude",
                },
                ParamSpec {
                    name: "min_occluded_ratio",
                    default: 0.80,
                    min: 0.20,
                    max: 1.0,
                    step: 0.05,
                    doc: "Minimum fraction of occluded observing rays required to mask out a voxel",
                },
                ParamSpec {
                    name: "ray_stride",
                    default: 2.0,
                    min: 1.0,
                    max: 8.0,
                    step: 1.0,
                    doc: "Ray decimation stride (2 = every 2nd point, 1 = all)",
                },
            ],
        },
        StageSpec {
            id: "planes",
            order: 4,
            label: "Planes (Floor / Wall / Ceiling)",
            kind: "labels",
            input_kinds: &["map", "mask"],
            output_kind: "labels",
            chainable: true,
            doc: "Normal-guided voxel region growing labeling Floor, Wall, Ceiling, and mid-height/sloped planes (.pcvl + planes.json).",
            params: vec![
                ParamSpec {
                    name: "distance_m",
                    default: 0.06,
                    min: 0.02,
                    max: 0.30,
                    step: 0.01,
                    doc: "Max point-to-plane distance (meters) during region growing",
                },
                ParamSpec {
                    name: "angle_tol_deg",
                    default: 20.0,
                    min: 5.0,
                    max: 45.0,
                    step: 1.0,
                    doc: "Max local surface normal angle difference (degrees) between adjacent voxels",
                },
                ParamSpec {
                    name: "normal_radius_m",
                    default: 0.16,
                    min: 0.08,
                    max: 0.40,
                    step: 0.02,
                    doc: "Neighborhood radius (meters) for local PCA surface normal estimation",
                },
                ParamSpec {
                    name: "min_inliers",
                    default: 300.0,
                    min: 30.0,
                    max: 10000.0,
                    step: 50.0,
                    doc: "Minimum voxels required to accept a planar patch",
                },
                ParamSpec {
                    name: "vertical_tol_deg",
                    default: 20.0,
                    min: 5.0,
                    max: 45.0,
                    step: 1.0,
                    doc: "Angle tolerance (degrees) for horizontal (floor/ceiling) vs vertical (wall) classification",
                },
            ],
        },
        StageSpec {
            id: "clusters",
            order: 5,
            label: "Object Clustering (DBSCAN)",
            kind: "labels",
            input_kinds: &["map", "mask", "labels"],
            output_kind: "labels",
            chainable: true,
            doc: "DBSCAN 3D object clustering over non-structural voxels (accepts a Planes run to exclude Floor/Wall/Ceiling).",
            params: vec![
                ParamSpec {
                    name: "eps_m",
                    default: 0.08,
                    min: 0.04,
                    max: 0.50,
                    step: 0.02,
                    doc: "DBSCAN neighborhood radius in meters",
                },
                ParamSpec {
                    name: "min_neighbors",
                    default: 10.0,
                    min: 2.0,
                    max: 50.0,
                    step: 1.0,
                    doc: "Minimum non-plane neighbors within eps_m to qualify as a DBSCAN core voxel",
                },
                ParamSpec {
                    name: "min_cluster_voxels",
                    default: 50.0,
                    min: 10.0,
                    max: 5000.0,
                    step: 10.0,
                    doc: "Minimum voxels required to keep a detected object cluster",
                },
                ParamSpec {
                    name: "plane_margin_m",
                    default: 0.12,
                    min: 0.0,
                    max: 0.25,
                    step: 0.02,
                    doc: "Exclude voxels within this distance of Floor/Wall/Ceiling to sever contact skirts",
                },
            ],
        },
        StageSpec {
            id: "export",
            order: 6,
            label: "Export PLY",
            kind: "geometry",
            input_kinds: &["map", "mask"],
            output_kind: "geometry",
            chainable: true,
            doc: "Exports the surviving point cloud (raw or from any chained mask run) as binary PLY.",
            params: vec![],
        },
    ]
}

fn default_map_run_id() -> String {
    "default".into()
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RunRecord {
    pub id: String,
    pub session_id: String,
    #[serde(default = "default_map_run_id")]
    pub map_run_id: String,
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
    #[serde(default)]
    pub label_file: Option<String>,
    #[serde(default)]
    pub artifact_file: Option<String>,
}

struct StageOutput {
    summary: Value,
    mask_file: Option<String>,
    label_file: Option<String>,
    artifact_file: Option<String>,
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
    pub map_run_id: Option<String>,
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
    pub runs: RwLock<HashMap<MapKey, Vec<RunRecord>>>,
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

    pub fn map_dir(&self, session_id: &str, map_run_id: &str) -> PathBuf {
        self.data_dir
            .join(session_id)
            .join("maps")
            .join(map_run_id)
    }

    fn runs_dir(&self, session_id: &str, map_run_id: &str) -> PathBuf {
        self.map_dir(session_id, map_run_id).join("runs")
    }

    fn masks_dir(&self, session_id: &str, map_run_id: &str) -> PathBuf {
        self.map_dir(session_id, map_run_id).join("masks")
    }

    fn labels_dir(&self, session_id: &str, map_run_id: &str) -> PathBuf {
        self.map_dir(session_id, map_run_id).join("labels")
    }

    fn artifacts_dir(&self, session_id: &str, map_run_id: &str) -> PathBuf {
        self.map_dir(session_id, map_run_id).join("artifacts")
    }

    pub fn placed_pbseq_path(&self, session_id: &str, map_run_id: &str) -> PathBuf {
        self.map_dir(session_id, map_run_id).join("placed.pbseq")
    }

    /// Reload all persisted run records and `.pcvm` masks from disk into `VoxelStore`.
    pub fn load_all(&self, store: &mut VoxelStore) {
        let Ok(entries) = fs::read_dir(&self.data_dir) else {
            return;
        };
        let mut all_runs: HashMap<MapKey, Vec<RunRecord>> = HashMap::new();
        for entry in entries.flatten() {
            if !entry.path().is_dir() {
                continue;
            }
            let session_id = entry.file_name().to_string_lossy().to_string();
            if session_id == "exports" {
                continue;
            }
            let maps_dir = entry.path().join("maps");
            let Ok(mentries) = fs::read_dir(&maps_dir) else {
                continue;
            };
            for me in mentries.flatten() {
                if !me.path().is_dir() {
                    continue;
                }
                let map_run_id = me.file_name().to_string_lossy().to_string();
                let rdir = self.runs_dir(&session_id, &map_run_id);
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
                            rec.map_run_id = map_run_id.clone();
                            if rec.status == "running" {
                                rec.status = "failed".into();
                                rec.error = Some("interrupted by server restart".into());
                            }
                            if rec.status == "done" {
                                if let Some(mf) = &rec.mask_file {
                                    let mpath = self.map_dir(&session_id, &map_run_id).join(mf);
                                    if let Ok(mask) = VoxelMask::load(&mpath) {
                                        if let Some(sess) =
                                            store.get_map_mut(&session_id, &map_run_id)
                                        {
                                            sess.masks.insert(rec.id.clone(), mask);
                                        }
                                    }
                                }
                                if let Some(lf) = &rec.label_file {
                                    let lpath = self.map_dir(&session_id, &map_run_id).join(lf);
                                    if let Ok(lbls) = VoxelLabels::load_from_file(&lpath) {
                                        if let Some(sess) =
                                            store.get_map_mut(&session_id, &map_run_id)
                                        {
                                            sess.labels.insert(rec.id.clone(), lbls);
                                        }
                                    }
                                }
                            }
                            sruns.push(rec);
                        }
                    }
                }
                sruns.sort_by(|a, b| b.started_at.cmp(&a.started_at));
                // Default mask = latest completed mask run on this map.
                if let Some(sess) = store.get_map_mut(&session_id, &map_run_id) {
                    sess.default_mask_id = sruns
                        .iter()
                        .find(|r| r.status == "done" && r.mask_file.is_some())
                        .map(|r| r.id.clone());
                }
                if !sruns.is_empty() {
                    all_runs.insert(MapKey::new(session_id.clone(), map_run_id), sruns);
                }
            }
        }
        *self.runs.write().unwrap() = all_runs;
    }

    pub fn list_runs(&self, session_id: &str, map_run_id: &str) -> Vec<RunRecord> {
        self.runs
            .read()
            .unwrap()
            .get(&MapKey::new(session_id, map_run_id))
            .cloned()
            .unwrap_or_default()
    }

    pub fn get_run(&self, session_id: &str, map_run_id: &str, run_id: &str) -> Option<RunRecord> {
        self.runs
            .read()
            .unwrap()
            .get(&MapKey::new(session_id, map_run_id))?
            .iter()
            .find(|r| r.id == run_id)
            .cloned()
    }

    pub fn delete_map_runs(&self, session_id: &str, map_run_id: &str) {
        self.runs
            .write()
            .unwrap()
            .remove(&MapKey::new(session_id, map_run_id));
    }

    fn save_run(&self, rec: &RunRecord) {
        let dir = self.runs_dir(&rec.session_id, &rec.map_run_id);
        let _ = fs::create_dir_all(&dir);
        let path = dir.join(format!("{}.json", rec.id));
        if let Ok(json) = serde_json::to_string_pretty(rec) {
            let tmp = path.with_extension("json.tmp");
            if fs::write(&tmp, json).is_ok() {
                let _ = fs::rename(&tmp, &path);
            }
        }
        let mut map = self.runs.write().unwrap();
        let list = map
            .entry(MapKey::new(rec.session_id.clone(), rec.map_run_id.clone()))
            .or_default();
        if let Some(existing) = list.iter_mut().find(|r| r.id == rec.id) {
            *existing = rec.clone();
        } else {
            list.insert(0, rec.clone());
        }
    }

    pub fn delete_run(
        &self,
        session_id: &str,
        map_run_id: &str,
        run_id: &str,
        store: &Arc<RwLock<VoxelStore>>,
    ) -> bool {
        let key = MapKey::new(session_id, map_run_id);
        let mut removed = None;
        {
            let mut map = self.runs.write().unwrap();
            if let Some(list) = map.get_mut(&key) {
                if let Some(pos) = list.iter().position(|r| r.id == run_id) {
                    removed = Some(list.remove(pos));
                }
            }
        }
        let Some(rec) = removed else {
            return false;
        };
        let _ = fs::remove_file(
            self.runs_dir(session_id, map_run_id)
                .join(format!("{run_id}.json")),
        );
        if let Some(mf) = &rec.mask_file {
            let _ = fs::remove_file(self.map_dir(session_id, map_run_id).join(mf));
        }
        if let Some(lf) = &rec.label_file {
            let lpath = self.map_dir(session_id, map_run_id).join(lf);
            let _ = fs::remove_file(&lpath);
            let _ = fs::remove_file(lpath.with_extension("json"));
        }
        if let Some(af) = &rec.artifact_file {
            let _ = fs::remove_file(self.map_dir(session_id, map_run_id).join(af));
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
            if let Some(sess) = st.get_map_mut(session_id, map_run_id) {
                sess.masks.remove(run_id);
                sess.labels.remove(run_id);
                if sess.default_mask_id.as_deref() == Some(run_id) {
                    sess.default_mask_id = self
                        .list_runs(session_id, map_run_id)
                        .into_iter()
                        .find(|r| r.status == "done" && r.mask_file.is_some())
                        .map(|r| r.id);
                }
            }
        }
        true
    }

    /// Start a single stage run or a multi-stage chain asynchronously.
    /// Per confirmed rule: `map_run_id` MUST be explicitly provided (never defaults),
    /// the map run must be `"done"`, and any `parent_run_id` must exist on the same
    /// map run and be `"done"`.
    pub fn start_runs(
        self: &Arc<Self>,
        session_id: String,
        req: StartRunRequest,
        store: Arc<RwLock<VoxelStore>>,
        viewers: Arc<RwLock<HashMap<u64, ViewerHandle>>>,
    ) -> Result<Vec<RunRecord>> {
        let map_run_id = req
            .map_run_id
            .filter(|s| !s.is_empty())
            .ok_or_else(|| anyhow::anyhow!("map_run_id is required when starting a derivation"))?;

        let parent_run_id = req.parent_run_id.filter(|s| !s.is_empty());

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

        let stages = registered_stages();
        let stage_meta = |id: &str| stages.iter().find(|s| s.id == id);
        for step in &steps {
            if stage_meta(&step.stage).is_none() {
                bail!("unknown stage '{}'", step.stage);
            }
        }
        let first_accepts_labels = stage_meta(&steps[0].stage)
            .is_some_and(|s| s.input_kinds.contains(&"labels"));

        // Validate every subsequent step in a multi-step chain against the output kind
        // of the step that will feed it (e.g. reject `planes -> floater` or `planes -> export`).
        let mut upstream_kind: Option<&'static str> = None;
        for (idx, step) in steps.iter().enumerate() {
            let meta = stage_meta(&step.stage).unwrap();
            if idx > 0 {
                if let Some(uk) = upstream_kind {
                    if !meta.input_kinds.contains(&uk) {
                        bail!(
                            "stage '{}' cannot accept '{}' input from '{}'",
                            step.stage,
                            uk,
                            steps[idx - 1].stage
                        );
                    }
                }
            }
            if meta.output_kind == "mask" || meta.output_kind == "labels" {
                upstream_kind = Some(meta.output_kind);
            }
        }

        {
            let st = store.read().unwrap();
            let sess = st
                .get_map(&session_id, &map_run_id)
                .ok_or_else(|| anyhow::anyhow!("map run not found: {session_id}/{map_run_id}"))?;
            if sess.summary.status != "done" {
                bail!(
                    "cannot run stage on map run '{map_run_id}' while status is '{}'",
                    sess.summary.status
                );
            }
            if let Some(ref pid) = parent_run_id {
                let parent_rec = self
                    .get_run(&session_id, &map_run_id, pid)
                    .ok_or_else(|| {
                        anyhow::anyhow!(
                            "parent_run_id '{pid}' not found on map run '{map_run_id}'"
                        )
                    })?;
                if parent_rec.status != "done" {
                    bail!(
                        "parent_run_id '{pid}' is not done (status='{}')",
                        parent_rec.status
                    );
                }
                let has_mask = sess.masks.contains_key(pid);
                let has_labels = sess.labels.contains_key(pid);
                if !has_mask && !(first_accepts_labels && has_labels) {
                    bail!("parent_run_id '{pid}' does not have a compatible mask or label layer on '{map_run_id}'");
                }
            }
        }

        // Pre-allocate run IDs and parent links so the caller gets the full chain immediately.
        let now_ms = Utc::now().timestamp_millis();
        let mut records = Vec::with_capacity(steps.len());
        let mut prev_parent = parent_run_id;
        for (idx, step) in steps.iter().enumerate() {
            let id = format!("{}-{}-{}", step.stage, now_ms, idx);
            let rec = RunRecord {
                id: id.clone(),
                session_id: session_id.clone(),
                map_run_id: map_run_id.clone(),
                stage: step.stage.clone(),
                parent_run_id: prev_parent.clone(),
                params: step.params.clone(),
                status: "running".into(),
                started_at: Utc::now(),
                duration_ms: None,
                summary: None,
                error: None,
                mask_file: None,
                label_file: None,
                artifact_file: None,
            };
            self.save_run(&rec);
            if step.stage == "clean"
                || step.stage == "floater"
                || step.stage == "occlude"
                || step.stage == "planes"
            {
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
                rec.started_at = Utc::now();
                let t0 = Instant::now();
                let res = mgr.execute_one(&rec, &store).await;
                rec.duration_ms = Some(t0.elapsed().as_millis() as u64);
                match res {
                    Ok(out) => {
                        rec.status = "done".into();
                        rec.summary = Some(out.summary);
                        rec.mask_file = out.mask_file;
                        rec.label_file = out.label_file;
                        rec.artifact_file = out.artifact_file;
                        mgr.save_run(&rec);
                        broadcast_rebuilt(&viewers, &rec.session_id, &rec.map_run_id, &rec.id);
                        tracing::info!(
                            session_id = %rec.session_id,
                            map_run_id = %rec.map_run_id,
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
                            map_run_id = %rec.map_run_id,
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
    ) -> Result<StageOutput> {
        match rec.stage.as_str() {
            "clean" => {
                let (summary, mask_file) = self.run_ray_clean(rec, store).await?;
                Ok(StageOutput {
                    summary,
                    mask_file,
                    label_file: None,
                    artifact_file: None,
                })
            }
            "floater" => {
                let (summary, mask_file) = self.run_floater_clean(rec, store).await?;
                Ok(StageOutput {
                    summary,
                    mask_file,
                    label_file: None,
                    artifact_file: None,
                })
            }
            "occlude" => {
                let (summary, mask_file) = self.run_occlusion_clean(rec, store).await?;
                Ok(StageOutput {
                    summary,
                    mask_file,
                    label_file: None,
                    artifact_file: None,
                })
            }
            "planes" => self.run_planes_segment(rec, store).await,
            "clusters" => self.run_clusters_segment(rec, store).await,
            "export" => {
                let (summary, mask_file) = self.run_export_ply(rec, store).await?;
                Ok(StageOutput {
                    summary,
                    mask_file,
                    label_file: None,
                    artifact_file: None,
                })
            }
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

        let pcvr_path = self
            .map_dir(&rec.session_id, &rec.map_run_id)
            .join(format!("ray_counts_s{ray_stride}.pcvr"));
        let ray_counts = if pcvr_path.exists() {
            let p = pcvr_path.clone();
            tokio::task::spawn_blocking(move || RayCounts::load(&p))
                .await
                .context("join ray count load")??
        } else {
            self.compute_and_cache_ray_counts(
                &rec.session_id,
                &rec.map_run_id,
                ray_stride,
                store,
                &pcvr_path,
            )
            .await?
        };

        let store_bg = Arc::clone(store);
        let sid = rec.session_id.clone();
        let mid = rec.map_run_id.clone();
        let parent_id = rec.parent_run_id.clone();
        let run_id = rec.id.clone();
        let mask_rel = format!("masks/{run_id}.pcvm");
        let mask_path = self.masks_dir(&sid, &mid).join(format!("{run_id}.pcvm"));

        let summary = tokio::task::spawn_blocking(move || -> Result<Value> {
            let (mask, summary) = {
                let st = store_bg.read().unwrap();
                let sess = st
                    .get_map(&sid, &mid)
                    .ok_or_else(|| anyhow::anyhow!("map run disappeared: {sid}/{mid}"))?;
                let parent_mask = match parent_id.as_deref() {
                    Some(pid) => Some(sess.masks.get(pid).ok_or_else(|| {
                        anyhow::anyhow!("parent mask '{pid}' missing on {sid}/{mid}")
                    })?),
                    None => None,
                };
                apply_ray_threshold(sess, &ray_counts, parent_mask, min_hits, max_pass_ratio)
            };
            mask.save_atomic(&mask_path)?;
            {
                let mut st = store_bg.write().unwrap();
                if let Some(sess) = st.get_map_mut(&sid, &mid) {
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
        map_run_id: &str,
        stride: usize,
        store: &Arc<RwLock<VoxelStore>>,
        pcvr_path: &Path,
    ) -> Result<RayCounts> {
        let (tracer, expected_scans) = {
            let st = store.read().unwrap();
            let sess = st
                .get_map(session_id, map_run_id)
                .ok_or_else(|| anyhow::anyhow!("map run not found: {session_id}/{map_run_id}"))?;
            let exp = sess.summary.expected_spins.unwrap_or(sess.summary.point_batches);
            (
                Arc::new(RayTracer::from_session(
                    sess,
                    st.chunk_size_m,
                    st.ladder.fuse_voxel_m,
                )),
                exp,
            )
        };

        let n_threads = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(4)
            .clamp(1, 8);

        let pbseq_path = self.placed_pbseq_path(session_id, map_run_id);
        let traced_scans: u64 = if pbseq_path.exists() {
            let tr = Arc::clone(&tracer);
            tokio::task::spawn_blocking(move || -> Result<u64> {
                let f = File::open(&pbseq_path)
                    .with_context(|| format!("open {}", pbseq_path.display()))?;
                let mut r = BufReader::with_capacity(1024 * 1024, f);
                let mut seen: HashSet<u64> = HashSet::new();
                let mut batch: Vec<PlacedCloud> = Vec::with_capacity(128);
                let flush_batch = |clouds: &mut Vec<PlacedCloud>, tr: &Arc<RayTracer>| {
                    if clouds.is_empty() {
                        return;
                    }
                    let chunk_len = (clouds.len() + n_threads - 1) / n_threads;
                    std::thread::scope(|s| {
                        for slice in clouds.chunks(chunk_len.max(1)) {
                            let tr_ref = tr;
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
                    clouds.clear();
                };
                while let Some(cloud) = read_length_delimited::<PlacedCloud, _>(&mut r)? {
                    if seen.insert(cloud.spin_seq) {
                        batch.push(cloud);
                        if batch.len() >= 128 {
                            flush_batch(&mut batch, &tr);
                        }
                    }
                }
                flush_batch(&mut batch, &tr);
                Ok(seen.len() as u64)
            })
            .await
            .context("join pbseq ray trace")??
        } else {
            // Fallback for migrated legacy maps without placed.pbseq on disk.
            let client = async_nats::connect(&self.nats_url)
                .await
                .context("connect to NATS for RIG_PLACED ray tracing")?;
            let js = jetstream::new(client);
            let stream = js
                .get_stream(NATS_STREAM_PLACED)
                .await
                .context("RIG_PLACED stream not found (and no cached ray_counts.pcvr or placed.pbseq on disk)")?;

            let subject = if map_run_id == "default" {
                format!("rig.{session_id}.placed")
            } else {
                placed_subject(session_id, map_run_id)
            };
            let consumer = stream
                .create_consumer(PullConfig {
                    deliver_policy: DeliverPolicy::All,
                    ack_policy: AckPolicy::None,
                    filter_subject: subject.clone(),
                    ..Default::default()
                })
                .await
                .with_context(|| format!("create ephemeral consumer on {subject}"))?;

            let mut seen_spins: HashSet<u64> = HashSet::new();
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
                        if seen_spins.insert(cloud.spin_seq) {
                            clouds.push(cloud);
                        }
                    }
                    got += 1;
                }
                if got == 0 {
                    break;
                }
                if clouds.is_empty() {
                    continue;
                }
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
            seen_spins.len() as u64
        };

        if traced_scans == 0 {
            bail!(
                "no PlacedCloud spins found for '{session_id}/{map_run_id}' and no cached ray_counts.pcvr exists"
            );
        }
        if expected_scans > 0 && traced_scans != expected_scans {
            bail!(
                "ray-clean scan count mismatch for '{session_id}/{map_run_id}': traced {traced_scans} spins, expected {expected_scans} (refusing partial ray counts)"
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

    async fn run_occlusion_clean(
        &self,
        rec: &RunRecord,
        store: &Arc<RwLock<VoxelStore>>,
    ) -> Result<(Value, Option<String>)> {
        let barrier_min_hits = rec
            .params
            .get("barrier_min_hits")
            .copied()
            .unwrap_or(3.0)
            .max(1.0) as u32;
        let clearance_m = rec
            .params
            .get("clearance_m")
            .copied()
            .unwrap_or(0.28)
            .clamp(0.08, 1.0);
        let min_occluded_ratio = rec
            .params
            .get("min_occluded_ratio")
            .copied()
            .unwrap_or(0.80)
            .clamp(0.20, 1.0);
        let ray_stride = rec
            .params
            .get("ray_stride")
            .copied()
            .unwrap_or(2.0)
            .max(1.0) as usize;
        let origin_skip_m = 0.40;

        let (tracer, expected_scans) = {
            let st = store.read().unwrap();
            let sess = st
                .get_map(&rec.session_id, &rec.map_run_id)
                .ok_or_else(|| {
                    anyhow::anyhow!("map run not found: {}/{}", rec.session_id, rec.map_run_id)
                })?;
            let parent_mask = match rec.parent_run_id.as_deref() {
                Some(pid) => Some(sess.masks.get(pid).ok_or_else(|| {
                    anyhow::anyhow!(
                        "parent mask '{pid}' missing on {}/{}",
                        rec.session_id,
                        rec.map_run_id
                    )
                })?),
                None => None,
            };
            let exp = sess.summary.expected_spins.unwrap_or(sess.summary.point_batches);
            (
                Arc::new(OcclusionTracer::from_session(
                    sess,
                    parent_mask,
                    st.chunk_size_m,
                    st.ladder.fuse_voxel_m,
                    barrier_min_hits,
                    clearance_m,
                    origin_skip_m,
                )),
                exp,
            )
        };

        let n_threads = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(4)
            .clamp(1, 8);

        let pbseq_path = self.placed_pbseq_path(&rec.session_id, &rec.map_run_id);
        let traced_scans: u64 = if pbseq_path.exists() {
            let tr = Arc::clone(&tracer);
            tokio::task::spawn_blocking(move || -> Result<u64> {
                let f = File::open(&pbseq_path)
                    .with_context(|| format!("open {}", pbseq_path.display()))?;
                let mut r = BufReader::with_capacity(1024 * 1024, f);
                let mut seen: HashSet<u64> = HashSet::new();
                let mut batch: Vec<PlacedCloud> = Vec::with_capacity(128);
                let flush_batch = |clouds: &mut Vec<PlacedCloud>, tr: &Arc<OcclusionTracer>| {
                    if clouds.is_empty() {
                        return;
                    }
                    let chunk_len = (clouds.len() + n_threads - 1) / n_threads;
                    std::thread::scope(|s| {
                        for slice in clouds.chunks(chunk_len.max(1)) {
                            let tr_ref = tr;
                            s.spawn(move || {
                                for c in slice {
                                    if c.pose_t.len() >= 3 && c.pose_q.len() >= 4 {
                                        tr_ref.trace_spin(
                                            [c.pose_t[0], c.pose_t[1], c.pose_t[2]],
                                            [c.pose_q[0], c.pose_q[1], c.pose_q[2], c.pose_q[3]],
                                            &c.points_xyzi_f32le,
                                            ray_stride,
                                        );
                                    }
                                }
                            });
                        }
                    });
                    clouds.clear();
                };
                while let Some(cloud) = read_length_delimited::<PlacedCloud, _>(&mut r)? {
                    if seen.insert(cloud.spin_seq) {
                        batch.push(cloud);
                        if batch.len() >= 128 {
                            flush_batch(&mut batch, &tr);
                        }
                    }
                }
                flush_batch(&mut batch, &tr);
                Ok(seen.len() as u64)
            })
            .await
            .context("join pbseq occlusion trace")??
        } else {
            bail!(
                "placed.pbseq not found for '{}/{}' (required for ray-occlusion clean)",
                rec.session_id,
                rec.map_run_id
            );
        };

        if traced_scans == 0 {
            bail!(
                "no PlacedCloud spins found for '{}/{}'",
                rec.session_id,
                rec.map_run_id
            );
        }
        if expected_scans > 0 && traced_scans != expected_scans {
            bail!(
                "occlusion-clean scan count mismatch for '{}/{}': traced {traced_scans} spins, expected {expected_scans}",
                rec.session_id,
                rec.map_run_id
            );
        }

        let tracer = Arc::try_unwrap(tracer)
            .map_err(|_| anyhow::anyhow!("occlusion tracer still referenced"))?;
        let counts = tracer.finish();

        let store_bg = Arc::clone(store);
        let sid = rec.session_id.clone();
        let mid = rec.map_run_id.clone();
        let parent_id = rec.parent_run_id.clone();
        let run_id = rec.id.clone();
        let mask_rel = format!("masks/{run_id}.pcvm");
        let mask_path = self.masks_dir(&sid, &mid).join(format!("{run_id}.pcvm"));

        let summary = tokio::task::spawn_blocking(move || -> Result<Value> {
            let (mask, summary) = {
                let st = store_bg.read().unwrap();
                let sess = st
                    .get_map(&sid, &mid)
                    .ok_or_else(|| anyhow::anyhow!("map run disappeared: {sid}/{mid}"))?;
                let parent_mask = match parent_id.as_deref() {
                    Some(pid) => Some(sess.masks.get(pid).ok_or_else(|| {
                        anyhow::anyhow!("parent mask '{pid}' missing on {sid}/{mid}")
                    })?),
                    None => None,
                };
                apply_occlusion_threshold(sess, &counts, parent_mask, min_occluded_ratio)
            };
            mask.save_atomic(&mask_path)?;
            {
                let mut st = store_bg.write().unwrap();
                if let Some(sess) = st.get_map_mut(&sid, &mid) {
                    sess.masks.insert(run_id.clone(), mask);
                    sess.default_mask_id = Some(run_id);
                }
            }
            Ok(serde_json::to_value(summary)?)
        })
        .await
        .context("join occlusion threshold")??;

        Ok((summary, Some(mask_rel)))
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
        let mid = rec.map_run_id.clone();
        let parent_id = rec.parent_run_id.clone();
        let run_id = rec.id.clone();
        let mask_rel = format!("masks/{run_id}.pcvm");
        let mask_path = self.masks_dir(&sid, &mid).join(format!("{run_id}.pcvm"));

        let summary = tokio::task::spawn_blocking(move || -> Result<Value> {
            let (mask, summary) = {
                let st = store_bg.read().unwrap();
                let sess = st
                    .get_map(&sid, &mid)
                    .ok_or_else(|| anyhow::anyhow!("map run disappeared: {sid}/{mid}"))?;
                let parent_mask = match parent_id.as_deref() {
                    Some(pid) => Some(sess.masks.get(pid).ok_or_else(|| {
                        anyhow::anyhow!("parent mask '{pid}' missing on {sid}/{mid}")
                    })?),
                    None => None,
                };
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
                if let Some(sess) = st.get_map_mut(&sid, &mid) {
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

    async fn run_planes_segment(
        &self,
        rec: &RunRecord,
        store: &Arc<RwLock<VoxelStore>>,
    ) -> Result<StageOutput> {
        let distance_m = rec
            .params
            .get("distance_m")
            .copied()
            .unwrap_or(0.06)
            .clamp(0.02, 0.30);
        let angle_tol_deg = rec
            .params
            .get("angle_tol_deg")
            .copied()
            .unwrap_or(20.0)
            .clamp(5.0, 45.0);
        let normal_radius_m = rec
            .params
            .get("normal_radius_m")
            .copied()
            .unwrap_or(0.16)
            .clamp(0.08, 0.40);
        let min_inliers = rec
            .params
            .get("min_inliers")
            .copied()
            .unwrap_or(300.0)
            .clamp(30.0, 10000.0) as usize;
        let vertical_tol_deg = rec
            .params
            .get("vertical_tol_deg")
            .copied()
            .unwrap_or(20.0)
            .clamp(5.0, 45.0);

        let store_bg = Arc::clone(store);
        let sid = rec.session_id.clone();
        let mid = rec.map_run_id.clone();
        let parent_id = rec.parent_run_id.clone();
        let run_id = rec.id.clone();
        let label_rel = format!("labels/{run_id}.pcvl");
        let label_path = self.labels_dir(&sid, &mid).join(format!("{run_id}.pcvl"));
        let artifact_rel = format!("artifacts/{run_id}.planes.json");
        let artifact_path = self
            .artifacts_dir(&sid, &mid)
            .join(format!("{run_id}.planes.json"));

        let summary = tokio::task::spawn_blocking(move || -> Result<Value> {
            let (labels, summary) = {
                let st = store_bg.read().unwrap();
                let sess = st
                    .get_map(&sid, &mid)
                    .ok_or_else(|| anyhow::anyhow!("map run disappeared: {sid}/{mid}"))?;
                let parent_mask = match parent_id.as_deref() {
                    Some(pid) => sess.masks.get(pid),
                    None => None,
                };
                segment_planes(
                    sess,
                    parent_mask,
                    distance_m,
                    angle_tol_deg,
                    normal_radius_m,
                    min_inliers,
                    vertical_tol_deg,
                )
            };
            labels.save_to_file(&label_path)?;
            if let Some(parent) = artifact_path.parent() {
                fs::create_dir_all(parent)?;
            }
            let art_tmp = artifact_path.with_extension("json.tmp");
            fs::write(&art_tmp, serde_json::to_vec_pretty(&summary.planes)?)?;
            fs::rename(&art_tmp, &artifact_path)?;
            {
                let mut st = store_bg.write().unwrap();
                if let Some(sess) = st.get_map_mut(&sid, &mid) {
                    sess.labels.insert(run_id.clone(), labels);
                }
            }
            Ok(serde_json::to_value(summary)?)
        })
        .await
        .context("join planes segmentation")??;

        Ok(StageOutput {
            summary,
            mask_file: None,
            label_file: Some(label_rel),
            artifact_file: Some(artifact_rel),
        })
    }

    async fn run_clusters_segment(
        &self,
        rec: &RunRecord,
        store: &Arc<RwLock<VoxelStore>>,
    ) -> Result<StageOutput> {
        let eps_m = rec
            .params
            .get("eps_m")
            .copied()
            .unwrap_or(0.08)
            .clamp(0.04, 0.50);
        let min_neighbors = rec
            .params
            .get("min_neighbors")
            .copied()
            .unwrap_or(10.0)
            .clamp(2.0, 50.0) as usize;
        let min_cluster_voxels = rec
            .params
            .get("min_cluster_voxels")
            .copied()
            .unwrap_or(50.0)
            .clamp(10.0, 5000.0) as usize;
        let plane_margin_m = rec
            .params
            .get("plane_margin_m")
            .copied()
            .unwrap_or(0.12)
            .clamp(0.0, 0.25);

        let store_bg = Arc::clone(store);
        let sid = rec.session_id.clone();
        let mid = rec.map_run_id.clone();
        let parent_id = rec.parent_run_id.clone();
        // Walk parent_run_id up to find any ancestor mask (e.g. clusters -> planes -> floater).
        let mut ancestor_mask_id: Option<String> = None;
        let mut cursor = parent_id.clone();
        for _ in 0..8 {
            let Some(cid) = cursor else { break };
            let Some(prec) = self.get_run(&sid, &mid, &cid) else {
                break;
            };
            if prec.mask_file.is_some() {
                ancestor_mask_id = Some(cid);
                break;
            }
            cursor = prec.parent_run_id;
        }

        let run_id = rec.id.clone();
        let label_rel = format!("labels/{run_id}.pcvl");
        let label_path = self.labels_dir(&sid, &mid).join(format!("{run_id}.pcvl"));
        let artifact_rel = format!("artifacts/{run_id}.clusters.json");
        let artifact_path = self
            .artifacts_dir(&sid, &mid)
            .join(format!("{run_id}.clusters.json"));

        let summary = tokio::task::spawn_blocking(move || -> Result<Value> {
            let (labels, summary) = {
                let st = store_bg.read().unwrap();
                let sess = st
                    .get_map(&sid, &mid)
                    .ok_or_else(|| anyhow::anyhow!("map run disappeared: {sid}/{mid}"))?;
                let parent_labels = parent_id
                    .as_deref()
                    .and_then(|pid| sess.labels.get(pid));
                let parent_mask = ancestor_mask_id
                    .as_deref()
                    .and_then(|pid| sess.masks.get(pid));
                segment_clusters(
                    sess,
                    parent_mask,
                    parent_labels,
                    eps_m,
                    min_neighbors,
                    min_cluster_voxels,
                    plane_margin_m,
                )
            };
            labels.save_to_file(&label_path)?;
            if let Some(parent) = artifact_path.parent() {
                fs::create_dir_all(parent)?;
            }
            let art_tmp = artifact_path.with_extension("json.tmp");
            fs::write(&art_tmp, serde_json::to_vec_pretty(&summary.clusters)?)?;
            fs::rename(&art_tmp, &artifact_path)?;
            {
                let mut st = store_bg.write().unwrap();
                if let Some(sess) = st.get_map_mut(&sid, &mid) {
                    sess.labels.insert(run_id.clone(), labels);
                }
            }
            Ok(serde_json::to_value(summary)?)
        })
        .await
        .context("join cluster segmentation")??;

        Ok(StageOutput {
            summary,
            mask_file: None,
            label_file: Some(label_rel),
            artifact_file: Some(artifact_rel),
        })
    }

    async fn run_export_ply(
        &self,
        rec: &RunRecord,
        store: &Arc<RwLock<VoxelStore>>,
    ) -> Result<(Value, Option<String>)> {
        let store_bg = Arc::clone(store);
        let sid = rec.session_id.clone();
        let mid = rec.map_run_id.clone();
        let parent_id = rec.parent_run_id.clone();
        let file_name = format!("{}-{}-{}.ply", sid, mid, rec.id);
        let out_path = self.exports_dir().join(&file_name);

        let summary = tokio::task::spawn_blocking(move || -> Result<Value> {
            let st = store_bg.read().unwrap();
            let sess = st
                .get_map(&sid, &mid)
                .ok_or_else(|| anyhow::anyhow!("map run disappeared: {sid}/{mid}"))?;
            let mask = match parent_id.as_deref() {
                Some(pid) => Some(sess.masks.get(pid).ok_or_else(|| {
                    anyhow::anyhow!("parent mask '{pid}' missing on {sid}/{mid}")
                })?),
                None => None,
            };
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
    map_run_id: &str,
    run_id: &str,
) {
    let payload = serde_json::json!({
        "type": "session_rebuilt",
        "session_id": session_id,
        "map_run_id": map_run_id,
        "run_id": run_id,
    })
    .to_string();
    if let Ok(mut map) = viewers.write() {
        for vh in map.values_mut() {
            if vh.session_id == session_id && vh.map_run_id == map_run_id {
                vh.held.clear();
                vh.try_send(ViewerOut::Text(payload.clone()));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pcv_voxelstore::{DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS};

    #[test]
    fn start_runs_requires_explicit_done_map_and_valid_parent() {
        let dir = tempfile::tempdir().unwrap();
        let pm = Arc::new(PipelineManager::new(
            dir.path().to_path_buf(),
            "nats://127.0.0.1:4222".into(),
        ));
        let mut store =
            VoxelStore::new(DEFAULT_CHUNK_SIZE_M, DEFAULT_FUSE_VOXEL_M, DEFAULT_NUM_LEVELS);
        store.on_map_run_start("s1", "live", Some(0.25), Some(1), None, None, Some("live".into()));
        store.on_map_run_start("s1", "map-2", Some(0.10), Some(2), None, None, Some("refine".into()));
        store.on_map_run_done("s1", "map-2", 0, false, None);

        let store = Arc::new(RwLock::new(store));
        let viewers: Arc<RwLock<HashMap<u64, ViewerHandle>>> =
            Arc::new(RwLock::new(HashMap::new()));

        // 1. Missing map_run_id must be rejected.
        let err = pm
            .start_runs(
                "s1".into(),
                StartRunRequest {
                    map_run_id: None,
                    stage: Some("floater".into()),
                    params: HashMap::new(),
                    parent_run_id: None,
                    chain: None,
                },
                store.clone(),
                viewers.clone(),
            )
            .unwrap_err();
        assert!(format!("{err:#}").contains("map_run_id is required"));

        // 2. Running map must be rejected.
        let err = pm
            .start_runs(
                "s1".into(),
                StartRunRequest {
                    map_run_id: Some("live".into()),
                    stage: Some("floater".into()),
                    params: HashMap::new(),
                    parent_run_id: None,
                    chain: None,
                },
                store.clone(),
                viewers.clone(),
            )
            .unwrap_err();
        assert!(format!("{err:#}").contains("while status is 'running'"));

        // 3. Unknown parent_run_id on a done map must be rejected.
        let err = pm
            .start_runs(
                "s1".into(),
                StartRunRequest {
                    map_run_id: Some("map-2".into()),
                    stage: Some("floater".into()),
                    params: HashMap::new(),
                    parent_run_id: Some("nonexistent".into()),
                    chain: None,
                },
                store.clone(),
                viewers.clone(),
            )
            .unwrap_err();
        assert!(format!("{err:#}").contains("not found on map run"));

        // 4. Invalid multi-step chain (`planes -> floater` and `planes -> export`) must be rejected.
        for bad_next in ["floater", "export"] {
            let err = pm
                .start_runs(
                    "s1".into(),
                    StartRunRequest {
                        map_run_id: Some("map-2".into()),
                        stage: None,
                        params: HashMap::new(),
                        parent_run_id: None,
                        chain: Some(vec![
                            ChainStep {
                                stage: "planes".into(),
                                params: HashMap::new(),
                            },
                            ChainStep {
                                stage: bad_next.into(),
                                params: HashMap::new(),
                            },
                        ]),
                    },
                    store.clone(),
                    viewers.clone(),
                )
                .unwrap_err();
            assert!(
                format!("{err:#}").contains("cannot accept 'labels' input"),
                "expected labels-input rejection for planes -> {bad_next}, got: {err:#}"
            );
        }
    }
}
