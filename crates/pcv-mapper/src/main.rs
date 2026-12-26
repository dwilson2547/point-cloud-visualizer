mod pipeline;
mod rko_worker;
mod v1_raw;

use std::collections::{HashMap, HashSet};
use std::fs::File;
use std::io::BufReader;
use std::path::PathBuf;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use anyhow::Result;
use async_nats::jetstream::{self, stream};
use bytes::Bytes;
use clap::Parser;
use futures_util::StreamExt;
use pcv_head::extrinsics::RigExtrinsicsConfig;
use pcv_proto::v2::{
    archive_record, capture_meta, map_run_meta, ArchiveRecord, CaptureMeta, CaptureStart,
    CaptureStop, MapRunDone, MapRunMeta, MapRunStart, PlacedCloud, RawBatch,
};
use pcv_proto::{
    batch_msg_id, batch_subject, map_meta_msg_id, map_meta_subject, mapped_msg_id, mapped_subject,
    meta_msg_id, meta_subject, placed_msg_id, placed_subject, read_length_delimited,
    NATS_STREAM_PLACED, NATS_STREAM_RAW,
};
use prost::Message;
use serde::Serialize;
use tracing_subscriber::EnvFilter;

use crate::pipeline::{default_body_cylinder, MapperPipeline, PipelineOptions};
use crate::rko_worker::RkoWorkerConfig;
use crate::v1_raw::build_batches_from_v1_dir;

#[derive(Debug, Parser)]
#[command(name = "pcv-mapper", about = "V2 unified dual-lidar + IMU RKO-LIO mapper")]
struct Cli {
    #[arg(long, env = "PCV_NATS_URL", default_value = "nats://127.0.0.1:4222")]
    nats_url: String,

    /// Path to rko-lio venv Python interpreter
    #[arg(
        long,
        env = "PCV_RKO_PYTHON",
        default_value = "/home/daniel/workspace/tools/point-cloud-visualizer/clients/rko-lio/.venv/bin/python"
    )]
    rko_python: String,

    /// Working directory for `python -m pcv_rko_lio.worker`
    #[arg(
        long,
        env = "PCV_RKO_CWD",
        default_value = "/home/daniel/workspace/tools/point-cloud-visualizer/clients/rko-lio"
    )]
    rko_cwd: String,

    #[arg(long, env = "PCV_VOXEL_SIZE", default_value_t = 0.25)]
    voxel_size: f64,

    #[arg(long, env = "PCV_RKO_THREADS", default_value_t = 1)]
    rko_threads: usize,

    #[arg(long, default_value_t = 0.5)]
    min_range: f64,

    #[arg(long, default_value_t = 100.0)]
    max_range: f64,

    /// Use VLP-16 Table 9-1 vertical laser heights ("heights" profile)
    #[arg(long)]
    heights: bool,

    /// Keep operator body points instead of filtering them out
    #[arg(long)]
    keep_body: bool,

    /// Optional explicit IMU<->LidarA clock offset (µs)
    #[arg(long)]
    imu_offset_us: Option<f64>,

    /// Optional per-sensor transport offsets (µs)
    #[arg(long, default_value_t = 0)]
    lidar_a_time_offset_us: i64,
    #[arg(long, default_value_t = 0)]
    lidar_b_time_offset_us: i64,
    #[arg(long, default_value_t = 0)]
    imu_time_offset_us: i64,

    /// Filter NATS consumer to a single capture_id (e.g. walk-2026-12-23-112457)
    #[arg(long)]
    capture_id: Option<String>,

    /// Stop NATS consumer automatically once `CaptureStop` + all batches up to `final_seq` are mapped
    #[arg(long)]
    stop_after_capture: bool,

    /// Optional path to write trajectory JSON + return error summary
    #[arg(long)]
    trajectory_out: Option<PathBuf>,

    /// Opaque map run identifier (defaults to "live" for live NATS mapping)
    #[arg(long, env = "PCV_MAP_RUN_ID", default_value = "live")]
    map_run_id: String,

    /// Mode: replay a v2 `rig.pbseq` archive file offline
    #[arg(long)]
    replay_pbseq: Option<PathBuf>,

    /// Publish PlacedCloud + MapRunMeta to NATS RIG_PLACED during --replay-pbseq
    #[arg(long)]
    publish: bool,

    /// Mode: publish a legacy v1 `<dir>/{a.raw,b.raw}` recording into NATS RIG_META + RIG_RAW
    #[arg(long)]
    publish_v1_raw: Option<PathBuf>,

    /// Replay speed multiplier for --publish-v1-raw (1.0 = real time, 0 = as fast as possible)
    #[arg(long, default_value_t = 1.0)]
    speed: f64,

    /// Optional max seconds to publish/replay (for quick tests)
    #[arg(long)]
    max_seconds: Option<f64>,
}

#[derive(Debug, Clone, Serialize)]
struct TrajectorySample {
    spin_seq: u64,
    timestamp_us: u64,
    t: [f64; 3],
    q: [f64; 4],
    point_count: u32,
}

#[derive(Debug, Serialize)]
struct TrajectoryReport {
    capture_id: String,
    spins: usize,
    path_length_m: f64,
    end_to_start_m: f64,
    wall_secs: f64,
    samples: Vec<TrajectorySample>,
}

fn make_pipeline_opts(cli: &Cli, explicit_imu_offset: Option<f64>) -> PipelineOptions {
    let mut extrinsics = RigExtrinsicsConfig::default();
    extrinsics.lidar_a_time_offset_us = cli.lidar_a_time_offset_us;
    extrinsics.lidar_b_time_offset_us = cli.lidar_b_time_offset_us;
    extrinsics.imu_time_offset_us = cli.imu_time_offset_us;

    PipelineOptions {
        extrinsics,
        with_heights: cli.heights,
        remove_body: !cli.keep_body,
        body_cylinder: default_body_cylinder(),
        explicit_imu_offset_us: cli.imu_offset_us.or(explicit_imu_offset),
        rko_cfg: RkoWorkerConfig {
            python_bin: cli.rko_python.clone(),
            worker_cwd: cli.rko_cwd.clone(),
            voxel_size: cli.voxel_size,
            max_num_threads: cli.rko_threads,
            min_range: cli.min_range,
            max_range: cli.max_range,
            imu_position_m: [0.0, 0.0, 0.0],
            extra_params: Vec::new(),
        },
    }
}

fn write_trajectory(path: &PathBuf, capture_id: &str, samples: &[TrajectorySample], wall_secs: f64) -> Result<()> {
    let mut path_len = 0.0f64;
    for w in samples.windows(2) {
        let dx = w[1].t[0] - w[0].t[0];
        let dy = w[1].t[1] - w[0].t[1];
        let dz = w[1].t[2] - w[0].t[2];
        path_len += (dx * dx + dy * dy + dz * dz).sqrt();
    }
    let end_to_start = if let (Some(a), Some(b)) = (samples.first(), samples.last()) {
        let dx = b.t[0] - a.t[0];
        let dy = b.t[1] - a.t[1];
        let dz = b.t[2] - a.t[2];
        (dx * dx + dy * dy + dz * dz).sqrt()
    } else {
        0.0
    };
    let report = TrajectoryReport {
        capture_id: capture_id.to_string(),
        spins: samples.len(),
        path_length_m: path_len,
        end_to_start_m: end_to_start,
        wall_secs,
        samples: samples.to_vec(),
    };
    std::fs::write(path, serde_json::to_vec_pretty(&report)?)?;
    tracing::info!(
        path = %path.display(),
        spins = report.spins,
        path_length_m = format!("{:.2}", path_len),
        end_to_start_m = format!("{:.3}", end_to_start),
        wall_secs = format!("{:.2}", wall_secs),
        "wrote trajectory report"
    );
    Ok(())
}

fn now_us() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_micros() as u64)
        .unwrap_or(0)
}

async fn ensure_placed_stream(js: &jetstream::Context) -> Result<()> {
    let subjects = vec![
        "rig.*.placed".into(),
        "rig.*.mapped".into(),
        "rig.*.map.*.placed".into(),
        "rig.*.map.*.meta".into(),
    ];
    let cfg = stream::Config {
        name: NATS_STREAM_PLACED.into(),
        subjects: subjects.clone(),
        storage: stream::StorageType::File,
        max_bytes: 16 * 1024 * 1024 * 1024, // 16 GiB
        duplicate_window: Duration::from_secs(600),
        ..Default::default()
    };
    let mut stream = js.get_or_create_stream(cfg.clone()).await?;
    let info = stream.info().await?;
    if subjects.iter().any(|s| !info.config.subjects.contains(s)) {
        js.update_stream(cfg).await?;
    }
    Ok(())
}

async fn publish_map_start(
    js: &jetstream::Context,
    capture_id: &str,
    map_run_id: &str,
    cli: &Cli,
    source: &str,
) -> Result<()> {
    let meta = MapRunMeta {
        capture_id: capture_id.to_string(),
        map_run_id: map_run_id.to_string(),
        event: Some(map_run_meta::Event::Start(MapRunStart {
            started_at_us: now_us(),
            voxel_size: cli.voxel_size,
            rko_threads: cli.rko_threads as u32,
            heights: cli.heights,
            keep_body: cli.keep_body,
            source: source.to_string(),
        })),
    };
    let mut headers = async_nats::HeaderMap::new();
    let msg_id = map_meta_msg_id(capture_id, map_run_id, "start");
    headers.insert("Nats-Msg-Id", msg_id.as_str());
    let subj = map_meta_subject(capture_id, map_run_id);
    let ack = js
        .publish_with_headers(subj, headers, Bytes::from(meta.encode_to_vec()))
        .await?;
    ack.await?;
    Ok(())
}

async fn publish_map_done(
    js: &jetstream::Context,
    capture_id: &str,
    map_run_id: &str,
    spin_count: u64,
    error: Option<String>,
) -> Result<()> {
    let meta = MapRunMeta {
        capture_id: capture_id.to_string(),
        map_run_id: map_run_id.to_string(),
        event: Some(map_run_meta::Event::Done(MapRunDone {
            finished_at_us: now_us(),
            spin_count,
            failed: error.is_some(),
            error: error.unwrap_or_default(),
        })),
    };
    let mut headers = async_nats::HeaderMap::new();
    let msg_id = map_meta_msg_id(capture_id, map_run_id, "done");
    headers.insert("Nats-Msg-Id", msg_id.as_str());
    let subj = map_meta_subject(capture_id, map_run_id);
    let ack = js
        .publish_with_headers(subj, headers, Bytes::from(meta.encode_to_vec()))
        .await?;
    ack.await?;
    Ok(())
}

async fn publish_placed(js: &jetstream::Context, cloud: &PlacedCloud) -> Result<()> {
    let map_run_id = if cloud.map_run_id.is_empty() {
        "default"
    } else {
        cloud.map_run_id.as_str()
    };
    let mut headers = async_nats::HeaderMap::new();
    let msg_id = placed_msg_id(&cloud.capture_id, map_run_id, cloud.spin_seq);
    headers.insert("Nats-Msg-Id", msg_id.as_str());
    let subj = placed_subject(&cloud.capture_id, map_run_id);
    let ack = js
        .publish_with_headers(subj, headers, Bytes::from(cloud.encode_to_vec()))
        .await?;
    ack.await?;
    Ok(())
}

async fn publish_mapped_done(js: &jetstream::Context, capture_id: &str) -> Result<()> {
    let mut headers = async_nats::HeaderMap::new();
    let msg_id = mapped_msg_id(capture_id);
    headers.insert("Nats-Msg-Id", msg_id.as_str());
    let subj = mapped_subject(capture_id);
    let ack = js
        .publish_with_headers(subj, headers, Bytes::from_static(b"done"))
        .await?;
    ack.await?;
    Ok(())
}

fn capture_id_from_subject(subject: &str) -> Option<&str> {
    let rest = subject.strip_prefix("rig.")?;
    let idx = rest.rfind('.')?;
    Some(&rest[..idx])
}

async fn load_completed_captures(js: &jetstream::Context) -> Result<std::collections::HashSet<String>> {
    let mut done = std::collections::HashSet::new();
    let stream = js.get_stream(NATS_STREAM_PLACED).await?;
    let mut consumer = stream
        .create_consumer(jetstream::consumer::pull::Config {
            filter_subject: "rig.*.mapped".into(),
            deliver_policy: jetstream::consumer::DeliverPolicy::All,
            ack_policy: jetstream::consumer::AckPolicy::None,
            ..Default::default()
        })
        .await?;

    loop {
        let pending = consumer.info().await?.num_pending;
        if pending == 0 {
            break;
        }
        let want = (pending as usize).min(1000);
        let mut batch = consumer
            .fetch()
            .max_messages(want)
            .expires(Duration::from_secs(5))
            .messages()
            .await?;
        let mut got = 0usize;
        while let Some(item) = batch.next().await {
            let msg = item.map_err(|e| anyhow::anyhow!("reading rig.*.mapped marker: {e}"))?;
            got += 1;
            if let Some(cid) = capture_id_from_subject(msg.subject.as_str()) {
                done.insert(cid.to_string());
            }
        }
        if got == 0 {
            anyhow::bail!(
                "timed out draining rig.*.mapped markers ({pending} still pending)"
            );
        }
    }
    Ok(done)
}

async fn run_publish_v1_raw(cli: &Cli, dir: &PathBuf) -> Result<()> {
    let capture_id = cli.capture_id.clone().unwrap_or_else(|| {
        dir.file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("v1-replay")
            .to_string()
    });
    let (imu_offset, batches) = build_batches_from_v1_dir(dir, &capture_id, 100, cli.max_seconds)?;
    tracing::info!(
        capture_id = %capture_id,
        batches = batches.len(),
        imu_offset_us = ?imu_offset,
        speed = cli.speed,
        "loaded v1 raw capture for NATS replay"
    );
    if batches.is_empty() {
        return Ok(());
    }

    let client = async_nats::connect(&cli.nats_url).await?;
    let js = jetstream::new(client);

    let extrinsics_json = serde_json::json!({
        "imu_offset_us": imu_offset,
    });
    let start_meta = CaptureMeta {
        capture_id: capture_id.clone(),
        event: Some(capture_meta::Event::Start(CaptureStart {
            wall_start_us: batches[0].wall_start_us,
            rig_id: "v1-replay".into(),
            calibration_profile: if cli.heights { "heights" } else { "plain" }.into(),
            extrinsics_json: Bytes::from(serde_json::to_vec(&extrinsics_json)?),
        })),
    };
    let mut h = async_nats::HeaderMap::new();
    let sid = meta_msg_id(&capture_id, "start");
    h.insert("Nats-Msg-Id", sid.as_str());
    js.publish_with_headers(
        meta_subject(&capture_id),
        h,
        Bytes::from(start_meta.encode_to_vec()),
    )
    .await?
    .await?;

    let t_wall_0 = Instant::now();
    let t_cap_0 = batches[0].wall_start_us;
    let total = batches.len();

    for b in &batches {
        if cli.speed > 0.0 {
            let cap_elapsed_us = b.wall_start_us.saturating_sub(t_cap_0) as f64;
            let target = Duration::from_secs_f64((cap_elapsed_us / 1e6) / cli.speed);
            if let Some(rem) = target.checked_sub(t_wall_0.elapsed()) {
                tokio::time::sleep(rem).await;
            }
        }
        let mut bh = async_nats::HeaderMap::new();
        let mid = batch_msg_id(&capture_id, b.batch_seq);
        bh.insert("Nats-Msg-Id", mid.as_str());
        js.publish_with_headers(
            batch_subject(&capture_id),
            bh,
            Bytes::from(b.encode_to_vec()),
        )
        .await?
        .await?;
    }

    let final_seq = (total - 1) as u64;
    let stop_meta = CaptureMeta {
        capture_id: capture_id.clone(),
        event: Some(capture_meta::Event::Stop(CaptureStop {
            wall_stop_us: batches.last().unwrap().wall_start_us,
            final_seq,
            udp_drops_a: 0,
            udp_drops_b: 0,
            channel_drops: 0,
            cam_streams: Vec::new(),
        })),
    };
    let mut sh = async_nats::HeaderMap::new();
    let stid = meta_msg_id(&capture_id, "stop");
    sh.insert("Nats-Msg-Id", stid.as_str());
    js.publish_with_headers(
        meta_subject(&capture_id),
        sh,
        Bytes::from(stop_meta.encode_to_vec()),
    )
    .await?
    .await?;

    tracing::info!(
        capture_id = %capture_id,
        batches = total,
        elapsed_s = format!("{:.2}", t_wall_0.elapsed().as_secs_f64()),
        "finished publishing v1 capture to NATS"
    );
    Ok(())
}

async fn run_replay_pbseq(cli: &Cli, path: &PathBuf) -> Result<()> {
    let t0 = Instant::now();
    let js = if cli.publish {
        let client = async_nats::connect(&cli.nats_url).await?;
        let js = jetstream::new(client);
        ensure_placed_stream(&js).await?;
        Some(js)
    } else {
        None
    };

    let f = File::open(path)?;
    let mut r = BufReader::with_capacity(1024 * 1024, f);
    let mut pipe: Option<MapperPipeline> = None;
    let mut cap_id = String::new();
    let mut samples = Vec::new();
    let mut seen_batches: HashSet<u64> = HashSet::new();
    let mut published_start = false;
    let mut emitted_spins = 0u64;

    while let Some(rec) = read_length_delimited::<ArchiveRecord, _>(&mut r)? {
        match rec.record {
            Some(archive_record::Record::Meta(meta)) => match meta.event {
                Some(capture_meta::Event::Start(start)) => {
                    // Guard against doubled archives: ignore any second CaptureStart once running.
                    if pipe.is_some() {
                        tracing::warn!(capture_id = %meta.capture_id, "ignoring duplicate CaptureStart in pbseq archive");
                        continue;
                    }
                    cap_id = cli.capture_id.clone().unwrap_or_else(|| meta.capture_id.clone());
                    let ext_off = serde_json::from_slice::<serde_json::Value>(&start.extrinsics_json)
                        .ok()
                        .and_then(|v| v.get("imu_offset_us").and_then(|x| x.as_f64()));
                    pipe = Some(MapperPipeline::new(
                        cap_id.clone(),
                        cli.map_run_id.clone(),
                        make_pipeline_opts(cli, ext_off),
                    )?);
                    if let Some(js) = &js {
                        publish_map_start(js, &cap_id, &cli.map_run_id, cli, "refine").await?;
                        published_start = true;
                    }
                }
                Some(capture_meta::Event::Stop(_)) => {
                    if !seen_batches.is_empty() {
                        tracing::info!(
                            capture_id = %cap_id,
                            batches = seen_batches.len(),
                            "reached CaptureStop in pbseq archive; stopping replay"
                        );
                        break;
                    }
                }
                None => {}
            },
            Some(archive_record::Record::Batch(batch)) => {
                if !seen_batches.insert(batch.batch_seq) {
                    continue;
                }
                if pipe.is_none() {
                    cap_id = cli.capture_id.clone().unwrap_or_else(|| batch.capture_id.clone());
                    pipe = Some(MapperPipeline::new(
                        cap_id.clone(),
                        cli.map_run_id.clone(),
                        make_pipeline_opts(cli, None),
                    )?);
                }
                if !published_start {
                    if let Some(js) = &js {
                        publish_map_start(js, &cap_id, &cli.map_run_id, cli, "refine").await?;
                        published_start = true;
                    }
                }
                let clouds = pipe.as_mut().unwrap().feed_batch(&batch)?;
                for c in clouds {
                    if let Some(js) = &js {
                        publish_placed(js, &c).await?;
                    }
                    emitted_spins += 1;
                    samples.push(TrajectorySample {
                        spin_seq: c.spin_seq,
                        timestamp_us: c.timestamp_us,
                        t: [c.pose_t[0], c.pose_t[1], c.pose_t[2]],
                        q: [c.pose_q[0], c.pose_q[1], c.pose_q[2], c.pose_q[3]],
                        point_count: c.point_count,
                    });
                }
            }
            None => {}
        }
    }

    if let Some(mut p) = pipe {
        for c in p.finish()? {
            if let Some(js) = &js {
                publish_placed(js, &c).await?;
            }
            emitted_spins += 1;
            samples.push(TrajectorySample {
                spin_seq: c.spin_seq,
                timestamp_us: c.timestamp_us,
                t: [c.pose_t[0], c.pose_t[1], c.pose_t[2]],
                q: [c.pose_q[0], c.pose_q[1], c.pose_q[2], c.pose_q[3]],
                point_count: c.point_count,
            });
        }
        if let Some(js) = &js {
            publish_map_done(js, &cap_id, &cli.map_run_id, emitted_spins, None).await?;
        }
        tracing::info!(
            capture_id = %cap_id,
            map_run_id = %cli.map_run_id,
            spins = emitted_spins,
            stats = ?p.stats,
            wall_s = format!("{:.2}", t0.elapsed().as_secs_f64()),
            "pbseq replay complete"
        );
    }

    if let Some(out) = &cli.trajectory_out {
        write_trajectory(out, &cap_id, &samples, t0.elapsed().as_secs_f64())?;
    }
    Ok(())
}

async fn run_nats_mapper(cli: &Cli) -> Result<()> {
    let client = async_nats::connect(&cli.nats_url).await?;
    let js = jetstream::new(client);
    ensure_placed_stream(&js).await?;

    let filter_subject = match &cli.capture_id {
        Some(id) => batch_subject(id),
        None => "rig.*.batch".into(),
    };
    let meta_filter = match &cli.capture_id {
        Some(id) => meta_subject(id),
        None => "rig.*.meta".into(),
    };

    // Read RIG_META first (non-blocking catch-up) to pick up any recorded imu_offset_us or CaptureStop.
    let meta_stream = js.get_stream("RIG_META").await?;
    let meta_consumer = meta_stream
        .create_consumer(jetstream::consumer::pull::Config {
            filter_subject: meta_filter,
            deliver_policy: jetstream::consumer::DeliverPolicy::All,
            ack_policy: jetstream::consumer::AckPolicy::None,
            inactive_threshold: Duration::from_secs(300),
            ..Default::default()
        })
        .await?;

    // Ephemeral DeliverPolicy::All consumer on RIG_RAW so restarting pcv-mapper mid-walk
    // replays from batch 0, rebuilds RKO-LIO's exact map/trajectory, and deduplicates
    // already-published PlacedClouds via Nats-Msg-Id with 0 lost spins!
    let raw_stream = js.get_stream(NATS_STREAM_RAW).await?;
    let raw_consumer = raw_stream
        .create_consumer(jetstream::consumer::pull::Config {
            filter_subject: filter_subject.clone(),
            deliver_policy: jetstream::consumer::DeliverPolicy::All,
            ack_policy: jetstream::consumer::AckPolicy::Explicit,
            ack_wait: Duration::from_secs(60),
            max_ack_pending: 64,
            inactive_threshold: Duration::from_secs(300),
            ..Default::default()
        })
        .await?;

    let mut completed_captures = if cli.capture_id.is_none() {
        load_completed_captures(&js).await?
    } else {
        std::collections::HashSet::new()
    };

    tracing::info!(
        nats_url = %cli.nats_url,
        filter = %filter_subject,
        voxel_size = cli.voxel_size,
        threads = cli.rko_threads,
        completed_captures = completed_captures.len(),
        "pcv-mapper ready and consuming RIG_RAW"
    );

    let mut meta_msgs = meta_consumer.messages().await?;
    let mut raw_msgs = raw_consumer.messages().await?;

    let mut pipelines: HashMap<String, MapperPipeline> = HashMap::new();
    let mut meta_offsets: HashMap<String, f64> = HashMap::new();
    let mut stop_final_seq: HashMap<String, u64> = HashMap::new();
    let mut last_seq_seen: HashMap<String, u64> = HashMap::new();
    let mut trajectories: HashMap<String, Vec<TrajectorySample>> = HashMap::new();
    let t_start = Instant::now();
    let mut sigterm = tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())?;

    loop {
        tokio::select! {
            _ = tokio::signal::ctrl_c() => {
                tracing::info!("SIGINT received; shutting down pcv-mapper");
                break;
            }
            _ = sigterm.recv() => {
                tracing::info!("SIGTERM received; shutting down pcv-mapper");
                break;
            }
            item = meta_msgs.next() => {
                let msg = match item {
                    Some(Ok(m)) => m,
                    Some(Err(e)) => anyhow::bail!("RIG_META consumer stream error: {e}"),
                    None => anyhow::bail!("RIG_META consumer stream ended unexpectedly"),
                };
                if let Ok(meta) = CaptureMeta::decode(msg.payload.as_ref()) {
                    match meta.event {
                        Some(capture_meta::Event::Start(start)) => {
                            if let Ok(v) = serde_json::from_slice::<serde_json::Value>(&start.extrinsics_json) {
                                if let Some(off) = v.get("imu_offset_us").and_then(|x| x.as_f64()) {
                                    meta_offsets.insert(meta.capture_id.clone(), off);
                                    if let Some(p) = pipelines.get_mut(&meta.capture_id) {
                                        p.set_explicit_imu_offset_us(off);
                                    }
                                }
                            }
                        }
                        Some(capture_meta::Event::Stop(stop)) => {
                            stop_final_seq.insert(meta.capture_id.clone(), stop.final_seq);
                            if let Some(&seen) = last_seq_seen.get(&meta.capture_id) {
                                if seen >= stop.final_seq {
                                    if let Some(mut p) = pipelines.remove(&meta.capture_id) {
                                        let clouds = p.finish()?;
                                        for c in clouds {
                                            publish_placed(&js, &c).await?;
                                            trajectories.entry(c.capture_id.clone()).or_default().push(TrajectorySample {
                                                spin_seq: c.spin_seq,
                                                timestamp_us: c.timestamp_us,
                                                t: [c.pose_t[0], c.pose_t[1], c.pose_t[2]],
                                                q: [c.pose_q[0], c.pose_q[1], c.pose_q[2], c.pose_q[3]],
                                                point_count: c.point_count,
                                            });
                                        }
                                        publish_map_done(&js, &meta.capture_id, &cli.map_run_id, p.stats.spins_emitted, None).await?;
                                        publish_mapped_done(&js, &meta.capture_id).await?;
                                        completed_captures.insert(meta.capture_id.clone());
                                        tracing::info!(capture_id = %meta.capture_id, stats = ?p.stats, "capture mapping complete");
                                    }
                                    if cli.stop_after_capture {
                                        break;
                                    }
                                }
                            }
                        }
                        None => {}
                    }
                }
            }
            item = raw_msgs.next() => {
                let msg = match item {
                    Some(Ok(m)) => m,
                    Some(Err(e)) => anyhow::bail!("RIG_RAW consumer stream error: {e}"),
                    None => anyhow::bail!("RIG_RAW consumer stream ended unexpectedly"),
                };
                if let Some(subj_cid) = capture_id_from_subject(msg.subject.as_str()) {
                    if completed_captures.contains(subj_cid) {
                        let _ = msg.ack().await;
                        continue;
                    }
                }
                let batch = match RawBatch::decode(msg.payload.as_ref()) {
                    Ok(b) => b,
                    Err(e) => {
                        tracing::error!("invalid RawBatch protobuf: {e}");
                        let _ = msg.ack().await;
                        continue;
                    }
                };
                let cid = batch.capture_id.clone();
                let seq = batch.batch_seq;
                if !pipelines.contains_key(&cid) {
                    let off = meta_offsets.get(&cid).copied();
                    let p = MapperPipeline::new(
                        cid.clone(),
                        cli.map_run_id.clone(),
                        make_pipeline_opts(cli, off),
                    )?;
                    publish_map_start(&js, &cid, &cli.map_run_id, cli, "live").await?;
                    pipelines.insert(cid.clone(), p);
                }
                let p = pipelines.get_mut(&cid).unwrap();
                let clouds = p.feed_batch(&batch)?;
                for c in clouds {
                    publish_placed(&js, &c).await?;
                    trajectories.entry(cid.clone()).or_default().push(TrajectorySample {
                        spin_seq: c.spin_seq,
                        timestamp_us: c.timestamp_us,
                        t: [c.pose_t[0], c.pose_t[1], c.pose_t[2]],
                        q: [c.pose_q[0], c.pose_q[1], c.pose_q[2], c.pose_q[3]],
                        point_count: c.point_count,
                    });
                }
                let _ = msg.ack().await;
                last_seq_seen.insert(cid.clone(), seq);

                if seq % 100 == 0 {
                    tracing::info!(
                        capture_id = %cid,
                        batch_seq = seq,
                        spins = p.stats.spins_emitted,
                        merged_ab = p.stats.spins_merged_ab,
                        a_only = p.stats.spins_a_only,
                        gated = p.stats.spins_gated,
                        "mapper progress"
                    );
                }

                if let Some(&final_seq) = stop_final_seq.get(&cid) {
                    if seq >= final_seq {
                        let clouds = p.finish()?;
                        for c in clouds {
                            publish_placed(&js, &c).await?;
                            trajectories.entry(cid.clone()).or_default().push(TrajectorySample {
                                spin_seq: c.spin_seq,
                                timestamp_us: c.timestamp_us,
                                t: [c.pose_t[0], c.pose_t[1], c.pose_t[2]],
                                q: [c.pose_q[0], c.pose_q[1], c.pose_q[2], c.pose_q[3]],
                                point_count: c.point_count,
                            });
                        }
                        publish_map_done(&js, &cid, &cli.map_run_id, p.stats.spins_emitted, None).await?;
                        publish_mapped_done(&js, &cid).await?;
                        completed_captures.insert(cid.clone());
                        tracing::info!(capture_id = %cid, stats = ?p.stats, "capture mapping complete");
                        pipelines.remove(&cid);
                        if cli.stop_after_capture {
                            break;
                        }
                    }
                }
            }
        }
    }

    if let Some(out) = &cli.trajectory_out {
        if let Some((cid, samples)) = trajectories.into_iter().next() {
            write_trajectory(out, &cid, &samples, t_start.elapsed().as_secs_f64())?;
        }
    }
    Ok(())
}

#[tokio::main]
async fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new("info")))
        .init();

    let cli = Cli::parse();
    if let Some(dir) = &cli.publish_v1_raw {
        run_publish_v1_raw(&cli, dir).await
    } else if let Some(path) = &cli.replay_pbseq {
        run_replay_pbseq(&cli, path).await
    } else {
        run_nats_mapper(&cli).await
    }
}
