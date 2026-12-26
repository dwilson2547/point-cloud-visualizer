use std::collections::{BTreeSet, HashMap};
use std::fs::{self, File, OpenOptions};
use std::io::{BufReader, BufWriter, Seek, SeekFrom};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use async_nats::jetstream::{self, consumer::PullConsumer, stream};
use chrono::Utc;
use clap::Parser;
use futures_util::StreamExt;
use pcv_proto::v2::{
    archive_record, capture_meta, ArchiveRecord, CamFrame, CamStreamFinal, CaptureMeta, RawBatch,
    SensorSource,
};
use pcv_proto::{read_raw_frame, write_length_delimited};
use prost::Message;
use serde::Serialize;
use tokio::sync::Mutex;
use tracing_subscriber::EnvFilter;

mod cam;
use cam::CamWriter;

#[derive(Debug, Parser)]
#[command(name = "pcv-archiver", about = "V2 JetStream to rig.pbseq durable archiver")]
struct Cli {
    #[arg(long, env = "PCV_NATS_URL", default_value = "nats://127.0.0.1:4222")]
    nats_url: String,

    #[arg(long, env = "PCV_RECORDINGS_DIR", default_value = "/home/daniel/pcv-recordings-v2")]
    recordings_dir: PathBuf,

    /// Fsync interval in milliseconds for open rig.pbseq files
    #[arg(long, env = "PCV_ARCHIVER_FSYNC_MS", default_value_t = 500)]
    fsync_ms: u64,
}

#[derive(Debug, Serialize)]
struct CompleteMarker {
    capture_id: String,
    completed_utc: String,
    total_batches: u64,
    final_seq: u64,
    verified_contiguous: bool,
    lidar_a_frames: u64,
    lidar_b_frames: u64,
    imu_frames: u64,
    udp_drops_a: u64,
    udp_drops_b: u64,
    channel_drops: u64,
    pbseq_bytes: u64,
}

struct CaptureWriter {
    capture_id: String,
    dir: PathBuf,
    writer: BufWriter<File>,
    last_fsync: Instant,
    seen_seqs: BTreeSet<u64>,
    duplicate_records: u64,
    seen_start: bool,
    seen_stop: bool,
    expected_total_batches: Option<u64>,
    final_seq: Option<u64>,
    complete_written: bool,
    lidar_a_frames: u64,
    lidar_b_frames: u64,
    imu_frames: u64,
    udp_drops_a: u64,
    udp_drops_b: u64,
    channel_drops: u64,
    /// `CaptureStop.cam_streams`, kept so a camera writer opened later can be told what to expect.
    cam_streams: Option<Vec<CamStreamFinal>>,
    pending_acks: Vec<jetstream::Message>,
}

impl CaptureWriter {
    fn open(recordings_dir: &Path, capture_id: &str) -> Result<Self> {
        let dir = recordings_dir.join(capture_id);
        fs::create_dir_all(&dir)
            .with_context(|| format!("creating capture dir {}", dir.display()))?;
        let pbseq_path = dir.join("rig.pbseq");
        let mut file = OpenOptions::new()
            .create(true)
            .read(true)
            .write(true)
            .open(&pbseq_path)
            .with_context(|| format!("opening {}", pbseq_path.display()))?;

        // Scan existing rig.pbseq to rebuild seen_seqs/counters and truncate any torn tail.
        let mut seen_seqs = BTreeSet::new();
        let mut duplicate_records = 0u64;
        let mut seen_start = false;
        let mut seen_stop = false;
        let mut expected_total_batches = None;
        let mut final_seq = None;
        let mut lidar_a_frames = 0u64;
        let mut lidar_b_frames = 0u64;
        let mut imu_frames = 0u64;
        let mut udp_drops_a = 0u64;
        let mut udp_drops_b = 0u64;
        let mut channel_drops = 0u64;
        let mut cam_streams = None;

        let file_len = file.metadata()?.len();
        let mut valid_end = 0u64;
        if file_len > 0 {
            let mut reader = BufReader::with_capacity(256 * 1024, &file);
            loop {
                match read_raw_frame(&mut reader) {
                    Ok(None) => break,
                    Ok(Some(bytes)) => match ArchiveRecord::decode(bytes.as_slice()) {
                        Ok(rec) => {
                            valid_end += 4 + bytes.len() as u64;
                            match rec.record {
                                Some(archive_record::Record::Batch(b)) => {
                                    if seen_seqs.insert(b.batch_seq) {
                                        for f in &b.frames {
                                            match SensorSource::try_from(f.source) {
                                                Ok(SensorSource::LidarA) => lidar_a_frames += 1,
                                                Ok(SensorSource::LidarB) => lidar_b_frames += 1,
                                                Ok(SensorSource::Imu) => imu_frames += 1,
                                                _ => {}
                                            }
                                        }
                                    } else {
                                        duplicate_records += 1;
                                    }
                                }
                                Some(archive_record::Record::Meta(m)) => match m.event {
                                    Some(capture_meta::Event::Start(_)) => seen_start = true,
                                    Some(capture_meta::Event::Stop(s)) => {
                                        seen_stop = true;
                                        expected_total_batches = Some(s.final_seq + 1);
                                        final_seq = Some(s.final_seq);
                                        udp_drops_a = s.udp_drops_a;
                                        udp_drops_b = s.udp_drops_b;
                                        channel_drops = s.channel_drops;
                                        cam_streams = Some(s.cam_streams);
                                    }
                                    None => {}
                                },
                                None => {}
                            }
                        }
                        Err(e) => {
                            tracing::warn!(
                                capture_id = %capture_id,
                                valid_end,
                                file_len,
                                "truncating corrupt protobuf tail in rig.pbseq: {e}"
                            );
                            break;
                        }
                    },
                    Err(e) => {
                        tracing::warn!(
                            capture_id = %capture_id,
                            valid_end,
                            file_len,
                            "truncating torn tail in rig.pbseq: {e}"
                        );
                        break;
                    }
                }
            }
            if valid_end < file_len {
                file.set_len(valid_end)?;
                file.sync_data()?;
            }
            file.seek(SeekFrom::Start(valid_end))?;
            tracing::info!(
                capture_id = %capture_id,
                recovered_batches = seen_seqs.len(),
                valid_end,
                "recovered existing rig.pbseq state on open"
            );
        }

        let complete_written = dir.join("COMPLETE.json").exists();

        Ok(Self {
            capture_id: capture_id.to_string(),
            dir,
            writer: BufWriter::with_capacity(256 * 1024, file),
            last_fsync: Instant::now(),
            seen_seqs,
            duplicate_records,
            seen_start,
            seen_stop,
            expected_total_batches,
            final_seq,
            complete_written,
            lidar_a_frames,
            lidar_b_frames,
            imu_frames,
            udp_drops_a,
            udp_drops_b,
            channel_drops,
            cam_streams,
            pending_acks: Vec::new(),
        })
    }

    fn append_record(
        &mut self,
        rec: &ArchiveRecord,
        fsync_interval: Duration,
        msg: Option<jetstream::Message>,
    ) -> Result<Vec<jetstream::Message>> {
        let pre_len = self.writer.get_ref().metadata().map(|m| m.len()).ok();
        if let Err(e) = write_length_delimited(&mut self.writer, rec) {
            if let Some(len) = pre_len {
                let _ = self.writer.get_ref().set_len(len);
            }
            return Err(e.into());
        }
        if let Some(m) = msg {
            self.pending_acks.push(m);
        }
        if self.last_fsync.elapsed() >= fsync_interval {
            return self.flush_and_sync();
        }
        Ok(Vec::new())
    }

    fn flush_and_sync(&mut self) -> Result<Vec<jetstream::Message>> {
        use std::io::Write;
        self.writer.flush()?;
        self.writer.get_ref().sync_data()?;
        self.last_fsync = Instant::now();
        Ok(std::mem::take(&mut self.pending_acks))
    }

    fn maybe_finalize(&mut self) -> Result<Vec<jetstream::Message>> {
        if self.complete_written {
            return Ok(Vec::new());
        }
        let Some(expected) = self.expected_total_batches else {
            return Ok(Vec::new());
        };
        let contiguous = if expected == 0 {
            true
        } else {
            self.seen_seqs.len() as u64 == expected
                && self.seen_seqs.first().copied() == Some(0)
                && self.seen_seqs.last().copied() == Some(expected - 1)
        };
        if !contiguous {
            return Ok(Vec::new());
        }
        if self.duplicate_records > 0 {
            tracing::error!(
                capture_id = %self.capture_id,
                duplicate_records = self.duplicate_records,
                "refusing to certify COMPLETE.json: rig.pbseq contains duplicate batch records"
            );
            return Ok(Vec::new());
        }

        let acks = self.flush_and_sync()?;
        let pbseq_bytes = fs::metadata(self.dir.join("rig.pbseq"))
            .map(|m| m.len())
            .unwrap_or(0);

        let marker = CompleteMarker {
            capture_id: self.capture_id.clone(),
            completed_utc: Utc::now().to_rfc3339(),
            total_batches: expected,
            final_seq: self.final_seq.unwrap_or(0),
            verified_contiguous: true,
            lidar_a_frames: self.lidar_a_frames,
            lidar_b_frames: self.lidar_b_frames,
            imu_frames: self.imu_frames,
            udp_drops_a: self.udp_drops_a,
            udp_drops_b: self.udp_drops_b,
            channel_drops: self.channel_drops,
            pbseq_bytes,
        };
        let marker_path = self.dir.join("COMPLETE.json");
        let tmp_path = self.dir.join(".COMPLETE.json.tmp");
        fs::write(&tmp_path, serde_json::to_vec_pretty(&marker)?)?;
        fs::rename(&tmp_path, &marker_path)?;
        self.complete_written = true;
        tracing::info!(
            capture_id = %self.capture_id,
            total_batches = expected,
            lidar_a = self.lidar_a_frames,
            lidar_b = self.lidar_b_frames,
            imu = self.imu_frames,
            channel_drops = self.channel_drops,
            pbseq_bytes,
            "capture verified contiguous and COMPLETE.json written"
        );
        Ok(acks)
    }
}

struct ArchiverState {
    recordings_dir: PathBuf,
    fsync_interval: Duration,
    captures: HashMap<String, CaptureWriter>,
    cams: HashMap<String, CamWriter<jetstream::Message>>,
}

impl ArchiverState {
    /// Open the capture's camera writer if needed, telling it what `CaptureStop` declared when
    /// the stop is already known (it may have been archived before a restart).
    fn get_or_open_cam(&mut self, capture_id: &str) -> Result<(&mut CamWriter<jetstream::Message>, Vec<jetstream::Message>)> {
        let mut acks = Vec::new();
        if !self.cams.contains_key(capture_id) {
            let mut w = CamWriter::open(&self.recordings_dir, capture_id)?;
            let declared = self.get_or_open(capture_id)?.cam_streams.clone();
            if let Some(expected) = declared.filter(|e| !e.is_empty()) {
                acks = w.set_expected(expected)?;
            }
            self.cams.insert(capture_id.to_string(), w);
        }
        Ok((self.cams.get_mut(capture_id).unwrap(), acks))
    }

    fn handle_cam(
        &mut self,
        frame: CamFrame,
        msg: Option<jetstream::Message>,
    ) -> Result<Vec<jetstream::Message>> {
        let fsync_interval = self.fsync_interval;
        let capture_id = frame.capture_id.clone();
        let (w, mut acks) = self.get_or_open_cam(&capture_id)?;
        match w.append(&frame, fsync_interval, msg) {
            Ok(more) => {
                acks.extend(more);
                Ok(acks)
            }
            Err(e) => {
                if let Some(w) = self.cams.remove(&capture_id) {
                    w.abandon();
                }
                Err(e)
            }
        }
    }

    fn get_or_open(&mut self, capture_id: &str) -> Result<&mut CaptureWriter> {
        if !self.captures.contains_key(capture_id) {
            let w = CaptureWriter::open(&self.recordings_dir, capture_id)?;
            self.captures.insert(capture_id.to_string(), w);
        }
        Ok(self.captures.get_mut(capture_id).unwrap())
    }

    fn handle_meta(
        &mut self,
        meta: CaptureMeta,
        msg: Option<jetstream::Message>,
    ) -> Result<Vec<jetstream::Message>> {
        let capture_id = meta.capture_id.clone();
        let fsync_interval = self.fsync_interval;
        let w = self.get_or_open(&capture_id)?;

        // Deduplicate Start/Stop metadata across archiver restarts.
        match &meta.event {
            Some(capture_meta::Event::Start(_)) => {
                if w.seen_start {
                    tracing::debug!(capture_id = %capture_id, "skipping duplicate CaptureStart");
                    return Ok(msg.into_iter().collect());
                }
                w.seen_start = true;
            }
            Some(capture_meta::Event::Stop(_)) => {
                if w.seen_stop {
                    tracing::debug!(capture_id = %capture_id, "skipping duplicate CaptureStop");
                    let mut acks = w.maybe_finalize()?;
                    if let Some(m) = msg {
                        acks.push(m);
                    }
                    return Ok(acks);
                }
                w.seen_stop = true;
            }
            None => {}
        }

        let rec = ArchiveRecord {
            record: Some(archive_record::Record::Meta(meta.clone())),
        };
        let mut acks = w.append_record(&rec, fsync_interval, msg)?;
        if let Some(capture_meta::Event::Stop(stop)) = meta.event {
            w.expected_total_batches = Some(stop.final_seq + 1);
            w.final_seq = Some(stop.final_seq);
            w.udp_drops_a = stop.udp_drops_a;
            w.udp_drops_b = stop.udp_drops_b;
            w.channel_drops = stop.channel_drops;
            w.cam_streams = Some(stop.cam_streams.clone());
            acks.extend(w.flush_and_sync()?);
            acks.extend(w.maybe_finalize()?);
            if !stop.cam_streams.is_empty() {
                let (cw, more) = self.get_or_open_cam(&capture_id)?;
                acks.extend(more);
                acks.extend(cw.set_expected(stop.cam_streams)?);
            }
        }
        Ok(acks)
    }

    fn handle_batch(
        &mut self,
        batch: RawBatch,
        msg: Option<jetstream::Message>,
    ) -> Result<Vec<jetstream::Message>> {
        let capture_id = batch.capture_id.clone();
        let seq = batch.batch_seq;
        let fsync_interval = self.fsync_interval;
        let w = self.get_or_open(&capture_id)?;
        if w.seen_seqs.contains(&seq) {
            tracing::debug!(capture_id = %capture_id, seq, "skipping duplicate batch seq");
            let mut acks = w.maybe_finalize()?;
            if let Some(m) = msg {
                acks.push(m);
            }
            return Ok(acks);
        }

        let mut a_frames = 0u64;
        let mut b_frames = 0u64;
        let mut imu_frames = 0u64;
        for f in &batch.frames {
            match SensorSource::try_from(f.source) {
                Ok(SensorSource::LidarA) => a_frames += 1,
                Ok(SensorSource::LidarB) => b_frames += 1,
                Ok(SensorSource::Imu) => imu_frames += 1,
                _ => {}
            }
        }

        let rec = ArchiveRecord {
            record: Some(archive_record::Record::Batch(batch)),
        };
        let mut acks = w.append_record(&rec, fsync_interval, msg)?;
        w.seen_seqs.insert(seq);
        w.lidar_a_frames += a_frames;
        w.lidar_b_frames += b_frames;
        w.imu_frames += imu_frames;
        acks.extend(w.maybe_finalize()?);
        Ok(acks)
    }

    fn flush_due(&mut self) -> Result<Vec<jetstream::Message>> {
        let mut acks = Vec::new();
        for w in self.captures.values_mut() {
            if !w.pending_acks.is_empty() && w.last_fsync.elapsed() >= self.fsync_interval {
                acks.extend(w.flush_and_sync()?);
            }
        }
        let due: Vec<String> = self
            .cams
            .iter()
            .filter(|(_, w)| w.has_pending_acks() && w.fsync_due(self.fsync_interval))
            .map(|(k, _)| k.clone())
            .collect();
        for capture_id in due {
            match self.cams.get_mut(&capture_id).unwrap().flush_and_sync() {
                Ok(a) => acks.extend(a),
                Err(e) => {
                    tracing::error!(capture_id = %capture_id, "cam.pbseq fsync failed, reopening on next frame: {e}");
                    if let Some(w) = self.cams.remove(&capture_id) {
                        w.abandon();
                    }
                }
            }
        }
        Ok(acks)
    }
}

async fn ensure_streams(js: &jetstream::Context) -> Result<(PullConsumer, PullConsumer, PullConsumer)> {
    let meta_stream = js
        .get_or_create_stream(stream::Config {
            name: "RIG_META".into(),
            subjects: vec!["rig.*.meta".into()],
            storage: stream::StorageType::File,
            max_bytes: 512 * 1024 * 1024, // 512 MiB
            duplicate_window: Duration::from_secs(600),
            ..Default::default()
        })
        .await?;

    let raw_stream = js
        .get_or_create_stream(stream::Config {
            name: "RIG_RAW".into(),
            subjects: vec!["rig.*.batch".into()],
            storage: stream::StorageType::File,
            max_bytes: 32 * 1024 * 1024 * 1024, // 32 GiB
            duplicate_window: Duration::from_secs(600),
            ..Default::default()
        })
        .await?;

    let meta_consumer = meta_stream
        .get_or_create_consumer(
            "archiver-meta",
            jetstream::consumer::pull::Config {
                durable_name: Some("archiver-meta".into()),
                ack_policy: jetstream::consumer::AckPolicy::Explicit,
                ack_wait: Duration::from_secs(30),
                ..Default::default()
            },
        )
        .await?;

    let raw_consumer = raw_stream
        .get_or_create_consumer(
            "archiver-raw",
            jetstream::consumer::pull::Config {
                durable_name: Some("archiver-raw".into()),
                ack_policy: jetstream::consumer::AckPolicy::Explicit,
                ack_wait: Duration::from_secs(30),
                ..Default::default()
            },
        )
        .await?;

    // Camera frames: their own stream, so their size never counts against RIG_RAW.
    // 12 GiB keeps META + RAW + PLACED + CAM under nats-server.conf's 64 GB max_file_store.
    let cam_stream = js
        .get_or_create_stream(stream::Config {
            name: pcv_proto::NATS_STREAM_CAM.into(),
            subjects: vec![pcv_proto::CAM_SUBJECT_WILDCARD.into()],
            storage: stream::StorageType::File,
            max_bytes: 12 * 1024 * 1024 * 1024,
            duplicate_window: Duration::from_secs(600),
            ..Default::default()
        })
        .await?;
    let cam_consumer = cam_stream
        .get_or_create_consumer(
            "archiver-cam",
            jetstream::consumer::pull::Config {
                durable_name: Some("archiver-cam".into()),
                ack_policy: jetstream::consumer::AckPolicy::Explicit,
                ack_wait: Duration::from_secs(30),
                ..Default::default()
            },
        )
        .await?;

    Ok((meta_consumer, raw_consumer, cam_consumer))
}

#[tokio::main]
async fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new("info")))
        .init();

    let cli = Cli::parse();
    fs::create_dir_all(&cli.recordings_dir)?;
    tracing::info!(
        nats_url = %cli.nats_url,
        recordings_dir = %cli.recordings_dir.display(),
        "starting pcv-archiver"
    );

    let client = async_nats::connect(&cli.nats_url).await?;
    let js = jetstream::new(client);
    let (meta_consumer, raw_consumer, cam_consumer) = ensure_streams(&js).await?;
    tracing::info!("JetStream streams RIG_META, RIG_RAW and RIG_CAM ready");

    let state = Arc::new(Mutex::new(ArchiverState {
        recordings_dir: cli.recordings_dir.clone(),
        fsync_interval: Duration::from_millis(cli.fsync_ms),
        captures: HashMap::new(),
        cams: HashMap::new(),
    }));

    let state_meta = state.clone();
    let mut meta_task: tokio::task::JoinHandle<Result<()>> = tokio::spawn(async move {
        let mut messages = meta_consumer.messages().await?;
        while let Some(item) = messages.next().await {
            let msg = item.map_err(|e| anyhow::anyhow!("RIG_META consumer stream error: {e}"))?;
            match CaptureMeta::decode(msg.payload.as_ref()) {
                Ok(meta) => {
                    let res = {
                        let mut st = state_meta.lock().await;
                        st.handle_meta(meta, Some(msg))
                    };
                    match res {
                        Ok(acks) => {
                            for m in acks {
                                let _ = m.ack().await;
                            }
                        }
                        Err(e) => tracing::error!("failed archiving meta: {e}"),
                    }
                }
                Err(e) => {
                    tracing::error!("invalid CaptureMeta protobuf: {e}");
                    let _ = msg.ack().await;
                }
            }
        }
        anyhow::bail!("RIG_META consumer stream ended unexpectedly")
    });

    let state_raw = state.clone();
    let mut raw_task: tokio::task::JoinHandle<Result<()>> = tokio::spawn(async move {
        let mut messages = raw_consumer.messages().await?;
        while let Some(item) = messages.next().await {
            let msg = item.map_err(|e| anyhow::anyhow!("RIG_RAW consumer stream error: {e}"))?;
            match RawBatch::decode(msg.payload.as_ref()) {
                Ok(batch) => {
                    let res = {
                        let mut st = state_raw.lock().await;
                        st.handle_batch(batch, Some(msg))
                    };
                    match res {
                        Ok(acks) => {
                            for m in acks {
                                let _ = m.ack().await;
                            }
                        }
                        Err(e) => tracing::error!("failed archiving batch: {e}"),
                    }
                }
                Err(e) => {
                    tracing::error!("invalid RawBatch protobuf: {e}");
                    let _ = msg.ack().await;
                }
            }
        }
        anyhow::bail!("RIG_RAW consumer stream ended unexpectedly")
    });

    let state_cam = state.clone();
    let mut cam_task: tokio::task::JoinHandle<Result<()>> = tokio::spawn(async move {
        let mut messages = cam_consumer.messages().await?;
        while let Some(item) = messages.next().await {
            let msg = item.map_err(|e| anyhow::anyhow!("RIG_CAM consumer stream error: {e}"))?;
            match CamFrame::decode(msg.payload.as_ref()) {
                Ok(frame) => {
                    let res = {
                        let mut st = state_cam.lock().await;
                        st.handle_cam(frame, Some(msg))
                    };
                    match res {
                        Ok(acks) => {
                            for m in acks {
                                let _ = m.ack().await;
                            }
                        }
                        Err(e) => tracing::error!("failed archiving camera frame: {e}"),
                    }
                }
                Err(e) => {
                    tracing::error!("invalid CamFrame protobuf: {e}");
                    let _ = msg.ack().await;
                }
            }
        }
        anyhow::bail!("RIG_CAM consumer stream ended unexpectedly")
    });

    // Periodic fsync + ack task so buffered batches are durably flushed and acked
    // even if incoming traffic pauses.
    let state_flush = state.clone();
    let flush_period = Duration::from_millis((cli.fsync_ms / 2).max(50));
    let flush_task = tokio::spawn(async move {
        let mut ticker = tokio::time::interval(flush_period);
        loop {
            ticker.tick().await;
            let res = {
                let mut st = state_flush.lock().await;
                st.flush_due()
            };
            match res {
                Ok(acks) => {
                    for m in acks {
                        let _ = m.ack().await;
                    }
                }
                Err(e) => tracing::error!("periodic archiver fsync failed: {e}"),
            }
        }
    });

    let mut sigterm = tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())?;
    let exit_err: Option<anyhow::Error> = tokio::select! {
        _ = tokio::signal::ctrl_c() => { tracing::info!("SIGINT received; shutting down"); None }
        _ = sigterm.recv() => { tracing::info!("SIGTERM received; shutting down"); None }
        res = &mut meta_task => {
            let err = match res {
                Ok(Err(e)) => e,
                Ok(Ok(())) => anyhow::anyhow!("meta consumer task exited unexpectedly"),
                Err(e) => anyhow::anyhow!("meta consumer task panicked: {e}"),
            };
            tracing::error!("RIG_META consumer task failed: {err}");
            Some(err)
        }
        res = &mut raw_task => {
            let err = match res {
                Ok(Err(e)) => e,
                Ok(Ok(())) => anyhow::anyhow!("raw consumer task exited unexpectedly"),
                Err(e) => anyhow::anyhow!("raw consumer task panicked: {e}"),
            };
            tracing::error!("RIG_RAW consumer task failed: {err}");
            Some(err)
        }
        res = &mut cam_task => {
            let err = match res {
                Ok(Err(e)) => e,
                Ok(Ok(())) => anyhow::anyhow!("cam consumer task exited unexpectedly"),
                Err(e) => anyhow::anyhow!("cam consumer task panicked: {e}"),
            };
            tracing::error!("RIG_CAM consumer task failed: {err}");
            Some(err)
        }
    };

    meta_task.abort();
    raw_task.abort();
    cam_task.abort();
    flush_task.abort();

    let mut final_acks = Vec::new();
    {
        let mut st = state.lock().await;
        for w in st.captures.values_mut() {
            if let Ok(acks) = w.flush_and_sync() {
                final_acks.extend(acks);
            }
        }
        for w in st.cams.values_mut() {
            if let Ok(acks) = w.flush_and_sync() {
                final_acks.extend(acks);
            }
        }
    }
    for m in final_acks {
        let _ = m.ack().await;
    }
    if let Some(err) = exit_err {
        return Err(err);
    }
    tracing::info!("pcv-archiver exited cleanly");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use bytes::Bytes;
    use pcv_proto::v2::{CaptureStart, CaptureStop, RawFrame};

    fn make_batch(capture_id: &str, seq: u64) -> RawBatch {
        RawBatch {
            capture_id: capture_id.into(),
            batch_seq: seq,
            wall_start_us: 1000 * seq,
            frames: vec![RawFrame {
                source: SensorSource::LidarA as i32,
                rx_offset_us: 0,
                payload: Bytes::from(vec![0xAB; 1206]),
            }],
        }
    }

    #[test]
    fn restart_rebuilds_seen_seqs_truncates_torn_tail_and_rejects_duplicates() {
        let tmp = tempfile::tempdir().unwrap();
        let cid = "walk-restart-test";

        // First run: archive Start + batches 0, 1, 2 and flush.
        {
            let mut st = ArchiverState {
                recordings_dir: tmp.path().to_path_buf(),
                fsync_interval: Duration::from_secs(60),
                captures: HashMap::new(),
                cams: HashMap::new(),
            };
            st.handle_meta(
                CaptureMeta {
                    capture_id: cid.into(),
                    event: Some(capture_meta::Event::Start(CaptureStart {
                        wall_start_us: 100,
                        rig_id: "rig01".into(),
                        calibration_profile: "plain".into(),
                        extrinsics_json: Bytes::from_static(b"{}"),
                    })),
                },
                None,
            )
            .unwrap();
            for seq in 0..3 {
                st.handle_batch(make_batch(cid, seq), None).unwrap();
            }
            st.captures.get_mut(cid).unwrap().flush_and_sync().unwrap();
        }

        // Append 17 garbage bytes to simulate a torn write on crash.
        let pbseq = tmp.path().join(cid).join("rig.pbseq");
        {
            use std::io::Write;
            let mut f = OpenOptions::new().append(true).open(&pbseq).unwrap();
            f.write_all(&[0xFF; 17]).unwrap();
        }

        // Second run (after restart): replay batches 0..3 (duplicates!) + new batch 3 + Stop.
        {
            let mut st = ArchiverState {
                recordings_dir: tmp.path().to_path_buf(),
                fsync_interval: Duration::from_secs(60),
                captures: HashMap::new(),
                cams: HashMap::new(),
            };
            for seq in 0..4 {
                st.handle_batch(make_batch(cid, seq), None).unwrap();
            }
            st.handle_meta(
                CaptureMeta {
                    capture_id: cid.into(),
                    event: Some(capture_meta::Event::Stop(CaptureStop {
                        wall_stop_us: 5000,
                        final_seq: 3,
                        udp_drops_a: 1,
                        udp_drops_b: 2,
                        channel_drops: 3,
                        cam_streams: Vec::new(),
                    })),
                },
                None,
            )
            .unwrap();
        }

        // Verify rig.pbseq has EXACTLY 4 unique batches (not 7!) and no torn tail.
        let f = File::open(&pbseq).unwrap();
        let mut r = BufReader::new(f);
        let mut batch_seqs = Vec::new();
        while let Some(bytes) = read_raw_frame(&mut r).unwrap() {
            let rec = ArchiveRecord::decode(bytes.as_slice()).unwrap();
            if let Some(archive_record::Record::Batch(b)) = rec.record {
                batch_seqs.push(b.batch_seq);
            }
        }
        assert_eq!(batch_seqs, vec![0, 1, 2, 3]);

        // Verify COMPLETE.json exists and reports channel_drops + accurate lidar_a_frames.
        let marker: serde_json::Value = serde_json::from_str(
            &fs::read_to_string(tmp.path().join(cid).join("COMPLETE.json")).unwrap(),
        )
        .unwrap();
        assert_eq!(marker["verified_contiguous"], true);
        assert_eq!(marker["total_batches"], 4);
        assert_eq!(marker["lidar_a_frames"], 4);
        assert_eq!(marker["channel_drops"], 3);
    }

    #[test]
    fn failed_write_must_not_be_certified() {
        let tmp = tempfile::tempdir().unwrap();
        let cid = "walk-err";
        let mut st = ArchiverState {
            recordings_dir: tmp.path().to_path_buf(),
            fsync_interval: Duration::from_millis(0),
            captures: HashMap::new(),
            cams: HashMap::new(),
        };
        let ro = tmp.path().join("ro");
        fs::write(&ro, b"").unwrap();
        for seq in 0..5u64 {
            if seq == 2 {
                let w = st.captures.get_mut(cid).unwrap();
                let bad = BufWriter::with_capacity(0, File::open(&ro).unwrap());
                let good = std::mem::replace(&mut w.writer, bad);
                assert!(st.handle_batch(make_batch(cid, 2), None).is_err());
                st.captures.get_mut(cid).unwrap().writer = good;
            }
            // For batch 2 this is the redelivery after the failed write.
            st.handle_batch(make_batch(cid, seq), None).unwrap();
        }
        let stop = CaptureStop {
            wall_stop_us: 1,
            final_seq: 4,
            udp_drops_a: 0,
            udp_drops_b: 0,
            channel_drops: 0,
            cam_streams: Vec::new(),
        };
        st.handle_meta(
            CaptureMeta {
                capture_id: cid.into(),
                event: Some(capture_meta::Event::Stop(stop)),
            },
            None,
        )
        .unwrap();
        drop(st);
        let w = CaptureWriter::open(tmp.path(), cid).unwrap();
        assert_eq!(w.seen_seqs.len(), 5);
    }

    #[test]
    fn doubled_pbseq_is_not_certified_complete() {
        let tmp = tempfile::tempdir().unwrap();
        let cid = "walk-doubled";
        let dir = tmp.path().join(cid);
        fs::create_dir_all(&dir).unwrap();
        let pbseq = dir.join("rig.pbseq");
        {
            let mut f = File::create(&pbseq).unwrap();
            for _ in 0..2 {
                for seq in 0..3u64 {
                    let rec = ArchiveRecord {
                        record: Some(archive_record::Record::Batch(make_batch(cid, seq))),
                    };
                    write_length_delimited(&mut f, &rec).unwrap();
                }
            }
        }
        let mut st = ArchiverState {
            recordings_dir: tmp.path().to_path_buf(),
            fsync_interval: Duration::from_millis(0),
            captures: HashMap::new(),
            cams: HashMap::new(),
        };
        let stop = CaptureStop {
            wall_stop_us: 1,
            final_seq: 2,
            udp_drops_a: 0,
            udp_drops_b: 0,
            channel_drops: 0,
            cam_streams: Vec::new(),
        };
        st.handle_meta(
            CaptureMeta {
                capture_id: cid.into(),
                event: Some(capture_meta::Event::Stop(stop)),
            },
            None,
        )
        .unwrap();
        assert!(!dir.join("COMPLETE.json").exists());
    }

    #[test]
    fn camera_frames_arriving_after_a_restart_are_certified_against_the_archived_stop() {
        use pcv_proto::v2::{CamEncoding, CamStream};
        let tmp = tempfile::tempdir().unwrap();
        let cid = "walk-cam-late";
        let new_state = || ArchiverState {
            recordings_dir: tmp.path().to_path_buf(),
            fsync_interval: Duration::from_secs(60),
            captures: HashMap::new(),
            cams: HashMap::new(),
        };
        let cam_frame = |seq: u64| CamFrame {
            capture_id: cid.into(),
            cam_id: "d435i".into(),
            stream: CamStream::Color as i32,
            frame_seq: seq,
            mono_us: 5_000 + seq,
            exposure_us: 0,
            width: 4,
            height: 2,
            encoding: CamEncoding::Jpeg as i32,
            payload: Bytes::from(vec![7u8; 64]),
        };
        let marker = tmp.path().join(cid).join(cam::CAM_COMPLETE);

        // Lidar lane finishes first: one batch, then Stop declaring two colour frames. Only
        // the first camera frame has arrived; the second is still in the forwarder's spool.
        {
            let mut st = new_state();
            st.handle_batch(make_batch(cid, 0), None).unwrap();
            st.handle_cam(cam_frame(0), None).unwrap();
            let stop = CaptureStop {
                wall_stop_us: 1,
                final_seq: 0,
                udp_drops_a: 0,
                udp_drops_b: 0,
                channel_drops: 0,
                cam_streams: vec![CamStreamFinal {
                    cam_id: "d435i".into(),
                    stream: CamStream::Color as i32,
                    frame_count: 2,
                    capture_drops: 0,
                }],
            };
            st.handle_meta(
                CaptureMeta { capture_id: cid.into(), event: Some(capture_meta::Event::Stop(stop)) },
                None,
            )
            .unwrap();
            for w in st.cams.values_mut() {
                w.flush_and_sync().unwrap();
            }
            assert!(tmp.path().join(cid).join("COMPLETE.json").exists(), "lidar lane certifies on its own");
            assert!(!marker.exists(), "camera lane must wait for its last frame");
        }

        // Archiver restarts; the late frame arrives with no new Stop.
        let mut st = new_state();
        st.handle_cam(cam_frame(1), None).unwrap();
        assert!(marker.exists(), "expected counts must be recovered from rig.pbseq");
    }
}
