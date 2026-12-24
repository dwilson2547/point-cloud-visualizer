use std::collections::{BTreeSet, HashMap};
use std::fs::{self, File, OpenOptions};
use std::io::BufWriter;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use async_nats::jetstream::{self, consumer::PullConsumer, stream};
use chrono::Utc;
use clap::Parser;
use futures_util::StreamExt;
use pcv_proto::v2::{
    archive_record, capture_meta, ArchiveRecord, CaptureMeta, RawBatch, SensorSource,
};
use pcv_proto::write_length_delimited;
use prost::Message;
use serde::Serialize;
use tokio::sync::Mutex;
use tracing_subscriber::EnvFilter;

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
    pbseq_bytes: u64,
}

struct CaptureWriter {
    capture_id: String,
    dir: PathBuf,
    writer: BufWriter<File>,
    last_fsync: Instant,
    seen_seqs: BTreeSet<u64>,
    expected_total_batches: Option<u64>,
    final_seq: Option<u64>,
    complete_written: bool,
    lidar_a_frames: u64,
    lidar_b_frames: u64,
    imu_frames: u64,
    udp_drops_a: u64,
    udp_drops_b: u64,
}

impl CaptureWriter {
    fn open(recordings_dir: &Path, capture_id: &str) -> Result<Self> {
        let dir = recordings_dir.join(capture_id);
        fs::create_dir_all(&dir)
            .with_context(|| format!("creating capture dir {}", dir.display()))?;
        let pbseq_path = dir.join("rig.pbseq");
        let file = OpenOptions::new()
            .create(true)
            .append(true)
            .open(&pbseq_path)
            .with_context(|| format!("opening {}", pbseq_path.display()))?;
        Ok(Self {
            capture_id: capture_id.to_string(),
            dir,
            writer: BufWriter::with_capacity(256 * 1024, file),
            last_fsync: Instant::now(),
            seen_seqs: BTreeSet::new(),
            expected_total_batches: None,
            final_seq: None,
            complete_written: false,
            lidar_a_frames: 0,
            lidar_b_frames: 0,
            imu_frames: 0,
            udp_drops_a: 0,
            udp_drops_b: 0,
        })
    }

    fn append_record(&mut self, rec: &ArchiveRecord, fsync_interval: Duration) -> Result<()> {
        write_length_delimited(&mut self.writer, rec)?;
        if self.last_fsync.elapsed() >= fsync_interval {
            self.flush_and_sync()?;
        }
        Ok(())
    }

    fn flush_and_sync(&mut self) -> Result<()> {
        use std::io::Write;
        self.writer.flush()?;
        self.writer.get_ref().sync_data()?;
        self.last_fsync = Instant::now();
        Ok(())
    }

    fn maybe_finalize(&mut self) -> Result<()> {
        if self.complete_written {
            return Ok(());
        }
        let Some(expected) = self.expected_total_batches else {
            return Ok(());
        };
        let contiguous = if expected == 0 {
            true
        } else {
            self.seen_seqs.len() as u64 == expected
                && self.seen_seqs.first().copied() == Some(0)
                && self.seen_seqs.last().copied() == Some(expected - 1)
        };
        if !contiguous {
            return Ok(());
        }

        self.flush_and_sync()?;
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
            pbseq_bytes,
            "capture verified contiguous and COMPLETE.json written"
        );
        Ok(())
    }
}

struct ArchiverState {
    recordings_dir: PathBuf,
    fsync_interval: Duration,
    captures: HashMap<String, CaptureWriter>,
}

impl ArchiverState {
    fn get_or_open(&mut self, capture_id: &str) -> Result<&mut CaptureWriter> {
        if !self.captures.contains_key(capture_id) {
            let w = CaptureWriter::open(&self.recordings_dir, capture_id)?;
            self.captures.insert(capture_id.to_string(), w);
        }
        Ok(self.captures.get_mut(capture_id).unwrap())
    }

    fn handle_meta(&mut self, meta: CaptureMeta) -> Result<()> {
        let capture_id = meta.capture_id.clone();
        let fsync_interval = self.fsync_interval;
        let w = self.get_or_open(&capture_id)?;
        let rec = ArchiveRecord {
            record: Some(archive_record::Record::Meta(meta.clone())),
        };
        w.append_record(&rec, fsync_interval)?;
        if let Some(capture_meta::Event::Stop(stop)) = meta.event {
            w.expected_total_batches = Some(stop.final_seq + 1);
            w.final_seq = Some(stop.final_seq);
            w.udp_drops_a = stop.udp_drops_a;
            w.udp_drops_b = stop.udp_drops_b;
            w.flush_and_sync()?;
            w.maybe_finalize()?;
        }
        Ok(())
    }

    fn handle_batch(&mut self, batch: RawBatch) -> Result<()> {
        let capture_id = batch.capture_id.clone();
        let seq = batch.batch_seq;
        let fsync_interval = self.fsync_interval;
        let w = self.get_or_open(&capture_id)?;
        if !w.seen_seqs.insert(seq) {
            tracing::debug!(capture_id = %capture_id, seq, "skipping duplicate batch seq");
            return Ok(());
        }
        for f in &batch.frames {
            match SensorSource::try_from(f.source) {
                Ok(SensorSource::LidarA) => w.lidar_a_frames += 1,
                Ok(SensorSource::LidarB) => w.lidar_b_frames += 1,
                Ok(SensorSource::Imu) => w.imu_frames += 1,
                _ => {}
            }
        }

        let rec = ArchiveRecord {
            record: Some(archive_record::Record::Batch(batch)),
        };
        w.append_record(&rec, fsync_interval)?;
        w.maybe_finalize()?;
        Ok(())
    }
}

async fn ensure_streams(js: &jetstream::Context) -> Result<(PullConsumer, PullConsumer)> {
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

    Ok((meta_consumer, raw_consumer))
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
    let (meta_consumer, raw_consumer) = ensure_streams(&js).await?;
    tracing::info!("JetStream streams RIG_META and RIG_RAW ready");

    let state = Arc::new(Mutex::new(ArchiverState {
        recordings_dir: cli.recordings_dir.clone(),
        fsync_interval: Duration::from_millis(cli.fsync_ms),
        captures: HashMap::new(),
    }));

    let state_meta = state.clone();
    let meta_task = tokio::spawn(async move {
        let mut messages = meta_consumer.messages().await.expect("meta stream");
        while let Some(Ok(msg)) = messages.next().await {
            match CaptureMeta::decode(msg.payload.as_ref()) {
                Ok(meta) => {
                    let res = {
                        let mut st = state_meta.lock().await;
                        st.handle_meta(meta)
                    };
                    match res {
                        Ok(()) => {
                            let _ = msg.ack().await;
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
    });

    let state_raw = state.clone();
    let raw_task = tokio::spawn(async move {
        let mut messages = raw_consumer.messages().await.expect("raw stream");
        while let Some(Ok(msg)) = messages.next().await {
            match RawBatch::decode(msg.payload.as_ref()) {
                Ok(batch) => {
                    let res = {
                        let mut st = state_raw.lock().await;
                        st.handle_batch(batch)
                    };
                    match res {
                        Ok(()) => {
                            let _ = msg.ack().await;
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
    });

    let mut sigterm = tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())?;
    tokio::select! {
        _ = tokio::signal::ctrl_c() => tracing::info!("SIGINT received; shutting down"),
        _ = sigterm.recv() => tracing::info!("SIGTERM received; shutting down"),
    }

    meta_task.abort();
    raw_task.abort();

    let mut st = state.lock().await;
    for w in st.captures.values_mut() {
        let _ = w.flush_and_sync();
    }
    tracing::info!("pcv-archiver exited cleanly");
    Ok(())
}
