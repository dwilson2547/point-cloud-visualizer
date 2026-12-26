mod breaker;
mod config;
mod sensors;

use std::net::SocketAddr;
use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use anyhow::Result;
use async_nats::jetstream;
use bytes::Bytes;
use chrono::Local;
use clap::Parser;
use pcv_proto::v2::{
    capture_meta, CaptureMeta, CaptureStart, CaptureStop, RawBatch, RawFrame, SensorSource,
};
use pcv_proto::{batch_msg_id, batch_subject, meta_msg_id, meta_subject};
use pcv_spool::{DiskSpool, SpoolConfig, SpoolEntry};
use prost::Message;
use tokio::sync::mpsc;
use tracing_subscriber::EnvFilter;

use crate::breaker::{AckPublisher, BreakerConfig, ReliablePublisher};
use crate::config::{Cli, ForwarderConfig};
use crate::sensors::{
    bind_udp_socket, read_proc_udp_drops, spawn_imu_listener, spawn_udp_reader, IncomingFrame,
    SensorCounters,
};

struct NatsJetStreamPublisher {
    js: jetstream::Context,
    ack_timeout: Duration,
}

impl AckPublisher for NatsJetStreamPublisher {
    async fn publish_with_ack(&self, entry: &SpoolEntry) -> Result<(), String> {
        let mut headers = async_nats::HeaderMap::new();
        headers.insert("Nats-Msg-Id", entry.msg_id.as_str());

        let fut = async {
            let ack_fut = self
                .js
                .publish_with_headers(entry.subject.clone(), headers, entry.payload.clone())
                .await
                .map_err(|e| format!("publish: {e}"))?;
            ack_fut.await.map_err(|e| format!("ack: {e}"))?;
            Ok::<(), String>(())
        };

        tokio::time::timeout(self.ack_timeout, fut)
            .await
            .map_err(|_| format!("ack timeout after {}ms", self.ack_timeout.as_millis()))?
    }
}

fn unix_us_now() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_micros() as u64
}

fn parse_port(addr: &str) -> Option<u16> {
    addr.parse::<SocketAddr>().ok().map(|a| a.port())
}

#[tokio::main]
async fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new("info")))
        .init();

    let cli = Cli::parse();
    let cfg = ForwarderConfig::load(&cli)?;
    let capture_id = cli.capture_id.clone().unwrap_or_else(|| {
        format!("walk-{}", Local::now().format("%Y-%m-%d-%H%M%S"))
    });

    tracing::info!(
        capture_id = %capture_id,
        rig_id = %cfg.rig_id,
        nats_url = %cfg.nats_url,
        batch_ms = cfg.batch_ms,
        batch_max_bytes = cfg.batch_max_bytes,
        spool_dir = %cfg.spool_dir.display(),
        "starting pcv-edge-forwarder"
    );

    // 1. Open buffered disk spool first (even if NATS is down at startup).
    // If the SSD is absent or unwritable, degrade to live-only streaming rather than aborting.
    let spool = match DiskSpool::open(SpoolConfig {
        dir: cfg.spool_dir.clone(),
        ram_buf_bytes: cfg.spool_ram_buf_mb * 1024 * 1024,
        flush_pct: cfg.spool_flush_pct,
        flush_interval: Duration::from_millis(cfg.spool_flush_ms),
        segment_max_bytes: 32 * 1024 * 1024,
    }) {
        Ok(sp) => Some(sp),
        Err(e) => {
            tracing::error!(
                spool_dir = %cfg.spool_dir.display(),
                "SSD spool unavailable — running in DEGRADED live-only mode: {e}"
            );
            None
        }
    };

    // 2. Connect to NATS (with retry-friendly options so startup doesn't die if server is down).
    let nats_opts = async_nats::ConnectOptions::new()
        .name(format!("pcv-edge-{}", cfg.rig_id))
        .retry_on_initial_connect();
    let client = async_nats::connect_with_options(&cfg.nats_url, nats_opts).await?;
    let js = jetstream::new(client);
    let publisher = NatsJetStreamPublisher {
        js,
        ack_timeout: Duration::from_millis(cfg.ack_timeout_ms),
    };

    let mut reliable = ReliablePublisher::new(
        BreakerConfig {
            max_retries: cfg.max_retries,
            fail_window: cfg.cb_fail_window,
            open_failures: cfg.cb_open_failures,
            probe_interval: Duration::from_millis(cfg.cb_probe_ms),
        },
        spool,
    );

    // Spawn a dedicated publisher/spool-drain task so slow NATS acks or SSD fsyncs
    // never stall the sensor frame_rx ingestion loop.
    let (pub_tx, mut pub_rx) = mpsc::channel::<SpoolEntry>(256);
    let pub_task = tokio::spawn(async move {
        let mut drain_tick = tokio::time::interval(Duration::from_millis(50));
        drain_tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        loop {
            tokio::select! {
                maybe_entry = pub_rx.recv() => {
                    match maybe_entry {
                        Some(entry) => reliable.submit(&publisher, entry).await,
                        None => break,
                    }
                }
                _ = drain_tick.tick() => {
                    reliable.tick_drain(&publisher, 16).await;
                }
            }
        }
        // Give up to 5 seconds to drain any remaining spooled messages before exiting.
        let drain_deadline = Instant::now() + Duration::from_secs(5);
        while !reliable.spool_is_empty() && Instant::now() < drain_deadline {
            reliable.tick_drain(&publisher, 64).await;
            if !reliable.spool_is_empty() {
                tokio::time::sleep(Duration::from_millis(50)).await;
            }
        }
        reliable.flush_spool();
        let spool_empty = reliable.spool_is_empty();
        (reliable.stats, spool_empty)
    });

    // 3. Bind sensor sockets (dual UDP + IMU TCP listener).
    let t0 = Instant::now();
    let counters = Arc::new(SensorCounters::default());
    let (frame_tx, mut frame_rx) = mpsc::channel::<IncomingFrame>(16_384);

    let sock_a = bind_udp_socket(&cfg.lidar_a_bind, cfg.udp_rcvbuf_bytes)?;
    let sock_b = bind_udp_socket(&cfg.lidar_b_bind, cfg.udp_rcvbuf_bytes)?;
    let _task_a = spawn_udp_reader(
        sock_a,
        SensorSource::LidarA,
        t0,
        frame_tx.clone(),
        counters.clone(),
    );
    let _task_b = spawn_udp_reader(
        sock_b,
        SensorSource::LidarB,
        t0,
        frame_tx.clone(),
        counters.clone(),
    );
    let _task_imu = spawn_imu_listener(
        &cfg.imu_listen,
        t0,
        frame_tx.clone(),
        counters.clone(),
    )
    .await?;

    let port_a = parse_port(&cfg.lidar_a_bind).unwrap_or(2368);
    let port_b = parse_port(&cfg.lidar_b_bind).unwrap_or(2369);
    let initial_drops_a = read_proc_udp_drops(&[port_a]);
    let initial_drops_b = read_proc_udp_drops(&[port_b]);

    // 4. Optional startup sensor readiness check.
    if !cli.skip_sensor_check && cfg.sensor_check_timeout_ms > 0 {
        let deadline = Instant::now() + Duration::from_millis(cfg.sensor_check_timeout_ms);
        while Instant::now() < deadline {
            let a = counters.lidar_a_pkts.load(Ordering::Relaxed);
            let b = counters.lidar_b_pkts.load(Ordering::Relaxed);
            let i = counters.imu_records.load(Ordering::Relaxed);
            if a > 0 && b > 0 && i > 0 {
                tracing::info!(a, b, imu = i, "all sensors active");
                break;
            }
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
        let a = counters.lidar_a_pkts.load(Ordering::Relaxed);
        let b = counters.lidar_b_pkts.load(Ordering::Relaxed);
        let i = counters.imu_records.load(Ordering::Relaxed);
        if a == 0 || b == 0 || i == 0 {
            tracing::warn!(a, b, imu = i, "sensor check timed out with missing feed(s); proceeding");
        }
    }

    // 5. Publish CaptureStart metadata.
    let meta_subj = meta_subject(&capture_id);
    let batch_subj = batch_subject(&capture_id);
    let start_meta = CaptureMeta {
        capture_id: capture_id.clone(),
        event: Some(capture_meta::Event::Start(CaptureStart {
            wall_start_us: unix_us_now(),
            rig_id: cfg.rig_id.clone(),
            calibration_profile: "plain".into(),
            extrinsics_json: Bytes::from_static(b"{}"),
        })),
    };
    let _ = pub_tx
        .send(SpoolEntry {
            subject: meta_subj.clone(),
            msg_id: meta_msg_id(&capture_id, "start"),
            payload: Bytes::from(start_meta.encode_to_vec()),
        })
        .await;

    // 6. Main batching loop (never blocks on NATS or SSD).
    let mut seq: u64 = 0;
    let mut batch_frames: Vec<RawFrame> = Vec::with_capacity(256);
    let mut batch_start_mono_us: Option<u64> = None;
    let mut batch_bytes: usize = 0;
    let mut batch_tick = tokio::time::interval(Duration::from_millis(cfg.batch_ms));
    batch_tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    let mut stats_tick = tokio::time::interval(Duration::from_secs(5));

    let stop_at = cli.duration_secs.map(|s| Instant::now() + Duration::from_secs(s));
    let mut sigterm = tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())?;

    loop {
        let should_stop = stop_at.is_some_and(|d| Instant::now() >= d);
        if should_stop {
            tracing::info!("duration_secs reached; stopping cleanly");
            break;
        }

        tokio::select! {
            _ = tokio::signal::ctrl_c() => {
                tracing::info!("SIGINT received; flushing and stopping");
                break;
            }
            _ = sigterm.recv() => {
                tracing::info!("SIGTERM received; flushing and stopping");
                break;
            }
            Some(inc) = frame_rx.recv() => {
                let b_start = *batch_start_mono_us.get_or_insert(inc.rx_mono_us);
                let rx_offset_us = inc.rx_mono_us.saturating_sub(b_start).min(u32::MAX as u64) as u32;
                batch_bytes += inc.payload.len() + 16;
                batch_frames.push(RawFrame {
                    source: inc.source as i32,
                    rx_offset_us,
                    payload: inc.payload,
                });
                if batch_bytes >= cfg.batch_max_bytes {
                    flush_batch(
                        &pub_tx,
                        &counters,
                        &capture_id,
                        &batch_subj,
                        &mut seq,
                        &mut batch_frames,
                        &mut batch_start_mono_us,
                        &mut batch_bytes,
                    );
                }
            }
            _ = batch_tick.tick() => {
                if !batch_frames.is_empty() {
                    flush_batch(
                        &pub_tx,
                        &counters,
                        &capture_id,
                        &batch_subj,
                        &mut seq,
                        &mut batch_frames,
                        &mut batch_start_mono_us,
                        &mut batch_bytes,
                    );
                }
            }
            _ = stats_tick.tick() => {
                let udp_drops_a = read_proc_udp_drops(&[port_a]).saturating_sub(initial_drops_a);
                let udp_drops_b = read_proc_udp_drops(&[port_b]).saturating_sub(initial_drops_b);
                tracing::info!(
                    seq,
                    pub_q_cap = pub_tx.capacity(),
                    a_pkts = counters.lidar_a_pkts.load(Ordering::Relaxed),
                    b_pkts = counters.lidar_b_pkts.load(Ordering::Relaxed),
                    imu = counters.imu_records.load(Ordering::Relaxed),
                    udp_drops_a,
                    udp_drops_b,
                    ch_drops = counters.channel_drops.load(Ordering::Relaxed),
                    "forwarder stats"
                );
            }
        }
    }

    // 7. Clean shutdown: drain any remaining channel frames, emit final batch + CaptureStop.
    while let Ok(inc) = frame_rx.try_recv() {
        let b_start = *batch_start_mono_us.get_or_insert(inc.rx_mono_us);
        let rx_offset_us = inc.rx_mono_us.saturating_sub(b_start).min(u32::MAX as u64) as u32;
        batch_bytes += inc.payload.len() + 16;
        batch_frames.push(RawFrame {
            source: inc.source as i32,
            rx_offset_us,
            payload: inc.payload,
        });
        if batch_bytes >= cfg.batch_max_bytes {
            flush_batch(
                &pub_tx,
                &counters,
                &capture_id,
                &batch_subj,
                &mut seq,
                &mut batch_frames,
                &mut batch_start_mono_us,
                &mut batch_bytes,
            );
        }
    }
    if !batch_frames.is_empty() {
        flush_batch(
            &pub_tx,
            &counters,
            &capture_id,
            &batch_subj,
            &mut seq,
            &mut batch_frames,
            &mut batch_start_mono_us,
            &mut batch_bytes,
        );
    }

    let final_seq = seq.saturating_sub(1);
    let udp_drops_a = read_proc_udp_drops(&[port_a]).saturating_sub(initial_drops_a);
    let udp_drops_b = read_proc_udp_drops(&[port_b]).saturating_sub(initial_drops_b);
    let channel_drops = counters.channel_drops.load(Ordering::Relaxed);
    let stop_meta = CaptureMeta {
        capture_id: capture_id.clone(),
        event: Some(capture_meta::Event::Stop(CaptureStop {
            wall_stop_us: unix_us_now(),
            final_seq,
            udp_drops_a,
            udp_drops_b,
            channel_drops,
            cam_streams: Vec::new(),
        })),
    };
    let _ = pub_tx
        .send(SpoolEntry {
            subject: meta_subj,
            msg_id: meta_msg_id(&capture_id, "stop"),
            payload: Bytes::from(stop_meta.encode_to_vec()),
        })
        .await;

    // Close publisher channel and wait for publisher task to flush/drain.
    drop(pub_tx);
    let (pub_stats, spool_empty) = pub_task.await?;

    tracing::info!(
        capture_id = %capture_id,
        total_batches = seq,
        live = pub_stats.published_live,
        from_spool = pub_stats.published_from_spool,
        spooled = pub_stats.spooled_entries,
        dropped_no_spool = pub_stats.dropped_no_spool,
        spool_empty,
        udp_drops_a,
        udp_drops_b,
        channel_drops,
        "pcv-edge-forwarder exited cleanly"
    );
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn flush_batch(
    pub_tx: &mpsc::Sender<SpoolEntry>,
    counters: &SensorCounters,
    capture_id: &str,
    batch_subj: &str,
    seq: &mut u64,
    batch_frames: &mut Vec<RawFrame>,
    batch_start_mono_us: &mut Option<u64>,
    batch_bytes: &mut usize,
) {
    let cur_seq = *seq;
    *seq += 1;
    let frames = std::mem::take(batch_frames);
    let frame_count = frames.len() as u64;
    let wall_start_us = batch_start_mono_us.take().unwrap_or(0);
    *batch_bytes = 0;

    let batch = RawBatch {
        capture_id: capture_id.to_string(),
        batch_seq: cur_seq,
        wall_start_us,
        frames,
    };

    let entry = SpoolEntry {
        subject: batch_subj.to_string(),
        msg_id: batch_msg_id(capture_id, cur_seq),
        payload: Bytes::from(batch.encode_to_vec()),
    };
    if pub_tx.try_send(entry).is_err() {
        counters
            .channel_drops
            .fetch_add(frame_count, Ordering::Relaxed);
        tracing::warn!(
            seq = cur_seq,
            frames = frame_count,
            "publisher queue full; dropped batch frames"
        );
    }
}
