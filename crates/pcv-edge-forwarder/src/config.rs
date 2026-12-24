use std::env;
use std::fs;
use std::path::PathBuf;

use anyhow::{Context, Result};
use clap::Parser;
use serde::Deserialize;

#[derive(Debug, Parser)]
#[command(name = "pcv-edge-forwarder", about = "V2 thin edge capture forwarder")]
pub struct Cli {
    /// Optional TOML config file (e.g. /etc/pcv/forwarder.toml)
    #[arg(long)]
    pub config: Option<PathBuf>,

    /// Capture ID (defaults to walk-YYYY-MM-DD-HHMMSS)
    #[arg(long)]
    pub capture_id: Option<String>,

    /// Override NATS server URL
    #[arg(long)]
    pub nats_url: Option<String>,

    /// Override spool directory
    #[arg(long)]
    pub spool_dir: Option<PathBuf>,

    /// Override Lidar A UDP bind address
    #[arg(long)]
    pub lidar_a_bind: Option<String>,

    /// Override Lidar B UDP bind address
    #[arg(long)]
    pub lidar_b_bind: Option<String>,

    /// Override IMU TCP listen address
    #[arg(long)]
    pub imu_listen: Option<String>,

    /// Optional duration in seconds after which the forwarder stops cleanly (useful for tests)
    #[arg(long)]
    pub duration_secs: Option<u64>,

    /// Skip waiting for initial packets from all sensors before starting capture
    #[arg(long)]
    pub skip_sensor_check: bool,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(default)]
pub struct ForwarderConfig {
    pub nats_url: String,
    pub rig_id: String,
    pub lidar_a_bind: String,
    pub lidar_b_bind: String,
    pub imu_listen: String,
    pub sensor_check_timeout_ms: u64,
    pub batch_ms: u64,
    pub batch_max_bytes: usize,
    pub ack_timeout_ms: u64,
    pub max_retries: u32,
    pub cb_fail_window: usize,
    pub cb_open_failures: usize,
    pub cb_probe_ms: u64,
    pub spool_dir: PathBuf,
    pub spool_ram_buf_mb: usize,
    pub spool_flush_pct: u8,
    pub spool_flush_ms: u64,
    pub udp_rcvbuf_bytes: usize,
}

impl Default for ForwarderConfig {
    fn default() -> Self {
        Self {
            nats_url: "nats://192.168.1.200:4222".into(),
            rig_id: "rig01".into(),
            lidar_a_bind: "0.0.0.0:2368".into(),
            lidar_b_bind: "0.0.0.0:2369".into(),
            imu_listen: "127.0.0.1:8765".into(),
            sensor_check_timeout_ms: 5000,
            batch_ms: 100,
            batch_max_bytes: 786_432, // 768 KB (< 1 MB NATS max_payload)
            ack_timeout_ms: 500,
            max_retries: 3,
            cb_fail_window: 10,
            cb_open_failures: 3,
            cb_probe_ms: 2000,
            spool_dir: PathBuf::from("/mnt/pcv-buffer/spool"),
            spool_ram_buf_mb: 8,
            spool_flush_pct: 50,
            spool_flush_ms: 500,
            udp_rcvbuf_bytes: 8 * 1024 * 1024,
        }
    }
}

impl ForwarderConfig {
    pub fn load(cli: &Cli) -> Result<Self> {
        let mut cfg = if let Some(path) = &cli.config {
            let text = fs::read_to_string(path)
                .with_context(|| format!("reading config file {}", path.display()))?;
            toml::from_str::<ForwarderConfig>(&text)
                .with_context(|| format!("parsing TOML {}", path.display()))?
        } else {
            Self::default()
        };

        // Environment variable overrides (PCV_*)
        if let Ok(v) = env::var("PCV_NATS_URL") { cfg.nats_url = v; }
        if let Ok(v) = env::var("PCV_RIG_ID") { cfg.rig_id = v; }
        if let Ok(v) = env::var("PCV_LIDAR_A_BIND") { cfg.lidar_a_bind = v; }
        if let Ok(v) = env::var("PCV_LIDAR_B_BIND") { cfg.lidar_b_bind = v; }
        if let Ok(v) = env::var("PCV_IMU_LISTEN") { cfg.imu_listen = v; }
        if let Ok(v) = env::var("PCV_SENSOR_CHECK_TIMEOUT_MS") { cfg.sensor_check_timeout_ms = v.parse()?; }
        if let Ok(v) = env::var("PCV_BATCH_MS") { cfg.batch_ms = v.parse()?; }
        if let Ok(v) = env::var("PCV_BATCH_MAX_BYTES") { cfg.batch_max_bytes = v.parse()?; }
        if let Ok(v) = env::var("PCV_ACK_TIMEOUT_MS") { cfg.ack_timeout_ms = v.parse()?; }
        if let Ok(v) = env::var("PCV_MAX_RETRIES") { cfg.max_retries = v.parse()?; }
        if let Ok(v) = env::var("PCV_CB_FAIL_WINDOW") { cfg.cb_fail_window = v.parse()?; }
        if let Ok(v) = env::var("PCV_CB_OPEN_FAILURES") { cfg.cb_open_failures = v.parse()?; }
        if let Ok(v) = env::var("PCV_CB_PROBE_MS") { cfg.cb_probe_ms = v.parse()?; }
        if let Ok(v) = env::var("PCV_SPOOL_DIR") { cfg.spool_dir = PathBuf::from(v); }
        if let Ok(v) = env::var("PCV_SPOOL_RAM_BUF_MB") { cfg.spool_ram_buf_mb = v.parse()?; }
        if let Ok(v) = env::var("PCV_SPOOL_FLUSH_PCT") { cfg.spool_flush_pct = v.parse()?; }
        if let Ok(v) = env::var("PCV_SPOOL_FLUSH_MS") { cfg.spool_flush_ms = v.parse()?; }
        if let Ok(v) = env::var("PCV_UDP_RCVBUF_BYTES") { cfg.udp_rcvbuf_bytes = v.parse()?; }

        // CLI overrides take highest precedence
        if let Some(v) = &cli.nats_url { cfg.nats_url = v.clone(); }
        if let Some(v) = &cli.spool_dir { cfg.spool_dir = v.clone(); }
        if let Some(v) = &cli.lidar_a_bind { cfg.lidar_a_bind = v.clone(); }
        if let Some(v) = &cli.lidar_b_bind { cfg.lidar_b_bind = v.clone(); }
        if let Some(v) = &cli.imu_listen { cfg.imu_listen = v.clone(); }

        Ok(cfg)
    }
}
