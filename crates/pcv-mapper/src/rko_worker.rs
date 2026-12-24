use std::io::{BufRead, BufReader, Read, Write};
use std::path::Path;
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};

use anyhow::{anyhow, Context, Result};
use serde::Deserialize;

#[derive(Debug, Deserialize)]
struct ReadyMsg {
    #[serde(rename = "type")]
    kind: String,
}

#[derive(Debug, Deserialize)]
struct PoseHeader {
    #[serde(rename = "type")]
    kind: String,
    translation_m: [f64; 3],
    rotation_xyzw: [f64; 4],
    deskewed_n: usize,
    imu_deskew: bool,
    gated: bool,
}

#[derive(Debug, Clone)]
pub struct RkoPoseResult {
    pub translation_m: [f64; 3],
    pub rotation_xyzw: [f64; 4],
    /// Interleaved f32 [x, y, z, ...] deskewed points at spin end (sensor-base frame).
    pub deskewed_xyz_f32: Vec<f32>,
    #[allow(dead_code)]
    pub imu_deskew: bool,
    pub gated: bool,
}

pub struct RkoWorkerConfig {
    pub python_bin: String,
    pub worker_cwd: String,
    pub voxel_size: f64,
    pub max_num_threads: usize,
    pub min_range: f64,
    pub max_range: f64,
    pub imu_position_m: [f64; 3],
    pub extra_params: Vec<String>,
}

/// Drives the existing C++ `rko_lio` worker (`python -m pcv_rko_lio.worker`) over
/// its stdin/stdout binary protocol.
pub struct RkoWorker {
    child: Child,
    stdin: ChildStdin,
    stdout: BufReader<ChildStdout>,
    line_buf: String,
}

impl RkoWorker {
    pub fn spawn_and_init(cfg: &RkoWorkerConfig, imu_offset_us: f64) -> Result<Self> {
        let mut cmd = Command::new(&cfg.python_bin);
        cmd.arg("-m")
            .arg("pcv_rko_lio.worker")
            .arg("--param")
            .arg(format!("voxel_size={}", cfg.voxel_size))
            .arg("--param")
            .arg(format!("max_num_threads={}", cfg.max_num_threads))
            .arg("--imu-position-m")
            .arg(format!(
                "{},{},{}",
                cfg.imu_position_m[0], cfg.imu_position_m[1], cfg.imu_position_m[2]
            ));
        for p in &cfg.extra_params {
            cmd.arg("--param").arg(p);
        }
        if Path::new(&cfg.worker_cwd).exists() {
            cmd.current_dir(&cfg.worker_cwd);
        }
        cmd.stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit());

        let mut child = cmd
            .spawn()
            .with_context(|| format!("spawning rko_lio worker via {}", cfg.python_bin))?;
        let stdin = child.stdin.take().ok_or_else(|| anyhow!("missing worker stdin"))?;
        let stdout = BufReader::new(
            child
                .stdout
                .take()
                .ok_or_else(|| anyhow!("missing worker stdout"))?,
        );

        let mut worker = Self {
            child,
            stdin,
            stdout,
            line_buf: String::new(),
        };

        let init = serde_json::json!({
            "type": "init",
            "min_range": cfg.min_range,
            "max_range": cfg.max_range,
            "voxel_size": cfg.voxel_size,
            "imu": { "offset_us": imu_offset_us }
        });
        writeln!(worker.stdin, "{init}")?;
        worker.stdin.flush()?;

        worker.line_buf.clear();
        worker.stdout.read_line(&mut worker.line_buf)?;
        let ready: ReadyMsg = serde_json::from_str(worker.line_buf.trim())
            .with_context(|| format!("parsing rko_lio ready: {:?}", worker.line_buf))?;
        if ready.kind != "ready" {
            return Err(anyhow!("expected rko_lio ready, got {:?}", ready.kind));
        }

        tracing::info!(
            voxel_size = cfg.voxel_size,
            threads = cfg.max_num_threads,
            imu_offset_us,
            "rko_lio worker initialized"
        );
        Ok(worker)
    }

    pub fn send_imu(&mut self, records: &[u8]) -> Result<()> {
        let count = records.len() / 20;
        if count == 0 {
            return Ok(());
        }
        let usable = count * 20;
        writeln!(self.stdin, "{{\"type\":\"imu\",\"n\":{count}}}")?;
        self.stdin.write_all(&records[..usable])?;
        Ok(())
    }

    pub fn register_spin(
        &mut self,
        points_f64: &[f64],
        timestamps_f64: &[f64],
        t0_us: f64,
        duration_us: f64,
    ) -> Result<RkoPoseResult> {
        let n = timestamps_f64.len();
        writeln!(
            self.stdin,
            "{{\"type\":\"spin\",\"n\":{n},\"t0_us\":{t0_us},\"duration_us\":{duration_us}}}"
        )?;

        let mut pts_bytes = Vec::with_capacity(n * 12);
        for &v in points_f64 {
            pts_bytes.extend_from_slice(&(v as f32).to_le_bytes());
        }
        self.stdin.write_all(&pts_bytes)?;

        let mut ts_bytes = Vec::with_capacity(n * 4);
        for &t in timestamps_f64 {
            ts_bytes.extend_from_slice(&(t as f32).to_le_bytes());
        }
        self.stdin.write_all(&ts_bytes)?;
        self.stdin.flush()?;

        self.line_buf.clear();
        let read_n = self.stdout.read_line(&mut self.line_buf)?;
        if read_n == 0 {
            return Err(anyhow!("rko_lio worker closed stdout unexpectedly"));
        }
        let hdr: PoseHeader = serde_json::from_str(self.line_buf.trim())
            .with_context(|| format!("parsing rko_lio pose header: {:?}", self.line_buf))?;
        if hdr.kind != "pose" {
            return Err(anyhow!("expected rko_lio pose, got {:?}", hdr.kind));
        }

        let body_len = hdr.deskewed_n * 12;
        let mut raw = vec![0u8; body_len];
        if body_len > 0 {
            self.stdout.read_exact(&mut raw)?;
        }
        let mut deskewed_xyz_f32 = Vec::with_capacity(hdr.deskewed_n * 3);
        for chunk in raw.chunks_exact(4) {
            deskewed_xyz_f32.push(f32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]));
        }

        Ok(RkoPoseResult {
            translation_m: hdr.translation_m,
            rotation_xyzw: hdr.rotation_xyzw,
            deskewed_xyz_f32,
            imu_deskew: hdr.imu_deskew,
            gated: hdr.gated,
        })
    }
}

impl Drop for RkoWorker {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}
