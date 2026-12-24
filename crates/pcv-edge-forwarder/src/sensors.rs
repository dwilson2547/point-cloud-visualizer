use std::net::SocketAddr;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::Instant;

use anyhow::{Context, Result};
use bytes::Bytes;
use pcv_proto::v2::SensorSource;
use socket2::{Domain, Protocol, Socket, Type};
use tokio::io::AsyncReadExt;
use tokio::net::{TcpListener, UdpSocket};
use tokio::sync::mpsc;

pub const IMU_RECORD_BYTES: usize = 20;

#[derive(Debug, Default)]
pub struct SensorCounters {
    pub lidar_a_pkts: AtomicU64,
    pub lidar_b_pkts: AtomicU64,
    pub imu_records: AtomicU64,
    pub channel_drops: AtomicU64,
}

/// Bind a UDP socket with a large `SO_RCVBUF` (default 8 MB) so kernel socket
/// buffers absorb scheduling jitter without dropping VLP-16 packets.
pub fn bind_udp_socket(bind_addr: &str, rcvbuf_bytes: usize) -> Result<UdpSocket> {
    let addr: SocketAddr = bind_addr
        .parse()
        .with_context(|| format!("invalid UDP bind address: {bind_addr}"))?;
    let domain = match addr {
        SocketAddr::V4(_) => Domain::IPV4,
        SocketAddr::V6(_) => Domain::IPV6,
    };
    let sock = Socket::new(domain, Type::DGRAM, Some(Protocol::UDP))?;
    sock.set_reuse_address(true)?;
    if let Err(e) = sock.set_recv_buffer_size(rcvbuf_bytes) {
        tracing::warn!(bind = bind_addr, requested = rcvbuf_bytes, "set_recv_buffer_size failed: {e}");
    }
    let actual = sock.recv_buffer_size().unwrap_or(0);
    if actual < rcvbuf_bytes {
        tracing::warn!(
            bind = bind_addr,
            requested = rcvbuf_bytes,
            actual,
            "kernel capped UDP SO_RCVBUF below requested size — set net.core.rmem_max >= {} in /etc/sysctl.d/60-pcv-udp-buffer.conf",
            rcvbuf_bytes
        );
    } else {
        tracing::info!(bind = bind_addr, rcvbuf_bytes = actual, "bound UDP sensor socket");
    }

    sock.bind(&addr.into())
        .with_context(|| format!("binding UDP {bind_addr}"))?;
    sock.set_nonblocking(true)?;
    let std_sock: std::net::UdpSocket = sock.into();
    Ok(UdpSocket::from_std(std_sock)?)
}

pub struct IncomingFrame {
    pub source: SensorSource,
    pub rx_mono_us: u64,
    pub payload: Bytes,
}

pub fn spawn_udp_reader(
    sock: UdpSocket,
    source: SensorSource,
    t0: Instant,
    tx: mpsc::Sender<IncomingFrame>,
    counters: Arc<SensorCounters>,
) -> tokio::task::JoinHandle<()> {
    tokio::spawn(async move {
        let mut buf = vec![0u8; 4096];
        loop {
            match sock.recv(&mut buf).await {
                Ok(n) if n > 0 => {
                    let rx_mono_us = t0.elapsed().as_micros() as u64;
                    match source {
                        SensorSource::LidarA => {
                            counters.lidar_a_pkts.fetch_add(1, Ordering::Relaxed);
                        }
                        SensorSource::LidarB => {
                            counters.lidar_b_pkts.fetch_add(1, Ordering::Relaxed);
                        }
                        _ => {}
                    }
                    let frame = IncomingFrame {
                        source,
                        rx_mono_us,
                        payload: Bytes::copy_from_slice(&buf[..n]),
                    };
                    if tx.try_send(frame).is_err() {
                        counters.channel_drops.fetch_add(1, Ordering::Relaxed);
                    }
                }
                Ok(_) => {}
                Err(e) => {
                    tracing::error!(?source, "UDP recv error: {e}");
                    break;
                }
            }
        }
    })
}

/// Listen on TCP `imu_listen` (default `127.0.0.1:8765`). `pcv-edge-ctl` dials
/// this address and streams fixed 20-byte BNO085 records.
pub async fn spawn_imu_listener(
    listen_addr: &str,
    t0: Instant,
    tx: mpsc::Sender<IncomingFrame>,
    counters: Arc<SensorCounters>,
) -> Result<tokio::task::JoinHandle<()>> {
    let listener = TcpListener::bind(listen_addr)
        .await
        .with_context(|| format!("binding IMU TCP listener on {listen_addr}"))?;
    tracing::info!(listen = listen_addr, "bound IMU TCP listener");

    Ok(tokio::spawn(async move {
        loop {
            let Ok((mut stream, peer)) = listener.accept().await else {
                continue;
            };
            tracing::info!(%peer, "IMU feed connected");
            let mut rec = [0u8; IMU_RECORD_BYTES];
            loop {
                match stream.read_exact(&mut rec).await {
                    Ok(_) => {
                        let rx_mono_us = t0.elapsed().as_micros() as u64;
                        counters.imu_records.fetch_add(1, Ordering::Relaxed);
                        let frame = IncomingFrame {
                            source: SensorSource::Imu,
                            rx_mono_us,
                            payload: Bytes::copy_from_slice(&rec),
                        };
                        if tx.try_send(frame).is_err() {
                            counters.channel_drops.fetch_add(1, Ordering::Relaxed);
                        }
                    }
                    Err(e) => {
                        tracing::info!(%peer, "IMU feed disconnected: {e}");
                        break;
                    }
                }
            }
        }
    }))
}

/// Sum kernel UDP socket drop counts from `/proc/net/udp` for the given local ports.
pub fn read_proc_udp_drops(ports: &[u16]) -> u64 {
    let Ok(text) = std::fs::read_to_string("/proc/net/udp") else {
        return 0;
    };
    let mut total = 0u64;
    for line in text.lines().skip(1) {
        let cols: Vec<&str> = line.split_whitespace().collect();
        if cols.len() < 13 {
            continue;
        }
        // cols[1] is local_address in HEX_IP:HEX_PORT
        let Some((_, port_hex)) = cols[1].split_once(':') else {
            continue;
        };
        if let Ok(port) = u16::from_str_radix(port_hex, 16) {
            if ports.contains(&port) {
                if let Ok(drops) = cols[12].parse::<u64>() {
                    total += drops;
                }
            }
        }
    }
    total
}
