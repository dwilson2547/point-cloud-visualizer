use std::collections::VecDeque;
use std::future::Future;
use std::time::{Duration, Instant};

use pcv_spool::{DiskSpool, SpoolEntry};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BreakerState {
    Closed,
    Open,
    HalfOpen,
}

#[derive(Debug, Clone)]
pub struct BreakerConfig {
    pub max_retries: u32,
    pub fail_window: usize,
    pub open_failures: usize,
    pub probe_interval: Duration,
}

#[derive(Debug, Default, Clone)]
pub struct BreakerStats {
    pub published_live: u64,
    pub published_from_spool: u64,
    pub spooled_entries: u64,
    pub retry_attempts: u64,
    pub trips_to_open: u64,
    pub dropped_no_spool: u64,
}

/// Abstract publish target so the breaker can be tested deterministically
/// without a live NATS server.
pub trait AckPublisher {
    fn publish_with_ack(
        &self,
        entry: &SpoolEntry,
    ) -> impl Future<Output = Result<(), String>> + Send;
}

/// Strict-FIFO publisher with circuit breaker and buffered disk spool.
///
/// Invariant: batch N+1 is NEVER published to NATS ahead of batch N.
/// - While `Closed` (and spool is empty): publishes directly with up to `max_retries`.
///   On exhaustion, spools the failed entry and transitions to `Open` if the failure
///   window threshold is reached (or immediately stays in `HalfOpen`/spool-drain mode
///   so strict FIFO is never broken).
/// - While `Open`: all new entries go straight to `DiskSpool`. Every `probe_interval`,
///   transitions to `HalfOpen` and probes with the oldest spooled entry.
/// - While `HalfOpen`: new entries still append to `DiskSpool` tail; drains oldest-first
///   until `spool.is_empty()`, at which point it transitions back to `Closed`.
pub struct ReliablePublisher {
    cfg: BreakerConfig,
    state: BreakerState,
    spool: Option<DiskSpool>,
    recent_outcomes: VecDeque<bool>, // true = success, false = failure
    opened_at: Instant,
    pub stats: BreakerStats,
}

impl ReliablePublisher {
    pub fn new(cfg: BreakerConfig, spool: Option<DiskSpool>) -> Self {
        let initial_state = match &spool {
            Some(sp) if !sp.is_empty() => {
                // Unacked entries from a prior run: drain oldest-first before live publishes.
                BreakerState::HalfOpen
            }
            _ => BreakerState::Closed,
        };
        let cap = cfg.fail_window.max(1);
        Self {
            cfg,
            state: initial_state,
            spool,
            recent_outcomes: VecDeque::with_capacity(cap),
            opened_at: Instant::now(),
            stats: BreakerStats::default(),
        }
    }

    #[cfg(test)]
    pub fn state(&self) -> BreakerState {
        self.state
    }

    #[cfg(test)]
    pub fn has_spool(&self) -> bool {
        self.spool.is_some()
    }

    pub fn spool_is_empty(&self) -> bool {
        self.spool.as_ref().map_or(true, |sp| sp.is_empty())
    }

    pub fn flush_spool(&mut self) {
        if let Some(sp) = self.spool.as_mut() {
            if let Err(e) = sp.flush() {
                tracing::error!("SSD spool flush error — degrading to live-only mode: {e}");
                self.spool = None;
                self.state = BreakerState::Closed;
            }
        }
    }

    fn spool_push_or_degrade(&mut self, entry: SpoolEntry) {
        let Some(sp) = self.spool.as_mut() else {
            self.stats.dropped_no_spool += 1;
            tracing::warn!(
                msg_id = %entry.msg_id,
                dropped = self.stats.dropped_no_spool,
                "live-only degraded mode (no SSD spool): dropping unpublishable batch"
            );
            return;
        };
        match sp.push(entry) {
            Ok(_) => {
                self.stats.spooled_entries += 1;
            }
            Err(e) => {
                tracing::error!("SSD spool write error — degrading to live-only mode: {e}");
                self.spool = None;
                self.state = BreakerState::Closed;
                self.stats.dropped_no_spool += 1;
            }
        }
    }

    /// Submit a new live entry in strict FIFO order.
    pub async fn submit<P: AckPublisher>(&mut self, publisher: &P, entry: SpoolEntry) {
        // Never bypass non-empty spool — preserve strict FIFO!
        if self.spool.is_some() && (self.state != BreakerState::Closed || !self.spool_is_empty()) {
            self.spool_push_or_degrade(entry);
            return;
        }

        // CLOSED state (or degraded live-only mode): attempt live publish with retries.
        let attempts = self.cfg.max_retries.max(1);
        for attempt in 1..=attempts {
            match publisher.publish_with_ack(&entry).await {
                Ok(()) => {
                    self.record_outcome(true);
                    self.stats.published_live += 1;
                    return;
                }
                Err(err) => {
                    if attempt < attempts {
                        self.stats.retry_attempts += 1;
                        tracing::warn!(
                            msg_id = %entry.msg_id,
                            attempt,
                            max = attempts,
                            "publish ack failed, retrying: {err}"
                        );
                        tokio::time::sleep(Duration::from_millis(50 * attempt as u64)).await;
                    } else {
                        tracing::warn!(
                            msg_id = %entry.msg_id,
                            "publish failed after {attempts} attempts, spooling: {err}"
                        );
                    }
                }
            }
        }

        // All retries exhausted: spool the entry (or count drop if no spool) and update breaker state.
        self.record_outcome(false);
        self.spool_push_or_degrade(entry);

        if self.spool.is_some() {
            if self.failure_count() >= self.cfg.open_failures {
                self.trip_open();
            } else {
                // Even before the failure window reaches `open_failures`, we have an
                // entry in the spool so we must drain oldest-first (`HalfOpen`) before
                // sending any newer live batch.
                self.state = BreakerState::HalfOpen;
            }
        }
    }

    /// Drive spool drain / half-open probing. Call regularly from the publisher task.
    /// Drains up to `max_batch` entries per tick.
    pub async fn tick_drain<P: AckPublisher>(&mut self, publisher: &P, max_batch: usize) -> usize {
        let Some(sp) = self.spool.as_mut() else {
            return 0;
        };
        if let Err(e) = sp.flush_if_due() {
            tracing::error!("SSD spool flush_if_due error — degrading to live-only mode: {e}");
            self.spool = None;
            self.state = BreakerState::Closed;
            return 0;
        }

        match self.state {
            BreakerState::Closed => return 0,
            BreakerState::Open => {
                if self.opened_at.elapsed() < self.cfg.probe_interval {
                    return 0;
                }
                self.state = BreakerState::HalfOpen;
                tracing::info!("circuit breaker OPEN -> HALF_OPEN (probing)");
            }
            BreakerState::HalfOpen => {}
        }

        let mut drained = 0usize;
        while drained < max_batch {
            let peek_res = match self.spool.as_mut() {
                Some(sp) => sp.peek_oldest().map(|opt| opt.cloned()),
                None => break,
            };
            let oldest = match peek_res {
                Ok(Some(e)) => e,
                Ok(None) => {
                    // Spool is 100% empty — safe to close breaker!
                    self.state = BreakerState::Closed;
                    self.recent_outcomes.clear();
                    tracing::info!("spool empty — circuit breaker HALF_OPEN -> CLOSED");
                    break;
                }
                Err(e) => {
                    tracing::error!("SSD spool read error — degrading to live-only mode: {e}");
                    self.spool = None;
                    self.state = BreakerState::Closed;
                    break;
                }
            };

            match publisher.publish_with_ack(&oldest).await {
                Ok(()) => {
                    if let Some(sp) = self.spool.as_mut() {
                        if let Err(e) = sp.ack_oldest() {
                            tracing::error!(
                                "SSD spool ack error — degrading to live-only mode: {e}"
                            );
                            self.spool = None;
                            self.state = BreakerState::Closed;
                            break;
                        }
                    }
                    self.record_outcome(true);
                    self.stats.published_from_spool += 1;
                    drained += 1;
                }
                Err(err) => {
                    self.record_outcome(false);
                    tracing::warn!(
                        msg_id = %oldest.msg_id,
                        "spool drain failed, reopening breaker: {err}"
                    );
                    self.trip_open();
                    break;
                }
            }
        }

        // Check if we drained the very last item on this tick
        if self.state == BreakerState::HalfOpen && self.spool_is_empty() {
            self.state = BreakerState::Closed;
            self.recent_outcomes.clear();
            tracing::info!("spool empty — circuit breaker HALF_OPEN -> CLOSED");
        }

        drained
    }

    fn record_outcome(&mut self, ok: bool) {
        if self.cfg.fail_window == 0 {
            return;
        }
        if self.recent_outcomes.len() >= self.cfg.fail_window {
            self.recent_outcomes.pop_front();
        }
        self.recent_outcomes.push_back(ok);
    }

    fn failure_count(&self) -> usize {
        self.recent_outcomes.iter().filter(|&&ok| !ok).count()
    }

    fn trip_open(&mut self) {
        if self.state != BreakerState::Open {
            self.stats.trips_to_open += 1;
            tracing::warn!("circuit breaker -> OPEN (spooling to SSD)");
        }
        self.state = BreakerState::Open;
        self.opened_at = Instant::now();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bytes::Bytes;
    use pcv_spool::SpoolConfig;
    use std::sync::{
        atomic::{AtomicBool, Ordering},
        Mutex,
    };
    use tempfile::tempdir;

    struct MockPublisher {
        healthy: AtomicBool,
        received: Mutex<Vec<String>>,
    }

    impl MockPublisher {
        fn new(healthy: bool) -> Self {
            Self {
                healthy: AtomicBool::new(healthy),
                received: Mutex::new(Vec::new()),
            }
        }
    }

    impl AckPublisher for MockPublisher {
        async fn publish_with_ack(&self, entry: &SpoolEntry) -> Result<(), String> {
            if self.healthy.load(Ordering::SeqCst) {
                self.received.lock().unwrap().push(entry.msg_id.clone());
                Ok(())
            } else {
                Err("simulated nats outage".into())
            }
        }
    }

    fn entry(seq: u64) -> SpoolEntry {
        SpoolEntry {
            subject: "rig.test.batch".into(),
            msg_id: format!("c1:batch:{seq}"),
            payload: Bytes::from_static(b"payload"),
        }
    }

    #[tokio::test]
    async fn strict_fifo_across_outage_and_recovery() {
        let tmp = tempdir().unwrap();
        let spool = DiskSpool::open(SpoolConfig {
            dir: tmp.path().to_path_buf(),
            ram_buf_bytes: 128,
            flush_pct: 50,
            flush_interval: Duration::from_millis(50),
            segment_max_bytes: 4096,
        })
        .unwrap();

        let mut rp = ReliablePublisher::new(
            BreakerConfig {
                max_retries: 2,
                fail_window: 10,
                open_failures: 1,
                probe_interval: Duration::from_millis(20),
            },
            Some(spool),
        );

        let mock = MockPublisher::new(true);

        // 0..3 publish live while healthy
        for seq in 0..3 {
            rp.submit(&mock, entry(seq)).await;
        }
        assert_eq!(rp.state(), BreakerState::Closed);

        // Outage starts: 3..8 must spool and trip breaker to OPEN
        mock.healthy.store(false, Ordering::SeqCst);
        for seq in 3..8 {
            rp.submit(&mock, entry(seq)).await;
        }
        assert_eq!(rp.state(), BreakerState::Open);
        assert!(!rp.spool_is_empty());

        // Recovery: wait for probe interval, submit live #8 while draining, then drain all
        mock.healthy.store(true, Ordering::SeqCst);
        tokio::time::sleep(Duration::from_millis(25)).await;
        // Drain 2 items -> still HALF_OPEN because spool not empty
        assert_eq!(rp.tick_drain(&mock, 2).await, 2);
        assert_eq!(rp.state(), BreakerState::HalfOpen);

        // Live #8 arrives mid-drain: MUST go to spool tail, NOT jump ahead of #5..7!
        rp.submit(&mock, entry(8)).await;

        // Finish draining -> breaker closes automatically
        rp.tick_drain(&mock, 100).await;
        assert_eq!(rp.state(), BreakerState::Closed);
        assert!(rp.spool_is_empty());

        // Live #9 goes directly again
        rp.submit(&mock, entry(9)).await;

        let got = mock.received.lock().unwrap().clone();
        let expected: Vec<String> = (0..10).map(|s| format!("c1:batch:{s}")).collect();
        assert_eq!(got, expected);
    }

    #[tokio::test]
    async fn streams_live_without_spool_and_recovers_after_outage() {
        let mut rp = ReliablePublisher::new(
            BreakerConfig {
                max_retries: 1,
                fail_window: 5,
                open_failures: 1,
                probe_interval: Duration::from_millis(10),
            },
            None,
        );
        assert!(!rp.has_spool());

        let mock = MockPublisher::new(true);
        rp.submit(&mock, entry(0)).await;
        assert_eq!(rp.stats.published_live, 1);

        // Outage drops without crashing
        mock.healthy.store(false, Ordering::SeqCst);
        rp.submit(&mock, entry(1)).await;
        assert_eq!(rp.stats.dropped_no_spool, 1);

        // Recovery resumes live streaming immediately
        mock.healthy.store(true, Ordering::SeqCst);
        rp.submit(&mock, entry(2)).await;
        assert_eq!(rp.stats.published_live, 2);
        assert_eq!(
            mock.received.lock().unwrap().clone(),
            vec!["c1:batch:0", "c1:batch:2"]
        );
    }
}
