use std::collections::VecDeque;
use std::fs::{self, File, OpenOptions};
use std::io::{self, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use bytes::Bytes;
use serde::{Deserialize, Serialize};
use thiserror::Error;

const SEGMENT_PREFIX: &str = "seg-";
const SEGMENT_SUFFIX: &str = ".spool";
const CURSOR_FILE: &str = "cursor.json";
const MAX_RECORD_BODY_BYTES: usize = 64 * 1024 * 1024;

/// IEEE 802.3 CRC32 (pure Rust, no external dependency).
fn crc32(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

#[derive(Debug, Error)]
pub enum SpoolError {
    #[error("I/O error in spool {path}: {source}")]
    Io {
        path: PathBuf,
        #[source]
        source: io::Error,
    },
    #[error("corrupt spool record in {path}: {reason}")]
    Corrupt { path: PathBuf, reason: String },
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SpoolEntry {
    pub subject: String,
    pub msg_id: String,
    pub payload: Bytes,
}

impl SpoolEntry {
    fn encoded_len(&self) -> usize {
        // u32 body_len | u32 crc32 | u16 subj_len | u16 msg_id_len | subj | msg_id | payload
        4 + 4 + 2 + 2 + self.subject.len() + self.msg_id.len() + self.payload.len()
    }

    fn write_to<W: Write>(&self, w: &mut W) -> io::Result<()> {
        let body_len = 2 + 2 + self.subject.len() + self.msg_id.len() + self.payload.len();
        let body_len_u32: u32 = body_len
            .try_into()
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidData, "entry too large"))?;
        let subj_len: u16 = self
            .subject
            .len()
            .try_into()
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidData, "subject too long"))?;
        let id_len: u16 = self
            .msg_id
            .len()
            .try_into()
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidData, "msg_id too long"))?;

        let mut body = Vec::with_capacity(body_len);
        body.extend_from_slice(&subj_len.to_le_bytes());
        body.extend_from_slice(&id_len.to_le_bytes());
        body.extend_from_slice(self.subject.as_bytes());
        body.extend_from_slice(self.msg_id.as_bytes());
        body.extend_from_slice(&self.payload);
        let checksum = crc32(&body);

        w.write_all(&body_len_u32.to_le_bytes())?;
        w.write_all(&checksum.to_le_bytes())?;
        w.write_all(&body)?;
        Ok(())
    }

    fn read_from<R: Read>(r: &mut R) -> io::Result<Option<(Self, u64)>> {
        let mut hdr = [0u8; 8];
        let mut read = 0;
        while read < 8 {
            match r.read(&mut hdr[read..])? {
                0 if read == 0 => return Ok(None),
                0 => {
                    return Err(io::Error::new(
                        io::ErrorKind::UnexpectedEof,
                        "truncated spool entry header",
                    ));
                }
                n => read += n,
            }
        }
        let body_len = u32::from_le_bytes([hdr[0], hdr[1], hdr[2], hdr[3]]) as usize;
        let expected_crc = u32::from_le_bytes([hdr[4], hdr[5], hdr[6], hdr[7]]);
        if body_len < 4 || body_len > MAX_RECORD_BODY_BYTES {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("invalid spool body_len={body_len}"),
            ));
        }
        let mut body = vec![0u8; body_len];
        r.read_exact(&mut body)?;

        let actual_crc = crc32(&body);
        if actual_crc != expected_crc {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!(
                    "spool record CRC32 mismatch (expected {expected_crc:#010x}, got {actual_crc:#010x})"
                ),
            ));
        }

        let subj_len = u16::from_le_bytes([body[0], body[1]]) as usize;
        let id_len = u16::from_le_bytes([body[2], body[3]]) as usize;
        if 4 + subj_len + id_len > body_len {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "spool header lengths exceed body",
            ));
        }
        let subject = String::from_utf8(body[4..4 + subj_len].to_vec())
            .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
        let msg_id = String::from_utf8(body[4 + subj_len..4 + subj_len + id_len].to_vec())
            .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
        let payload = Bytes::copy_from_slice(&body[4 + subj_len + id_len..]);
        Ok(Some((
            SpoolEntry {
                subject,
                msg_id,
                payload,
            },
            (8 + body_len) as u64,
        )))
    }
}

#[derive(Debug, Clone)]
pub struct SpoolConfig {
    pub dir: PathBuf,
    pub ram_buf_bytes: usize,
    pub flush_pct: u8,
    pub flush_interval: Duration,
    pub segment_max_bytes: u64,
}

impl Default for SpoolConfig {
    fn default() -> Self {
        Self {
            dir: PathBuf::from("/mnt/pcv-buffer/spool"),
            ram_buf_bytes: 8 * 1024 * 1024,
            flush_pct: 50,
            flush_interval: Duration::from_millis(500),
            segment_max_bytes: 32 * 1024 * 1024,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
struct ReadCursor {
    segment_id: u64,
    offset: u64,
}

/// Strict-FIFO buffered disk spool.
///
/// New entries append to an in-memory write buffer. When the buffer crosses
/// `flush_pct` (default 50%) of `ram_buf_bytes`, or on `flush_if_due()` / `flush()`,
/// buffered entries are written sequentially and fsynced to `seg-XXXXXXXX.spool`.
///
/// Readers always see the oldest unacked entry first: disk segments in ascending
/// segment ID order, followed by the in-memory write buffer once disk is empty.
pub struct DiskSpool {
    cfg: SpoolConfig,
    ram_buf: VecDeque<SpoolEntry>,
    ram_bytes: usize,
    last_flush: Instant,
    next_write_seg: u64,
    write_seg_size: u64,
    disk_segments: VecDeque<u64>,
    cursor: ReadCursor,
    cached_peek: Option<(SpoolEntry, u64)>, // (entry, next_offset) from disk
}

impl DiskSpool {
    pub fn open(cfg: SpoolConfig) -> Result<Self, SpoolError> {
        fs::create_dir_all(&cfg.dir).map_err(|source| SpoolError::Io {
            path: cfg.dir.clone(),
            source,
        })?;

        let mut seg_ids = Vec::new();
        for entry in fs::read_dir(&cfg.dir).map_err(|source| SpoolError::Io {
            path: cfg.dir.clone(),
            source,
        })? {
            let entry = entry.map_err(|source| SpoolError::Io {
                path: cfg.dir.clone(),
                source,
            })?;
            let name = entry.file_name();
            let Some(name_str) = name.to_str() else {
                continue;
            };
            if let Some(id) = parse_segment_id(name_str) {
                seg_ids.push(id);
            }
        }
        seg_ids.sort_unstable();

        let cursor_path = cfg.dir.join(CURSOR_FILE);
        let mut cursor = if cursor_path.exists() {
            let raw = fs::read_to_string(&cursor_path).map_err(|source| SpoolError::Io {
                path: cursor_path.clone(),
                source,
            })?;
            serde_json::from_str::<ReadCursor>(&raw).unwrap_or_default()
        } else {
            ReadCursor::default()
        };

        let mut cursor_dirty = false;
        // Drop any segments strictly older than cursor.segment_id
        seg_ids.retain(|&id| id >= cursor.segment_id);
        if let Some(&first) = seg_ids.first() {
            if first > cursor.segment_id {
                cursor.segment_id = first;
                cursor.offset = 0;
                cursor_dirty = true;
            }
        } else if cursor.offset != 0 {
            cursor.offset = 0;
            cursor_dirty = true;
        }

        // Validate and truncate any torn/corrupt tail on the last existing segment
        // so crash recovery never leaves half a record on disk.
        if let Some(&last_id) = seg_ids.last() {
            let last_path = segment_path(&cfg.dir, last_id);
            let start_off = if last_id == cursor.segment_id {
                cursor.offset
            } else {
                0
            };
            let valid_end = repair_segment_tail(&last_path, start_off)?;
            if valid_end <= start_off && last_id == cursor.segment_id {
                // Entire remaining unread portion was a torn tail; remove empty segment,
                // advance past its segment id (never reuse it), and persist the reset cursor.
                let _ = fs::remove_file(&last_path);
                seg_ids.pop();
                cursor.segment_id = last_id + 1;
                cursor.offset = 0;
                cursor_dirty = true;
            }
        }

        // Always start a brand-new segment for writes on open so new captures
        // never append behind an existing segment from a prior process.
        let (next_write_seg, write_seg_size) = if let Some(&last) = seg_ids.last() {
            (last + 1, 0)
        } else {
            (cursor.segment_id, 0)
        };

        let spool = Self {
            cfg,
            ram_buf: VecDeque::new(),
            ram_bytes: 0,
            last_flush: Instant::now(),
            next_write_seg,
            write_seg_size,
            disk_segments: seg_ids.into(),
            cursor,
            cached_peek: None,
        };
        if cursor_dirty {
            spool.save_cursor()?;
        }
        Ok(spool)
    }

    pub fn is_empty(&self) -> bool {
        self.disk_segments.is_empty() && self.ram_buf.is_empty()
    }

    pub fn ram_buffered_bytes(&self) -> usize {
        self.ram_bytes
    }

    pub fn disk_segment_count(&self) -> usize {
        self.disk_segments.len()
    }

    /// Push a new entry to the tail of the spool. Auto-flushes to SSD if the RAM
    /// write buffer reaches `flush_pct`% of `ram_buf_bytes`.
    pub fn push(&mut self, entry: SpoolEntry) -> Result<bool, SpoolError> {
        self.ram_bytes += entry.encoded_len();
        self.ram_buf.push_back(entry);

        let threshold =
            (self.cfg.ram_buf_bytes.saturating_mul(self.cfg.flush_pct as usize)) / 100;
        if self.ram_bytes >= threshold.max(1) {
            self.flush()?;
            return Ok(true);
        }
        Ok(false)
    }

    /// Flush the RAM write buffer if `flush_interval` has elapsed and data is pending.
    pub fn flush_if_due(&mut self) -> Result<bool, SpoolError> {
        if !self.ram_buf.is_empty() && self.last_flush.elapsed() >= self.cfg.flush_interval {
            self.flush()?;
            return Ok(true);
        }
        Ok(false)
    }

    /// Flush all RAM-buffered entries to sequential segment files and fsync.
    pub fn flush(&mut self) -> Result<(), SpoolError> {
        if self.ram_buf.is_empty() {
            self.last_flush = Instant::now();
            return Ok(());
        }

        if self.write_seg_size >= self.cfg.segment_max_bytes && !self.disk_segments.is_empty() {
            self.next_write_seg += 1;
            self.write_seg_size = 0;
        }

        let seg_id = self.next_write_seg;
        let path = segment_path(&self.cfg.dir, seg_id);
        let mut file = OpenOptions::new()
            .create(true)
            .append(true)
            .open(&path)
            .map_err(|source| SpoolError::Io {
                path: path.clone(),
                source,
            })?;

        let mut written_bytes = 0u64;
        while let Some(entry) = self.ram_buf.pop_front() {
            let sz = entry.encoded_len() as u64;
            entry.write_to(&mut file).map_err(|source| SpoolError::Io {
                path: path.clone(),
                source,
            })?;
            written_bytes += sz;
            self.ram_bytes = self.ram_bytes.saturating_sub(sz as usize);
        }

        file.sync_data().map_err(|source| SpoolError::Io {
            path: path.clone(),
            source,
        })?;

        self.write_seg_size += written_bytes;
        if self.disk_segments.back().copied() != Some(seg_id) {
            if self.disk_segments.is_empty() {
                self.cursor.segment_id = seg_id;
                self.cursor.offset = 0;
            }
            self.disk_segments.push_back(seg_id);
        }
        self.last_flush = Instant::now();
        Ok(())
    }

    /// Peek at the oldest unacked entry without removing it.
    pub fn peek_oldest(&mut self) -> Result<Option<&SpoolEntry>, SpoolError> {
        // 1. Drain disk segments strictly before RAM buffer to preserve FIFO order.
        while let Some(&seg_id) = self.disk_segments.front() {
            if self.cached_peek.is_some() {
                return Ok(self.cached_peek.as_ref().map(|(e, _)| e));
            }
            let path = segment_path(&self.cfg.dir, seg_id);
            let mut file = File::open(&path).map_err(|source| SpoolError::Io {
                path: path.clone(),
                source,
            })?;
            file.seek(SeekFrom::Start(self.cursor.offset))
                .map_err(|source| SpoolError::Io {
                    path: path.clone(),
                    source,
                })?;

            match SpoolEntry::read_from(&mut file) {
                Ok(Some((entry, consumed))) => {
                    let next_off = self.cursor.offset + consumed;
                    self.cached_peek = Some((entry, next_off));
                    return Ok(self.cached_peek.as_ref().map(|(e, _)| e));
                }
                Ok(None) => {
                    // Segment fully consumed — remove file and advance to next segment.
                    self.retire_front_segment()?;
                }
                Err(source)
                    if source.kind() == io::ErrorKind::UnexpectedEof
                        || source.kind() == io::ErrorKind::InvalidData =>
                {
                    // Never silently delete a segment with corrupt data; surface the error.
                    return Err(SpoolError::Corrupt {
                        path,
                        reason: source.to_string(),
                    });
                }
                Err(source) => {
                    return Err(SpoolError::Io { path, source });
                }
            }
        }

        // 2. Disk is empty: peek directly from RAM buffer (oldest first).
        Ok(self.ram_buf.front())
    }

    /// Acknowledge and remove the oldest entry previously returned by `peek_oldest()`.
    pub fn ack_oldest(&mut self) -> Result<(), SpoolError> {
        if let Some((_, next_off)) = self.cached_peek.take() {
            self.cursor.offset = next_off;
            // If we've reached the end of the front segment, retire it immediately.
            if let Some(&seg_id) = self.disk_segments.front() {
                let path = segment_path(&self.cfg.dir, seg_id);
                let len = fs::metadata(&path).map(|m| m.len()).unwrap_or(0);
                if self.cursor.offset >= len {
                    self.retire_front_segment()?;
                } else {
                    self.save_cursor()?;
                }
            }
            return Ok(());
        }

        if let Some(entry) = self.ram_buf.pop_front() {
            self.ram_bytes = self.ram_bytes.saturating_sub(entry.encoded_len());
        }
        Ok(())
    }

    fn retire_front_segment(&mut self) -> Result<(), SpoolError> {
        let Some(seg_id) = self.disk_segments.pop_front() else {
            return Ok(());
        };
        let path = segment_path(&self.cfg.dir, seg_id);
        let _ = fs::remove_file(&path);
        if let Some(&next) = self.disk_segments.front() {
            self.cursor.segment_id = next;
            self.cursor.offset = 0;
        } else {
            self.next_write_seg = seg_id + 1;
            self.write_seg_size = 0;
            self.cursor.segment_id = self.next_write_seg;
            self.cursor.offset = 0;
        }
        self.save_cursor()?;
        Ok(())
    }

    fn save_cursor(&self) -> Result<(), SpoolError> {
        let tmp = self.cfg.dir.join(".cursor.tmp");
        let target = self.cfg.dir.join(CURSOR_FILE);
        let data = serde_json::to_vec(&self.cursor).unwrap_or_default();
        fs::write(&tmp, &data).map_err(|source| SpoolError::Io {
            path: tmp.clone(),
            source,
        })?;
        fs::rename(&tmp, &target).map_err(|source| SpoolError::Io {
            path: target,
            source,
        })?;
        Ok(())
    }
}

fn segment_path(dir: &Path, id: u64) -> PathBuf {
    dir.join(format!("{SEGMENT_PREFIX}{id:08}{SEGMENT_SUFFIX}"))
}

/// Scan a segment from `start_offset` to EOF and truncate any torn or corrupt tail
/// back to the last valid whole record. Returns the resulting valid file length.
fn repair_segment_tail(path: &Path, start_offset: u64) -> Result<u64, SpoolError> {
    let mut file = OpenOptions::new()
        .read(true)
        .write(true)
        .open(path)
        .map_err(|source| SpoolError::Io {
            path: path.to_path_buf(),
            source,
        })?;
    let file_len = file
        .metadata()
        .map_err(|source| SpoolError::Io {
            path: path.to_path_buf(),
            source,
        })?
        .len();
    let mut pos = start_offset.min(file_len);
    file.seek(SeekFrom::Start(pos)).map_err(|source| SpoolError::Io {
        path: path.to_path_buf(),
        source,
    })?;

    loop {
        match SpoolEntry::read_from(&mut file) {
            Ok(Some((_, consumed))) => {
                pos += consumed;
            }
            Ok(None) => return Ok(pos),
            Err(e) => {
                tracing::warn!(
                    path = %path.display(),
                    valid_end = pos,
                    original_len = file_len,
                    "truncating torn/corrupt spool tail on open: {e}"
                );
                file.set_len(pos).map_err(|source| SpoolError::Io {
                    path: path.to_path_buf(),
                    source,
                })?;
                file.sync_data().map_err(|source| SpoolError::Io {
                    path: path.to_path_buf(),
                    source,
                })?;
                return Ok(pos);
            }
        }
    }
}

fn parse_segment_id(name: &str) -> Option<u64> {
    let rest = name.strip_prefix(SEGMENT_PREFIX)?.strip_suffix(SEGMENT_SUFFIX)?;
    rest.parse::<u64>().ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use tempfile::tempdir;

    fn make_entry(seq: u64, size: usize) -> SpoolEntry {
        SpoolEntry {
            subject: "rig.test.batch".into(),
            msg_id: format!("test:batch:{seq}"),
            payload: Bytes::from(vec![(seq & 0xFF) as u8; size]),
        }
    }

    #[test]
    fn auto_flushes_at_fifty_percent_and_preserves_strict_fifo() {
        let tmp = tempdir().unwrap();
        let cfg = SpoolConfig {
            dir: tmp.path().to_path_buf(),
            ram_buf_bytes: 1000,
            flush_pct: 50, // threshold = 500 B
            flush_interval: Duration::from_secs(60),
            segment_max_bytes: 1200,
        };
        let mut spool = DiskSpool::open(cfg).unwrap();

        // Push 1: ~230 B (< 500 B) -> stays in RAM
        assert!(!spool.push(make_entry(0, 200)).unwrap());
        assert_eq!(spool.disk_segment_count(), 0);

        // Push 2: ~460 B (< 500 B) -> stays in RAM
        assert!(!spool.push(make_entry(1, 200)).unwrap());
        assert_eq!(spool.disk_segment_count(), 0);

        // Push 3: ~690 B (>= 500 B) -> triggers 50% auto-flush to disk
        assert!(spool.push(make_entry(2, 200)).unwrap());
        assert_eq!(spool.disk_segment_count(), 1);
        assert_eq!(spool.ram_buffered_bytes(), 0);

        // Push 4: stays in RAM while seq 0..2 are on disk
        assert!(!spool.push(make_entry(3, 200)).unwrap());

        // Drain must return 0, 1, 2 (from disk) then 3 (from RAM) in exact FIFO order
        for seq in 0..4u64 {
            let e = spool.peek_oldest().unwrap().unwrap().clone();
            assert_eq!(e.msg_id, format!("test:batch:{seq}"));
            spool.ack_oldest().unwrap();
        }
        assert!(spool.is_empty());
        assert_eq!(spool.disk_segment_count(), 0);
    }

    #[test]
    fn recovers_unacked_entries_after_restart() {
        let tmp = tempdir().unwrap();
        let cfg = SpoolConfig {
            dir: tmp.path().to_path_buf(),
            ram_buf_bytes: 1024 * 1024,
            flush_pct: 50,
            flush_interval: Duration::from_secs(60),
            segment_max_bytes: 1024,
        };
        {
            let mut spool = DiskSpool::open(cfg.clone()).unwrap();
            for seq in 0..5u64 {
                spool.push(make_entry(seq, 300)).unwrap();
            }
            spool.flush().unwrap();
            // Ack first two, then simulate process restart
            for seq in 0..2u64 {
                let e = spool.peek_oldest().unwrap().unwrap().clone();
                assert_eq!(e.msg_id, format!("test:batch:{seq}"));
                spool.ack_oldest().unwrap();
            }
        }

        let mut reopened = DiskSpool::open(cfg).unwrap();
        for seq in 2..5u64 {
            let e = reopened.peek_oldest().unwrap().unwrap().clone();
            assert_eq!(e.msg_id, format!("test:batch:{seq}"));
            reopened.ack_oldest().unwrap();
        }
        assert!(reopened.is_empty());
    }

    #[test]
    fn power_cut_torn_tail_does_not_corrupt_next_capture() {
        let tmp = tempdir().unwrap();
        let cfg = SpoolConfig {
            dir: tmp.path().to_path_buf(),
            ..Default::default()
        };
        let entry = |i: u32, fill: u8| SpoolEntry {
            subject: "rig.w.batch".into(),
            msg_id: format!("w:{i}"),
            payload: Bytes::from(vec![fill; 180_000]),
        };

        {
            let mut sp = DiskSpool::open(cfg.clone()).unwrap();
            for i in 0..3 {
                sp.push(entry(i, 7)).unwrap();
            }
            sp.flush().unwrap();
        }

        // Simulate power cut mid-record: chop 90 KB off the last record.
        let seg = segment_path(tmp.path(), 0);
        let len = fs::metadata(&seg).unwrap().len();
        OpenOptions::new()
            .write(true)
            .open(&seg)
            .unwrap()
            .set_len(len - 90_000)
            .unwrap();

        // Next capture opens the spool offline and appends 3 new records.
        let mut sp = DiskSpool::open(cfg).unwrap();
        for i in 10..13 {
            sp.push(entry(i, 42)).unwrap();
        }
        sp.flush().unwrap();

        // Must recover w:0 and w:1 intact, drop torn w:2 cleanly, and preserve all of w:10..13!
        let mut got = Vec::new();
        while let Some(e) = sp.peek_oldest().unwrap().cloned() {
            let expected_fill = if e.msg_id.starts_with("w:1") && e.msg_id.len() == 4 {
                42
            } else {
                7
            };
            assert!(
                e.payload.len() == 180_000 && e.payload.iter().all(|&b| b == expected_fill),
                "corrupt payload for {}",
                e.msg_id
            );
            got.push(e.msg_id);
            sp.ack_oldest().unwrap();
        }
        assert_eq!(got, vec!["w:0", "w:1", "w:10", "w:11", "w:12"]);
        assert!(sp.is_empty());
    }

    #[test]
    fn stale_cursor_must_not_delete_the_next_capture() {
        let tmp = tempdir().unwrap();
        let cfg = SpoolConfig {
            dir: tmp.path().to_path_buf(),
            ..Default::default()
        };
        let e = |i: u32| SpoolEntry {
            subject: "rig.w.batch".into(),
            msg_id: format!("w:{i}"),
            payload: Bytes::from(vec![7u8; 180_000]),
        };
        // Capture 1: three spooled, two delivered, then a power cut tears the third.
        let mut sp = DiskSpool::open(cfg.clone()).unwrap();
        for i in 0..3 {
            sp.push(e(i)).unwrap();
        }
        sp.flush().unwrap();
        for _ in 0..2 {
            sp.peek_oldest().unwrap();
            sp.ack_oldest().unwrap();
        }
        drop(sp);
        let seg = segment_path(tmp.path(), 0);
        let len = fs::metadata(&seg).unwrap().len();
        OpenOptions::new()
            .write(true)
            .open(&seg)
            .unwrap()
            .set_len(len - 90_000)
            .unwrap();
        // Capture 2: offline the whole time, stopped cleanly.
        let mut sp = DiskSpool::open(cfg.clone()).unwrap();
        for i in 10..15 {
            sp.push(e(i)).unwrap();
        }
        sp.flush().unwrap();
        drop(sp);
        // Capture 3 starts and must still see all of capture 2.
        let mut sp = DiskSpool::open(cfg).unwrap();
        let mut got = vec![];
        while let Some(x) = sp.peek_oldest().unwrap().cloned() {
            got.push(x.msg_id);
            sp.ack_oldest().unwrap();
        }
        assert_eq!(got, ["w:10", "w:11", "w:12", "w:13", "w:14"]);
    }
}
