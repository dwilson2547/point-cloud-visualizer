//! `cam.pbseq`: the durable archive of camera frames for one capture, beside `rig.pbseq`.
//!
//! Length-delimited `CamFrame` records, appended in arrival order. Frames are deduplicated by
//! `(cam_id, stream, frame_seq)`, a torn tail is truncated on open, and `CAM_COMPLETE.json` is
//! written once every stream named in `CaptureStop.cam_streams` holds frames `0..frame_count`
//! exactly once. The camera lane drains separately from the lidar lane, so this certificate is
//! independent of `COMPLETE.json`.

use std::collections::{BTreeMap, BTreeSet};
use std::fs::{self, File, OpenOptions};
use std::io::{BufReader, BufWriter, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use chrono::Utc;
use pcv_proto::v2::{CamFrame, CamStreamFinal};
use pcv_proto::{read_raw_frame, write_length_delimited};
use prost::Message;
use serde::Serialize;

pub const CAM_PBSEQ: &str = "cam.pbseq";
pub const CAM_COMPLETE: &str = "CAM_COMPLETE.json";

/// `(cam_id, stream)`.
pub type StreamKey = (String, i32);

#[derive(Debug, Serialize)]
struct CamStreamSummary {
    cam_id: String,
    stream: i32,
    frames: u64,
    capture_drops: u64,
    first_mono_us: u64,
    last_mono_us: u64,
}

#[derive(Debug, Serialize)]
struct CamCompleteMarker {
    capture_id: String,
    completed_utc: String,
    verified_contiguous: bool,
    streams: Vec<CamStreamSummary>,
    pbseq_bytes: u64,
}

#[derive(Default)]
struct StreamState {
    seen: BTreeSet<u64>,
    first_mono_us: u64,
    last_mono_us: u64,
}

impl StreamState {
    fn note(&mut self, frame_seq: u64, mono_us: u64) -> bool {
        if !self.seen.insert(frame_seq) {
            return false;
        }
        if self.seen.len() == 1 || mono_us < self.first_mono_us {
            self.first_mono_us = mono_us;
        }
        self.last_mono_us = self.last_mono_us.max(mono_us);
        true
    }
}

/// Generic over the ack token so tests can run without a JetStream message.
pub struct CamWriter<A> {
    capture_id: String,
    dir: PathBuf,
    writer: BufWriter<File>,
    last_fsync: Instant,
    synced_len: u64,
    streams: BTreeMap<StreamKey, StreamState>,
    duplicate_records: u64,
    expected: Option<Vec<CamStreamFinal>>,
    complete_written: bool,
    pending_acks: Vec<A>,
}

impl<A> CamWriter<A> {
    pub fn open(recordings_dir: &Path, capture_id: &str) -> Result<Self> {
        let dir = recordings_dir.join(capture_id);
        fs::create_dir_all(&dir).with_context(|| format!("creating capture dir {}", dir.display()))?;
        let path = dir.join(CAM_PBSEQ);
        let mut file = OpenOptions::new()
            .create(true)
            .read(true)
            .write(true)
            .open(&path)
            .with_context(|| format!("opening {}", path.display()))?;

        let mut streams: BTreeMap<StreamKey, StreamState> = BTreeMap::new();
        let mut duplicate_records = 0u64;
        let file_len = file.metadata()?.len();
        let mut valid_end = 0u64;
        if file_len > 0 {
            let mut reader = BufReader::with_capacity(1024 * 1024, &file);
            loop {
                let bytes = match read_raw_frame(&mut reader) {
                    Ok(None) => break,
                    Ok(Some(b)) => b,
                    Err(e) => {
                        tracing::warn!(capture_id, valid_end, file_len, "truncating torn tail in cam.pbseq: {e}");
                        break;
                    }
                };
                match CamFrame::decode(bytes.as_slice()) {
                    Ok(f) => {
                        valid_end += 4 + bytes.len() as u64;
                        let st = streams.entry((f.cam_id, f.stream)).or_default();
                        if !st.note(f.frame_seq, f.mono_us) {
                            duplicate_records += 1;
                        }
                    }
                    Err(e) => {
                        tracing::warn!(capture_id, valid_end, file_len, "truncating corrupt protobuf tail in cam.pbseq: {e}");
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
                capture_id,
                recovered_frames = streams.values().map(|s| s.seen.len()).sum::<usize>(),
                valid_end,
                "recovered existing cam.pbseq state on open"
            );
        }

        let complete_written = dir.join(CAM_COMPLETE).exists();
        Ok(Self {
            capture_id: capture_id.to_string(),
            dir,
            writer: BufWriter::with_capacity(1024 * 1024, file),
            last_fsync: Instant::now(),
            synced_len: valid_end,
            streams,
            duplicate_records,
            expected: None,
            complete_written,
            pending_acks: Vec::new(),
        })
    }

    pub fn has_pending_acks(&self) -> bool {
        !self.pending_acks.is_empty()
    }

    pub fn fsync_due(&self, interval: Duration) -> bool {
        self.last_fsync.elapsed() >= interval
    }

    pub fn frames_archived(&self) -> u64 {
        self.streams.values().map(|s| s.seen.len() as u64).sum()
    }

    /// Append one frame. Returns the ack tokens that are now safe to acknowledge: a frame's
    /// token is released only after the fsync that covers it. A duplicate is not written and
    /// its token is released at once.
    pub fn append(&mut self, frame: &CamFrame, fsync_interval: Duration, ack: Option<A>) -> Result<Vec<A>> {
        let key = (frame.cam_id.clone(), frame.stream);
        if self.streams.get(&key).is_some_and(|s| s.seen.contains(&frame.frame_seq)) {
            let mut acks = self.maybe_finalize()?;
            acks.extend(ack);
            return Ok(acks);
        }

        // On failure the caller must `abandon` this writer: the buffer may hold part of this
        // record and whole earlier ones, and only a reopen can say what is really on disk.
        write_length_delimited(&mut self.writer, frame)?;
        self.streams.entry(key).or_default().note(frame.frame_seq, frame.mono_us);
        self.pending_acks.extend(ack);

        let mut acks = Vec::new();
        if self.fsync_due(fsync_interval) {
            acks.extend(self.flush_and_sync()?);
        }
        acks.extend(self.maybe_finalize()?);
        Ok(acks)
    }

    pub fn flush_and_sync(&mut self) -> Result<Vec<A>> {
        self.writer.flush()?;
        self.writer.get_ref().sync_data()?;
        self.synced_len = self.writer.get_ref().metadata()?.len();
        self.last_fsync = Instant::now();
        Ok(std::mem::take(&mut self.pending_acks))
    }

    /// Give up on this writer after a failed write or sync. Cuts the file back to the last
    /// length known to be synced and discards the buffer and every unreleased ack token, so
    /// the broker redelivers those frames and a fresh `open` rebuilds state from the file.
    pub fn abandon(self) {
        let synced_len = self.synced_len;
        let (file, _unwritten) = self.writer.into_parts();
        if let Err(e) = file.set_len(synced_len).and_then(|_| file.sync_data()) {
            tracing::error!(capture_id = %self.capture_id, "could not cut cam.pbseq back to {synced_len} bytes: {e}");
        }
    }

    /// Record what `CaptureStop` says the camera lane published, then certify if it is all here.
    pub fn set_expected(&mut self, expected: Vec<CamStreamFinal>) -> Result<Vec<A>> {
        self.expected = Some(expected);
        self.maybe_finalize()
    }

    fn maybe_finalize(&mut self) -> Result<Vec<A>> {
        if self.complete_written {
            return Ok(Vec::new());
        }
        let Some(expected) = self.expected.as_ref() else {
            return Ok(Vec::new());
        };
        let mut summaries = Vec::with_capacity(expected.len());
        for e in expected {
            let empty = StreamState::default();
            let st = self.streams.get(&(e.cam_id.clone(), e.stream)).unwrap_or(&empty);
            let contiguous = st.seen.len() as u64 == e.frame_count
                && (e.frame_count == 0
                    || (st.seen.first().copied() == Some(0) && st.seen.last().copied() == Some(e.frame_count - 1)));
            if !contiguous {
                return Ok(Vec::new());
            }
            summaries.push(CamStreamSummary {
                cam_id: e.cam_id.clone(),
                stream: e.stream,
                frames: e.frame_count,
                capture_drops: e.capture_drops,
                first_mono_us: st.first_mono_us,
                last_mono_us: st.last_mono_us,
            });
        }
        // A stream that is on disk but that the forwarder did not declare is not certified.
        let declared: BTreeSet<StreamKey> = expected.iter().map(|e| (e.cam_id.clone(), e.stream)).collect();
        if let Some(extra) = self.streams.keys().find(|k| !declared.contains(*k)) {
            tracing::error!(capture_id = %self.capture_id, cam_id = %extra.0, stream = extra.1,
                "refusing to certify CAM_COMPLETE.json: cam.pbseq holds a stream CaptureStop did not declare");
            return Ok(Vec::new());
        }
        if self.duplicate_records > 0 {
            tracing::error!(capture_id = %self.capture_id, duplicate_records = self.duplicate_records,
                "refusing to certify CAM_COMPLETE.json: cam.pbseq contains duplicate frame records");
            return Ok(Vec::new());
        }

        let acks = self.flush_and_sync()?;
        let pbseq_bytes = fs::metadata(self.dir.join(CAM_PBSEQ)).map(|m| m.len()).unwrap_or(0);
        let marker = CamCompleteMarker {
            capture_id: self.capture_id.clone(),
            completed_utc: Utc::now().to_rfc3339(),
            verified_contiguous: true,
            streams: summaries,
            pbseq_bytes,
        };
        let tmp = self.dir.join(".CAM_COMPLETE.json.tmp");
        fs::write(&tmp, serde_json::to_vec_pretty(&marker)?)?;
        fs::rename(&tmp, self.dir.join(CAM_COMPLETE))?;
        self.complete_written = true;
        tracing::info!(capture_id = %self.capture_id, frames = self.frames_archived(), pbseq_bytes,
            "camera frames verified contiguous and CAM_COMPLETE.json written");
        Ok(acks)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bytes::Bytes;
    use pcv_proto::v2::{CamEncoding, CamStream};
    use pcv_proto::read_length_delimited;

    const LONG: Duration = Duration::from_secs(3600);

    fn frame(stream: CamStream, seq: u64) -> CamFrame {
        CamFrame {
            capture_id: "walk-cam".into(),
            cam_id: "d435i".into(),
            stream: stream as i32,
            frame_seq: seq,
            mono_us: 1_000_000 + seq * 200_000,
            exposure_us: 4000,
            width: 1920,
            height: 1080,
            encoding: CamEncoding::Jpeg as i32,
            payload: Bytes::from(vec![seq as u8; 5000]),
        }
    }

    fn finals(color: u64, depth: u64) -> Vec<CamStreamFinal> {
        vec![
            CamStreamFinal { cam_id: "d435i".into(), stream: CamStream::Color as i32, frame_count: color, capture_drops: 0 },
            CamStreamFinal { cam_id: "d435i".into(), stream: CamStream::Depth as i32, frame_count: depth, capture_drops: 0 },
        ]
    }

    fn read_all(dir: &Path) -> Vec<CamFrame> {
        let mut r = BufReader::new(File::open(dir.join("walk-cam").join(CAM_PBSEQ)).unwrap());
        let mut out = Vec::new();
        while let Some(f) = read_length_delimited::<CamFrame, _>(&mut r).unwrap() {
            out.push(f);
        }
        out
    }

    #[test]
    fn acks_are_released_only_after_fsync_and_duplicates_are_not_written() {
        let tmp = tempfile::tempdir().unwrap();
        let mut w: CamWriter<u32> = CamWriter::open(tmp.path(), "walk-cam").unwrap();
        assert!(w.append(&frame(CamStream::Color, 0), LONG, Some(10)).unwrap().is_empty());
        assert!(w.append(&frame(CamStream::Depth, 0), LONG, Some(11)).unwrap().is_empty());
        // Same seq on the same stream again: not written, token released immediately.
        assert_eq!(w.append(&frame(CamStream::Color, 0), LONG, Some(12)).unwrap(), vec![12]);
        assert_eq!(w.flush_and_sync().unwrap(), vec![10, 11]);
        let frames = read_all(tmp.path());
        assert_eq!(frames.len(), 2);
        assert_eq!(frames[0], frame(CamStream::Color, 0));
        assert_eq!(frames[1], frame(CamStream::Depth, 0));
    }

    #[test]
    fn restart_truncates_torn_tail_and_keeps_dedupe_state() {
        let tmp = tempfile::tempdir().unwrap();
        {
            let mut w: CamWriter<u32> = CamWriter::open(tmp.path(), "walk-cam").unwrap();
            for s in 0..3 {
                w.append(&frame(CamStream::Color, s), LONG, None).unwrap();
            }
            w.flush_and_sync().unwrap();
        }
        let path = tmp.path().join("walk-cam").join(CAM_PBSEQ);
        let good_len = fs::metadata(&path).unwrap().len();
        // A crash mid-record: a length prefix promising more bytes than follow.
        let mut f = OpenOptions::new().append(true).open(&path).unwrap();
        f.write_all(&5000u32.to_le_bytes()).unwrap();
        f.write_all(&[0xEE; 100]).unwrap();
        drop(f);

        let mut w: CamWriter<u32> = CamWriter::open(tmp.path(), "walk-cam").unwrap();
        assert_eq!(fs::metadata(&path).unwrap().len(), good_len);
        assert_eq!(w.frames_archived(), 3);
        assert_eq!(w.append(&frame(CamStream::Color, 1), LONG, Some(1)).unwrap(), vec![1]);
        w.append(&frame(CamStream::Color, 3), LONG, None).unwrap();
        w.flush_and_sync().unwrap();
        let seqs: Vec<u64> = read_all(tmp.path()).iter().map(|f| f.frame_seq).collect();
        assert_eq!(seqs, vec![0, 1, 2, 3]);
    }

    #[test]
    fn abandon_drops_unsynced_frames_so_redelivery_writes_them_again() {
        let tmp = tempfile::tempdir().unwrap();
        let mut w: CamWriter<u32> = CamWriter::open(tmp.path(), "walk-cam").unwrap();
        w.append(&frame(CamStream::Color, 0), LONG, Some(1)).unwrap();
        assert_eq!(w.flush_and_sync().unwrap(), vec![1]);
        // Frame 1 is buffered, its token unreleased, when a later write fails.
        assert!(w.append(&frame(CamStream::Color, 1), LONG, Some(2)).unwrap().is_empty());
        w.abandon();
        let mut w: CamWriter<u32> = CamWriter::open(tmp.path(), "walk-cam").unwrap();
        assert_eq!(w.frames_archived(), 1);
        // Redelivered frame 1 is new to the reopened writer, not a duplicate.
        assert!(w.append(&frame(CamStream::Color, 1), LONG, Some(2)).unwrap().is_empty());
        assert_eq!(w.flush_and_sync().unwrap(), vec![2]);
        let seqs: Vec<u64> = read_all(tmp.path()).iter().map(|f| f.frame_seq).collect();
        assert_eq!(seqs, vec![0, 1]);
    }

    #[test]
    fn certifies_only_when_every_declared_stream_is_contiguous() {
        let tmp = tempfile::tempdir().unwrap();
        let marker = tmp.path().join("walk-cam").join(CAM_COMPLETE);
        let mut w: CamWriter<u32> = CamWriter::open(tmp.path(), "walk-cam").unwrap();
        w.append(&frame(CamStream::Color, 0), LONG, None).unwrap();
        w.append(&frame(CamStream::Color, 2), LONG, None).unwrap();
        w.append(&frame(CamStream::Depth, 0), LONG, None).unwrap();
        // Stop arrives while colour frame 1 is still in the forwarder's spool.
        w.set_expected(finals(3, 1)).unwrap();
        assert!(!marker.exists(), "a gap must not be certified");
        // The late frame arrives; its token is released by the certifying fsync.
        assert_eq!(w.append(&frame(CamStream::Color, 1), LONG, Some(7)).unwrap(), vec![7]);
        assert!(marker.exists());
        let json: serde_json::Value = serde_json::from_slice(&fs::read(&marker).unwrap()).unwrap();
        assert_eq!(json["streams"][0]["frames"], 3);
        assert_eq!(json["streams"][1]["frames"], 1);
        assert_eq!(json["streams"][0]["first_mono_us"], 1_000_000);
        assert_eq!(json["streams"][0]["last_mono_us"], 1_400_000);
    }

    #[test]
    fn too_many_frames_or_an_undeclared_stream_is_not_certified() {
        let tmp = tempfile::tempdir().unwrap();
        let marker = tmp.path().join("walk-cam").join(CAM_COMPLETE);
        let mut w: CamWriter<u32> = CamWriter::open(tmp.path(), "walk-cam").unwrap();
        for s in 0..3 {
            w.append(&frame(CamStream::Color, s), LONG, None).unwrap();
        }
        w.set_expected(finals(2, 0)).unwrap();
        assert!(!marker.exists(), "more frames than declared must not be certified");

        let tmp2 = tempfile::tempdir().unwrap();
        let marker2 = tmp2.path().join("walk-cam").join(CAM_COMPLETE);
        let mut w2: CamWriter<u32> = CamWriter::open(tmp2.path(), "walk-cam").unwrap();
        w2.append(&frame(CamStream::Color, 0), LONG, None).unwrap();
        w2.append(&frame(CamStream::Depth, 0), LONG, None).unwrap();
        w2.set_expected(vec![finals(1, 0).remove(0)]).unwrap();
        assert!(!marker2.exists(), "an undeclared stream must not be certified");
    }

    #[test]
    fn a_doubled_file_is_not_certified_after_restart() {
        let tmp = tempfile::tempdir().unwrap();
        {
            let mut w: CamWriter<u32> = CamWriter::open(tmp.path(), "walk-cam").unwrap();
            w.append(&frame(CamStream::Color, 0), LONG, None).unwrap();
            w.flush_and_sync().unwrap();
        }
        let path = tmp.path().join("walk-cam").join(CAM_PBSEQ);
        let bytes = fs::read(&path).unwrap();
        OpenOptions::new().append(true).open(&path).unwrap().write_all(&bytes).unwrap();
        let mut w: CamWriter<u32> = CamWriter::open(tmp.path(), "walk-cam").unwrap();
        w.set_expected(vec![finals(1, 0).remove(0)]).unwrap();
        assert!(!tmp.path().join("walk-cam").join(CAM_COMPLETE).exists());
    }
}
