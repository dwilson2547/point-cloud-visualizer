# Second review of the v2 pipeline (Claude's notes)

**Written:** 2026-12-24, by Claude, after the fixes in `0d6853f` and the timeline work in `ea565dc`.
**Reviewed:** the code at `ea565dc`, the running services on `5070n1`, and the installed files on `3040tc-1`.
**Changed:** nothing in the code or on the machines. Tests ran on scratch copies.

This follows `claude_analysis.md`. Check it, do not trust it: parts of the first review were wrong, and so was one of its
recommendations (finding 2 below). **Reproduced** means a test or live data shows it.

## Verdict

Better than this morning, not finished. The original spool and archive bugs are fixed. Four problems remain, all reproduced.
Findings 2 to 4 should be fixed before the first real walk.

| # | Finding | Effect |
|---|---|---|
| 1 | The maps being served are still the 0.25 m ones | Wrong map on screen |
| 2 | A scene server crash leaves a permanent hole in the map | Map only; the raw recording is safe |
| 3 | A stale spool cursor can delete a whole offline capture | Raw data lost |
| 4 | One failed write can give a "verified" archive with a batch missing | Raw data missing from the archive, unnoticed |

## 1. The maps being served are still the 0.25 m ones

The trajectory served for `walk-2026-12-23-112457` ends at (-0.300, 0.013, 0.005), 0.300 m from its start. That is the end of the
0.25 m run in the first review. The 0.10 m runs end at about (-0.075, 0.045, 0.001).

- **`112457` was never mapped at 0.10 m.** The restarted mapper counted it as completed and skipped it
  (`crates/pcv-mapper/src/main.rs:243`, `:473`).
- **`walk-2026-12-20-221715` was mapped at 0.10 m, from 16:37 to 16:39 UTC, but none of it was stored.** The last message in
  `RIG_PLACED` is from 16:35:57, and its 6,777 messages are fully accounted for by the earlier 0.25 m runs.
  *Likely cause:* a message id is only capture and scan number (`crates/pcv-proto/src/lib.rs:32`), and the same ids had been
  published minutes before, inside the broker's 600 s window (`main.rs:202`).
- **Stored scans would not have helped either.** The scene server skips scan numbers it already has for that walk
  (`crates/pcv-voxelstore/src/store.rs:592-605`).

So no new mapping run of a known walk can replace its map.

**Check:** `GET /sessions/<walk>/trajectory` on the scene server, and the stream's last timestamp from the NATS monitor.

**Fix:** give every mapping run its own id, carry it in the message id and in `PlacedCloud`, and let a newer run replace the older map.

## 2. A scene server crash leaves a permanent hole in the map

Test: the release build of `pcv-scene-server` against a local `nats-server` 2.15.4, 500 scans at 10 per second. `kill -9` after about
27 s, restart 2 s later, then wait past the 60 s redelivery time.

| Run | Published | In the map | Missing |
|---|---|---|---|
| Undisturbed | 500 | 500 | 0 |
| Killed once | 500 | 421 | 79 (188 to 266) |

After the restart the broker sends the new scans first. The scans that were fused but not yet saved come back 60 s later. By then the
last scan number is higher, so `store.rs:592-605` drops them as duplicates and `crates/pcv-scene-server/src/main.rs:401` acks them.

**The first review recommended this rule** ("skip anything at or below it"). That was wrong: it only works if scans arrive in order.

**Fix:** save the set of fused scan numbers with the checkpoint, not only the highest, and skip only those. Alternatively, on start,
rebuild from the stream beginning at the first scan that was not saved.

## 3. A stale spool cursor can delete a whole offline capture

`crates/pcv-spool/src/lib.rs:249-254`: when everything unread in the last segment is torn, `open` deletes the segment and sets the
read offset to 0, but only in memory. `cursor.json` keeps the old offset. New data goes into a segment with the same number. If nothing
is delivered before the next start, that start applies the old offset to the new file, lands in the middle of a record, calls it a torn
tail and deletes the segment.

It takes three steps: a power cut that tears a partly delivered spool, a capture that is offline throughout, then another start.

Test result: expected `w:10` to `w:14`, got nothing. Cursor on disk: `{"segment_id":0,"offset":360052}`.

**Fix:** save the cursor when it is reset, and never reuse a segment number. Before deleting a segment because of a bad offset, scan it
from the beginning.

<details><summary>Test, for the <code>tests</code> module of <code>pcv-spool</code></summary>

```rust
#[test]
fn stale_cursor_must_not_delete_the_next_capture() {
    let tmp = tempdir().unwrap();
    let cfg = SpoolConfig { dir: tmp.path().to_path_buf(), ..Default::default() };
    let e = |i: u32| SpoolEntry {
        subject: "rig.w.batch".into(),
        msg_id: format!("w:{i}"),
        payload: Bytes::from(vec![7u8; 180_000]),
    };
    // Capture 1: three spooled, two delivered, then a power cut tears the third.
    let mut sp = DiskSpool::open(cfg.clone()).unwrap();
    for i in 0..3 { sp.push(e(i)).unwrap(); }
    sp.flush().unwrap();
    for _ in 0..2 { sp.peek_oldest().unwrap(); sp.ack_oldest().unwrap(); }
    drop(sp);
    let seg = segment_path(tmp.path(), 0);
    let len = fs::metadata(&seg).unwrap().len();
    OpenOptions::new().write(true).open(&seg).unwrap().set_len(len - 90_000).unwrap();
    // Capture 2: offline the whole time, stopped cleanly.
    let mut sp = DiskSpool::open(cfg.clone()).unwrap();
    for i in 10..15 { sp.push(e(i)).unwrap(); }
    sp.flush().unwrap();
    drop(sp);
    // Capture 3 starts.
    let mut sp = DiskSpool::open(cfg).unwrap();
    let mut got = vec![];
    while let Some(x) = sp.peek_oldest().unwrap().cloned() {
        got.push(x.msg_id);
        sp.ack_oldest().unwrap();
    }
    assert_eq!(got, ["w:10", "w:11", "w:12", "w:13", "w:14"]);
}
```
</details>

## 4. One failed write can give a "verified" archive with a batch missing

`crates/pcv-archiver/src/main.rs:345` marks a batch as seen before `:365` writes it. If the write fails, the batch is not acked, which
is right. But when the broker sends it again it counts as a duplicate and is acked without being written.

Test: five batches, with the write of batch 2 failing once. Result: `total_batches: 5`, `verified_contiguous: true`, and batches 0, 1, 3
and 4 in the file. The failure was simulated with a read-only file, not a full disk.

**Fix:** mark a batch as seen only after it is written. After a failed write, cut the file back to the last whole record. Before writing
`COMPLETE.json`, count what is in the file.

<details><summary>Test, for the <code>tests</code> module of <code>pcv-archiver</code></summary>

```rust
#[test]
fn failed_write_must_not_be_certified() {
    let tmp = tempfile::tempdir().unwrap();
    let cid = "walk-err";
    let mut st = ArchiverState {
        recordings_dir: tmp.path().to_path_buf(),
        fsync_interval: Duration::from_millis(0),
        captures: HashMap::new(),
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
        // For batch 2 this is the redelivery.
        st.handle_batch(make_batch(cid, seq), None).unwrap();
    }
    let stop = CaptureStop { wall_stop_us: 1, final_seq: 4, udp_drops_a: 0, udp_drops_b: 0, channel_drops: 0 };
    st.handle_meta(
        CaptureMeta { capture_id: cid.into(), event: Some(capture_meta::Event::Stop(stop)) },
        None,
    )
    .unwrap();
    drop(st);
    let w = CaptureWriter::open(tmp.path(), cid).unwrap();
    assert_eq!(w.seen_seqs.len(), 5);
}
```
</details>

## Status of the first review's findings

| First review | Now |
|---|---|
| 1. Torn spool record | Fixed, with a test. Finding 3 above is a new case. |
| 2. Doubled archives | Fixed for new data, with a test. The four doubled archives are still doubled and still marked verified. |
| 3. 0.25 m unstable | The service runs 0.10 m with 2 threads. The maps have not caught up (finding 1). |
| 4. Shuffled v1 packets | Fixed in the importer, with a test. Not run on a real recording in this review. |
| 5. UDP buffer | Fixed on the 3040: the limit is 8 MB and kept in `/etc/sysctl.d`. |
| 6. Ack before fsync | Changed in the code. No crash test done. |
| 7. Hidden drops | Changed in the code: publishing has its own task, and drops are in `CaptureStop` and `COMPLETE.json`. |
| 8. No IMU | The mapper warns now. The capture script still skips the sensor check. |
| 9. Scans fused twice | Fixed for a late mapper restart, but the rule causes findings 1 and 2. |
| 10. No SSD | Changed in the code to stream live. Not tried on the 3040. |

All 20 tests in the workspace pass.

## Timeline

On the live server, the timeline for `112457` loaded 1,548 scans in 0.2 s, and scrubbing showed the partial map and path. Trim was not
tested, because it writes to the server.

- In timeline mode the "live frame" side of split view shows the path but no points. `applyVisibility` (`public/viewer.js:234-240`)
  hides everything on that side.
- The trim row in the status panel shows "seq start..end" when no trim is set.

## Smaller points

- `CHANGELOG.md` does not mention the fixes or the timeline. `TODO.md` still says NATS is not installed.
- The v1 pipeline is still in `src/`.
- Network interface names containing MAC addresses are gone from `DESIGN-V2.md`, but not from `docs/dual-vlp16-head.md`,
  `docs/wyse-3040-capture-host.md` and `scripts/velodyne-bringup.sh`. They also remain in the git history.

## Not proven yet

- **The new forwarder has not run as the capture service.** It was installed on the 3040 at 11:34 EST on 2026-12-24. The last capture in
  the service log is from 23:43 the evening before, with the old version.
- **No record found of a real walk through v2**, or of the phase 0 test: 3 minutes, both lidars and the IMU, 30 s without Wi-Fi.
- **0.10 m has not been timed on the 5070 during a live capture.** The 1.04x real time in `docs/notes` is from a recording.

## Suggested order

1. Findings 3 and 4, which can lose raw data.
2. Finding 2, with the kill test above as a regression test.
3. The phase 0 test on the real rig.
4. Finding 1, then map both walks again at 0.10 m.
5. Repair or re-import the four doubled archives.

## Corrections

- Claude said twice that the 3040 was offline, once in `claude_analysis.md`. It was online; Claude had used a host name that does not
  resolve. The line there is corrected.
- Claude told the user that 21 tests pass. It is 20.
