# Review of the v2 pipeline (Claude's notes)

**Written:** 2026-12-24, by Claude, for a second opinion from another model.
**Reviewed:** `docs/DESIGN-V2.md` and the code at `0ac2772`, plus the logs and archives on `5070n1` and `3040tc-1`.
**Changed:** nothing in the code or on the machines. Tests ran on scratch copies.

Do not take these notes on trust. Claude has been wrong on this project before, and two points in its first summary of this
review were wrong too (see "Corrections"). Each finding gives the code location and a way to check it, and is labelled:

- **Reproduced**: a test or a stored file shows it.
- **From the code**: read, not run. It could be wrong.
- **Hypothesis**: a possible explanation, not settled.

## Verdict

The architecture is right and should stay: one forwarder, one capture, one mapper, an established broker, and the raw
stream as the only source of truth. The problems are in the implementation and in what has been tested. It should not be
trusted with a walk that matters until findings 1 and 2 are fixed and the phase 0 gate has passed on the real rig.

| # | Finding | Status |
|---|---|---|
| 1 | The spool loses new data after a torn write | Reproduced |
| 2 | An archive can hold a walk twice and be marked contiguous | Reproduced |
| 3 | Mapping at 0.25 m, the deployed setting, is unstable on the gate walk | Reproduced, one walk |
| 4 | The importer keeps v1's shuffled packets shuffled | Reproduced |
| 5 | The 3040's UDP buffer is 416 KB, not 8 MB | Measured |
| 6 | Archiver acks before data is on disk | From the code |
| 7 | Dropped frames are not reported in the archive | From the code |
| 8 | No IMU means no map and no warning | From the code |
| 9 | A late mapper restart can fuse scans twice | From the code |
| 10 | No SSD means no capture | From the code |

## What works

- **The mapper keeps up at 0.25 m.** `walk-p2-gate`, a 155 s walk replayed at 1x on the 5070, finished mapping 0.04 s after
  its archive was complete (03:37:07 UTC, 2026-12-24, journal).
- **Killing the mapper mid-walk lost no scans in the logged test.** `walk-p1-crash` and the undisturbed `walk-p1-steady` both
  ended with 338 batches and 345 scans.
- **At 0.10 m with 2 threads, v2 maps as well as v1** on the gate walk (table in finding 3).
- `cargo test --locked --workspace` passed. There are few tests, and none covers findings 1 or 2.

## Reproduced or measured

### 1. The spool loses new data after a torn write

`crates/pcv-spool/src/lib.rs:209-216`: `DiskSpool::open` goes on writing to the last segment without checking that it ends on
a whole record. If a power cut left half a record there, the next capture is appended behind it. The reader then takes the
start of the new data as the rest of the old record and loses its place. At `:346-349` it treats that as a torn tail and
deletes the segment, with everything behind the tear.

Test: spool 3 records, cut 90,000 bytes off the file, reopen, spool 3 more, then read everything back.

- Records 0 and 1 came back intact.
- Record 2 came back as valid, with a corrupt payload.
- Records 10, 11 and 12, the whole new capture, were gone.

The only sign is a `truncating torn tail` warning in the log. From the code: if the misread bytes fail the header checks
instead, `:351` returns an error, which ends the forwarder, and the next start reads from the same place.

**Not shown:** a real power cut. The test cuts the file by hand.

**Fix:** scan the last segment on open and cut it back to the last whole record. Give each record a checksum, start a new
segment on every open, and never delete a segment that could not be read to its end.

<details><summary>Test, for the <code>tests</code> module of <code>pcv-spool</code></summary>

```rust
#[test]
fn review_power_cut_then_next_capture() {
    let tmp = tempfile::tempdir().unwrap();
    let cfg = SpoolConfig { dir: tmp.path().to_path_buf(), ..Default::default() };
    let e = |i: u32| SpoolEntry {
        subject: "rig.w.batch".into(),
        msg_id: format!("w:{i}"),
        payload: Bytes::from(vec![7u8; 180_000]),
    };
    let mut sp = DiskSpool::open(cfg.clone()).unwrap();
    for i in 0..3 { sp.push(e(i)).unwrap(); }
    sp.flush().unwrap();
    drop(sp);
    // Power cut: the last record is only half on disk.
    let seg = segment_path(tmp.path(), 0);
    let len = fs::metadata(&seg).unwrap().len();
    OpenOptions::new().write(true).open(&seg).unwrap().set_len(len - 90_000).unwrap();
    // The next capture starts, still offline.
    let mut sp = DiskSpool::open(cfg).unwrap();
    for i in 10..13 { sp.push(e(i)).unwrap(); }
    sp.flush().unwrap();
    for _ in 0..8 {
        match sp.peek_oldest() {
            Ok(Some(x)) => println!("{} payload_ok={}", x.msg_id, x.payload.iter().all(|b| *b == 7)),
            Ok(None) => { println!("empty"); break; }
            Err(e) => { println!("error {e}"); break; }
        }
        sp.ack_oldest().unwrap();
    }
}
```

Run with `cargo test -p pcv-spool review_power_cut -- --nocapture`.
</details>

### 2. An archive can hold a walk twice and be marked contiguous

`crates/pcv-archiver/src/main.rs:73-83` opens `rig.pbseq` in append mode with an empty `seen_seqs`. The duplicate check and
the contiguity check (`:118-124`) only know what this process has seen, not what is already in the file.

Batches counted in the files on the 5070. All four say `verified_contiguous: true`:

| Archive | Batches in the file | Distinct | `total_batches` |
|---|---|---|---|
| `walk-2026-12-20-221715` | 5,014 | 2,507 | 2,507 |
| `walk-2026-12-23-112457` | 2,750 | 1,375 | 1,375 |
| `walk-p1-crash` | 676 | 338 | 338 |
| `walk-p1-steady` | 676 | 338 | 338 |

The other five archives there are clean. In all four cases the journal shows the archiver restarting and then the same
capture completing a second time. Replaying the doubled `112457` maps 3,096 scans instead of 1,548.

**Scope:** this needs the same capture to be published again after an archiver restart. A normal live walk does not do that.

**Fix:** on open, read the file back, rebuild `seen_seqs` and the counters, and cut off a torn tail. Compute the marker from
the file on disk, not from memory.

### 3. Mapping at 0.25 m is unstable on the gate walk

The phase 1 gate asks for a return error of at most 0.05 m on `walk-2026-12-23-112457` at 0.25 m.

The method follows `clients/rko-lio/pcv_rko_lio/compare.py`: matching the last 20 parked scans directly onto the first 20 gives
the true end, 0.078 m from the start (69% of points fit). The return error is how far each run's end lies from that. The IMU
offset recorded for this walk is 75,027 us; the other columns shift it by a few milliseconds.

| Return error | 65,027 | 70,027 | **75,027** | 80,027 | 85,027 |
|---|---|---|---|---|---|
| v2, 0.25 m, 1 thread | 0.239 m | 0.008 m | **0.234 m** | 0.192 m | 0.008 m |
| v2, 0.10 m, 2 threads | | 0.013 m | **0.015 m** | 0.015 m | |
| v1, 0.25 m | | | **0.011 m** | | |
| v1, 0.10 m | | | **0.014 m** | | |

At 0.25 m the result jumps between good and bad with a 5 ms change. At 0.10 m it does not. v2 misses the gate at the setting
it runs with (`deploy/v2/pcv-mapper.service`) and would pass at 0.10 m. The changelog does not mention the miss.

- These runs were made on a laptop from the archived data. The 5070's own `pcv-mapper` binary, run on the laptop, gave 0.200 m
  where my build gave 0.234 m.
- **Not shown:** that v2 is worse than v1 at 0.25 m. v1 was run with one offset only and may be just as unstable.
- **Not shown:** that this holds on other walks, or that the 5070 keeps up at 0.10 m on a full walk. The design lists the
  second as unverified too.

**Suggestion:** use 0.10 m with 2 threads, after timing a full walk on the 5070. The broker holds the backlog if it lags.

### 4. The importer keeps v1's shuffled packets shuffled

`crates/pcv-mapper/src/v1_raw.rs:120` sorts by arrival time only. The old forwarder recorded some of lidar B's packets in the
wrong order; v1 repairs that on reading (`src/sensor-order.ts`).

In the imported `112457`, sorting lidar B by its own clock moves 3,904 of 117,031 packets. Afterwards no gap is longer than
24 ms and nothing repeats, so the packets are shuffled, not lost.

| `112457` at 0.25 m, 5070's binary | As imported | Lidar B in order |
|---|---|---|
| Scans merged from both lidars | 1,493 | 1,504 |
| "No Imu measurements" warnings | 10 | 0 |
| Largest distance from v1's 0.10 m path | 0.67 m, at scan 619 | 0.44 m, at scan 893 |
| Return error | 0.200 m | 0.205 m |

So the shuffle damages the map around scan 619, but it does **not** cause the return error in finding 3.

**Scope:** old recordings only. The v2 forwarder is meant to keep packets in order.

### 5. The 3040's UDP buffer is 416 KB, not 8 MB

The forwarder logged `rcvbuf_bytes=425984`, `net.core.rmem_max` was 212992, and `/etc/sysctl.d/60-pcv-udp-buffer.conf` was
missing. `edge/pcv-edge-ctl/install.sh:36` writes that file, so the script was not run after the change. The design's failure
table relies on 8 MB. Measured earlier in this review. (Corrected 2026-12-24: this
said the 3040 was offline when the notes were written. It was online; see `claude_review_2.md`.)

**Fix:** run the install script, and have the forwarder warn loudly when it gets less than it asked for.

## From the code, not reproduced

### 6. The archiver acks before data is on disk

`crates/pcv-archiver/src/main.rs:337-338` acks once a batch is in a 256 KB buffer. The fsync comes up to 500 ms later or with the
next batch (`:95-100`). A power cut can lose batches that the broker will not send to the archiver again. The stream still has
them until its size limit removes them, but nothing goes back for them. After a restart mid-capture `seen_seqs` is also empty,
so `COMPLETE.json` is never written.

**Fix:** ack only after the fsync, in groups, together with the fix for finding 2.

### 7. Dropped frames are not reported in the archive

`crates/pcv-edge-forwarder/src/sensors.rs:82` drops a frame when the 16,384-slot queue is full. The count goes to the log
(`main.rs:281`) but not into `CaptureStop`, so such a capture would still be marked contiguous.

It takes a long stall. The queue holds about 9 s at the full rate, and one drain round can block for nearly 8 s (16 entries,
each just under the 500 ms ack timeout). An ordinary Wi-Fi drop should not cause it, because the breaker opens and new
batches go to the spool. The main point is that a loss would be hidden.

**Fix:** publish in a separate task from the one that empties the queue and writes the spool, and put the drop count in
`CaptureStop` and `COMPLETE.json`.

### 8. No IMU means no map and no warning

`crates/pcv-mapper/src/pipeline.rs:181-183` and `:205-207`: without IMU data the clock offset is never solved, the odometry is
never started, and scans pile up in memory. The `IMU_MISSING` warning is further down (`:223`) and is never reached.
`edge/pcv-edge-ctl/pcv-capture.sh:32` also passes `--skip-sensor-check`, so nothing complains at the start.

**Fix:** show missing sensors on the phone at start, and warn in the mapper before the offset check.

### 9. A late mapper restart can fuse scans twice

A restarted mapper replays from batch 0 and relies on the broker to drop scans it already published
(`crates/pcv-mapper/src/main.rs:456-458`). The broker remembers message ids for 600 s (`:202`), and `pcv-scene-server` does not
check `spin_seq` itself. Scans older than 10 minutes would be fused again.

The scene server also acks each scan before the next checkpoint (`crates/pcv-scene-server/src/main.rs:322`, `:363-386`), so a
crash can lose the scans fused since the last one.

**Fix:** store the last fused `spin_seq` with the checkpoint, skip anything at or below it, and ack after the checkpoint.

### 10. No SSD means no capture

`crates/pcv-edge-forwarder/src/main.rs:91-97` exits if the spool cannot be opened, and spool errors later on end it too. The
design's failure table says it streams live and reports a degraded state.

### Smaller points

- If the forwarder stops while offline, it drains for 5 s (`main.rs:350`). The rest waits until the next capture starts.
- `CaptureStart` always says calibration `plain` with empty extrinsics (`main.rs:183-184`), so a recording does not carry its
  calibration.
- The v1 TypeScript pipeline is still in `src/`. The design removes it at cutover.
- `TODO.md` still says the pipeline is on hold and NATS is not installed.
- `DESIGN-V2.md` lines 47 and 272 contain network interface names with MAC addresses in them, and this repository is public.

## Gates without evidence

- **Phase 0** asks for a real 3-minute capture with a 30 s Wi-Fi drop. I found no log or note of one, and the design still lists
  the dropout test as unverified.
- **No real walk through v2 was found.** The archives on the 5070 are replays of older walks. One capture came from the 3040,
  `walk-2026-12-23-234352`: 18 s, exactly 3,750 packets from each lidar, about a third of the normal rate. *Hypothesis:* generated
  test data. The recording is gone, so I could not check.
- **Phase 3**, the cutover, was done with these open. "Verified against real walks" in the changelog refers to replays.

If these tests were run and just not written down, their results would settle this.

## Corrections to Claude's first summary

- It compared 0.30 m (v2) with 0.09 m (v1) as distance from the start and held that against the 0.05 m limit. The limit is on return
  error. The right figures are 0.234 m and 0.011 m; the gate is still missed.
- It blamed that on the shuffled packets. The test in finding 4 shows they are not the cause.
- It said the spool loss gave no error. There is a warning in the log.

## Suggested order

1. Findings 1, 2 and 6 together, with tests that cut files short and restart the archiver mid-capture.
2. Findings 5, 7, 8 and 10.
3. The phase 0 gate on the real rig: 3 minutes, both lidars and the IMU, 30 s without Wi-Fi.
4. Voxel size: time 0.10 m on the 5070 and repeat finding 3 on a second walk.
5. Finding 9, then finding 4 if old recordings still matter.
6. Remove v1 once the gate has passed.

## Questions for the reviewer

1. Is finding 1 right, and is there any reason to keep appending to an old segment?
2. Was the phase 0 gate ever run? On which capture?
3. Why 0.25 m with 1 thread, given finding 3?
4. Can finding 7 really not happen in an ordinary Wi-Fi drop, or is there a case missing here?
5. What did this review miss?
