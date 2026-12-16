# Sync-once IMU record framing forwards permanently misaligned garbage after the first BLE text line

**Date:** 2026-12-15  
**Component:** `src/vlp16-forwarder.ts` — IMU serial reader (replaced by `src/imu-framer.ts` — `ImuRecordFramer`)  
**Severity:** High — silently corrupted the IMU journal for an entire capture session (55% corrupt sidecar, deskew input unusable), with no error surfaced anywhere.

---

## Observed symptom

During the 2026-12-14 dual-room walk (`data/log/dual-room-walk1-2026-12-14-a.imu`), the BNO085 streamer on
the ESP32 demonstrably emitted 452 records/s with ~zero device-side drops (proven by its own status
records), yet the journal on the NUC received only ~57 valid records/s:

- 55% of the `.imu` sidecar bytes failed structural validation,
- 100+ "clock reset" resets appeared in the record stream,
- deskew from the journal as written was useless.

The journal itself is recoverable (2026-12-16): no bytes were lost, only the record boundaries, and
running the stored payloads through `ImuRecordFramer` returns 105,680 usable records.

The 10s live stream test (`/tmp/imu-live.bin`, 3935 records) was clean — 0 text bytes, all records
structurally valid — proving the device and the serial link were healthy and the corruption happened in
the host-side reader.

## Root cause

### The CDC port is a shared text+binary stream; the reader framed records exactly once

The IMU binary records (fixed 20 bytes) share the USB CDC port with text lines: the firmware's BLE
passthrough (`PCVEVT {"op":"pair",...}\r\n`), command replies (`PCVSRC=OK\r\n`), and boot noise. The
forwarder's IMU reader established the 20-byte record phase once at port open and then never validated
it again. The first text line shifted the byte phase; every subsequent byte was reinterpreted at the
wrong phase:

```
[record][record][PCVEVT {"op":"pair","status":"connected"}\r\n][record][record]...
                      ^ text insertion shifts record phase permanently
```

After that point the reader emitted permanently misaligned 20-byte "records" — structurally invalid
garbage (the 55% corrupt sidecar) with occasional accidental fragments that looked like clock resets.

### No in-band framing exists to recover passively

The record format has no magic prefix or per-record checksum in the framing sense (kind 1-3, flags,
seq, timestamp, 3 floats) — the only structural invariants are the kind/flags ranges, finite floats,
and seq monotonicity. Recovery therefore requires active re-synchronization by scanning byte phase
against those invariants, which the reader never did.

## Troubleshooting steps taken

1. **Compared device-side vs journal-side record rates** — status records inside the journal showed
   452 rec/s emitted with ~0 drops, while journal validation counted ~57 valid/s: ruled out the device
   and pointed at the host reader.

2. **Captured 10s of raw `/dev/ttyACM0` outside the forwarder** — 3935 records, 0 text bytes, all
   structurally valid at a fixed phase: ruled out the USB link, adapter, and firmware record stream
   itself; the corruption had to be path-dependent (forwarder running = BLE active = `PCVEVT` lines).

3. **Inspected walk1's corrupt region byte patterns** — found `PCVEVT` text embedded mid-record and a
   permanent phase shift immediately after: ruled in text-injection phase shift as the mechanism.

4. **Re-derived seq continuity from the clean live capture** — deltas were 1 (92%), but also 2-8 from
   the streamer's shared/drop-prone counter: ruled out strict `seq+1` as a validity invariant (the
   first framer implementation rejected ~8% of valid records and forced 158 needless resyncs).

## Fix

### `src/imu-framer.ts` (new) — `ImuRecordFramer`

Extracted record framing into a continuously-validated state machine:

- **sync from unknown phase**: scans all 20 byte phases, requiring two consecutive structurally valid
  records (kind 1-3, flags ≤ 3, finite floats) plus a plausible forward seq gap (1-16, wrap-aware);
- **validate-while-forwarding**: every record is validated before forwarding; on the first invalid
  record the framer drops back into resync instead of forwarding garbage;
- **slide-don't-drop resync**: when no phase matches in the current window, the scan slides forward
  by one record span (20 bytes) and rescans. The first implementation kept only a 20-byte tail,
  which ate 200 bytes of valid records in one shot after a 47-byte text line — caught by the unit
  test `recovers from a text line inserted mid-stream`;
- **gap-tolerant seq continuity**: accepts forward seq deltas 1-16 (wrap-aware), matching the
  measured live-stream delta distribution instead of strict +1.

```typescript
// slide-don't-drop: keep scanning the buffer instead of discarding to the tail
this.remainder = this.remainder.subarray(IMU_RECORD_BYTES);
```

### `src/vlp16-forwarder.ts` — IMU reader rewired

The inline sync-once framing was replaced with `ImuRecordFramer`; the forwarder now feeds raw serial
chunks in and forwards only aligned, validated record blocks to the journal.

### Verification

Against the real 10s live capture (3935 records) fed in 512-byte serial chunks, with six
`PCVEVT`/`PCVSRC`/boot-noise text lines spliced in at arbitrary record boundaries:

- pristine stream: 3935/3935 records, 1 sync (initial only),
- text-spliced stream: 3935/3935 records, 7 syncs (initial + one per text line), output
  **byte-identical** to the pristine run — text insertion now costs zero records,
- 4 unit tests in `test/imu-framer.test.ts` cover phase sync, mid-stream text recovery, seq-gap
  forwarding, and repeated alternating-text resync; full suite 65 pass / 0 fail.

## Follow-up (2026-12-16): resync read past short buffers

`resync` tried all 20 phases as soon as 40 bytes were buffered, but judging phase *p* takes *p* + 40
bytes. An unsynced buffer of 40–58 bytes could therefore read past its end and throw
`ERR_OUT_OF_RANGE`, which nothing in the forwarder catches: a live capture would have ended. Found by
re-framing walk 1. `resync` now keeps the bytes and waits when a phase cannot be judged yet. The test
`resync waits for more bytes instead of reading past a short buffer` runs every phase against seven
chunk sizes.

## Follow-up (2026-12-16): records cut short passed validation

13 times in walk 1 a record is missing its last 12 bytes and the next record follows directly. The next
header then sits where the floats belong. Those bytes are finite floats, so the record passed, with
values such as 2.7e31 m/s² or 32.5 rad/s. One such accelerometer sample swamps the gravity filter
(1.5 s time constant) for over a minute; one such gyro sample adds about 9° to a spin.

`ImuRecordFramer` now rejects a record whose floats begin with a header that continues its sequence
number and clock, then resyncs onto that header, so only the cut record is lost. Test: `drops a record
that was cut short and keeps the one after it`. Where the 12 bytes go missing (firmware, USB or reader)
is not known.

## Files changed

- `src/imu-framer.ts` (new) — `ImuRecordFramer` (`resync`, `push`, `seqGapAcceptable`)
- `src/vlp16-forwarder.ts` — IMU serial reader rewired to `ImuRecordFramer`
- `test/imu-framer.test.ts` (new) — 4 regression tests incl. real-data-derived seq-gap case
