# Merged pre-pipeline triage (2026-12-15): framer test that lied, bursty journals, and the publisher's sequence space

**Status:** Resolved (merged dual replay: 296/298 fused spins, 298/298 batches stored, e2e regression green)

The end-state findings are recorded where they belong — the framer root cause in
[`2026_12_15_imu_framer_sync_once_text_corruption.md`](./2026_12_15_imu_framer_sync_once_text_corruption.md)
and the merged-pipeline traps in
[`../dual-vlp16-head.md`](../dual-vlp16-head.md) ("Merged-cloud pre-pipeline").
This doc captures the diagnostic path that led there, because two of the three
misdiagnoses below are easy to repeat.

## Symptoms & Root Causes

### 1. Framer test 1 "failed" while the framer was correct — the test's own expectation math was wrong
- **Symptom:** `record 0 byte-identical` failed on the phase-sync test; a standalone hex dump showed the emitted record was exactly `kind=2, seq=100, ts=1000` — record 0.
- **Cause:** the test computed the expected slice as `stream.subarray(3 + i*20, ...)`, treating the 3-byte garbage prefix as if it lived *inside* `stream`. The prefix was prepended in the `push()` call, so records start at `stream` offset 0 and the framer had synced at phase 3 correctly.
- **Lesson:** before debugging the code, hex-dump what was emitted against what was expected — a byte-exact comparison found the bug in the assertion, not the framer.

### 2. Framer resync: keep-the-tail eats whole bursts of clean records
- **Symptom:** the mid-stream text recovery test emitted 5 of 15 records.
- **Cause:** `resync()` kept only a 20-byte tail when no phase matched; after a 47-byte text line, the next 200-byte chunk of valid records was discarded in one shot.
- **Fix:** slide forward one record span (20 B) and rescan, so only the true misaligned prefix is dropped.
- **Same-session cousin:** strict `seq+1` continuity rejected 8% of *valid* records (live capture deltas are 1 for 92%, 2–8 legitimately) and forced 158 needless resyncs on a clean stream. Continuity is now a forward-gap window (1–16, wrap-aware), derived from the measured delta distribution rather than an assumed invariant.

### 3. Merged pairing starvation: three wrong diagnoses before the real one
- **Symptom:** walk4 merged replay fused only 50/298, then 214/298 A-spins with a B partner.
- **Diagnosis 1 (correct): per-journal-relative windows.** B's journal starts 22.8 s after A's (the forwarders boot independently), so `--skip-seconds 30` sliced different segments of the walk. Fix: absolute wall windows derived from A's first frame → 214/298.
- **Diagnosis 2 (wrong): "consume-past-overlap" in the pairing loop.** Plausible (each A spin overlaps ~1.4 B spins), but fixing it changed nothing — 214/298 again. The lesson: when a fix moves nothing, stop editing the suspect and go measure the primary quantities instead.
- **Measurement that settled it:** B produces 297 spins in the window (healthy, ~18.7k points each — the data was never missing), but three B spins *completed within 2 ms of wall time*. The journal's wall stamps are **receive** times: buffering flushes bursts, and the naive `[arrival − duration, arrival]` interval is shifted late by whole spin periods for every spin but the last in a burst — 28% of B's spins unmatchable by construction.
- **Fix:** burst-group completions (wall gaps < 20 ms) and push earlier spins back by their **sensor-clock** separation from the burst's anchor (crystals run at the same rate, so deltas are exact). Pairing: 296/298.
- **Lesson:** journal wall stamps are arrival times, not capture times. Anything interval-shaped built from them must either tolerate burst skew or reconstruct intervals from the sensor clock.
- **Follow-up (2026-12-17):** the burst correction fixed the missing partners, not the wrong ones. A stall that ends in anything but one tight burst still shifted the intervals, and about 6% of all pairs joined spins one or more revolutions apart; the ≥90% fusion check cannot see that, since a wrong pair counts as a pair. Pairing now uses the lidars' own clocks and the burst correction is gone: [`../dual-vlp16-head.md`](../dual-vlp16-head.md), "Pairing the spins".

### 4. Publisher sequence space: acks are not the source of truth
- **Symptom:** after ~79 batches the server rejected everything: `Expected sequence 159, received 150`.
- **Cause:** the client reset its sequence counter from each `point_batch_ack` — but acks lag in-flight sends, so the counter rewound and the next pose/batch pair reused already-sent sequences. The raw-capture path never trips this because the *server* owns the sequence space there; a publisher owns it.
- **Fix:** monotonic local counter, never written from acks. Also surfaced post-ack server errors (they were vanishing into the already-settled session_ack promise — the stall looked like a hang instead of the sequence rejection it was).
- **Companion trap found the hard way:** closing 500 ms after the last send dropped 75% of the batches — `ws` has no send backpressure and a full replay buffers hundreds of MB. The close path now drains on the server's acks before sending `close_session`.

### 5. Session odds and ends
- Non-interactive ssh to `sls` has no `nvm` on PATH (`npm: command not found`); source `~/.nvm/nvm.sh` explicitly in the command. Known quirk family (same root as the "npx not found" chained-launch behavior).
- `dist/` is gitignored in this repo — builds happen per-host at deploy time; nothing dist-side to commit or sync beyond `git pull && tsc` on the NUC.
- The stray uncommitted `showErr('stErr', '')` in `public/phone/index.html` (left over from the BLE session, item 4 in the BLE triage doc) was committed separately rather than mixed into the framer work.

## Verification
- Framer: 3935/3935 records from the pristine live capture (1 sync), byte-identical output with six spliced text lines; 4 unit tests green.
- Merged replay: walk4 30 s window — 296 dual + 2 A-only spins, B ≈ 49% of 11.3 M points, 298/298 batches stored, session closed; `test/merged-dual-replay.test.ts` e2e green (asserts ≥90% fusion, complete storage, room-scale physics).
- Full suite: 70 pass / 0 fail / 2 skipped.
