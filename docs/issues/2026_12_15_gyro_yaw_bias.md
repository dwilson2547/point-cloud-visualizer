# Sustained 85° yaw correction on the basement walk — the raw gyro's constant +0.112 °/s bias was integrating into the yaw prior uncorrected

**Date:** 2026-12-15  
**Component:** `clients/kiss-icp/pcv_kiss_icp/` — gyro deskew / IMU-prior estimator  
**Severity:** High for long captures — the yaw prior (and through it, in weak geometry, the whole trajectory) inherits the bias integral: +76.5° over an 11-minute walk. Fixed in 0.9.8.

---

## Observed symptom

On the 0.9.7 deskew-offset rescue of vlp16-basement1-2026-12-15 (`basement1-rescue`), instrumentation was clean — deskew 99.9%, gravity 99.8%, only 3–4 gated spins of 6,011 — but the pcv-align drift profile (corrected − logged) showed yaw corrections of ~20° sustained through the basement and **85° sustained on the final ascent** (t+580–640). The user watched the live view lose tracking from frame 2809/2837 onward (t+147 s, where drift first crossed visible wall-doubling ~0.3 m) and "went downhill from there."

## Root cause

Yaw propagation already existed (gyro prior between spin ends, 20° ICP gate, coast mode). The drift was *in the gyro itself*: parked-start and parked-end windows of the journal read a constant z-gyro bias of **+0.112 °/s** (x −0.149, y −0.057), stable to 1% across the session. 0.112 °/s × 683 s = **+76.5°** — matching the optimizer's 85° correction. Nothing estimated or subtracted the bias; the prior integrated the raw rate, and in repetitive geometry ICP follows its gyro-seeded initial guess, so the trajectory inherits the integral.

## Troubleshooting steps taken

1. **Measured the drift** — pcv-align corrections vs logged poses, binned (first as magnitudes, which turned out to be the *corrected path*; the corrections file holds full corrected world poses, not deltas — re-derived as corrected − logged).
2. **Measured the bias** — parked windows at both ends of the journal: +0.1123 → +0.1115 °/s z (constant). The 76.5° integral matches the 85° graph correction.
3. **Built ZUPT bias estimation** (`pcv_kiss_icp/bias.py`), subtracted in both integrals (within-spin deskew + between-spin prior), surfaced per batch as `gyro_bias` in the log header.
4. **Found two estimator bugs in verification:** the batch-boundary unwrapping ignored the cumsum's zero start (every batch after the first collapsed onto the buffer origin), and re-testing the sliding window once per 10 Hz batch multiplied one misdetected second into ~10 EMA pulls — the first full replay's estimate wandered to 3× the truth mid-walk. Fixed: `unwrapped[1:] += base`, and non-overlapping windows (one observation per window_s).
5. **Gated on measured data, not guesswork:** accel variance cannot separate parked from walking on this rig (the lidar's motor vibrates a parked rig to 0.54 m/s² accel-std, above walking's median). A composed gyro gate does: window mean < 0.01 rad/s AND window std < 0.09 rad/s — all 60 parked windows pass, exactly 1 of 390+ walking/basement windows passes the mean test and it fails the std test.

## Resolution and evidence (session `basement1-bias4`, 0.9.8)

- Offline: 73 stationary observations across the journal, all inside parked windows; estimate lands [−0.142, −0.051, +0.113] °/s vs truth [−0.149, −0.057, +0.112].
- Replay: deskew 99.9%, gravity 99.8%, 0 gated — no regression.
- pcv-align: 244 loops accepted (rescue 205); end-of-walk re-anchoring needs 0.5° net yaw (rescue 20.2°).
- Ray-clean retention 42.2% (rescue 39.4%, live 28.3%).

## Follow-ups

- ICP-feedback bias refinement was deliberately excluded (per-spin ICP noise ≫ the 0.011° a 100 ms window of this bias accumulates); revisit only if a capture shows mid-walk bias drift the parked-start estimate misses.
- The replay is not batch-deterministic (6,570 vs 6,226 batches across runs of the same journal) — worth understanding before relying on replay A/Bs for fine-grained comparisons; loop-count / closure-yaw / ray-clean retention are the robust cross-session metrics.

## Follow-up 2026-12-16: offsets above 0.57 °/s were never learned (0.9.20)

The mean gate in step 5 compares the raw reading with zero, so it only works while the sensor's own offset
is below the gate (0.01 rad/s = 0.57 °/s). The BNO085's is. The ICM-42688-P planned for the handheld is
specified at ±0.5 °/s typical (TDK DS-000347 rev 1.2, table 1), so some chips would never have been
corrected. The log's `gyro_bias` would have stayed at exactly zero, which is the only sign of it.

Raising the gate does not work: about one moving second in ten (123 of 1,160 on seven recorded walks) passes
the std gate while turning at anywhere from 0.6 to 30 °/s. What does separate them is repetition. Parked
seconds read the same each time, and hand-held ones do not.

The estimator now:

- takes five steady seconds in a row whose means agree within 0.1 °/s on every axis as a parked rig, for
  offsets up to 3 °/s. The first such run sets the estimate;
- measures the gate from that run, or from zero before there is one. It does not follow the estimate: in a
  first version it did, and slow turning could drag both along (simulated, 2.5 °/s after a minute);
- replaces a known offset with one outside the gate only after 15 seconds of agreement, so a short steady
  pan cannot overwrite what a parked start established;
- starts the count again when samples are missing;
- prints a warning to the server log after 20 steady seconds in a row with no offset learned.

**Checked** by adding known offsets (0 to 2 °/s per axis) to seven recorded walks and running the old and new
estimator on each. "Error" is the largest axis error of the final estimate.

| Added offset, °/s | Old, final error | New, final error |
|---|---|---|
| none | 0.00–0.02 (`roomwave2` 0.25) | 0.00–0.02 (`roomwave2` 0.20) |
| 1.0 on y | 0.41–1.05 | 0.00–0.02 (`roomwave2` 0.20) |
| 2, −2, 2 | 2.00–2.12, never learned | 0.00–0.02 (`roomwave2` 0.20) |

In the last 20 s of `roomwave2` the z reading settles at about −0.2 °/s instead of its earlier +0.12. Whether
the rig was still turning slowly or the offset moved is not known.

**Limits:**

- The rig has to stand still for about five seconds before a large offset is known. Until then it is
  integrated uncorrected, so start captures parked.
- A perfectly steady turn slower than 3 °/s, such as a motorised turntable, is taken for an offset if it
  comes before the first park or lasts 15 seconds.
- The 0.1 °/s agreement was measured with a BNO085. It has not been tried on ICM-42688-P data. White noise
  of 0.01 rad/s added to four walks (the ICM-42688-P is specified at 0.0005 rad/s rms over 100 Hz) delayed
  the first run from 5–57 s to 11–59 s; 0.03 rad/s prevented it. How the lidar's motor vibration reads on
  that chip is unknown. If the warning above appears on a parked rig, this is the number to revisit.
