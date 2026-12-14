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
