# usbipd's CDC path corrupts the IMU byte stream under concurrent load; the streamer's fixed 20-byte records have no framing, so one lost byte misaligns the log forever

**Date:** 2026-12-13
**Component:** Host transport for the BNO085 streamer (`firmware/bno085_streamer`): usbipd-win CDC attach vs the Windows-native COM→TCP relay (`scripts/windows-imu-serial-relay.ps1`); forwarder framing (`src/vlp16-forwarder.ts`).
**Severity:** High for data quality — the `.imu` sidecar silently fills with structurally valid but misaligned garbage (uniform-random kind bytes), which no consumer can decode.

---

## Observed symptom

Two transports, same firmware, same capture session shape:

| Path | Result |
|---|---|
| usbipd attach (`--imu-serial /dev/ttyACM0`) | ~13 records/s delivered of ~950 sent, and the sidecar decoded as uniformly random `kind` bytes 0–255 — permanent misalignment |
| Windows-native COM5 + serial relay (`--imu-tcp`) | ~455 records/s, **1 lost record in 22,079 (0.005 %)**, clean decode after phase correction |

`dmesg` on the usbipd path showed a flood of `vhci_hcd: urb->status -104` (-ECONNRESET) — the virtual host controller resetting URBs under the concurrent lidar-capture load. A lone probe earlier in the session had read the same device cleanly at 950 records/s; the corruption appeared once the full stack ran concurrently. usbipd is fine for flashing (low rate) but not for this stream.

## Root cause

1. **usbipd**: bulk-CDC URB resets drop bytes mid-stream (not whole records).
2. **Amplification by the record format**: the 20-byte records carry no magic/checksum, so byte loss inside a record leaves every downstream "record" shifted by the loss — and the log is lossless, so the misalignment persists for the whole session. The ESP32 itself only ever drops *whole* records (its tx-buffer overflow counter), so device-side loss never misaligns; transport-side loss does.

## Fixes shipped

- **Transport**: the IMU rides the Windows-native COM port with `scripts/windows-imu-serial-relay.ps1` bridging to the forwarder's `--imu-tcp` listener. usbipd is only used for flashing the ESP32.
- **Framing**: the forwarder now **resyncs the record phase on connect** (`src/vlp16-forwarder.ts`): the source can open mid-record (the relay attaches to an already-streaming CDC port), so it scans the first bytes for a run of two structurally valid consecutive records (kind 1–3, flags ≤3, seq +1, finite floats) and only then starts forwarding whole records. A capture's `.imu` sidecar now starts at a record boundary even when the transport cuts in mid-stream.
- The relay also `DiscardInBuffer()`s on open, dropping pre-connect staleness.

## Verification

- Relay-path capture `vlp16-imu-relay-2026-12-13` (92 s): 579 spins acked, 8.6 M points; `.imu` holds 22,079 records with a single seq gap, accel Z mean 9.68 m/s² (gravity) and a 48-status-record trail confirming `pins=708`, `dropped=0`.
- Stationary by design (the yaw segment was never performed — see the capture notes in `docs/vlp16-moving-odometry.md`); the clean decode with phase 16 was performed with a resync script, which the forwarder now embeds.

## Notes for the fusion consumer

The `.imu` sidecar of pre-resync captures is salvageable: re-phase by scanning for the valid-record run (as `/tmp` probe scripts did). The fusion stage should carry this defensive resync anyway — log-lossless data can start mid-record in any capture taken before this fix.
