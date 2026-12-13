# Binary IMU stream over USB serial garbles on Linux hosts — the tty's IXON flow control was eating 0x13/0x11 bytes; every USB transport was innocent

**Date:** 2026-12-13
**Component:** IMU transport (firmware/bno085_streamer ↔ capture host) — affects every Linux reader of the 20-byte binary record stream: the NUC relay (`--imu-serial`), and retroactively the 0.4.0-era usbipd path.
**Severity:** High — two evenings of "flaky USB" folklore across four different configurations; the actual fix was one termios flag.

---

## Observed symptom

Moving the capture relay from the Windows desktop (proven: 40k records, 0 gaps) to the Skull
Canyon NUC (Ubuntu 22.04), the ESP32-S3-Zero's binary stream arrived mangled in every
configuration tried:

- First NUC run: ~217 clean records, then a hard stall at ~2 s.
- After replugs: full-rate garbage — ~60% of records valid, constant phase shifts, seq
  gaps of 2–7, stray fragments between valid records.
- Different USB3 port: 5 bytes then nothing. Thunderbolt Type-C port + different cable:
  ~150 B/s, 96% of arrived records valid but ~98% of records missing entirely.
- Kernel upgrade (5.15 → 6.8 HWE): no change.
- Through Windows (COM → TCP relay) at every point in the evening: flawless, 400+ records/s,
  0 seq gaps, never lost sync — same board, same cable, same firmware.

## What it was NOT (all tested or ruled out live)

- usbipd/vhci (the 0.4.0 "CDC corruption" — exonerated, see below)
- USB autosuspend (`power/control=on`, `runtime_status=active` — ruled out)
- kernel version (broken identically on 5.15 and 6.8)
- USB3-vs-full-speed ports (broken on xHCI A-ports and the TB Type-C path)
- cable/receptacle wear (clean on Windows with the same cable throughout)
- the ROM "USB Serial/JTAG" block vs tinyusb CDC (see the hardening below — both stacks
  were run; the corruption was identical because it never was a USB problem)
- ESP32 wedge-persistence across replugs (a true 10 s power cycle changed nothing)

## Root cause

The Linux tty's **default termios has IXON enabled — software flow control**. The binary
record stream contains `0x13` (XOFF) and `0x11` (XON) bytes at ~1/256 density: the first
`0x13` **pauses the tty's input** until a matching `0x11` wanders past (~30 ms later at
full rate), the tty buffer overruns while paused, and bytes drop wholesale. Result:
stalls, phase-shifted garbage, missing records — at whatever rate the pauses left
behind. Windows was clean because `System.IO.Ports.SerialPort` defaults to no handshake.

This also retroactively solves the 0.4.0-era "usbipd CDC corrupts under concurrent load"
(`2026_12_13_usbipd_cdc_stream_corruption.md`): usbipd and vhci were innocent — the WSL
reader (the forwarder's `fs.createReadStream`) was hitting the same IXON default on
`/dev/ttyACM0`. The "usbipd only for flashing" rule stays (it's still the right
operational posture for other reasons), but the recorded root cause there was wrong.

Confirmed empirically on the NUC: `stty -F /dev/ttyACM0 raw -echo -ixon -ixoff` took the
stream from ~150 B/s of garbage to **9080 B/s at 100% record validity, sustained** — with
the same board, cable, port and kernel that had failed all evening.

## Fixes shipped (v0.6.1)

- `src/vlp16-forwarder.ts` and `scripts/measure-deskew-offset.ts` now run
  `stty -F <dev> raw -echo -ixon -ixoff` before opening the serial IMU source (POSIX
  only; the Windows path rides the COM relay). The port's termios persists per device,
  but a replug/reboot can reset it — the tools own the setting now.
- Firmware (`firmware/bno085_streamer`): stream rides the tinyusb software CDC
  (`--build-property "build.usb_mode=0"`, pinned in toolchain.env) instead of the S3's
  ROM "USB Serial/JTAG" block — not because the block was guilty, but for its real ring
  buffers and backpressure; and `flushTx()` no longer discards a partial-write tail
  (retry on the next loop pass, whole-record drops only when genuinely stuck — the
  status record's counters make any loss visible).

## Prevention

- Any new tool that reads a binary stream from a tty must set raw mode first. The
  pattern is in both consumers now; copy it.
- When a USB/serial device "works on Windows, garbles on Linux," check termios before
  blaming transport. Gemini's checklist gets the credit for the specific pointer.
- Debug note: a per-second integrity watch (the `/tmp/imu-live-watch.sh` pattern: bytes/s
  + valid-record ratio) distinguishes "garbage" from "starved" from "clean" in seconds —
  keep one handy.
