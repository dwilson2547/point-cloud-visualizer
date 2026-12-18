# BNO085 wedged: it ACKed its address but dropped every host write, and the streamer never recovered

**Date:** 2026-12-17
**Component:** `firmware/bno085_streamer` (ESP32-S3-Zero + BNO085 over I2C), capture host `ssh 3040tc`
**Severity:** High. A capture started this way records no IMU data (no deskew, no gravity), and
only unplugging the ESP32 brought it back, on every host it was tried on.

---

## Observed symptom

After the 3040 was powered on from cold, the IMU port carried only the 1 Hz status records.
They read `pins=708` (found on SDA 7 / SCL 8) with no slow-bus flag. `emitted` rose by one a second:
no accel or gyro record had been sent since the ESP32 booted. The same symptom had appeared once
before, on the first 3040 smoke test, and a replug of the ESP32 cleared it both times.

## Root cause

**The BNO085 was in a state where it drops every host write.** It still ACKed its address and
still sent packets, but its SHTP error list logged each write as error 2, "host write was too
short (need at least a 4-byte header)". That covered the report enables and the soft reset. Its
channel-0 sequence number kept counting through the soft reset, so it never reset. A 16-clock
bus clear did not help, and nor did restarting only the ESP32. A power cut did.

**The streamer had no way out of that state:**
- It ignored the results of the report enables. `begin()` had succeeded, so it set
  `imuReady = true` and never tried again, even with nothing streaming.
- It never drove the BNO085's RST, the only in-circuit way out besides power. The breakout's RST
  was not wired.
- The 3040 keeps USB powered while it is off (the ESP32's uptime ran on through an
  `rtcwake -m off` cycle). So rebooting or shutting down the host never power-cycled the IMU;
  only a replug did.

**Suspected trigger: the streamer's own pin autodetect** (⚠ not reproduced). Whenever `begin()`
failed on the known pins, for example while the BNO085 was still booting after power-on,
`tryInitImu()` probed every edge-pad pair. That included 8/7, which drives the IMU's own SDA and
SCL in each other's roles, so the IMU sees real start conditions and clocked bits. The CAN
dongles, which never had this, use fixed pins at 100 kHz. Adafruit lists the BNO085 as using
clock stretching, violating I2C timing in some cases, and sometimes needing a reset.

## How it was found

1. The live stuck sensor was sent the firmware's `PCVSRC=UNCAL`, then `PCVSRC=CAL`. Both
   commands were acknowledged, the gyro stayed silent and accel stayed at zero. So the sensor
   had stopped streaming altogether; it was not one lost enable.
2. Only the ESP32 was restarted, with the BNO085 kept powered. The stock firmware then printed
   the library's `I2C address found` on every retry, but `begin()` never succeeded. So the
   sensor itself was stuck, not the ESP32.
3. A diagnostic sketch (fixed pins, no scanning) was flashed over USB, so the BNO085 stayed
   powered and wedged. It read the pending packets: channel 0 carried `01 02 02`, the SHTP error
   list with two error 2s. After a soft reset and a bus clear it carried `01 02 02 02`, with
   sequence numbers 13, then 15.

The ESP32 can be flashed from the capture host itself:
`firmware/bno085_streamer/flash-from-host.sh` (Debian's esptool). A replug is the only way to
power-cycle the IMU remotely on the 3040: its root hub has no per-port power switching
(`uhubctl` finds nothing).

## Fix (`5f37d75`)

- Fixed pins 7/8, no autodetect; only the addresses 0x4B and 0x4A are tried.
- A RST pulse on pad 9 and a 200 ms boot wait before every bring-up. With RST unwired the
  pulse goes nowhere.
- Bring-up at 100 kHz, streaming at 400 kHz, the slow bus after three stalls at 400 kHz.
- A stall watchdog: up but no accel for 1 s starts the bring-up over (status flag `0x10`).
- The report-enable results are checked; a failure counts as a failed bring-up.
- Pending records are flushed before `begin()`, whose library print would otherwise land
  inside a record.

## Verification

- 2026-12-17, the fixed firmware on the 3040, cold start by replugging the ESP32: accel 255/s,
  gyro 200/s, fast bus, no re-init flags, pins 708.
- With the BNO085 still wedged and RST unwired, the fixed firmware reported `pins=0` (not up)
  and kept retrying, instead of claiming to be ready.
- ⬜ Not yet verified: recovery through RST. It needs the breakout's RST wired to pad 9.
- ⬜ Not yet verified: the trigger. The diagnostic's `SCAN` command replays the old
  autodetect against a healthy sensor.

## Lessons

- A sensor that is "found" is not a sensor that is streaming. Gate readiness on data arriving,
  not on `begin()`.
- Check every command's result in a bring-up. The old code dropped the one return value that
  would have shown this.
- An IMU with no reset line can only be recovered by cutting its power. Wire NRST on anything
  built around a BNO085.
