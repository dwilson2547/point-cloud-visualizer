# BNO085 IMU streamer

Firmware for the capture rig's external IMU: a Waveshare ESP32-S3-Zero rigidly mounted to
the VLP-16, sampling a BNO085's SH-2 calibrated accelerometer and gyroscope and streaming
fixed 20-byte records over USB CDC.

```
BNO085 ──I2C── ESP32-S3-Zero ──USB CDC── capture host ──► forwarder (--imu-serial/--imu-tcp)
                                                            └──► server .imu sidecar (src/imu-log.ts)
```

This is the same chip, library and I2C recipe as the proven canstream dongle
(`embedded/can-dongle-firmware`, BNO085 @0x4B on `SparkFun_BNO08x` 1.0.6). The records land,
log-lossless, in the session's `.imu` sidecar for the IMU-assisted KISS-ICP fusion path
(`docs/vlp16-moving-odometry.md`).

## Record format

20 bytes, little-endian — identical on the wire (tagged envelope kind `0x02`,
`docs/protocol-v1.md` § raw capture) and on disk (`src/imu-log.ts`):

| Offset | Size | Field |
|---|---|---|
| 0 | u8 | kind: 1 = accelerometer (m/s²), 2 = gyroscope (rad/s), 3 = status |
| 1 | u8 | flags: bit 0 = BNO085 self-reset since the previous status record |
|   |    | bit 1 = slow bus (100 kHz I2C, 100 Hz reports). Gyro records always |
|   |    | carry flags 0 — the gyro-source bits live on the 1 Hz STATUS records: |
|   |    | status bit 2 = active gyro source = raw (0x15), bit 3 = uncalibrated |
|   |    | (0x07), neither bit = calibrated (0x02). |
| 2 | u16 | seq: record counter, wraps at 65536 |
| 4 | u32 | ts_us: `micros()` at drain; wraps ~71.6 min (consumers are wrap-aware) |
| 8 | f32×3 | x, y, z |

Status records (kind 3, 1 Hz): x = records emitted, y = records dropped,
**z = sda·100 + scl of the pins the IMU was found on** (0 while still probing).

## Gyro source switch (A/B)

The gyro source is a runtime switch, persisted in NVS, controlled by text lines
on the same USB CDC port the records stream out of (the forwarder never writes
to the port, so commands cannot collide with the binary stream):

```bash
stty -F /dev/ttyACM0 raw -echo -ixon   # once, per the IXON gotcha below
echo PCVSRC=CAL   > /dev/ttyACM0       # hub-calibrated (default)
echo PCVSRC=UNCAL > /dev/ttyACM0       # uncalibrated MEMS (no hub low-pass/steps)
echo PCVSRC=RAW   > /dev/ttyACM0       # raw MEMS (probe starts here)
```

The switch applies immediately (old report disabled, new enabled, probe
restarted) and survives reboots. The reply is binary: a status record emitted
at once, whose flag bits report the new active source — read the record stream,
or check the 1 Hz status flags in the next capture's `.imu` sidecar.

**Default CAL, per the 2026-12-15 measurements:** the calibrated channel's
parked bias is −0.001 °/s against the uncalibrated +0.112 °/s — a 76.7° yaw
error over an 11-minute walk the estimator had to chase (pcv 0.9.8's ZUPT bias
estimator now handles the residual on either channel and logs `gyro_bias` per
batch, so the calibrated channel's dynamic bias re-estimation is visible in
data instead of opaque). UNCAL/RAW remain selectable: their advertised
advantages are no hub low-pass (fast handheld swings) and no in-flight bias
steps. The active source of every capture is recorded in its journal — check
with a status-flags scan of the `.imu` file.

## Wiring — by the board's silkscreen labels

The S3-Zero's edge pads are labeled with their **GPIO numbers** ("7" = GPIO7), plus
text labels for the rest (USB-C at the top). Left edge, top-down: `5V`, `GND`, `3V3`,
then GPIO **1–6**. Right edge, top-down: `TX` (GPIO43), `RX` (GPIO44), then GPIO
**13 down to 7**. Empirically confirmed on hardware: a BNO085 wired SDA→pad 7,
SCL→pad 8 is autodetected on GPIO7/GPIO8. Small pads on the board faces: GPIO14–16
(front) and GPIO17, 18, 38–42, 45 (back) — leave those alone for this build.

**Connections:**

| BNO085 breakout | S3-Zero pad |
|---|---|
| VIN | `5V` — or `3V3` if the breakout is 3.3 V-only |
| GND | `GND` |
| SDA | `7` (GPIO7) |
| SCL | `8` (GPIO8) |

Either SDA/SCL orientation works (GPIO8/9, 7/8, etc.): the ESP32-S3's GPIO matrix
makes I2C roles software-defined, and the sketch's autodetect tries the conventional
pair first, then every edge pair in both orders and both addresses (0x4B, 0x4A) —
the 1 Hz status record reports the pair it found (z = sda·100 + scl; z = 0 means
still probing). Detection runs at a safe 100 kHz; on success the firmware brings
the chip up at 400 kHz for 200 Hz-class reports, and if that fails it falls back to
100 kHz with 100 Hz reports (status flags bit 1 set).

Mount the board rigidly to the lidar — bracket flex shows up directly in the gyro.

## Build and flash

Pinned toolchain (same core/library generation as the canstream dongle — see
[`toolchain.env`](./toolchain.env)). The board-definition defaults are what the
firmware needs — do **not** add `:CDCOnBoot=cdc` to the FQBN: on this board
definition that menu value *disables* USB CDC on boot (the port enumerates but
streams zero bytes — the trap that cost an hour on 2026-12-14). The
`--build-property "build.usb_mode=0"` selects the TinyUSB software CDC with real
ring buffers (the IXON-session fix): the sketch builds ~406 KB with it vs ~349 KB
without — that size delta confirms the property applied, and the device then
enumerates as `303a:822b Waveshare ESP32-S3-Zero` instead of the ROM JTAG unit.

```bash
arduino-cli config init --overwrite            # once
arduino-cli config add board_manager.additional_urls \
  https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core install esp32:esp32@3.3.8
arduino-cli lib install "SparkFun BNO08x Cortex Based IMU"@1.0.6

FQBN="esp32:esp32:waveshare_esp32_s3_zero"
arduino-cli compile --fqbn "$FQBN" --build-property "build.usb_mode=0" firmware/bno085_streamer
arduino-cli upload  --fqbn "$FQBN" --port /dev/ttyACM0 firmware/bno085_streamer
```

The ESP32-S3-Zero is the 4MB-flash / 2MB-PSRAM variant (ESP32-S3FH4R2); the board
definition defaults match it. There is no USB-UART chip: if the port does not appear,
hold **BOOT** while plugging in to enter the ROM bootloader. Do not attach a serial
monitor to the data port — the stream is binary.

## Gotchas carried over from the dongle

- The BNO085 can need >100 ms after power-on before it answers; the sketch retries
  `begin()` every 250 ms, so a cold-plugged board starts streaming by itself.
- Report starvation: at heavy fused-report rates the BNO085's scheduler drops reports
  (observed on the dongle as a frozen rotation vector at 50 Hz). This sketch only uses
  the two raw calibrated reports at 200 Hz. If the gyro freezes while the accelerometer
  keeps streaming, set `kReportMs = 10` (100 Hz — still 10 samples per VLP-16 spin).
- I2C runs at 400 kHz, not the dongle's 100 kHz: at 2×200 Hz the SH-2 report packets no
  longer fit a 100 kHz bus. If you see corruption (bad magic, wild values), try
  `kI2cHz = 100000` together with `kReportMs = 10`.

## Verify without the lidar

Pipe a few seconds of the stream and decode with Python:

```bash
python3 - <<'EOF'
import struct, time
import serial  # pip install pyserial
s = serial.Serial('/dev/ttyACM0')
deadline = time.time() + 5
kinds = {}
while time.time() < deadline:
    b = s.read(20)
    kind, flags, seq, ts = struct.unpack('<BBHI', b[:8])
    x, y, z = struct.unpack('<fff', b[8:])
    kinds[kind] = kinds.get(kind, 0) + 1
    if kind == 3:
        print('status: emitted=%d dropped=%d pins(sda,scl)=%s' % (x, y, z))
print({k: v for k, v in sorted(kinds.items())}, 'records in 5s')
EOF
```

Expect roughly 400–950 records/s of kinds 1 and 2 plus ~1 Hz of kind 3 (the BNO085
rounds the requested 200 Hz intervals to its own supported steps, and the observed
rate depends on the I2C bus speed: ~530 + 420/s at 400 kHz); `pins` shows the found
pair (708 for the verified SDA=GPIO7/SCL=GPIO8 wiring). With the board flat on the
bench, kind 1 records read ≈ (0, 0, +9.8) m/s².

## On Windows (WSL2 NAT)

The USB device lands on the Windows side. Mirror the UDP relay setup:
`scripts/windows-imu-serial-relay.ps1` bridges the COM port to the WSL eth0 address, and
the forwarder consumes it with `--imu-tcp <wsl-ip>:9870`.
