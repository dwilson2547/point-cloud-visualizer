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
| 2 | u16 | seq: record counter, wraps at 65536 |
| 4 | u32 | ts_us: `micros()` at drain; wraps ~71.6 min (consumers are wrap-aware) |
| 8 | f32×3 | x, y, z |

Status records (1 Hz): x = records emitted, y = records dropped, z = 0.

## Wiring

| BNO085 breakout | ESP32-S3-Zero |
|---|---|
| VIN | 3V3 (or 5V if the breakout has a regulator — check the silkscreen) |
| GND | GND |
| SDA | GPIO8 |
| SCL | GPIO9 |
| INT | not wired (poll mode, like the dongle) |

I2C address `0x4B` (most breakouts: PS1 pulled high). If `begin()` never succeeds and the
chip is a `0x4A` variant, change `kImuAddr` in the sketch. Mount the board rigidly to the
lidar — bracket flex shows up directly in the gyro.

## Build and flash

Pinned toolchain (same core/library generation as the canstream dongle — see
[`toolchain.env`](./toolchain.env)):

```bash
arduino-cli config init --overwrite            # once
arduino-cli config add board_manager.additional_urls \
  https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core install esp32:esp32@3.3.8
arduino-cli lib install "SparkFun BNO08x Cortex Based IMU"@1.0.6

FQBN="esp32:esp32:esp32s3:CDCOnBoot=cdc,FlashSize=4M,PSRAM=disabled"
arduino-cli compile --fqbn "$FQBN" firmware/bno085-streamer
arduino-cli upload  --fqbn "$FQBN" --port /dev/ttyACM0 firmware/bno085-streamer
```

The ESP32-S3-Zero is the 4MB-flash / 2MB-PSRAM variant (ESP32-S3FH4R2); if yours is the
N8R8 variant use `FlashSize=8M,PSRAM=opi`. There is no USB-UART chip: if the port does not
appear, hold **BOOT** while plugging in to enter the ROM bootloader.

`Serial` must be USB CDC — that is what `CDCOnBoot=cdc` selects. The stream is binary; do
not attach a serial monitor to the data port.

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
import struct, sys, time
import serial  # pip install pyserial
s = serial.Serial('/dev/ttyACM0')
deadline = time.time() + 5
kinds = {}
while time.time() < deadline:
    b = s.read(20)
    kind, flags, seq, ts = struct.unpack('<BBHI', b[:8])
    x, y, z = struct.unpack('<fff', b[8:])
    kinds[kind] = kinds.get(kind, 0) + 1
print({k: v for k, v in sorted(kinds.items())}, 'records in 5s')
EOF
```

Expect ~2×200 records/s of kinds 1 and 2 plus 1 Hz of kind 3; kind 1 record 0 with the
board still reads ≈ (0, 0, +9.8) m/s².

## On Windows (WSL2 NAT)

The USB device lands on the Windows side. Mirror the UDP relay setup:
`scripts/windows-imu-serial-relay.ps1` bridges the COM port to the WSL eth0 address, and
the forwarder consumes it with `--imu-tcp <wsl-ip>:9870`.
