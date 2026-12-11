// BNO085 IMU streamer for the point-cloud-visualizer capture rig.
//
// Samples the BNO085's SH-2 calibrated accelerometer and gyroscope and streams
// fixed 20-byte records over USB CDC to the capture host, where the forwarder
// (--imu-serial / --imu-tcp) carries them to the server's .imu sidecar
// (docs/protocol-v1.md § raw capture, src/imu-log.ts).
//
// Record layout (little-endian, matches src/imu-log.ts exactly):
//   u8  kind   1 = accelerometer (m/s^2), 2 = gyroscope (rad/s), 3 = status
//   u8  flags  bit 0 = BNO085 self-reset seen since the previous status record
//   u16 seq    record counter, wraps at 65536
//   u32 ts_us  micros() at drain — monotonic since boot, wraps ~71.6 min
//   f32 x, y, z
//
// Status record (kind 3, 1 Hz): x = records emitted since boot, y = records
// dropped (tx buffer overflows), z = 0.
//
// Hardware: Waveshare ESP32-S3-Zero + a BNO085 breakout, rigidly mounted to the
// VLP-16. Same chip, I2C recipe and library as the proven canstream dongle
// (embedded/can-dongle-firmware): I2C address 0x4B, power-on retry loop,
// report starvation checks. See firmware/bno085-streamer/README.md for wiring,
// flashing and the calibration gotchas.

#include <Wire.h>
#include "SparkFun_BNO08x_Arduino_Library.h"

constexpr uint8_t  kImuAddr     = 0x4B;   // PS1 high (most breakouts default)
constexpr int8_t   kImuIntPin    = -1;     // poll mode, like the dongle: no INT wire needed
constexpr uint8_t  kSdaPin       = 8;      // ESP32-S3 default I2C; adjust to your wiring
constexpr uint8_t  kSclPin       = 9;
constexpr uint32_t kI2cHz        = 400000; // 100 kHz cannot carry 2x200 Hz report packets;
                                          // the dongle's 100 kHz was for 10-50 Hz fused reports
constexpr uint16_t kReportMs     = 5;      // 200 Hz per stream. If the gyro freezes while
                                          // accel keeps streaming, drop to 10 (the dongle's
                                          // starvation signature; see README)
constexpr uint32_t kInitRetryMs  = 250;
constexpr uint32_t kStatusMs     = 1000;
constexpr uint32_t kFlushMaxMs   = 10;     // bound latency of a partially-filled tx buffer
constexpr uint8_t  kKindAccel    = 1;
constexpr uint8_t  kKindGyro     = 2;
constexpr uint8_t  kKindStatus   = 3;
constexpr size_t  kRecordBytes  = 20;
constexpr size_t  kTxRecords    = 16;     // 320 B: one CDC burst

BNO08x imu;
bool imuReady = false;
uint32_t lastInitAttemptMs = 0;
bool resetSinceStatus = false;

uint8_t  txBuf[kTxRecords * kRecordBytes];
size_t   txFill = 0;          // bytes buffered
uint32_t txFirstPendingMs = 0;

uint16_t seq = 0;
uint32_t emitted = 0;
uint32_t dropped = 0;
uint32_t lastStatusMs = 0;

void enableReports() {
  imu.enableAccelerometer(kReportMs);  // calibrated, m/s^2
  imu.enableGyro(kReportMs);            // calibrated, rad/s
}

bool tryInitImu() {
  if (imuReady) return true;
  if (!imu.begin(kImuAddr, Wire, kImuIntPin)) {
    return false;  // the BNO085 can need >100 ms after power-on; retried from loop()
  }
  enableReports();
  imuReady = true;
  return true;
}

// One record into the tx buffer; flush when full (or from loop() when stale).
void emitRecord(uint8_t kind, uint8_t flags, float x, float y, float z) {
  if (txFill == 0) txFirstPendingMs = millis();
  const size_t off = txFill;
  txBuf[off] = kind;
  txBuf[off + 1] = flags;
  txBuf[off + 2] = seq & 0xFF;
  txBuf[off + 3] = (seq >> 8) & 0xFF;
  const uint32_t ts = micros();
  txBuf[off + 4] = ts & 0xFF;
  txBuf[off + 5] = (ts >> 8) & 0xFF;
  txBuf[off + 6] = (ts >> 16) & 0xFF;
  txBuf[off + 7] = (ts >> 24) & 0xFF;
  memcpy(&txBuf[off + 8],  &x, 4);
  memcpy(&txBuf[off + 12], &y, 4);
  memcpy(&txBuf[off + 16], &z, 4);
  seq++;
  emitted++;
  txFill += kRecordBytes;
  if (txFill == sizeof(txBuf)) flushTx();
}

void flushTx() {
  if (txFill == 0) return;
  const size_t written = Serial.write(txBuf, txFill);
  if (written < txFill) {
    dropped += (txFill - written) / kRecordBytes;
  }
  txFill = 0;
}

void serviceImu() {
  if (!imuReady) return;
  if (imu.wasReset()) {
    resetSinceStatus = true;
    enableReports();
  }
  // Drain every pending event each loop pass; getSensorEvent() returns false when
  // the queue is empty. A pass takes ~1 ms at 400 kHz I2C, well under the 2.5 ms
  // report interval at 200 Hz.
  while (imu.getSensorEvent()) {
    switch (imu.getSensorEventID()) {
      case SENSOR_REPORTID_ACCELEROMETER:
        emitRecord(kKindAccel, 0, imu.getAccelX(), imu.getAccelY(), imu.getAccelZ());
        break;
      case SENSOR_REPORTID_GYROSCOPE_CALIBRATED:
        emitRecord(kKindGyro, 0, imu.getGyroX(), imu.getGyroY(), imu.getGyroZ());
        break;
      default:
        break;  // other reports not requested; ignore if they appear
    }
  }
}

void setup() {
  Serial.begin(115200);  // USB CDC on boot (see README: CDCOnBoot=cdc)
  Wire.begin(kSdaPin, kSclPin);
  Wire.setClock(kI2cHz);
  tryInitImu();
}

void loop() {
  const uint32_t now = millis();
  if (!imuReady) {
    if (now - lastInitAttemptMs >= kInitRetryMs) {
      lastInitAttemptMs = now;
      tryInitImu();
    }
    return;
  }
  serviceImu();
  if (txFill > 0 && now - txFirstPendingMs >= kFlushMaxMs) {
    flushTx();
  }
  if (now - lastStatusMs >= kStatusMs) {
    lastStatusMs = now;
    emitRecord(kKindStatus, resetSinceStatus ? 1 : 0,
               (float)emitted, (float)dropped, 0.0f);
    resetSinceStatus = false;
  }
}
