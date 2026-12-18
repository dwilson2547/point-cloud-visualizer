// BNO085 IMU streamer for the point-cloud-visualizer capture rig.
//
// Samples the BNO085's SH-2 calibrated accelerometer and gyroscope and streams
// fixed 20-byte records over USB CDC to the capture host, where the forwarder
// (--imu-serial / --imu-tcp) carries them to the server's .imu sidecar
// (docs/protocol-v1.md § raw capture, src/imu-log.ts).
//
// BLE control bridge (phone-control.md): the rig's Bluetooth link lives on this
// chip, not the host — the NUC's Intel 8260 proved unable to accept LE
// connections as a peripheral (HCI_ERR_CONN_FAILED_ESTABLISHMENT through every
// reset; scans fine, connects never). The ESP32 runs the same GATT surface the
// BlueZ agent exposed (service 9c02f0aa-…-5b01, command char -5b02 write,
// status char -5b03 read/notify, fixed passkey 471802), relaying over CDC:
//   phone --BLE--> ESP32 --"PCVEVT {json}\n"--> pcv-edge-ctl (host daemon)
//   phone <--BLE-- ESP32 <--"PCVSTS {json}\n"-- pcv-edge-ctl
// Text lines only ever leave while the IMU tx buffer is empty, so the 20-byte
// record stream is never torn; the daemon owns the port, splits the two kinds,
// re-serves pure IMU records to the forwarder over --imu-tcp, and answers the
// rest through the existing handlers (edge/pcv-bt-agent — deliberately
// transport-agnostic). Without the daemon, lines land in the CDC buffer and the
// forwarder's record resync discards them — commands simply go nowhere on the
// legacy direct path (bench setups don't send any).
//
// Record layout (little-endian, matches src/imu-log.ts exactly):
//   u8  kind   1 = accelerometer (m/s^2), 2 = gyroscope (rad/s), 3 = status
//   u8  flags  bit 0 = BNO085 self-reset seen since the previous status record
//   u16 seq    record counter, wraps at 65536
//   u32 ts_us  micros() at drain — monotonic since boot, wraps ~71.6 min
//   f32 x, y, z
//
// Status record (kind 3, 1 Hz): x = records emitted since boot, y = records
// dropped (tx buffer overflows), z = 0 while probing, then sda*100 + scl of
// the pins the BNO085 is on (fixed wiring, see kImuSda/kImuScl). Status flags
// add bit 4 (0x10): the IMU was re-initialised since the previous status
// record (stall watchdog or failed report enable).
//
// Hardware: Waveshare ESP32-S3-Zero + a BNO085 breakout, rigidly mounted to the
// VLP-16. Same chip, I2C recipe and library as the proven canstream dongle
// (embedded/can-dongle-firmware). See firmware/bno085-streamer/README.md for
// the silkscreen-numbered wiring, flashing and calibration gotchas.

#include <Wire.h>
#include <Preferences.h>
#include "SparkFun_BNO08x_Arduino_Library.h"
#include "NimBLEDevice.h"

// Fixed wiring (README § Wiring): SDA = pad 7, SCL = pad 8 (the S3-Zero's pads
// carry their GPIO numbers), breakout RST = pad 9. No pin autodetect: whenever
// the BNO085 was slow to answer, the old scan probed every other pad pair,
// including 8/7, which drives the IMU's own SDA and SCL in each other's roles.
// That is the suspected trigger of the 2026-12-17 wedge: the BNO085 kept
// ACKing its address but logged every host write as SHTP error 2 ("write too
// short"), so report enables and soft resets never landed, and only a power
// cut cleared it (docs/issues/2026_12_17_bno085_wedged_writes_dropped.md).
// A hardware reset on RST before every bring-up clears that state; with RST
// not wired the pulse goes nowhere and the rest still works.
constexpr uint8_t  kImuSda        = 7;
constexpr uint8_t  kImuScl        = 8;
constexpr int8_t   kImuRstPin     = 9;
constexpr uint32_t kImuBootMs     = 200;   // after RST release, before the first I2C
                                           // (begin()'s soft-reset write then retries
                                           // 5x30 ms on its own)
constexpr uint8_t  kImuAddrs[]    = {0x4B, 0x4A}; // PS1 pulled high (most breakouts) / low
constexpr int8_t   kImuIntPin     = -1;    // poll mode, like the dongle: no INT wire needed
constexpr uint32_t kI2cFastHz     = 400000; // 100 kHz cannot carry 2x200 Hz report packets
constexpr uint32_t kI2cProbeHz    = 100000; // the dongle's proven reliable speed; bring-up runs here
constexpr uint16_t kReportMsFast  = 5;     // 200 Hz per stream at 400 kHz I2C
constexpr uint16_t kReportMsSlow  = 10;    // 100 Hz per stream at 100 kHz I2C (bus budget)
                                           // If the gyro freezes while accel keeps streaming,
                                           // drop another step (the dongle's starvation
                                           // signature; see README)
constexpr uint32_t kInitRetryMs   = 500;   // between failed bring-ups (each one resets the IMU)
constexpr uint32_t kStallMs       = 1000;  // no accel for this long while up -> re-init
constexpr uint8_t  kFastStallsMax = 3;     // stalls at 400 kHz before dropping to the slow bus
constexpr uint32_t kStatusMs      = 1000;
constexpr uint32_t kFlushMaxMs    = 10;    // bound latency of a partially-filled tx buffer
constexpr uint8_t  kKindAccel     = 1;
constexpr uint8_t  kKindGyro      = 2;
constexpr uint8_t  kKindStatus    = 3;
constexpr size_t   kRecordBytes   = 20;
constexpr size_t   kTxRecords     = 16;    // 320 B: one CDC burst

enum GyroSource : uint8_t { GYRO_SRC_RAW, GYRO_SRC_UNCAL, GYRO_SRC_CAL };

BNO08x imu;
bool imuReady = false;
uint8_t foundSda = 0, foundScl = 0;
bool runningSlowBus = false;  // 100 kHz I2C + 100 Hz reports
uint16_t reportMs = kReportMsFast;
uint32_t lastInitAttemptMs = 0;
bool resetSinceStatus = false;
bool reinitSinceStatus = false;  // status flag 0x10
uint8_t fastStalls = 0;          // stalls seen at 400 kHz this boot
uint32_t lastAccelMs = 0;        // last accel event (the always-on liveness signal)

// ---- BLE control bridge (see header note) ----
// Same GATT surface as the retired BlueZ agent (edge/pcv-bt-agent): the phone
// app (public/phone/index.html) is unchanged by the transport swap.
constexpr const char* kPcvServiceUuid = "9c02f0aa-67a4-4b1f-9f1a-2f0a4d3c5b01";
constexpr const char* kPcvCommandUuid = "9c02f0aa-67a4-4b1f-9f1a-2f0a4d3c5b02";
constexpr const char* kPcvStatusUuid = "9c02f0aa-67a4-4b1f-9f1a-2f0a4d3c5b03";
constexpr const char* kPcvAdvertName = "pcv-edge";
constexpr uint32_t kPcvPasskey = 471802;  // the rig label (edge.conf pairing_passkey)
constexpr size_t kPcvMaxJson = 200;       // status payloads are MTU-sized (<=180) + slack

NimBLEServer* bleServer = nullptr;
NimBLECharacteristic* bleCommandChar = nullptr;
NimBLECharacteristic* bleStatusChar = nullptr;

// Cross-task handoff: BLE callbacks run on the NimBLE host task, the port is
// written only from loop(). A pending command waits one loop pass max (~1 ms).
char blePendingCmd[kPcvMaxJson];
volatile size_t blePendingCmdLen = 0;
// Security-event debug relay (same deferral rule as commands): the daemon logs
// "_dbg" ops instead of dispatching them — the ESP32's SMP view of pairing.
char blePendingDbg[96];
volatile size_t blePendingDbgLen = 0;
// Latest status payload from the daemon (PCVSTS), served on read/notify.
char bleStatus[kPcvMaxJson] = "{\"wifi\":\"\",\"ip\":\"\",\"cap\":0,\"sess\":\"\",\"disk\":0,\"shdn\":0,\"up\":0}";
size_t bleStatusLen = 61;
volatile bool bleStatusFresh = false;  // new payload not yet notified
bool bleSubscribed = false;           // a phone is connected + notify on

class PcvServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* server, NimBLEConnInfo& connInfo) {
    snprintf(blePendingDbg, sizeof(blePendingDbg),
             "\"ev\":\"connect\"");
    blePendingDbgLen = strlen(blePendingDbg);
    // Force the security procedure now: Android does not elevate on its own
    // when an encrypted characteristic errors with insufficient encryption —
    // without this the phone connects plainly and every encrypted read fails
    // (verified: stage=read, NotSupportedError, no SMP activity on the peer).
    NimBLEDevice::startSecurity(connInfo.getConnHandle());
  }
  void onAuthenticationComplete(NimBLEConnInfo& connInfo) {
    snprintf(blePendingDbg, sizeof(blePendingDbg),
             "\"ev\":\"auth\"");
    blePendingDbgLen = strlen(blePendingDbg);
  }
  void onConfirmPassKey(NimBLEConnInfo& connInfo, uint32_t passkey) {
    snprintf(blePendingDbg, sizeof(blePendingDbg),
             "\"ev\":\"numcmp\",\"key\":%06lu", (unsigned long)passkey);
    blePendingDbgLen = strlen(blePendingDbg);
    NimBLEDevice::injectConfirmPasskey(connInfo, true);
  }
  void onDisconnect(NimBLEServer* server, NimBLEConnInfo& connInfo, int reason) {
    snprintf(blePendingDbg, sizeof(blePendingDbg),
             "\"ev\":\"connect\"");
    blePendingDbgLen = strlen(blePendingDbg);
    bleSubscribed = false;
    server->startAdvertising();  // rig is always discoverable to its phone
  }
};

class PcvCommandCallbacks : public NimBLECharacteristicCallbacks {
  void onRead(NimBLECharacteristic* charPtr, NimBLEConnInfo& connInfo) {
    snprintf(blePendingDbg, sizeof(blePendingDbg),
             "\"ev\":\"cmd-read\"");
    blePendingDbgLen = strlen(blePendingDbg);
  }
  void onWrite(NimBLECharacteristic* charPtr, NimBLEConnInfo& connInfo) {
    snprintf(blePendingDbg, sizeof(blePendingDbg),
             "\"ev\":\"cmd-write\",\"enc\":%s",
             connInfo.isEncrypted() ? "true" : "false");
    blePendingDbgLen = strlen(blePendingDbg);
    const std::string& value = charPtr->getValue();
    if (value.size() > kPcvMaxJson - 1 || blePendingCmdLen != 0) {
      return;  // oversize or a previous command still queued: drop (counted host-side as a gap)
    }
    memcpy(blePendingCmd, value.data(), value.size());
    blePendingCmd[value.size()] = '\0';
    blePendingCmdLen = value.size();
  }
};

class PcvStatusCallbacks : public NimBLECharacteristicCallbacks {
  void onRead(NimBLECharacteristic* charPtr, NimBLEConnInfo& connInfo) {
    snprintf(blePendingDbg, sizeof(blePendingDbg),
             "\"ev\":\"sts-read\",\"enc\":%s",
             connInfo.isEncrypted() ? "true" : "false");
    blePendingDbgLen = strlen(blePendingDbg);
  }
  void onSubscribe(NimBLECharacteristic* charPtr, NimBLEConnInfo& connInfo, uint16_t subValue) {
    bleSubscribed = (subValue & 1) != 0;  // NOTIFY bit
  }
};

void setupBle() {
  NimBLEDevice::init(kPcvAdvertName);
  NimBLEDevice::setMTU(247);                       // status payloads up to ~180 B
  NimBLEDevice::setSecurityAuth(true, true, true);  // bond | MITM | secure connections
  NimBLEDevice::setSecurityInitKey(0x01 | 0x02);    // distribute our LTK + identity
  NimBLEDevice::setSecurityRespKey(0x01 | 0x02);    // accept the phone's LTK + identity
  // SSP matrix: DISPLAY_ONLY + a phone presenting DisplayYesNo = Just Works —
  // a fixed passkey never engages (verified in the field). KEYBOARD_DISPLAY
  // selects numeric comparison; the headless rig auto-accepts (NimBLE's
  // default onConfirmPasskey) and relays the shown number to the log. MITM
  // resistance is therefore Just-Works-grade: pair the rig at home, once.
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_KEYBOARD_DISPLAY);
  bleServer = NimBLEDevice::createServer();
  bleServer->setCallbacks(new PcvServerCallbacks());
  NimBLEService* service = bleServer->createService(kPcvServiceUuid);
  // Plain READ/WRITE/NOTIFY properties: the per-char *_ENC flags are rejected
  // by this NimBLE build's access check even once bonded and the link is
  // encrypted (verified: stack-level rejection, app callbacks never fire).
  // Link encryption itself is guaranteed elsewhere — onConnect() forces the
  // security procedure, so the bond encrypts every session and the wifi
  // credentials never ride a plaintext link.
  bleCommandChar = service->createCharacteristic(kPcvCommandUuid, NIMBLE_PROPERTY::WRITE);
  bleCommandChar->setCallbacks(new PcvCommandCallbacks());
  bleStatusChar = service->createCharacteristic(
      kPcvStatusUuid, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  bleStatusChar->setCallbacks(new PcvStatusCallbacks());
  bleStatusChar->setValue((const uint8_t*)bleStatus, bleStatusLen);
  service->start();
  NimBLEAdvertising* advert = bleServer->getAdvertising();
  advert->addServiceUUID(kPcvServiceUuid);  // in the ADV payload: the phone's
                                            // filtered picker finds us by service
  advert->start();
}


uint8_t  txBuf[kTxRecords * kRecordBytes];
size_t   txFill = 0;           // bytes buffered
void flushTx();                // defined with emitRecord below
uint32_t txFirstPendingMs = 0;

uint16_t seq = 0;
uint32_t emitted = 0;
uint32_t dropped = 0;
uint32_t lastStatusMs = 0;

// Gyro source: runtime-switchable for A/B, persisted in NVS, controlled by
// text lines on the USB CDC port (`PCVSRC=CAL|UNCAL|RAW`, applied immediately
// and stored for the next boot; the forwarder never writes to the port, so
// input lines cannot collide with the record stream — replies stay binary:
// an immediate status record reports the new active source). Default CAL:
// measured on this rig the calibrated channel's parked bias is -0.001 deg/s
// against the uncalibrated +0.112 deg/s (a 76.7 deg yaw error over an
// 11-minute walk the estimator then has to chase); the server's ZUPT bias
// estimator (pcv 0.9.8) subtracts whatever residual bias remains on either
// channel and logs it per batch, so the calibrated channel's dynamic bias
// re-estimation is visible in the data instead of opaque. UNCAL/RAW remain
// selectable for A/B (their advertised advantages: no hub low-pass softening
// fast swings, no in-flight bias steps).
// Hub firmwares vary in what they actually deliver (this BNO085 accepts the
// raw request but never ships a record), so each source is probed for ~1 s
// and the chain advances on silence: the pinned source is the probe START,
// never skipped. The status record reports the active source (flags:
// 0x04 = raw, 0x08 = uncalibrated, neither = calibrated).
GyroSource gyroSource = GYRO_SRC_CAL;
bool gyroSeen = false;
uint32_t gyroProbeStartMs = 0;
constexpr uint32_t kGyroProbeTimeoutMs = 1000;

// Serial command line: "PCVSRC=<CAL|UNCAL|RAW>" switches + persists the gyro
// source; "PCVSTS <json>" (from pcv-edge-ctl) updates the BLE status payload
// the phone reads. Buffer sized for the longest command plus slack; overflow
// resets.
char cmdBuf[256];
uint8_t cmdLen = 0;

Preferences prefs;

// Switch the gyro source immediately (disable the old report, enable the new,
// restart the probe) and persist it for the next boot. Emits a status record
// so the change is visible in the record stream (and hence the .imu journal)
// the moment it happens.
void applyGyroSource(GyroSource src, bool persist) {
  if (imuReady) {
    disableGyroSource();  // uses the CURRENT gyroSource for the right disable
    gyroSource = src;
    enableGyroSource();
  } else {
    gyroSource = src;
  }
  if (persist) prefs.putUChar("gyrosrc", (uint8_t)src);
  resetSinceStatus = false;  // don't conflate the switch with a hub reset flag
  const uint8_t flags = (runningSlowBus ? 0x02 : 0x00)
                      | (gyroSource == GYRO_SRC_RAW ? 0x04 : 0x00)
                      | (gyroSource == GYRO_SRC_UNCAL ? 0x08 : 0x00);
  emitRecord(kKindStatus, flags, (float)emitted, (float)dropped,
             (float)(foundSda * 100 + foundScl));
  flushTx();
}

// Drain USB CDC input lines. "PCVSRC=<CAL|UNCAL|RAW>" switches + persists the
// gyro source; "PCVSTS <json>" carries the daemon's status payload out to the
// BLE status characteristic. Junk lines are dropped silently.
void serviceCommands() {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      cmdBuf[cmdLen] = '\0';
      if (strncmp(cmdBuf, "PCVSRC=", 7) == 0) {
        const char* arg = cmdBuf + 7;
        GyroSource src;
        if (strcmp(arg, "CAL") == 0 || strcmp(arg, "0x02") == 0) src = GYRO_SRC_CAL;
        else if (strcmp(arg, "UNCAL") == 0) src = GYRO_SRC_UNCAL;
        else if (strcmp(arg, "RAW") == 0) src = GYRO_SRC_RAW;
        else src = gyroSource;  // unknown arg: emit status only (a no-op ack)
        if (strcmp(arg, "CAL") == 0 || strcmp(arg, "UNCAL") == 0 || strcmp(arg, "RAW") == 0) {
          applyGyroSource(src, true);
        } else {
          applyGyroSource(src, false);  // query/no-op: report the current source
        }
      } else if (strncmp(cmdBuf, "PCVCLR", 6) == 0) {
        // Field/reset tool: forget every stored BLE bond. The phone side must
        // forget the rig too, or it reconnects with keys we no longer have.
        const size_t n = NimBLEDevice::deleteAllBonds();
        snprintf(blePendingDbg, sizeof(blePendingDbg),
                 "\"ev\":\"bonds-cleared\",\"n\":%u", (unsigned)n);
        blePendingDbgLen = strlen(blePendingDbg);
      } else if (strncmp(cmdBuf, "PCVSTS ", 7) == 0) {
        const size_t len = strlen(cmdBuf + 7);
        if (len < kPcvMaxJson) {
          memcpy(bleStatus, cmdBuf + 7, len);
          bleStatus[len] = '\0';
          bleStatusLen = len;
          bleStatusFresh = true;  // loop() pushes the notify
        }
      }
      cmdLen = 0;
      continue;
    }
    if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    } else {
      cmdLen = 0;  // overflow: drop the line
    }
  }
}

// Relay a phone command (BLE write, captured by the callback) to the host as a
// "PCVEVT {json}\n" text line. Text never interleaves with a torn record: it
// only goes out while the IMU tx buffer is empty, so the daemon's stream parser
// can split records (kind 1-3, fixed 20 B) from lines on exact boundaries.
void serviceBleCommandRelay() {
  if (txFill != 0) return;
  if (blePendingDbgLen != 0) {
    Serial.print("PCVEVT {\"op\":\"_dbg\",");
    Serial.write((const uint8_t*)blePendingDbg, blePendingDbgLen);
    Serial.print("}\n");
    blePendingDbgLen = 0;
  }
  if (blePendingCmdLen == 0) return;
  Serial.print("PCVEVT ");
  Serial.write((const uint8_t*)blePendingCmd, blePendingCmdLen);
  Serial.print("\n");
  blePendingCmdLen = 0;  // release the slot for the next write
}

// Push a fresh PCVSTS payload to a subscribed phone.
void serviceBleStatusNotify() {
  if (!bleStatusFresh) return;
  bleStatusFresh = false;
  bleStatusChar->setValue((const uint8_t*)bleStatus, bleStatusLen);
  if (bleSubscribed) {
    bleStatusChar->notify();
  }
}

void disableGyroSource() {
  switch (gyroSource) {
    case GYRO_SRC_RAW:  imu.enableRawGyro(0); break;
    case GYRO_SRC_UNCAL: imu.enableUncalibratedGyro(0); break;
    default:             imu.enableGyro(0); break;
  }
}

bool enableGyroSource() {
  gyroSeen = false;
  gyroProbeStartMs = millis();
  switch (gyroSource) {
    case GYRO_SRC_RAW:   return imu.enableRawGyro(reportMs);
    case GYRO_SRC_UNCAL: return imu.enableUncalibratedGyro(reportMs);
    default:             return imu.enableGyro(reportMs);
  }
}

// False if either set-feature write failed: the caller treats that as a failed
// bring-up (the old code ignored it and sat "ready" with nothing streaming).
bool enableReports() {
  const bool accelOk = imu.enableAccelerometer(reportMs);  // calibrated, m/s^2
  const bool gyroOk = enableGyroSource();
  lastAccelMs = millis();  // the stall clock starts at the enable
  return accelOk && gyroOk;
}

// Pulse the BNO085's RST and give it time to boot. With RST not wired this is a
// harmless delay on an unconnected pad.
void hardResetImu() {
  if (kImuRstPin < 0) return;
  digitalWrite(kImuRstPin, LOW);
  delay(10);
  digitalWrite(kImuRstPin, HIGH);
  delay(kImuBootMs);
}

// begin() prints "I2C address found" straight to Serial. Text must start on a
// record boundary (pcv-edge-ctl and the forwarder resync byte-wise past it), so
// push out pending records first; if the host is not draining, drop them.
void clearTxForText() {
  const uint32_t t0 = millis();
  while (txFill > 0 && millis() - t0 < 50) {
    flushTx();
    if (txFill > 0) delay(1);
  }
  if (txFill > 0) {
    dropped += txFill / kRecordBytes;
    txFill = 0;
  }
}

// Full bring-up: hardware reset, SH-2 open at 100 kHz, then the streaming bus
// speed and the report enables. Retried from loop() while it fails.
bool tryInitImu() {
  if (imuReady) return true;
  clearTxForText();
  hardResetImu();
  Wire.end();
  Wire.begin(kImuSda, kImuScl);
  Wire.setClock(kI2cProbeHz);
  for (const uint8_t addr : kImuAddrs) {
    if (!imu.begin(addr, Wire, kImuIntPin, -1)) continue;  // RST is ours, not the library's
    runningSlowBus = fastStalls >= kFastStallsMax;
    Wire.setClock(runningSlowBus ? kI2cProbeHz : kI2cFastHz);
    reportMs = runningSlowBus ? kReportMsSlow : kReportMsFast;
    if (!enableReports()) return false;
    imuReady = true;
    foundSda = kImuSda;
    foundScl = kImuScl;
    return true;
  }
  return false;
}

// One record into the tx buffer; flush when full (or from loop() when stale).
// Room check first: a stuck tail from a slow-draining host must never make this
// overflow — if even a flush can't make room, this record is dropped whole (the
// seq gap and the status record's counters make the loss visible upstream).
void emitRecord(uint8_t kind, uint8_t flags, float x, float y, float z) {
  if (txFill + kRecordBytes > sizeof(txBuf)) {
    flushTx();
    if (txFill + kRecordBytes > sizeof(txBuf)) {
      dropped += 1;
      seq += 1;
      emitted += 1;
      return;
    }
  }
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

// Partial Serial.write() means the host is draining slowly (Linux cdc_acm polls
// the bulk pipe far less eagerly than Windows usbser). The unwritten tail is NOT
// discarded — it stays buffered and is retried on the next loop pass / flush, so
// backpressure delays records instead of tearing them out of the stream.
void flushTx() {
  if (txFill == 0) return;
  const size_t written = Serial.write(txBuf, txFill);
  if (written > 0 && written < txFill) {
    memmove(txBuf, txBuf + written, txFill - written);
    txFill -= written;
  } else if (written == txFill) {
    txFill = 0;
  }
}

void serviceImu() {
  if (!imuReady) return;
  if (imu.wasReset()) {
    resetSinceStatus = true;
    if (!enableReports()) {
      imuReady = false;  // the hub reset and won't take the enables: start over
      reinitSinceStatus = true;
      return;
    }
  }
  // Drain every pending event each loop pass; getSensorEvent() returns false when
  // the queue is empty. A pass takes ~1 ms at 400 kHz I2C, well under the 2.5 ms
  // report interval at 200 Hz.
  while (imu.getSensorEvent()) {
    switch (imu.getSensorEventID()) {
      case SENSOR_REPORTID_ACCELEROMETER:
        lastAccelMs = millis();
        emitRecord(kKindAccel, 0, imu.getAccelX(), imu.getAccelY(), imu.getAccelZ());
        break;
      case SENSOR_REPORTID_RAW_GYROSCOPE: {
        if (gyroSource != GYRO_SRC_RAW) break;  // stale report after a source switch
        gyroSeen = true;
        constexpr float kRawGyroLsb = 1.0f / 512.0f;  // Q9, rad/s
        emitRecord(kKindGyro, 0, imu.getRawGyroX() * kRawGyroLsb,
                   imu.getRawGyroY() * kRawGyroLsb, imu.getRawGyroZ() * kRawGyroLsb);
        break;
      }
      case SH2_GYROSCOPE_UNCALIBRATED:
        if (gyroSource == GYRO_SRC_UNCAL) {
          gyroSeen = true;
          uint8_t accuracy = 0;
          float x, y, z, bx, by, bz;
          imu.getUncalibratedGyro(x, y, z, bx, by, bz, accuracy);
          emitRecord(kKindGyro, 0, x, y, z);  // bias reported separately; see note above
        }
        break;
      case SENSOR_REPORTID_GYROSCOPE_CALIBRATED:
        if (gyroSource == GYRO_SRC_CAL) {
          gyroSeen = true;
          emitRecord(kKindGyro, 0, imu.getGyroX(), imu.getGyroY(), imu.getGyroZ());
        }
        break;
      default:
        break;  // other reports not requested; ignore if they appear
    }
  }
}

void setup() {
  // Serial rides the tinyusb software CDC when built with usb_mode=0
  // (see firmware README: --build-property "build.usb_mode=0"), which adds real
  // ring buffers and backpressure over the S3's ROM "USB Serial/JTAG" block.
  // Hosts MUST read the port with raw termios (`stty -F <dev> raw -echo -ixon`):
  // the default IXON software flow control treats 0x13/0x11 bytes in the binary
  // stream as XOFF/XON — input pauses and records tear. That tty bug, not USB
  // transport, was the cause of every "corrupt Linux serial" symptom on this rig
  // (NUC relay, and the 0.4.0-era "usbipd CDC corruption" — usbipd was innocent).
  Serial.begin(115200);
  setupBle();  // advertising starts before the IMU probe: the phone can pair
               // while the rig is still discovering its bus pins
  prefs.begin("pcv", false);
  gyroSource = (GyroSource)prefs.getUChar("gyrosrc", (uint8_t)GYRO_SRC_CAL);
  if (kImuRstPin >= 0) {
    pinMode(kImuRstPin, OUTPUT);
    digitalWrite(kImuRstPin, HIGH);
  }
  tryInitImu();
}

void loop() {
  const uint32_t now = millis();
  serviceCommands();
  serviceBleCommandRelay();
  serviceBleStatusNotify();
  if (!imuReady) {
    if (now - lastInitAttemptMs >= kInitRetryMs) {
      lastInitAttemptMs = now;
      tryInitImu();
    }
    // Still emit status while probing: z = 0 means "not up yet".
    if (now - lastStatusMs >= kStatusMs) {
      lastStatusMs = now;
      emitRecord(kKindStatus, reinitSinceStatus ? 0x10 : 0x00, (float)emitted, (float)dropped, 0.0f);
      reinitSinceStatus = false;
    }
    return;
  }
  serviceImu();
  // Stall watchdog: up, but no accel for kStallMs (lost enables, a hub that
  // stopped streaming, a wedged bus). Start the bring-up over; it resets the IMU.
  if (imuReady && millis() - lastAccelMs > kStallMs) {
    imuReady = false;
    reinitSinceStatus = true;
    if (!runningSlowBus && fastStalls < kFastStallsMax) fastStalls++;
    lastInitAttemptMs = millis() - kInitRetryMs;  // retry on the next pass
    return;
  }
  // Gyro source probe: advance down the chain when the current source is silent
  // while accel streams fine (the hub took the request but delivers nothing).
  if (!gyroSeen && millis() - gyroProbeStartMs > kGyroProbeTimeoutMs) {
    disableGyroSource();
    if (gyroSource == GYRO_SRC_RAW) gyroSource = GYRO_SRC_UNCAL;
    else if (gyroSource == GYRO_SRC_UNCAL) gyroSource = GYRO_SRC_CAL;
    enableGyroSource();
  }
  if (txFill > 0 && now - txFirstPendingMs >= kFlushMaxMs) {
    flushTx();
  }
  if (now - lastStatusMs >= kStatusMs) {
    lastStatusMs = now;
    const uint8_t flags = (resetSinceStatus ? 0x01 : 0x00) | (runningSlowBus ? 0x02 : 0x00)
                        | (gyroSource == GYRO_SRC_RAW ? 0x04 : 0x00)
                        | (gyroSource == GYRO_SRC_UNCAL ? 0x08 : 0x00)
                        | (reinitSinceStatus ? 0x10 : 0x00);
    emitRecord(kKindStatus, flags,
               (float)emitted, (float)dropped,
               (float)(foundSda * 100 + foundScl));
    resetSinceStatus = false;
    reinitSinceStatus = false;
  }
}
