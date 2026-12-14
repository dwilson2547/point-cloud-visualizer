# BLE phone control triage (2026-12-14): NUC BlueZ + ESP32-S3 NimBLE + Android GATT cache

**Status:** Resolved (ESP32-S3-Zero BLE bridge live on `sls` + Galaxy S21 Ultra Chrome Web Bluetooth)

## Symptoms & Root Causes

### 1. NUC BlueZ 5.64 `RegisterApplication` failed with `No valid service object found`
- **Cause:** `journalctl -u bluetooth` showed `src/gatt-database.c:parse_chrc_flags() Invalid characteristic flag: encrypt-authenticated`. BlueZ 5.64 requires directional flags (`encrypt-authenticated-read`, `encrypt-authenticated-write`), not `encrypt-authenticated`.
- **Secondary bugs in `edge/pcv-bt-agent/pcv_bt_agent/agent.py`:**
  - `Advertisement` defined `@method() def GetAll` instead of `@dbus_property` accessors (`Type`, `ServiceUUIDs`, `LocalName`, `IncludeTxPower`), so `Properties.GetAll` returned empty `a{sv} 0` and nothing was actually advertised.
  - `Adapter1.Discoverable` was `no`, so `bluetoothd` omitted `Flags: 0x06` (`LE General Discoverable Mode`, `BR/EDR Not Supported`) from the primary ADV packet, causing phones/Web Bluetooth to ignore it. Added `Discoverable -> True`, `MinInterval -> 100`, `MaxInterval -> 200` on `Advertisement`.
- **Stuck controller advertising state:** `btmon` showed `Add Extended Advertising Data` failing with `LE Set Advertising Parameters (0x08|0x0006)` -> `Status: Command Disallowed (0x0c)` and `dmesg` logged `Bluetooth: hci0: Opcode 0x2006 failed: -16`. Power-cycling `hci0` (`sudo btmgmt power off && sudo btmgmt power on`) cleared the wedged state so `LE Set Advertise Enable` succeeded.

### 2. NUC Intel 8260 (`8087:0a2b`) advertised but never accepted LE connections
- **Cause:** Both Chrome Web Bluetooth and nRF Connect failed with `HCI_ERR_CONN_FAILED_ESTABLISHMENT` (`Reason=62` / `status=133`). `btmon` on `sls` showed `hci0` receiving `SCAN_REQ` / sending `SCAN_RSP` (`eventType=0x1b`) and hearing nearby BLE devices, yet **zero HCI connection events** arrived during connection attempts (even after power-cycling `hci0` to clear stuck `Opcode 0x2006 failed: -16`, disabling USB autosuspend, setting `btmgmt connectable on`, and testing LE-only `bredr off`).
- **Resolution:** Moved the BLE GATT server onto the ESP32-S3-Zero (`firmware/bno085_streamer/bno085_streamer.ino` + `/opt/pcv-edge-ctl/pcv_edge_ctl.py` on `sls`), retiring `pcv-bt-agent.service`.

### 3. ESP32-S3 BLE connected + notified, but writes failed (`GATT operation failed for unknown reason`)
- **Cause:** Android logged `BluetoothGatt: GATT_WRITE is not allowed` / `writeRemoteCharacteristic writeCharacteristic failed`. Inspecting `3C:0F:02:E4:DE:89` (`pcv-edge`) in nRF Connect revealed `...5b02` had empty `Properties:` and `...5b03` had `NOTIFY` only (no `READ`), because Android had persisted the GATT cache from an earlier `WRITE_ENC` / `READ_ENC` firmware build under the bond.
- **Resolution:**
  1. Recompiled and flashed `firmware/bno085_streamer` (`--build-property build.usb_mode=0`; stop `pcv-edge-ctl` before `arduino-cli upload` so `/dev/ttyACM0` is free, and re-run `upload` if the first 1200-bps touch hits `Errno 19` while re-enumerating into `303a:1001`).
  2. Deleted the stale bond on the phone and re-paired in Chrome, forcing fresh GATT discovery (`...5b02` = `WRITE`, `...5b03` = `NOTIFY, READ`).

### 4. NUC `wifi_scan` failed with `internal error` + stale UI error banner
- **Causes:**
  - `/etc/pcv/edge.conf` on `sls` had `wifi_interface: wlan0` instead of `wlp3s0`.
  - `iw` was not installed on `sls` (`[Errno 2] No such file or directory: 'iw'`).
  - `public/phone/index.html` `sendOp()` did not clear `stErr`, leaving `rig: internal error` visible after subsequent commands succeeded.
- **Resolution:** Updated `wifi_interface: wlp3s0`, installed `iw` (`sudo apt-get install -y iw`), and added `showErr('stErr', '')` in `sendOp()`.

## Verification
- `pcv-edge-ctl.service` active on `sls`, `imu stream synced`, `ip: "192.168.0.123"`.
- Chrome Web Bluetooth (`localhost:8080/phone/index.html`) connects, pairs (`enc: true`), receives 1 Hz status notifications, sends `ping`, and `Scan networks` renders the `Sanchez 2` SSID chip with no error banner.
