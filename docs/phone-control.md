# Phone control over BLE

The phone page is [`public/phone/index.html`](../public/phone/index.html), titled "pcv edge", opened in
**Chrome on Android**. It connects to the rig's ESP32 over Bluetooth (`pcv-edge`), and `pcv-edge-ctl` on
the capture host carries out what it asks.

## Current state (verified on the Wyse 3040 with the Galaxy S21 Ultra, 2026-12-20)

| From the page | State |
|---|---|
| Connect, live status (network, address, capture, session, buffer disk, uptime) | works |
| Scan networks | works; takes about 11 s on the 3040's USB WiFi |
| Start / Stop capture (both lidars + IMU) | works: 58 s capture, 0 dropped, both sessions closed |
| Connect rig to another network | ⚠ unverified: only the "no such network" answer was tried |
| Shutdown | ⚠ unverified on the 3040: only the refusal without arming was tried |

**Opening the page.** Web Bluetooth needs HTTPS or `localhost`, and nothing hosts the page over HTTPS
yet. So the phone reaches the desktop through adb: serve `public/` (the pcv server does, or
`python3 -m http.server 8090 --bind 127.0.0.1 -d public`), then with the phone on wireless debugging
`adb reverse tcp:8080 tcp:<port>` and open `http://localhost:8080/phone/index.html`. If the page hangs
while loading, the Windows portproxy on 8080 points at an old WSL address: adb connects to
`127.0.0.1:8080`, which the portproxy answers. Fix the rule, or use another port as above.

**Install or update on the capture host:** `./edge/pcv-edge-ctl/install.sh [server-url]` from the repo
checkout. It writes `/etc/pcv/edge.conf` once (NetworkManager, the WiFi interface it finds), and installs
`pcv-edge-ctl.service` (enabled) and `pcv-forwarder.service` (started only on request).

**What Start does** (`edge/pcv-edge-ctl/pcv-capture.sh`): checks that the pcv server answers, measures the
IMU offset, then runs one forwarder per lidar as `walk-<date>-<time>-a` and `-b`. The server has to be
reachable at the start; after that an outage is buffered on the SSD.

- **Stop while the server is unreachable loses the buffered part of the capture.** The forwarder deletes
  its spool when it closes. Shutdown stops the capture the same way. Get the rig back on the network
  and let it catch up first.
- `pcv-edge-ctl` owns `/dev/ttyACM0`. Anything else that opens the port steals bytes from it: use
  `--imu-port 8765` / `--imu-tcp 127.0.0.1:8765` for manual captures, and stop the service to flash.
- Status lines are limited to 199 bytes by the firmware, which drops longer ones whole. `fit_status`
  shortens them, so a long scan shows the strongest networks only.

## History: how the link got here

> **Status (2026-12-15, end of session): BLE moved to the ESP32 — one blocker left** (resolved the same
> day: [`issues/2026_12_14_ble_phone_control_triage.md`](issues/2026_12_14_ble_phone_control_triage.md) §3).
> The NUC's Intel 8260 was proven unable to accept LE connections as a
> peripheral (`HCI_ERR_CONN_FAILED_ESTABLISHMENT` from two independent
> centrals; scans fine, connects never — radio/driver, not code; BlueZ
> agent parked in `edge/pcv-bt-agent/`). The control channel now lives on
> the ESP32-S3 (`firmware/bno085_streamer` + `edge/pcv-edge-ctl`): the same
> GATT surface (service `9c02f0aa-…-5b01`, command `…5b02`, status `…5b03`),
> relayed over USB CDC (`PCVEVT`/`PCVSTS` text lines interleaved with the
> IMU record stream, never torn) to the edge daemon, which reuses the
> agent's `handlers.py`/`status.py` verbatim and re-serves IMU records to
> the forwarder over `--imu-tcp 127.0.0.1:8765` (that never connected: both
> sides listened; since 2026-12-20 the daemon dials the forwarder). **Verified working end to
> end**: advert with service UUID in the ADV payload (the filtered picker
> finds it), connect, pairing via numeric comparison (both sides showed
> 138208), persistent encrypted bond (`le_encrypted:T`, `le_authenticated:T`,
> silent re-encryption on reconnect), and 1 Hz status notifications to the
> phone app (`public/phone/index.html`, green dot, status card renders).
>
> **The one remaining blocker**: characteristic READS and WRITES fail with
> "GATT operation failed for unknown reason" while notifications and CCCD
> descriptor writes work. The last log captured before stopping for the
> night is the lead: `BluetoothGatt: GATT_WRITE is not allowed, mClient=8`
> — Android rejects the operation CLIENT-SIDE against its **cached GATT
> attribute table**, which was captured from an early firmware flash (the
> ENC-property variants) and never invalidated. Morning fix candidates, in
> order: (1) unpair the phone and clear the Bluetooth cache (unpair
> normally drops it), then re-pair against the current firmware;
> (2) if the cache persists, add a Service Changed characteristic
> (0x2A05 + CCCD) to the firmware so the phone re-discovers on
> reconnect/re-pair; (3) verify with the ESP32's `_dbg` relay — the
> `cmd-write`/`sts-read` events in `pcv-edge-ctl`'s journal prove whether a
> request reached the device (the current evidence says they never do).
> The `PCVCLR` host command clears the ESP32's bond store if a re-pair is
> needed on that side.
>
> **Hard-won pairing notes for whoever continues**: the SSP association
> matrix gives `DISPLAY_ONLY` × a phone's `DisplayYesNo` = Just Works — a
> fixed passkey can never engage (the ESP32 never received a passkey
> event); `KEYBOARD_DISPLAY` selects numeric comparison, which the headless
> rig auto-accepts (`NimBLEDevice::injectConfirmPasskey(connInfo, true)` —
> MITM resistance is Just-Works-grade; pair at home, once). Android never
> elevates security on its own for an encrypted-characteristic error — the
> firmware calls `NimBLEDevice::startSecurity(connInfo.getConnHandle())` in
> `onConnect` to force the pairing/encryption at connect. Chrome races its
> first GATT operation ahead of the pairing dialog and never retries: the
> app now waits for the first NOTIFICATION instead of reading (reads fail
> anyway; the 1 Hz `PCVSTS` push carries the status). NimBLE 2.6 API
> gotchas that cost real time: `setCallbacks` takes one argument,
> `onConfirmPassKey` (capital K), `onAuthenticationComplete` has no reason
> param, `NIMBLE_PROPERTY::*` (not `NIMBLE_CHAR`), and `NimBLEConnInfo&` in
> every callback signature. The per-characteristic `*_ENC` properties are
> rejected by this NimBLE build's access check even once bonded and
> encrypted (app callbacks never fire) — link encryption comes from the
> forced security procedure instead, which the bond provides every
> session.
