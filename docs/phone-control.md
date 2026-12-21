# Phone control over BLE

The phone page is [`public/phone/index.html`](../public/phone/index.html), titled "pcv edge", opened in
**Chrome on Android**. It connects to the rig's ESP32 over Bluetooth (`pcv-edge`), and `pcv-edge-ctl` on
the capture host carries out what it asks.

## Current state (verified on the Wyse 3040 with the Galaxy S21 Ultra, 2026-12-20)

| From the page | State |
|---|---|
| Connect, live status (network, address, capture, session, buffer disk, uptime) | works |
| Scan networks | works; takes about 11 s on the 3040's USB WiFi |
| Start / Stop capture (both lidars + IMU) | works: 69 s into the Wyse 5070, no lidar packet lost, with the rig's WiFi off for 12 s in the middle |
| Connect rig to a network it knows, with or without retyping the password | works, 5 to 18 s |
| Connect rig to a new network | ⚠ unverified on a second network (only one in range at home). A wrong password and a missing network were tried: the rig went back to the old one |
| Find server | works, about 10 s |
| Shutdown | works, 2026-12-20: the user pressed it after a capture and the 3040 turned off. The lidars keep running until the power is unplugged |

**Opening the page:** <https://pcv-edge.danwils.com>, a plain bookmark in Chrome. Web Bluetooth needs HTTPS.
The page keeps a copy on the phone (`public/phone/sw.js`), so it also opens without internet once it has been
opened with it; ⚠ checked in a desktop browser, not yet on the phone. A new version shows on the load after
the one that fetched it. The pcv server also serves the page at `/phone/`, but only `localhost` works there.

**Releasing the page:** build `deploy/phone-page/Dockerfile` with `public/phone` as context from a clean clone,
push `dwilson2547/pcv-edge-page:<version>`, bump the tag in `infra/cluster-config/pcv-edge-page/`.

**Which server.** `viewer_base_url` in `/etc/pcv/edge.conf`, changed only by picking one on the page (the
user's decision, 2026-12-20: the rig never switches by itself). Find lists the pcv servers on the rig's own
network (its /24, port 8080, `/healthz`), even if there is just one; other devices are left out. Start uses the
picked server and refuses if it does not answer. A server on both cable and WiFi is listed once, at its
faster address (`instance` in `/healthz`). Lidar B goes to port 8081 of the same machine if a pcv server
answers there, otherwise to the same port as A. The server cannot be changed while a capture runs.

**Install or update on the capture host:** `./edge/pcv-edge-ctl/install.sh [server-url]` from the repo
checkout. It writes `/etc/pcv/edge.conf` once (NetworkManager, the WiFi interface it finds), and installs
`pcv-edge-ctl.service` (enabled) and `pcv-forwarder.service` (started only on request).

**What Start does** (`edge/pcv-edge-ctl/pcv-capture.sh`), about 15 s: finds the server, measures the IMU
offset, then runs one forwarder per lidar as `walk-<date>-<time>-a` and `-b`.

- **Stop or Shutdown out of range loses what has not been sent yet.** Go back into range and wait about
  half a minute first. After the 12 s dropout above, data arrived again 27 s after it had stopped.
- **A dropout is held in memory, not on the SSD, for as long as the connection counts as open.** The spool
  stayed empty during that dropout. It starts only when the connection is reported closed, which Linux can
  take about 15 minutes to do. ⚠ Longer dropouts are untested on the 3040 (1.9 GB RAM).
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
