# Phone control over BLE — plan

> **Status (2026-12-15, end of session): BLE moved to the ESP32 — one blocker left.**
> The NUC's Intel 8260 was proven unable to accept LE connections as a
> peripheral (`HCI_ERR_CONN_FAILED_ESTABLISHMENT` from two independent
> centrals; scans fine, connects never — radio/driver, not code; BlueZ
> agent parked in `edge/pcv-bt-agent/`). The control channel now lives on
> the ESP32-S3 (`firmware/bno085_streamer` + `edge/pcv-edge-ctl`): the same
> GATT surface (service `9c02f0aa-…-5b01`, command `…5b02`, status `…5b03`),
> relayed over USB CDC (`PCVEVT`/`PCVSTS` text lines interleaved with the
> IMU record stream, never torn) to the edge daemon, which reuses the
> agent's `handlers.py`/`status.py` verbatim and re-serves IMU records to
> the forwarder over `--imu-tcp 127.0.0.1:8765`. **Verified working end to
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
