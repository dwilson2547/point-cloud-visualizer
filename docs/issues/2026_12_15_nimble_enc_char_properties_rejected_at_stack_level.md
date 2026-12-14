# NimBLE per-characteristic `*_ENC` properties are rejected at the stack level even once bonded and encrypted — commands silently never reach the app

**Date:** 2026-12-15  
**Component:** `firmware/bno085_streamer/bno085_streamer.ino` — `setupBle()` characteristic creation  
**Severity:** High — with `WRITE_ENC`/`READ_ENC` flags set, the phone's writes to the command characteristic failed with "GATT operation failed for unknown reason" while the firmware's `onWrite` callback never fired, making the failure look like a transport, cache, or app bug.

---

## Observed symptom

After bonding and link encryption were working (numeric comparison, forced
`startSecurity`), the phone still could not operate the rig: writes to the
command characteristic failed client-side with
`GATT operation failed for unknown reason`, and no `cmd-write` `_dbg` event
ever appeared in the daemon journal — the request never reached application
callbacks. Reads and notifications on the status characteristic behaved the
same way.

---

## Root cause

### NimBLE's access check for the `*_ENC` characteristic flags fails regardless of link state

The characteristics were created with
`NIMBLE_PROPERTY::WRITE_ENC` / `READ_ENC / NOTIFY_ENC`-style flags intending
"GATT operations require an encrypted link". In this NimBLE-Arduino 2.6
build, that per-characteristic permission check rejects the operation at the
stack level even when the connection is bonded *and* the ACL link is
encrypted — `connInfo.isEncrypted()` would be true at that moment, yet the
write is refused before the application callback runs. The result is
indistinguishable from a client-side bug: the phone gets a generic
operation-failed error, and the firmware logs nothing.

The encryption requirement the `*_ENC` flags were meant to express is already
guaranteed elsewhere: `onConnect` forces the security procedure, so the bond
encrypts every session before any meaningful traffic.

---

## Troubleshooting steps taken

1. **Confirmed the writes never arrived** — the firmware's `_dbg` relay
   (visible in the `pcv-edge-ctl` journal) showed no `cmd-write` events
   during failed phone writes, ruling out app-level dispatch (the daemon and
   `handlers.py` path were exonerated).

2. **Ruled out pairing/link state** — `onConnect`'s forced `startSecurity`
   had completed, `auth` events fired, and the phone reported `enc: true`;
   the link was provably encrypted while writes still failed.

3. **Suspected the client GATT cache (it was a second, real issue)** — the
   phone had cached an earlier `*_ENC` property set under the same bond, which
   independently produced client-side rejections; see
   `2026_12_14_ble_phone_control_triage.md` §3 for that half of the story.

4. **Stripped the `*_ENC` flags** — recreated the characteristics with plain
   `READ / WRITE / NOTIFY`; writes and reads immediately reached the firmware
   callbacks with the link still encrypted, isolating the per-char flag as
   the stack-level rejector.

---

## Fix

### `firmware/bno085_streamer/bno085_streamer.ino` — plain properties, encryption enforced by the bond

```cpp
bleCommandChar = service->createCharacteristic(kPcvCommandUuid, NIMBLE_PROPERTY::WRITE);
bleStatusChar  = service->createCharacteristic(kPcvStatusUuid,
                       NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
```

Link encryption comes from the forced security procedure plus the bond
(`setSecurityAuth(true, true, true)` — bond | MITM | secure connections), not
from per-characteristic permission flags. After the flag removal, the phone
must delete its stale bond and re-pair so the GATT cache is re-discovered with
the plain property set (see `2026_12_14_ble_phone_control_triage.md` §3).

---

## Files changed

- `firmware/bno085_streamer/bno085_streamer.ino` — `setupBle()` characteristic
  creation (command, status)
