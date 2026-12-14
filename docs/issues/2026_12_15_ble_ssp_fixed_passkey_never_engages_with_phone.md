# A fixed BLE passkey can never engage with a phone — the SSP association matrix silently downgrades DISPLAY_ONLY to Just Works

**Date:** 2026-12-15  
**Component:** `firmware/bno085_streamer/bno085_streamer.ino` — `setupBle()`, `PcvServerCallbacks::onConnect`; `public/phone/index.html` — `sendOp`/status handling  
**Severity:** Medium — no data loss, but the documented pairing passkey (471802) was dead weight: the phone was never prompted for it, and the security model documented in `docs/phone-control.md` did not match what actually ran on the air.

---

## Observed symptom

The rig was configured with `BLE_HS_IO_DISPLAY_ONLY` and a fixed passkey
(471802, inherited from the BlueZ agent's pairing label). When pairing from
the phone, **no passkey prompt ever appeared** — the phone either showed a
plain pairing confirmation (Just Works) or, once `KEYBOARD_DISPLAY` was set,
a numeric-comparison value that was not the configured 471802. Meanwhile the
phone connected and could operate without ever elevating link security on its
own.

---

## Root cause

### The SSP association matrix, not our code, decides the pairing method

The method is selected from the intersection of both devices' IO capabilities.
The rig declared `DISPLAY_ONLY`; every modern Android presents
`DisplayYesNo`. Per the Bluetooth SSP association matrix,
`DISPLAY_ONLY × DisplayYesNo` = **Just Works** — the peripheral's fixed
passkey is never used and no MITM protection is negotiated. A passkey entry on
the phone side requires the *phone* to be the keyboard (`KeyboardOnly` or
`KeyboardDisplay` on the peer), which we don't control. Verified in the
field: with `DISPLAY_ONLY` configured, no passkey event ever fired on the
ESP32.

### Android never elevates security by itself

Even once the association method was fixed, Android happily completed a
pairing and then operated the GATT server over a plaintext link; it does not
initiate the security procedure because an encrypted characteristic errored
(verified: encrypted reads fail with `NotSupportedError` and no SMP activity
on the peer unless the peripheral forces it).

### Chrome races GATT operations ahead of the pairing dialog and never retries

Chrome on Android fires its GATT reads immediately on connect, before the
system pairing dialog is answered — while the link is still plaintext — and
does not re-issue a read that failed for insufficient encryption. Any app flow
that *reads* the status characteristic on connect therefore shows a permanent
error the moment a security procedure is pending.

---

## Troubleshooting steps taken

1. **Confirmed the passkey path never engaged** — with `DISPLAY_ONLY`, the
   ESP32's `onConfirmPassKey`/passkey callbacks never fired during a phone
   pair; the pairing completed without the phone ever showing a code entry.

2. **Walked the SSP matrix** — `DISPLAY_ONLY` (peripheral) × `DisplayYesNo`
   (every phone) can only produce Just Works; no firmware option makes the
   *phone* type our fixed passkey.

3. **Switched to `KEYBOARD_DISPLAY` and observed numeric comparison** — the
   association became numeric comparison: both sides display a random 6-digit
   value and confirm. `injectConfirmPasskey(connInfo, true)` lets the headless
   rig auto-accept, so pairing remains zero-touch.

4. **Forced the security procedure at connect** — added
   `NimBLEDevice::startSecurity(connInfo.getConnHandle())` in `onConnect`,
   after observing that the phone never initiates it and plaintext encrypted
   reads fail with no SMP activity.

5. **Changed the phone app to wait instead of read** — the app
   (`public/phone/index.html`) no longer issues a status read on connect; it
   waits for the first `characteristicvaluechanged` notification, which only
   arrives once the link is usable.

---

## Fix

### `firmware/bno085_streamer/bno085_streamer.ino` — numeric comparison with headless auto-accept

`setSecurityIOCap(BLE_HS_IO_KEYBOARD_DISPLAY)` selects numeric comparison;
`onConfirmPassKey` auto-accepts via `injectConfirmPasskey` and relays the
shown value to the log (`_dbg` line, visible in the daemon journal). MITM
resistance is therefore Just-Works-grade — an attacker *at the field site*
could theoretically MITM the initial pairing — which is acceptable for a rig
whose threat model is "pair it once at home, bond stored on the phone";
re-pairing in the field would only be exploitable in the moment, not
persistently. The passkey label 471802 is retired for BLE.

### `firmware/bno085_streamer/bno085_streamer.ino` — security forced at connect

`onConnect` calls `startSecurity` unconditionally, so every session is
encrypted under the bond regardless of what the central would do on its own.

### `public/phone/index.html` — notification-driven status

The app waits for the first notification rather than reading on connect,
sidestepping Chrome's read-before-pair race entirely.

---

## Files changed

- `firmware/bno085_streamer/bno085_streamer.ino` — `setupBle()`
  (`setSecurityIOCap`, `setSecurityAuth`), `PcvServerCallbacks::onConnect`,
  `PcvServerCallbacks::onConfirmPassKey`
- `public/phone/index.html` — status init waits for the first notify
- `docs/phone-control.md` — pairing model updated (numeric comparison,
  passkey label retired)
