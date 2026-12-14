# dbus-fast rejects Python lists for `ay` — the status characteristic crashed the agent the moment a phone subscribed

**Date:** 2026-12-15  
**Component:** `edge/pcv-bt-agent/pcv_bt_agent/agent.py` — `Characteristic.ReadValue`, `Agent.publish_status`  
**Severity:** High — the crash killed the agent process mid-pairing, so the phone's pairing attempt appeared to fail with no useful error on either side.

---

## Observed symptom

The BlueZ GATT agent registered cleanly and the phone could pair, but the
instant the phone subscribed to the status characteristic the agent process
died. The service then restarted, tearing down the pairing mid-handshake —
from the phone's perspective the device "failed to pair", with nothing in the
phone UI pointing at the server-side crash.

---

## Root cause

### `Variant("ay", ...)` and `ReadValue` fed dbus-fast a Python `list`

dbus-fast 2.x validates the Python value against the D-Bus signature when
marshalling. For signature `ay` (array of bytes) it requires a `bytes`
object — a `list` of ints fails signature validation. The agent had two
violations:

```python
# publish_status: notifying a list to a BYTE-array signature
{"Value": Variant("ay", list(self.status_char.value))}

# ReadValue: returned a list where the signature is "ay"
def ReadValue(self, options):
    return list(self.value)
```

`ReadValue` runs on the phone's first read after subscribing (the CCCD
subscribe is followed by a discovery/read sequence in Chrome), so the crash
landed exactly when pairing looked nearly complete — the worst possible
timing for diagnosis.

---

## Troubleshooting steps taken

1. **Correlated the failure with the phone's subscribe** — the agent survived
   advert, connect, and pair, and only died when the phone touched the status
   characteristic; that pointed at a status-path handler rather than pairing
   machinery.

2. **Read the agent journal for the traceback** — `journalctl -u pcv-bt-agent`
   showed the dbus-fast signature-validation exception raised from the
   characteristic's `ReadValue`, ruling out BlueZ pairing/agent logic.

3. **Audited every `ay` site in the agent** — found both the `ReadValue`
   return and the `publish_status` `Variant`; the write path was also
   normalized to `bytes` for symmetry (`WriteValue` receives an `ay` that
   dbus-fast hands over as a list, so `on_write(bytes(value))`).

---

## Fix

### `edge/pcv-bt-agent/pcv_bt_agent/agent.py` — keep the characteristic value as `bytes` end to end

`status_bytes()` became the single place that produces the payload (JSON
encoded to `bytes`, capped at `MAX_STATUS_BYTES`); `publish_status` wraps that
bytes object in `Variant("ay", ...)` and `ReadValue` returns `self.value`
directly:

```python
def ReadValue(self, options: "a{sv}") -> "ay":
    return self.value  # bytes: dbus-fast rejects list() for BYTE arrays
```

With the value never converted to a list, dbus-fast's signature validation
passes and the subscribe/read/notify cycle completes without killing the
process. Note the agent itself was subsequently parked in favor of the ESP32-S3
BLE bridge (see `2026_12_14_ble_phone_control_triage.md`), but the bytes
discipline applies to any future dbus-fast GATT work.

---

## Files changed

- `edge/pcv-bt-agent/pcv_bt_agent/agent.py` — `Characteristic.ReadValue`,
  `Characteristic.WriteValue`, `Agent.status_bytes`, `Agent.publish_status`
