# Phone control over BLE — plan

> **Status (2026-12-15): agent live and ADVERTISING, verified on-air.** The
> `pcv-edge` LE advertisement is visible to a scanning laptop after a clean
> agent restart cycle. Earlier "not broadcasting" symptoms were operational,
> not code: a raw HCI-level `leadv3` test beacon left the adapter wedged
> (BlueZ's `Powered` property set failed while a foreign HCI advert was
> active), and bluetoothd needed a clean cycle after the flag-fix restarts.
> Two debugging lessons: `btmgmt info`'s `advertising` setting bit is NOT a
> reliable on-air indicator for instance-based adverts; and never drive
> `hciconfig leadv`/`leadv3` on an adapter BlueZ manages. Android note:
> Settings' pair screen does not list GATT-only peripherals — the phone
> talks to this through the Web Bluetooth app (phase 3, below), or
> `chrome://bluetooth-internals` as an interim manual test. The blocker that
> had been registration was BlueZ 5.64's `parse_chrc_flags()` rejecting the
> generic `encrypt-authenticated` flag (journalctl: "Invalid characteristic
> flag") — directional `encrypt-authenticated-read`/`-write` flags fixed it;
> the advertisement also needed `@dbus_property` accessors rather than a
> `GetAll` method. Edge install record: `edge/pcv-bt-agent/README.md`.

The edge rig (thin client eventually; the NUC today) must be usable in the
field with nothing but a phone: pick a wifi network (often the phone's own
hotspot), start and stop captures, shut the machine down, and open the live
session in the phone's browser to watch the stitch. Bluetooth carries the
control channel because wifi may not be configured yet — the first-run
chicken-and-egg that made the Livox useless away from home.

**Decisions (settled with the user, 2026-12-15):**

- **BLE GATT** (BlueZ on the edge) — standard phone-control transport,
  works with Web Bluetooth; our payloads are tiny so BLE's throughput is
  irrelevant.
- **Web app + Web Bluetooth** — one codebase, no app store. Android-only
  (iOS Safari has no Web Bluetooth); acceptable.

---

## Architecture

```
phone (Android, Chrome)                 edge (NUC today, Dell 3040 later)
┌──────────────────────┐    BLE GATT    ┌──────────────────────────────┐
│ web app (HTTPS+PWA)  │◄──────────────►│ pcv-bt-agent (daemon)         │
│  - Web Bluetooth UI  │                │  - BlueZ GATT server (D-Bus) │
│  - wifi form         │                │  - command dispatch:         │
│  - capture start/stop│                │     nmcli/netplan, systemd,  │
│  - shutdown          │                │     shutdown, status polling │
│  - "open stitch" link│                │  - config: /etc/pcv/edge.yaml│
└──────────┬───────────┘                └──────────────┬───────────────┘
           │ opens viewer URL (over wifi/hotspot)      │ controls
           ▼                                           ▼
     pcv server viewer (desktop/NAS)          pcv-forwarder (systemd)
```

**The HTTPS constraint that shapes the app side:** Web Bluetooth needs a
secure context, so the app cannot be served from the edge over plain HTTP.
It is a static page — host it on GitHub Pages (HTTPS for free), and install
it once as a PWA with a service-worker cache so it works offline in the
field with a hotspot that has no uplink. The edge never serves the app.

## BLE GATT profile

One custom service (128-bit UUID under a pcv-registered base):

| characteristic | props | payload |
|---|---|---|
| `command` | write | JSON ≤ 180 bytes (fits one MTU): `{"op":"wifi_set","ssid":"...","psk":"..."}` etc. |
| `status` | read, notify | JSON, compact keys, ≤ 180 bytes, notify on change + 1 Hz while connected |

Operations: `wifi_set {ssid, psk}`, `wifi_scan {}` (async result via status
notify), `capture_start {}` / `capture_stop {}`, `shutdown_arm {}` /
`shutdown_confirm {}` (two-step: no accidental power-offs from a pocket),
`ping {}`.

Status payload: `{"wifi":"HomeNet","ip":"192.168.0.123","cap":1,"sess":"id",
"url":"http://host:8080/?session=id","disk":73,"bat":100,"up":340}` —
`url` is the stitch-viewer link the app surfaces as a button; `disk` is the
buffer SSD fill. Keys stay short to fit the MTU; longer values truncate
gracefully.

**Pairing (implemented, `edge/pcv-bt-agent/pairing.py`):** a fixed 6-digit
passkey served by a registered BlueZ pairing agent — the phone types the
PIN, the bond is authenticated and therefore MITM-resistant (a bare
`EncryptAuthenticated` flag without an agent would fall back to Just Works,
which an attacker present at pairing time can interpose). The passkey comes
from `edge.conf` or is generated once at first boot and persisted to
`/var/lib/pcv/pairing-passkey` — printed on a label under the rig.
`AuthorizeService` scopes a bonded phone to the control service only.
The wifi password transfers inside the encrypted link. Threat model is
opportunistic proximity; the BLE surface only reaches nmcli/netplan, the
forwarder unit, and shutdown, never a shell.

## Edge agent (`edge/pcv-bt-agent/`, Python)

- Python + `dbus-fast` against BlueZ's GATT API (the well-trodden Linux
  peripheral path; Node's options are weaker here). Runs as a systemd
  service, restarts on failure.
- Config `/etc/pcv/edge.yaml`: viewer base URL (how the edge announces the
  stitch link — the pcv server's LAN address), forwarder systemd unit name,
  network backend (`nmcli` or `netplan` — the thin client will run
  NetworkManager; the NUC runs netplan, both needed for testing), buffer
  path for the disk-usage status.
- Command handlers:
  - `wifi_set` → write the connection, apply it, report success/failure +
    the acquired IP in status. `wifi_scan` → cached scan results (the
    agent keeps a background scan warm so the phone UI doesn't wait).
  - `capture_start/stop` → `systemctl start/stop pcv-forwarder.service`
    (the unit maps stop to SIGINT so the journal closes cleanly — the
    pkill -INT semantics from the runbook). New session id per start.
  - `shutdown` → arm/confirm, then `shutdown -h now`.
- No capture data flows through BLE — ever. BLE is control-plane only.

## Buffer SSD (the other half of this session's edge work)

The user's buffering rule stands: RAM buffering on the capture path, drop
on overflow — but the scratch SSD (mounted at `/mnt/pcv-buffer` on the NUC,
`LABEL=pcv-buffer`) takes the **durable artifacts**: the raw journal, `.imu`
sidecar, and forwarder logs move from the home directory to the SSD
(`--buffer-dir`), so a full capture (~10 min ≈ 3 GB journal) survives a
crash and doesn't wear the system disk. Bench first: `fio` on the USB link
(the thin client's single USB 3 port is shared with whatever else hangs off
it — need the real number before promising buffer headroom).

## Phone app (`edge/phone-app/`, static)

- Single page: status header (wifi, IP, capture state, disk), wifi form
  (SSID dropdown from `wifi_scan` + password), Start/Stop capture, "open
  stitch in browser" button (the `url` from status), shutdown (arm +
  confirm).
- Web Bluetooth connect flow, reconnect on link loss, sane errors (BT off,
  not paired, edge out of range).
- PWA manifest + service worker: after first load, fully offline.
- Hosted on GitHub Pages from this repo (`edge/phone-app/` → Pages).

## Phasing

1. **BLE agent skeleton** — GATT service up on the NUC (Intel 8260 BT,
   BlueZ needs enabling), status characteristic + ping, `pcv-bt-agent`
   systemd unit. Test: phone connects, sees status.
2. **wifi_set + capture control** — netplan + nmcli backends, forwarder
   systemd unit on the NUC, shutdown arm/confirm. Test: full field drill
   — configure hotspot wifi from the phone, start a capture, stop it,
   open the stitch, shut down.
3. **Phone app** — GitHub Pages + PWA; field drill entirely from the phone.
4. **Thin-client provisioning** (when the 3040 arrives): image it with the
   agent + forwarder unit + m.2 wifi/BT; single USB 3 port budget check
   (SSD on the port, lidar on ethernet, IMU on USB 2/internal header).

## Open questions (resolve during phase 1-2)

- Pairing UX: numeric-comparison vs Just Works on the target phones —
  test what Android offers with BlueZ and lock in the strongest that
  works without friction.
- Whether `wifi_scan` is fast enough to feel instant over BLE (BlueZ scan
  latency vs the warm-scan cache).
- The NUC's BT radio is USB-attached inside the case — range test with the
  phone at operating distance (should be fine; the thin client's m.2 card
  will have proper antennas).
