# pcv-bt-agent

> Retired as a service. `edge/pcv-edge-ctl` still uses `handlers.py` and `status.py` from here; install
> that with `edge/pcv-edge-ctl/install.sh`. The steps below are for the old BlueZ agent.

BLE control plane for the pcv edge capture rig — see [`docs/phone-control.md`](../../docs/phone-control.md)
for the architecture and phasing. The phone app pairs once and then controls
the rig in the field: wifi network + password, capture start/stop, a
two-step shutdown, and the stitch-viewer URL surfaced in status.

## Install (edge host) — verified on the NUC 2026-12-15

```bash
set -e                          # stop at the first failure; lines below cascade otherwise
sudo apt update
sudo apt install -y bluez rfkill python3-venv   # python3-venv: without it `python3 -m venv`
                                                # fails silently and pip is never created
# The GATT server API (RegisterApplication, LEAdvertisingManager1) is gated
# behind the experimental flag on Ubuntu's bluez build — without this drop-in
# every RegisterApplication call answers UnknownMethod:
sudo mkdir -p /etc/systemd/system/bluetooth.service.d
sudo tee /etc/systemd/system/bluetooth.service.d/experimental.conf >/dev/null <<'DROPIN'
[Service]
ExecStart=
ExecStart=/usr/lib/bluetooth/bluetoothd -E
DROPIN
sudo systemctl daemon-reload
sudo systemctl enable --now bluetooth
rfkill list                     # bluetooth must show "Soft blocked: no"
sudo mkdir -p /etc/pcv /opt/pcv-bt-agent
sudo python3 -m venv /opt/pcv-bt-agent/venv      # venv must live where the unit expects it
sudo /opt/pcv-bt-agent/venv/bin/pip install --quiet "dbus-fast>=2,<3"
                                                # the pin matters: 5.x has a different API
sudo cp -r ~/pcv-bt-agent/pcv_bt_agent /opt/pcv-bt-agent/   # from the repo checkout (rsync'd)
sudo cp ~/pcv-bt-agent/pcv-bt-agent.service /etc/systemd/system/

sudo tee /etc/pcv/edge.conf >/dev/null <<'CONF'
viewer_base_url: http://192.168.0.179:8080
forwarder_unit: pcv-forwarder.service
network_backend: netplan          # netplan (NUC) | nmcli (NetworkManager hosts)
wifi_interface: wlan0
buffer_path: /mnt/pcv-buffer
pairing_passkey: 471802           # 6 digits — the label under the rig
CONF

sudo systemctl daemon-reload
sudo systemctl enable --now pcv-bt-agent
sleep 2
journalctl -u pcv-bt-agent --no-pager | tail -5
# expect: "registered on 1 adapter(s)" and no restart loop
```

Gotchas the verification itself surfaced (all already handled above):

- **python3-venv** must be installed before `python3 -m venv`, or the venv is
  created without pip and every later `pip` line fails with
  `command not found`.
- The unit sets `WorkingDirectory=/opt/pcv-bt-agent` — systemd's default cwd
  is `/`, where `python -m pcv_bt_agent` cannot find the package.
- dbus-fast is pinned `>=2,<3`; the 5.x line renamed the reply-shape the
  agent checks (`message_type` vs `message_flag`).
- **bluetoothd needs `-E`** (the drop-in above): the GATT server API on
  Ubuntu's BlueZ 5.64 answers UnknownMethod without it. The method is
  `RegisterApplication` on this build — newer upstream docs call it
  `RegisterApp`; when in doubt, `busctl introspect org.bluez
  /org/bluez/hci0 org.bluez.GattManager1` is the truth for your host.

Updating the code on the edge (the unit and package are copies, not live
checkouts):

```bash
sudo cp -r ~/pcv-bt-agent/pcv_bt_agent /opt/pcv-bt-agent/
sudo cp ~/pcv-bt-agent/pcv-bt-agent.service /etc/systemd/system/
sudo systemctl daemon-reload && sudo systemctl restart pcv-bt-agent
```

Config `/etc/pcv/edge.conf` (plain `key: value` lines):

```
viewer_base_url: http://192.168.0.10:8080   # the pcv server the phone opens for the stitch
forwarder_unit: pcv-forwarder.service
network_backend: netplan                     # netplan (NUC) | nmcli (NetworkManager hosts)
wifi_interface: wlan0
buffer_path: /mnt/pcv-buffer
pairing_passkey: 123456                      # optional: 6 digits, else generated once
```

**Pairing passkey:** the phone must type a 6-digit PIN to bond — fixed
authenticated pairing (MITM-resistant; without it BlueZ falls back to Just
Works, which an attacker present at pairing time can interpose). If
`pairing_passkey` is not set, the agent generates one at first boot, stores
it at `/var/lib/pcv/pairing-passkey` (0600), logs it — write it on a label
under the rig. It never changes after that. Authorization-only pairing is
refused: the passkey is the only bond path.

Run:

```bash
sudo systemctl enable --now pcv-bt-agent
journalctl -u pcv-bt-agent -f   # "registered on 1 adapter(s)" = GATT + advert live
```

## Testing

- Unit tests: `python3 -m pytest tests/` (no BT stack needed — handlers,
  status sizing, wifi validation, the shutdown arm/confirm latch).
- End-to-end: any BLE scanner app (nRF Connect) sees `pcv-edge`; pairing
  exposes the `9c02f0aa-…5b01` service. Both characteristics require
  authenticated encryption — an unpaired scanner gets nothing.
- Phone: the web app (edge/phone-app, hosted on HTTPS per the plan) drives
  the same ops over Web Bluetooth.

## Security notes

- Link encryption + authenticated pairing are enforced by the
  characteristics themselves (`encrypt-authenticated`): an unpaired phone
  gets nothing — not even status. The fixed passkey makes the bond itself
  MITM-resistant; `AuthorizeService` scopes a bonded phone to the pcv
  control service only.
- The command characteristic is the ONLY phone->edge input; ops are a fixed
  dispatch table (`handlers.OPS`), never a shell.
- The wifi password crosses inside the encrypted, authenticated BLE link;
  the netplan drop-in it produces is `chmod 600`.
- Shutdown requires arm + confirm within 15 s (a pocket dial cannot power the
  rig down). Expiry is enforced server-side, in `Handlers.shutdown_state`.
