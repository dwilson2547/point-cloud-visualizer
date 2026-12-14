# pcv-bt-agent

BLE control plane for the pcv edge capture rig — see [`docs/phone-control.md`](../../docs/phone-control.md)
for the architecture and phasing. The phone app pairs once and then controls
the rig in the field: wifi network + password, capture start/stop, a
two-step shutdown, and the stitch-viewer URL surfaced in status.

## Install (edge host)

```bash
sudo apt install -y bluez rfkill
sudo systemctl enable --now bluetooth
rfkill list                      # confirm bluetooth is "unblocked"
sudo mkdir -p /etc/pcv /opt/pcv-bt-agent
# venv must live where the systemd unit expects it:
python3 -m venv /opt/pcv-bt-agent/venv
/opt/pcv-bt-agent/venv/bin/pip install dbus-fast
sudo cp -r pcv_bt_agent /opt/pcv-bt-agent/
sudo cp pcv-bt-agent.service /etc/systemd/system/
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
