#!/usr/bin/env bash
# Install or update the phone control on a NetworkManager capture host (the Wyse
# 3040). Run from the repo checkout as the capture user; it uses sudo.
set -euo pipefail

here=$(dirname "$(readlink -f "$0")")
repo=$(readlink -f "$here/../..")
server=${1:-http://192.168.0.179:8080}

sudo install -d /etc/pcv /opt/pcv-edge-ctl /opt/pcv-bt-agent/pcv_bt_agent
sudo install -m 755 "$here/pcv_edge_ctl.py" /opt/pcv-edge-ctl/
# Only the parts the daemon reuses; the BlueZ agent itself stays retired.
sudo install -m 644 "$repo"/edge/pcv-bt-agent/pcv_bt_agent/{__init__,handlers,status}.py \
  /opt/pcv-bt-agent/pcv_bt_agent/

if [[ ! -e /etc/pcv/edge.conf ]]; then
  wifi=$(nmcli -t -f DEVICE,TYPE dev | sed -n 's/:wifi$//p' | head -1)
  [[ -n "$wifi" ]] || { echo "no WiFi interface found" >&2; exit 1; }
  sudo tee /etc/pcv/edge.conf >/dev/null <<CONF
viewer_base_url: $server
forwarder_unit: pcv-forwarder.service
network_backend: nmcli
wifi_interface: $wifi
buffer_path: /mnt/pcv-buffer
CONF
fi

if [[ ! -e /etc/pcv/forwarder.toml && -f "$repo/deploy/v2/forwarder.example.toml" ]]; then
  sudo install -m 644 "$repo/deploy/v2/forwarder.example.toml" /etc/pcv/forwarder.toml
fi

sudo install -m 644 "$here/pcv-edge-ctl.service" /etc/systemd/system/
sed -e "s|@USER@|$USER|" -e "s|@REPO@|$repo|" "$here/pcv-forwarder.service" \
  | sudo tee /etc/systemd/system/pcv-forwarder.service >/dev/null
# Room for the forwarders' UDP buffers: the default, 0.2 MB, loses packets when they are held up for 0.1 s.
echo "net.core.rmem_max = 8388608" | sudo tee /etc/sysctl.d/60-pcv-udp-buffer.conf >/dev/null
sudo sysctl -q -p /etc/sysctl.d/60-pcv-udp-buffer.conf
sudo systemctl daemon-reload
sudo systemctl enable pcv-edge-ctl.service
sudo systemctl restart pcv-edge-ctl.service
