#!/usr/bin/env bash
# Re-apply VLP-16 data destinations after every sensor power-cycle.
#
# Both dual-head sensors sit at factory 192.168.1.201 and neither firmware
# persists web-API settings across a power cycle (host.addr reverts to
# 255.255.255.255 — docs/issues/2026_07_17_vlp16_host_dest_not_persisted.md —
# and net.addr POSTs revert too, measured on the VLP-16 Lite). So every boot:
#
#   a = original VLP-16  on eno1            -> data to 192.168.1.100:2368
#   b = VLP-16 Lite-A    on enxa0cec812adfa -> data to 192.168.1.102:2369
#
# The two same-IP sensors are separated by NIC: plain HTTP goes to the eno1
# sensor (a /32 route in 60-velodyne.yaml pins 192.168.1.201 to eno1), and
# curl --interface enxa0cec812adfa reaches the Lite (b). The forwarders bind
# their own NIC address (--udp-bind-address), so a sensor that reverted to
# broadcast mid-capture is a clean empty channel, never cross-contamination.
#
# Usage: velodyne-bringup.sh a|b|all
set -u

SENSOR_IP=192.168.1.201

apply_one() {
  local name=$1 iface=$2 host=$3 port=$4
  local ok=0
  for _ in $(seq 1 20); do
    if curl -s -m 5 --interface "$iface" -X POST \
        -d "addr=$host&dport=$port&tport=8308" \
        "http://$SENSOR_IP/cgi/setting/host" >/dev/null 2>&1; then
      ok=1
      break
    fi
    sleep 3   # sensor may still be spinning up (~40 s after power)
  done
  if [ "$ok" != 1 ]; then
    echo "[$name] sensor not answering on $iface — powered on?"
    return 1
  fi
  local verify
  verify=$(curl -s -m 5 --interface "$iface" "http://$SENSOR_IP/cgi/settings.json" | \
    tr ',' '\n' | grep -E '"addr"|"dport"' | tr -d ' "')
  local info
  info=$(curl -s -m 5 --interface "$iface" "http://$SENSOR_IP/cgi/info.json" | \
    tr ',' '\n' | grep -E '"model"|"serial"' | tr -d ' "')
  if echo "$verify" | grep -q "addr:$host" && echo "$verify" | grep -q "dport:$port"; then
    echo "[$name] OK -> $host:$port   ($info)"
    return 0
  fi
  echo "[$name] FAILED verify — host settings did not apply:"
  echo "$verify"
  return 1
}

case "${1:-all}" in
  a)   apply_one a eno1 192.168.1.100 2368 ;;
  b)   apply_one b enxa0cec812adfa 192.168.1.102 2369 ;;
  all) apply_one a eno1 192.168.1.100 2368
       apply_one b enxa0cec812adfa 192.168.1.102 2369 ;;
  *) echo "usage: $0 a|b|all" >&2; exit 2 ;;
esac
