#!/usr/bin/env bash
# Verify (and, for the eno1 sensor, apply+commit) VLP-16 data destinations.
#
# Settings POSTed via the web API live in RAM only — they must be committed
# with POST /cgi/save (data "submit") to survive a power cycle. The VLP-16
# Lite (b) was re-IP'd and committed this way on 2026-12-15 and now boots
# at 192.168.2.201 with its data aimed at 192.168.2.100:2369 (verified
# across a power cycle). The eno1 sensor (a) still needs one apply+commit:
#
#   a = original VLP-16  on eno1, 192.168.1.201 -> data to 192.168.1.100:2368
#   b = VLP-16 Lite-A    on USB NIC enxa0cec812adfa, 192.168.2.201
#                           -> data to 192.168.2.100:2369
#
# Each forwarder binds its own NIC address (--udp-bind-address), so a sensor
# that somehow reverted to broadcast is a clean empty channel, never
# cross-contamination.
#
# Usage: velodyne-bringup.sh check   (default — verify both sensors)
#        velodyne-bringup.sh save-a  (apply a's host settings + commit to flash;
#                                     run once, then power-cycle a to verify)
set -u

check_one() {
  local name=$1 ip=$2 host=$3 port=$4
  local settings info
  settings=$(curl -s -m 5 "http://$ip/cgi/settings.json" 2>/dev/null) || true
  if [ -z "${settings:-}" ]; then
    echo "[$name] sensor at $ip not answering — powered on?"
    return 1
  fi
  info=$(curl -s -m 5 "http://$ip/cgi/info.json" | tr ',' '\n' | grep -E '"model"|"serial"' | tr -d ' "')
  if echo "$settings" | grep -q "\"addr\":\"$host\",\"dport\":\"$port\""; then
    echo "[$name] OK -> $host:$port   ($info)"
    return 0
  fi
  echo "[$name] WRONG host settings — got:"
  echo "$settings" | tr ',' '\n' | grep -E '"addr"|"dport"' | tr -d ' "'
  return 1
}

save_a() {
  local ip=192.168.1.201
  for _ in $(seq 1 20); do
    curl -s -m 5 -X POST -d "addr=192.168.1.100&dport=2368&tport=8308" \
      "http://$ip/cgi/setting/host" >/dev/null 2>&1 && break
    sleep 3   # sensor may still be spinning up (~40 s after power)
  done
  curl -s -m 8 --data "submit" -w "save:%{http_code}\n" "http://$ip/cgi/save"
  check_one a "$ip" 192.168.1.100 2368
  echo "[a] committed — power-cycle the sensor once and re-run '$0 check' to verify persistence."
}

case "${1:-check}" in
  check)  rc=0
          check_one a 192.168.1.201 192.168.1.100 2368 || rc=1
          check_one b 192.168.2.201 192.168.2.100 2369 || rc=1
          exit $rc ;;
  save-a) save_a ;;
  *) echo "usage: $0 [check|save-a]" >&2; exit 2 ;;
esac
