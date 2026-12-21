#!/usr/bin/env bash
# One capture of the dual VLP-16 head: sensor A with the IMU, sensor B without.
# Run by pcv-forwarder.service, which the phone page starts and stops. The IMU
# comes from pcv-edge-ctl, which owns the serial port and dials $IMU_PORT.
set -euo pipefail

# The server the phone page found or was given: http://host:port
server=$(sed -n 's/^viewer_base_url: *//p' /etc/pcv/edge.conf)
server_b=$server
# One server process on a Wyse 5070 cannot keep up with two lidars live, so it runs a
# second one on 8081 (docs/wyse-5070-server-node.md). Any other server gets both.
if [[ $server == *:8080 ]] && curl -sf -m 4 "${server%:8080}:8081/healthz" | grep -q ingestFormats; then
  server_b=${server%:8080}:8081
fi
SPOOL_DIR=${PCV_SPOOL_DIR:-/mnt/pcv-buffer/pcv-spool}
SESSION_FILE=${PCV_SESSION_FILE:-/run/pcv-capture/session}
IMU_PORT=8765

cd "$(dirname "$(readlink -f "$0")")/../.."
PATH="$(ls -d "$HOME"/.nvm/versions/node/v*/bin | sort -V | tail -1):$PATH"

# The IMU and lidar clocks are unrelated, so their offset is measured per capture.
measured=$(node --import tsx scripts/measure-deskew-offset.ts --imu-port "$IMU_PORT" --wait-secs 20)
offset=$(sed -n 's/^imu_us = lidar_us + //p' <<<"$measured")
[[ -n "$offset" ]] || { echo "no deskew offset in: $measured" >&2; exit 1; }

session="walk-$(date +%F-%H%M%S)"
echo "$session-a" > "$SESSION_FILE"
echo "capture $session, imu offset $offset us, a to $server, b to $server_b"

common=(--calibration-file vlp16-calibration.json --spool-dir "$SPOOL_DIR")
# exec, so $! is node itself and not a shell around it
(exec node --import tsx src/vlp16-forwarder.ts --session-id "$session-a" "${common[@]}" \
  --server-url "ws://${server#http://}/ws/ingest" \
  --udp-bind-address 192.168.1.100 --imu-tcp "127.0.0.1:$IMU_PORT" \
  --imu-deskew-yaw-axis z --imu-deskew-sign 1 --imu-deskew-offset-us "$offset" \
  --imu-gravity-tau-ms 1500 --lidar-from-imu-xyzw -0.382683,0,0,0.923880) &
a=$!
(exec node --import tsx src/vlp16-forwarder.ts --session-id "$session-b" "${common[@]}" \
  --server-url "ws://${server_b#http://}/ws/ingest" \
  --udp-port 2369 --udp-bind-address 192.168.2.100) &
b=$!

# Both have to survive the start. After that, one dying must not take the other's
# half of the walk with it, so the unit runs until both are gone.
sleep 8
kill -0 "$a" && kill -0 "$b" || { echo "a forwarder died at the start" >&2; exit 1; }
wait "$a" "$b"
