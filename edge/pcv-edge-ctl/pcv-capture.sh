#!/usr/bin/env bash
# PCV v2 unified edge capture: both VLP-16 lidars (:2368, :2369) and the BNO085 IMU
# (127.0.0.1:8765 from pcv-edge-ctl) in a single native Rust forwarder streaming
# protobuf RawBatch messages over NATS JetStream with SSD circuit-breaker spooling.
# Started/stopped by pcv-forwarder.service (triggered from the phone page).
set -euo pipefail

# Derive NATS broker URL from /etc/pcv/edge.conf (explicit nats_url: or viewer_base_url host)
nats_url=$(sed -n 's/^nats_url: *//p' /etc/pcv/edge.conf 2>/dev/null | head -1 || true)
if [[ -z "$nats_url" ]]; then
  viewer=$(sed -n 's/^viewer_base_url: *//p' /etc/pcv/edge.conf 2>/dev/null | head -1 || true)
  host=${viewer#http://}
  host=${host#https://}
  host=${host%%/*}
  host=${host%%:*}
  nats_url="nats://${host:-192.168.1.200}:4222"
fi

FORWARDER_BIN=${PCV_FORWARDER_BIN:-/usr/local/bin/pcv-edge-forwarder}
CONFIG_FILE=${PCV_FORWARDER_CONFIG:-/etc/pcv/forwarder.toml}
SPOOL_DIR=${PCV_SPOOL_DIR:-/mnt/pcv-buffer/spool}
SESSION_FILE=${PCV_SESSION_FILE:-/run/pcv-capture/session}

capture_id="walk-$(date +%F-%H%M%S)"
echo "$capture_id" > "$SESSION_FILE"
echo "v2 capture $capture_id -> $nats_url (spool: $SPOOL_DIR)"

args=(
  --capture-id "$capture_id"
  --nats-url "$nats_url"
  --spool-dir "$SPOOL_DIR"
  --skip-sensor-check
)
if [[ -f "$CONFIG_FILE" ]]; then
  args=(--config "$CONFIG_FILE" "${args[@]}")
fi

# exec so SIGTERM from `systemctl stop pcv-forwarder.service` goes directly to the forwarder,
# which flushes its final batch, drains any SSD spool, publishes CaptureStop, and exits cleanly.
exec "$FORWARDER_BIN" "${args[@]}"

