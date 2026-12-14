"""Config + status: the data the agent serves, kept MTU-small.

Status is a JSON object that must fit one BLE notification (~180 bytes) —
compact keys, values truncated, exactly the fields the phone app renders.
Built from live system state each time the characteristic is read or the
1 Hz notify timer fires while a phone is connected.
"""

from __future__ import annotations

import dataclasses
import json
import shutil
import subprocess
from pathlib import Path

from . import handlers


@dataclasses.dataclass
class AgentConfig:
    viewer_base_url: str = ""       # e.g. "http://192.168.0.10:8080" — stitch link host
    forwarder_unit: str = "pcv-forwarder.service"
    network_backend: str = "netplan"  # netplan (NUC) | nmcli (thin client)
    wifi_interface: str = "wlan0"
    buffer_path: str = "/mnt/pcv-buffer"
    # Fixed 6-digit passkey for authenticated pairing (printed on the rig
    # label). Empty = generate once and persist to /var/lib/pcv/pairing-passkey.
    pairing_passkey: str = ""

    @staticmethod
    def load(path: Path) -> "AgentConfig":
        config = AgentConfig()
        if not path.exists():
            return config
        # Plain "key: value" lines — no yaml dependency for four keys; a YAML
        # parser on the edge is one more thing to break in the field.
        for line in path.read_text().splitlines():
            line = line.strip()
            if not line or line.startswith("#") or ":" not in line:
                continue
            key, value = (part.strip() for part in line.split(":", 1))
            if hasattr(config, key):
                setattr(config, key, value)
        return config


def _unit_active(unit: str) -> bool:
    result = subprocess.run(
        ["systemctl", "is-active", "--quiet", unit], check=False
    )
    return result.returncode == 0


def _disk_percent(path: str) -> int:
    # Best-effort by contract: the buffer path may not be mounted yet — the
    # phone app shows "disk:0", it does not lose status.
    try:
        usage = shutil.disk_usage(path)
    except OSError:
        return 0
    return int(100 * usage.used / usage.total) if usage.total else 0


def build_status(config: AgentConfig, state: handlers.Handlers, session_id: str | None) -> bytes:
    """One MTU-sized status JSON. Raises nothing — status must always serve."""
    try:
        wifi = state.wifi.wifi_state()
    except Exception:  # noqa: BLE001 — status is best-effort by contract
        wifi = {"wifi": None, "ip": None}
    capture = _unit_active(config.forwarder_unit)
    status = {
        "wifi": (wifi.get("wifi") or "")[:24],
        "ip": (wifi.get("ip") or "")[:15],
        "cap": 1 if capture else 0,
        "sess": (session_id or "")[:24],
        "disk": _disk_percent(config.buffer_path),
        "shdn": state.shutdown_state(),
        "up": int(uptime_seconds()),
    }
    if config.viewer_base_url and session_id:
        status["url"] = f"{config.viewer_base_url.rstrip('/')}/?session={session_id}"[:80]
    elif config.viewer_base_url:
        status["url"] = config.viewer_base_url.rstrip("/")[:80]
    return json.dumps(status, separators=(",", ":")).encode()


def uptime_seconds() -> float:
    with open("/proc/uptime") as handle:
        return float(handle.read().split()[0])
