"""Config + status: the data the agent serves, kept MTU-small.

Status is a JSON object that must fit one BLE notification (~180 bytes) —
compact keys, values truncated, exactly the fields the phone app renders.
Built from live system state each time the characteristic is read or the
1 Hz notify timer fires while a phone is connected.
"""

from __future__ import annotations

import contextlib
import dataclasses
import json
import os
import shutil
from pathlib import Path

from . import handlers

# The ESP32 bridge drops a status line longer than this (kPcvMaxJson - 1 in
# firmware/bno085_streamer), and one BLE notification could not carry it anyway.
STATUS_MAX_BYTES = 199


@dataclasses.dataclass
class AgentConfig:
    viewer_base_url: str = ""       # e.g. "http://192.168.0.10:8080" — stitch link host
    forwarder_unit: str = "pcv-forwarder.service"
    network_backend: str = "netplan"  # netplan (NUC) | nmcli (thin client)
    wifi_interface: str = "wlan0"
    buffer_path: str = "/mnt/pcv-buffer"
    # The capture unit writes its session id here; gone while no capture runs.
    session_file: str = "/run/pcv-capture/session"
    # Fixed 6-digit passkey for authenticated pairing (printed on the rig
    # label). Empty = generate once and persist to /var/lib/pcv/pairing-passkey.
    pairing_passkey: str = ""
    path: Path | None = None        # where load() read it; not a key of the file

    @staticmethod
    def load(path: Path) -> "AgentConfig":
        config = AgentConfig(path=path)
        if not path.exists():
            return config
        # Plain "key: value" lines — no yaml dependency for four keys; a YAML
        # parser on the edge is one more thing to break in the field.
        for line in path.read_text().splitlines():
            line = line.strip()
            if not line or line.startswith("#") or ":" not in line:
                continue
            key, value = (part.strip() for part in line.split(":", 1))
            if hasattr(config, key) and key != "path":
                setattr(config, key, value)
        # Written by hand it may lack the "http://" or end in "/". pcv-capture.sh reads the
        # same file, so the file is corrected too.
        with contextlib.suppress(handlers.CommandError, OSError):
            url = handlers.server_url(config.viewer_base_url)
            if url != config.viewer_base_url:
                config.save_server(url)
        return config

    def save_server(self, url: str) -> None:
        """Use this pcv server from now on. pcv-capture.sh reads the same file."""
        self.viewer_base_url = url
        if self.path is None:
            return
        lines = [line for line in self.path.read_text().splitlines()
                 if not line.startswith("viewer_base_url:")]
        # A new file, then a rename: the rig gets unplugged without warning.
        new = self.path.with_suffix(".new")
        with open(new, "w") as handle:
            handle.write("\n".join([f"viewer_base_url: {url}", *lines]) + "\n")
            handle.flush()
            os.fsync(handle.fileno())
        new.chmod(0o644)
        new.replace(self.path)


def read_session_id(path: str) -> str | None:
    try:
        return Path(path).read_text().strip() or None
    except OSError:
        return None


def fit_status(status: dict) -> str:
    """Serialise within STATUS_MAX_BYTES. What gives way first is what the phone
    can do without for a second: the link and session id it already shows, then
    the weakest networks of a scan, then the end of an error message."""
    status = dict(status)

    def dump() -> str:
        return json.dumps(status, separators=(",", ":"), ensure_ascii=False)

    def too_long() -> bool:
        return len(dump().encode()) > STATUS_MAX_BYTES

    for key in ("url", "sess"):
        if too_long():
            status.pop(key, None)
    for key in ("nets", "srvs"):
        while too_long() and status.get(key):
            status[key] = status[key][:-1]
    while too_long() and status.get("err"):
        status["err"] = status["err"][:-1]
    return dump()


def _disk_percent(path: str) -> int:
    # 0 means "no buffer disk", which the phone shows as a dash. An unmounted path
    # would otherwise report the system disk, and a nearly empty one would round to 0.
    if not os.path.ismount(path):
        return 0
    try:
        usage = shutil.disk_usage(path)
    except OSError:
        return 0
    return max(1, int(100 * usage.used / usage.total)) if usage.total else 0


def build_status(config: AgentConfig, state: handlers.Handlers, session_id: str | None) -> bytes:
    """One MTU-sized status JSON. Raises nothing — status must always serve."""
    try:
        wifi = state.wifi.wifi_state()
    except Exception:  # noqa: BLE001 — status is best-effort by contract
        wifi = {"wifi": None, "ip": None}
    capture = handlers.unit_state(config.forwarder_unit)
    status = {
        "wifi": (wifi.get("wifi") or "")[:24],
        "ip": (wifi.get("ip") or "")[:15],
        "cap": 1 if capture in ("active", "activating") else 0,
        "sess": (session_id or "")[:24],
        "disk": _disk_percent(config.buffer_path),
        "shdn": state.shutdown_state(),
        "up": int(uptime_seconds()),
    }
    if config.viewer_base_url and session_id:
        status["url"] = f"{config.viewer_base_url.rstrip('/')}/?session_id={session_id}"[:80]
    elif config.viewer_base_url:
        status["url"] = config.viewer_base_url.rstrip("/")[:80]
    if capture == "failed":
        status["err"] = "capture failed, see the journal"
    return fit_status(status).encode()


def uptime_seconds() -> float:
    with open("/proc/uptime") as handle:
        return float(handle.read().split()[0])
