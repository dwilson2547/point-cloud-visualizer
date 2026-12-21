"""Command handlers: JSON ops in, results out. Pure Python — no D-Bus.

Each handler returns a dict merged into the status notify, or raises
CommandError with a short user-facing message. Kept free of BlueZ so the
dispatch table is unit-testable without a BT stack, and so the network
backend (nmcli vs netplan) is a config choice, not a code fork.

Shutdown is two-step (arm then confirm) so a pocket dial can't power the
rig down: the arm is announced in status ("shdn":1) and expires after 15 s.
"""

from __future__ import annotations

import re
import subprocess
import time
import urllib.request
from pathlib import Path

# Ops the agent understands; anything else is an unknown-op error surfaced to
# the app (typos in the phone UI show up as a message instead of silence).
OPS = ("ping", "wifi_scan", "wifi_set", "capture_start", "capture_stop", "shutdown_arm", "shutdown_confirm")

SHUTDOWN_ARM_TIMEOUT_S = 15.0


class CommandError(Exception):
    """A user-facing failure (the message crosses BLE to the app)."""


def _run(argv: list[str], timeout: float = 30.0) -> str:
    result = subprocess.run(
        argv, capture_output=True, text=True, timeout=timeout, check=False
    )
    if result.returncode != 0:
        detail = (result.stderr or result.stdout).strip().splitlines()
        raise CommandError(detail[-1][:120] if detail else f"{argv[0]} failed ({result.returncode})")
    return result.stdout


class NetplanBackend:
    """WiFi via netplan + systemd-networkd + wpa_supplicant (the NUC's stack).

    Writes a single drop-in (60-pcv-bt-wifi.yaml) that owns the wlan netdev:
    re-running wifi_set overwrites it, so the rig has exactly one BT-managed
    wifi connection and netplan apply is atomic across the file.
    """

    def __init__(self, interface: str = "wlan0"):
        self.interface = interface
        self.path = Path("/etc/netplan/60-pcv-bt-wifi.yaml")

    def scan(self) -> list[dict]:
        # iw scan is the only dependency-free option on networkd hosts;
        # keep the raw output — parsing SSIDs is done by the caller (status.py)
        # so this stays a thin transport.
        return _parse_iw_scan(_run(["iw", "dev", self.interface, "scan"]))

    def set_wifi(self, ssid: str, psk: str) -> None:
        if not ssid or len(ssid.encode()) > 32:
            raise CommandError("bad ssid")
        if len(psk.encode()) not in range(8, 64):
            raise CommandError("psk must be 8-63 chars")
        yaml = (
            "network:\n"
            "  version: 2\n"
            "  renderer: networkd\n"
            f'  wifis:\n    {self.interface}:\n      dhcp4: true\n'
            f'      access-points:\n        "{ssid}":\n          password: "{psk}"\n'
        )
        self.path.write_text(yaml)
        _run(["chmod", "600", str(self.path)])  # netplan refuses world-readable psk files
        _run(["netplan", "apply"], timeout=60.0)

    def wifi_state(self) -> dict:
        try:
            state = _run(["networkctl", "status", self.interface, "--no-pager"], timeout=10.0)
        except CommandError:
            return {"wifi": None, "ip": None}
        ssid, ip = None, None
        for line in state.splitlines():
            if "SSID:" in line:
                ssid = line.split("SSID:", 1)[1].strip().strip('"')
            if "Address:" in line:
                candidate = line.split("Address:", 1)[1].strip()
                if candidate not in ("n/a", ""):
                    ip = candidate
        return {"wifi": ssid, "ip": ip}


class NetworkManagerBackend:
    """WiFi via nmcli (the Wyse 3040 runs NetworkManager)."""

    def __init__(self, interface: str = "wlan0"):
        self.interface = interface

    def scan(self) -> list[dict]:
        return _parse_iw_scan(_run(["iw", "dev", self.interface, "scan"]))

    def set_wifi(self, ssid: str, psk: str) -> None:
        _run(
            ["nmcli", "dev", "wifi", "connect", ssid, "password", psk, "ifname", self.interface],
            timeout=60.0,
        )

    def wifi_state(self) -> dict:
        try:
            # -g prints bare values, one line per field (-t -f would prefix each
            # with its name: "GENERAL.CONNECTION:HomeNet").
            lines = _run(
                ["nmcli", "-e", "no", "-g", "GENERAL.CONNECTION,IP4.ADDRESS",
                 "dev", "show", self.interface],
                timeout=10.0,
            ).splitlines()
        except CommandError:
            return {"wifi": None, "ip": None}
        ssid = lines[0].strip() if lines else ""
        ip = lines[1].split("/")[0].strip() if len(lines) > 1 else ""
        return {"wifi": None if ssid in ("", "--") else ssid, "ip": ip or None}


def _parse_iw_scan(raw: str) -> list[dict]:
    ssids: list[dict] = []
    # Each access point starts with "BSS <mac>" in column 0. The indented
    # "BSS Load:" inside an entry is not a boundary, and not every AP sends it.
    for block in re.split(r"^BSS ", raw, flags=re.MULTILINE):
        lines = block.splitlines()
        if not lines or not lines[0].strip():
            continue
        entry: dict = {}
        for line in lines[1:]:
            if "SSID:" in line:
                entry["ssid"] = line.split("SSID:", 1)[1].strip()
            if "signal:" in line:
                try:
                    entry["dbm"] = int(float(line.split("signal:", 1)[1].split()[0]))
                except ValueError:
                    pass
        if entry.get("ssid"):
            ssids.append(entry)
    # Strongest first, unique by SSID (an AP broadcasts many BSS entries).
    seen: set[str] = set()
    ordered = []
    for entry in sorted(ssids, key=lambda e: -e.get("dbm", -999)):
        if entry["ssid"] not in seen:
            seen.add(entry["ssid"])
            ordered.append(entry)
    return ordered


def _require_server(base_url: str) -> None:
    """The forwarders exit if the server is away when a capture starts, so say so
    here: the phone would otherwise show "recording" and then "stopped"."""
    if not base_url:
        return
    try:
        urllib.request.urlopen(f"{base_url.rstrip('/')}/sessions", timeout=4.0).close()
    except (OSError, ValueError) as error:
        raise CommandError("capture not started: pcv server unreachable") from error


class Handlers:
    """Dispatch table state: config, backends, the armed-shutdown latch."""

    def __init__(self, config):
        self.config = config
        backend = config.network_backend
        if backend == "netplan":
            self.wifi = NetplanBackend(config.wifi_interface)
        elif backend == "nmcli":
            self.wifi = NetworkManagerBackend(config.wifi_interface)
        else:
            raise ValueError(f"unknown network backend {backend!r}")
        self.wifi_scan_cache: list[dict] = []
        self.shutdown_armed_at: float | None = None

    # Returns (result-merged-into-status, log line).
    def dispatch(self, op: str, payload: dict) -> tuple[dict, str]:
        if op == "ping":
            return {}, "ping"
        if op == "wifi_scan":
            self.wifi_scan_cache = self.wifi.scan()
            return {"nets": [e["ssid"] for e in self.wifi_scan_cache[:12]]}, (
                f"wifi_scan: {len(self.wifi_scan_cache)} networks"
            )
        if op == "wifi_set":
            ssid = str(payload.get("ssid", ""))
            psk = str(payload.get("psk", ""))
            self.wifi.set_wifi(ssid, psk)
            state = self.wifi.wifi_state()
            return state, f"wifi_set: joined {ssid!r}"
        if op == "capture_start":
            _require_server(self.config.viewer_base_url)
            _run(["systemctl", "start", self.config.forwarder_unit])
            return {"cap": 1}, "capture_start"
        if op == "capture_stop":
            _run(["systemctl", "stop", self.config.forwarder_unit])
            return {"cap": 0}, "capture_stop"
        if op == "shutdown_arm":
            self.shutdown_armed_at = time.monotonic()
            return {"shdn": 1}, "shutdown armed"
        if op == "shutdown_confirm":
            armed = self.shutdown_armed_at
            self.shutdown_armed_at = None
            if armed is None or time.monotonic() - armed > SHUTDOWN_ARM_TIMEOUT_S:
                raise CommandError("shutdown not armed or expired")
            _run(["shutdown", "-h", "now"])
            return {}, "shutdown confirmed"
        raise CommandError(f"unknown op {op!r}")

    def shutdown_state(self) -> int:
        if self.shutdown_armed_at is None:
            return 0
        if time.monotonic() - self.shutdown_armed_at > SHUTDOWN_ARM_TIMEOUT_S:
            self.shutdown_armed_at = None
            return 0
        return 1
