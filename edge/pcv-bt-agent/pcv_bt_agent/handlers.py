"""Command handlers: JSON ops in, results out. Pure Python — no D-Bus.

Each handler returns a dict merged into the status notify, or raises
CommandError with a short user-facing message. Kept free of BlueZ so the
dispatch table is unit-testable without a BT stack, and so the network
backend (nmcli vs netplan) is a config choice, not a code fork.

Shutdown is two-step (arm then confirm) so a pocket dial can't power the
rig down: the arm is announced in status ("shdn":1) and expires after 15 s.
"""

from __future__ import annotations

import http.client
import ipaddress
import json
import os
import re
import socket
import subprocess
import time
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

# Ops the agent understands; anything else is an unknown-op error surfaced to
# the app (typos in the phone UI show up as a message instead of silence).
OPS = ("ping", "wifi_scan", "wifi_set", "server_find", "server_set", "capture_start", "capture_stop",
       "shutdown_arm", "shutdown_confirm")

SHUTDOWN_ARM_TIMEOUT_S = 15.0
SERVER_PORT = 8080


class CommandError(Exception):
    """A user-facing failure (the message crosses BLE to the app)."""


def _run(argv: list[str], timeout: float = 30.0) -> str:
    try:
        result = subprocess.run(
            argv, capture_output=True, text=True, timeout=timeout, check=False,
            env={**os.environ, "LC_ALL": "C.UTF-8"},  # else nmcli prints "Dan's" with a curly ' as "Dan?s"
        )
    except subprocess.TimeoutExpired as error:
        # Not the exception's own text: it quotes argv, which can hold a WiFi password.
        raise CommandError(f"{argv[0]} took longer than {timeout:.0f} s") from error
    if result.returncode != 0:
        # nmcli ends with a "Hint: use journalctl ..." line; the reason is above it.
        detail = [line for line in (result.stderr or result.stdout).strip().splitlines()
                  if not line.startswith("Hint:")]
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
        """Join `ssid`; an empty psk means the saved password, or an open network.

        Not `nmcli dev wifi connect`: for a network that already has a profile it
        fails with "key-mgmt: property is missing" (nmcli 1.52). The network gets a
        new profile, and an older one for it goes only once the new one has joined,
        so a mistyped password cannot cost the rig a network that worked.
        """
        if not ssid or len(ssid.encode()) > 32:
            raise CommandError("bad ssid")
        if psk and len(psk.encode()) not in range(8, 64):
            raise CommandError("psk must be 8-63 chars")
        saved = self._saved_profiles(ssid)
        if saved and not psk:
            self._activate(saved[0])
            return
        previous = _run(["nmcli", "-g", "GENERAL.CON-UUID", "dev", "show", self.interface]).strip()
        security = ["wifi-sec.key-mgmt", self._key_mgmt(ssid), "wifi-sec.psk", psk] if psk else []
        added = _run(["nmcli", "con", "add", "type", "wifi", "con-name", ssid,
                      "ifname", self.interface, "ssid", ssid, *security])
        match = re.search(r"\(([0-9a-f-]{36})\)", added)
        if not match:
            raise CommandError("could not save the network")
        try:
            self._activate(match[1])
        except CommandError as error:
            _run(["nmcli", "con", "delete", "uuid", match[1]])
            if previous:
                try:
                    self._activate(previous)
                except CommandError:
                    pass  # NetworkManager keeps trying the saved networks by itself
            if "Secrets were required" in str(error):
                raise CommandError(f"wrong password for {ssid}") from error
            raise
        for uuid in saved:
            _run(["nmcli", "con", "delete", "uuid", uuid])

    def _activate(self, uuid: str) -> None:
        _run(["nmcli", "-w", "45", "con", "up", "uuid", uuid, "ifname", self.interface], timeout=60.0)

    def _saved_profiles(self, ssid: str) -> list[str]:
        uuids = [line.split(":", 1)[0]
                 for line in _run(["nmcli", "-g", "UUID,TYPE", "con", "show"]).splitlines()
                 if line.endswith(":802-11-wireless")]
        return [uuid for uuid in uuids
                if _run(["nmcli", "-e", "no", "-g", "802-11-wireless.ssid", "con", "show", uuid])
                .rstrip("\n") == ssid]

    def _key_mgmt(self, ssid: str) -> str:
        """`sae` for a network that offers only WPA3, else `wpa-psk`."""
        seen = _run(["nmcli", "-e", "no", "-g", "SSID,SECURITY", "dev", "wifi", "list",
                     "ifname", self.interface])
        offers = [line[len(ssid) + 1:].split() for line in seen.splitlines()
                  if line.startswith(f"{ssid}:")]
        return "sae" if offers and all(o == ["WPA3"] for o in offers) else "wpa-psk"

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


def _iw_text(escaped: str) -> str:
    """iw writes every byte outside printable ASCII as \\xNN; a hidden network is all \\x00."""
    raw = re.sub(rb"\\x([0-9a-f]{2})", lambda m: bytes.fromhex(m[1].decode()), escaped.encode())
    return raw.decode(errors="replace").strip("\0")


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
                entry["ssid"] = _iw_text(line.split("SSID:", 1)[1].strip())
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


def _pcv_server(base_url: str) -> str | None:
    """Which pcv server answers there: its instance id (its URL if it has none), or None."""
    try:
        with urllib.request.urlopen(f"{base_url.rstrip('/')}/healthz", timeout=4.0) as reply:
            health = json.loads(reply.read(65536))
    except (OSError, ValueError, http.client.HTTPException):
        return None  # HTTPException: something that does not speak HTTP on that port
    if not isinstance(health, dict) or "ingestFormats" not in health:
        return None
    return str(health.get("instance") or base_url)


def _find_servers(interface: str) -> list[str]:
    """The pcv servers on the rig's own network. At most a /24 of it is tried.

    A server on both cable and WiFi has two addresses; the one that answers faster counts.
    """
    # "3: wlan0    inet 192.168.0.110/24 brd ..."
    fields = _run(["ip", "-4", "-o", "addr", "show", "dev", interface]).split()
    if len(fields) < 4:
        raise CommandError("the rig is not on a network")
    own = ipaddress.ip_interface(fields[3])
    network = own.network
    if network.prefixlen < 24:
        network = ipaddress.ip_network(f"{own.ip}/24", strict=False)

    def is_open(host: str) -> bool:
        try:
            socket.create_connection((host, SERVER_PORT), timeout=1.5).close()
        except OSError:
            return False
        return True

    hosts = [str(host) for host in network.hosts() if host != own.ip]
    with ThreadPoolExecutor(max_workers=64) as pool:
        answering = [host for host, answers in zip(hosts, pool.map(is_open, hosts)) if answers]

    # One at a time and the best of three, so the times can be compared.
    fastest: dict[str, tuple[float, str]] = {}
    for host in answering:
        url = f"http://{host}:{SERVER_PORT}"
        for _ in range(3):
            started = time.monotonic()
            server = _pcv_server(url)
            if server is None:
                break
            fastest[server] = min(fastest.get(server, (float("inf"), "")), (time.monotonic() - started, url))
    return [url for _, url in fastest.values()]


def server_url(text: str) -> str:
    """"192.168.0.126", "host:9000" or a whole URL, as http://host:port."""
    match = re.fullmatch(r"(?:http://)?([A-Za-z0-9.-]+)(?::(\d{1,5}))?/?", text.strip())
    if not match:
        raise CommandError("bad server address")
    return f"http://{match[1]}:{match[2] or SERVER_PORT}"


def unit_state(unit: str) -> str:
    """systemd's word for it: active, activating, inactive, failed, ..."""
    result = subprocess.run(
        ["systemctl", "is-active", unit], capture_output=True, text=True, check=False
    )
    return result.stdout.strip()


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
            return {**state, "joined": 1}, f"wifi_set: joined {ssid!r}"
        if op in ("server_find", "server_set") and self.capturing():
            # The running forwarders would stay with the old server.
            raise CommandError("stop the capture first")
        if op == "server_find":
            return self._find_server()
        if op == "server_set":
            url = server_url(str(payload.get("host", "")))
            if not _pcv_server(url):
                raise CommandError(f"no pcv server at {url.removeprefix('http://')}")
            self.config.save_server(url)
            return {"url": url}, f"server_set: {url}"
        if op == "capture_start":
            if self.capturing():
                return {"cap": 1}, "capture_start: already running"
            # The forwarders exit if the server is away when a capture starts, and
            # the phone would show "recording", then "stopped".
            if not _pcv_server(self.config.viewer_base_url):
                found, _ = self._find_server()
                if len(found["srvs"]) != 1:
                    raise CommandError("capture not started: " + (
                        "several pcv servers here, pick one" if found["srvs"]
                        else "pcv server unreachable"))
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

    def capturing(self) -> bool:
        return unit_state(self.config.forwarder_unit) in ("active", "activating")

    def _find_server(self) -> tuple[dict, str]:
        """Look for servers on the current network, and use it if there is just one."""
        servers = _find_servers(self.config.wifi_interface)
        result: dict = {"srvs": [url.removeprefix("http://") for url in servers]}
        if len(servers) == 1:
            self.config.save_server(servers[0])
            result["url"] = servers[0]
        return result, f"server_find: {result['srvs']}"

    def shutdown_state(self) -> int:
        if self.shutdown_armed_at is None:
            return 0
        if time.monotonic() - self.shutdown_armed_at > SHUTDOWN_ARM_TIMEOUT_S:
            self.shutdown_armed_at = None
            return 0
        return 1
