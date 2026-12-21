import http.server
import json
import socket
import threading
import time
from pathlib import Path
from unittest.mock import patch

import pytest

from pcv_bt_agent import handlers as handlers_module
from pcv_bt_agent import PCV_CHAR_COMMAND, PCV_CHAR_STATUS, PCV_CONTROL_SERVICE
from pcv_bt_agent.handlers import Handlers, NetplanBackend, NetworkManagerBackend, _parse_iw_scan, _run, CommandError
from pcv_bt_agent.status import STATUS_MAX_BYTES, AgentConfig, _disk_percent, build_status, fit_status, read_session_id


class Config(AgentConfig):
    def __init__(self):
        super().__init__()
        self.network_backend = "netplan"
        self.viewer_base_url = "http://192.168.0.10:8080"


def make_handlers() -> Handlers:
    return Handlers(Config())


@pytest.fixture(autouse=True)
def no_capture_running():
    with patch("pcv_bt_agent.handlers.unit_state", return_value="inactive"):
        yield


# --- uuids: one base, sequential chars ---

def test_uuids_share_one_base_and_distinct_ends() -> None:
    assert PCV_CONTROL_SERVICE.endswith("5b01")
    assert PCV_CHAR_COMMAND.endswith("5b02")
    assert PCV_CHAR_STATUS.endswith("5b03")
    assert PCV_CONTROL_SERVICE[:-4] == PCV_CHAR_COMMAND[:-4] == PCV_CHAR_STATUS[:-4]


# --- op dispatch ---

def test_ping_is_a_no_op() -> None:
    result, logline = make_handlers().dispatch("ping", {})
    assert result == {} and logline == "ping"


def test_unknown_op_raises_user_facing() -> None:
    with pytest.raises(CommandError, match="unknown op"):
        make_handlers().dispatch("nuke", {})


def test_shutdown_requires_arm_then_confirm_within_window() -> None:
    handlers = make_handlers()
    with pytest.raises(CommandError, match="not armed"):
        handlers.dispatch("shutdown_confirm", {})
    handlers.dispatch("shutdown_arm", {})
    assert handlers.shutdown_state() == 1
    with patch("pcv_bt_agent.handlers._run") as run:
        result, _ = handlers.dispatch("shutdown_confirm", {})
    run.assert_called_once_with(["shutdown", "-h", "now"])
    assert result == {}


def test_expired_arm_does_not_shutdown() -> None:
    handlers = make_handlers()
    handlers.dispatch("shutdown_arm", {})
    handlers.shutdown_armed_at -= 60.0  # simulate the arm window lapsing
    with patch("pcv_bt_agent.handlers._run") as run:
        with pytest.raises(CommandError, match="expired"):
            handlers.dispatch("shutdown_confirm", {})
    run.assert_not_called()
    assert handlers.shutdown_state() == 0


def test_capture_start_and_stop_control_the_unit() -> None:
    handlers = make_handlers()
    with patch("pcv_bt_agent.handlers._run") as run, \
         patch("pcv_bt_agent.handlers._pcv_server", return_value="id") as check:
        handlers.dispatch("capture_start", {})
        handlers.dispatch("capture_stop", {})
    calls = [c.args[0] for c in run.call_args_list]
    assert calls == [["systemctl", "start", "pcv-forwarder.service"],
                     ["systemctl", "stop", "pcv-forwarder.service"]]
    check.assert_called_once_with("http://192.168.0.10:8080")


@pytest.mark.parametrize("state", ["active", "activating"])
def test_a_running_capture_keeps_its_server(state) -> None:
    handlers = make_handlers()
    with patch("pcv_bt_agent.handlers.unit_state", return_value=state), \
         patch("pcv_bt_agent.handlers._run") as run, patch("pcv_bt_agent.handlers._pcv_server") as check:
        assert handlers.dispatch("capture_start", {})[0] == {"cap": 1}
        for op in ("server_find", "server_set"):
            with pytest.raises(CommandError, match="stop the capture"):
                handlers.dispatch(op, {"host": "192.168.0.20"})
    run.assert_not_called()
    check.assert_not_called()
    assert handlers.config.viewer_base_url == "http://192.168.0.10:8080"


# --- the server: found on the rig's network, or typed in ---

class FakeServer(http.server.BaseHTTPRequestHandler):
    """/healthz as the pcv server answers it (src/server.ts), or as something else."""
    body = b'{"ok":true,"ingestFormats":["xyz32"]}'
    delay = 0.0

    def do_GET(self) -> None:
        time.sleep(self.delay)
        self.send_response(200 if self.path == "/healthz" else 404)
        self.end_headers()
        self.wfile.write(self.body)

    def log_message(self, *args) -> None:
        pass


@pytest.fixture
def serve(monkeypatch):
    """Start fake servers on loopback addresses, all on one free port."""
    running = []

    def start(host: str, body: bytes = FakeServer.body, delay: float = 0.0) -> None:
        port = running[0].server_port if running else 0
        server = http.server.ThreadingHTTPServer((host, port), type("H", (FakeServer,), {"body": body, "delay": delay}))
        threading.Thread(target=server.serve_forever, daemon=True).start()
        running.append(server)
        monkeypatch.setattr("pcv_bt_agent.handlers.SERVER_PORT", server.server_port)

    yield start
    for server in running:
        server.shutdown()
        server.server_close()


def on_network(address: str):
    """`ip -4 -o addr show` for a rig with this address; other commands do nothing."""
    return patch("pcv_bt_agent.handlers._run", side_effect=lambda argv, **kw:
                 f"3: wlx0    inet {address} brd 127.0.9.255 scope global wlx0" if argv[0] == "ip" else "")


def test_start_moves_to_the_only_server_on_a_new_network(serve, tmp_path) -> None:
    serve("127.0.9.20")
    serve("127.0.9.30", b"<html>a printer</html>")
    conf = tmp_path / "edge.conf"
    conf.write_text("viewer_base_url: http://127.0.8.1:9\nnetwork_backend: nmcli\nwifi_interface: wlx0\n")
    config = AgentConfig.load(conf)
    with on_network("127.0.9.10/24") as run:
        Handlers(config).dispatch("capture_start", {})
    assert run.call_args.args[0] == ["systemctl", "start", "pcv-forwarder.service"]
    reloaded = AgentConfig.load(conf)
    assert reloaded.viewer_base_url.startswith("http://127.0.9.20:")
    assert (reloaded.network_backend, reloaded.wifi_interface) == ("nmcli", "wlx0")
    assert conf.read_text().count("viewer_base_url") == 1


@pytest.mark.parametrize("hosts, message", [([], "server unreachable"), (["127.0.9.20", "127.0.9.21"], "pick one")])
def test_start_refuses_without_exactly_one_server(serve, hosts, message) -> None:
    for host in hosts:
        serve(host)
    handlers = make_handlers()
    handlers.config.viewer_base_url = "http://127.0.8.1:9"
    with on_network("127.0.9.10/24") as run:
        with pytest.raises(CommandError, match=message):
            handlers.dispatch("capture_start", {})
    assert all(call.args[0][0] == "ip" for call in run.call_args_list)
    assert handlers.config.viewer_base_url == "http://127.0.8.1:9"


def test_find_lists_several_servers_and_leaves_the_choice_open(serve) -> None:
    serve("127.0.9.20")
    serve("127.0.9.21")
    handlers = make_handlers()
    with on_network("127.0.9.10/16"):  # a big network: only the rig's own /24 is tried
        result, _ = handlers.dispatch("server_find", {})
    assert [server.split(":")[0] for server in result["srvs"]] == ["127.0.9.20", "127.0.9.21"]
    assert handlers.config.viewer_base_url == "http://192.168.0.10:8080"


def test_a_server_on_cable_and_wifi_is_one_server_at_its_faster_address(serve) -> None:
    one = b'{"ok":true,"instance":"a","ingestFormats":[]}'
    serve("127.0.9.20", one, delay=0.1)
    serve("127.0.9.21", one)
    handlers = make_handlers()
    with on_network("127.0.9.10/24"):
        result, _ = handlers.dispatch("server_find", {})
    assert [server.split(":")[0] for server in result["srvs"]] == ["127.0.9.21"]
    assert handlers.config.viewer_base_url == result["url"] == f"http://{result['srvs'][0]}"


def test_find_passes_over_a_device_that_does_not_speak_http(serve) -> None:
    serve("127.0.9.20")
    with socket.create_server(("127.0.9.21", handlers_module.SERVER_PORT)) as other:
        def answer() -> None:
            while True:
                try:
                    client, _ = other.accept()
                except OSError:
                    return
                with client:
                    client.sendall(b"SSH-2.0-dropbear\r\n")

        threading.Thread(target=answer, daemon=True).start()
        with on_network("127.0.9.10/24"):
            result, _ = make_handlers().dispatch("server_find", {})
        other.shutdown(socket.SHUT_RDWR)
    assert [server.split(":")[0] for server in result["srvs"]] == ["127.0.9.20"]


def test_find_without_a_network_says_so() -> None:
    with patch("pcv_bt_agent.handlers._run", return_value=""):
        with pytest.raises(CommandError, match="not on a network"):
            make_handlers().dispatch("server_find", {})


def test_server_set_takes_a_bare_address_and_refuses_what_is_not_a_server(serve) -> None:
    serve("127.0.9.20")
    handlers = make_handlers()
    handlers.dispatch("server_set", {"host": " 127.0.9.20 "})
    chosen = handlers.config.viewer_base_url
    assert chosen.startswith("http://127.0.9.20:")
    for host, message in [("127.0.9.99", "no pcv server"), ("", "bad server"), ("a b\nc: d", "bad server")]:
        with pytest.raises(CommandError, match=message):
            handlers.dispatch("server_set", {"host": host})
    assert handlers.config.viewer_base_url == chosen


# --- NetworkManager backend (output captured on the Wyse 3040) ---

def test_nmcli_state_reads_bare_values() -> None:
    with patch("pcv_bt_agent.handlers._run", return_value="Home Net\n192.168.0.110/24\n"):
        assert NetworkManagerBackend("wlx0").wifi_state() == {"wifi": "Home Net", "ip": "192.168.0.110"}
    with patch("pcv_bt_agent.handlers._run", return_value="\n\n"):
        assert NetworkManagerBackend("wlx0").wifi_state() == {"wifi": None, "ip": None}


class FakeNmcli:
    """nmcli as the 3040 answers it, with saved profiles {uuid: ssid}."""
    NEW = "11111111-2222-3333-4444-555555555555"

    def __init__(self, saved: dict[str, str], active: str, joins: bool = True, visible: str = "") -> None:
        self.saved, self.active, self.joins, self.visible = dict(saved), active, joins, visible
        self.added: list[str] = []

    def __call__(self, argv: list[str], timeout: float = 30.0) -> str:
        words = " ".join(argv)
        if "GENERAL.CON-UUID" in words:
            return self.active + "\n"
        if "UUID,TYPE" in words:
            return "".join(f"{u}:802-11-wireless\n" for u in self.saved) + "aaaa:802-3-ethernet\n"
        if "802-11-wireless.ssid" in words:
            return self.saved[argv[-1]] + "\n"
        if "SSID,SECURITY" in words:
            return self.visible
        if "con add" in words:
            self.added = argv
            self.saved[self.NEW] = argv[argv.index("ssid") + 1]
            return f"Connection 'x' ({self.NEW}) successfully added.\n"
        if "con up" in words:
            uuid = argv[argv.index("uuid") + 1]
            if uuid == self.NEW and not self.joins:
                raise CommandError("Error: Connection activation failed: Secrets were required")
            self.active = uuid
            return ""
        if "con delete" in words:
            del self.saved[argv[-1]]
            return ""
        raise AssertionError(words)


def test_wifi_set_replaces_the_saved_profile_of_a_known_network() -> None:
    nmcli = FakeNmcli({"old": "Home Net", "other": "Cafe"}, active="old", visible="Home Net:WPA2\n")
    with patch("pcv_bt_agent.handlers._run", side_effect=nmcli):
        NetworkManagerBackend("wlx0").set_wifi("Home Net", "hunter2000")
    assert nmcli.saved == {"other": "Cafe", nmcli.NEW: "Home Net"} and nmcli.active == nmcli.NEW
    assert nmcli.added[-4:] == ["wifi-sec.key-mgmt", "wpa-psk", "wifi-sec.psk", "hunter2000"]
    assert nmcli.added[nmcli.added.index("ifname") + 1] == "wlx0"


def test_wifi_set_with_a_wrong_password_goes_back_to_the_old_network() -> None:
    nmcli = FakeNmcli({"old": "Home Net"}, active="old", joins=False)
    with patch("pcv_bt_agent.handlers._run", side_effect=nmcli):
        with pytest.raises(CommandError, match="wrong password for Home Net"):
            NetworkManagerBackend("wlx0").set_wifi("Home Net", "wrongwrong")
    assert nmcli.saved == {"old": "Home Net"} and nmcli.active == "old"


def test_wifi_set_without_a_password_uses_the_saved_one_or_an_open_network() -> None:
    nmcli = FakeNmcli({"old": "Home Net", "other": "Cafe"}, active="old")
    with patch("pcv_bt_agent.handlers._run", side_effect=nmcli):
        NetworkManagerBackend("wlx0").set_wifi("Cafe", "")
        assert nmcli.active == "other" and nmcli.added == []
        NetworkManagerBackend("wlx0").set_wifi("Free: WiFi", "")
    assert nmcli.active == nmcli.NEW and "wifi-sec.psk" not in nmcli.added


def test_wifi_set_uses_sae_only_where_wpa2_is_not_offered() -> None:
    for visible, expected in [("Net:WPA3\n", "sae"), ("Net:WPA2 WPA3\n", "wpa-psk"), ("", "wpa-psk")]:
        nmcli = FakeNmcli({}, active="", visible=visible)
        with patch("pcv_bt_agent.handlers._run", side_effect=nmcli):
            NetworkManagerBackend("wlx0").set_wifi("Net", "hunter2000")
        assert nmcli.added[nmcli.added.index("wifi-sec.key-mgmt") + 1] == expected


def test_a_failed_command_reports_its_reason_not_the_hint() -> None:
    with pytest.raises(CommandError, match="^Error: no secrets$"):
        _run(["sh", "-c", "echo 'Error: no secrets' >&2; echo 'Hint: use journalctl' >&2; exit 4"])


def test_a_command_that_hangs_does_not_put_the_password_in_the_error() -> None:
    with pytest.raises(CommandError) as caught:
        _run(["sh", "-c", "sleep 5", "hunter2000"], timeout=0.1)
    assert "longer than" in str(caught.value) and "hunter" not in str(caught.value)


# --- wifi validation (the only payload the phone sends that reaches files) ---

def test_wifi_set_rejects_short_psk_and_long_ssid() -> None:
    handlers = make_handlers()
    with pytest.raises(CommandError, match="psk"):
        handlers.dispatch("wifi_set", {"ssid": "net", "psk": "short"})
    with pytest.raises(CommandError, match="ssid"):
        handlers.dispatch("wifi_set", {"ssid": "x" * 40, "psk": "longenough1"})


def test_netplan_backend_writes_atomic_dropin_with_600_perms() -> None:
    backend = NetplanBackend()
    with patch.object(Path, "write_text") as write, patch("pcv_bt_agent.handlers._run") as run:
        backend.set_wifi("HomeNet", "hunter2000")
    yaml = write.call_args.args[0]
    assert '"HomeNet"' in yaml and "password: \"hunter2000\"" in yaml
    assert run.call_args_list[0].args[0] == ["chmod", "600", "/etc/netplan/60-pcv-bt-wifi.yaml"]
    assert run.call_args_list[-1].args[0] == ["netplan", "apply"]


# --- iw scan parsing ---

def test_parse_iw_scan_unique_strongest_first() -> None:
    raw = (
        "BSS aa:00(on wlx0)\n\tfreq: 2437\n\tsignal: -90.00 dBm\n\tSSID: FarAway\n"
        "BSS bb:00(on wlx0) -- associated\n\tsignal: -40.00 dBm\n\tSSID: NearNet\n"
        "\tBSS Load:\n\t\t * station count: 3\n"
        "BSS cc:00(on wlx0)\n\tsignal: -50.00 dBm\n\tSSID: NearNet\n"
        "BSS dd:00(on wlx0)\n\tsignal: -30.00 dBm\n"
    )
    nets = _parse_iw_scan(raw)
    assert [n["ssid"] for n in nets] == ["NearNet", "FarAway"]
    assert nets[0]["dbm"] == -40


def test_scan_shows_names_outside_ascii_as_they_are() -> None:
    raw = ("BSS aa:00(on wlx0)\n\tsignal: -40.00 dBm\n\tSSID: Dan\\xe2\\x80\\x99s iPhone\n"
           "BSS bb:00(on wlx0)\n\tsignal: -50.00 dBm\n\tSSID: \\x00\\x00\\x00\n")  # hidden
    assert [n["ssid"] for n in _parse_iw_scan(raw)] == ["Dan\u2019s iPhone"]


# --- status: MTU budget and fields ---

def test_status_fits_one_notification_and_carries_fields() -> None:
    handlers = make_handlers()
    with patch("pcv_bt_agent.handlers.unit_state", return_value="active"), \
         patch.object(handlers.wifi, "wifi_state", return_value={"wifi": "Hotspot", "ip": "10.0.0.2"}):
        blob = build_status(Config(), handlers, "sess-2026-12-15-a")
    status = json.loads(blob)
    assert status["cap"] == 1 and status["wifi"] == "Hotspot" and status["ip"] == "10.0.0.2"
    assert status["url"] == "http://192.168.0.10:8080/?session_id=sess-2026-12-15-a"
    assert len(blob) <= 180, blob


def test_status_never_raises_on_backend_failure() -> None:
    handlers = make_handlers()
    with patch.object(handlers.wifi, "wifi_state", side_effect=RuntimeError("boom")):
        blob = build_status(Config(), handlers, None)
    status = json.loads(blob)
    assert status["wifi"] == "" and status["ip"] == ""


def test_disk_is_zero_only_without_a_buffer_disk(tmp_path: Path) -> None:
    assert _disk_percent(str(tmp_path)) == 0  # exists, but nothing is mounted there
    usage = type("Usage", (), {"used": 1, "total": 10_000})
    with patch("pcv_bt_agent.status.os.path.ismount", return_value=True), \
         patch("pcv_bt_agent.status.shutil.disk_usage", return_value=usage):
        assert _disk_percent("/mnt/x") == 1


def test_failed_capture_is_reported() -> None:
    handlers = make_handlers()
    with patch("pcv_bt_agent.handlers.unit_state", return_value="failed"), \
         patch.object(handlers.wifi, "wifi_state", return_value={"wifi": "Hotspot", "ip": "10.0.0.2"}):
        status = json.loads(build_status(Config(), handlers, None))
    assert status["cap"] == 0 and "capture failed" in status["err"]


def test_fit_status_keeps_long_scans_and_errors_under_the_firmware_limit() -> None:
    base = {"wifi": "w" * 24, "ip": "192.168.100.100", "cap": 1, "sess": "s" * 24, "disk": 99,
            "shdn": 0, "up": 1234567, "url": "http://192.168.0.179:8080/?session_id=" + "s" * 24}
    scan = fit_status({**base, "nets": [f"neighbour-network-{i}" for i in range(12)]})
    assert len(scan) <= STATUS_MAX_BYTES
    assert json.loads(scan)["nets"][0] == "neighbour-network-0"
    error = fit_status({**base, "err": "e" * 80})
    assert len(error) <= STATUS_MAX_BYTES and json.loads(error)["err"].startswith("eeee")
    assert json.loads(fit_status({"cap": 0, "url": "http://x"})) == {"cap": 0, "url": "http://x"}


def test_fit_status_keeps_the_found_servers_beside_a_long_foreign_network_name() -> None:
    status = {"wifi": "\u0416" * 16, "ip": "192.168.100.100", "cap": 0, "sess": "", "disk": 99, "shdn": 0,
              "up": 1234567, "url": "http://192.168.100.179:8080", "ans": 1,
              "srvs": [f"192.168.100.{host}:8080" for host in (201, 202, 203, 204)]}
    line = fit_status(status)
    assert len(line.encode()) <= STATUS_MAX_BYTES
    # Fewer than two would read as "none found" or "using this one" on the page.
    assert len(json.loads(line)["srvs"]) >= 2


def test_session_id_file_may_be_absent(tmp_path: Path) -> None:
    assert read_session_id(str(tmp_path / "none")) is None
    (tmp_path / "session").write_text("walk-1-a\n")
    assert read_session_id(str(tmp_path / "session")) == "walk-1-a"


def test_config_loads_plain_key_value_lines(tmp_path: Path) -> None:
    conf = tmp_path / "edge.conf"
    conf.write_text(
        "# comment\nviewer_base_url: http://nas:8080\n"
        "network_backend: nmcli\nforwarder_unit: fwd.service\nbogus: ignored\n"
    )
    config = AgentConfig.load(conf)
    assert config.viewer_base_url == "http://nas:8080"
    assert config.network_backend == "nmcli"
    assert config.forwarder_unit == "fwd.service"
    assert not hasattr(config, "bogus")


@pytest.mark.parametrize("written, used", [
    ("192.168.0.126:8080", "http://192.168.0.126:8080"),
    ("http://192.168.0.126:8080/", "http://192.168.0.126:8080"),
    ("192.168.0.126", "http://192.168.0.126:8080"),
    ("https://nas/pcv", "https://nas/pcv"),  # not understood: left alone
])
def test_config_corrects_a_hand_written_server_address(tmp_path: Path, written: str, used: str) -> None:
    conf = tmp_path / "edge.conf"
    conf.write_text(f"viewer_base_url: {written}\nwifi_interface: wlx0\n")
    assert AgentConfig.load(conf).viewer_base_url == used
    assert sorted(conf.read_text().splitlines()) == [f"viewer_base_url: {used}", "wifi_interface: wlx0"]
