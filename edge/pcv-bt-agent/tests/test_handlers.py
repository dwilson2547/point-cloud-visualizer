import json
import time
from pathlib import Path
from unittest.mock import patch

import pytest

from pcv_bt_agent import PCV_CHAR_COMMAND, PCV_CHAR_STATUS, PCV_CONTROL_SERVICE
from pcv_bt_agent.handlers import Handlers, NetplanBackend, NetworkManagerBackend, _parse_iw_scan, CommandError
from pcv_bt_agent.status import STATUS_MAX_BYTES, AgentConfig, _disk_percent, build_status, fit_status, read_session_id


class Config(AgentConfig):
    def __init__(self):
        super().__init__()
        self.network_backend = "netplan"
        self.viewer_base_url = "http://192.168.0.10:8080"


def make_handlers() -> Handlers:
    return Handlers(Config())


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
         patch("pcv_bt_agent.handlers.urllib.request.urlopen") as urlopen:
        handlers.dispatch("capture_start", {})
        handlers.dispatch("capture_stop", {})
    calls = [c.args[0] for c in run.call_args_list]
    assert calls == [["systemctl", "start", "pcv-forwarder.service"],
                     ["systemctl", "stop", "pcv-forwarder.service"]]
    assert urlopen.call_args.args[0] == "http://192.168.0.10:8080/sessions"


def test_capture_start_says_so_when_the_server_is_away() -> None:
    handlers = make_handlers()
    with patch("pcv_bt_agent.handlers._run") as run, \
         patch("pcv_bt_agent.handlers.urllib.request.urlopen", side_effect=OSError("refused")):
        with pytest.raises(CommandError, match="server unreachable"):
            handlers.dispatch("capture_start", {})
    run.assert_not_called()


# --- NetworkManager backend (output captured on the Wyse 3040) ---

def test_nmcli_state_reads_bare_values() -> None:
    with patch("pcv_bt_agent.handlers._run", return_value="Home Net\n192.168.0.110/24\n"):
        assert NetworkManagerBackend("wlx0").wifi_state() == {"wifi": "Home Net", "ip": "192.168.0.110"}
    with patch("pcv_bt_agent.handlers._run", return_value="\n\n"):
        assert NetworkManagerBackend("wlx0").wifi_state() == {"wifi": None, "ip": None}


def test_nmcli_connect_stays_on_the_configured_interface() -> None:
    with patch("pcv_bt_agent.handlers._run") as run:
        NetworkManagerBackend("wlx0").set_wifi("Home Net", "hunter2000")
    assert run.call_args.args[0][-2:] == ["ifname", "wlx0"]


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


# --- status: MTU budget and fields ---

def test_status_fits_one_notification_and_carries_fields() -> None:
    handlers = make_handlers()
    with patch("pcv_bt_agent.status._unit_state", return_value="active"), \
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
    with patch("pcv_bt_agent.status._unit_state", return_value="failed"), \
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
