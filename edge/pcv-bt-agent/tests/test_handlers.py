import json
import time
from pathlib import Path
from unittest.mock import patch

import pytest

from pcv_bt_agent import PCV_CHAR_COMMAND, PCV_CHAR_STATUS, PCV_CONTROL_SERVICE
from pcv_bt_agent.handlers import Handlers, NetplanBackend, _parse_iw_scan, CommandError
from pcv_bt_agent.status import AgentConfig, build_status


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
    with patch("pcv_bt_agent.handlers._run") as run:
        handlers.dispatch("capture_start", {})
        handlers.dispatch("capture_stop", {})
    calls = [c.args[0] for c in run.call_args_list]
    assert calls == [["systemctl", "start", "pcv-forwarder.service"],
                     ["systemctl", "stop", "pcv-forwarder.service"]]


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
        "BSS aa:00:on\n(freq 2437)\n\tSSID: FarAway\n\tsignal: -90.00 dBm\n"
        "\tBSS bb:00:on\n\tSSID: NearNet\n\tsignal: -40.00 dBm\n"
        "\tBSS cc:00:on\n\tSSID: NearNet\n\tsignal: -50.00 dBm\n"
    )
    nets = _parse_iw_scan(raw)
    assert [n["ssid"] for n in nets] == ["NearNet", "FarAway"]
    assert nets[0]["dbm"] == -40


# --- status: MTU budget and fields ---

def test_status_fits_one_notification_and_carries_fields() -> None:
    handlers = make_handlers()
    with patch("pcv_bt_agent.status._unit_active", return_value=True), \
         patch.object(handlers.wifi, "wifi_state", return_value={"wifi": "Hotspot", "ip": "10.0.0.2"}):
        blob = build_status(Config(), handlers, "sess-2026-12-15-a")
    status = json.loads(blob)
    assert status["cap"] == 1 and status["wifi"] == "Hotspot" and status["ip"] == "10.0.0.2"
    assert status["url"] == "http://192.168.0.10:8080/?session=sess-2026-12-15-a"
    assert len(blob) <= 180, blob


def test_status_never_raises_on_backend_failure() -> None:
    handlers = make_handlers()
    with patch.object(handlers.wifi, "wifi_state", side_effect=RuntimeError("boom")):
        blob = build_status(Config(), handlers, None)
    status = json.loads(blob)
    assert status["wifi"] == "" and status["ip"] == ""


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
