import functools
from pathlib import Path

import pytest

from pcv_bt_agent import PCV_CONTROL_SERVICE
from pcv_bt_agent.pairing import PairingAgent, load_or_create_passkey


def call(agent: PairingAgent, name: str, *args):
    """Invoke a decorated agent method's handler (the @method() decorator
    replaces the attribute with a dbus-fast dispatch wrapper that returns
    None when called directly)."""
    wrapped = getattr(agent, name)
    if isinstance(wrapped, functools.partial):
        wrapped = wrapped.func
    return wrapped.__dict__["__DBUS_METHOD"].fn(agent, *args)


def test_explicit_config_passkey_validates_and_wins(tmp_path: Path) -> None:
    store = tmp_path / "passkey"
    assert load_or_create_passkey("123456", store) == "123456"
    assert not store.exists()  # explicit keys are not written to the store


def test_explicit_passkey_must_be_six_digits() -> None:
    with pytest.raises(ValueError, match="6 digits"):
        load_or_create_passkey("12345", Path("/nonexistent"))
    with pytest.raises(ValueError, match="6 digits"):
        load_or_create_passkey("1234567", Path("/nonexistent"))


def test_generated_passkey_persists_and_reloads(tmp_path: Path) -> None:
    store = tmp_path / "lib" / "pairing-passkey"
    first = load_or_create_passkey(None, store)
    assert len(first) == 6 and first.isdigit()
    assert store.read_text().strip() == first
    assert store.stat().st_mode & 0o777 == 0o600
    # Second boot: same key (a label printed once stays valid forever).
    assert load_or_create_passkey(None, store) == first


def test_authorize_service_scopes_to_the_control_service() -> None:
    agent = PairingAgent("123456", PCV_CONTROL_SERVICE)
    call(agent, "AuthorizeService", "/dev/phone", PCV_CONTROL_SERVICE.upper())  # case-insensitive
    with pytest.raises(RuntimeError, match="not authorized"):
        call(agent, "AuthorizeService", "/dev/phone", "0000110b-0000-1000-8000-00805f9b34fb")


def test_authorization_only_pairing_is_refused() -> None:
    # The passkey is the only sanctioned bond path; Just-Works-with-extra-
    # steps must not silently become a fallback.
    agent = PairingAgent("123456", PCV_CONTROL_SERVICE)
    with pytest.raises(RuntimeError, match="passkey"):
        call(agent, "RequestAuthorization", "/dev/phone")


def test_request_passkey_serves_the_fixed_value() -> None:
    agent = PairingAgent("654321", PCV_CONTROL_SERVICE)
    assert call(agent, "RequestPasskey", "/dev/phone") == 654321
    assert call(agent, "RequestPinCode", "/dev/phone") == "654321"
