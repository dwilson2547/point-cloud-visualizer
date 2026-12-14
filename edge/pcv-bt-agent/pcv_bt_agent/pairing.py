"""BlueZ pairing agent: fixed-passkey authentication for the control link.

Without a registered agent BlueZ falls back to Just Works pairing: the link
is encrypted, but a man-in-the-machine present at pairing time can
interpose (the classic BLE weakness). This agent serves a FIXED 6-digit
passkey — the phone is prompted to type it, an attacker who doesn't know
the number cannot complete the interposition. The model is a BT speaker
with a printed PIN; ours lives on a label under the rig (or in
/var/lib/pcv/pairing-passkey, generated at first boot and never changed).

Passkey source, in order: `pairing_passkey` in edge.conf (the label), else
a random one generated once and persisted — so field rigs self-provision
without a config step, and the key survives reboots.

The agent also implements AuthorizeService to scope what a paired phone
can reach: anything outside our GATT control service is refused, so a
bonded device can't pivot to other profiles BlueZ might expose.
"""

import logging
import secrets
from pathlib import Path

from dbus_fast.service import ServiceInterface, method

BLUEZ = "org.bluez"
# Outside the GATT app subtree — see the ADVERT_PATH note in agent.py.
PAIRING_AGENT_PATH = "/org/pcv/agent0"
PASSKEY_STORE = Path("/var/lib/pcv/pairing-passkey")

log = logging.getLogger("pcv-bt-agent")

AUTHORIZED_SERVICE_UUID = None  # set by PairingAgent constructor


def load_or_create_passkey(explicit: str | None, store: Path = PASSKEY_STORE) -> str:
    """Six digits, from config or a once-generated store file."""
    if explicit:
        cleaned = "".join(c for c in explicit if c.isdigit())
        if len(cleaned) != 6:
            raise ValueError("pairing_passkey must be exactly 6 digits")
        return cleaned
    if store.exists():
        cleaned = "".join(c for c in store.read_text().strip() if c.isdigit())
        if len(cleaned) == 6:
            return cleaned
    generated = f"{secrets.randbelow(1_000_000):06d}"
    store.parent.mkdir(parents=True, exist_ok=True)
    store.write_text(generated + "\n")
    store.chmod(0o600)
    log.warning("generated new pairing passkey (stored at %s): %s", store, generated)
    return generated


class PairingAgent(ServiceInterface):
    """org.bluez.Agent1 with a fixed passkey and scoped service authorization."""

    def __init__(self, passkey: str, service_uuid: str):
        super().__init__(f"{BLUEZ}.Agent1")
        self.passkey = passkey
        self.service_uuid = service_uuid

    @method()
    def Release(self) -> None:
        log.info("pairing agent released by bluez")

    @method()
    def RequestPinCode(self, device: "o") -> "s":  # noqa: F821
        log.info("pin code requested for %s", device)
        return self.passkey

    @method()
    def DisplayPinCode(self, device: "o", pincode: "s") -> None:  # noqa: F821
        # We never display; BlueZ should be calling RequestPinCode (the phone
        # enters the number). Log the anomaly rather than silently ignoring.
        log.warning("bluez asked to display pin for %s — check capability", device)

    @method()
    def RequestPasskey(self, device: "o") -> "u":  # noqa: F821
        log.info("passkey requested for %s", device)
        return int(self.passkey)

    @method()
    def DisplayPasskey(self, device: "o", passkey: "u", entered: "q") -> None:  # noqa: F821
        log.info("passkey %06d progress %d for %s", passkey, entered, device)

    @method()
    def RequestAuthorization(self, device: "o") -> None:  # noqa: F821
        # Refused: authorization-only pairing is Just Works with extra steps.
        # The passkey is the only sanctioned path to a bond.
        raise RuntimeError("passkey pairing required")

    @method()
    def AuthorizeService(self, device: "o", service_uuid: "s") -> None:  # noqa: F821
        if service_uuid.lower() != self.service_uuid.lower():
            log.warning("service authorization refused for %s: %s", device, service_uuid)
            raise RuntimeError("service not authorized")
        log.info("service authorized for %s", device)

    @method()
    def Cancel(self) -> None:
        log.info("pairing cancelled")
