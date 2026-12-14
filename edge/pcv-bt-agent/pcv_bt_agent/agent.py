"""BlueZ GATT application: service + characteristics + advertisement.

The object tree BlueZ expects for a peripheral (see docs/phone-control.md):

    /org/pcv/edge                     ObjectManager (the GATT application root)
    /org/pcv/edge/service0           GattService1        (pcv-control)
    /org/pcv/edge/service0/char0     GattCharacteristic1 (command, write)
    /org/pcv/edge/service0/char1      GattCharacteristic1 (status, read+notify)

Registration is two bus calls: GattManager1.RegisterApplication(tree) and
LEAdvertisingManager1.RegisterAdvertisement(advert). BlueZ then drives the
characteristic callbacks on the bus loop. Command writes are handed to a
worker thread (handlers run nmcli/netplan — seconds, not milliseconds) and
the worker's result is pushed to the status characteristic as a notify.

Both characteristics require authenticated encryption: pairing once in the
field is what gates the wifi password and the shutdown command.
"""

import asyncio
import json
import logging
import threading
from pathlib import Path

from dbus_fast import BusType, Message, MessageType, Variant
from dbus_fast.aio import MessageBus
from dbus_fast.service import PropertyAccess, ServiceInterface, dbus_property, method

from . import (
    PCV_CHAR_COMMAND,
    PCV_CHAR_STATUS,
    PCV_CONTROL_SERVICE,
    ADVERTISEMENT_LOCAL_NAME,
)
from .handlers import CommandError, Handlers
from .pairing import PAIRING_AGENT_PATH, PairingAgent, load_or_create_passkey
from .status import AgentConfig, build_status

BLUEZ = "org.bluez"
# The GATT application subtree (/org/pcv/edge) must contain ONLY GATT objects:
# bluetoothd parses the app's ObjectManager tree during RegisterApplication
# and chokes on non-GATT interfaces inside it (observed: registration with
# the advert and pairing agent exported under the app path answered
# "No valid service object found" even with a verified-correct GATT tree).
# BlueZ's own examples export them at sibling paths, outside the app.
AGENT_PATH = "/org/pcv/edge"
ADVERT_PATH = "/org/pcv/advert0"

log = logging.getLogger("pcv-bt-agent")

MAX_STATUS_BYTES = 180  # one ATT notification payload; the app must not need more
STATUS_PERIOD_S = 1.0


class Characteristic(ServiceInterface):
    """One GATT characteristic. `on_write` (command char only) receives raw
    bytes on the bus loop; it must not block."""

    def __init__(self, uuid: str, flags: list[str], path: str, service_path: str,
                 on_write=None):
        super().__init__(f"{BLUEZ}.GattCharacteristic1")
        self.uuid = uuid
        self.flags = flags
        self.path = path
        self.service_path = service_path
        self.value = b""
        self.notifying = False
        self.on_write = on_write

    @method()
    def ReadValue(self, options: "a{sv}") -> "ay":  # noqa: F821
        return self.value  # bytes: dbus-fast rejects list() for BYTE arrays

    @method()
    def WriteValue(self, value: "ay", options: "a{sv}") -> None:  # noqa: F821
        self.value = bytes(value)
        if self.on_write is not None:
            self.on_write(bytes(value))

    @method()
    def StartNotify(self) -> None:
        self.notifying = True

    @method()
    def StopNotify(self) -> None:
        self.notifying = False

    # UUID/Service/Flags as dbus properties: the bus's property machinery
    # answers Properties.Get/GetAll (and the ObjectManager's tree) from these;
    # a custom GetAll @method never ran — the bus's built-in ObjectManager
    # answered with the export registry view instead.
    @dbus_property(access=PropertyAccess.READ)
    def UUID(self) -> "s":  # noqa: F821
        return self.uuid

    @dbus_property(access=PropertyAccess.READ)
    def Service(self) -> "o":  # noqa: F821
        return self.service_path

    @dbus_property(access=PropertyAccess.READ)
    def Flags(self) -> "as":  # noqa: F821
        return self.flags


class Service(ServiceInterface):
    """org.bluez.GattService1 — exported like the characteristics, because the
    ObjectManager tree BlueZ reads is built from the bus's export registry:
    an object that exists only inside GetManagedObjects' return value is
    invisible to it."""

    def __init__(self, uuid: str):
        super().__init__(f"{BLUEZ}.GattService1")
        self.uuid = uuid

    @dbus_property(access=PropertyAccess.READ)
    def UUID(self) -> "s":  # noqa: F821
        return self.uuid

    @dbus_property(access=PropertyAccess.READ)
    def Primary(self) -> "b":  # noqa: F821
        return True


class Application(ServiceInterface):
    """The GATT application root BlueZ registers. The object tree BlueZ reads
    is served by the bus's built-in ObjectManager from the export registry —
    every service and characteristic must be a real exported object, which is
    what start() wires up."""

    def __init__(self):
        super().__init__(f"{BLUEZ}.GattApplication1")


class Advertisement(ServiceInterface):
    """LEAdvertisement1: makes the rig discoverable as pcv-edge."""

    def __init__(self):
        super().__init__(f"{BLUEZ}.LEAdvertisement1")

    @method()
    def Release(self) -> None:
        log.info("advertisement released by bluez")

    @dbus_property(access=PropertyAccess.READ)
    def Type(self) -> "s":  # noqa: F821
        return "peripheral"

    @dbus_property(access=PropertyAccess.READ)
    def ServiceUUIDs(self) -> "as":  # noqa: F821
        return [PCV_CONTROL_SERVICE]

    @dbus_property(access=PropertyAccess.READ)
    def LocalName(self) -> "s":  # noqa: F821
        return ADVERTISEMENT_LOCAL_NAME

    @dbus_property(access=PropertyAccess.READ)
    def IncludeTxPower(self) -> "b":  # noqa: F821
        return True

    @dbus_property(access=PropertyAccess.READ)
    def Discoverable(self) -> "b":  # noqa: F821
        return True

    @dbus_property(access=PropertyAccess.READ)
    def MinInterval(self) -> "u":  # noqa: F821
        return 100

    @dbus_property(access=PropertyAccess.READ)
    def MaxInterval(self) -> "u":  # noqa: F821
        return 200


class Agent:
    """Owns the bus, the GATT tree, the command worker and the status timer."""

    def __init__(self, config_path: Path | None):
        self.config = AgentConfig.load(config_path or Path("/etc/pcv/edge.conf"))
        self.handlers = Handlers(self.config)
        self.session_id: str | None = None
        self.bus: MessageBus | None = None
        # The fixed passkey makes pairing authenticated (MITM-resistant):
        # without an agent BlueZ would fall back to Just Works — encrypted,
        # but interposable at the pairing moment.
        self.pairing_agent = PairingAgent(
            load_or_create_passkey(self.config.pairing_passkey), PCV_CONTROL_SERVICE
        )
        service_path = f"{AGENT_PATH}/service0"
        self.service = Service(PCV_CONTROL_SERVICE)
        self.status_char = Characteristic(
            PCV_CHAR_STATUS, ["read", "notify", "encrypt-authenticated-read"],
            f"{service_path}/char1", service_path,
        )
        self.command_char = Characteristic(
            PCV_CHAR_COMMAND, ["write", "encrypt-authenticated-write"],
            f"{service_path}/char0", service_path,
            on_write=self._enqueue_command,
        )
        self.app = Application()
        self.advert = Advertisement()

    # --- command path: the BlueZ callback must not block, handlers run async ---

    def _enqueue_command(self, blob: bytes) -> None:
        threading.Thread(target=self.handle_command, args=(blob,), daemon=True).start()

    def handle_command(self, blob: bytes) -> None:
        override: dict = {}
        try:
            payload = json.loads(blob.decode("utf-8"))
            op = str(payload.pop("op", ""))
            if not op:
                raise CommandError("missing op")
            if op == "ping":
                log.info("ping")
            else:
                result, logline = self.handlers.dispatch(op, payload)
                log.info("op %s ok: %s", op, logline)
                override = result
        except (ValueError, UnicodeDecodeError):
            log.warning("malformed command: %r", blob[:40])
            override = {"err": "malformed json"}
        except CommandError as error:
            log.warning("command error: %s", error)
            override = {"err": str(error)[:80]}
        except Exception:  # noqa: BLE001 — the phone must always get a reply
            log.exception("op crashed")
            override = {"err": "internal error"}
        self.publish_status(override)

    # --- status path ---

    def status_bytes(self, override: dict | None = None) -> bytes:
        blob = build_status(self.config, self.handlers, self.session_id)
        if override:
            merged = {**json.loads(blob), **override}
            blob = json.dumps(merged, separators=(",", ":")).encode()
        return blob[:MAX_STATUS_BYTES]

    def publish_status(self, override: dict | None = None) -> None:
        """Send a PropertiesChanged so subscribed centrals get a notify."""
        if self.bus is None:
            return
        self.status_char.value = self.status_bytes(override)
        if not self.status_char.notifying:
            return
        self.bus.send(
            Message(
                destination=BLUEZ,
                path=self.status_char.path,
                interface="org.freedesktop.DBus.Properties",
                member="PropertiesChanged",
                signature="sa{sv}as",
                body=[
                    f"{BLUEZ}.GattCharacteristic1",
                    {"Value": Variant("ay", self.status_char.value)},
                    [],
                ],
            )
        )

    # --- BlueZ wiring ---

    async def start(self) -> None:
        self.bus = await MessageBus(bus_type=BusType.SYSTEM).connect()
        self.bus.export(AGENT_PATH, self.app)
        self.bus.export(f"{AGENT_PATH}/service0", self.service)
        self.bus.export(self.command_char.path, self.command_char)
        self.bus.export(self.status_char.path, self.status_char)
        self.bus.export(ADVERT_PATH, self.advert)
        # Pairing agent: capability DisplayOnly = this side serves the passkey,
        # the phone's side enters it. RequestDefaultAgent makes ours the one
        # BlueZ consults for every pairing attempt.
        self.bus.export(PAIRING_AGENT_PATH, self.pairing_agent)
        await self._call("/org/bluez", f"{BLUEZ}.AgentManager1", "RegisterAgent", "os",
                         [PAIRING_AGENT_PATH, "DisplayOnly"])
        await self._call("/org/bluez", f"{BLUEZ}.AgentManager1", "RequestDefaultAgent", "o",
                         [PAIRING_AGENT_PATH])

        adapters = await self._find_adapters()
        if not adapters:
            raise RuntimeError("no bluetooth adapter found (check `rfkill list`)")
        for adapter_path in adapters:
            await self._set_adapter_property(adapter_path, "Powered", Variant("b", True))
            await self._set_adapter_property(adapter_path, "Pairable", Variant("b", True))
            # BlueZ 5.64 (Ubuntu 22.04) names this RegisterApplication; newer
            # upstream renamed it RegisterApp — busctl introspect is the truth.
            await self._call(adapter_path, f"{BLUEZ}.GattManager1", "RegisterApplication",
                             "oa{sv}", [AGENT_PATH, {}])
            await self._call(adapter_path, f"{BLUEZ}.LEAdvertisingManager1",
                             "RegisterAdvertisement", "oa{sv}", [ADVERT_PATH, {}])
        # Prime the status value so a plain read (before any notify) works.
        self.status_char.value = self.status_bytes()
        log.info("registered on %d adapter(s)", len(adapters))

    async def run_status_loop(self) -> None:
        while True:
            await asyncio.sleep(STATUS_PERIOD_S)
            if self.status_char.notifying:
                self.publish_status()

    async def _find_adapters(self) -> list[str]:
        # This BlueZ build (Ubuntu 22.04's 5.64) exposes no ObjectManager on
        # /org/bluez — GetManagedObjects answers UnknownMethod — so probe the
        # well-known adapter paths instead: an adapter exists at
        # /org/bluez/hciN exactly when org.bluez.Adapter1 answers GetAll.
        adapters: list[str] = []
        for index in range(4):
            path = f"/org/bluez/hci{index}"
            reply = await self.bus.call(
                Message(
                    destination=BLUEZ,
                    path=path,
                    interface="org.freedesktop.DBus.Properties",
                    member="GetAll",
                    signature="s",
                    body=[f"{BLUEZ}.Adapter1"],
                )
            )
            if reply.message_type != MessageType.ERROR:
                adapters.append(path)
        return adapters

    async def _set_adapter_property(self, path: str, name: str, value: Variant) -> None:
        await self._call(path, "org.freedesktop.DBus.Properties", "Set", "ssv",
                         [f"{BLUEZ}.Adapter1", name, value])

    async def _call(self, path: str, interface: str, member: str, signature: str, body) -> None:
        reply = await self.bus.call(
            Message(
                destination=BLUEZ,
                path=path,
                interface=interface,
                member=member,
                signature=signature,
                body=body,
            )
        )
        if reply.message_type == MessageType.ERROR:
            raise RuntimeError(f"bluez call {member} failed: {reply.error_name} {reply.body}")


async def main(config_path: Path | None) -> None:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(message)s")
    agent = Agent(config_path)
    await agent.start()
    await agent.run_status_loop()
