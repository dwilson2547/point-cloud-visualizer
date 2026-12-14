"""pcv-bt-agent: BLE control plane for the pcv edge capture rig.

The phone-facing control surface per docs/phone-control.md: a BlueZ GATT
service (one command characteristic, one status characteristic) bridging to
system actions — wifi configuration (nmcli or netplan backend), the forwarder
systemd unit lifecycle, and a two-step shutdown. BLE is control-plane ONLY:
no capture data ever crosses it.

The GATT side speaks BlueZ over D-Bus with dbus-fast. The BlueZ GATT server
API is object-tree shaped: we expose a GattApplication1 whose GetManagedObjects
returns the service and its characteristics; RegisterApp hands it to BlueZ,
and a separate LEAdvertisement1 makes the rig discoverable. BlueZ calls back
into the characteristic objects for reads/writes/notifies — those callbacks
run on the D-Bus event loop, so handlers are dispatched to a worker thread to
keep the loop responsive (a netplan apply can take seconds).

UUIDs: one 128-bit base with sequential low bytes. Flags include
"encrypt-authenticated-read" / "encrypt-authenticated-write" on the status and
command characteristics respectively: an unpaired phone gets nothing — pairing
(once, in the field) is what protects the wifi password and the shutdown
command. The BLE surface reaches exactly nmcli/netplan, one systemd unit, and
shutdown(8); never a shell.
"""

from __future__ import annotations

PCV_CONTROL_SERVICE = "9c02f0aa-67a4-4b1f-9f1a-2f0a4d3c5b01"
PCV_CHAR_COMMAND = "9c02f0aa-67a4-4b1f-9f1a-2f0a4d3c5b02"
PCV_CHAR_STATUS = "9c02f0aa-67a4-4b1f-9f1a-2f0a4d3c5b03"

ADVERTISEMENT_LOCAL_NAME = "pcv-edge"
