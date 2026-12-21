# `nmcli dev wifi connect` fails on a network that already has a profile

**Date:** 2026-12-20
**Component:** `edge/pcv-bt-agent/pcv_bt_agent/handlers.py` (`NetworkManagerBackend.set_wifi`), Wyse 3040
**Severity:** High. The rig could not rejoin a known network, or have its password changed, from the phone.

## Observed symptom

"Connect rig to this network" on the phone page returned
`Error: 802-11-wireless-security.key-mgmt: property is missing.` for the network the rig was already on.
NetworkManager logged `op="connection-update" ... result="fail"` with the same reason.

## Root cause

For a network with a saved profile, `nmcli dev wifi connect <ssid> password <psk>` (nmcli 1.52.1, Debian 13)
updates that profile. It sends the new password without `key-mgmt`, and NetworkManager refuses the update. A
network without a profile takes another path, so a first join works and hides this.

## Fix

`set_wifi` creates a new profile itself (`nmcli con add type wifi ... wifi-sec.key-mgmt wpa-psk`, or `sae` where
only WPA3 is offered) and activates it. The older profile for the network is deleted only after the new one
has joined. If joining fails, the new one is deleted and the previous network comes back.

## Verification

On the 3040, 2026-12-20: right password 18 s, saved password 5 s, wrong password and a network that is not
there both rejected with a clear message and back on the old network, whose saved password was unchanged. From
the phone: rejoining with the saved password.
