# WSL2 capture-host runbook (this dev box)

The cold-start steps for capturing from the VLP-16 (and the BNO085/ESP32 IMU) on this
machine: Windows 10 build 19045, WSL2 in **NAT** mode, the sensor on the motherboard's
1 GbE port (the 40 GbE NIC is the LAN). Every step below was learned the hard way; the
issue docs linked at the bottom hold the full triage for each failure.

> For the **NUC walk relay** (sensor + IMU on the NUC's own ports, no Windows relays),
> see [`nuc-capture-relay.md`](nuc-capture-relay.md) — a different host, a different
> (simpler) recipe.

**Read this first:** on this Windows build, mirrored networking does not exist
(`.wslconfig` `networkingMode=mirrored` prints a warning and falls back to NAT), so
there is no configuration that lets WSL receive the sensor's UDP directly. The design
is: sensor → Windows host → **relay scripts** → WSL. Two relays, two PowerShell
windows, plus the server and forwarder in WSL. Budget ten minutes from power-on.

---

## 1. Windows: sensor NIC, firewall, network profile

Elevated PowerShell for everything in this section (WSL→Windows interop is
unelevated; don't try it from bash).

1. **Wiring** — interface box: 12 V power in, sensor cable to the box, RJ45 from the
   box to the motherboard NIC. Link check (also proves the sensor is powered):
   `Get-NetAdapter -Name Ethernet` → `Up`, `100 Mbps`.
2. **Static IP** on the sensor NIC: `192.168.1.100/24`, no gateway (point-to-point
   link). The sensor itself is `192.168.1.201`.
3. **Firewall allow rule** (one rule, both ports):
   ```powershell
   New-NetFirewallRule -DisplayName 'pcv vlp16 udp' -Direction Inbound -Action Allow -Protocol UDP -LocalPort 2368,8308 -Profile Any
   ```
   A firewall reset deletes persistent rules — re-add after any reset.
4. **Mark the link Private — the step that eats hours when skipped:**
   ```powershell
   Set-NetConnectionProfile -InterfaceAlias Ethernet -NetworkCategory Private
   ```
   Windows re-categorizes this unidentified point-to-point link as **Public** after
   reboots/firewall resets, and on Public it silently suppresses inbound broadcast UDP
   **even with the allow rule above**. RX counters climb, sockets receive zero. Check
   with `Get-NetConnectionProfile` whenever reception dies.

## 2. Windows: the two relays

Get the WSL NAT address first (changes on every WSL VM restart):

```powershell
wsl hostname -I          # e.g. 172.31.15.17
```

**UDP relay (sensor → WSL)** — relays 2368/8308, prints a per-10 s packet count
(a healthy stream is ~750 pps; a silent drop is visible immediately):

```powershell
\\wsl.localhost\<distro>\home\<user>\documents\workspace\tools\point-cloud-visualizer\scripts\windows-udp-relay.ps1 -WslIp <wsl-ip>
```

**IMU serial relay (optional, ESP32-S3-Zero → WSL)** — the ESP32 enumerates as a
"USB Serial Device (COM n)"; COM number can change between plugs, or pass `-ComPort`.
It dials `<wsl-ip>:9870` where the forwarder listens:

```powershell
\\wsl.localhost\<distro>\...\scripts\windows-imu-serial-relay.ps1 -WslIp <wsl-ip>   # -ComPort COM5 if autodetect misses
```

> **Never usbipd-attach the ESP32 for data.** usbipd's CDC path corrupts the byte
> stream under concurrent load (`vhci_hcd` ECONNRESET floods). usbipd is fine for
> *flashing* the board; the data path is always Windows COM → this relay → TCP.

Both relays must be restarted whenever the WSL VM restarts (stale NAT IP). Ctrl+C
stops them.

## 3. WSL: server, then forwarder

```bash
cd ~/documents/workspace/tools/point-cloud-visualizer
npm run dev                                  # server on localhost:8080
```

Then, in a second shell, the forwarder. Plain capture:

```bash
npm run forward:vlp16 -- \
  --session-id vlp16-<something>-$(date +%F) \
  --calibration-file vlp16-calibration.json          # per-host file, gitignored
```

With the IMU (sidecar + tagged envelopes) — the forwarder *listens* on 9870; start it
before or after the relay, connection is one-shot per capture:

```bash
npm run forward:vlp16 -- \
  --session-id vlp16-imu-$(date +%F) \
  --calibration-file vlp16-calibration.json \
  --imu-tcp 0.0.0.0:9870
```

With IMU-assisted deskew additionally on — **re-measure the clock offset first,
every session** (both clocks reset independently and the ESP32's u32 counter wraps
~every 71.6 min; the tool sniffs one packet and one IMU record against wall time and
prints the flags). Run it before the forwarder, and restart the IMU relay after it
prints "waiting" (the relay dials the tool's listener):

```bash
npx tsx scripts/measure-deskew-offset.ts          # prints the three flags below

npm run forward:vlp16 -- \
  --session-id vlp16-deskew-$(date +%F) \
  --calibration-file vlp16-calibration.json \
  --imu-tcp 0.0.0.0:9870 \
  --imu-deskew-yaw-axis z --imu-deskew-sign 1 --imu-deskew-offset-us <from-the-tool>
```

The `--yaw-axis`/`--sign` rig constants persist across power cycles (from
`scripts/analyze-imu-sync.ts`); only the offset is per-session.

Every capture is journaled losslessly (`<session>.raw`), so sessions replay offline
(`scripts/replay-raw-capture.ts`) — deskew constants can be re-tuned without the
sensor.

## 4. Verify, in order

1. **Sensor healthy** (WSL can reach the web UI directly):
   `curl http://192.168.1.201/cgi/status.json` — motor ~600 rpm, laser On.
   `diag.json` reference values are in
   `issues/2026_07_17_vlp16_protective_shutdown_confounds_capture.md`.
2. **UDP relay counting** — ~750 packets/10 s in its window. Zero = host-side
   suppression (step 1.4), not the sensor.
3. **Forwarder log** — `session <id> accepted — forwarding UDP 2368`, then growing
   forwarded/acked counts.
4. **Server** — `http://localhost:8080/sessions` shows the session's pointBatches
   and totalPoints climbing (a raw session acks one batch per ~100 ms spin).
5. **Viewer** — `http://localhost:8080/sessions` → open the session.

## 5. After a WSL restart (the three side effects)

A WSL VM restart (`wsl --shutdown`, App Server restart, reboot) costs three
Windows-side artifacts — check all three before blaming the sensor:

1. **Relays are dead or point at the stale NAT IP** — restart both with the current
   `wsl hostname -I` address.
2. **The network profile may have re-flipped to Public** — `Get-NetConnectionProfile`,
   set Private again (step 1.4).
3. **usbipd attaches dropped** — irrelevant for the IMU data path (relay instead);
   re-attach only if flashing.

## 6. Symptom → cause (all hit at least once)

| Symptom | Cause | Doc |
|---|---|---|
| Relay counts ~750 pps, forwarder receives 0 | rp_filter on a native Linux host (not WSL; the relay unicasts) | `issues/2026_07_17_linux_rp_filter_drops_vlp16_broadcast.md` |
| Windows RX climbs, any 2368-bound socket 0, rules present | Public profile broadcast suppression — only Private fixes it | `issues/2026_12_13_public_profile_regression_and_wsl_restart_runbook.md` |
| Sensor unreachable from WSL, fine from Windows | WSL2 NAT isolates the 192.168.1.x subnet — by design here | `issues/2026_07_17_wsl2_nat_isolates_lidar_subnet.md` |
| `wsl: Mirrored networking mode is not supported` | Expected on build 19045; NAT is the supported path on this box | `issues/2026_12_11_win10_no_mirrored_mode_udp_relay.md` |
| IMU records corrupt/gappy, `vhci_hcd -ECONNRESET` floods | usbipd CDC under load — use the COM→TCP relay instead | `issues/2026_12_13_usbipd_cdc_stream_corruption.md` |
| Sensor stream dead though status.json healthy | Usually the profile flip (see above); compare NIC RX vs socket | `issues/2026_12_13_public_profile_regression_and_wsl_restart_runbook.md` |
