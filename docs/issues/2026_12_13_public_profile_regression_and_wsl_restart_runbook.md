# Public-profile broadcast suppression recurred after a Windows firewall reset; a fresh Profile-Any allow rule does NOT restore VLP-16 reception — only Private does

**Date:** 2026-12-13
**Component:** Host network configuration (Windows Defender Firewall / network profile) — recurrence of [`2026_07_17_windows_firewall_public_profile_drops_vlp16_udp.md`](2026_07_17_windows_firewall_public_profile_drops_vlp16_udp.md). Affects the UDP relay and any socket binding `UDP/2368` in WSL via the relay.
**Severity:** High — silent total loss of sensor data reception; two hours of triage because every layer reports healthy.

---

## Observed symptom

After an App Server restart cycled WSL (new NAT IP), the sensor stream was dead end-to-end while every component reported healthy:

- Sensor: `status.json` fine (motor ~600 rpm, laser On), `settings.json` verified `host.addr=255.255.255.255`, `dport=2368`; `diag.json` rails/temps on the healthy reference values ([`2026_07_17_vlp16_protective_shutdown_confounds_capture.md`](2026_07_17_vlp16_protective_shutdown_confounds_capture.md)).
- Windows: NIC counters showed the full stream arriving — **~1.33 MB/s of RX growth (753 pps × 1206 B)** against only 93 unicast packets — but a socket bound to `0.0.0.0:2368` received **0**.
- `pktmon --etw` confirmed broadcast frames traversing `rt640x64.sys → wfplwfs.sys → VBoxNetLwf.sys → tcpip.sys`.

## Root cause and the new nuance

The sensor NIC had regressed to the **Public** network profile (Windows re-categorizes the unidentified point-to-point link after reboots), and a Windows firewall reset had **deleted the July allow rules entirely**. The new nuance beyond the July doc: re-adding an allow rule with **`-Profile Any` did not restore broadcast delivery** — inbound broadcast UDP on the Public profile is suppressed regardless of allow rules. Only this restored the stream (certified ~754 pps immediately):

```powershell
Set-NetConnectionProfile -InterfaceAlias Ethernet -NetworkCategory Private
```

Also confirmed not to matter: NordVPN service running (stopped as a test, no effect), sensor power-cycle (no effect — it was never wedged; diag was healthy), `pktmon` traces (showed the stack intact up to tcpip.sys).

## Runbook additions (WSL restart side effects)

A WSL VM restart costs three Windows-side artifacts, all observed in this session:

1. **The UDP relay dies or points at the stale WSL IP** — restart it with the current `eth0` address (`wsl hostname -I` → `scripts/windows-udp-relay.ps1 -WslIp <ip>`).
2. **The network profile may re-flip to Public** — check `Get-NetConnectionProfile` and set Private.
3. **usbipd attaches drop** — re-attach with `usbipd.exe attach --wsl --busid <id>`; but see the IMU lesson below.

For the IMU specifically, prefer the Windows-native COM port + `scripts/windows-imu-serial-relay.ps1` over usbipd: usbipd's CDC path corrupts under concurrent load ([`2026_12_13_usbipd_cdc_stream_corruption.md`](2026_12_13_usbipd_cdc_stream_corruption.md)).

## Prevention

- Keep `pcv vlp16 udp` (Profile Any) as the belt, but treat **Private profile as the suspenders that actually matters** for this link.
- Before debugging the sensor, compare `Get-NetAdapterStatistics` RX growth against a bound socket: RX climbing + socket 0 = host-side suppression, not the sensor.
