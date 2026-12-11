# Windows 10 (build 19045) cannot run WSL2 mirrored networking, so the sensor's inbound UDP broadcast can never cross the NAT boundary; a Windows-side UDP relay bridges it

**Date:** 2026-12-11  
**Component:** Host networking topology (WSL2 NAT vs. mirrored mode) — no repo server code; add-on `scripts/windows-udp-relay.ps1`  
**Severity:** Medium — not a server bug (the stream is healthy end to end once relayed), but on this host the documented mirrored-mode workaround (Option B in `2026_07_17_wsl2_nat_isolates_lidar_subnet.md`) is unavailable, and without the relay every capture silently receives zero packets in WSL.

---

## Observed symptom

- The VLP-16 was fully reachable from WSL: `curl http://192.168.1.201/cgi/status.json` returned `motor.state=On`, `rpm≈602`, `laser.state=On` (WSL NAT permits *outbound* TCP, which is why the web API works even in NAT mode).
- A UDP socket bound to `0.0.0.0:2368` in WSL received **0 packets over repeated 3-second windows**, while the identical test on the Windows side received **2266 packets in 3s ≈ 755 pps** (certified-good baseline).
- `rp_filter` had already been set to `0` on `all`/`default`/`eth0` per `2026_07_17_linux_rp_filter_drops_vlp16_broadcast.md` — the drop persisted anyway.
- `%USERPROFILE%\.wslconfig` contains `networkingMode=mirrored`, but `wslinfo --networking-mode` in the running VM printed `nat`, and a `wsl --shutdown` + restart reported:

```
wsl: Hyper-V firewall is not supported
wsl: Mirrored networking mode is not supported: Windows version 19045.7940 does not have the required features.
Falling back to NAT networking.
wsl: DNS Tunneling is not supported
```

---

## Root cause

### Mirrored networking requires Windows 11 22H2+; this host runs Windows 10 22H2 (build 19045)

`%USERPROFILE%\.wslconfig` was correctly configured with `networkingMode=mirrored`, and WSL itself is new enough (3.0.5.0) — but the feature is gated on the Windows build, not the WSL version. Windows 10 falls back to NAT at startup and prints the banner above. `.wslconfig` directives for Hyper-V firewall and DNS tunneling (`firewall=true`, `dnsTunneling=true`) are likewise inert on this host.

### In NAT mode, outbound and host→WSL traffic flows, but inbound broadcast never reaches the VM

This is the same topology boundary already recorded in `2026_07_17_wsl2_nat_isolates_lidar_subnet.md`, now *permanent* on this machine rather than a `.wslconfig` line away. The sensor's default data destination is the limited broadcast `255.255.255.255:2368`; Windows receives it (the firewall fix from `2026_07_17_windows_firewall_public_profile_drops_vlp16_udp.md` — Public profile → Private, plus allow rules for UDP 2368/8308 — is still required and in place), but NAT does not translate or forward unsolicited inbound datagrams into the WSL VM. `rp_filter` is therefore irrelevant here: the packets never reach WSL's network stack at all.

### Note: WSL's eth0 address changes across WSL VM restarts

During this session the WSL NAT address moved from `172.31.15.17` to `172.31.8.27` after the `wsl --shutdown`. Any relay targeting the WSL IP must re-resolve it at start (the delivered script auto-detects it) and must be restarted if the WSL VM restarts mid-capture.

---

## Troubleshooting steps taken

1. **Confirmed the sensor and host NIC healthy** — web API alive (motor On, 602 rpm, laser On); host NIC static `192.168.1.100/24` present; Windows-side socket received 2266 packets/3s after the firewall fixes.
2. **Confirmed the WSL-side config fixes** — `rp_filter` verified `0` on `all`, `default`, and `eth0` (after observing that `sysctl --system` leaves the pre-existing per-interface value at its old setting); the drop persisted, ruling rp_filter out as the remaining cause.
3. **Questioned the networking mode despite curl working** — `wslinfo --networking-mode` printed `nat` while `.wslconfig` said mirrored; the outbound-TCP success of curl had masked the NAT mode.
4. **Restarted WSL to apply `.wslconfig`** — the restart banner explicitly named Windows build 19045 as lacking the required features, ruling mirrored mode out permanently on this host.
5. **Chose a relay over porting the stack to Windows** — Node exists on the Windows side (v25.6.0), but moving server/client/data would duplicate the whole dev setup; the relay keeps everything in WSL and bridges only the one broken hop.

---

## Fix

### `scripts/windows-udp-relay.ps1` — new Windows-side UDP relay

A PowerShell script run on the Windows host: binds `0.0.0.0` on the sensor ports (2368, 8308; overridable with `-Ports`), auto-detects the WSL NAT address via `wsl hostname -I` (overridable with `-WslIp`), and re-sends every datagram unicast to the WSL VM. NAT permits host→WSL unicast, so the client's `0.0.0.0`-bound socket receives the stream unchanged.

```powershell
# from Windows, whenever capturing on this host (e.g. via Task Scheduler)
\\wsl.localhost\Ubuntu-22.04\home\daniel\documents\workspace\tools\point-cloud-visualizer\scripts\windows-udp-relay.ps1
```

The script prints a per-10s forwarded count per port so a silent drop is visible immediately, and must be restarted if the WSL VM restarts (new NAT address).

### Verified result

- Relay log: `2368 forwarded 7545 packets in the last 10s`, `8308 forwarded 1389 packets in the last 10s`.
- WSL socket test: **2258 packets in 3s (753/s), all 1206 bytes**, src `172.31.0.1` (the Windows relay) — matching the `vlp16-bench-bringup.md` certified-good baseline of ~753 pps.

---

## Files changed

- `scripts/windows-udp-relay.ps1` — new file; Windows-side UDP relay with auto WSL-IP detection
- `docs/vlp16-getting-started.md` — referenced from the WSL bring-up path
