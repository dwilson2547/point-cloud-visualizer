# Wyse 5070 server node (`ssh 5070n1`)

First of the Wyse 5070s planned to run the server back-end as a small cluster (the user's plan,
2026-12-18); the 3040 stays a capture forwarder (`docs/wyse-3040-capture-host.md`). Nothing of the
server is installed on it yet.

## Host (verified 2026-12-20)

| | |
|---|---|
| Model | Dell Wyse 5070 Thin Client, BIOS 1.26.0 (2023-09-07) |
| CPU | Celeron J4105, 4 cores / 4 threads, 2.5 GHz max; SSE4.2, AES-NI, SHA-NI, **no AVX/AVX2/FMA**; governor `schedutil` |
| RAM | 7.6 GiB usable |
| OS disk | 512 GB M.2 2280 SATA SSD (`sda`, model `NT-512 2280`): Ubuntu 24.04.5 LTS, kernel 6.8.0-155-generic, LVM root (470 GB), `/boot` and `/boot/efi` separate, 4 GB `/swap.img` |
| eMMC | 14.7 GiB `mmcblk0`, still holding four partitions from before the install; not mounted, not used |
| Network | onboard RTL8111 `enp1s0`, DHCP `192.168.0.126/24`, the main route (metric 100). Wi-Fi `wlp2s0` joined to the home Wi-Fi as a ready backup: DHCP `192.168.0.127/24`, route metric 600, `optional: true`. `ssh 5070n1` is the cable, `ssh 5070n1-wifi` the Wi-Fi (both `HostKeyAlias 5070n1`). Both addresses are plain DHCP leases, not reservations |
| Wi-Fi | Intel 9260NGW in the M.2 key E slot (moved from the 3040, where it could not work), 5 GHz, 2×2; needs `pcie_port_pm=off` and power saving off (see below) |
| Login | `daniel`; the clock is UTC |

## Wi-Fi: the 9260 needs `pcie_port_pm=off`

Unlike the 3040's slot, this one carries PCIe and USB: the card enumerates as `02:00.0`
`[8086:2526]` behind root port `00:14.1`, and its Bluetooth comes up on USB (`8087:0025`, firmware
`intel/ibt-18-16-1.sfi`). Out of the box, Wi-Fi failed at probe on every boot, cold boots with the
plug pulled included:

```
pci 0000:02:00.0: not ready 1023ms after resume; giving up
iwlwifi 0000:02:00.0: HW_REV=0xFFFFFFFF, PCI issues?
iwlwifi: probe of 0000:02:00.0 failed with error -5
```

**Cause:** the card enumerates and trains its link at boot (1.1 s), then root port `00:14.1`
runtime-suspends to `D3cold` before `iwlwifi` loads (~8 s). When the driver wakes it, the link never
retrains: the port's Link Status read `0x1812` (training, Data Link Layer inactive). Setting the port
to `power/control=on`, a remove/rescan, a link retrain and a secondary bus reset did not bring the
card back until a reboot. The BIOS declares ASPM unsupported (`FADT indicates ASPM is
unsupported`), so ASPM is not involved.

**Fix (verified 2026-12-20):** `pcie_port_pm=off` in `GRUB_CMDLINE_LINUX_DEFAULT`
(`/etc/default/grub`, then `update-grub`; backup `/etc/default/grub.2026-12-20.bak`). It keeps every
PCIe port in D0. After a reboot: port `D0 active`, card `D0` bound to `iwlwifi`, firmware
`46.7e3e4b69.0`, `Detected Intel(R) Wireless-AC 9260 160MHz`, no rfkill, and `iw dev wlp2s0 scan` saw 10
networks (7 on 2.4 GHz, 3 on 5 GHz, strongest -43 dBm).

**Joined as a backup to the cable (2026-12-20).** `wpasupplicant` installed; the Wi-Fi settings are
`/etc/netplan/60-wifi.yaml`, written on the box and not kept in this repo: `optional: true` so boot
never waits for it, `route-metric: 600` against the cable's 100. It
associates at boot by itself (5 GHz, -52 dBm, rx 216 / tx 400 Mbit/s, VHT 2×2 40 MHz).

**Power saving must be off.** With it on (the default), the 5070 itself worked over Wi-Fi with the
cable down, but other hosts could not reach it: Windows' ARP for `.127` went unanswered (`No route
to host`), and pings that did get through took 83–556 ms. With `iw dev wlp2s0 set power_save off`
the ARP was answered at once and pings took 1.4–4.5 ms. Made permanent by
`/etc/udev/rules.d/81-wifi-powersave-off.rules`; it must sort after `80-net-setup-link.rules`, because
as `70-…` it ran while the interface was still `wlan0` and failed (`iw dev wlan0 … exit code 237`).

**Cable-unplug test (verified 2026-12-20, after a reboot):** `enp1s0` taken down for 30 s by a
transient unit, with a 60 s timer as a backstop to bring it back. The default route moved to
`wlp2s0`; the gateway answered, DNS and HTTPS worked over Wi-Fi; from the desktop, ping and `ssh
5070n1-wifi` worked; the cable came back on its own. ⬜ Not measured: Wi-Fi throughput.

## Odometry headroom (measured 2026-12-20, `clients/kiss-icp/bench_odometry.py`)

Same journal and settings as the 3040 measurement (`vlp16-batterywalk3-2026-12-13`, staged in
`/dev/shm`, KISS-ICP 1.3.0 from PyPI, 0.5–100 m, 0.25 m voxel). Budget ~93 ms per spin per lidar.

| per spin | 5070, 1 thread | 5070, 4 threads | 3040, 1 thread | desktop 5800X3D, 1 thread |
|---|---|---|---|---|
| KISS-ICP register, median / p95 / max, 800 spins | 12.3 / 15.3 / 20.9 ms | 7.5 / 8.6 / 13.3 ms | 33.3 / 44.5 / 81.4 ms | — |
| KISS-ICP register, median / p95 / max, 1500 spins | 12.9 / 21.3 / 45.0 ms | — | — | 4.9 / 8.3 / 17.8 ms |
| Python packet decode (`SpinAssembler`, bench only) | 84–86 ms | 84 ms | 236 ms | 24.4 ms |

On the server the Python decode is not in the path: Node decodes the packets and sends xyz points to
the per-session Python worker (`src/odom-worker.ts` → `pcv_kiss_icp/odom_worker.py`). KISS-ICP takes
about an eighth of a 5070 core per lidar (12–13 ms of every 93 ms). ⬜ Not measured: Node's decode,
ingest and journal writing on this CPU, which together decide how many sessions one 5070 carries.
