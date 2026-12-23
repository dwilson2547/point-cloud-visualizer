# Wyse 5070 server node (`ssh 5070n1`)

First of the Wyse 5070s planned to run the server back-end as a small cluster (the user's plan,
2026-12-18); the 3040 stays a capture forwarder (`docs/wyse-3040-capture-host.md`). Since 2026-12-20 it
runs two server processes at boot, and is the capture server for use away from home
([`recording-away-from-home.md`](recording-away-from-home.md)).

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
about an eighth of a 5070 core per lidar (12–13 ms of every 93 ms) in this bench. In the server, with the IMU
path and a larger map, the worker used 43–48 % of a core on the same walk (below).

## Two server processes (installed 2026-12-20)

| | |
|---|---|
| Services | `pcv-server@8080` (sensor A) and `pcv-server@8081` (sensor B), enabled at boot; unit `deploy/pcv-server@.service`, copied to `/etc/systemd/system/` |
| Code | clone at `~/workspace/tools/point-cloud-visualizer`, Node 24.24.0 via nvm, compiled build (`dist/`), KISS-ICP venv in `clients/kiss-icp/.venv` |
| Data | `~/pcv-live/8080` and `~/pcv-live/8081`, one folder per process |
| Name | `5070n1.local` through `avahi-daemon`, announced on the cable and the Wi-Fi; resolved from Windows with both up |
| Joined map | `join-walk`, a link in `/usr/local/bin` to `scripts/join-walk` in the clone; use in [`recording-away-from-home.md`](recording-away-from-home.md) |
| Recordings | `~/pcv-recordings`, new and old ([`recordings.md`](recordings.md)) |
| Desktop's data folder, copied 2026-12-21 | `~/pcv-data/data` (78,310 files, checksums verified) and `~/pcv-data/data.zip`; not served by the two processes |

Reboot test: both ports answered 40 s after the restart command, no failed units.

**One live map instead of two:** built, not installed here (2026-12-21). Steps in
[`dual-vlp16-head.md`](dual-vlp16-head.md#the-live-joined-map).

**Update:** `git pull && npm run build` in the clone (Node is only on nvm's path), then `sudo systemctl
restart pcv-server@8080 pcv-server@8081`. Copy the unit again if it changed.

**Another Wi-Fi network:** add it under `access-points:` in `/etc/netplan/60-wifi.yaml`, next to the
existing one, then `sudo netplan try`. Checked with `netplan generate` on a copy; not yet joined.

## Whole server path (measured 2026-12-20)

Recorded journals sent from the desktop over the cable at 1x, each packet at its recorded time. Lag =
last packet of a spin sent → that spin's `point_batch_ack`. Main = Node's main thread, % of a core.

| Run | Server | Main | Lag p50, first → last quarter | Spins dropped from the map |
|---|---|---|---|---|
| `dual-room-walk2` a, 20 s | one process, defaults | 63 % | 0.19 → 0.42 s | 0 |
| `dual-room-walk2` a+b, 20 s, viewer on a | one process, defaults | 81 % | 3.5 → 15 s | 24 |
| `dual-room-walk2` a+b, 20 s | a process each, defaults | 68 / 65 % | 0.36 → 0.59, 0.31 → 0.20 s | 0 |
| `dual-room-walk2` a+b, 180 s, viewer on each | a process each, defaults | 72 / 74 % | 1.7 → 27, 0.6 → 4.6 s | 245 / 0 |
| `batterywalk3` (IMU), 60 s, viewer | one process, defaults, profiler on | 71 % | 1.3 → 18 s | 66 |
| `batterywalk3` (IMU), 40 s, viewer | one process, defaults | 71 % | 0.9 → 8.2 s | 0 |
| `batterywalk3` (IMU), 40 s, viewer | one process, unit's settings | 71 % | 0.6 → 2.8 s | 0 |
| `batterywalk3` (IMU) + `dual-room-walk2` b, 40 s, viewer on each | the two services | 69 / 67 % | 1.2 → 5.9, 0.45 → 0.38 s | 0 |
| **with two spins in flight:** `batterywalk3` (IMU), 60 s, viewer | one process, unit's settings | 84 % | 0.60 → 0.42 s, worst 2.2 s | 0 |
| **with two spins in flight:** `dual-room-walk2` a+b, 180 s, viewer on each | a process each, unit's settings | 68 / 66 % | 0.22 → 0.82, 0.21 → 0.48 s, worst 2.9 s | 0 |
| **and the shorter gyro integration:** `walk-2026-12-20-221715` a (IMU) + b, 262 s, no viewer | a process each, unit's settings | 63 / 63 % | 0.17 → 0.23, 0.07 → 0.09 s, worst 1.8 s | 0 |
| **and the shorter gyro integration:** the same, viewer on each | a process each, unit's settings | 75 / 77 % | 0.20 → 16, 0.08 → 4.0 s | 84 / 0 |

- **With one lidar per process and no viewer open, the live map kept up with one 262 s walk, replayed** (`61f6ee7`), not with
  every walk (next section). With a
  viewer on each it does so for about 3 minutes. The first step was that the server
  hands the odometry worker the next spin while it fuses the last one (`MAX_IN_FLIGHT_SPINS` in
  `src/raw-capture.ts`, 2026-12-20). Before that the two times added up (roughly 45 + 55 ms against a budget
  of ~95 ms) and the lag grew from the start.
- **What was left on longer walks.** Real capture `walk-2026-12-20-221715` (262 s, `d8fa470`, no
  viewer connected when checked): A slipped from about 130 s and dropped 98 spins, B none. Two costs grow with the walk:
  - Gyro deskew converted and integrated its whole one-minute buffer twice per spin. On the desktop that was
    15 of the worker's 21 ms per spin once the buffer was full; integrating only the spin's own records takes
    3 ms, for 8 ms in all, and all 2,618 poses are the same (`pcv_kiss_icp/deskew.py`).
  - With a viewer open, refreshing its map tiles (`refreshLiveBases`) grew from 3 to 12 ms per spin for A and
    from 3 to 6 ms for B (desktop, 3x speed). Everything else per spin stayed level.
- **The poses are the same as before:** 45 s of `dual-room-walk2` b through the old and the new code gave 454
  spins each, all poses within 0.01 mm, as close as two runs of the old code are to each other.
- Until 2026-12-23 the server dropped spins from the live map past 100 queued ones. Now the map is late instead.
- **The recording was complete in every run checked**, old code and new: each `.raw` journal held every frame
  sent, byte for byte. The map can be re-made with
  `scripts/replay-raw-capture.ts`.
- **One process cannot take two lidars:** a spin costs about 60 ms of the main thread (decode, encode,
  fusion, map saves), and two lidars bring about 21 spins/s.
- `MAX_DIRTY_CHUNKS` and `FLUSH_POINT_THRESHOLD` alone did not rescue two lidars in one process. The SSD
  takes 5 ms per 370 KB write + fsync.
- **Real capture into the two services (2026-12-20):** `walk-2026-12-20-212141-a` / `-b`, from the 3040 over
  its Wi-Fi, 68.6 s, with the rig's Wi-Fi down for 12 s in the middle. By the lidars' own packet times, 0 of
  51,657 and 0 of 51,693 packets are missing from the `.raw` files. The live map took 442 and 460 spins and
  dropped 467, about a third. Since 2026-12-23 none are dropped
  ([why](issues/2026_12_23_data_dropped_when_behind.md)).
- ⬜ Not measured: the NUC as the server.

### Whether it keeps up depends on the walk (measured 2026-12-23)

Two walks sent from the laptop at 1x to the same code (`44358e1`), a process per lidar, the unit's settings, no viewer:

| | `walk-2026-12-20-221715` (262 s) | `walk-2026-12-23-112457` (155 s) |
|---|---|---|
| Spins per second, each lidar | 10 | 10 |
| Points per spin, median of each fifth, A | 19,900 - 23,400 | 22,900 - 26,200 |
| 25 cm voxels a spin fills, A | 333 - 606 | 690 - 1,109 |
| Odometry worker, CPU per spin, A / B | 36 - 83 / 22 - 90 ms | 48 - 385 / 37 - 446 ms |
| Server process, CPU per spin, A / B | 60 - 73 / 59 - 68 ms | 68 - 164 / 63 - 144 ms |
| Result | kept up | behind after about 50 s, done about 80 s after the walk; no spin left out |

A spin comes every 100 ms, so each of the two steps has at most that. The amount of data is the same; the space seen is
larger. ⚠ hypothesis: that is the main cause. The walk was also faster, and the two were not tested apart.

Real captures, before the server stopped dropping spins: `walk-2026-12-20-213546` (31 s) dropped none, `-212141` 467 (Wi-Fi
down for 12 s), `-221715` 98 of A, `walk-2026-12-23-112457` 484 of A and 360 of B.
