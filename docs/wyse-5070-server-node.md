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
| Network | onboard RTL8111 `enp1s0`, DHCP `192.168.0.126/24` (wired) |
| Wi-Fi | Intel 9260NGW in the M.2 key E slot (moved from the 3040, where it could not work): **not working yet**, see below |
| Login | `daniel` in `sudo` with a password (no passwordless sudo); the clock is UTC |

## Wi-Fi: the 9260 is seen but the driver cannot reach it

Unlike the 3040's slot, this one carries PCIe and USB: the card enumerates as `02:00.0`
`[8086:2526]` behind root port `00:14.1`, and its Bluetooth comes up on USB (`8087:0025`, firmware
`intel/ibt-18-16-1.sfi` loaded). Wi-Fi fails at probe on the first boot after the install
(a warm reboot from the installer):

```
iwlwifi 0000:02:00.0: HW_REV=0xFFFFFFFF, PCI issues?
iwlwifi: probe of 0000:02:00.0 failed with error -5
```

Register reads return all ones, so the driver never reaches the card. Firmware is present
(`iwlwifi-9260-th-b0-jf-b0-46.ucode.zst`), there is no RF-kill entry for Wi-Fi, and the BIOS
declares PCIe ASPM unsupported (`FADT indicates ASPM is unsupported`), so ASPM is off. The device
then sits in `D3cold`. Hypothesis: the card is wedged and needs a cold power cycle, or it fails to
come back from D3cold. ⬜ Checks not yet run: full power-off with the plug pulled, then boot; with
root, `d3cold_allowed=0` and a PCI remove/rescan of `02:00.0`.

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
