# Wyse 3040 capture host (`ssh 3040tc`)

The dual VLP-16 head's capture host since 2026-12-17, replacing the Skull Canyon NUC
([`nuc-capture-relay.md`](nuc-capture-relay.md)). It runs the same thin forwarders: both lidars,
the ESP32-S3-Zero IMU and the buffer SSD plug into the 3040, and everything streams to the server
on the desktop over WiFi. The forwarder only relays raw packets (the server decodes them), so the
Atom CPU carries no decoding.

**Captures start and stop from the phone** since 2026-12-20: [`phone-control.md`](phone-control.md).
`pcv-edge-ctl.service` owns the IMU's serial port, so a manual capture must not open it.

**By hand it is the same as on the NUC, except for the IMU**: same repo path, same nvm setup, same
mount paths, but `--imu-port 8765` for the offset tool and `--imu-tcp 127.0.0.1:8765` for the forwarder
instead of `--imu-serial /dev/ttyACM0`. Use [`nuc-capture-relay.md`](nuc-capture-relay.md) §2–3 and
its gotchas as written; on the dual head that means two forwarders, sensor B on
`--udp-port 2369 --udp-bind-address 192.168.2.100` ([`dual-vlp16-head.md`](dual-vlp16-head.md),
"Capture setup").

## Host (verified 2026-12-17)

Dell Wyse 3040, 12 V unit: Atom x5-Z8350 (4 cores), 1.8 GiB usable RAM, 16 GB eMMC, BIOS 1.2.5. Debian 13.8,
kernel 6.12.122+deb13-amd64, hostname `3040tc-1`. Node v24.24.0 via nvm 0.42.0. Repo cloned
over https at `~/workspace/tools/point-cloud-visualizer` (only this repo, not the workspace),
`npm ci` done, `vlp16-calibration.json` copied in (gitignored per-host file).
Install facts for the box itself (BIOS, GRUB, shutdown) are in the workspace note
`docs/notes/dell-wyse-3040-debian-13-installs-cleanly-the-bios-flash-and.md`.

| Port (which USB 2.0 port is which is not recorded) | Device | Config |
|---|---|---|
| onboard GbE `enp1s0` | sensor a (VLP-16 Lite-A 11506214213574) | NM profile `lidar-a`: `192.168.1.100/32` with a route to `192.168.1.201` only, never-default, no IPv6 |
| USB 2.0, `enxa0cec812adfa` (RTL8152, the NUC's adapter) | sensor b (VLP-16 Lite-A 11506214240286) | NM profile `lidar-b`: `192.168.2.100/32` with a route to `192.168.2.201` only, never-default, no IPv6 |
| USB 2.0 | ESP32-S3-Zero IMU streamer | `/dev/ttyACM0`, user in `dialout` |
| front USB 3.0 (blue) | buffer SSD (OWC USB-SATA, ext4, label `pcv-buffer`) | fstab `LABEL=pcv-buffer /mnt/pcv-buffer ext4 defaults,noatime,nofail 0 2` |
| USB 2.0 | Linksys WUSB6300 V2 WiFi (`rtw_8822bu`) | NM, the only default route; 5 GHz on the home LAN |

**Why /32 (2026-12-20):** as /24 the lidar ports claimed all of 192.168.1.x and 192.168.2.x, so on a WiFi
network using either range the rig looked for the server on a lidar port. `/etc/sysctl.d/98-pcv-lidar-arp.conf`
also stops it answering on WiFi for the two lidar-port addresses. Still taken: a server at exactly
`192.168.1.100`, `.1.201`, `.2.100` or `.2.201` cannot be reached.

**The M.2 (key E) slot takes SDIO Wi-Fi only, so the WiFi stays on the USB dongle.** Tried
2026-12-18: an Intel 9260NGW with antennas fitted was not seen at all. `lspci` shows the one PCIe
root port (`00:1c.0`) holding the onboard RTL8111, `lsusb` has no Intel Bluetooth device, and the
slot's SDIO controller (`00:11.0`, `mmc1`) logs `Failed to initialize a non-removable card` on every
boot, the same as on 2026-12-17 with the slot empty. Parky Towers' 3040 page says the slot "only
supports SDIO" and that PCIe/USB cards will not work. SDIO modules reported to work: the factory
AzureWave AW-CM389MA (Marvell 88W8897; the SDIO variant, not the PCIe one sold under the same name)
and the FriendlyElec AC200 (Wi-Fi only, no Bluetooth, tested by a correspondent on Ubuntu 24.04).
⚠ unverified on this unit: neither module has been tried here.

Checked on 2026-12-17: `scripts/velodyne-bringup.sh check` passes for both sensors, tcpdump shows
a → `192.168.1.100:2368` and b → `192.168.2.100:2369`, and `scripts/measure-deskew-offset.ts`
gets a sensor packet plus an IMU record for each sensor (`--udp-port 2369` for b).

**Smoke test against the server (2026-12-17, sessions `3040-smoke2-2026-12-17-a`/`-b`, 30 s):** both
forwarders with `--spool-dir`, a with the IMU, deskew and `--lidar-from-imu-xyzw`. Each forwarded
22,500 packets (295 / 298 spins acked), 0 dropped, kernel UDP `InErrors`/`RcvbufErrors` stayed 0,
nothing spooled. IMU: 13,585 records (~455/s: accel ~254/s, gyro 200/s), imu deskew 297/297 spins,
gravity 285/297, the session-start gap burst flat afterwards (normal, see the NUC runbook). Load:
forwarder a ~64% and b ~47% of one Atom core, the whole box 42% busy across 4 cores, 535 MB RAM
used. ⬜ Not yet run: a walk.

**Onboard odometry headroom (measured 2026-12-18, `clients/kiss-icp/bench_odometry.py`):** the
first 800 spins of `vlp16-batterywalk3-2026-12-13`, staged in `/dev/shm`, KISS-ICP 1.3.0 from
PyPI (runs without AVX; this Atom has SSE4.2 and AES-NI, no AVX/AVX2/FMA), server settings
(0.5–100 m, 0.25 m voxel). Budget ~93 ms per spin per lidar.

| per spin | 3040, 1 thread | 3040, 4 threads | desktop 5800X3D, 1 thread |
|---|---|---|---|
| KISS-ICP register, median / p95 / max | 33.3 / 44.5 / 81.4 ms | 24.4 / 29.1 / 51.5 ms | 4.9 / 8.3 / 17.8 ms |
| Python packet decode (`SpinAssembler`) | 236 ms | 236 ms | 24.4 ms |

KISS-ICP itself fits one lidar in about a third of an Atom core; the Python decode does not fit at
all (2.5× the budget). Odometry on this host would need the decode in Node or native code, and the
forwarders already use ~1.1 cores. The 3040 stays a forwarder (decision 0010 keeps odometry on the
server).

## No continuous writes to the eMMC (set up and verified 2026-12-18)

The eMMC is the one part of this box that wears out, so nothing writes to it continuously:

| What | Setting |
|---|---|
| journal (the only syslog; no rsyslog) | in RAM: `/etc/systemd/journald.conf.d/10-volatile.conf`, `Storage=volatile`, `RuntimeMaxUse=48M`. The old persistent files from before 2026-12-18 remain in `/var/log/journal` (read-only history; `journalctl` still shows them) |
| journal copy on the SSD | `journal-to-ssd.service` (`/etc/systemd/system/`), bound to the SSD's mount: `journalctl --follow` appends to `/mnt/pcv-buffer/logs/journal-3040tc-1.log`, resuming from `logs/journal.cursor` so a remount neither repeats nor skips lines |
| swap | off: the fstab line is commented out **and** `systemd.gpt_auto=0` is on the kernel command line (`GRUB_CMDLINE_LINUX_DEFAULT` in `/etc/default/grub`, then `update-grub`; backup `/etc/default/grub.2026-12-18.bak`). Without the second, the first reboot turned swap back on: GRUB sets `LoaderDevicePartUUID`, so `systemd-gpt-auto-generator` enables any swap-typed GPT partition on the boot disk whatever fstab says. Root and `/boot/efi` come from fstab, so nothing else depended on it |
| root filesystem | `noatime` in fstab |
| apt-daily, apt-daily-upgrade, man-db, dpkg-db-backup timers | disabled. Updates are manual: `sudo apt update && sudo apt upgrade` now and then |
| `/mnt/pcv-buffer` while the SSD is absent | the empty directory on the eMMC is immutable (`chattr +i`): nothing, root included, can write into it, so spools fail instead of landing on the eMMC |
| SSD plugged in after boot | mounts by itself: `dev-disk-by\x2dlabel-pcv\x2dbuffer.device.wants/` links the fstab mount, and `mnt-pcv\x2dbuffer.mount.d/10-bind-device.conf` (`BindsTo=` the device) unmounts it when unplugged |

Verified 2026-12-18: eMMC writes 888 KiB per 90 s idle before, 16 KiB after (`/proc/diskstats`,
`mmcblk0`); before the change `systemd-journald` caused half of them. Software unplug/replug
(`echo 0/1 > /sys/bus/usb/devices/2-1/authorized`, after a clean `systemctl stop
'mnt-pcv\x2dbuffer.mount'`): root could not write into the empty mountpoint, the SSD remounted and
the copy restarted by itself, and log lines from before, during and after the unplug each appear
once in the SSD log. Reboot with the SSD plugged in (2026-12-18, after the `gpt_auto` fix): no swap,
journald has only `/run/log/journal` open, the SSD mounted at boot, `journal-to-ssd` active and
holding the new boot's lines, no failed units. Steady state after that boot: eMMC 32 KiB per 120 s
(about 23 MB/day, against about 850 MB/day before), with only the ext4 journal threads attributed;
the first 90 s after boot took 96 KiB. ⬜ Not yet tested: booting without the SSD, and pulling the
SSD while it is mounted (the mount stops, but the last lines of the copy can be lost). The fstab
before these changes is at `/etc/fstab.2026-12-18.bak`.

## IMU silent except status records: a wedged BNO085

Twice the IMU sent only its 1 Hz status records (`pins=708`, `emitted` rising by one a second),
and the server line read `imu deskew 0/N spins, gravity 0/N spins`. The BNO085 had wedged: it
still answered its address but dropped every write, so the report enables never landed. Root
cause, evidence and fix: [`issues/2026_12_17_bno085_wedged_writes_dropped.md`](issues/2026_12_17_bno085_wedged_writes_dropped.md).
The streamer firmware from `5f37d75` on (flashed here 2026-12-17) no longer sits silent: it
resets the IMU over RST before every bring-up and starts over if no accel arrives for 1 s.

- **Until the breakout's RST is wired to pad 9**, the firmware cannot clear a wedge. Status
  then shows `pins=0` (not up) and repeated bring-up attempts. Unplug the ESP32 for a few
  seconds. Rebooting or shutting down the 3040 does not help: **it keeps USB powered while off**
  (the ESP32's uptime ran on through an `rtcwake -m off` cycle), and its root hub cannot switch
  port power (`uhubctl` finds nothing).
- Before a walk, check that the server line shows deskew near N/N within the first seconds. To
  look at the port directly, `sudo systemctl stop pcv-edge-ctl` first (start it again after), then: `stty -F /dev/ttyACM0 raw -echo -ixon -ixoff; timeout 5 cat
  /dev/ttyACM0 > imu.bin`, then decode with the firmware README's snippet. A `dropped` count that
  stays fixed is harmless: it counts the records that queued before anything opened the port.
- To reflash the ESP32 from here, also with `pcv-edge-ctl` stopped: [`firmware/bno085_streamer/flash-from-host.sh`](../firmware/bno085_streamer/flash-from-host.sh)
  (Debian `esptool`, installed).

## Power (Kill-a-Watt at the wall, 2026-12-17)

The 3040 on its own 12 V adapter, with the WiFi dongle, buffer SSD, USB NIC and ESP32/IMU on
its ports; the lidars on their own supplies:

| State | Watts |
|---|---|
| Idle, booted | 4.7–5.5 |
| Peak while both forwarders captured, then while a full-speed SSD write (~245 MB/s) ran on top | 6.3 |

These are wall figures, so they include the adapter's losses and the USB NIC and ESP32, which a
carrier board would power instead. The 12 V branch to the 3040 draws less than this.

**RTC wake from soft-off works** (`rtcwake -m off -s 60` brought it back unattended), but it does
not power-cycle anything on USB.

**Carry case (2026-12-20):** until the carrier board is done, a printed case with a handle holds the 3040, both
lidar interface boxes, the buffer SSD and the battery. Both lidars and the 3040 run from one USB-C PD trigger module,
one power cable. The lidars report their own supply (`http://192.168.1.201/cgi/diag.json`, `pwr_v_in` x 55 / 4096):
11.76 V and 11.82 V with both spinning, and about 7 W each. The trigger is on the 12 V level, which not every USB-C
supply offers.

## Network: one manager, and rp_filter per interface

- **NetworkManager owns every interface** (`/etc/NetworkManager/conf.d/10-rig.conf`:
  `no-auto-default=*` so a new USB NIC never gets a DHCP profile; `wifi.powersave=2`).
  `/etc/network/interfaces` no longer lists `enp1s0`. The installer had put it on ifupdown +
  dhcpcd, and with a lidar on the port dhcpcd fell back to `169.254.x.x` and **rewrote
  `/etc/resolv.conf` with no nameservers**, so DNS failed while WiFi was up. NM now writes
  resolv.conf.
- **ModemManager is purged.** NM pulls it in, and it probes USB serial ports, the IMU among them.
- **rp_filter must be 0 on each interface, not only `all`/`default`.** Debian's
  `/usr/lib/sysctl.d/50-default.conf` sets `net.ipv4.conf.*.rp_filter = 2`, so the getting-started
  recipe leaves `enp1s0` and the USB NIC at 2. `/etc/sysctl.d/99-velodyne-lidar.conf` adds the
  same glob set to 0, which also covers USB NICs plugged in later. Check with
  `cat /proc/sys/net/ipv4/conf/enp1s0/rp_filter` (`sysctl` is in `/usr/sbin`, not on a normal
  user's PATH).

## Server reachability

Unchanged from the NUC: the forwarder dials `ws://192.168.0.179:8080/ws/ingest` through the
desktop's Windows portproxy. Verify from the 3040 with
`curl http://192.168.0.179:8080/sessions`.
