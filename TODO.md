# TODO

## Capture host (Wyse 3040, `ssh 3040tc`)

- [x] **No continuous writes to the eMMC; logs go to the buffer SSD when it is present.** Done
      2026-12-18: journal in RAM and copied to the SSD while mounted, swap off, `noatime`,
      apt/man-db/dpkg-db-backup timers off. eMMC writes 888 → 16 KiB per 90 s idle. Setup and
      verification: `docs/wyse-3040-capture-host.md`, "No continuous writes to the eMMC".
- [x] **The buffer SSD mounts when plugged in after boot** and unmounts when unplugged; the empty
      mountpoint is immutable, so nothing lands on the eMMC while the drive is absent. Done
      2026-12-18 (same doc section).
- [x] Reboot test with the SSD plugged in (2026-12-18): passed once swap auto-discovery was turned off
      (`systemd.gpt_auto=0`); the first reboot had brought swap back.
- [ ] Boot without the SSD: no failed units, nothing written under `/mnt/pcv-buffer`, the SSD mounts
      when plugged in afterwards.
- [ ] Pull the SSD while it is mounted (not only after a clean unmount) and check the mount stops
      and the copy restarts on replug.

## Phone control (`docs/phone-control.md`)

- [ ] Join a second network from the page, open the page with the phone offline, and shut the rig down from it.
- [ ] Keep a capture safe when the server is out of reach. Stop and shutdown drop what is not sent (the
      forwarder deletes its spool on close), and a dropout is held in memory until the connection is
      reported closed, not on the SSD. Send new frames to the spool once the socket backs up, keep the spool
      on Stop, and deliver it later. Then test a dropout of several minutes.

## Server back-end on Wyse 5070s (`ssh 5070n1`, `docs/wyse-5070-server-node.md`)

- [x] Whole server path measured, and two server processes installed at boot (2026-12-20): one process
      per lidar is needed, recordings stay complete.
- [x] Live map lag on the 5070, first part (2026-12-20): the odometry worker takes the next spin while the
      last one is fused. The one-minute house walk that ended 18 s behind now stays about half a second behind.
- [ ] Live map lag after 2 to 3 minutes: the viewer's map tile refresh (`refreshLiveBases`) grows with the map.
      Replay `walk-2026-12-20-221715` a+b for its full 262 s with a viewer on each; numbers in the 5070 doc.
- [ ] Live map gaps after a Wi-Fi dropout: the queue holds 100 spins (`MAX_QUEUED_SPINS`), about 10 s.
- [x] Intel 9260 Wi-Fi works (2026-12-20) with `pcie_port_pm=off`; the slot's port suspending to
      D3cold left the link untrainable. Joined to the home Wi-Fi as a backup to the cable, power
      saving off; cable-unplug test passed.
- [ ] Optional: DHCP reservations for the 5070's two addresses (`.126` cable, `.127` Wi-Fi), so the
      `5070n1` / `5070n1-wifi` SSH aliases keep working.
