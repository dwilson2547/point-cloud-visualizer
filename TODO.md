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

- [ ] Join a second network from the page, and open the page with the phone offline.
- [ ] Keep a capture safe when the server is out of reach. Stop and shutdown drop what is not sent (the
      forwarder deletes its spool on close), and a dropout is held in memory until the connection is
      reported closed, not on the SSD. Send new frames to the spool once the socket backs up, keep the spool
      on Stop, and deliver it later. Then test a dropout of several minutes.

## Viewer

- [ ] The **connect** button (under **advanced**) has a second copy of the pipeline panel's code inside its click
      handler (`public/viewer.js`, since 0.9.17), so each click adds the panel's listeners and timers again. Found
      by reading, 2026-12-20; effect in use not tested.

## Server back-end on Wyse 5070s (`ssh 5070n1`, `docs/wyse-5070-server-node.md`)

- [x] Whole server path measured, and two server processes installed at boot (2026-12-20): one process
      per lidar is needed, recordings stay complete.
- [x] Live map lag on the 5070, first part (2026-12-20): the odometry worker takes the next spin while the
      last one is fused. The one-minute house walk that ended 18 s behind now stays about half a second behind.
- [ ] Live map lag after about 3 minutes with a viewer open (none without, since `61f6ee7`): the viewer's map tile refresh (`refreshLiveBases`) grows with the map.
      Replay `walk-2026-12-20-221715` a+b for its full 262 s with a viewer on each; numbers in the 5070 doc.
- [ ] Storage: a cleaner for finished captures (user's idea, 2026-12-20: keep the finished scene, wipe or archive the
      rest; not decided). Measured on `walk-2026-12-20-221715`, both lidars, 262 s, GB per hour: batch logs (`.log`)
      28.4, raw 6.8, map chunks 3.4. The logs can go once the final map is made: a replay of the raw rebuilds them, but
      alignment reads them, so not before. Raw, tested on 49 MB of B: `xz -6` leaves 43%; with azimuth, distance and
      reflectivity stored separately and distances as differences per laser, 28% (gzip 32%). Try the raw of a whole
      session and one replay from the archive before anything is deleted.
- [ ] Live joined map (`src/live-join.ts`, built and tested on the desktop 2026-12-21): put it on the 5070, steps in
      `docs/dual-vlp16-head.md`. First replay `walk-2026-12-20-221715` there and read how many spins it leaves out,
      then a real capture with the viewer open.
- [ ] Put the forwarder fix of 2026-12-21 on the Wyse 3040
      (`docs/issues/2026_12_21_forwarder_exits_when_link_breaks_during_replay.md`).
- [ ] Packets that were sent twice after a broken replay look like a lidar restart to `join-walk` and the live join.
      Drop the ones the recording already has.
- [ ] ⚠ From reading the code, not tried: when a connection ends, frames the forwarder had already handed to it are
      lost, because only frames that come in after that go to the SSD. And a replayed segment counts as arrived after
      300 ms without an ack, also when the link has only stalled. A ping that the server answers after the frames would
      tell for certain.
- [ ] Live map gaps after a Wi-Fi dropout: the queue holds 100 spins (`MAX_QUEUED_SPINS`), about 10 s.
- [x] Intel 9260 Wi-Fi works (2026-12-20) with `pcie_port_pm=off`; the slot's port suspending to
      D3cold left the link untrainable. Joined to the home Wi-Fi as a backup to the cable, power
      saving off; cable-unplug test passed.
- [ ] Optional: DHCP reservations for the 5070's two addresses (`.126` cable, `.127` Wi-Fi), so the
      `5070n1` / `5070n1-wifi` SSH aliases keep working.
