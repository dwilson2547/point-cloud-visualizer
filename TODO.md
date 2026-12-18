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
