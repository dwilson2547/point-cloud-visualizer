# TODO

## Capture host (Wyse 3040, `ssh 3040tc`)

- [ ] **No continuous writes to the eMMC; logs go to the buffer SSD when it is present.** Found
      2026-12-18 (Debian 13.8, forwarders not running):
      - journald is persistent on the eMMC: `/var/log/journal` exists, so the default
        `Storage=auto` means persistent. No rsyslog is installed; the journal is the syslog.
      - The eMMC took 888 KiB of writes in 90 s at idle; `systemd-journald` caused 448 KiB of it,
        the ext4 journal (`jbd2/mmcblk0p2-8`) 44 KiB. A USB plug-in landed inside that window, so
        the idle rate without it is probably lower.
      - Swap is a 790 MiB partition on the eMMC (`mmcblk0p3`), unused at the time.
      - Periodic writers: apt-daily / apt-daily-upgrade, man-db, dpkg-db-backup, logrotate timers.
      - Already in RAM: `/tmp` and `/dev/shm` are tmpfs.

      Planned fix: journald `Storage=volatile` (RAM, capped with `RuntimeMaxUse`) plus a unit
      bound to the SSD's mount that copies the journal to the SSD while it is mounted; swap off
      (or zram); the apt/man-db timers off. Verify by measuring `mmcblk0` writes in
      `/proc/diskstats` over a capture, with and without the SSD.

- [ ] **The buffer SSD does not mount when plugged in after boot.** Seen 2026-12-18: `sda`
      (label `pcv-buffer`) attached, `/mnt/pcv-buffer` not a mountpoint. The fstab entry is
      `nofail`, which mounts only at boot. Until it is mounted, `/mnt/pcv-buffer` is a plain
      root-owned directory on the eMMC: a forwarder running as `daniel` fails to spool there,
      anything running as root would write to the eMMC. Option: add `x-systemd.automount` to the
      fstab entry, so the path mounts on first access and fails (rather than falling through to
      the eMMC) while the drive is absent. Until then: `sudo mount /mnt/pcv-buffer` before a
      capture.
