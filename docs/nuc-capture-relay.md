# NUC capture relay (Skull Canyon, `ssh sls`)

> **The rig's capture host is now the Wyse 3040** (`ssh 3040tc`, since 2026-12-17): its setup is in
> [`wyse-3040-capture-host.md`](wyse-3040-capture-host.md). The capture commands below (§2–3) run
> there with the IMU flags that page gives: the serial port belongs to the phone control service.

The walk-around-the-house capture host: the VLP-16 and the ESP32-S3-Zero IMU plug into the
NUC's own ports, a thin forwarder runs there, and everything streams to the server on the
desktop over WiFi. No Windows relays involved — the NUC reads both devices directly.

State as provisioned (2026-12-13): Ubuntu 22.04 (HWE kernel 6.8), the workspace at
`~/workspace` (github ssh access works), node v24 via nvm, arduino-cli at `~/bin/arduino-cli`
(esp32 core 3.3.8 + SparkFun BNO08x lib installed — the NUC can reflash the streamer
itself), `vlp16-calibration.json` copied in (gitignored per-host file).

## 1. Network (done once, persists)

- **Sensor NIC** (`eno1`): netplan `/etc/netplan/60-velodyne.yaml`, static
  `192.168.1.100/24`, and `/etc/sysctl.d/99-velodyne-lidar.conf` with `rp_filter = 0`
  (`docs/vlp16-getting-started.md` § Linux has both recipes). Verify:
  `ping 192.168.1.201` and `curl http://192.168.1.201/cgi/status.json`.
- ⚠ **Do not plug `eno1` into an ordinary network as it is.** It keeps the fixed address above and does not ask the router for
  one. On a `192.168.1.x` network that address may belong to something else: on 2026-12-22 it clashed with another device,
  and the NUC did not show up under a name or address of its own. It still answers on its IPv6 link-local address
  (`ping -6 ff02::1%<interface>`, then `ip -6 neigh`). For use as a worker, set `dhcp4: true` instead of the fixed address in
  `/etc/netplan/60-velodyne.yaml`; the rig no longer uses this machine.
- **Server reachability**: the server runs in NAT'd WSL on the desktop; a Windows portproxy
  bridges it (elevated PowerShell on the desktop, re-run if the WSL IP changes):
  ```powershell
  netsh interface portproxy add v4tov4 listenaddress=0.0.0.0 listenport=8080 connectaddress=<wsl-ip> connectport=8080
  ```
  The NUC dials `ws://192.168.0.179:8080/ws/ingest` (the desktop's LAN address). Verify
  from the NUC: `curl http://192.168.0.179:8080/sessions`.
- **WiFi** is the uplink: `wlp3s0`, DHCP on the LAN.

## 2. Start a capture

```bash
ssh sls
cd ~/workspace/tools/point-cloud-visualizer
export NVM_DIR=$HOME/.nvm && . $NVM_DIR/nvm.sh

# 1. Measure the deskew offset FIRST — every session, and again if the lidar's
#    top-of-hour counter wraps mid-capture (deskew coverage silently falls back to
#    raw registration after a wrap; the health line shows it: `imu deskew N/M spins`).
timeout 30 npx tsx scripts/measure-deskew-offset.ts --imu-serial /dev/ttyACM0

# 2. Launch with the printed offset (detached; log at ~/pcv-forwarder.log).
#    --spool-dir enables outage buffering: a lost server connection no longer
#    ends the walk — frames spool to the SSD, the session auto-resumes, and the
#    spool replays before live data. /mnt/pcv-buffer is the scratch SSD
#    (ext4, label pcv-buffer; see "Outage buffering" below).
setsid nohup npx tsx src/vlp16-forwarder.ts \
  --session-id vlp16-<what>-$(date +%F) \
  --server-url ws://192.168.0.179:8080/ws/ingest \
  --calibration-file vlp16-calibration.json \
  --imu-serial /dev/ttyACM0 \
  --imu-deskew-yaw-axis z --imu-deskew-sign 1 --imu-deskew-offset-us <from-the-tool> \
  --imu-gravity-tau-ms 1500 \
  --spool-dir /mnt/pcv-buffer/pcv-spool \
  > ~/pcv-forwarder.log 2>&1 < /dev/null &
```

On the dual head, add `--lidar-from-imu-xyzw -0.382683,0,0,0.923880` to sensor A's forwarder (the one
that carries the IMU). Without it the gyro corrects about the wrong axes, which is worse than no
deskew on fast turns ([`dual-vlp16-head.md`](dual-vlp16-head.md), "IMU mount").

Watch: `tail -f ~/pcv-forwarder.log` (packets/spins/records climbing), and the server's
health line (`curl http://192.168.0.179:8080/sessions`, or the dev server console) for
`imu deskew N/M spins, gravity A/M spins` — both fractions should hit ~100% after the
first seconds.

## 3. Stop a capture

```bash
pkill -INT -f vlp16-forwarder   # SIGINT: it drains and sends close_session
```

The session closes on the server (`closed: true` in `/sessions`); the process may linger
a few seconds on the serial handle — `pkill -TERM` after if needed.

## Gotchas recorded the hard way

- **Raw termios is set by the tools** (`stty -F … raw -echo -ixon -ixoff` before
  opening the IMU) — see
  [`issues/2026_12_13_tty_ixon_eats_binary_serial_streams.md`](issues/2026_12_13_tty_ixon_eats_binary_serial_streams.md).
  If a new reader garbles a binary stream, that flag is the first suspect.
- **The IMU relay-vs-serial distinction**: on this box the ESP32 is a local device
  (`--imu-serial /dev/ttyACM0`); the `--imu-tcp` listener + Windows COM relay is the
  desktop-WSL pattern, not this one.
- **Lidar hour rollover**: the sensor's µs counter wraps every hour; deskew falls back
  gracefully but re-measure + restart the capture if a walk spans a wrap.
- **Session-start gaps**: the handoff from the measure tool leaves one burst of IMU seq
  gaps (the device ring flush); the health line's `gaps` counter staying flat afterwards
  is normal.
- **Windows-side portproxy** dies with the desktop's WSL restarts — if the NUC can't
  reach the server, re-check the WSL IP and re-add the portproxy rule.

## Outage buffering (`--spool-dir`, 0.9.10)

The capture host streams over WiFi, and the old forwarder dropped every frame while the
server was unreachable — a single bad roaming handoff could gut a walk. With
`--spool-dir <path>` the forwarder instead:

1. **Buffers to SSD** — wire frames append to rolling 16 MB segment files under
   `<path>/<session-id>-NNNNNN.spoolseg`. Live RAM use stays bounded; once the total
   reaches `--spool-max-gb` (default 16 GB) *new* frames are dropped and counted, per
   the flash-life rule — never the buffered prefix.
2. **Auto-reconnects** — exponential backoff 1 s → 15 s, then `resume_session` with the
   same `raw_capture` block. The server rebuilds the raw-capture pipeline and appends to
   the *same* `<session>.raw` journal, so the capture stays one lossless record
   (resuming with changed flags is refused: "different raw_capture config").
3. **Replays ack-gated** — segments send FIFO, and a segment is deleted only after the
   server's ack stream goes quiet (its journaling is synchronous on receipt), so a
   disconnect mid-replay re-sends at most the one segment in flight. A crash-torn
   segment tail self-heals: the next run appends to a fresh segment and discards the
   torn bytes.

What a wifi blip looks like in the log:

```
server connection lost — buffering under /mnt/pcv-buffer/pcv-spool, reconnecting in 2s
session vlp16-house-2026-12-15 resumed at server sequence 1043
spool: replaying 41.9 MB
spool: replay complete
```

The buffer SSD on the NUC: `/dev/sdb` (USB-SATA scratch disk), ext4, label `pcv-buffer`,
mounted at `/mnt/pcv-buffer` via fstab (`LABEL=pcv-buffer /mnt/pcv-buffer ext4
defaults,noatime,nofail 0 2`). Mount it writable by the capture user:
`sudo chown -R $USER: /mnt/pcv-buffer`.
