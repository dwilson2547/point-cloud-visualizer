# NUC capture relay (Skull Canyon, `ssh sls`)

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

# 2. Launch with the printed offset (detached; log at ~/pcv-forwarder.log)
setsid nohup npx tsx src/vlp16-forwarder.ts \
  --session-id vlp16-<what>-$(date +%F) \
  --server-url ws://192.168.0.179:8080/ws/ingest \
  --calibration-file vlp16-calibration.json \
  --imu-serial /dev/ttyACM0 \
  --imu-deskew-yaw-axis z --imu-deskew-sign 1 --imu-deskew-offset-us <from-the-tool> \
  --imu-gravity-tau-ms 1500 \
  > ~/pcv-forwarder.log 2>&1 < /dev/null &
```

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
