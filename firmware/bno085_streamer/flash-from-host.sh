#!/usr/bin/env bash
# Flash an app image onto the ESP32-S3-Zero from the capture host, which has no arduino-cli.
# Build on a dev machine (README "Build and flash"), copy <build>/bno085_streamer.ino.bin over,
# then:  ./flash-from-host.sh bno085_streamer.ino.bin
#
# Uses Debian's esptool package (apt install esptool; 4.7, which ships no flasher stub, hence
# --no-stub). The running TinyUSB app reboots into the ROM loader on esptool's reset. The loader
# then has the force-download flag set (RTC_CNTL_OPTION1, 0x6000812C bit 0), which esptool 4.7
# does not clear, so a plain reset boots straight back into the loader: clear it, then reset.
# Flashing never cuts the IMU's power, so a wedged BNO085 stays wedged (see
# docs/issues/2026_12_17_bno085_wedged_writes_dropped.md).
set -u
BIN=${1:?usage: flash-from-host.sh <app.bin>}
PORT=${PORT:-/dev/ttyACM0}
E="esptool --chip esp32s3 --port $PORT --no-stub"
if lsusb | grep -q 303a:822b; then          # the app is running: reboot it into the loader
  $E --before default_reset --after no_reset chip_id >/dev/null 2>&1
  sleep 4
fi
lsusb | grep -q 303a:1001 || { echo "ESP32 is not in the ROM loader:"; lsusb | grep 303a; exit 1; }
$E --before no_reset --after no_reset write_flash 0x10000 "$BIN" 2>&1 | grep -E "Wrote|Hash|rror"
$E --before default_reset --after hard_reset write_mem 0x6000812C 0 1 2>&1 | grep -E "rror"
sleep 5
lsusb | grep 303a    # expect 303a:822b Waveshare ESP32-S3-Zero
