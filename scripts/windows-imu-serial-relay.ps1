# Windows-side serial relay for the BNO085 IMU stream.
#
# Companion to windows-udp-relay.ps1: WSL2 runs in NAT mode on this machine, so the
# ESP32-S3-Zero's USB CDC port lands on the Windows side as a COM port. This script
# bridges that COM port to a TCP connection to the WSL eth0 address, where the
# forwarder consumes it with:  --imu-tcp <wsl-ip>:9870
#
# The stream is raw binary (20-byte records, firmware/bno085-streamer/README.md) —
# no line endings, so this relay must forward bytes, not lines.
#
# Usage:
#   .\windows-imu-serial-relay.ps1                        # COM port from board autodetect
#   .\windows-imu-serial-relay.ps1 -ComPort COM7          # explicit port
#   .\windows-imu-serial-relay.ps1 -WslIp 172.31.15.17     # skip auto-detection
#
# Ctrl+C stops it. Prints a byte count every 10 s so a silent drop is visible.
# Find the COM port in Device Manager: "USB Serial Device (COM n)" appears when the
# ESP32-S3-Zero is plugged in (it enumerates after the sketch is flashed).

param(
    [string]$ComPort = "",
    [string]$WslIp = "",
    [int]$Port = 9870
)

$ErrorActionPreference = "Stop"

if (-not $ComPort) {
    # First "USB Serial Device" (the ESP32-S3 native USB CDC).
    $found = Get-CimInstance Win32_PnPEntity |
        Where-Object { $_.Name -match "USB Serial Device \((COM\d+)\)" } |
        Select-Object -First 1
    if ($found) {
        $ComPort = [regex]::Match($found.Name, "(COM\d+)").Groups[1].Value
    }
}
if (-not $ComPort) { throw "no USB serial device found; pass -ComPort explicitly" }

if (-not $WslIp) {
    # First address reported by `wsl hostname -I` is the NAT eth0 IP.
    $WslIp = (wsl.exe -e sh -c "hostname -I" | Select-Object -First 1).Trim().Split(" ")[0]
}
if (-not $WslIp) { throw "could not detect the WSL IP; pass -WslIp explicitly" }

$serial = New-Object System.IO.Ports.SerialPort($ComPort, 115200)
$serial.ReadBufferSize = 1048576
$serial.DtrEnable = $true   # some CDC firmwares only stream once DTR is asserted
$serial.Open()
$serial.DiscardInBuffer()   # drop pre-connect bytes so the stream starts fresh
                              # (the forwarder still resyncs the record phase on
                              #  connect — src/vlp16-forwarder.ts — so a partial
                              #  first record is handled even if the buffer refills)

$client = New-Object System.Net.Sockets.TcpClient
$client.NoDelay = $true
$client.Connect($WslIp, $Port)
$stream = $client.GetStream()

Write-Host "Relaying $ComPort -> ${WslIp}:$Port (Ctrl+C to stop)"

$buffer = New-Object byte[] 4096
$count = 0L
$deadline = [DateTime]::UtcNow.AddSeconds(10)
try {
    while ($true) {
        $read = $serial.BaseStream.Read($buffer, 0, $buffer.Length)
        if ($read -gt 0) {
            $stream.Write($buffer, 0, $read)
            $stream.Flush()
            $count += $read
        }
        if ([DateTime]::UtcNow -ge $deadline) {
            Write-Host ("{0} forwarded {1} bytes in the last 10s" -f $ComPort, $count)
            $count = 0
            $deadline = [DateTime]::UtcNow.AddSeconds(10)
        }
    }
}
finally {
    $serial.Close()
    $stream.Close()
    $client.Close()
}
