# Windows-side UDP relay for the VLP-16 sensor stream.
#
# On this machine WSL2 runs in NAT mode (Windows 10 build 19045 does not support
# mirrored networking), so the sensor's limited-broadcast UDP to 255.255.255.255
# reaches the Windows host but never crosses into the WSL VM. NAT does permit
# host-to-WSL unicast, so this script binds the sensor ports on Windows and
# forwards every datagram unicast to the WSL eth0 address, where the VLP-16
# client's 0.0.0.0-bound socket receives it.
#
# Run from an elevated-or-not PowerShell; requires the firewall allow rules for
# UDP 2368 and 8308 (see docs/vlp16-getting-started.md and
# docs/issues/2026_07_17_windows_firewall_public_profile_drops_vlp16_udp.md).
#
# Usage:
#   .\windows-udp-relay.ps1                       # relays 2368 and 8308 to the current WSL IP
#   .\windows-udp-relay.ps1 -Ports 2368          # subset of ports
#   .\windows-udp-relay.ps1 -WslIp 172.31.15.17   # skip auto-detection
#
# The WSL NAT address can change when the WSL VM restarts; re-run the relay if
# the client stops receiving. Ctrl+C stops it. Prints a per-10s packet count so
# a silent drop is visible immediately.

param(
    [int[]]$Ports = @(2368, 8308),
    [string]$WslIp = ""
)

$ErrorActionPreference = "Stop"

if (-not $WslIp) {
    # First address reported by `wsl hostname -I` is the NAT eth0 IP.
    $WslIp = (wsl.exe -e sh -c "hostname -I" | Select-Object -First 1).Trim().Split(" ")[0]
}
if (-not $WslIp) { throw "could not detect the WSL IP; pass -WslIp explicitly" }
Write-Host "Relaying UDP ports $($Ports -join ', ') -> ${WslIp} (Ctrl+C to stop)"

$listeners = @{}
foreach ($port in $Ports) {
    $rx = New-Object System.Net.Sockets.UdpClient($port)          # binds 0.0.0.0:<port>
    $tx = New-Object System.Net.Sockets.UdpClient
    $tx.Connect($WslIp, $port)
    $listeners[$port] = @{ rx = $rx; tx = $tx; count = 0 }
}

$deadline = [DateTime]::UtcNow.AddSeconds(10)
try {
    while ($true) {
        foreach ($port in $Ports) {
            $l = $listeners[$port]
            while ($l.rx.Available -gt 0) {
                $remote = New-Object System.Net.IPEndPoint ([System.Net.IPAddress]::Any, 0)
                $b = $l.rx.Receive([ref]$remote)
                [void]$l.tx.Send($b, $b.Length)
                $l.count++
            }
        }
        if ([DateTime]::UtcNow -ge $deadline) {
            foreach ($port in $Ports) {
                $l = $listeners[$port]
                Write-Host ("{0} forwarded {1} packets in the last 10s" -f $port, $l.count)
                $l.count = 0
            }
            $deadline = [DateTime]::UtcNow.AddSeconds(10)
        }
        Start-Sleep -Milliseconds 2
    }
}
finally {
    foreach ($port in $Ports) {
        $listeners[$port].rx.Close()
        $listeners[$port].tx.Close()
    }
}
