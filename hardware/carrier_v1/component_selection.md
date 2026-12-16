# `carrier_v1` Component Selection & JLCPCB Stock

Stock and pricing verified against the `jlcparts` catalogue export (`2026-12-14T19:46:53Z`) using
`gen/jlc_stock.py`.

## Major ICs & Connectors

| Function | Part | JLCPCB # | Stock | $ @10 | Notes |
|---|---|---|---|---|---|
| MCU + BLE | `ESP32-S3-WROOM-1-N16R8` | `C2913202` | 11,758 | 4.71 | 16 MB flash, 8 MB octal PSRAM, PCB antenna, native USB |
| IMU | `ICM-42688-P` (TDK) | `C1850418` | 1,243 | 20.03 | Genuine TDK 6-axis; same LGA-14 land pattern as `dongle_v2` |
| GPS | `MAX-M10S-00B` | `C4153167` | 205 | 10.54 | u-blox M10 GNSS receiver, 1.76–3.6 V |
| USB 2.0 Hub | `FE1.1S-BSOP28BCN` | `C9359` | 27,772 | 0.58 | 4-port USB 2.0 HS (480 Mbps) MTT hub, SSOP-28 |
| USB-Ethernet (×2) | `RTL8152B-VB-CG` | `C50656` | 20,607 | 0.84 | USB 2.0 to 10/100 Ethernet, QFN-24-EP (4×4) |
| Eth Magnetics (×2) | `HR641680E` | `C189555` | 96,963 | 0.40 | 10/100BASE-T 1:1 1.5 kV isolation transformer, SMD-16P |
| USB-C PD Sink | `HUSB238_002DD` | `C7471904` | 9,642 | 0.47 | Standalone/resistor-strapped PD 3.0 sink, DFN-10L (3×3) |
| 12 V → 5 V Buck | `TPS54360DDAR` | `C44377` | 65,030 | 0.60 | 4.5–60 V in, 3.5 A out |
| 5 V → 3.3 V LDO | `TLV75733PDBVR` | `C485517` | 63,705 | 0.20 | 1 A low-dropout regulator |
| USB-C Receptacle (×2) | `TYPE-C-31-M-12` | `C165948` | 367,975 | 0.19 | 16-pin SMD USB-C (PD in + HS data) |
| LiDAR Breakout (×2) | `B8B-XH-A(LF)(SN)` | `C157972` | 6,111 | 0.15 | 8-pin 2.5 mm JST-XH vertical header (3 A/pin) |
| GPS Antenna Header | `U.FL-R-SMT-1(80)` | `C88374` | 155,144 | 0.12 | 50 Ω coaxial jack + always-on 3.3 V active bias-T |

## Protection, Crystals, and Support Parts

| Function | Part | JLCPCB # | Stock | $ @10 | Notes |
|---|---|---|---|---|---|
| 12 V TVS | `SMBJ26CA` | `C19077581` | 689,364 | 0.06 | Bidirectional TVS on PD VBUS |
| PTC Polyfuse (×3) | `BSMD1812-150-24V` | `C883153` | 56,557 | 0.08 | 1.5 A hold / 3 A trip, 24 V |
| Buck Catch Diode | `SS36` | `C7420367` | 598,457 | 0.04 | 60 V 3 A Schottky (SMA) |
| USB VBUS OR Diode | `B5819W` | `C2943878` | 1,565,424 | 0.02 | 40 V 1 A Schottky (SOD-123) |
| USB ESD | `USBLC6-2SC6` | `C2827654` | 206,484 | 0.05 | High-speed USB D+/D− ESD |
| Buck Inductor | `FXL0630-8R2-M` | `C167222` | 10,150 | 0.11 | 8.2 µH 6 A molded inductor |
| 12 MHz Crystal (Hub) | `X322512MSB4SI` | `C9002` | 134,433 | 0.10 | SMD3225-4P, 20 pF |
| 25 MHz Crystal (×2 Eth) | `X322525MOB4SI` | `C9006` | 216,729 | 0.10 | SMD3225-4P, 12 pF |
| GPS Bias-T Inductor | `VHF100505HQ47NJT` | `C395068` | 199,421 | 0.01 | 47 nH 0402 RF choke |
| 2 kV Eth Cap (×2) | `1206B102K202NT` | `C9196` | 2,425,006 | 0.02 | 1 nF 2 kV X7R 1206 |
| Tactile Switch (×2) | `TS-1187A-B-A-B` | `C318884` | 296,384 | 0.02 | RESET and BOOT buttons |
| Status LEDs (×3) | `KT-0603G` / `KT-0603R` | `C12624` / `C2286` | 524k / 7.8M | 0.01 | Power, ESP32 status |
