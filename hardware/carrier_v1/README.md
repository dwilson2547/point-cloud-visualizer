---
source: generator
---

# Dual VLP-16 Carrier Board (`carrier_v1`) — Project Scope & Hardware Design

Custom 4-layer SMD carrier PCB (JLCPCB assembly) for the `point-cloud-visualizer` handheld
dual VLP-16 Lite rig. Consolidates power distribution, dual-LiDAR Ethernet-over-USB aggregation,
the ESP32-S3 BLE/IMU/sync controller, the ICM-42688-P IMU, and the MAX-M10S GPS onto one board.

> **Do not order this board as is.** Review of 2026-12-16, design against datasheets and the exported
> files. ERC and DRC pass regardless: neither can see wrong symbol pin maps or missing net classes.
>
> | part | problem | status |
> |---|---|---|
> | `HUSB238` (12 V USB-C PD) | Symbol pin map is wrong. Datasheet: 1 VIN, 2 D+, 3 D−, 4 CC1, 5 CC2, 6 SDA, 7 SCL, 8 VSET, 9 ISET, 10 GATE, EP GND. Board: 1 CC2, 2 CC1, 3 GND, 4 +12V, 5 VDD, 6 ISET, 9 VSET. It cannot negotiate 12 V. | verified |
> | `HUSB238` ISET | 10 k asks for about 2 A; 3 A needs 22.6 k | verified |
> | `D_USB5V` (bench supply OR) | Diode is reversed | verified |
> | `MAX-M10S` pin 15 `VIO_SEL` | Grounded (1.8 V I/O, 1.98 V max) while V_IO is at 3.3 V | verified |
> | `RTL8152B` ×2 (Ethernet) | Pinout very likely wrong. A community pinout has 11 VDD5, 7/8 USB, 21/22 crystal, 24 RSET, 6 GND; the board has 5 V on 15, USB on 12/13, crystal on 9/10, RSET on 7. | ⚠ unverified, no official 24-pin datasheet found |
> | `ICM-42688-P` (IMU) | The firmware only supports the BNO085 | verified |
> | Power tracks | `+12V` (59 mm), `+5V` (186 mm) and `+3V3` run at 0.15 mm, not the 0.6 mm Power class: `gen/build.py` assigns classes to `/+12V`, but these nets have no slash. `+12V` carries everything, about 1.6–2.3 A. | verified |
> | Placement file | `fab/` parts are offset from the Gerbers by (100, −172) mm: the CPL uses the drill origin, the Gerbers the page origin | verified |
> | GPS antenna track | 12.7 mm autorouted at 0.15 mm instead of the planned 0.25 mm 50 Ω line (`rf=None` in `gen/build.py`) | verified |
>
> Two descriptions in these docs do not match the design: the `FE1.1S` has a single transaction
> translator, not MTT, and the BOM uses `H1102NLT` magnetics, not `HR641680E`.

> **Next revision: a 65 W power budget, and power the capture host** (user, 2026-12-17). The rig
> runs from a battery that supplies up to 140 W on one USB-C port, so design the power input and
> rails around 65 W instead of the 12 V / 3 A (36 W) contract below. The Wyse 3040
> ([`docs/wyse-3040-capture-host.md`](../../docs/wyse-3040-capture-host.md)) goes into the grip's
> flat foot with its power button reachable, and runs from this board instead of its own adapter.
> Rig layout, top to bottom: the two angled lidars, a cavity holding the ESP32 and IMU, the pistol
> grip, the foot it stands on.
> - **20 V input.** 65 W is the 20 V / 3.25 A PD contract. Above 3 A needs a 5 A e-marked cable;
>   with an ordinary cable the source stops at 20 V / 3 A (60 W). The original `HUSB238` stops at
>   20 V (the `HUSB238A` goes to 28 V); its VSET/ISET resistor tables are in the Hynetek datasheet.
> - **A 12 V rail from a 20 V → 12 V buck**, feeding both lidars (9–18 V) and the 3040, each
>   through its own PTC. The 3040 gets a spare `+12V` / `GND` header, cabled down the grip to its
>   4.0 × 1.7 mm barrel jack.
> - **Known loads:** lidars 8 W typical each (Puck LITE datasheet), about 24 W for the pair at
>   spin-up (this README's figure below); logic 2.5–3.5 W (estimate below). The 3040 measured
>   6.3 W peak at the wall, 4.7–5.5 W idle (2026-12-17, Kill-a-Watt), during dual-lidar
>   capture plus a full-speed SSD write, with the WiFi dongle, SSD, USB NIC and ESP32 on its
>   ports. That includes its adapter's losses, so the 12 V branch draws less. Unmeasured: the
>   buck's losses.
> - The 3040 is a 12 V unit (user, 2026-12-17). It keeps USB powered while off, so anything on
>   its USB ports drains the battery while it is shut down.
> - **Route the IMU's reset.** If the board keeps a BNO085 (the firmware supports only it, see
>   the defects above), wire its NRST to an ESP32 GPIO. A BNO085 can wedge so that only NRST or
>   a power cut clears it, and the firmware resets it before every bring-up
>   ([issue](../../docs/issues/2026_12_17_bno085_wedged_writes_dropped.md)).
> - The `+12V` track-width defect above carries all of this; the new input net needs the Power
>   class too.

## 1. Project Scope & Architecture

### Goals
1. **Single-cable power (USB-C PD):** Accept USB-C Power Delivery (`12 V @ 3 A` negotiated via
   `HUSB238`) to power both VLP-16 Lite sensors (`9–18 V` input range) and step down to `5 V` and
   `3.3 V` for onboard logic.
2. **Single-cable data (USB-C High-Speed Hub):** Aggregate both VLP-16 Lite Ethernet streams (via
   two `RTL8152B` USB-to-10/100 Ethernet bridges) and the `ESP32-S3` native USB CDC stream onto a
   single `480 Mbps` USB 2.0 High-Speed upstream port (`FE1.1S` MTT hub), eliminating separate
   Ethernet/USB dongles and keeping the two sensor subnets isolated (`192.168.1.x` and
   `192.168.2.x`).
3. **Onboard Sensors & Sync:**
   - **MCU + BLE:** `ESP32-S3-WROOM-1-N16R8` (native USB CDC to host, NimBLE GATT server to the
     Android control app, I2C + UART + PPS/NMEA sync).
   - **IMU:** `ICM-42688-P` (6-axis, I2C, `INT1` + `FSYNC` connected to GPS/MCU `PPS` via solder
     jumper).
   - **GPS:** `MAX-M10S-00B` with `u.FL` external antenna header and always-on `3.3 V` active
     antenna bias-T (for standard active ceramic GPS antennas).
4. **Panel-Mount LiDAR Breakouts:** Two 8-pin JST-XH headers (`J_LIDAR_A`, `J_LIDAR_B`) breaking
   out fused `+12 V`, `GND`, `10/100BASE-TX` (`TX+/TX-/RX+/RX-`), and shared `PPS` + `NMEA_TX`
   sync lines for wiring to the user's Hirose `HR10A-10R-12S` / `HR10A-10P-12P` panel connectors.
5. **Bench USB-only Debug:** `5 V` from the USB-C data port OR-s into the `+5 V` rail via a
   Schottky diode so the ESP32-S3, USB hub, IMU, and GPS can be flashed and tested without PD
   plugged in (while blocking back-feed to the host).

### Feasibility & Bandwidth / Power Budgets
- **USB Bandwidth:** Two VLP-16 Lites stream ~`7.5 Mbit/s` each (~`15 Mbit/s` total, ~`30 Mbit/s`
  worst-case dual return). The `FE1.1S` is a **480 Mbit/s** USB 2.0 High-Speed hub with
  Multi-Transaction Translator (MTT), so the Full-Speed (`12 Mbit/s`) ESP32-S3 on Port 3 does not
  throttle the High-Speed `RTL8152B` adapters on Ports 1 & 2.
- **Power Budget (at 12 V PD):**
  - 2 × VLP-16 Lite: ~`16 W` typ (`24 W` peak spin-up), ~`1.3–2.0 A` @ `12 V` total.
  - Onboard 5 V / 3.3 V logic (`FE1.1S`, 2 × `RTL8152B`, `ESP32-S3`, `ICM-42688-P`, `MAX-M10S`,
    active GPS antenna): ~`2.5–3.5 W` (`~0.3 A` @ `12 V`).
  - Total: ~`19 W` typ, ~`27.5 W` peak — comfortably within a `12 V / 3 A` (`36 W`) USB-C PD
    supply. Each LiDAR port is individually protected by a `1.5 A` hold (`3 A` trip) resettable PTC
    polyfuse.

### Block Diagram
```
  [USB-C PD In] ──► HUSB238 (12V 3A) ──► SMBJ26CA TVS ─┬─► 1.5A PTC ──► J_LIDAR_A (+12V)
                                                       ├─► 1.5A PTC ──► J_LIDAR_B (+12V)
                                                       └─► 1.5A PTC ──► TPS54360 (5V 3.5A)
                                                                              │
  [USB-C Data]  ──► USBLC6 ESD ──► FE1.1S (480M USB Hub) ◄─── B5819W OR ──────┤
                     (5V VBUS)       ├── P1: RTL8152B #1 ─► HR641680E ─► J_LIDAR_A (ETH)
                                     ├── P2: RTL8152B #2 ─► HR641680E ─► J_LIDAR_B (ETH)
                                     └── P3: ESP32-S3 (GPIO19/20)        │
                                               │                         ▼
                                       TLV75733 (3.3V 1A)        +3.3V Logic Rail
                                               ├── ICM-42688-P (I2C GPIO8/9, INT GPIO21)
                                               ├── MAX-M10S (UART GPIO17/18, PPS GPIO7)
                                               │     └── u.FL + 3.3V Active Antenna Bias-T
                                               └── Shared PPS/NMEA Sync (GPIO4/5) ─► J_LIDAR_A/B
```

## 2. Connector Pinouts

### `J_LIDAR_A` / `J_LIDAR_B` (`B8B-XH-A(LF)(SN)`, 2.5 mm JST-XH, 3 A/pin)
Wire to the `HR10A-10R-12S` panel connectors (pins 7–8 are optional for hardware PPS/NMEA sync):

| Pin | Signal | Notes |
|---|---|---|
| 1 | `+12V_A` / `+12V_B` | Fused 12 V (1.5 A hold PTC) |
| 2 | `GND` | Power & sync ground |
| 3 | `TX+` | 10/100BASE-TX pair A+ (via `HR641680E`) |
| 4 | `TX-` | 10/100BASE-TX pair A− |
| 5 | `RX+` | 10/100BASE-TX pair B+ |
| 6 | `RX-` | 10/100BASE-TX pair B− |
| 7 | `LIDAR_PPS` | 3.3 V 1 Hz PPS from ESP32-S3 (`GPIO4`) |
| 8 | `LIDAR_NMEA` | 3.3 V GPRMC UART TX from ESP32-S3 (`GPIO5`) |

## 3. Build & Verification

```bash
cd tools/point-cloud-visualizer/hardware/carrier_v1
python3 gen/build.py            # schematic -> ERC -> netlist -> BOM -> layout -> Freerouting -> DRC -> fab
python3 gen/build.py sch        # schematic + ERC + BOM only
python3 gen/bom.py --stock      # verify every BOM line against live JLCPCB stock
```
