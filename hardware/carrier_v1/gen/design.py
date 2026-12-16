"""Dual VLP-16 Carrier Board v1 (all SMD, JLCPCB assembly): the one source of truth.

Every part, its JLCPCB C-number, its pins and nets. make_lib.py, make_sch.py,
netlist.py, and bom.py read this file.

Blocks:
  pd     USB-C PD sink (HUSB238 @ 12V 3A) + TVS + 3x 1.5A PTC polyfuses
  power  12V -> 5V (TPS54360 3.5A) -> 3.3V (TLV75733 1A) + USB VBUS 5V OR diode
  hub    USB-C HS Data (TYPE-C-31-M-12 + USBLC6) -> FE1.1S 4-port HS MTT hub
  eth_a  RTL8152B #1 + 25MHz + H1102NL + J_LIDAR_A (8P JST-XH)
  eth_b  RTL8152B #2 + 25MHz + H1102NL + J_LIDAR_B (8P JST-XH)
  mcu    ESP32-S3-WROOM-1-N16R8 (native USB on hub P3, BLE, I2C, UART, PPS/NMEA sync)
  gps    MAX-M10S-00B + u.FL + always-on 3.3V active antenna bias-T
  imu    ICM-42688-P (I2C, INT1, FSYNC via JP_FSYNC)
"""

PROJECT = "carrier_v1"
TITLE = "Dual VLP-16 Carrier Board v1 (4-layer SMD)"
REV = "v1.0"
DATE = "2026-12-14"
LIB = "carrier"

# --- footprints --------------------------------------------------------------
R0603 = "Resistor_SMD:R_0603_1608Metric"
R1206 = "Resistor_SMD:R_1206_3216Metric"
C0603 = "Capacitor_SMD:C_0603_1608Metric"
C0805 = "Capacitor_SMD:C_0805_2012Metric"
C1206 = "Capacitor_SMD:C_1206_3216Metric"
C1210 = "Capacitor_SMD:C_1210_3225Metric"
L0402 = "Inductor_SMD:L_0402_1005Metric"
LED0603 = "LED_SMD:LED_0603_1608Metric"
SW_TACT = "Button_Switch_SMD:SW_Push_1P1T_XKB_TS-1187A"
TP = "TestPoint:TestPoint_Pad_D1.0mm"
SJ_BRIDGED = "Jumper:SolderJumper-2_P1.3mm_Bridged_RoundedPad1.0x1.5mm"

# --- passives: value -> (JLCPCB part, footprint, value text) ----------------
RES = {
    "10":    ("C17903",  R1206, "10R 1206"),
    "49.9":  ("C23185",  R0603, "49.9R"),
    "75":    ("C4275",   R0603, "75R"),
    "1k":    ("C21190",  R0603, "1k"),
    "2.49k": ("C22908",  R0603, "2.49k"),
    "2.7k":  ("C13167",  R0603, "2.7k"),
    "4.7k":  ("C23162",  R0603, "4.7k"),
    "5.1k":  ("C23186",  R0603, "5.1k"),
    "10k":   ("C25804",  R0603, "10k"),
    "13k":   ("C22797",  R0603, "13k"),
    "68k":   ("C23231",  R0603, "68k"),
    "82k":   ("C23254",  R0603, "82k"),
    "100k":  ("C25803",  R0603, "100k"),
    "160k":  ("C22813",  R0603, "160k"),
    "510k":  ("C23192",  R0603, "510k"),
}
CAP = {
    "18p":     ("C107040", C0603, "18p C0G"),
    "39p":     ("C1666",   C0603, "39p C0G"),
    "6.8n":    ("C1631",   C0603, "6.8n"),
    "10n":     ("C57112",  C0603, "10n"),
    "100n":    ("C14663",  C0603, "100n"),
    "1u":      ("C15849",  C0603, "1u"),
    "2.2u":    ("C23630",  C0603, "2.2u"),
    "10u":     ("C15850",  C0805, "10u 25V"),
    "22u":     ("C45783",  C0805, "22u 25V"),
    "2.2u100": ("C55151",  C1210, "2.2u 100V X7R"),
    "47u":     ("C77101",  C1210, "47u 16V X5R"),
    "1n2k":    ("C9196",   C1206, "1n 2kV X7R"),
}

PARTS = {}
BLOCKS = ["pd", "power", "hub", "eth_a", "eth_b", "mcu", "gps", "imu"]


def part(ref, sym, fp, value, lcsc, nets, block):
    assert ref not in PARTS, ref
    PARTS[ref] = dict(sym=sym, fp=fp, value=value, lcsc=lcsc, nets=nets, block=block)


def R(ref, val, a, b, block):
    lcsc, fp, text = RES[val]
    part(ref, "Device:R", fp, text, lcsc, {"1": a, "2": b}, block)


def C(ref, val, a, b, block):
    lcsc, fp, text = CAP[val]
    part(ref, "Device:C", fp, text, lcsc, {"1": a, "2": b}, block)


# --- pd: USB-C PD Sink (12V 3A) + TVS + 3x 1.5A PTC polyfuses ----------------
part("J_PD", "Connector:USB_C_Receptacle_USB2.0_16P",
     f"{LIB}:USB_C_HRO_TYPE-C-31-M-12_Edge", "USB-C PD In", "C165948",
     {"A1": "GND", "B1": "GND", "A12": "GND", "B12": "GND", "SH": "GND",
      "A4": "+12V", "B4": "+12V", "A9": "+12V", "B9": "+12V",
      "A5": "PD_CC1", "B5": "PD_CC2",
      "A6": "NC", "B6": "NC", "A7": "NC", "B7": "NC",
      "A8": "NC", "B8": "NC"}, "pd")
part("U_PD", f"{LIB}:HUSB238",
     "Package_DFN_QFN:DFN-10-1EP_3x3mm_P0.5mm_EP1.65x2.38mm_ThermalVias",
     "HUSB238", "C7471904",
     {"1": "PD_CC2", "2": "PD_CC1", "3": "GND", "4": "+12V", "5": "PD_VDD",
      "6": "PD_ISET", "7": "NC", "8": "NC", "9": "PD_VSET",
      "10": "NC", "11": "GND"}, "pd")
C("C_PD1", "1u", "PD_VDD", "GND", "pd")
C("C_PD2", "100n", "+12V", "GND", "pd")
# HUSB238 VSET/ISET resistors: 10k / 10k strap 12V / 3A
R("R_VSET", "10k", "PD_VSET", "GND", "pd")
R("R_ISET", "10k", "PD_ISET", "GND", "pd")
part("D_TVS", "Device:D_TVS", "Diode_SMD:D_SMB", "SMBJ26CA", "C19077581",
     {"1": "+12V", "2": "GND"}, "pd")
part("F_LIDA", "Device:Polyfuse", "Fuse:Fuse_1812_4532Metric", "1.5A 24V PTC", "C883153",
     {"1": "+12V", "2": "+12V_A"}, "pd")
part("F_LIDB", "Device:Polyfuse", "Fuse:Fuse_1812_4532Metric", "1.5A 24V PTC", "C883153",
     {"1": "+12V", "2": "+12V_B"}, "pd")
part("F_BUCK", "Device:Polyfuse", "Fuse:Fuse_1812_4532Metric", "1.5A 24V PTC", "C883153",
     {"1": "+12V", "2": "VIN_BUCK"}, "pd")
# PD 12V sense divider to ESP32 GPIO1 (100k / 10k -> ~1.09V @ 12V)
R("R_PDS1", "100k", "+12V", "PD_SENSE", "pd")
R("R_PDS2", "10k", "PD_SENSE", "GND", "pd")

# --- power: 12V -> 5V (TPS54360) -> 3.3V (TLV75733) + USB VBUS OR diode -----
C("C_IN1", "2.2u100", "VIN_BUCK", "GND", "power")
C("C_IN2", "2.2u100", "VIN_BUCK", "GND", "power")
R("R_EN1", "510k", "VIN_BUCK", "BUCK_EN", "power")
R("R_EN2", "82k", "BUCK_EN", "GND", "power")
part("U_BUCK", "Regulator_Switching:TPS54360DDA", "Package_SO:TI_SO-PowerPAD-8_ThermalVias",
     "TPS54360DDA", "C44377",
     {"1": "BUCK_BOOT", "2": "VIN_BUCK", "3": "BUCK_EN", "4": "BUCK_RT", "5": "BUCK_FB",
      "6": "BUCK_COMP", "7": "GND", "8": "BUCK_SW", "9": "GND"}, "power")
R("R_RT", "160k", "BUCK_RT", "GND", "power")
C("C_BOOT", "100n", "BUCK_BOOT", "BUCK_SW", "power")
part("L_BUCK", "Device:L", "Inductor_SMD:L_Changjiang_FXL0630", "8.2uH 6A", "C167222",
     {"1": "BUCK_SW", "2": "+5V"}, "power")
part("D_CATCH", "Device:D_Schottky", "Diode_SMD:D_SMA", "SS36", "C7420367",
     {"1": "BUCK_SW", "2": "GND"}, "power")
C("C_5V1", "47u", "+5V", "GND", "power")
C("C_5V2", "47u", "+5V", "GND", "power")
R("R_FB1", "68k", "+5V", "BUCK_FB", "power")
R("R_FB2", "13k", "BUCK_FB", "GND", "power")
R("R_COMP", "13k", "BUCK_COMP", "BUCK_CRC", "power")
C("C_COMP1", "6.8n", "BUCK_CRC", "GND", "power")
C("C_COMP2", "39p", "BUCK_COMP", "GND", "power")

# USB-C data VBUS OR-ing into +5V for bench programming without PD
part("D_USB5V", "Device:D_Schottky", "Diode_SMD:D_SOD-123", "B5819W", "C2943878",
     {"1": "VBUS_DATA", "2": "+5V"}, "power")

# 5V -> 3.3V LDO
C("C_LDO_IN", "1u", "+5V", "GND", "power")
part("U_LDO", "Regulator_Linear:TLV75733PDBV", "Package_TO_SOT_SMD:SOT-23-5",
     "TLV75733PDBV", "C485517",
     {"1": "+5V", "2": "GND", "3": "+5V", "4": "NC", "5": "+3V3"}, "power")
C("C_3V3_1", "10u", "+3V3", "GND", "power")
C("C_3V3_2", "100n", "+3V3", "GND", "power")

# Power LED (3.3V)
part("D_PWR", "Device:LED", LED0603, "GREEN", "C12624", {"1": "GND", "2": "LED_PWR_A"}, "power")
R("R_PWR", "1k", "+3V3", "LED_PWR_A", "power")

# --- hub: USB-C HS Data + ESD + FE1.1S 4-port HS MTT Hub ---------------------
part("J_USB", "Connector:USB_C_Receptacle_USB2.0_16P",
     f"{LIB}:USB_C_HRO_TYPE-C-31-M-12_Edge", "USB-C Data", "C165948",
     {"A1": "GND", "B1": "GND", "A12": "GND", "B12": "GND", "SH": "GND",
      "A4": "VBUS_DATA", "B4": "VBUS_DATA", "A9": "VBUS_DATA", "B9": "VBUS_DATA",
      "A5": "USB_CC1", "B5": "USB_CC2",
      "A6": "USB_HOST_DP", "B6": "USB_HOST_DP",
      "A7": "USB_HOST_DN", "B7": "USB_HOST_DN",
      "A8": "NC", "B8": "NC"}, "hub")
R("R_CC1", "5.1k", "USB_CC1", "GND", "hub")
R("R_CC2", "5.1k", "USB_CC2", "GND", "hub")
part("U_ESD", "Power_Protection:USBLC6-2SC6", "Package_TO_SOT_SMD:SOT-23-6",
     "USBLC6-2SC6", "C2827654",
     {"1": "USB_HOST_DP", "2": "GND", "3": "USB_HOST_DN",
      "4": "USB_HOST_DN", "5": "VBUS_DATA", "6": "USB_HOST_DP"}, "hub")
C("C_VBUS_D", "100n", "VBUS_DATA", "GND", "hub")

part("U_HUB", "Interface_USB:FE1.1s", "Package_SO:SSOP-28_3.9x9.9mm_P0.635mm",
     "FE1.1s", "C9359",
     {"1": "GND", "2": "HUB_XO", "3": "HUB_XI",
      "4": "NC", "5": "NC",
      "6": "USB_ESP_DN", "7": "USB_ESP_DP",
      "8": "USB_ETHB_DN", "9": "USB_ETHB_DP",
      "10": "USB_ETHA_DN", "11": "USB_ETHA_DP",
      "12": "HUB_VD18O", "13": "HUB_VD33", "14": "HUB_REXT",
      "15": "USB_HOST_DN", "16": "USB_HOST_DP",
      "17": "HUB_RST", "18": "HUB_VBUSM", "19": "HUB_BUSJ",
      "20": "+5V", "21": "HUB_VD33O", "22": "NC",
      "23": "NC", "24": "NC",
      "25": "NC", "26": "HUB_OVCJ", "27": "NC",
      "28": "HUB_VD18O"}, "hub")
part("Y_HUB", "Device:Crystal_GND24", "Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm",
     "12MHz", "C9002",
     {"1": "HUB_XI", "2": "GND", "3": "HUB_XO", "4": "GND"}, "hub")
C("C_HX1", "18p", "HUB_XI", "GND", "hub")
C("C_HX2", "18p", "HUB_XO", "GND", "hub")
R("R_REXT", "2.7k", "HUB_REXT", "GND", "hub")
R("R_HUB_RST", "100k", "HUB_VD33", "HUB_RST", "hub")
C("C_HUB_RST", "100n", "HUB_RST", "GND", "hub")
R("R_HUB_VBUSM", "10k", "VBUS_DATA", "HUB_VBUSM", "hub")
R("R_HUB_BUSJ", "10k", "HUB_VD33", "HUB_BUSJ", "hub")     # self-powered hub
R("R_HUB_OVCJ", "10k", "HUB_VD33", "HUB_OVCJ", "hub")     # no overcurrent fault
C("C_HUB_5V", "10u", "+5V", "GND", "hub")
C("C_HUB_3V3", "1u", "HUB_VD33", "GND", "hub")
C("C_HUB_3V3O", "1u", "HUB_VD33O", "GND", "hub")
C("C_HUB_1V8", "1u", "HUB_VD18O", "GND", "hub")
# Tie HUB_VD33O -> HUB_VD33
R("R_HUB_33", "10", "HUB_VD33O", "HUB_VD33", "hub")

# --- eth_a & eth_b: RTL8152B + 25MHz + H1102NL + 8P JST-XH -----------------
for s, pwr12, dp, dm, b in [
    ("A", "+12V_A", "USB_ETHA_DP", "USB_ETHA_DN", "eth_a"),
    ("B", "+12V_B", "USB_ETHB_DP", "USB_ETHB_DN", "eth_b"),
]:
    part(f"U_ETH_{s}", f"{LIB}:RTL8152B",
         "Package_DFN_QFN:HVQFN-24-1EP_4x4mm_P0.5mm_EP2.5x2.5mm_ThermalVias",
         "RTL8152B", "C50656",
         {"1": f"ETH{s}_3V3", "2": f"ETH{s}_MDIP0", "3": f"ETH{s}_MDIN0",
          "4": f"ETH{s}_MDIP1", "5": f"ETH{s}_MDIN1",
          "6": f"ETH{s}_1V0", "7": f"ETH{s}_RSET", "8": f"ETH{s}_1V0",
          "9": f"ETH{s}_XI", "10": f"ETH{s}_XO", "11": f"ETH{s}_3V3",
          "12": dp, "13": dm, "14": f"ETH{s}_3V3",
          "15": "+5V", "16": f"ETH{s}_3V3",
          "17": f"NC_E{s}_SK", "18": f"NC_E{s}_DI", "19": f"NC_E{s}_DO", "20": f"NC_E{s}_CS",
          "21": f"NC_E{s}_L0", "22": f"NC_E{s}_L1", "23": f"ETH{s}_ISO", "24": f"NC_E{s}_WK",
          "25": "GND"}, b)
    part(f"Y_ETH_{s}", "Device:Crystal_GND24", "Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm",
         "25MHz", "C9006",
         {"1": f"ETH{s}_XI", "2": "GND", "3": f"ETH{s}_XO", "4": "GND"}, b)
    C(f"C_EX1_{s}", "18p", f"ETH{s}_XI", "GND", b)
    C(f"C_EX2_{s}", "18p", f"ETH{s}_XO", "GND", b)
    R(f"R_RSET_{s}", "2.49k", f"ETH{s}_RSET", "GND", b)
    R(f"R_ISO_{s}", "10k", f"ETH{s}_3V3", f"ETH{s}_ISO", b)
    C(f"C_E33_{s}", "2.2u", f"ETH{s}_3V3", "GND", b)
    C(f"C_E10_{s}", "2.2u", f"ETH{s}_1V0", "GND", b)
    C(f"C_E5V_{s}", "100n", "+5V", "GND", b)
    # 49.9R termination + center-tap bypass
    R(f"R_TP0_{s}", "49.9", f"ETH{s}_MDIP0", f"ETH{s}_TCT", b)
    R(f"R_TN0_{s}", "49.9", f"ETH{s}_MDIN0", f"ETH{s}_TCT", b)
    R(f"R_RP1_{s}", "49.9", f"ETH{s}_MDIP1", f"ETH{s}_RCT", b)
    R(f"R_RN1_{s}", "49.9", f"ETH{s}_MDIN1", f"ETH{s}_RCT", b)
    C(f"C_TCT_{s}", "100n", f"ETH{s}_TCT", "GND", b)
    C(f"C_RCT_{s}", "100n", f"ETH{s}_RCT", "GND", b)

    part(f"T_ETH_{s}", f"{LIB}:H1102NL",
         "Transformer_SMD:Transformer_Ethernet_CNDtek_H1102N",
         "H1102NLT", "C18584",
         {"1": f"ETH{s}_MDIP0", "2": f"ETH{s}_TCT", "3": f"ETH{s}_MDIN0",
          "6": f"ETH{s}_MDIP1", "7": f"ETH{s}_RCT", "8": f"ETH{s}_MDIN1",
          "16": f"L{s}_TXP", "15": f"L{s}_TCT", "14": f"L{s}_TXN",
          "11": f"L{s}_RXP", "10": f"L{s}_RCT", "9": f"L{s}_RXN"}, b)
    # Bob Smith 75R + 1nF 2kV termination on cable side center taps
    R(f"R_BS1_{s}", "75", f"L{s}_TCT", f"L{s}_BS", b)
    R(f"R_BS2_{s}", "75", f"L{s}_RCT", f"L{s}_BS", b)
    C(f"C_BS_{s}", "1n2k", f"L{s}_BS", "GND", b)

    part(f"J_LIDAR_{s}", "Connector_Generic:Conn_01x08",
         "Connector_JST:JST_XH_B8B-XH-A_1x08_P2.50mm_Vertical",
         f"VLP-16 {s} XH-8P", "C157972",
         {"1": pwr12, "2": "GND",
          "3": f"L{s}_TXP", "4": f"L{s}_TXN",
          "5": f"L{s}_RXP", "6": f"L{s}_RXN",
          "7": "LIDAR_PPS", "8": "LIDAR_NMEA"}, b)

# --- mcu: ESP32-S3-WROOM-1-N16R8 ---------------------------------------------
part("U_MCU", "RF_Module:ESP32-S3-WROOM-1",
     "RF_Module:ESP32-S3-WROOM-1", "ESP32-S3-WROOM-1-N16R8", "C2913202",
     {"1": "GND", "2": "+3V3", "3": "ESP_EN",
      "4": "LIDAR_PPS", "5": "LIDAR_NMEA", "6": "NC", "7": "GPS_PPS",
      "8": "NC", "9": "NC", "10": "GPS_RX", "11": "GPS_TX",
      "12": "I2C_SDA", "13": "USB_ESP_DN", "14": "USB_ESP_DP",
      "15": "NC", "16": "NC", "17": "I2C_SCL", "18": "STATUS_LED",
      "19": "NC", "20": "NC", "21": "NC", "22": "NC",
      "23": "IMU_INT", "24": "NC", "25": "NC", "26": "NC",
      "27": "ESP_BOOT", "28": "NC", "29": "NC", "30": "NC",
      "31": "NC", "32": "NC", "33": "NC", "34": "NC",
      "35": "NC", "36": "DBG_RX", "37": "DBG_TX",
      "38": "NC", "39": "PD_SENSE", "40": "GND", "41": "GND"}, "mcu")
C("C_MCU1", "10u", "+3V3", "GND", "mcu")
C("C_MCU2", "100n", "+3V3", "GND", "mcu")
R("R_EN", "10k", "+3V3", "ESP_EN", "mcu")
C("C_EN", "1u", "ESP_EN", "GND", "mcu")
R("R_BOOT", "10k", "+3V3", "ESP_BOOT", "mcu")
part("SW_RST", "Switch:SW_Push", SW_TACT, "RESET", "C318884", {"1": "ESP_EN", "2": "GND"}, "mcu")
part("SW_BOOT", "Switch:SW_Push", SW_TACT, "BOOT", "C318884", {"1": "ESP_BOOT", "2": "GND"}, "mcu")
R("R_SDA", "4.7k", "+3V3", "I2C_SDA", "mcu")
R("R_SCL", "4.7k", "+3V3", "I2C_SCL", "mcu")
part("D_STS", "Device:LED", LED0603, "RED", "C2286", {"1": "GND", "2": "LED_STS_A"}, "mcu")
R("R_STS", "1k", "STATUS_LED", "LED_STS_A", "mcu")
part("J_DBG", "Connector_Generic:Conn_01x03",
     "Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical", "UART0 DBG", None,
     {"1": "DBG_TX", "2": "DBG_RX", "3": "GND"}, "mcu")

# --- gps: MAX-M10S-00B + u.FL + always-on 3.3V active antenna bias-T ---------
part("U_GPS", "RF_GPS:MAX-M10S", "RF_GPS:ublox_MAX", "MAX-M10S-00B", "C4153167",
     {"1": "GND", "2": "GPS_TX", "3": "GPS_RX", "4": "GPS_PPS", "5": "NC",
      "6": "+3V3", "7": "+3V3", "8": "+3V3", "9": "NC", "10": "GND",
      "11": "GPS_RF", "12": "GND", "13": "NC", "14": "NC",
      "15": "GND", "16": "I2C_SDA", "17": "I2C_SCL", "18": "NC"}, "gps")
C("C_GPS1", "100n", "+3V3", "GND", "gps")
C("C_GPS2", "10u", "+3V3", "GND", "gps")
# Active antenna bias-T: always-on 3.3V -> 10R -> 47nH choke -> GPS_RF
R("R_BIAS", "10", "+3V3", "GPS_ANT_PWR", "gps")
C("C_BIAS", "100n", "GPS_ANT_PWR", "GND", "gps")
part("L_BIAS", "Device:L", L0402, "47nH", "C395068",
     {"1": "GPS_ANT_PWR", "2": "GPS_RF"}, "gps")
part("J_GPS", "Connector:Conn_Coaxial", "Connector_Coaxial:U.FL_Hirose_U.FL-R-SMT-1_Vertical",
     "U.FL GPS", "C88374", {"1": "GPS_RF", "2": "GND"}, "gps")

# --- imu: ICM-42688-P (I2C, INT1, FSYNC via JP_FSYNC) ------------------------
part("U_IMU", f"{LIB}:ICM-42688-P",
     "Package_LGA:LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y",
     "ICM-42688-P", "C1850418",
     {"1": "GND", "2": "GND", "3": "GND", "4": "IMU_INT",
      "5": "+3V3", "6": "GND", "7": "GND", "8": "+3V3",
      "9": "IMU_FSYNC", "10": "NC", "11": "NC",
      "12": "+3V3", "13": "I2C_SCL", "14": "I2C_SDA"}, "imu")
C("C_IMU1", "100n", "+3V3", "GND", "imu")
C("C_IMU2", "2.2u", "+3V3", "GND", "imu")
part("JP_FSYNC", "Jumper:SolderJumper_2_Bridged", SJ_BRIDGED, "GPS_PPS->FSYNC", None,
     {"1": "GPS_PPS", "2": "IMU_FSYNC"}, "imu")

# --- schematic metadata ------------------------------------------------------
POWER_NETS = ["+12V", "+5V", "+3V3", "GND"]
FLAG_NETS = ["+12V", "+5V", "GND", "VBUS_DATA", "+12V_A", "+12V_B", "VIN_BUCK", "HUB_VD33"]
BLOCK_TITLES = {
    "pd": "USB-C PD Sink (12V 3A) & LiDAR Fuses",
    "power": "Power: 12V -> 5V Buck (3.5A) -> 3.3V LDO (1A)",
    "hub": "USB-C HS Data + ESD + FE1.1S 4-Port Hub",
    "eth_a": "LiDAR A: RTL8152B + H1102NL + JST-XH 8P",
    "eth_b": "LiDAR B: RTL8152B + H1102NL + JST-XH 8P",
    "mcu": "ESP32-S3-WROOM-1-N16R8 (BLE + Native USB + Sync)",
    "gps": "MAX-M10S-00B + u.FL Active Antenna Bias-T",
    "imu": "ICM-42688-P 6-Axis IMU (I2C + FSYNC)",
}
NO_CONNECT = []
NOTES = [
    "Dual VLP-16 Carrier Board v1.0 - 4-layer SMD (JLCPCB assembly)",
    "PD In: HUSB238 negotiates 12V 3A; 3x 1.5A PTC fuses protect LiDAR A, LiDAR B, and 5V buck.",
    "USB Hub: FE1.1S 480M MTT hub -> P1 RTL8152B (LiDAR A), P2 RTL8152B (LiDAR B), P3 ESP32-S3.",
    "GPS: MAX-M10S-00B with always-on 3.3V active antenna bias-T on u.FL.",
    "IMU: Genuine TDK ICM-42688-P (C1850418), I2C GPIO8/9, INT1 GPIO21, FSYNC from GPS_PPS.",
]
