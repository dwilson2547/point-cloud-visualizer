"""Board layout for carrier_v1: 115 x 72 mm 4-layer SMD board.

Coordinates are mm from the board's top-left corner, y down; rotation in degrees
(KiCad: counter-clockwise on screen).

Floorplan:
  Left edge:      J_PD (top-left) + HUSB238 + TVS + 3x PTC fuses; J_USB (bottom-left) + USBLC6
  Top-left-mid:   TPS54360 12V->5V buck + TLV75733 5V->3.3V LDO
  Bottom-left-mid:FE1.1S 4-port HS USB hub + 12MHz crystal
  Center-bottom:  ESP32-S3-WROOM-1-N16R8 (PCB antenna at bottom edge, y=72) + SW_RST/SW_BOOT + J_DBG
  Center-top:     MAX-M10S-00B GPS + u.FL (top edge) + bias-T; ICM-42688-P IMU
  Right edge:     LiDAR A (top-right: RTL8152B + H1102NL + J_LIDAR_A)
                  LiDAR B (bot-right: RTL8152B + H1102NL + J_LIDAR_B)
"""

W, H = 115.0, 72.0
OX, OY = 100.0, 100.0
EDGE_PARTS = {"J_PD", "J_USB"}

PLACE = {
    # --- USB-C PD In (top-left) + HUSB238 + TVS + 3x 1.5A PTCs
    "J_PD":   (3.65, 16.0, 270),
    "U_PD":   (13.5, 16.0, 0),
    "C_PD1":  (13.5, 11.2, 0),
    "C_PD2":  (13.5, 20.8, 0),
    "R_VSET": (18.0, 13.0, 90),
    "R_ISET": (18.0, 19.0, 90),
    "D_TVS":  (12.0, 6.0, 0),
    "F_LIDA": (23.0, 7.0, 0),
    "F_LIDB": (23.0, 13.0, 0),
    "F_BUCK": (23.0, 19.0, 0),
    "R_PDS1": (21.5, 24.5, 0),
    "R_PDS2": (26.0, 24.5, 0),

    # --- 12V -> 5V Buck (TPS54360) + 5V -> 3.3V LDO (TLV75733)
    "C_IN1":   (30.5, 10.0, 90),
    "C_IN2":   (34.0, 10.0, 90),
    "U_BUCK":  (40.0, 10.0, 0),
    "C_BOOT":  (40.0, 5.5, 0),
    "D_CATCH": (45.5, 10.5, 270),
    "L_BUCK":  (51.5, 9.0, 90),
    "C_5V1":   (58.5, 6.0, 0),
    "C_5V2":   (58.5, 10.5, 0),
    "R_EN1":   (31.5, 16.5, 90),
    "R_EN2":   (33.5, 16.5, 90),
    "R_RT":    (35.5, 16.5, 90),
    "C_COMP2": (37.5, 16.5, 90),
    "R_COMP":  (39.5, 16.5, 90),
    "C_COMP1": (41.5, 16.5, 90),
    "R_FB2":   (43.5, 17.0, 90),
    "R_FB1":   (45.5, 17.0, 90),
    "U_LDO":   (54.0, 18.0, 0),
    "C_LDO_IN":(50.0, 18.0, 90),
    "C_3V3_1": (58.5, 18.0, 90),
    "C_3V3_2": (61.5, 18.0, 90),
    "D_PWR":   (57.0, 23.0, 0),
    "R_PWR":   (53.5, 23.0, 0),

    # --- USB-C HS Data (bottom-left) + ESD + VBUS OR + FE1.1S Hub
    "J_USB":      (3.65, 48.0, 270),
    "R_CC1":      (11.5, 42.5, 0),
    "R_CC2":      (11.5, 53.5, 0),
    "U_ESD":      (13.0, 48.0, 0),
    "C_VBUS_D":   (17.5, 43.0, 90),
    "D_USB5V":    (17.5, 53.5, 0),
    "U_HUB":      (29.0, 48.0, 0),
    "Y_HUB":      (23.0, 38.0, 0),
    "C_HX1":      (20.0, 34.0, 0),
    "C_HX2":      (26.0, 34.0, 0),
    "R_REXT":     (35.0, 40.5, 0),
    "R_HUB_RST":  (23.0, 58.0, 0),
    "C_HUB_RST":  (27.0, 58.0, 0),
    "R_HUB_VBUSM":(23.0, 62.0, 0),
    "R_HUB_BUSJ": (27.5, 62.0, 0),
    "R_HUB_OVCJ": (32.0, 62.0, 0),
    "C_HUB_5V":   (36.0, 56.5, 90),
    "C_HUB_3V3":  (40.5, 56.5, 90),
    "C_HUB_3V3O": (40.5, 51.0, 90),
    "C_HUB_1V8":  (40.5, 45.5, 90),
    "R_HUB_33":   (35.0, 51.0, 0),

    # --- ESP32-S3-WROOM-1-N16R8 (center-bottom, antenna at y=72 bottom edge)
    "U_MCU":  (58.0, 55.0, 180),
    "C_MCU1": (45.0, 44.0, 90),
    "C_MCU2": (45.0, 48.0, 90),
    "R_EN":   (45.0, 52.0, 90),
    "C_EN":   (45.0, 56.0, 90),
    "R_BOOT": (45.0, 60.0, 90),
    "SW_RST": (26.0, 30.0, 0),
    "SW_BOOT":(35.5, 30.0, 0),
    "R_SDA":  (54.0, 39.0, 0),
    "R_SCL":  (59.0, 39.0, 0),
    "D_STS":  (69.5, 42.0, 0),
    "R_STS":  (69.5, 45.0, 0),
    "J_DBG":  (47.0, 30.0, 90),

    # --- GPS (MAX-M10S + u.FL on top edge) & IMU (ICM-42688-P)
    "U_GPS":   (68.0, 14.0, 90),
    "C_GPS1":  (64.5, 22.5, 0),
    "C_GPS2":  (68.5, 22.5, 0),
    "J_GPS":   (71.3, 3.5, 270),
    "L_BIAS":  (74.5, 6.5, 0),
    "C_BIAS":  (77.0, 6.5, 90),
    "R_BIAS":  (77.0, 10.5, 90),
    "U_IMU":   (62.0, 30.0, 0),
    "C_IMU1":  (58.0, 30.0, 90),
    "C_IMU2":  (66.0, 30.0, 90),
    "JP_FSYNC":(62.0, 35.0, 0),

    # --- LiDAR A (top-right): RTL8152B + 25MHz + H1102NL + B8B-XH-A
    "U_ETH_A":   (83.5, 18.0, 0),
    "Y_ETH_A":   (83.5, 10.5, 0),
    "C_EX1_A":   (80.5, 6.5, 0),
    "C_EX2_A":   (86.5, 6.5, 0),
    "R_RSET_A":  (78.0, 16.0, 90),
    "R_ISO_A":   (78.0, 20.0, 90),
    "C_E33_A":   (80.0, 24.5, 0),
    "C_E10_A":   (84.0, 24.5, 0),
    "C_E5V_A":   (88.0, 24.5, 0),
    "R_TP0_A":   (89.5, 13.0, 0),
    "R_TN0_A":   (89.5, 15.5, 0),
    "R_RP1_A":   (89.5, 18.0, 0),
    "R_RN1_A":   (89.5, 20.5, 0),
    "C_TCT_A":   (92.0, 14.0, 90),
    "C_RCT_A":   (92.0, 19.5, 90),
    "T_ETH_A":   (100.5, 17.0, 0),
    "R_BS1_A":   (98.5, 8.0, 0),
    "R_BS2_A":   (102.5, 8.0, 0),
    "C_BS_A":    (100.5, 4.5, 0),
    "J_LIDAR_A": (111.0, 27.0, 90),

    # --- LiDAR B (bottom-right): RTL8152B + 25MHz + H1102NL + B8B-XH-A
    "U_ETH_B":   (83.5, 52.0, 0),
    "Y_ETH_B":   (83.5, 44.5, 0),
    "C_EX1_B":   (80.5, 40.5, 0),
    "C_EX2_B":   (86.5, 40.5, 0),
    "R_RSET_B":  (78.0, 50.0, 90),
    "R_ISO_B":   (78.0, 54.0, 90),
    "C_E33_B":   (80.0, 58.5, 0),
    "C_E10_B":   (84.0, 58.5, 0),
    "C_E5V_B":   (88.0, 58.5, 0),
    "R_TP0_B":   (89.5, 47.0, 0),
    "R_TN0_B":   (89.5, 49.5, 0),
    "R_RP1_B":   (89.5, 52.0, 0),
    "R_RN1_B":   (89.5, 54.5, 0),
    "C_TCT_B":   (92.0, 48.0, 90),
    "C_RCT_B":   (92.0, 53.5, 90),
    "T_ETH_B":   (100.5, 51.0, 0),
    "R_BS1_B":   (98.5, 62.0, 0),
    "R_BS2_B":   (102.5, 62.0, 0),
    "C_BS_B":    (100.5, 66.0, 0),
    "J_LIDAR_B": (111.0, 61.0, 90),

    # --- M2 mounting holes at corners
    "H1": (3.5, 3.5, 0),
    "H2": (W - 3.5, 3.5, 0),
    "H3": (3.5, H - 3.5, 0),
    "H4": (W - 3.5, H - 3.5, 0),
}

PLANES = {"In1.Cu": "GND", "In2.Cu": "+3V3"}
KEEPOUTS = []

# 50-ohm microstrip from MAX-M10S RF_IN (71.3, 9.25) to u.FL J_GPS (71.3, 1.975)
RF_NET = "GPS_RF"
RF_WIDTH = 0.25
RF_STITCH = [(69.0, 5.5), (73.5, 5.5)]

NET_CLASSES = {
    "Power": {
        "clearance": 0.2,
        "track_width": 0.6,
        "via_diameter": 0.8,
        "via_drill": 0.4,
        "nets": ["+12V", "+12V_A", "+12V_B", "VIN_BUCK", "+5V", "VBUS_DATA", "BUCK_SW", "+3V3", "GND"],
    },
    "USB_Diff": {
        "clearance": 0.12,
        "track_width": 0.2,
        "via_diameter": 0.45,
        "via_drill": 0.25,
        "diff_pair_width": 0.2,
        "diff_pair_gap": 0.15,
        "nets": ["USB_HOST_DP", "USB_HOST_DN", "USB_ETHA_DP", "USB_ETHA_DN",
                 "USB_ETHB_DP", "USB_ETHB_DN", "USB_ESP_DP", "USB_ESP_DN"],
    },
    "ETH_Diff": {
        "clearance": 0.12,
        "track_width": 0.18,
        "via_diameter": 0.45,
        "via_drill": 0.25,
        "diff_pair_width": 0.18,
        "diff_pair_gap": 0.15,
        "nets": ["ETHA_MDIP0", "ETHA_MDIN0", "ETHA_MDIP1", "ETHA_MDIN1",
                 "ETHB_MDIP0", "ETHB_MDIN0", "ETHB_MDIP1", "ETHB_MDIN1",
                 "LA_TXP", "LA_TXN", "LA_RXP", "LA_RXN",
                 "LB_TXP", "LB_TXN", "LB_RXP", "LB_RXN"],
    },
}

FRONT_SILK = [
    ("PD 12V IN", 2.5, 8.0, 1.2),
    ("USB DATA",  2.5, 39.0, 1.2),
    ("LIDAR A",   104.0, 6.0, 1.2),
    ("LIDAR B",   104.0, 40.0, 1.2),
    ("GPS ANT",   65.0, 2.0, 1.0),
    ("RST",       38.0, 63.0, 1.0),
    ("BOOT",      45.0, 63.0, 1.0),
    ("DBG",       71.5, 52.0, 1.0),
]

BACK_SILK = [
    ("Dual VLP-16 Carrier v1.0", 57.5, 36.0, 1.8),
]
