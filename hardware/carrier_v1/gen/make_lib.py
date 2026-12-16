"""Write carrier_v1's project library: carrier.kicad_sym (ICM-42688-P, HUSB238,
RTL8152B, H1102NL), carrier.pretty/ (edge-mount USB-C copy), and sym-lib-table /
fp-lib-table."""

import copy
import os
import uuid

from design import LIB
from sexp import Q, dump, first, parse, q

HERE = os.path.dirname(os.path.abspath(__file__))
PRJ = os.path.dirname(HERE)
KICAD_FP = "/mnt/c/Program Files/KiCad/10.0/share/kicad/footprints"
NS = uuid.UUID("8b2e4c1a-7f3a-4b11-9c22-e1a7f3b4c501")
H = 2.54


def uid(*parts) -> str:
    return str(uuid.uuid5(NS, "/".join(map(str, parts))))


def f(v: float) -> str:
    s = f"{v:.4f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def prop(name, value, x, y, hide=False, justify=None):
    j = f" (justify {justify})" if justify else ""
    h = " (hide yes)" if hide else ""
    return (f'\t\t(property {q(name)} {q(value)} (at {f(x)} {f(y)} 0){h}\n'
            f'\t\t\t(effects (font (size 1.27 1.27)){j}))\n')


def two_side_symbol(name, left_pins, right_pins, footprint, datasheet, descr, width=25.4):
    n = max(len(left_pins), len(right_pins))
    top = (n - 1) // 2
    y_top, y_bot = (top + 1) * H, (top - n) * H
    out = f"\t(symbol {q(name)}\n\t\t(pin_names (offset 1.016))\n"
    out += "\t\t(exclude_from_sim no)\n\t\t(in_bom yes)\n\t\t(on_board yes)\n\t\t(in_pos_files yes)\n"
    out += "\t\t(duplicate_pin_numbers_are_jumpers no)\n"
    out += prop("Reference", "U", -width / 2, y_top + 1.27, justify="left")
    out += prop("Value", name, -width / 2, y_bot - 1.27, justify="left")
    out += prop("Footprint", footprint, 0, 0, hide=True)
    out += prop("Datasheet", datasheet, 0, 0, hide=True)
    out += prop("Description", descr, 0, 0, hide=True)
    out += (f"\t\t(symbol {q(name + '_0_1')}\n"
            f"\t\t\t(rectangle (start {f(-width / 2)} {f(y_top)}) (end {f(width / 2)} {f(y_bot)})\n"
            f"\t\t\t\t(stroke (width 0.254) (type default)) (fill (type background))))\n")
    out += f"\t\t(symbol {q(name + '_1_1')}\n"
    for side, pins in (("L", left_pins), ("R", right_pins)):
        for k, (num, pname, ptype) in enumerate(pins):
            x = -width / 2 - H if side == "L" else width / 2 + H
            out += (f"\t\t\t(pin {ptype} line (at {f(x)} {f((top - k) * H)} {0 if side == 'L' else 180})"
                    f" (length 2.54)\n\t\t\t\t(name {q(pname)} (effects (font (size 1.27 1.27))))\n"
                    f"\t\t\t\t(number {q(num)} (effects (font (size 1.27 1.27)))))\n")
    return out + "\t\t)\n\t\t(embedded_fonts no)\n\t)\n"


# --- Symbols ------------------------------------------------------------------
ICM_LEFT = [("8", "VDD", "power_in"), ("5", "VDDIO", "power_in"), ("12", "AP_CS", "input"),
            ("1", "AP_AD0", "input"), ("2", "RESV", "passive"), ("3", "RESV", "passive"),
            ("7", "RESV", "passive")]
ICM_RIGHT = [("14", "AP_SDA", "bidirectional"), ("13", "AP_SCL", "input"), ("4", "INT1", "output"),
             ("9", "INT2/FSYNC", "bidirectional"), ("10", "RESV", "passive"), ("11", "RESV", "passive"),
             ("6", "GND", "power_in")]

HUSB238_LEFT = [("4", "VBUS", "power_in"), ("5", "VDD", "power_out"), ("2", "CC1", "bidirectional"),
                ("1", "CC2", "bidirectional"), ("3", "GND", "power_in"), ("11", "EP", "power_in")]
HUSB238_RIGHT = [("9", "VSET", "input"), ("6", "ISET", "input"), ("10", "GATE", "output"),
                 ("7", "SDA", "bidirectional"), ("8", "SCL", "input")]

RTL8152B_LEFT = [("15", "VDD5", "power_in"), ("16", "VREG_OUT", "power_out"),
                 ("1", "AVDD33", "power_in"), ("11", "DVDD33", "power_in"), ("14", "AVDD33_USB", "power_in"),
                 ("6", "AVDD10", "power_out"), ("8", "DVDD10", "power_in"),
                 ("12", "USB_DP", "bidirectional"), ("13", "USB_DM", "bidirectional"),
                 ("9", "XTAL1", "input"), ("10", "XTAL2", "output"),
                 ("7", "RSET", "passive"), ("25", "GND", "power_in")]
RTL8152B_RIGHT = [("2", "MDIP0", "bidirectional"), ("3", "MDIN0", "bidirectional"),
                  ("4", "MDIP1", "bidirectional"), ("5", "MDIN1", "bidirectional"),
                  ("21", "LED0", "output"), ("22", "LED1", "output"),
                  ("23", "ISOLATEB", "input"), ("24", "LANWAKEB", "output"),
                  ("17", "EESK", "output"), ("18", "EEDI", "output"),
                  ("19", "EEDO", "passive"), ("20", "EECS", "output")]

H1102NL_LEFT = [("1", "TD+", "passive"), ("2", "TCT", "passive"), ("3", "TD-", "passive"),
                ("6", "RD+", "passive"), ("7", "RCT", "passive"), ("8", "RD-", "passive")]
H1102NL_RIGHT = [("16", "TX+", "passive"), ("15", "TCT_C", "passive"), ("14", "TX-", "passive"),
                 ("11", "RX+", "passive"), ("10", "RCT_C", "passive"), ("9", "RX-", "passive")]


def write_symbols():
    syms = [
        two_side_symbol("ICM-42688-P", ICM_LEFT, ICM_RIGHT,
                        "Package_LGA:LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y",
                        "https://invensense.tdk.com/products/motion-tracking/6-axis/icm-42688-p/",
                        "TDK 6-axis IMU, I2C/SPI, LGA-14 2.5x3mm", width=22.86),
        two_side_symbol("HUSB238", HUSB238_LEFT, HUSB238_RIGHT,
                        "Package_DFN_QFN:DFN-10-1EP_3x3mm_P0.5mm_EP1.65x2.38mm_ThermalVias",
                        "https://www.hynetek.com/uploadfiles/site/219/news/202112/202112021107388407.pdf",
                        "Hynetek USB-C PD 3.0 Sink Controller, DFN-10L", width=20.32),
        two_side_symbol("RTL8152B", RTL8152B_LEFT, RTL8152B_RIGHT,
                        "Package_DFN_QFN:HVQFN-24-1EP_4x4mm_P0.5mm_EP2.5x2.5mm_ThermalVias",
                        "https://www.realtek.com/",
                        "Realtek USB 2.0 to 10/100M Ethernet Controller, QFN-24", width=27.94),
        two_side_symbol("H1102NL", H1102NL_LEFT, H1102NL_RIGHT,
                        "Transformer_SMD:Transformer_Ethernet_CNDtek_H1102N",
                        "https://productfinder.pulseelectronics.com/api/open/part-attachments/datasheet/H1102NL",
                        "10/100BASE-T Single Port Isolation Transformer, 16-pin SMD", width=22.86),
    ]
    text = ('(kicad_symbol_lib\n\t(version 20251024)\n\t(generator "carrier_v1_gen")\n'
            '\t(generator_version "10.0")\n' + "".join(syms) + ")\n")
    with open(os.path.join(PRJ, f"{LIB}.kicad_sym"), "w") as fh:
        fh.write(text)


def usbc_footprint():
    src = os.path.join(KICAD_FP, "Connector_USB.pretty", "USB_C_Receptacle_HRO_TYPE-C-31-M-12.kicad_mod")
    tree = parse(open(src, encoding="utf-8").read())
    tree[1] = Q("USB_C_HRO_TYPE-C-31-M-12_Edge")
    return dump(tree)


def write_footprints():
    pretty = os.path.join(PRJ, f"{LIB}.pretty")
    os.makedirs(pretty, exist_ok=True)
    with open(os.path.join(pretty, "USB_C_HRO_TYPE-C-31-M-12_Edge.kicad_mod"), "w") as fh:
        fh.write(usbc_footprint())


def write_tables():
    with open(os.path.join(PRJ, "sym-lib-table"), "w") as fh:
        fh.write(f'(sym_lib_table\n  (version 7)\n'
                 f'  (lib (name "{LIB}")(type "KiCad")(uri "${{KIPRJMOD}}/{LIB}.kicad_sym")(options "")(descr ""))\n)\n')
    with open(os.path.join(PRJ, "fp-lib-table"), "w") as fh:
        fh.write(f'(fp_lib_table\n  (version 7)\n'
                 f'  (lib (name "{LIB}")(type "KiCad")(uri "${{KIPRJMOD}}/{LIB}.pretty")(options "")(descr ""))\n)\n')
