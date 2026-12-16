"""Write dongle_v2.kicad_sch and dongle_v2.kicad_pro from design.py.

Every pin gets a short wire to a net label or a no-connect flag, so the sheet
reads as blocks (power, USB, MCU, CAN, GPS, IMU) without long wires. Library
symbols are copied from KiCad's own libraries (derived "extends" symbols are
flattened). Parts are placed automatically: each block is a column of shelves,
sized from the symbol's body, pins and the labels hanging off them."""

import copy
import json
import math
import os

import design as D
from make_lib import PRJ, f, uid
from sexp import Q, dump, find, first, parse, q, walk

KICAD_SYM = "/mnt/c/Program Files/KiCad/10.0/share/kicad/symbols"
ROOT = uid("sheet-root")
STUB = 2.54
G = 2.54          # placement grid: every pin lands on the 1.27 mm connection grid
CHAR = 1.15       # label character advance at 1.27 mm text, generous
GAP = 5.08        # between neighbours
BESIDE = {"Device:R", "Device:L", "Device:Polyfuse"}   # vertical 2-pin parts: fields to the right


# --- library symbols -----------------------------------------------------------------
_lib_cache = {}


def _lib(path):
    if path not in _lib_cache:
        _lib_cache[path] = parse(open(path, encoding="utf-8").read())
    return _lib_cache[path]


def lib_symbol(lib, name, path):
    """The symbol as a schematic lib_symbols entry named lib:name, with any
    `extends` chain flattened onto its parent's graphics and pins."""
    tree = _lib(path)
    syms = {str(s[1]): s for s in find(tree, "symbol")}
    if name not in syms:
        raise SystemExit(f"{lib}:{name} not found in {path}")
    s = syms[name]
    ext = first(s, "extends")
    if ext:
        parent = copy.deepcopy(syms[str(ext[1])])
        while first(parent, "extends"):
            parent = copy.deepcopy(syms[str(first(parent, "extends")[1])])
        pname = str(parent[1])
        child_props = {str(p[1]): p for p in find(s, "property")}
        out = [parent[0], Q(name)]
        for node in parent[2:]:
            if isinstance(node, list) and node and node[0] == "property":
                node = child_props.pop(str(node[1]), node)
            if isinstance(node, list) and node and node[0] == "symbol":
                node = copy.deepcopy(node)
                node[1] = Q(str(node[1]).replace(pname, name, 1))
            out.append(node)
        insert_at = max(i for i, n in enumerate(out) if isinstance(n, list) and n and n[0] == "property") + 1
        for p in child_props.values():
            out.insert(insert_at, p)
            insert_at += 1
        s = out
    else:
        s = copy.deepcopy(s)
    s[1] = Q(f"{lib}:{name}")
    return s


def load_symbols():
    syms = {}
    ids = {p["sym"] for p in D.PARTS.values()}
    ids |= {f"power:{n}" for n in D.POWER_NETS} | {"power:PWR_FLAG"}
    for lib_id in sorted(ids):
        lib, name = lib_id.split(":")
        path = os.path.join(PRJ, f"{lib}.kicad_sym") if lib == D.LIB else f"{KICAD_SYM}/{lib}.kicad_sym"
        syms[lib_id] = lib_symbol(lib, name, path)
    return syms


# --- geometry ------------------------------------------------------------------------
def pins_of(sym):
    """number -> (x, y, angle) in library coordinates (y up)."""
    out = {}
    for node in walk(sym):
        if node and node[0] == "pin":
            at, num = first(node, "at"), first(node, "number")
            out[str(num[1])] = (float(at[1]), float(at[2]), float(at[3]) if len(at) > 3 else 0.0)
    return out


def rot(dx, dy, deg):
    t = math.radians(deg)
    return (round(dx * math.cos(t) + dy * math.sin(t), 4), round(-dx * math.sin(t) + dy * math.cos(t), 4))


def place(px, py, X, Y, deg):
    dx, dy = rot(px, -py, deg)
    return round(X + dx, 3), round(Y + dy, 3)


def outward(angle, deg):
    a = math.radians(angle + 180)
    dx, dy = rot(math.cos(a), -math.sin(a), deg)
    return round(dx), round(dy)


def body_points(sym):
    """Screen-space (y down) points of the symbol's graphics, at rotation 0."""
    pts = []
    for node in walk(sym):
        if not node or not isinstance(node[0], str):
            continue
        if node[0] in ("start", "end", "mid", "xy", "center") and len(node) >= 3:
            try:
                pts.append((float(node[1]), -float(node[2])))
            except ValueError:
                pass
    return pts


def extent(sym, nets):
    """Bounding box (x0, y0, x1, y1) around the symbol origin, including the stub
    and label text of every connected pin."""
    pts = body_points(sym)
    for num, (x, y, a) in pins_of(sym).items():
        sx, sy = x, -y
        pts.append((sx, sy))
        net = nets.get(num)
        if net and net != "NC":
            dx, dy = outward(a, 0)
            reach = STUB + len(net) * CHAR + 1.0
            pts.append((sx + dx * reach, sy + dy * reach))
            if dx:   # horizontal label: text height
                pts += [(sx + dx * reach, sy - 1.6), (sx + dx * reach, sy + 0.6)]
            else:
                pts += [(sx - 1.6, sy + dy * reach), (sx + 0.6, sy + dy * reach)]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return min(xs) - 1, min(ys) - 2.5, max(xs) + 9, max(ys) + 2.5   # room for ref/value on the right


def snap(v):
    return round(math.ceil(v / G) * G, 3)


# --- sheet ---------------------------------------------------------------------------
class Sheet:
    def __init__(self, syms):
        self.syms, self.items, self.npwr, self.nflg = syms, [], 0, 0

    def wire(self, a, b):
        self.items.append(f"\t(wire (pts (xy {f(a[0])} {f(a[1])}) (xy {f(b[0])} {f(b[1])}))\n"
                          f"\t\t(stroke (width 0) (type default))\n\t\t(uuid {q(uid('w', a, b))}))\n")

    def label(self, net, at, d):
        ang = {(1, 0): 0, (-1, 0): 180, (0, -1): 90, (0, 1): 270}[d]
        just = "left bottom" if ang in (0, 90) else "right bottom"
        self.items.append(f"\t(label {q(net)} (at {f(at[0])} {f(at[1])} {ang})\n"
                          f"\t\t(effects (font (size 1.27 1.27)) (justify {just}))\n"
                          f"\t\t(uuid {q(uid('l', net, at))}))\n")

    def no_connect(self, at):
        self.items.append(f"\t(no_connect (at {f(at[0])} {f(at[1])}) (uuid {q(uid('nc', at))}))\n")

    def text(self, s, x, y, size=1.27):
        self.items.append(f"\t(text {q(s)} (exclude_from_sim no) (at {f(x)} {f(y)} 0)\n"
                          f"\t\t(effects (font (size {size} {size})) (justify left bottom))\n"
                          f"\t\t(uuid {q(uid('txt', s, x, y))}))\n")

    def symbol(self, lib_id, ref, value, X, Y, deg=0, footprint=None, fields=None, in_bom=None):
        sym = self.syms[lib_id]
        props = {str(p[1]): p for p in find(sym, "property") if not str(p[1]).startswith("ki_")}
        flag = lambda k: (first(sym, k) or [k, "yes"])[1]
        if in_bom is not None:
            flag = lambda k, f=flag: ("yes" if in_bom else "no") if k == "in_bom" else f(k)
        out = (f"\t(symbol (lib_id {q(lib_id)}) (at {f(X)} {f(Y)} {deg}) (unit 1) (body_style 1)\n"
               f"\t\t(exclude_from_sim no) (in_bom {flag('in_bom')})"
               f" (on_board {flag('on_board')}) (in_pos_files {flag('in_pos_files')}) (dnp no)\n"
               f"\t\t(uuid {q(uid('sym', ref))})\n")
        values = {"Reference": ref, "Value": value}
        if footprint is not None:
            values["Footprint"] = footprint
        values.update(fields or {})
        names = list(props) + [k for k in values if k not in props]
        for name in names:
            val = values.get(name, str(props[name][2]) if name in props else "")
            p = props.get(name)
            at = first(p, "at") if p else None
            px, py = place(float(at[1]), float(at[2]), X, Y, deg) if at else (X, Y)
            hidden = (p is not None and first(p, "hide") is not None and first(p, "hide")[1] == "yes") or \
                name not in ("Reference", "Value") or (ref.startswith("#") and name == "Reference")
            eff = first(p, "effects") if p else None
            just = first(eff, "justify") if eff else None
            j = f" (justify {' '.join(map(str, just[1:]))})" if just else ""
            if lib_id in BESIDE and name in ("Reference", "Value"):   # beside the body, not across it
                px, py = X + 2.54, Y + (-1.27 if name == "Reference" else 1.27)
                j = " (justify left)"
            out += (f"\t\t(property {q(name)} {q(val)} (at {f(px)} {f(py)} 0)"
                    f"{' (hide yes)' if hidden else ''}\n\t\t\t(effects (font (size 1.27 1.27)){j}))\n")
        for num in pins_of(sym):
            out += f"\t\t(pin {q(num)} (uuid {q(uid('pin', ref, num))}))\n"
        out += (f"\t\t(instances (project {q(D.PROJECT)} (path {q('/' + ROOT)} "
                f"(reference {q(ref)}) (unit 1))))\n\t)\n")
        self.items.append(out)
        return {num: (place(x, y, X, Y, deg), outward(a, deg)) for num, (x, y, a) in pins_of(sym).items()}

    def power(self, net, at, d):
        self.npwr += 1
        base = (0, 1) if net == "GND" else (0, -1)
        deg = next(r for r in (0, 90, 180, 270) if tuple(map(round, rot(*base, r))) == d)
        self.symbol(f"power:{net}", f"#PWR{self.npwr:02d}", net, at[0], at[1], deg)

    def rail(self, net, x, y):
        """Power symbol (for power nets) and/or PWR_FLAG, joined to a label of the
        same name so the global power net and the labelled pins are one net."""
        down = net == "GND"
        if net in D.POWER_NETS:
            self.power(net, (x, y), (0, 1) if down else (0, -1))
        if net in D.FLAG_NETS:
            self.nflg += 1
            if net in D.POWER_NETS:     # a stub from the power symbol to the flag
                self.wire((x, y), (x + STUB, y))
                x += STUB
            self.symbol("power:PWR_FLAG", f"#FLG{self.nflg:02d}", "PWR_FLAG", x, y, 0 if down else 180)
        self.wire((x, y), (x + STUB, y))
        self.label(net, (x + STUB, y), (1, 0))

    def connect(self, ref, pins, nets):
        seen = {}
        for num, ((x, y), d) in sorted(pins.items()):
            net = nets.get(num)
            if (x, y) in seen:      # stacked pins (e.g. the module's GND pads) share one stub
                if seen[(x, y)] != net:
                    raise SystemExit(f"{ref}: stacked pins at {x},{y} on {seen[(x, y)]} and {net}")
                continue
            seen[(x, y)] = net
            if net is None or net == "NC":
                self.no_connect((x, y))
                continue
            end = (round(x + d[0] * STUB, 3), round(y + d[1] * STUB, 3))
            self.wire((x, y), end)
            self.label(net, end, d)


# --- layout --------------------------------------------------------------------------
# Block columns on the sheet: (block, column x, column width). Blocks stack down
# each column in order.
COLUMNS = [(["pd", "power"], 15.24, 240.0), (["hub"], 270.0, 210.0),
           (["eth_a", "eth_b"], 495.0, 230.0), (["mcu", "gps", "imu"], 740.0, 210.0)]
TOP = 25.4


def layout(syms):
    pos, titles, bottom = {}, [], TOP
    for blocks, cx, cw in COLUMNS:
        y = TOP
        for block in blocks:
            titles.append((block, cx, y))
            y += 7.62
            x, shelf_h = cx, 0.0
            for ref, p in D.PARTS.items():
                if p["block"] != block:
                    continue
                x0, y0, x1, y1 = extent(syms[p["sym"]], p["nets"])
                w, h = x1 - x0, y1 - y0
                if x > cx and x + w > cx + cw:
                    x, y, shelf_h = cx, y + shelf_h + GAP, 0.0
                pos[ref] = (snap(x - x0), snap(y - y0))
                x += w + GAP
                shelf_h = max(shelf_h, h)
            y += shelf_h + 2 * GAP
        bottom = max(bottom, y)
    return pos, titles, bottom


def build():
    syms = load_symbols()
    sh = Sheet(syms)
    pos, titles, bottom = layout(syms)
    for ref, p in D.PARTS.items():
        X, Y = pos[ref]
        fields = {"LCSC": p["lcsc"]} if p["lcsc"] else {}
        # a part with no LCSC number isn't bought (test pads, solder jumpers, holes): out of the BOM,
        # as its footprint already is
        pins = sh.symbol(p["sym"], ref, p["value"], X, Y, 0, footprint=p["fp"], fields=fields,
                         in_bom=p["lcsc"] is not None)
        sh.connect(ref, pins, p["nets"])
    for block, x, y in titles:
        sh.text(D.BLOCK_TITLES[block], x, y + 2.54, 1.778)
    rails = list(dict.fromkeys(D.POWER_NETS + D.FLAG_NETS))
    ry = snap(bottom + 5)
    sh.text("Rails (power symbols and ERC power flags)", 15.24, ry, 1.778)
    for i, net in enumerate(rails):
        sh.rail(net, snap(20 + i * 30.48), snap(ry + 10))
    ny = snap(ry + 25)
    for i, s in enumerate(D.NOTES):
        sh.text(s, 15.24, ny + i * 3.81)
    page_w = snap(max(cx + cw for _, cx, cw in COLUMNS) + 15)
    page_h = snap(ny + len(D.NOTES) * 3.81 + 15)
    lib_syms = "".join("\t\t" + dump(s, 2) + "\n" for s in syms.values())
    text = (f"(kicad_sch\n\t(version 20260306)\n\t(generator \"eeschema\")\n\t(generator_version \"10.0\")\n"
            f"\t(uuid {q(ROOT)})\n\t(paper \"User\" {f(page_w)} {f(page_h)})\n"
            f"\t(title_block (title {q(D.TITLE)}) (date {q(D.DATE)}) (rev {q(D.REV)})\n"
            f"\t\t(comment 1 {q('Generated by hardware/dongle_v2/gen (make_sch.py); edit design.py, not this file')}))\n"
            f"\t(lib_symbols\n{lib_syms}\t)\n" + "".join(sh.items) +
            "\t(sheet_instances (path \"/\" (page \"1\")))\n\t(embedded_fonts no)\n)\n")
    with open(os.path.join(PRJ, f"{D.PROJECT}.kicad_sch"), "w") as fh:
        fh.write(text)
    return page_w, page_h


def project_file():
    tpl = json.load(open(os.path.join(os.path.dirname(__file__), "project_template.kicad_pro")))
    tpl["meta"]["filename"] = f"{D.PROJECT}.kicad_pro"
    # the template came from another project: point the root sheet at this one's schematic, as
    # KiCad itself does when it opens the project
    for sheet in tpl.get("schematic", {}).get("top_level_sheets", []):
        sheet.update(filename=f"{D.PROJECT}.kicad_sch", name=D.PROJECT)
    tpl["sheets"] = [[ROOT, "Root"]]
    with open(os.path.join(PRJ, f"{D.PROJECT}.kicad_pro"), "w") as fh:
        json.dump(tpl, fh, indent=2)


if __name__ == "__main__":
    print("sheet", build())
    project_file()
