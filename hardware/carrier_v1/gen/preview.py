"""Placement preview and checks, before any routing:

    python3 gen/preview.py [out.png]

Draws the outline, every courtyard, pads and airwires (shortest tree per net;
GND and +3V3 go to the planes, so they're drawn faint) from layout.PLACE and
build/fp_info.json, and lists courtyard overlaps and parts off the board."""

import json
import math
import os
import sys

import design as D
import layout as L

PRJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PLANE_NETS = {"GND", "+3V3"}


def rot(x, y, deg):
    t = math.radians(deg)
    return x * math.cos(t) + y * math.sin(t), -x * math.sin(t) + y * math.cos(t)


def geometry():
    info = json.load(open(os.path.join(PRJ, "build", "fp_info.json")))
    parts = {}
    for ref, p in D.PARTS.items():
        X, Y, deg = L.PLACE[ref]
        fi = info[p["fp"]]
        x0, y0, x1, y1 = fi["court"]
        corners = [rot(cx, cy, deg) for cx, cy in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]
        xs, ys = [X + c[0] for c in corners], [Y + c[1] for c in corners]
        box = (min(xs), min(ys), max(xs), max(ys))
        pads = []
        for num, locs in fi["pads"].items():
            for lx, ly in locs:
                dx, dy = rot(lx, ly, deg)
                pads.append((num, X + dx, Y + dy, p["nets"].get(num)))
        parts[ref] = dict(box=box, pads=pads, at=(X, Y))
    return parts


def checks(parts):
    problems = []
    refs = list(parts)
    for i, a in enumerate(refs):
        ax0, ay0, ax1, ay1 = parts[a]["box"]
        for b in refs[i + 1:]:
            bx0, by0, bx1, by1 = parts[b]["box"]
            ox, oy = min(ax1, bx1) - max(ax0, bx0), min(ay1, by1) - max(ay0, by0)
            if ox > 0.01 and oy > 0.01:
                problems.append(f"overlap {a}/{b}: {ox:.2f} x {oy:.2f} mm")
        if a not in L.EDGE_PARTS and (ax0 < 0 or ay0 < 0 or ax1 > L.W or ay1 > L.H):
            problems.append(f"{a} courtyard off the board: {tuple(round(v, 2) for v in parts[a]['box'])}")
    return problems


def airwires(parts):
    nets = {}
    for ref, p in parts.items():
        for num, x, y, net in p["pads"]:
            if net and net != "NC":
                nets.setdefault(net, []).append((x, y))
    wires = []
    for net, pts in nets.items():
        pts = list(dict.fromkeys((round(x, 3), round(y, 3)) for x, y in pts))
        if len(pts) < 2:
            continue
        done, rest = [pts[0]], pts[1:]
        while rest:
            d, a, b = min((math.dist(a, b), a, b) for a in done for b in rest)
            wires.append((net, a, b))
            done.append(b)
            rest.remove(b)
    return wires


def svg(parts, wires, scale=14, routed=None):
    pad = 4
    W, H = (L.W + 2 * pad) * scale, (L.H + 2 * pad) * scale
    s = lambda v: (v + pad) * scale
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.0f}" height="{H:.0f}">',
           f'<rect width="{W:.0f}" height="{H:.0f}" fill="white"/>',
           f'<rect x="{s(0)}" y="{s(0)}" width="{L.W * scale}" height="{L.H * scale}" fill="#f4f1e6" stroke="black" stroke-width="2"/>']
    for x0, y0, x1, y1, label in L.KEEPOUTS:
        out.append(f'<rect x="{s(x0)}" y="{s(y0)}" width="{(x1 - x0) * scale}" height="{(y1 - y0) * scale}" '
                   f'fill="#ffdddd" stroke="#cc8888" stroke-dasharray="4"/>')
    for ref, p in parts.items():
        x0, y0, x1, y1 = p["box"]
        out.append(f'<rect x="{s(x0):.1f}" y="{s(y0):.1f}" width="{(x1 - x0) * scale:.1f}" height="{(y1 - y0) * scale:.1f}" '
                   f'fill="none" stroke="#888" stroke-width="1"/>')
        for num, x, y, net in p["pads"]:
            col = "#2a7" if net == "GND" else "#c33" if net in ("+3V3", "+5V", "VIN", "+12V", "VBAT_F") else "#36c"
            out.append(f'<circle cx="{s(x):.1f}" cy="{s(y):.1f}" r="{0.28 * scale:.1f}" fill="{col if net and net != "NC" else "#bbb"}"/>')
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        out.append(f'<text x="{s(cx):.1f}" y="{s(cy) + 4:.1f}" font-size="{0.9 * scale:.0f}" text-anchor="middle" '
                   f'font-family="sans-serif" fill="#000">{ref}</text>')
    if routed:
        colour = {"F.Cu": "#c83737", "B.Cu": "#3771c8"}
        for layer in ("B.Cu", "F.Cu"):
            for t in routed["tracks"]:
                if t["layer"] == layer:
                    out.append(f'<line x1="{s(t["a"][0]):.1f}" y1="{s(t["a"][1]):.1f}" x2="{s(t["b"][0]):.1f}" '
                               f'y2="{s(t["b"][1]):.1f}" stroke="{colour[layer]}" stroke-opacity="0.75" '
                               f'stroke-width="{t["w"] * scale:.1f}" stroke-linecap="round"/>')
        for vi in routed["vias"]:
            out.append(f'<circle cx="{s(vi["at"][0]):.1f}" cy="{s(vi["at"][1]):.1f}" r="{0.3 * scale:.1f}" '
                       f'fill="#555" stroke="white" stroke-width="1"/>')
        wires = []
    for net, a, b in wires:
        faint = net in PLANE_NETS
        out.append(f'<line x1="{s(a[0]):.1f}" y1="{s(a[1]):.1f}" x2="{s(b[0]):.1f}" y2="{s(b[1]):.1f}" '
                   f'stroke="{"#bbbbbb" if faint else "#e08000"}" stroke-width="{1 if faint else 1.4}"/>')
    out.append("</svg>")
    return "\n".join(out)


def main(png=None, routed=False):
    parts = geometry()
    problems = checks(parts)
    wires = airwires(parts)
    length = sum(math.dist(a, b) for n, a, b in wires if n not in PLANE_NETS)
    for p in problems:
        print("  ", p)
    print(f"   {len(problems)} placement problems; signal airwire length {length:.0f} mm")
    if png:
        path = os.path.join(PRJ, "build", "preview.svg")
        tr = json.load(open(os.path.join(PRJ, "build", "tracks.json"))) if routed else None
        open(path, "w").write(svg(parts, wires, scale=20 if routed else 14, routed=tr))
        try:
            import pymupdf
            doc = pymupdf.open(path)
            doc[0].get_pixmap(dpi=96).save(png)
        except ImportError:
            print("   (pymupdf not here: open build/preview.svg)")
    return problems


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if a != "--routed"]
    main(args[0] if args else None, routed="--routed" in sys.argv)
