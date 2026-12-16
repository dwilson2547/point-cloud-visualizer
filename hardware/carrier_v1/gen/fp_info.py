"""Run with KiCad's python.exe: courtyard box and pad centres of each footprint at
rotation 0, relative to its anchor (input/output JSON paths as Windows paths)."""
import json
import sys

import pcbnew


def mm(n):
    return round(pcbnew.ToMM(n), 3)


def main(src, dst):
    req = json.load(open(src))
    out = {}
    for key, libdir, name in req:
        fp = pcbnew.FootprintLoad(libdir, name)
        if fp is None:
            raise SystemExit(f"missing {key}")
        cy = fp.GetCourtyard(pcbnew.F_CrtYd)
        if cy.OutlineCount():
            bb = cy.BBox()
            box = [mm(bb.GetX()), mm(bb.GetY()), mm(bb.GetRight()), mm(bb.GetBottom())]
        else:
            bb = fp.GetBoundingBox(False)
            box = [mm(bb.GetX()), mm(bb.GetY()), mm(bb.GetRight()), mm(bb.GetBottom())]
        pads = {}
        for p in fp.Pads():
            pos = p.GetPosition()
            pads.setdefault(p.GetNumber(), []).append([mm(pos.x), mm(pos.y)])
        out[key] = dict(court=box, pads=pads, smd=all(p.GetAttribute() == pcbnew.PAD_ATTRIB_SMD for p in fp.Pads()))
    json.dump(out, open(dst, "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
