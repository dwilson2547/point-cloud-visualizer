"""Board assembly for v2, run with KiCad's own Python (pcbnew):

    python.exe pcb_build.py place  <job.json>   footprints, outline, inner planes, keepouts, RF line
                                                -> dongle_v2.kicad_pcb + board.dsn for Freerouting
    python.exe pcb_build.py finish <job.json>   Freerouting's session -> board, top/bottom ground
                                                pours, all zones filled

job.json is written by build.py (WSL side) from design.py, layout.py and KiCad's netlist,
so footprints, values, fields and net names match the schematic exactly."""

import json
import sys

import pcbnew

MM = pcbnew.FromMM
LAYER = {"F.Cu": pcbnew.F_Cu, "In1.Cu": pcbnew.In1_Cu, "In2.Cu": pcbnew.In2_Cu, "B.Cu": pcbnew.B_Cu}


def v(x, y):
    return pcbnew.VECTOR2I(MM(x), MM(y))


def mm(n):
    return round(pcbnew.ToMM(n), 4)


def rect(outline, x0, y0, x1, y1):
    outline.NewOutline()
    for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
        outline.Append(MM(x), MM(y))


def pour(board, layer, net, box, priority=0):
    z = pcbnew.ZONE(board)
    z.SetLayer(LAYER[layer])
    z.SetNet(board.FindNet(net))
    z.SetZoneName(f"{net}_{layer}")
    rect(z.Outline(), *box)
    # no local clearance: it would override the net classes and the RF rule in dongle_v2.kicad_dru
    z.SetLocalClearance(None)
    z.SetMinThickness(MM(0.25))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    z.SetThermalReliefGap(MM(0.25))
    z.SetThermalReliefSpokeWidth(MM(0.25))
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    z.SetAssignedPriority(priority)
    board.Add(z)
    return z


def keepout(board, name, box, layers):
    k = pcbnew.ZONE(board)
    k.SetIsRuleArea(True)
    ls = pcbnew.LSET()
    for layer in layers:
        ls.AddLayer(LAYER[layer])
    k.SetLayerSet(ls)
    k.SetZoneName(name)
    k.SetDoNotAllowTracks(True)
    k.SetDoNotAllowVias(True)
    k.SetDoNotAllowZoneFills(False)
    k.SetDoNotAllowPads(False)
    k.SetDoNotAllowFootprints(False)
    rect(k.Outline(), *box)
    board.Add(k)


def silk_obstacles(board, layer):
    """Boxes a label on this silkscreen keeps off: vias (their holes break the print), pads with
    copper on that side, any hole, and footprint silk on the layer."""
    cu = pcbnew.F_Cu if layer == pcbnew.F_SilkS else pcbnew.B_Cu
    boxes = [t.GetBoundingBox() for t in board.GetTracks() if t.GetClass() == "PCB_VIA"]
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            if pad.IsOnLayer(cu) or pad.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH):
                boxes.append(pad.GetBoundingBox())
        boxes += [g.GetBoundingBox() for g in fp.GraphicalItems() if g.GetLayer() == layer]
    return boxes


class FreeMap:
    """Silkscreen occupancy on a 0.1 mm grid with a summed-area table, so any rectangle can be
    tested for obstacles in constant time."""
    RES = 0.1

    def __init__(self, job, boxes, margin=0.25, edge=0.8):
        ox, oy, w, h = job["board"]
        self.ox, self.oy = ox, oy
        self.nx, self.ny = int(w / self.RES) + 1, int(h / self.RES) + 1
        self.occ = [bytearray(self.nx) for _ in range(self.ny)]
        e = int(edge / self.RES)
        for j in range(self.ny):
            row = self.occ[j]
            if j < e or j >= self.ny - e:
                row[:] = b"\x01" * self.nx
            else:
                row[:e] = b"\x01" * e
                row[self.nx - e:] = b"\x01" * e
        self.margin = margin
        for b in boxes:
            self.mark(b)
        self.build()

    def cells(self, b, grow):
        x0 = int((pcbnew.ToMM(b.GetLeft()) - self.ox - grow) / self.RES)
        y0 = int((pcbnew.ToMM(b.GetTop()) - self.oy - grow) / self.RES)
        x1 = int((pcbnew.ToMM(b.GetRight()) - self.ox + grow) / self.RES) + 1
        y1 = int((pcbnew.ToMM(b.GetBottom()) - self.oy + grow) / self.RES) + 1
        return max(x0, 0), max(y0, 0), min(x1, self.nx), min(y1, self.ny)

    def mark(self, b):
        x0, y0, x1, y1 = self.cells(b, self.margin)
        for j in range(y0, y1):
            self.occ[j][x0:x1] = b"\x01" * (x1 - x0)

    def build(self):
        nx = self.nx
        self.sat = [[0] * (nx + 1)]
        for j in range(self.ny):
            prev, row, acc = self.sat[-1], [0] * (nx + 1), 0
            occ = self.occ[j]
            for i in range(nx):
                acc += occ[i]
                row[i + 1] = prev[i + 1] + acc
            self.sat.append(row)

    def free(self, x0, y0, x1, y1):
        """True if the box (mm, board coordinates, before the margin) touches nothing."""
        i0, j0 = int((x0 - self.ox) / self.RES), int((y0 - self.oy) / self.RES)
        i1, j1 = int((x1 - self.ox) / self.RES) + 1, int((y1 - self.oy) / self.RES) + 1
        if i0 < 0 or j0 < 0 or i1 > self.nx or j1 > self.ny:
            return False
        S = self.sat
        return S[j1][i1] - S[j0][i1] - S[j1][i0] + S[j0][i0] == 0


def place_labels(board, labels, layer, radius, job, step=0.1):
    """Each block of labels (the fifth field names the block; a label without one is its own)
    moves as a unit to the nearest offset within radius mm of where layout.py asks for it that
    clears silk_obstacles() by 0.25 mm, earlier labels, and the board edge by 0.8 mm."""
    ox, oy, w, h = job["board"]
    fm = FreeMap(job, silk_obstacles(board, layer))
    n = int(radius / step)
    offsets = sorted(((dx * step, dy * step) for dx in range(-n, n + 1) for dy in range(-n, n + 1)),
                     key=lambda d: d[0] ** 2 + (1.5 * d[1]) ** 2)
    blocks = {}
    for lab in labels:
        blocks.setdefault(lab[4] if len(lab) > 4 else lab[0], []).append(lab)
    for name, block in blocks.items():
        texts = []
        for s, x, y, size, *_ in block:
            t = text(board, s, ox + x, oy + y, size, layer, mirrored=layer == pcbnew.B_SilkS)
            bb = t.GetBoundingBox()      # extent relative to the anchor, in mm
            rel = (pcbnew.ToMM(bb.GetLeft()) - ox - x, pcbnew.ToMM(bb.GetTop()) - oy - y,
                   pcbnew.ToMM(bb.GetRight()) - ox - x, pcbnew.ToMM(bb.GetBottom()) - oy - y)
            texts.append((t, x, y, rel))
        for dx, dy in offsets:
            if all(fm.free(ox + x + dx + r[0], oy + y + dy + r[1], ox + x + dx + r[2], oy + y + dy + r[3])
                   for _, x, y, r in texts):
                break
        else:
            dx = dy = 0
            print(f"   label block {name!r}: no clear spot within {radius} mm, left where asked")
        for t, x, y, _ in texts:
            t.SetPosition(v(ox + x + dx, oy + y + dy))
            fm.mark(t.GetBoundingBox())
        fm.build()


def text(board, s, x, y, size, layer, mirrored=False):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(s)
    t.SetPosition(v(x, y))
    t.SetLayer(layer)
    t.SetTextSize(v(size, size))
    t.SetTextThickness(MM(max(0.15, round(size * 0.15, 3))))
    if mirrored:
        t.SetMirrored(True)
    board.Add(t)
    return t


def add_track(board, net, a, b, width, layer="F.Cu", locked=False):
    tr = pcbnew.PCB_TRACK(board)
    tr.SetStart(v(*a))
    tr.SetEnd(v(*b))
    tr.SetWidth(MM(width))
    tr.SetLayer(LAYER[layer])
    tr.SetNet(board.FindNet(net))
    tr.SetLocked(locked)
    board.Add(tr)


def add_via(board, net, at, dia, drill, locked=False):
    via = pcbnew.PCB_VIA(board)
    via.SetPosition(v(*at))
    via.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
    try:
        via.SetWidth(MM(dia))
    except TypeError:
        via.SetWidth(pcbnew.F_Cu, MM(dia))
    via.SetDrill(MM(drill))
    via.SetNet(board.FindNet(net))
    via.SetLocked(locked)
    board.Add(via)


def place(job):
    board = pcbnew.BOARD()
    board.SetCopperLayerCount(4)
    ox, oy, w, h = job["board"]
    for layer, net in job["planes"].items():
        board.SetLayerType(LAYER[layer], pcbnew.LT_POWER)
    for name in job["nets"]:
        board.Add(pcbnew.NETINFO_ITEM(board, name))
    pad_net = {(r, p): n for n, nodes in job["nets"].items() for r, p in nodes}

    for c in job["footprints"]:
        fp = pcbnew.FootprintLoad(c["libdir"], c["name"])
        if fp is None:
            raise SystemExit(f"footprint {c['lib']}:{c['name']} not found in {c['libdir']}")
        fp.SetFPID(pcbnew.LIB_ID(c["lib"], c["name"]))
        fp.SetReference(c["ref"])
        fp.SetValue(c["value"])
        for k, val in c["fields"].items():
            if k != "Footprint":
                fp.SetField(k, val)
                fp.GetField(k).SetVisible(False)
        fp.SetPath(pcbnew.KIID_PATH("/" + c["tstamp"]))
        fp.SetSheetname("/")
        fp.SetSheetfile(job["sheetfile"])
        fp.SetPosition(v(ox + c["x"], oy + c["y"]))
        fp.SetOrientationDegrees(c["rot"])
        fp.Value().SetVisible(False)
        if c["zone_full"]:
            fp.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
        if not c["ref_shown"]:
            fp.Reference().SetVisible(False)
        for pad in fp.Pads():
            net = pad_net.get((c["ref"], pad.GetNumber()))
            if net:
                pad.SetNet(board.FindNet(net))
        board.Add(fp)

    # drill/place origin at the board's bottom-left corner: the CPL and drill files count from there
    board.GetDesignSettings().SetAuxOrigin(v(ox, oy + h))
    board.GetDesignSettings().SetGridOrigin(v(ox, oy + h))

    edge = pcbnew.PCB_SHAPE(board)
    edge.SetShape(pcbnew.SHAPE_T_RECTANGLE)
    edge.SetStart(v(ox, oy))
    edge.SetEnd(v(ox + w, oy + h))
    edge.SetLayer(pcbnew.Edge_Cuts)
    edge.SetWidth(MM(0.1))
    board.Add(edge)

    inset = job["edge_clearance"]
    for layer, net in job["planes"].items():
        pour(board, layer, net, (ox + inset, oy + inset, ox + w - inset, oy + h - inset))
    for x0, y0, x1, y1, name in job["keepouts"]:
        keepout(board, name, (ox + x0, oy + y0, ox + x1, oy + y1), ["F.Cu"])

    if job.get("rf"):
        (ax, ay), (bx, by) = job["rf"]["from"], job["rf"]["to"]
        add_track(board, job["rf"]["net"], (ox + ax, oy + ay), (ox + bx, oy + by), job["rf"]["width"], locked=True)
    for x, y in job["stitch"]:
        add_via(board, "GND", (ox + x, oy + y), *job["via"], locked=True)

    pcbnew.SaveBoard(job["pcb"], board, True)

    # Reload so the project's net classes (dongle_v2.kicad_pro) apply, then hand the board to Freerouting.
    board = pcbnew.LoadBoard(job["pcb"])
    classes = {}
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            if pad.GetNetname():
                classes.setdefault(pad.GetNetClassName(), set()).add(pad.GetNetname())
    print("   net classes:", {c: sorted(n) if c != "Default" else len(n) for c, n in classes.items()})
    if not pcbnew.ExportSpecctraDSN(board, job["dsn"]):
        raise SystemExit("DSN export failed")
    json.dump(dump_pads(board), open(job["pads_json"], "w"), indent=1)


def dump_pads(board):
    out = []
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            p = pad.GetPosition()
            out.append(dict(ref=fp.GetReference(), pad=pad.GetNumber(), net=pad.GetNetname(),
                            x=mm(p.x), y=mm(p.y)))
    return out


def finish(job):
    board = pcbnew.LoadBoard(job["pcb"])
    if not pcbnew.ImportSpecctraSES(board, job["ses"]):
        raise SystemExit("SES import failed")
    ox, oy, w, h = job["board"]
    inset = job["edge_clearance"]
    for layer in ("F.Cu", "B.Cu"):
        pour(board, layer, "GND", (ox + inset, oy + inset, ox + w - inset, oy + h - inset))
    place_labels(board, job["front_silk"], pcbnew.F_SilkS, 2.5, job)
    place_labels(board, job["back_silk"], pcbnew.B_SilkS, 30.0, job, step=0.2)
    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(board.Zones())
    pcbnew.SaveBoard(job["pcb"], board, True)
    tracks = [t for t in board.GetTracks() if t.GetClass() == "PCB_TRACK"]
    vias = [t for t in board.GetTracks() if t.GetClass() == "PCB_VIA"]
    print(f"   {len(tracks)} track segments, {len(vias)} vias")
    json.dump(dict(
        tracks=[dict(net=t.GetNetname(), layer=t.GetLayerName(), w=mm(t.GetWidth()),
                     a=[mm(t.GetStart().x) - ox, mm(t.GetStart().y) - oy],
                     b=[mm(t.GetEnd().x) - ox, mm(t.GetEnd().y) - oy]) for t in tracks],
        vias=[dict(net=t.GetNetname(), at=[mm(t.GetPosition().x) - ox, mm(t.GetPosition().y) - oy])
              for t in vias]), open(job["tracks_json"], "w"))


if __name__ == "__main__":
    # fixed UUIDs: KiCad orders zones by UUID in the file and the DSN, and Freerouting's result
    # depends on that order, so random UUIDs would route the board differently on every build
    pcbnew.KIID.SeedGenerator(2026)
    step, path = sys.argv[1], sys.argv[2]
    job = json.load(open(path))
    {"place": place, "finish": finish}[step](job)
    print("  ", step, "done")
