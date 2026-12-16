"""Rebuild carrier_v1 from design.py and layout.py:

    python3 gen/build.py            # schematic stages, then the 4-layer board
    python3 gen/build.py sch        # schematic stages only

Runs from WSL and drives Windows KiCad 10 (kicad-cli.exe and python.exe) + Freerouting."""

import csv
import json
import os
import subprocess
import sys
import zipfile

import bom
import design as D
import layout as L
import make_lib
import make_sch
import netlist
import preview

KICAD = "/mnt/c/Program Files/KiCad/10.0"
CLI = f"{KICAD}/bin/kicad-cli.exe"
PY = f"{KICAD}/bin/python.exe"
STD_FP = f"{KICAD}/share/kicad/footprints"
FREEROUTING = os.path.expanduser("~/tools/freerouting/cli-2.6.0/freerouting-cli")
PRJ = make_lib.PRJ
GEN = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(PRJ, "build")
SCH = os.path.join(PRJ, f"{D.PROJECT}.kicad_sch")
PCB = os.path.join(PRJ, f"{D.PROJECT}.kicad_pcb")
PRO = os.path.join(PRJ, f"{D.PROJECT}.kicad_pro")

RULES = """(version 1)
(rule "IMU LGA pad pitch"
  (constraint clearance (min 0.1mm))
  (condition "A.Type == 'Pad' && B.Type == 'Pad' && A.memberOfFootprint('U_IMU') && B.memberOfFootprint('U_IMU')"))
(rule "HUSB238 DFN pad pitch"
  (constraint clearance (min 0.1mm))
  (condition "A.Type == 'Pad' && B.Type == 'Pad' && A.memberOfFootprint('U_PD') && B.memberOfFootprint('U_PD')"))
(rule "Thermal vias in EPADs"
  (constraint hole_size (min 0.2mm))
  (condition "A.memberOfFootprint('U_PD') || A.memberOfFootprint('U_BUCK') || A.memberOfFootprint('U_ETH_A') || A.memberOfFootprint('U_ETH_B') || A.memberOfFootprint('U_MCU')"))
(rule "GPS RF line: pour kept back"
  (constraint clearance (min 0.6mm))
  (condition "A.NetName == '/GPS_RF' && B.Type == 'Zone'"))
"""


def win(p):
    return subprocess.check_output(["wslpath", "-w", p], text=True).strip()


def run(*cmd, ok=(0,), env=None):
    r = subprocess.run(cmd, capture_output=True, text=True, env=env)
    if r.returncode not in ok:
        sys.stdout.write(r.stdout + r.stderr)
        raise SystemExit(f"failed: {' '.join(map(str, cmd[:3]))}")
    return r


def cli(*args, ok=(0,)):
    return run(CLI, *args, ok=ok)


def stage(msg):
    print(f"== {msg}", flush=True)


def schematic():
    os.makedirs(BUILD, exist_ok=True)
    stage("library + schematic")
    make_lib.write_symbols()
    make_lib.write_footprints()
    make_lib.write_tables()
    w, h = make_sch.build()
    make_sch.project_file()
    print(f"   {len(D.PARTS)} parts on a {w:.0f} x {h:.0f} mm sheet")

    stage("ERC")
    erc = os.path.join(BUILD, "erc.rpt")
    cli("sch", "erc", "--exit-code-violations", "--severity-error", "-o", win(erc), win(SCH))
    print("   0 violations")

    stage("netlist vs design")
    net_file = os.path.join(BUILD, f"{D.PROJECT}.net")
    cli("sch", "export", "netlist", "-o", win(net_file), win(SCH))
    net_json = os.path.join(BUILD, "netlist.json")
    comps, nets = netlist.read(net_file)
    errs = netlist.check(comps, nets)
    if errs:
        for e in errs:
            print("   MISMATCH", e)
        raise SystemExit(f"{len(errs)} netlist mismatch(es)")
    json.dump({"components": comps, "nets": nets}, open(net_json, "w"), indent=1)
    print(f"   {len(comps)} components, {len(nets)} nets, 0 mismatches")

    stage("BOM + schematic PDF")
    run(sys.executable, os.path.join(GEN, "bom.py"), "--stock")
    cli("sch", "export", "pdf", "-o", win(os.path.join(PRJ, f"{D.PROJECT}_schematic.pdf")), win(SCH))
    return json.load(open(net_json))


def job_file(net):
    # Apply net classes into .kicad_pro
    pro = json.load(open(PRO))
    rules = pro.setdefault("board", {}).setdefault("design_settings", {}).setdefault("rules", {})
    rules["min_track_width"] = 0.09
    rules["min_via_diameter"] = 0.45
    rules["min_via_drill"] = 0.20
    rules["min_through_hole_diameter"] = 0.20
    rules["min_hole_clearance"] = 0.20
    rules["min_annular_width"] = 0.075
    pro.setdefault("net_settings", {})["classes"] = [
        {"name": "Default", "clearance": 0.10, "track_width": 0.15,
         "via_diameter": 0.45, "via_drill": 0.25}
    ] + [
        {"name": name, **{k: v for k, v in cfg.items() if k != "nets"}}
        for name, cfg in L.NET_CLASSES.items()
    ]
    pro["net_settings"]["netclass_assignments"] = {
        f"/{n}": cname for cname, cfg in L.NET_CLASSES.items() for n in cfg["nets"]
    }
    json.dump(pro, open(PRO, "w"), indent=2)

    fps = []
    for ref, c in net["components"].items():
        lib, name = c["footprint"].split(":")
        libdir = os.path.join(PRJ, f"{D.LIB}.pretty") if lib == D.LIB else f"{STD_FP}/{lib}.pretty"
        x, y, rot = L.PLACE[ref]
        fps.append(dict(
            ref=ref, lib=lib, name=name, libdir=win(libdir),
            value=c["value"], fields=c["fields"], tstamp=c["tstamp"],
            x=x, y=y, rot=rot, zone_full=(ref in ("U_MCU", "U_BUCK", "U_ETH_A", "U_ETH_B", "U_PD")),
            ref_shown=not ref.startswith("C_") and not ref.startswith("R_"),
        ))
    # Mounting holes (non-BOM mechanical footprints)
    for h_ref in ("H1", "H2", "H3", "H4"):
        x, y, rot = L.PLACE[h_ref]
        fps.append(dict(
            ref=h_ref, lib="MountingHole", name="MountingHole_2.2mm_M2_Pad_Via",
            libdir=win(f"{STD_FP}/MountingHole.pretty"),
            value="M2", fields={}, tstamp=make_lib.uid("mh", h_ref),
            x=x, y=y, rot=rot, zone_full=True, ref_shown=False,
        ))

    pads_by_net = net["nets"]
    # Estimate RF microstrip from U_GPS pin 11 to J_GPS pin 1 (updated after place if needed)
    ux, uy, _ = L.PLACE["U_GPS"]
    jx, jy, _ = L.PLACE["J_GPS"]
    job = dict(
        board=[L.OX, L.OY, L.W, L.H],
        planes=L.PLANES,
        nets=pads_by_net,
        footprints=fps,
        sheetfile=f"{D.PROJECT}.kicad_sch",
        edge_clearance=0.4,
        keepouts=L.KEEPOUTS,
        rf=None,
        stitch=L.RF_STITCH,
        via=[0.5, 0.3],
        front_silk=L.FRONT_SILK,
        back_silk=L.BACK_SILK,
        pcb=win(PCB),
        dsn=win(os.path.join(BUILD, "board.dsn")),
        ses=win(os.path.join(BUILD, "board.ses")),
        pads_json=win(os.path.join(BUILD, "pads.json")),
        tracks_json=win(os.path.join(BUILD, "tracks.json")),
    )
    jp = os.path.join(BUILD, "job.json")
    json.dump(job, open(jp, "w"), indent=1)
    return jp


def board(net):
    with open(os.path.join(PRJ, f"{D.PROJECT}.kicad_dru"), "w") as fh:
        fh.write(RULES)
    jp = job_file(net)

    stage("board placement + DSN")
    run(PY, win(os.path.join(GEN, "pcb_build.py")), "place", win(jp))

    stage("Freerouting")
    fr_home = os.path.join(BUILD, "freerouting-home")
    os.makedirs(os.path.join(fr_home, ".config", "freerouting"), exist_ok=True)
    fr_cfg = os.path.join(fr_home, ".config", "freerouting", "freerouting.json")
    if not os.path.exists(fr_cfg):
        json.dump({"profile": {"id": "00000000-0000-4000-8000-000000002026"},
                   "usage_and_diagnostic_data": {"disable_analytics": True}}, open(fr_cfg, "w"))
    env = {**os.environ, "HOME": fr_home}
    run("unshare", "-rn", FREEROUTING,
        "-de", os.path.join(BUILD, "board.dsn"),
        "-do", os.path.join(BUILD, "board.ses"),
        "-mt", "1", "-mp", "8", env=env)

    stage("finish board (import SES + pours)")
    run(PY, win(os.path.join(GEN, "pcb_build.py")), "finish", win(jp))

    stage("DRC (with schematic parity)")
    drc = os.path.join(BUILD, "drc.rpt")
    cli("pcb", "drc", "--schematic-parity", "--exit-code-violations", "--severity-error",
        "-o", win(drc), win(PCB))
    print("   0 DRC errors")

    stage("fab exports (Gerbers, drill, CPL, PDF)")
    fab = os.path.join(PRJ, "fab")
    gerb = os.path.join(BUILD, "gerbers")
    os.makedirs(gerb, exist_ok=True)
    cli("pcb", "export", "gerbers", "-o", win(gerb) + "\\", win(PCB))
    cli("pcb", "export", "drill", "--excellon-separate-th", "-o", win(gerb) + "\\", win(PCB))
    with zipfile.ZipFile(os.path.join(fab, f"{D.PROJECT}_gerbers.zip"), "w", zipfile.ZIP_DEFLATED) as zf:
        for fn in sorted(os.listdir(gerb)):
            zf.write(os.path.join(gerb, fn), fn)
    cpl_raw = os.path.join(BUILD, "cpl_raw.csv")
    cli("pcb", "export", "pos", "--format", "csv", "--units", "mm", "--use-drill-file-origin",
        "-o", win(cpl_raw), win(PCB))
    cpl_jlc = os.path.join(fab, f"{D.PROJECT}_cpl_jlcpcb.csv")
    with open(cpl_raw) as src, open(cpl_jlc, "w", newline="") as dst:
        w = csv.writer(dst)
        w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for row in csv.DictReader(src):
            w.writerow([row["Ref"], row["PosX"], row["PosY"], row["Side"].capitalize(), row["Rot"]])
    cli("pcb", "export", "pdf", "--layers", "F.Cu,B.Cu,F.SilkS,F.CrtYd,Edge.Cuts",
        "-o", win(os.path.join(PRJ, f"{D.PROJECT}_fit_check_1to1.pdf")), win(PCB))


if __name__ == "__main__":
    net = schematic()
    if len(sys.argv) < 2 or sys.argv[1] != "sch":
        board(net)
