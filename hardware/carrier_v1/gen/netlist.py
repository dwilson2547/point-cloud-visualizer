"""Read KiCad's exported netlist (kicadsexpr) into JSON for pcb_build.py, and
check it against design.PARTS so a mis-drawn schematic fails loudly (v2 part format)."""

import json
import sys

import design as D
from sexp import find, first, parse


def read(path):
    tree = parse(open(path, encoding="utf-8").read())
    comps = {}
    for c in find(first(tree, "components"), "comp"):
        ref = str(first(c, "ref")[1])
        fields = {}
        for fl in find(first(c, "fields") or [], "field"):
            vals = [v for v in fl[1:] if not isinstance(v, list)]
            fields[str(first(fl, "name")[1])] = str(vals[-1]) if vals else ""
        comps[ref] = dict(
            value=str(first(c, "value")[1]),
            footprint=str(first(c, "footprint")[1]) if first(c, "footprint") else "",
            fields=fields,
            tstamp=str(first(c, "tstamps")[1]),
            sheetpath=str(first(first(c, "sheetpath"), "tstamps")[1]),
        )
    nets = {}
    for n in find(first(tree, "nets"), "net"):
        name = str(first(n, "name")[1])
        nets[name] = [(str(first(nd, "ref")[1]), str(first(nd, "pin")[1])) for nd in find(n, "node")]
    return comps, nets


def check(comps, nets):
    want = {}
    for ref, part in D.PARTS.items():
        for pin, net in part["nets"].items():
            if net != "NC":
                want[(ref, pin)] = net if net in D.POWER_NETS else "/" + net
    got = {node: name for name, nodes in nets.items() for node in nodes
           if not name.startswith("unconnected-")}
    errors = [f"{r}.{p}: schematic {got.get((r, p))!r}, design {n!r}"
              for (r, p), n in want.items() if got.get((r, p)) != n]
    errors += [f"{r}.{p}: on {n!r} in the schematic but NC in design"
               for (r, p), n in got.items() if (r, p) not in want]
    missing = set(D.PARTS) - set(comps)
    errors += [f"{r}: missing from netlist" for r in sorted(missing)]
    return errors


if __name__ == "__main__":
    comps, nets = read(sys.argv[1])
    errors = check(comps, nets)
    for e in errors:
        print("MISMATCH", e)
    json.dump({"components": comps, "nets": nets}, open(sys.argv[2], "w"), indent=1)
    real = [n for n in nets if not n.startswith("unconnected-")]
    print(f"{len(comps)} components, {len(real)} nets, "
          f"{len(nets) - len(real)} unconnected pins; {len(errors)} mismatches")
    sys.exit(1 if errors else 0)
