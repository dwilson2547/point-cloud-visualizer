"""JLCPCB assembly BOM from design.py: one row per JLCPCB part, with designators.

Parts with no JLCPCB number (solder jumpers, test pads, mounting holes) are
copper only and are left out."""

import csv
import os

import design as D

PRJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def rows():
    groups = {}
    for ref, p in D.PARTS.items():
        if not p["lcsc"]:
            continue
        key = (p["fp"].split(":")[1], p["lcsc"])          # one line per JLCPCB part
        groups.setdefault(key, []).append(ref)
    order = lambda r: (r.rstrip("0123456789"), int(r[len(r.rstrip("0123456789")):] or 0))
    out = []
    for (fp, lcsc), refs in groups.items():
        refs = sorted(refs, key=order)
        value = " / ".join(dict.fromkeys(D.PARTS[r]["value"] for r in refs))
        out.append([value, ",".join(refs), fp, lcsc])
    return sorted(out, key=lambda r: order(r[1].split(",")[0]))


def write(path=None):
    path = path or os.path.join(PRJ, "fab", f"{D.PROJECT}_bom_jlcpcb.csv")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    rs = rows()
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["Comment", "Designator", "Footprint", "LCSC Part #"])
        w.writerows(rs)
    return path, rs


def stock(boards=5):
    """Check every BOM line against today's JLCPCB catalogue export."""
    import jlc_stock
    rs = rows()
    hits, created = jlc_stock.lookup([f"^{r[3]}$" for r in rs], quiet=True)
    print(f"JLCPCB catalogue export {created}; need = per board x {boards}")
    short, total = [], 0.0
    for i, (val, refs, fp, lcsc) in enumerate(rs):
        n = len(refs.split(","))
        h = hits[i][0] if hits[i] else None
        st = h[0] if h else 0
        p = (h[4] or h[3] or 0) if h else 0
        total += n * p
        gs = " GLOBAL SOURCING" if h and "global_sourcing" in h[6] else ""
        flag = "  <-- SHORT" if st < n * boards else ""
        if flag:
            short.append(lcsc)
        print(f"  {lcsc:<10} {(h[2] if h else '?')[:24]:24} x{n:<2} stock {st:>9}  ${p:<7.4f}{gs}{flag}")
    print(f"  parts cost per board at the 10-piece price: ${total:.2f}; short: {short or 'none'}")
    return short


if __name__ == "__main__":
    import sys
    path, rs = write()
    print(f"{path}: {len(rs)} lines, {sum(len(r[1].split(',')) for r in rs)} placements")
    if "--stock" in sys.argv:
        sys.exit(1 if stock() else 0)
