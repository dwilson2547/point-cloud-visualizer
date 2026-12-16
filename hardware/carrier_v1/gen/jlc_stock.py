"""Look up JLCPCB parts stock and prices from the jlcparts daily catalogue export.

    python3 gen/jlc_stock.py "^TJA1051T/3" "^MAX-M10S" "C20627095"

Each argument is a regex matched against the part number or C-number (case-insensitive).
Prefix it with "d:" to match the description instead, e.g. "d:8\\.2uH.*Power Inductor". The catalogue (https://yaqwsx.github.io/jlcparts/) is a daily
export of JLCPCB's parts library: a search index plus per-category shards. Only
the shards holding matches are downloaded, cached under build/jlcparts/ and
refreshed when the export's date changes. Basic/extended status is not in this
export; check the part page (or jlcsearch.tscircuit.com) for that."""

import gzip
import json
import os
import re
import sys
import urllib.request

BASE = "https://yaqwsx.github.io/jlcparts/data/"
HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.join(os.path.dirname(HERE), "build", "jlcparts")


def fetch(name, refresh=False):
    path = os.path.join(CACHE, name)
    if refresh or not os.path.exists(path):
        os.makedirs(CACHE, exist_ok=True)
        with urllib.request.urlopen(BASE + name, timeout=120) as r, open(path + ".part", "wb") as fh:
            fh.write(r.read())
        os.replace(path + ".part", path)
    return path


def lookup(patterns, quiet=False):
    """{pattern index: [(stock, lcsc, mfr, price@1, price@10, description, shard), ...]}"""
    manifest = json.load(open(fetch("manifest.json", refresh=True)))
    stamp = os.path.join(CACHE, "created.txt")
    fresh = not os.path.exists(stamp) or open(stamp).read() != manifest["created"]
    index = fetch(manifest["searchIndex"], refresh=fresh)
    if fresh:   # new export: drop cached shards so stock and prices are current
        for f in os.listdir(CACHE):
            if f.startswith("components-"):
                os.remove(os.path.join(CACHE, f))
        open(stamp, "w").write(manifest["created"])
    if not quiet:
        print(f"catalogue export {manifest['created']}, {manifest['totalComponents']} parts")
    desc_mode = [p.startswith("d:") for p in patterns]
    rxs = [re.compile(p[2:] if d else p, re.I) for p, d in zip(patterns, desc_mode)]
    shards = {}
    with gzip.open(index, "rt", encoding="utf-8") as fh:
        for line in fh:
            lcsc, shard, text = line.rstrip("\n").split("\t", 2)
            mfr = text.split(" ", 2)[1] if " " in text else ""
            for i, rx in enumerate(rxs):
                if rx.search(mfr) or rx.search(lcsc) or rx.search(text):
                    shards.setdefault(shard, set()).add(i)
    rows = {i: [] for i in range(len(rxs))}
    for shard in shards:
        with gzip.open(fetch(shard), "rt", encoding="utf-8") as fh:
            hdr = json.loads(fh.readline())
            for line in fh:
                r = json.loads(line)
                lcsc, mfr, desc = r[hdr["lcsc"]], r[hdr["mfr"]], r[hdr["description"]] or ""
                pr = r[hdr["price"]] or []
                p1 = pr[0]["price"] if pr else None
                p10 = next((p["price"] for p in pr if p["qFrom"] <= 10 and (p["qTo"] is None or p["qTo"] >= 10)), None)
                for i, rx in enumerate(rxs):
                    if (rx.search(desc) if desc_mode[i] else (rx.search(mfr) or rx.search(lcsc))):
                        rows[i].append((r[hdr["stock"]] or 0, lcsc, mfr, p1, p10, desc, shard))
    return {i: sorted(r, key=lambda x: -x[0]) for i, r in rows.items()}, manifest["created"]


def main(patterns):
    rows, _ = lookup(patterns)
    for i, p in enumerate(patterns):
        hits = rows[i]
        print(f"## {p}: {len(hits)} match(es)")
        for st, lcsc, mfr, p1, p10, desc, shard in hits[:15]:
            where = " [global sourcing]" if "global_sourcing" in shard else ""
            print(f"  {lcsc:<10} {mfr[:28]:28} stock {st:>8}  ${p1} (1) / ${p10} (10){where}  {desc[:70]}")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    main(sys.argv[1:])
