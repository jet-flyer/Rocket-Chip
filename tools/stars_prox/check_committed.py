#!/usr/bin/env python3
"""ctest check, no STARS needed: the committed generated files are the ones the committed chart and tools produce.
  1. the input chart hash in every generated banner and in rows.json equals the hash of the chart now in the tree
  2. every generated file hashes to what GENERATION_RECORD.json says (a hand edit fails here)
  3. every tool file and patch hashes to what the record says (a tool change without regenerating fails here)
  4. prox_trace.c has an entry for every S, E, PA and PC id of the chart
Full proof (a fresh STARS run gives the same bytes): python tools/stars_prox/regenerate.py --check"""
import hashlib
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))


def sha(p):
    return hashlib.sha256(open(os.path.join(REPO, p), "rb").read().replace(b"\r\n", b"\n")).hexdigest()


def main():
    rec = json.load(open(os.path.join(HERE, "generated", "GENERATION_RECORD.json")))
    bad = []
    chart = "docs/plans/prox_half_duplex/ProxHalfDuplex.plantuml"
    chart_hash = sha(chart)
    if rec["inputs"][chart] != chart_hash:
        bad.append("chart changed since the record (%s)" % chart)
    if sha("docs/plans/prox_half_duplex/book_tables.md") != rec["inputs"]["docs/plans/prox_half_duplex/book_tables.md"]:
        bad.append("book_tables.md changed since the record")
    for f, h in rec["outputs"].items():
        if sha(f) != h:
            bad.append("generated file differs from the record: " + f)
        txt = open(os.path.join(REPO, f), encoding="utf-8").read()
        if f.endswith((".c", ".h")) and "prox_gen" in f:
            if chart_hash not in txt:
                bad.append("banner has the wrong input chart hash: " + f)
    for f, h in rec["tools"].items():
        if sha("tools/stars_prox/" + f) != h:
            bad.append("tool file changed since the record: " + f)
    for f, h in rec["patches"].items():
        if sha("tools/stars_prox/" + f) != h:
            bad.append("patch changed since the record: " + f)
    rows = json.load(open(os.path.join(HERE, "generated", "rows.json")))
    if rows["chart_sha256"] != chart_hash:
        bad.append("rows.json was made from another chart")
    trace = open(os.path.join(REPO, "src/starcom_adapt/prox_gen/prox_trace.c"), encoding="utf-8").read()
    ids = {r["id"] for r in rows["rows"]} | {s.split("_")[0] for s in rows["states"]} | {"PC1", "PC2"}
    for i in sorted(ids):
        if '{"%s", ' % i not in trace:
            bad.append("prox_trace.c has no entry for " + i)
    if bad:
        print("PROX GENERATED-FILE CHECK FAILED:\n  " + "\n  ".join(bad))
        return 1
    print("prox generated-file check ok: %d outputs, %d tool files, %d patches, %d trace ids" % (
        len(rec["outputs"]), len(rec["tools"]), len(rec["patches"]), len(ids)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
