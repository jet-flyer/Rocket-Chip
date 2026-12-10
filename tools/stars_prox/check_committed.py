#!/usr/bin/env python3
"""ctest check, no STARS needed: the committed generated files are the ones the committed chart and tools produce.
  1. the input chart hash in every generated banner and in rows.json equals the hash of the chart now in the tree
  2. every generated file hashes to what GENERATION_RECORD.json says (a hand edit fails here)
  3. every tool file and patch hashes to what the record says (a tool change without regenerating fails here)
  4. prox_trace.c has an entry for every S, E, PA and PC id of the chart and every ruling of project_rulings.md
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
    chart = "tools/stars_prox/ProxHalfDuplex.plantuml"
    chart_hash = sha(chart)
    if rec["inputs"][chart] != chart_hash:
        bad.append("chart changed since the record (%s)" % chart)
    for f in ("tools/stars_prox/spec/book_tables.md", "tools/stars_prox/spec/project_rulings.md",
              "tools/stars_prox/spec/project_rulings_2026-11-28_duke_addendum.md",
              "tools/stars_prox/spec/project_rulings_2026-11-28_hailing_default.md",
              "tools/stars_prox/spec/project_rulings_2026-11-28_token_pass_limit.md",
              "tools/stars_prox/spec/project_rulings_2026-12-09_step3_reconnect.md"):
        if sha(f) != rec["inputs"][f]:
            bad.append("%s changed since the record" % os.path.basename(f))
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
    sys.path.insert(0, HERE)
    import book_model
    ids = {r["id"] for r in rows["rows"]} | {s.split("_")[0] for s in rows["states"]} | set(book_model.Model().rulings)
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
