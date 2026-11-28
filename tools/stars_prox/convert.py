#!/usr/bin/env python3
"""Rewrite the committed book chart into the PlantUML subset STARS accepts, and write the files that sit around the
generated state machine.

Usage: convert.py <chart.plantuml> <book_tables.md> <state_pages.json> <outdir>

Only names change. Nothing is added to or dropped from the chart rows. Dropped: PlantUML comments (STARS drops them
anyway), the skinparam block, the note block.

Naming rules (the book id sits in the names, so the generated code can be searched by book id):
  state    S50 "Data Services (send)"  ->  S50_DataServicesSend      (handler Prox_HalfDuplex_S50_DataServicesSend)
  event    the book trigger text       ->  NO_FRAMES_PENDING         (signal NO_FRAMES_PENDING_SIG)
  guard    row id + "_guard"           ->  E62_guard                 (hook ProxImpl_E62_guard)
  action   row id + effect text        ->  E62_Y_set_1               (hook ProxImpl_E62_Y_set_1)
  entry    row id + "_entry"           ->  E64_entry                 (STARS Entry: takes no guard; the guard is in the hook)
  PA1 has two rows with one id: the destination is added (PA1_S80, PA1_S2).

Outputs in <outdir>:
  Prox.plantuml    STARS input
  rows.json        the row table (host test and the row-count check use it)
  prox_hooks.h     prototypes of every hook the generated code calls (generated; ProxImpl.h includes it)
  prox_trace.h/.c  every S, E, PA and PC id with its 211.0-B-6 table and page, taken from book_tables.md
"""
import hashlib
import json
import os
import re
import sys


def sha256_file(path):
    with open(path, "rb") as f:
        return hashlib.sha256(f.read().replace(b"\r\n", b"\n")).hexdigest()


def ident(s):
    s = s.replace(":=", "_set_")
    return re.sub(r"[^A-Za-z0-9]+", "_", s).strip("_")


ROOT = "HalfDuplex"
CHART_REL = "docs/plans/prox_half_duplex/ProxHalfDuplex.plantuml"


def parse_chart(chart):
    states, order, rows, init = {}, [], [], None
    in_note = False
    for ln, raw in enumerate(open(chart, encoding="utf-8").read().split("\n"), 1):
        l = raw.strip()
        if in_note:
            in_note = l != "end note"
            continue
        if not l or l.startswith("'"):
            continue
        if l.startswith("note "):
            in_note = True
            continue
        if l.startswith(("@startuml", "@enduml", "skinparam", "BackgroundColor")) or l == "}":
            continue
        m = re.match(r'state "(.*?)" as (\w+)(\s*\{)?$', l)
        if m:
            if m.group(2) != ROOT:
                states[m.group(2)] = m.group(1)
                order.append(m.group(2))
            continue
        m = re.match(r"\[\*\]\s*-->\s*(\w+)$", l)
        if m:
            init = m.group(1)
            continue
        m = re.match(r"(\w+)\s*-->\s*(\w+)\s*:\s*(.*)$", l)
        if m:
            kind, src, dst, label = "external", m.group(1), m.group(2), m.group(3)
        else:
            m = re.match(r"(\w+)\s*:\s*(.*)$", l)
            if not m:
                raise SystemExit("unparsed chart line %d: %s" % (ln, l))
            kind, src, dst, label = "internal", m.group(1), None, m.group(2)
        entry = kind == "internal" and label.startswith("Entry:")
        if entry:
            label = label[len("Entry:"):].strip()
        rid, rest = label.split(None, 1) if " " in label else (label, "")
        rest = rest.strip()
        trig = guard = None
        eff = ""
        if not entry and rest and rest[0] not in "[/":
            trig, _, rest = rest.partition(" ")
            rest = rest.strip()
        if rest.startswith("["):
            depth = 0
            for i, ch in enumerate(rest):
                depth += ch == "["
                depth -= ch == "]"
                if depth == 0:
                    break
            guard = rest[1:i]
            rest = rest[i + 1:].strip()
        if rest.startswith("/"):
            eff = rest[1:].strip()
            rest = ""
        if rest != "":
            raise SystemExit("chart line %d: text left over after guard/effects: %r" % (ln, rest))
        rows.append(dict(line=ln, id=rid, kind=("entry" if entry else kind), src=src, dst=dst, trigger=trig,
                         guard=guard, effects=[e.strip() for e in eff.split(";") if e.strip()]))
    if init != "S1":
        raise SystemExit("initial state is not S1: %r" % init)
    return states, order, rows, init


def parse_book_tables(md):
    """id -> dict(table, page, lines) for the E rows; state id -> (table, file line)."""
    ev, st, table = {}, {}, None
    for l in open(md, encoding="utf-8").read().split("\n"):
        m = re.match(r"## (Table 6-1[012]):", l)
        if m:
            table = m.group(1)
        if not l.startswith("|"):
            continue
        c = [x.strip() for x in l.strip().strip("|").split("|")]
        if re.fullmatch(r"E\d+", c[0]) and len(c) >= 7 and table:
            ev[c[0]] = dict(table=table, lines=c[5], page=c[6])
        elif re.fullmatch(r"S\d+", c[0]) and len(c) == 4:
            st[c[0]] = dict(table=c[2], line=c[3])
    return ev, st


PROJECT = {  # ids that are not rows of 211.0-B-6; the CONFORMANCE row is the record
    "PA1": ("Comm_Change_Lifetime expiry (211.0-B-6 4.2.2.5.3 to 4.2.2.5.5, 6.2.4.10)", "CONFORMANCE C5", "project addition"),
    "PA2": ("local COMM_CHANGE refused when Y!=0", "CONFORMANCE C8", "project addition"),
    "PC1": ("S50 guard order for NO_FRAMES_PENDING: E53/E55, then E65, then E39", "CONFORMANCE C9", "project choice"),
    "PC2": ("E63 carries the guard Y==0", "CONFORMANCE C10", "project choice"),
}


def main():
    chart, md, pages_json, out = sys.argv[1:5]
    states, order, rows, init = parse_chart(chart)
    chart_hash = sha256_file(chart)
    ev_book, st_book = parse_book_tables(md)
    st_pages = json.load(open(pages_json))["states"]
    for r in rows:
        r["tag"] = ("PA1_" + r["dst"]) if r["id"] == "PA1" else r["id"]

    def sname(sid):
        if sid == ROOT:
            return ROOT
        t = re.sub(r"^S\d+\s+", "", states[sid])
        return sid + "_" + "".join(x[:1].upper() + x[1:] for x in re.findall(r"[A-Za-z0-9]+", t))

    for r in rows:
        r["src_n"] = sname(r["src"])
        r["dst_n"] = sname(r["dst"]) if r["dst"] else None
        r["sig"] = ident(r["trigger"]) if r["trigger"] else None
        r["guard_fn"] = (r["tag"] + "_guard") if r["guard"] else None
        r["effect_fns"] = ["%s_%s" % (r["tag"], ident(e)) for e in r["effects"]]
        if r["kind"] == "entry":
            r["entry_fn"] = r["tag"] + "_entry"

    def acts(r):
        return "; ".join(f + "()" for f in r["effect_fns"])

    pl = ["@startuml", "[*] --> %s" % ROOT, "state %s {" % ROOT, "    [*] --> %s" % sname(init)]
    for sid in order:
        pl.append("    state %s {" % sname(sid))
        for r in rows:
            if r["src"] == sid and r["kind"] == "entry":
                pl.append("        %s : Entry: %s()" % (sname(sid), r["entry_fn"]))
            if r["src"] == sid and r["kind"] == "internal":
                g = " [%s()]" % r["guard_fn"] if r["guard"] else ""
                pl.append("        %s : Internal: %s%s / %s" % (sname(sid), r["sig"], g, acts(r)))
        pl.append("    }")
    for r in rows:
        if r["src"] == ROOT and r["kind"] == "internal":
            g = " [%s()]" % r["guard_fn"] if r["guard"] else ""
            pl.append("    %s : Internal: %s%s / %s" % (ROOT, r["sig"], g, acts(r)))
    for r in rows:
        if r["kind"] == "external":
            g = "[%s()]" % r["guard_fn"] if r["guard"] else ""
            ac = ("/ " + acts(r)) if r["effect_fns"] else ""
            pl.append("    %s --> %s : %s %s %s" % (r["src_n"], r["dst_n"], r["sig"], g, ac))
    pl += ["}", "@enduml", ""]
    os.makedirs(out, exist_ok=True)

    def w(name, text):
        with open(os.path.join(out, name), "w", newline="\n", encoding="utf-8") as f:
            f.write(text)

    w("Prox.plantuml", "\n".join(re.sub(r"\s+$", "", x) for x in pl) + "\n")
    w("rows.json", json.dumps(dict(chart=CHART_REL, chart_sha256=chart_hash, root=ROOT, init=sname(init),
                                   states={sname(s): states[s] for s in order}, rows=rows), indent=1) + "\n")

    banner = ("/* GENERATED FILE. DO NOT EDIT BY HAND.\n"
              " * Made by tools/stars_prox/convert.py from %s\n"
              " * input chart sha256 %s\n"
              " * Regenerate: python tools/stars_prox/regenerate.py   Check: python tools/stars_prox/regenerate.py --check\n"
              " */\n" % (CHART_REL, chart_hash))
    # An Entry: row takes no guard and no actions in STARS: its guard and effects are inside the one entry hook.
    gs = sorted({r["guard_fn"] for r in rows if r["guard_fn"] and r["kind"] != "entry"})
    ac = sorted({fn for r in rows if r["kind"] != "entry" for fn in r["effect_fns"]})
    h = [banner, "#ifndef PROX_HOOKS_H_", "#define PROX_HOOKS_H_", "",
         "/* Every hook the generated code calls. ProxImpl.h (hand-written) defines struct ProxImpl and includes this file. */",
         "#include <stdbool.h>", "", "#ifdef __cplusplus", 'extern "C" {', "#endif", ""]
    h += ["bool ProxImpl_%s(ProxImpl *self);" % g for g in gs]
    h += [""] + ["void ProxImpl_%s(ProxImpl *self);" % a for a in ac]
    h += [""] + ["void ProxImpl_%s(ProxImpl *self);" % r["entry_fn"] for r in rows if r["kind"] == "entry"]
    h += ["", "#ifdef __cplusplus", "}", "#endif", "", "#endif /* PROX_HOOKS_H_ */", ""]
    w("prox_hooks.h", "\n".join(h))

    # traceability: every S, E, PA, PC id -> 211.0-B-6 table and page
    tr = []
    for sid in order:
        t = st_book[sid]
        tr.append((sid, "S", states[sid], t["table"], st_pages[sid]["page"], "state name line %s" % t["line"]))
    seen = set()
    for r in rows:
        rid = r["id"]
        if rid in seen:
            continue
        seen.add(rid)
        if re.fullmatch(r"E\d+", rid):
            b = ev_book[rid]
            what = (r["trigger"] or "entry action") + (" [%s]" % r["guard"] if r["guard"] else "")
            tr.append((rid, "E", what, "211.0-B-6 " + b["table"], b["page"], "file lines %s" % b["lines"]))
        else:
            d, rec, kind = PROJECT[rid]
            tr.append((rid, "PA", d, "none (%s, not a book row)" % kind, "n/a", rec))
    for pc in ("PC1", "PC2"):
        d, rec, kind = PROJECT[pc]
        tr.append((pc, "PC", d, "none (%s, not a book row)" % kind, "n/a", rec))
    missing = [r["id"] for r in rows if re.fullmatch(r"E\d+", r["id"]) and r["id"] not in ev_book]
    if missing:
        raise SystemExit("book_tables.md has no row for: %s" % missing)

    def cs(x):
        return '"' + x.replace("\\", "\\\\").replace('"', '\\"') + '"'

    w("prox_trace.h", banner + "#ifndef PROX_TRACE_H_\n#define PROX_TRACE_H_\n\n"
      "#ifdef __cplusplus\nextern \"C\" {\n#endif\n\n"
      "/* One entry per S, E, PA and PC id of the chart. book is the 211.0-B-6 table (or why there is none); page is the\n"
      " * printed page. Project rows (PA, PC) are not book rows: ref names the CONFORMANCE row. */\n"
      "typedef struct ProxTrace {\n    const char *id;\n    const char *kind;  /* S state, E book row, PA project addition, PC project choice */\n"
      "    const char *what;\n    const char *book;\n    const char *page;\n    const char *ref;\n} ProxTrace;\n\n"
      "extern const ProxTrace kProxTrace[];\nextern const unsigned kProxTraceCount;\n\n"
      "#ifdef __cplusplus\n}\n#endif\n\n#endif /* PROX_TRACE_H_ */\n")
    c = [banner + '#include "prox_trace.h"\n', "const ProxTrace kProxTrace[] = {"]
    for t in tr:
        c.append("    {%s, %s, %s, %s, %s, %s}," % tuple(cs(x) for x in t))
    c += ["};", "const unsigned kProxTraceCount = %d;" % len(tr), ""]
    w("prox_trace.c", "\n".join(c))
    print("convert: rows %d states %d guards %d actions %d trace %d chart %s" % (
        len(rows), len(order), len(gs), len(ac), len(tr), chart_hash[:12]))


if __name__ == "__main__":
    main()
