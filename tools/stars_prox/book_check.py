#!/usr/bin/env python3
"""Check the chart rows (rows.json, made by convert.py) against the book rows (book_tables.md), keyed by the E number.

  python tools/stars_prox/book_check.py <rows.json> <book_tables.md>

For every E row of Tables 6-10, 6-11 and 6-12 the check confirms:
  1. the row is in the chart, once per starting state the book gives (S60/S61 means two chart rows);
  2. the from-state and the to-state match (an 'S50 -> S50' row is an internal transition, 'Any State' is the root,
     'Transition to State 50' is the S50 entry row);
  3. every X, Y, NEED_PLCW and Carrier Lock condition the book gives in the event, from-state or description cell is in
     the chart guard (or in the trigger name, for 'Carrier Lock = true' in E47), and no X or Y condition is in the guard
     that the book does not give, except the project choices PC1 and PC2;
  4. every X or Y value the book gives in the to-state cell is set by the chart row (or pinned by its guard).
The project rows PA1 (two rows) and PA2 must be in the chart. The two documented book deviations are listed in
KNOWN_DEVIATIONS and are checked as well (the check fails if they stop being deviations).
Exit status 0: all rows match. Otherwise every mismatch is printed and the status is 1."""
import json
import re
import sys

# Project choices that narrow a book guard (CONFORMANCE C9, C10). id -> atoms added to the guard.
PROJECT_GUARD_ADDITIONS = {
    "E39": {("X", "!=", 1), ("X", "!=", 4)},  # PC1
    "E65": {("X", "!=", 1), ("X", "!=", 4)},  # PC1
    "E63": {("Y", "==", 0)},                  # PC2
}
# Book result cells the chart does not set. id -> (variable, value). Duke ruling 3 (D-STATES, 2026-11-28).
KNOWN_DEVIATIONS = {"E38": ("Y", 0)}
PROJECT_ROWS = {"PA1": 2, "PA2": 1}


def parse_book(md):
    rows, table = [], None
    for l in open(md, encoding="utf-8").read().split("\n"):
        m = re.match(r"## (Table 6-1[012]):", l)
        if m:
            table = m.group(1)
        if not l.startswith("|"):
            continue
        c = [x.strip() for x in l.strip().strip("|").split("|")]
        if len(c) >= 7 and re.match(r"E\d+", c[0]):
            rows.append(dict(id=c[0].split()[0], repeat="(repeat)" in c[0], desc=c[1], frm=c[2], to=c[3], table=table))
    return rows


def atoms(text):
    """X, Y, NEED_PLCW and Carrier Lock conditions in one book cell, as (var, op, value) with == and !=."""
    t = text.replace("≠", "!=").replace(".AND.", " ").replace(".OR.", " ")
    out = set()
    for m in re.finditer(r"\b([XY])\s*(!=|=)\s*(\d)", t):
        out.add((m.group(1), "==" if m.group(2) == "=" else "!=", int(m.group(3))))
    m = re.search(r"NEED_PLCW is (true|false)", t)
    if m:
        out.add(("NEED_PLCW", "==", m.group(1)))
    m = re.search(r"Carrier Lock\s*=\s*(true|false)", t, re.I)
    if m:
        out.add(("CarrierLock", "==", m.group(1).lower()))
    return out


def guard_atoms(g):
    out = set()
    if not g:
        return out
    for m in re.finditer(r"\b(X|Y)\s*(==|!=)\s*(\d)", g):
        out.add((m.group(1), m.group(2), int(m.group(3))))
    for m in re.finditer(r"\b(NEED_PLCW|CarrierLock)\s*==\s*(true|false)", g):
        out.add((m.group(1), "==", m.group(2)))
    return out


def expected_shape(b):
    """-> (kind, [(src, dst)]) for one book row. Root name is 'HalfDuplex'."""
    frm, to = b["frm"], b["to"]
    if b["id"] == "E64":
        return "entry", [("S50", None)]
    if re.match(r"Any State other than", frm, re.I):
        return "internal", [("HalfDuplex", None)]
    if frm.strip().lower() == "any":
        return "external", [("HalfDuplex", "S1")]
    if not re.search(r"S\d+", frm):  # 'X=0': a root row triggered at any time
        return "internal", [("HalfDuplex", None)]
    srcs = re.findall(r"S\d+", frm)
    dsts = re.findall(r"S\d+", to)
    if not dsts:  # 'No State Change'
        return "internal", [(s, None) for s in srcs]
    if srcs == dsts and len(srcs) == 1:
        return "internal", [(srcs[0], None)]
    return "external", [(s, dsts[0]) for s in srcs]


def check(rows_json, book_md):
    chart = json.load(open(rows_json, encoding="utf-8"))["rows"]
    book = parse_book(book_md)
    problems = []
    seen = {}
    for b in book:
        if b["repeat"]:
            first = seen.get(b["id"])
            if first is None or (first["frm"], first["to"]) != (b["frm"], b["to"]):
                problems.append("%s: the repeat row in %s differs from the first row" % (b["id"], b["table"]))
            continue
        if b["id"] in seen:
            problems.append("%s: two book rows with the same id" % b["id"])
        seen[b["id"]] = b
    for rid, b in seen.items():
        mine = [r for r in chart if r["id"] == rid]
        kind, shape = expected_shape(b)
        got = sorted((r["src"], r["dst"]) for r in mine)
        if not mine:
            problems.append("%s: missing from the chart (%s %s -> %s)" % (rid, b["table"], b["frm"], b["to"]))
            continue
        if got != sorted(shape):
            problems.append("%s: chart has %s, book (from '%s', to '%s') gives %s" % (rid, got, b["frm"], b["to"], sorted(shape)))
        for r in mine:
            if r["kind"] != kind:
                problems.append("%s: chart row kind is %s, the book row is %s" % (rid, r["kind"], kind))
        want = atoms(b["frm"] + " " + b["desc"])
        if rid == "E64":
            want = {("Y", "==", 1), ("Y", "==", 3)}
        for r in mine:
            have = guard_atoms(r["guard"])
            if r.get("trigger") and re.search(r"CARRIER_LOCK_(TRUE|FALSE)", r["trigger"]):
                have.add(("CarrierLock", "==", r["trigger"].rsplit("_", 1)[1].lower()))
            miss = want - have
            if miss:
                problems.append("%s (%s -> %s): book condition not in the chart guard %r: %s" % (rid, r["src"], r["dst"], r["guard"], sorted(map(str, miss))))
            extra = {a for a in have if a[0] in ("X", "Y")} - want - PROJECT_GUARD_ADDITIONS.get(rid, set())
            if extra:
                problems.append("%s: chart guard %r has a condition the book does not give: %s" % (rid, r["guard"], sorted(map(str, extra))))
            if "other than State S50" in b["frm"] and not (r["guard"] and "state!=S50" in r["guard"].replace(" ", "")):
                problems.append("%s: book says any state other than S50, the chart guard does not" % rid)
            sets = {}
            for e in r["effects"]:
                m = re.fullmatch(r"([XY]):=(\d)", e)
                if m:
                    sets[m.group(1)] = int(m.group(2))
            for m in re.finditer(r"\b([XY])\s*=\s*(\d)", b["to"]):
                var, val = m.group(1), int(m.group(2))
                pinned = (var, "==", val) in have
                if sets.get(var) != val and not pinned:
                    if KNOWN_DEVIATIONS.get(rid) == (var, val):
                        continue
                    problems.append("%s (%s -> %s): book result %s=%d is not set by the chart row" % (rid, r["src"], r["dst"], var, val))
    for rid, dev in KNOWN_DEVIATIONS.items():  # a deviation that is no longer one must be removed from the list
        r = [x for x in chart if x["id"] == rid]
        if r and any(e == "%s:=%d" % dev for e in r[0]["effects"]):
            problems.append("%s: listed in KNOWN_DEVIATIONS but the chart now sets %s=%d" % (rid, dev[0], dev[1]))
    for pid, n in PROJECT_ROWS.items():
        have = [r for r in chart if r["id"] == pid]
        if len(have) != n:
            problems.append("%s: %d chart rows, expected %d" % (pid, len(have), n))
    known = set(seen) | set(PROJECT_ROWS)
    for r in chart:
        if r["id"] not in known:
            problems.append("%s: chart row (line %s) has no book row and is not a project row" % (r["id"], r.get("line")))
    return problems, len(seen), len(chart)


def main():
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    problems, n_book, n_chart = check(sys.argv[1], sys.argv[2])
    if problems:
        print("BOOK CHECK FAILED (%d problems):" % len(problems))
        for p in problems:
            print("  " + p)
        return 1
    print("book check ok: %d book rows (E ids) and PA1, PA2 found in the chart (%d chart rows); from, to, X/Y conditions match" % (n_book, n_chart))
    return 0


if __name__ == "__main__":
    sys.exit(main())
