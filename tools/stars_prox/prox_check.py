#!/usr/bin/env python3
"""Check the hand-written STARS chart and the hook tags against the book, and write the files that sit around the generated
machine. This replaces convert.py (Council decision B, 2026-11-28): the chart is written by hand in the STARS subset, the
book words sit beside the hook code as tags, and this one script holds them to the book.

  prox_check.py [--chart F] [--impl DIR] [--book F] [--rulings F] [--out DIR] [--rulings-report F]

Inputs  : tools/stars_prox/ProxHalfDuplex.plantuml          the chart (STARS input)
          src/starcom_adapt/prox/*.cpp                      the hooks; each carries a tag directly above it
          docs/plans/prox_half_duplex/book_tables.md        the book (via book_model.py, the oracle)
          docs/plans/prox_half_duplex/project_rulings.md    every project reading, addition and choice
                                  + project_rulings_2026-11-28_duke_addendum.md (dated addendum: new rulings, amendments)
                                  + project_rulings_2026-11-28_hailing_default.md (second dated addendum: HC1)
                                  + project_rulings_2026-11-28_token_pass_limit.md (third dated addendum: PA4)
Checks  :  1. every book row (all 49 chart lines), PA1 (2 lines), PA2 and PA4 appear exactly once, keyed by S and E number, with
              the right from-state, to-state, event and kind; a condition on the row means a guard hook, and none means none
           2. every hook the chart calls has a definition with a tag, and every defined hook is called
           3. tag grammar:   // <row>: <text> | <text> ... [ruling <id>: <why>] ...
              guard hook: each text is word for word inside the book row's event or start cell, a ruled reading, or a ruling's
              quoted text, and every condition of the row is quoted by some guard tag
              action hook: each text is one printed effect of the row (or a comment line, or "(blank in book)"), and every
              printed effect and result-cell assignment of the row is quoted by some action tag
           4. every citation of project_rulings.md is quoted by a tag that names the ruling; every ruling named by a tag exists
              and lists that row; every ruling the oracle or a tag applied is accounted for
           5. optional: a report of the table test says every behavior ruling was exercised by at least one case
Writes  : rows.json, prox_hooks.h, prox_trace.h, prox_trace.c  (into --out)
"""
import argparse
import hashlib
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import book_model as bm  # noqa: E402

REPO = bm.REPO
CHART = os.path.join(HERE, "ProxHalfDuplex.plantuml")
CHART_REL = "tools/stars_prox/ProxHalfDuplex.plantuml"
IMPL = os.path.join(REPO, "src", "starcom_adapt", "prox")
ROOT = "HalfDuplex"
KEY_RX = r"(E\d+|PA2|PA4|PA1_S80|PA1_S2)"
BLANK = "(blank in book)"


def sha(path):
    with open(path, "rb") as f:
        return hashlib.sha256(f.read().replace(b"\r\n", b"\n")).hexdigest()


# ------------------------------------------------------------------------------------------------ the chart
RX_STATE = re.compile(r"^state (\w+) \{$")
RX_INIT = re.compile(r"^\[\*\] --> (\w+)$")
RX_INTERNAL = re.compile(r"^(\w+) : Internal: (\w+)(?: \[(\w+)\(\)\])? / (.*)$")
RX_ENTRY = re.compile(r"^(\w+) : Entry: (\w+)\(\)$")
RX_EXTERNAL = re.compile(r"^(\w+) --> (\w+) : (\w+)(?: \[(\w+)\(\)\])?\s*(?:/ (.*))?$")


def hook_key(h):
    m = re.match(r"^" + KEY_RX + r"_", h)
    return m.group(1) if m else None


def parse_chart(path, problems):
    states, rows, init, depth = [], [], None, 0
    for ln, raw in enumerate(open(path, encoding="utf-8").read().split("\n"), 1):
        l = raw.strip()
        if not l or l.startswith("'") or l in ("@startuml", "@enduml"):
            continue
        if l == "}":
            continue
        m = RX_STATE.match(l)
        if m:
            if m.group(1) != ROOT:
                states.append(m.group(1))
            continue
        m = RX_INIT.match(l)
        if m:
            if m.group(1) != ROOT:
                init = m.group(1)
            continue
        if re.match(r"^state \w+ \{$", l):
            continue
        row = None
        m = RX_ENTRY.match(l)
        if m:
            row = dict(kind="entry", src=m.group(1), dst=None, sig=None, guard_fn=None, effect_fns=[], entry_fn=m.group(2))
        m = m or RX_INTERNAL.match(l)
        if m and row is None:
            row = dict(kind="internal", src=m.group(1), dst=None, sig=m.group(2), guard_fn=m.group(3),
                       effect_fns=re.findall(r"(\w+)\(\)", m.group(4)), entry_fn=None)
        if row is None:
            m = RX_EXTERNAL.match(l)
            if m:
                row = dict(kind="external", src=m.group(1), dst=m.group(2), sig=m.group(3), guard_fn=m.group(4),
                           effect_fns=re.findall(r"(\w+)\(\)", m.group(5) or ""), entry_fn=None)
        if row is None:
            problems.append("chart line %d is not in the STARS subset used here: %s" % (ln, l))
            continue
        row["line"] = ln
        hooks = ([row["guard_fn"]] if row["guard_fn"] else []) + row["effect_fns"] + ([row["entry_fn"]] if row["entry_fn"] else [])
        keys = {hook_key(h) for h in hooks}
        if not hooks or None in keys or len(keys) != 1:
            problems.append("chart line %d: a row must carry its book number in its hook names, one number only (hooks %s)" % (ln, hooks))
            row["key"] = None
        else:
            row["key"] = keys.pop()
        rows.append(row)
    return states, rows, init


def sid(name):
    return name.split("_")[0] if name != ROOT else ROOT


# ------------------------------------------------------------------------------------------------ the tags
RX_DEF = re.compile(r"^(bool|void) ProxImpl_(\w+)\(ProxImpl\s*\*\s*self\)")
RX_TAG = re.compile(r"^//\s*" + KEY_RX + r": (.*)$")
RX_RULING = re.compile(r"\s*\[ruling (\w+): ([^\]]*)\]\s*$")


def parse_tags(impl_dir, problems):
    hooks = {}
    for fn in sorted(os.listdir(impl_dir)):
        if not fn.endswith(".cpp"):
            continue
        lines = open(os.path.join(impl_dir, fn), encoding="utf-8").read().split("\n")
        for i, l in enumerate(lines):
            m = RX_DEF.match(l)
            if not m:
                continue
            name = m.group(2)
            if name in hooks:
                problems.append("hook %s is defined twice (%s:%d)" % (name, fn, i + 1))
            j, tag = i - 1, None
            while j >= 0 and lines[j].startswith("//"):
                t = RX_TAG.match(lines[j])
                if t and tag is None:
                    tag = (t.group(1), t.group(2), j + 1)
                j -= 1
            rec = dict(name=name, ret=m.group(1), file=fn, line=i + 1, tag=None)
            if tag:
                body, rulings = tag[1].rstrip(), []
                while True:
                    r = RX_RULING.search(body)
                    if not r:
                        break
                    rulings.insert(0, (r.group(1), r.group(2).strip()))
                    body = body[:r.start()]
                rec["tag"] = dict(key=tag[0], pieces=[bm.norm(p) for p in body.split(" | ") if p.strip()], rulings=rulings, line=tag[2])
            hooks[name] = rec
    return hooks


# ------------------------------------------------------------------------------------------------ the checks
def expected_rows(model):
    exp = []
    for r in model.rows:
        guarded = bool(r.cond)
        if r.level == "entry":
            exp.append(dict(key=r.key, src=r.states[0], dst=None, sig=None, kind="entry", guarded=False))
        elif r.level == "leaf":
            for s in r.states:
                exp.append(dict(key=r.key, src=s, dst=r.to, sig=r.sig, kind=r.kind, guarded=guarded))
        else:
            exp.append(dict(key=r.key, src=ROOT, dst=r.to, sig=r.sig, kind=r.kind, guarded=guarded))
    return exp


def ids_of(rows):
    return sorted(rows, key=lambda x: (x["key"] or "", x["src"], x["dst"] or "", x["sig"] or ""))


def check_topology(model, states, rows, init, problems):
    names = {sid(n): n for n in states}
    if init != "S1" and sid(init or "") != "S1":
        problems.append("the initial state is %r, not S1" % init)
    if set(names) != set(model.state_order):
        problems.append("states: chart %s, book %s" % (sorted(names), sorted(model.state_order)))
    for s, full in names.items():
        book = model.state_names.get(s)
        if book and re.sub(r"[^a-z0-9]", "", full.split("_", 1)[1].lower()) != re.sub(r"[^a-z0-9]", "", book[0].lower()):
            problems.append("state %s is named %s in the chart, %r in the book" % (s, full, book[0]))
    got = []
    for r in rows:
        if r["key"] is None:
            continue
        got.append(dict(key=r["key"], src=sid(r["src"]), dst=sid(r["dst"]) if r["dst"] else None, sig=r["sig"],
                        kind=r["kind"], guarded=bool(r["guard_fn"]), line=r["line"]))
    exp = expected_rows(model)
    pool = list(got)
    for e in exp:
        hit = [g for g in pool if (g["key"], g["src"], g["sig"]) == (e["key"], e["src"], e["sig"])]
        if not hit:
            problems.append("row %s from %s (%s) is in the book tables and not in the chart" % (e["key"], e["src"], e["sig"] or "entry"))
            continue
        g = hit[0]
        pool.remove(g)
        if g["dst"] != e["dst"] or g["kind"] != e["kind"]:
            problems.append("row %s from %s: the book goes to %s (%s), the chart line %d goes to %s (%s)" % (
                e["key"], e["src"], e["dst"] or "no state change", e["kind"], g["line"], g["dst"] or "no state change", g["kind"]))
        if g["guarded"] != e["guarded"]:
            problems.append("row %s from %s: the book %s, the chart line %d %s" % (
                e["key"], e["src"], "has a condition" if e["guarded"] else "has no condition", g["line"],
                "has a guard hook" if g["guarded"] else "has no guard hook"))
    for g in pool:
        problems.append("chart line %d (%s from %s, %s) has no row in the book tables or the project rows" % (g["line"], g["key"], g["src"], g["sig"] or "entry"))
    return len(got)


def cells_of(model, r):
    """Texts a guard tag may quote: whole substrings of these."""
    out = []
    if r.project:
        pr = model.project_rows[r.key]
        out += [pr["cond"], pr["event"], pr["frm"]]
    else:
        b = r.book
        out += [bm.norm(b["event"]), bm.norm(b["frm"]), bm.norm(b["to"])]
        out += [x["text"] for x in model.readings if r.key in x["rows"]]
    out += [c["value"] for c in model.choices if c["kind"] == "add condition" and c["row"] == r.key]
    out += [c[2] for c in model.citations if c[1] == r.key]
    return [bm.norm(x) for x in out]


def check_tags(model, hooks, rows, problems):
    called = {}
    for r in rows:
        if r["key"] is None:
            continue
        if r["guard_fn"]:
            called.setdefault(r["guard_fn"], "guard")
        for a in r["effect_fns"]:
            called.setdefault(a, "action")
        if r["entry_fn"]:
            called.setdefault(r["entry_fn"], "entry")
    for h in sorted(called):
        if h not in hooks:
            problems.append("hook %s is called by the chart and has no definition" % h)
    for h in sorted(set(hooks) - set(called) - {"set_qactive"}):
        problems.append("hook %s is defined (%s:%d) and the chart does not call it" % (h, hooks[h]["file"], hooks[h]["line"]))
    quoted = {}  # key -> {"guard": [pieces], "action": [pieces], "rulings": set, "tags": [...]}
    cited = {}   # ruling id -> set of rows
    for h, kind in sorted(called.items()):
        rec = hooks.get(h)
        if rec is None:
            continue
        key = hook_key(h)
        where = "%s:%d hook %s" % (rec["file"], rec["line"], h)
        if rec["tag"] is None:
            problems.append("%s has no tag (// %s: <book text>)" % (where, key))
            continue
        t = rec["tag"]
        if t["key"] != key:
            problems.append("%s: tag says %s, the hook name says %s" % (where, t["key"], key))
            continue
        if not t["pieces"]:
            problems.append("%s: the tag has no text" % where)
        if (kind == "guard") != (rec["ret"] == "bool"):
            problems.append("%s: guard hooks return bool and action hooks return void" % where)
        row = model.row_by_key.get(key)
        if row is None:
            problems.append("%s: no book row or project row %s" % (where, key))
            continue
        q = quoted.setdefault(key, dict(guard=[], action=[], tags=[]))
        q["tags"].append(t)
        cells = cells_of(model, row)
        comments = [p for p, _ in row.comment_pieces]
        for p in t["pieces"]:
            if kind == "guard":
                if not any(p in c for c in cells):
                    problems.append("%s: tag text %r is not word for word in the book row %s (event, start cell, reading or ruling)" % (where, p, key))
                q["guard"].append(p)
            else:
                cond_ok = kind == "entry" and any(p in c for c in cells[:3])
                if p in row.required or p in comments or cond_ok or (p == BLANK and not row.required) or \
                        any(p == c[2] for c in model.citations if c[1] == key):
                    q["action"].append(p)
                else:
                    problems.append("%s: tag text %r is not a printed effect of the book row %s (printed effects: %s)" % (
                        where, p, key, row.required or [BLANK]))
        for rid, why in t["rulings"]:
            rl = model.rulings.get(rid)
            if rl is None:
                problems.append("%s: ruling %s is not in project_rulings.md" % (where, rid))
            elif key not in rl["rows"]:
                problems.append("%s: ruling %s does not list row %s (it lists %s)" % (where, rid, key, rl["rows"]))
            elif not why:
                problems.append("%s: ruling %s needs a reason after the colon" % (where, rid))
            else:
                cited.setdefault(rid, set()).add(key)
    # coverage
    for r in model.rows:
        q = quoted.get(r.key, dict(guard=[], action=[], tags=[]))
        qg = " \u0001 ".join(q["guard"])
        if r.level == "entry":
            qg = " \u0001 ".join(q["guard"] + q["action"] + [p for t in q["tags"] for p in t["pieces"]])
        for a in r.cond:
            if not any(s in qg for s in a.srcs):
                problems.append("row %s: the condition %s (book: %s) is not quoted by any guard tag" % (
                    r.key, a.text(), " / ".join(sorted(set(a.srcs)))))
        have = set(q["action"])
        for p in r.required:
            if p not in have:
                problems.append("row %s: the printed effect %r has no hook tag" % (r.key, p))
        if not r.required and r.level != "entry" and BLANK not in have and not r.cond:
            problems.append("row %s: the book has no effect and no condition; a hook tagged %r must carry its number" % (r.key, BLANK))
        tagged = {p for t in q["tags"] for p in t["pieces"]}
        for p, rul in r.comment_pieces:
            pass
    for rid, row, text in model.citations:
        # A cited assignment ('Set Y = 0', N2 on PA1, N9 on E83 and PA4) must also be a required effect of the row:
        # the citation alone lets the tag through, so without this a lost action row would go unseen by the oracle.
        r_cited = model.row_by_key.get(row)
        if text.startswith("Set ") and bm.piece_assign(text) and r_cited is not None and text not in r_cited.required:
            problems.append("ruling %s: row %s cites the assignment %r, but no action of the row carries it" % (rid, row, text))
        ok = False
        for t in quoted.get(row, dict(tags=[]))["tags"]:
            if text in t["pieces"] and any(x[0] == rid for x in t["rulings"]):
                ok = True
        if not ok:
            problems.append("ruling %s: row %s must quote %r in a tag that names the ruling" % (rid, row, text))
    unused = [rid for rid in model.rulings if rid not in model.used and rid not in cited]
    return cited, unused


def check_rulings_report(model, path, problems):
    rep = json.load(open(path, encoding="utf-8"))
    for rid, rl in model.rulings.items():
        if rl["kind"] == "behavior" and rep["cases"].get(rid, 0) == 0:
            problems.append("behavior ruling %s was exercised by no case of the table test" % rid)
    for rid in rep["cases"]:
        if rid not in model.rulings:
            problems.append("the report names ruling %s, which is not in project_rulings.md" % rid)


# ------------------------------------------------------------------------------------------------ outputs
def write_outputs(model, states, rows, init, out, chart_hash):
    os.makedirs(out, exist_ok=True)

    def w(name, text):
        with open(os.path.join(out, name), "w", newline="\n", encoding="utf-8") as f:
            f.write(text)

    names = {sid(n): n for n in states}
    jr = []
    for r in rows:
        jr.append(dict(line=r["line"], id="PA1" if r["key"].startswith("PA1") else r["key"], key=r["key"], kind=r["kind"],
                       src=sid(r["src"]), dst=sid(r["dst"]) if r["dst"] else None, src_n=r["src"], dst_n=r["dst"], sig=r["sig"],
                       guard_fn=r["guard_fn"], effect_fns=r["effect_fns"], entry_fn=r["entry_fn"]))
    w("rows.json", json.dumps(dict(chart=CHART_REL, chart_sha256=chart_hash, root=ROOT, init=init,
                                   states={n: "%s %s" % (sid(n), model.state_names[sid(n)][0]) for n in states}, rows=jr), indent=1) + "\n")
    banner = ("/* GENERATED FILE. DO NOT EDIT BY HAND.\n"
              " * Made by tools/stars_prox/prox_check.py from %s, the book tables and the project rulings\n"
              " * input chart sha256 %s\n"
              " * Regenerate: python tools/stars_prox/regenerate.py   Check: python tools/stars_prox/regenerate.py --check\n"
              " */\n" % (CHART_REL, chart_hash))
    gs = sorted({r["guard_fn"] for r in rows if r["guard_fn"]})
    ac = sorted({a for r in rows for a in r["effect_fns"]})
    en = sorted({r["entry_fn"] for r in rows if r["entry_fn"]})
    h = [banner, "#ifndef PROX_HOOKS_H_", "#define PROX_HOOKS_H_", "",
         "/* Every hook the generated code calls. ProxImpl.h (hand-written) defines struct ProxImpl and includes this file. */",
         "#include <stdbool.h>", "", "#ifdef __cplusplus", 'extern "C" {', "#endif", ""]
    h += ["bool ProxImpl_%s(ProxImpl *self);" % g for g in gs] + [""]
    h += ["void ProxImpl_%s(ProxImpl *self);" % a for a in ac] + [""]
    h += ["void ProxImpl_%s(ProxImpl *self);" % e for e in en]
    h += ["", "#ifdef __cplusplus", "}", "#endif", "", "#endif /* PROX_HOOKS_H_ */", ""]
    w("prox_hooks.h", "\n".join(h))
    pages = json.load(open(os.path.join(HERE, "state_pages.json")))["states"]
    tr = []
    for s in model.state_order:
        nm, tab, line = model.state_names[s]
        tr.append((s, "S", nm, tab, pages[s]["page"], "state name line %s" % line))
    seen = set()
    for r in model.rows:
        rid = "PA1" if r.key.startswith("PA1") else r.key
        if rid in seen:
            continue
        seen.add(rid)
        if r.project:
            pr = model.project_rows[r.key]
            tr.append((rid, "PA", "%s [%s]" % (pr["event"], pr["cond"]), "none (project addition, not a book row)", "n/a", model.rulings[pr["ruling"]]["source"]))
        else:
            b = r.book
            tr.append((rid, "E", bm.norm(b["event"]), "211.0-B-6 " + b["table"], b["page"], "file lines %s" % b["lines"]))
    for pc in ("PC1", "PC2"):
        tr.append((pc, "PC", model.rulings[pc]["text"], "none (project choice, not a book row)", "n/a", model.rulings[pc]["source"]))
    for rid, rl in model.rulings.items():
        if rid not in ("PA1", "PA2", "PA4", "PC1", "PC2"):
            tr.append((rid, "R", rl["text"], "project_rulings.md (%s)" % rl["kind"], "n/a", rl["source"]))

    def cs(x):
        return '"' + x.replace("\\", "\\\\").replace('"', '\\"') + '"'

    w("prox_trace.h", banner + "#ifndef PROX_TRACE_H_\n#define PROX_TRACE_H_\n\n"
      "#ifdef __cplusplus\nextern \"C\" {\n#endif\n\n"
      "/* One entry per S, E, PA, PC id of the chart and per ruling of project_rulings.md. what is the book's own wording of\n"
      " * the event (state name for S). book is the 211.0-B-6 table (or why there is none); page is the printed page; ref\n"
      " * is where to look (file lines of the book text, or the source of a project row or ruling). */\n"
      "typedef struct ProxTrace {\n    const char *id;\n    const char *kind;  /* S state, E book row, PA project addition, PC project choice, R ruling */\n"
      "    const char *what;\n    const char *book;\n    const char *page;\n    const char *ref;\n} ProxTrace;\n\n"
      "extern const ProxTrace kProxTrace[];\nextern const unsigned kProxTraceCount;\n\n"
      "#ifdef __cplusplus\n}\n#endif\n\n#endif /* PROX_TRACE_H_ */\n")
    c = [banner + '#include "prox_trace.h"\n', "const ProxTrace kProxTrace[] = {"]
    for t in tr:
        c.append("    {%s}," % ", ".join(cs(x) for x in t))
    c += ["};", "const unsigned kProxTraceCount = %d;" % len(tr), ""]
    w("prox_trace.c", "\n".join(c))
    return len(tr)


def run(chart=CHART, impl=IMPL, book=bm.BOOK_MD, rulings=None, out=None, report=None):
    problems = []
    model = bm.Model(book, rulings)
    states, rows, init = parse_chart(chart, problems)
    n = check_topology(model, states, rows, init, problems)
    hooks = parse_tags(impl, problems)
    cited, unused = check_tags(model, hooks, rows, problems)
    for rid in unused:
        problems.append("ruling %s is applied by nothing: no row of the model uses it and no tag cites it" % rid)
    if report:
        check_rulings_report(model, report, problems)
    info = dict(chart_lines=n, book_rows=len(model.book_order), hooks=len(hooks), rulings=len(model.rulings),
                tags=sum(1 for h in hooks.values() if h["tag"]))
    if out is not None and not problems:
        info["trace"] = write_outputs(model, states, rows, init, out, sha(chart))
    return problems, info


def main():
    sys.stdout.reconfigure(encoding="utf-8")  # problem text can hold U+2260; a cp1252 pipe (ctest) cannot print it
    ap = argparse.ArgumentParser()
    ap.add_argument("--chart", default=CHART)
    ap.add_argument("--impl", default=IMPL)
    ap.add_argument("--book", default=bm.BOOK_MD)
    ap.add_argument("--rulings", nargs="+", default=bm.RULINGS_MDS, help="the rulings file and its dated addenda, in order")
    ap.add_argument("--out")
    ap.add_argument("--rulings-report")
    a = ap.parse_args()
    problems, info = run(a.chart, a.impl, a.book, a.rulings, a.out, a.rulings_report)
    if problems:
        print("PROX CHECK FAILED (%d problems):\n  " % len(problems) + "\n  ".join(problems[:60]))
        return 1
    print("prox check ok: %(book_rows)d book rows and PA1, PA2, PA4 in %(chart_lines)d chart lines; %(tags)d tagged hooks; %(rulings)d rulings accounted for" % info)
    return 0


if __name__ == "__main__":
    sys.exit(main())