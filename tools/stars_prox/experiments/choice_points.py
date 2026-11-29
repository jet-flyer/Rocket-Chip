#!/usr/bin/env python3
"""EXPERIMENT (not a ctest, not part of regenerate): can STARS choice pseudostates replace our patches?  Nathan asked
2026-11-28 whether the verification was fair: pristine STARS gives duplicate `case` labels because a state has several
guarded transitions on one event, and STARS's QP backend supports guards through choice points (qfcoder.py printTransition,
lines 96-128: one choice node = ONE guarded branch plus an optional else).

Test-only variants of the production chart (tools/stars_prox/ProxHalfDuplex.plantuml, which is NOT changed):
  V1 literal   every (state, event) group of two or more rows becomes one choice chain in the STARS idiom
               (state --> c1 : EV ; c1 --> target : [g()] / actions ; c1 --> c2 ; c2 --> ...). Rows stay where they are, so a
               root row is still reached by bubbling. An internal row has no choice idiom: it becomes a branch back to its own
               state (an external self-transition).
  V2 inlined   as V1, but the root rows of LOCAL_COMM_CHANGE and RECEIVE_LNMD are copied to the end of the chain of every leaf,
               so nothing depends on bubbling to the root (the most generous reading of the idiom).
Each variant goes through PRISTINE STARS at the pin (no patch) and through the repository's patched STARS (01+02+03), is
compiled with the table test, and is compared with the book oracle (79,488 cases). parseAll (patch 03) is tried only
if the pristine parser needs it; the result says so.

  python tools/stars_prox/experiments/choice_points.py [--work DIR] [--keep-variants DIR]
Needs git, a C compiler and network (the hashed venv comes from regenerate.setup_tools)."""
import argparse
import os
import re
import shutil
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SP = os.path.abspath(os.path.join(HERE, ".."))
REPO = os.path.abspath(os.path.join(SP, "..", ".."))
sys.path.insert(0, SP)
sys.path.insert(0, os.path.join(SP, "evidence"))
import regenerate as rg  # noqa: E402
import false_guard_experiment as fg  # noqa: E402

ROW = re.compile(r"^    (\w+) --> (\w+) : (\w+)\s+(?:\[(\w+)\(\)\])?\s*(?:/ (.*))?$")
INT = re.compile(r"^    (?:    )?(\w+) : Internal: (\w+)\s*(?:\[(\w+)\(\)\])?\s*(?:/ (.*))?$")
ROOT = "HalfDuplex"
INLINE_TRIGGERS = ("LOCAL_COMM_CHANGE", "RECEIVE_LNMD")


def parse(chart):
    """-> (lines, rows). A row = dict(src, trig, guard, acts, target or None, idx of its line)."""
    lines = chart.read().split("\n") if hasattr(chart, "read") else open(chart, encoding="utf-8").read().split("\n")
    rows = []
    for i, l in enumerate(lines):
        m = INT.match(l)
        if m and m.group(2) != "Entry" and ": Entry:" not in l:
            rows.append(dict(src=m.group(1), trig=m.group(2), guard=m.group(3), acts=m.group(4), target=None, idx=i))
            continue
        m = ROW.match(l)
        if m:
            rows.append(dict(src=m.group(1), trig=m.group(3), guard=m.group(4), acts=m.group(5), target=m.group(2), idx=i))
    return lines, rows


def states_of(lines):
    return [m.group(1) for l in lines for m in [re.match(r"^    state (\w+) \{", l)] if m]


def chain(c, src, trig, rows, out_decl, out_lines):
    """One choice chain for rows (in order). Internal rows branch back to their own state."""
    out_lines.append("    %s --> %s_0 : %s" % (src, c, trig))
    for k, r in enumerate(rows):
        out_decl.append("        state %s_%d <<choice>>" % (c, k))
        tgt = r["target"] or src
        g = "[%s()] " % r["guard"] if r["guard"] else ""
        label = (g + ("/ " + r["acts"] if r["acts"] else "")).strip()
        out_lines.append("    %s_%d --> %s%s" % (c, k, tgt, (" : " + label) if label else ""))
        if k + 1 < len(rows):
            out_lines.append("    %s_%d --> %s_%d" % (c, k, c, k + 1))  # the else branch: no label (an empty '/' is a parse error)


def variant(chart_path, inline):
    lines, rows = parse(chart_path)
    leaves = states_of(lines)
    leaf_set = set(leaves)
    groups = {}
    for r in rows:
        groups.setdefault((r["src"], r["trig"]), []).append(r)
    drop, decl, new = set(), [], []
    n = 0
    if inline:
        for trig in INLINE_TRIGGERS:
            rootrows = groups.get((ROOT, trig), [])
            for r in rootrows:
                drop.add(r["idx"])
            for L in leaves:
                mine = groups.get((L, trig), [])
                for r in mine:
                    drop.add(r["idx"])
                seq = list(mine) + [dict(r, src=L) for r in rootrows]
                if seq:
                    chain("c%d" % n, L, trig, seq, decl, new)
                    n += 1
            groups.pop((ROOT, trig), None)
            for L in leaves:
                groups.pop((L, trig), None)
    for (src, trig), rs in groups.items():
        if len(rs) >= 2:
            for r in rs:
                drop.add(r["idx"])
            chain("c%d" % n, src, trig, rs, decl, new)
            n += 1
    out = []
    for i, l in enumerate(lines):
        if i in drop:
            continue
        if l == "}" and not any(x == "}" for x in out[-1:]) and out and i == max(j for j, x in enumerate(lines) if x == "}"):
            out += decl + new  # inside the HalfDuplex block, before its closing brace
        out.append(l)
    return "\n".join(out), n


def lengths(path):
    """-> (function count, [(length, name)] longest first). The length is lizard's: first line to closing brace, inclusive.
    STARS output has one function per block: a line at column 0 that ends in '{' opens it, a lone '}' closes it."""
    out, start, name = [], None, None
    for n, line in enumerate(open(path, encoding="utf-8").read().split("\n"), 1):
        line = line.rstrip("\r")
        if start is None:
            if re.match(r"^[A-Za-z_][^;]*\)\s*\{\s*$", line):
                start, name = n, re.search(r"([A-Za-z_]\w*)\s*\(", line).group(1)
        elif line == "}":
            out.append((n - start + 1, name))
            start = None
    return len(out), sorted(out, reverse=True)


def length_note(path):
    n, fl = lengths(path)
    over = ["%s %d" % (name.replace("Prox_HalfDuplex_", "").replace("Prox_", ""), l) for l, name in fl if l > 60]
    return "%d functions, longest %d lines, %d over 60%s" % (n, fl[0][0], len(over), (": " + ", ".join(over)) if over else "")


def build_and_run(work, py, cc, tree, chart_text, tag, h):
    out = os.path.join(work, "out_" + tag)
    rg.rmtree(out)
    os.makedirs(out)
    open(os.path.join(out, "Prox.plantuml"), "w", encoding="utf-8", newline="\n").write(chart_text)
    r = fg.sh([py, os.path.join(tree, "autocoder", "Stars.py"), "-backend", "qf", "-noImpl", "-model", "Prox.plantuml"], cwd=out, ok=False)
    if r.returncode != 0 or not os.path.exists(os.path.join(out, "Prox.c")):
        return "STARS did not generate: " + " ".join(r.stdout.strip().splitlines()[-2:])[:300], None
    qep = os.path.join(REPO, "lib", "qep")
    compat = os.path.join(REPO, "src", "starcom_adapt", "prox", "compat")
    test = os.path.join(REPO, "test", "stars_prox", "test_prox_table.c")
    exe = os.path.join(out, "t.exe" if os.name == "nt" else "t")
    c = fg.sh([cc, "-std=c11", "-O1", "-w", "-DROCKETCHIP_HOST_TEST=1", "-I" + compat, "-I" + out, "-I" + h, "-I" + qep,
               test, os.path.join(h, "prox_impl.c"), os.path.join(out, "Prox.c"),
               os.path.join(qep, "qep_hsm.c"), os.path.join(qep, "qf_qact.c"), os.path.join(qep, "qp_app.c"), "-o", exe], ok=False)
    if c.returncode != 0:
        dup = len(re.findall(r"duplicate case value", c.stdout))
        return "does not compile (%d duplicate case labels; %d error lines)" % (dup, len(re.findall(r"error", c.stdout))), None
    r = fg.sh([exe, "v"], ok=False)
    m = re.search(r"cases run=(\d+).*\n.*mismatching cases=(\d+)\s+\(state=(\d+), X/Y/NEED_PLCW=(\d+), hook log=(\d+)\)\s+leaf-handler return class mismatches=(\d+)", r.stdout)
    pairs = re.findall(r"BAD PAIR (\S+ \+ \S+) : (\d+) cases", r.stdout)
    if not m:
        return "compiled, output not understood: " + r.stdout[-200:], None
    cases, mism, st, xy, hk, ret = map(int, m.groups())
    s = "%d cases run, %d mismatching (state %d, X/Y/NEED_PLCW %d, effects %d), %d return-class mismatches" % (cases, mism, st, xy, hk, ret)
    return s, dict(mism=mism, ret=ret, pairs=pairs, out=r.stdout)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--work", default=os.path.join(tempfile.gettempdir(), "stars_prox_evidence"))
    ap.add_argument("--keep-variants")
    a = ap.parse_args()
    cc = shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
    if not cc:
        raise SystemExit("no C compiler found")
    pin = rg.pins()
    os.makedirs(a.work, exist_ok=True)
    py, _ = rg.setup_tools(a.work, pin)
    P1, P2, P3 = (os.path.basename(x) for x in rg.PATCHES)
    trees = {"pristine": fg.clone(a.work, "A", pin, []),
             "pristine+03(parseAll only)": fg.clone(a.work, "D", pin, [P3]),
             "repo patches 01+02+03": fg.clone(a.work, "C", pin, [P1, P2, P3])}
    h = os.path.join(a.work, "harness")
    rg.rmtree(h)
    rg.run([py, os.path.join(SP, "harness", "gen_harness.py"), h])
    chart = os.path.join(REPO, "tools", "stars_prox", "ProxHalfDuplex.plantuml")
    charts = {"production": open(chart, encoding="utf-8").read()}
    for name, inline in (("V1_literal", False), ("V2_inlined", True)):
        txt, n = variant(chart, inline)
        charts[name] = txt
        print("%s: %d choice chains, %d chart lines" % (name, n, txt.count("\n")))
        if a.keep_variants:
            os.makedirs(a.keep_variants, exist_ok=True)
            open(os.path.join(a.keep_variants, name + ".plantuml"), "w", encoding="utf-8", newline="\n").write(txt)
    for cname, txt in charts.items():
        for tname, tree in trees.items():
            tag = "%s_%s" % (cname, re.sub(r"\W", "", tname))
            res, info = build_and_run(a.work, py, cc, tree, txt, tag, h)
            print("%-12s %-28s %s" % (cname, tname, res))
            print("             generated Prox.c: " + length_note(os.path.join(a.work, "out_" + tag, "Prox.c")))
            if info and info["pairs"]:
                print("             bad pairs: " + "; ".join("%s (%s)" % p for p in info["pairs"][:8]))


if __name__ == "__main__":
    sys.exit(main())
