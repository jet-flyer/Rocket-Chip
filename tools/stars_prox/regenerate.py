#!/usr/bin/env python3
"""The one script that regenerates (or checks) the STARS state machine for the Prox half-duplex chart.

  python tools/stars_prox/regenerate.py           regenerate and write the committed files
  python tools/stars_prox/regenerate.py --check   regenerate into a scratch folder and diff against the committed files

Steps (see docs/tools/STARS_CODEGEN_APPROACH.md):
  1. venv from requirements.txt (pip --require-hashes), STARS cloned at the pinned commit (verified), both patches applied
  2. prox_check.py (every book row, its from/to/event, every hook tag against the book words; see its header): the hand-written chart
     tools/stars_prox/ProxHalfDuplex.plantuml + the hook tags + book_tables.md + project_rulings.md and its addendum -> rows.json, prox_hooks.h, prox_trace.h/.c
  3. STARS qf backend -> Prox.c, Prox.h, StatechartSignals.h (same for the order probe chart)
  4. row-count check against rows.json (silent truncation guard)
  5. banner with the input chart hash, LF line ends
  6. write GENERATION_RECORD.json (identity of the tool chain and hashes of the outputs)
STARS is fetched at tool time, not vendored (Apache-2.0 would allow vendoring; see STARS_PIN.txt)."""
import argparse
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
CHART = "tools/stars_prox/ProxHalfDuplex.plantuml"
BOOK = "tools/stars_prox/spec/book_tables.md"
RULINGS = "tools/stars_prox/spec/project_rulings.md"
RULINGS_ADDENDUM = "tools/stars_prox/spec/project_rulings_2026-11-28_duke_addendum.md"
RULINGS_HAILING = "tools/stars_prox/spec/project_rulings_2026-11-28_hailing_default.md"
RULINGS_TOKEN = "tools/stars_prox/spec/project_rulings_2026-11-28_token_pass_limit.md"
RULINGS_STEP3 = "tools/stars_prox/spec/project_rulings_2026-12-09_step3_reconnect.md"
OUT_TOOLS = "tools/stars_prox/generated"
OUT_SRC = "src/starcom_adapt/prox_gen"
OUT_PROBE = "test/stars_prox/gen"
PROBE_CHART = "tools/stars_prox/probes/order/Mach.plantuml"
PATCHES = ["patches/01-qf-guard-bubble.patch", "patches/02-qf-guarded-internal-handled.patch",
           "patches/03-uml-parse-all.patch"]
EXPECT_PYTHON = "3.13"


def rmtree(path):
    """shutil.rmtree that also removes read-only files (a git clone on Windows has them)."""
    def onerr(func, p, _exc):
        os.chmod(p, 0o700)
        func(p)
    shutil.rmtree(path, ignore_errors=False, onerror=onerr) if os.path.exists(path) else None


def sha(path):
    with open(path, "rb") as f:
        return hashlib.sha256(f.read().replace(b"\r\n", b"\n")).hexdigest()


def run(cmd, cwd=None, env=None):
    p = subprocess.run(cmd, cwd=cwd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if p.returncode != 0:
        sys.stderr.write(p.stdout)
        raise SystemExit("command failed (%d): %s" % (p.returncode, " ".join(cmd)))
    return p.stdout


def pins():
    d = {}
    for l in open(os.path.join(HERE, "STARS_PIN.txt"), encoding="utf-8"):
        if "=" in l and not l.startswith("#"):
            k, v = l.strip().split("=", 1)
            d[k.strip()] = v.strip()
    return d


def setup_tools(work, pin):
    venv = os.path.join(work, "venv")
    py = os.path.join(venv, "Scripts" if os.name == "nt" else "bin", "python")
    marker = os.path.join(venv, ".reqhash")
    want = sha(os.path.join(HERE, "requirements.txt"))
    if not (os.path.exists(py) and os.path.exists(marker) and open(marker).read() == want):
        rmtree(venv)
        run([sys.executable, "-m", "venv", venv])
        run([py, "-m", "pip", "install", "--quiet", "--require-hashes", "--no-deps", "-r", os.path.join(HERE, "requirements.txt")])
        open(marker, "w").write(want)
    stars = os.path.join(work, "STARS")
    rmtree(stars)
    run(["git", "-c", "core.autocrlf=false", "clone", "--quiet", pin["url"], stars])
    run(["git", "-c", "core.autocrlf=false", "checkout", "--quiet", pin["commit"]], cwd=stars)
    head = run(["git", "rev-parse", "HEAD"], cwd=stars).strip()
    if head != pin["commit"]:
        raise SystemExit("STARS commit is %s, pin is %s" % (head, pin["commit"]))
    for p in PATCHES:
        run(["git", "-c", "core.autocrlf=false", "apply", "--whitespace=nowarn", os.path.join(HERE, p)], cwd=stars)
    return py, stars


def run_stars(py, stars, model, outdir):
    os.makedirs(outdir, exist_ok=True)
    shutil.copy(model, outdir)
    run([py, os.path.join(stars, "autocoder", "Stars.py"), "-backend", "qf", "-noImpl", "-model", os.path.basename(model)], cwd=outdir)


def normalise(text, banner_text):
    t = text.replace("\r\n", "\n")
    return banner_text + t.lstrip("\n")


def check_counts(gen, rows_json):
    """Silent-truncation guard: the generated code must contain exactly the hook calls, signals, states and
    transitions that rows.json (made from the chart by prox_check.py) says it should."""
    d = json.load(open(rows_json))
    rows = d["rows"]
    c = open(os.path.join(gen, "Prox.c"), encoding="utf-8").read()
    h = open(os.path.join(gen, "Prox.h"), encoding="utf-8").read()
    s = open(os.path.join(gen, "StatechartSignals.h"), encoding="utf-8").read()
    problems = []
    want_hooks = []
    for r in rows:
        if r["kind"] == "entry":  # STARS Entry: carries one hook; guard and effects live inside it
            want_hooks.append(r["entry_fn"])
            continue
        if r["guard_fn"]:
            want_hooks.append(r["guard_fn"])
        want_hooks += r["effect_fns"]
    got_hooks = re.findall(r"ProxImpl_(\w+)\(me->impl\)", c)
    got_hooks = [x for x in got_hooks if x != "set_qactive"]
    if sorted(want_hooks) != sorted(got_hooks):
        a, b = set(want_hooks), set(got_hooks)
        problems.append("hook call sites: chart %d, generated %d; missing %s; extra %s" % (
            len(want_hooks), len(got_hooks), sorted(a - b)[:5], sorted(b - a)[:5]))
    want_sigs = sorted({r["sig"].upper() + "_SIG" for r in rows if r["sig"]})
    got_sigs = sorted(x for x in re.findall(r"^\s+([A-Z0-9_]+_SIG),", s, re.M))
    if want_sigs != got_sigs:
        problems.append("signals: chart %d, generated %d" % (len(want_sigs), len(got_sigs)))
    want_states = ["PROX_HALFDUPLEX"] + ["PROX_HALFDUPLEX_" + n.upper() for n in d["states"]]
    got_states = [x for x in re.findall(r"^\s+(PROX_HALFDUPLEX\w*),", h, re.M)]
    if want_states != got_states:
        problems.append("state enum: chart %d, generated %d" % (len(want_states), len(got_states)))
    pl = open(os.path.join(os.path.dirname(gen), "Prox.plantuml"), encoding="utf-8").read().split("\n")
    plant_rows = sum(1 for x in pl if re.search(r"-->.*:|: (Internal|Entry):", x) and "[*]" not in x)
    if plant_rows != len(rows):
        problems.append("the chart has %d row lines, the checker read %d rows" % (plant_rows, len(rows)))
    ext = sum(1 for r in rows if r["kind"] == "external")
    trans = len(re.findall(r"return Q_TRAN\(", c))
    if trans != ext + 2:  # + Prox_initial -> HalfDuplex, root Q_INIT -> S1
        problems.append("Q_TRAN count: chart %d external rows + 2 initial, generated %d" % (ext, trans))
    handlers = len(re.findall(r"^QState Prox_\w+ \(Prox \*me, QEvent \*e\) \{", c, re.M))
    if handlers != len(d["states"]) + 2:  # leaves + root + Prox_initial
        problems.append("handlers: expected %d, generated %d" % (len(d["states"]) + 2, handlers))
    if problems:
        raise SystemExit("ROW-COUNT CHECK FAILED (STARS dropped or added something):\n  " + "\n  ".join(problems))
    return dict(rows=len(rows), hook_call_sites=len(got_hooks), signals=len(got_sigs), states=len(got_states), q_tran=trans, handlers=handlers)


def parser_guard_selftest(py, stars, work):
    """Problem 3 guard: patch 03 (parseAll=True) must make STARS refuse a chart line it cannot parse. The two negative
    charts are the ones that pristine STARS accepted silently (it dropped the rest of the chart). The positive chart
    (a comment line) must still pass."""
    d = os.path.join(work, "parser_selftest")
    rmtree(d)
    os.makedirs(d)
    for f in sorted(os.listdir(os.path.join(HERE, "probes", "parser"))):
        shutil.copy(os.path.join(HERE, "probes", "parser", f), d)
        p = subprocess.run([py, os.path.join(stars, "autocoder", "Stars.py"), "-backend", "qf", "-noImpl", "-model", f],
                           cwd=d, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        refused = p.returncode != 0 and "Expected end of text" in p.stdout
        if f.startswith("neg_") and not refused:
            raise SystemExit("PARSER GUARD FAILED: STARS accepted %s (patch 03 not effective)" % f)
        if f.startswith("pos_") and p.returncode != 0:
            raise SystemExit("PARSER GUARD FAILED: STARS rejected %s" % f)
    return len(os.listdir(os.path.join(HERE, "probes", "parser")))


def collect(work, py, stars, pin):
    gen = os.path.join(work, "gen")
    rmtree(gen)
    os.makedirs(gen)
    print(run([sys.executable, os.path.join(HERE, "prox_check.py"), "--out", gen]).strip())
    chart_hash = sha(os.path.join(REPO, CHART))
    shutil.copy(os.path.join(REPO, CHART), os.path.join(gen, "Prox.plantuml"))  # STARS names its files after the model file
    run_stars(py, stars, os.path.join(gen, "Prox.plantuml"), os.path.join(gen, "stars"))
    counts = check_counts(os.path.join(gen, "stars"), os.path.join(gen, "rows.json"))
    b = ("/* GENERATED FILE. DO NOT EDIT BY HAND.\n"
         " * Made by STARS (qf backend, commit %s, patches 01 to 03 of tools/stars_prox) from\n"
         " * %s (hand-written; checked by tools/stars_prox/prox_check.py)\n"
         " * input chart sha256 %s\n"
         " * Regenerate: python tools/stars_prox/regenerate.py   Check: python tools/stars_prox/regenerate.py --check\n"
         " */\n" % (pin["commit"], CHART, chart_hash))
    out = {}
    for f in ("Prox.c", "Prox.h", "StatechartSignals.h"):
        out[OUT_SRC + "/" + f] = normalise(open(os.path.join(gen, "stars", f), encoding="utf-8").read(), b)
    for f in ("prox_hooks.h", "prox_trace.h", "prox_trace.c"):
        out[OUT_SRC + "/" + f] = open(os.path.join(gen, f), encoding="utf-8", newline="").read()
    for f in ("rows.json",):
        out[OUT_TOOLS + "/" + f] = open(os.path.join(gen, f), encoding="utf-8", newline="").read()
    # order probe: a two-state chart with entry, exit and a transition action
    pg = os.path.join(work, "probe")
    rmtree(pg)
    run_stars(py, stars, os.path.join(HERE, "probes", "order", "Mach.plantuml"), pg)
    pb = ("/* GENERATED FILE. DO NOT EDIT BY HAND.\n * Order probe: STARS output for tools/stars_prox/probes/order/Mach.plantuml\n"
          " * (STARS commit %s, patches 01 to 03). Regenerate: python tools/stars_prox/regenerate.py */\n" % pin["commit"])
    for f in ("Mach.c", "Mach.h", "StatechartSignals.h"):
        out[OUT_PROBE + "/" + f] = normalise(open(os.path.join(pg, f), encoding="utf-8").read(), pb)
    return out, counts


def record(out, counts, pin, py):
    ver = run([py, "--version"]).strip()
    freeze = run([py, "-m", "pip", "freeze"]).replace("\r\n", "\n")
    r = dict(
        stars=dict(url=pin["url"], commit=pin["commit"], license="Apache-2.0", used="fetched at tool time"),
        patches={p: sha(os.path.join(HERE, p)) for p in PATCHES},
        tools={f: sha(os.path.join(HERE, f)) for f in ("prox_check.py", "book_model.py", "regenerate.py", "requirements.txt", "STARS_PIN.txt",
                                                       "state_pages.json", "probes/order/Mach.plantuml",
                                                       "probes/parser/neg_note_block.plantuml", "probes/parser/neg_typo_line.plantuml", "probes/parser/pos_comment.plantuml",
                                                       "harness/gen_harness.py", "harness/mutate_prox.py", "make_pins.py", "test_prox_check.py",
                                                       "evidence/false_guard_experiment.py")},
        python=ver,
        pip_freeze_sha256=hashlib.sha256(freeze.encode()).hexdigest(),
        inputs={CHART: sha(os.path.join(REPO, CHART)), BOOK: sha(os.path.join(REPO, BOOK)), RULINGS: sha(os.path.join(REPO, RULINGS)),
                RULINGS_ADDENDUM: sha(os.path.join(REPO, RULINGS_ADDENDUM)), RULINGS_HAILING: sha(os.path.join(REPO, RULINGS_HAILING)),
                RULINGS_TOKEN: sha(os.path.join(REPO, RULINGS_TOKEN)), RULINGS_STEP3: sha(os.path.join(REPO, RULINGS_STEP3))},
        counts=counts,
        outputs={k: hashlib.sha256(v.encode("utf-8")).hexdigest() for k, v in sorted(out.items())},
    )
    return json.dumps(r, indent=1) + "\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="diff against the committed files, write nothing")
    ap.add_argument("--work", default=os.path.join(tempfile.gettempdir(), "stars_prox_work"))
    a = ap.parse_args()
    pin = pins()
    os.makedirs(a.work, exist_ok=True)
    py, stars = setup_tools(a.work, pin)
    n = parser_guard_selftest(py, stars, a.work)
    print("parser guard self-test: %d probe charts behaved as required" % n)
    out, counts = collect(a.work, py, stars, pin)
    rec = record(out, counts, pin, py)
    if not sys.version.startswith(EXPECT_PYTHON):
        print("note: python %s (record was made with %s.x); outputs are compared, not the python version" % (sys.version.split()[0], EXPECT_PYTHON))
    rec_path = OUT_TOOLS + "/GENERATION_RECORD.json"
    bad = []
    for rel, text in list(out.items()) + [(rec_path, rec)]:
        p = os.path.join(REPO, rel)
        if a.check:
            have = open(p, encoding="utf-8", newline="").read().replace("\r\n", "\n") if os.path.exists(p) else None
            if rel == rec_path and have is not None:  # the python version line is informational
                strip = lambda t: re.sub(r'"python": "[^"]*",\n', "", t)
                have, text = strip(have), strip(text)
            if have != text:
                bad.append(rel)
        else:
            os.makedirs(os.path.dirname(p), exist_ok=True)
            with open(p, "w", encoding="utf-8", newline="\n") as f:
                f.write(text)
    if a.check:
        if bad:
            print("CHECK FAILED. Regeneration differs from the committed files:\n  " + "\n  ".join(bad))
            return 1
        print("check ok: %d generated files and the record match a fresh regeneration; counts %s" % (len(out), counts))
        return 0
    print("wrote %d generated files + %s; counts %s" % (len(out), rec_path, counts))
    return 0


if __name__ == "__main__":
    sys.exit(main())
