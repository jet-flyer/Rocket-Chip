#!/usr/bin/env python3
"""Evidence for docs/tools/STARS_CODEGEN_APPROACH.md, section 'Upstream STARS issues', problem 1 (false guard).
Not part of the regenerate path and not a ctest. Run it by hand; it needs git, a C compiler (cc, gcc or clang) and network.

  python tools/stars_prox/evidence/false_guard_experiment.py [--work DIR]

It builds the table test (test/stars_prox/test_prox_table.c, 82,944 cases) three times, from the same chart:
  A  pristine STARS at the pin (no patch)                      -> expected: generated C does not compile (duplicate case labels)
  B  patches 01+02 with ONE line changed so that a false guard  -> expected: compiles, 144 cases and 768 return-class checks fail
     still returns Q_HANDLED (the upstream behavior)
  C  patches 01+02+03 (what the repo uses)                      -> expected: 0 mismatches
Variant B changes only the choice of return value in qfcoder.printStateTransition. Grouping the rows that share a trigger
(patch 01) and the guarded-internal fix (patch 02) are needed to make B compile and to keep E62 and PA2 from both running.
Exit status 0 only if A, B and C behave as expected."""
import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SP = os.path.abspath(os.path.join(HERE, ".."))
REPO = os.path.abspath(os.path.join(SP, "..", ".."))
sys.path.insert(0, SP)
import regenerate as rg  # noqa: E402


def sh(cmd, cwd=None, ok=True):
    p = subprocess.run(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if ok and p.returncode != 0:
        sys.stderr.write(p.stdout)
        raise SystemExit("failed: " + " ".join(cmd))
    return p


def clone(work, name, pin, patches):
    d = os.path.join(work, name)
    shutil.rmtree(d, ignore_errors=True)
    sh(["git", "-c", "core.autocrlf=false", "clone", "--quiet", pin["url"], d])
    sh(["git", "-c", "core.autocrlf=false", "checkout", "--quiet", pin["commit"]], cwd=d)
    for p in patches:
        sh(["git", "-c", "core.autocrlf=false", "apply", "--whitespace=nowarn", os.path.join(SP, "patches", p)], cwd=d)
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--work", default=os.path.join(tempfile.gettempdir(), "stars_prox_evidence"))
    a = ap.parse_args()
    cc = shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
    if not cc:
        raise SystemExit("no C compiler found")
    pin = rg.pins()
    os.makedirs(a.work, exist_ok=True)
    py, _ = rg.setup_tools(a.work, pin)  # venv with the hashed requirements (also makes the patched clone, unused here)
    P1, P2, P3 = (os.path.basename(x) for x in rg.PATCHES)
    trees = {"A_pristine": clone(a.work, "A", pin, []),
             "B_upstream_false_guard": clone(a.work, "B", pin, [P1, P2]),
             "C_repo": clone(a.work, "C", pin, [P1, P2, P3])}
    f = os.path.join(trees["B_upstream_false_guard"], "autocoder", "qf_backend", "qfcoder.py")
    s = open(f, encoding="utf-8").read()
    line = '    handled = "Q_HANDLED" if alwaysHandles else "Q_UNHANDLED"\n'
    if line not in s:
        raise SystemExit("experiment B: expected line not found in patched qfcoder.py")
    open(f, "w", encoding="utf-8", newline="\n").write(
        s.replace(line, '    handled = "Q_HANDLED"  # EXPERIMENT: upstream false-guard behavior kept\n'))

    gen = os.path.join(a.work, "chart")
    shutil.rmtree(gen, ignore_errors=True)
    rg.run([py, os.path.join(SP, "convert.py"), os.path.join(REPO, rg.CHART), os.path.join(REPO, rg.BOOK),
            os.path.join(SP, "state_pages.json"), gen])
    h = os.path.join(a.work, "harness")
    shutil.rmtree(h, ignore_errors=True)
    rg.run([py, os.path.join(SP, "harness", "gen_harness.py"), os.path.join(gen, "rows.json"), h])
    qep = os.path.join(REPO, "lib", "qep")
    compat = os.path.join(REPO, "src", "starcom_adapt", "prox", "compat")
    test = os.path.join(REPO, "test", "stars_prox", "test_prox_table.c")
    results = {}
    for name, tree in trees.items():
        out = os.path.join(a.work, "out_" + name)
        shutil.rmtree(out, ignore_errors=True)
        os.makedirs(out)
        shutil.copy(os.path.join(gen, "Prox.plantuml"), out)
        sh([py, os.path.join(tree, "autocoder", "Stars.py"), "-backend", "qf", "-noImpl", "-model", "Prox.plantuml"], cwd=out)
        exe = os.path.join(out, "t.exe" if os.name == "nt" else "t")
        c = sh([cc, "-std=c11", "-O1", "-w", "-DROCKETCHIP_HOST_TEST=1", "-I" + compat, "-I" + out, "-I" + h, "-I" + qep,
                test, os.path.join(h, "prox_impl.c"), os.path.join(out, "Prox.c"),
                os.path.join(qep, "qep_hsm.c"), os.path.join(qep, "qf_qact.c"), os.path.join(qep, "qp_app.c"), "-o", exe], ok=False)
        if c.returncode != 0:
            dup = len(re.findall(r"duplicate case value", c.stdout))
            results[name] = ("does not compile: %d duplicate case labels" % dup, dup > 0)
            continue
        r = sh([exe, "v"], ok=False)
        m = re.search(r"mismatching cases=(\d+).*return class mismatches=(\d+)", r.stdout)
        run_n = re.search(r"cases run=(\d+)", r.stdout)
        mism, ret = int(m.group(1)), int(m.group(2))
        results[name] = ("%s cases run, %d mismatching cases, %d return-class mismatches" % (run_n.group(1), mism, ret),
                         (mism, ret))
        if name.startswith("B"):
            for l in r.stdout.splitlines()[:3]:
                print("   ", l[:300])
    for k, v in results.items():
        print("%-26s %s" % (k, v[0]))
    ok = (results["A_pristine"][1] is True and results["B_upstream_false_guard"][1] == (144, 768)
          and results["C_repo"][1] == (0, 0))
    print("EXPERIMENT AS EXPECTED" if ok else "EXPERIMENT RESULT DIFFERS FROM THE RECORDED ONE (see docs)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
