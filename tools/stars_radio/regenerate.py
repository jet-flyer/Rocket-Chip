#!/usr/bin/env python3
"""Regenerate (or verify) the STARS state machine for the AO_Radio transceiver HSM.

  python tools/stars_radio/regenerate.py           regenerate committed files
  python tools/stars_radio/regenerate.py --check   diff fresh generation vs committed
"""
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
PROX_TOOLS = os.path.join(REPO, "tools", "stars_prox")
CHART = "tools/stars_radio/RadioTransceiver.plantuml"
OUT_TOOLS = "tools/stars_radio/generated"
OUT_SRC = "src/active_objects/radio_gen"
PATCHES = [
    "patches/01-qf-guard-bubble.patch",
    "patches/02-qf-guarded-internal-handled.patch",
    "patches/03-uml-parse-all.patch",
]
EXPECT_PYTHON = "3.13"

EXPECTED_STATES = ["Off", "RxListening", "TxCarrierOnly", "TxModulated", "Retune"]
EXPECTED_SIGNALS = [
    "EV_CONFIG_REQ",
    "EV_CONTROLS",
    "EV_RETUNE_DONE",
    "EV_TICK",
    "EV_TX_REQ",
]
EXPECTED_HOOKS = [
    "on_enter_off",
    "on_enter_rx",
    "on_exit_rx",
    "on_enter_tx_carrier",
    "on_exit_tx_carrier",
    "on_enter_tx_mod",
    "on_exit_tx_mod",
    "on_enter_retune",
    "guard_initialized",
    "guard_can_start_tx",
    "guard_want_retune",
    "guard_want_tx_carrier",
    "guard_want_rx",
    "guard_want_off",
    "guard_has_held_tx_ready",
    "guard_rx_tick_started_tx",
    "guard_want_tx_mod_start",
    "guard_tx_hard_fault",
    "guard_tx_done_need_retune",
    "guard_tx_done_want_carrier",
    "guard_tx_done_want_rx",
    "guard_tx_done_want_off",
    "act_hold_tx",
    "act_start_tx",
    "act_start_held_tx",
    "act_start_tx_from_carrier",
    "act_handle_tx_fault",
]


def rmtree(path):
    def onerr(func, p, _exc):
        os.chmod(p, 0o700)
        func(p)
    if os.path.exists(path):
        shutil.rmtree(path, ignore_errors=False, onerror=onerr)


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
    with open(os.path.join(PROX_TOOLS, "STARS_PIN.txt"), encoding="utf-8") as f:
        for line in f:
            if "=" in line and not line.startswith("#"):
                k, v = line.strip().split("=", 1)
                d[k.strip()] = v.strip()
    return d


def setup_tools(work, pin):
    venv = os.path.join(work, "venv")
    py = os.path.join(venv, "Scripts" if os.name == "nt" else "bin", "python")
    marker = os.path.join(venv, ".reqhash")
    req_path = os.path.join(PROX_TOOLS, "requirements.txt")
    want = sha(req_path)
    stars = os.path.join(work, "STARS")
    if os.path.exists(py) and os.path.exists(marker) and open(marker).read() == want and os.path.isdir(stars):
        head = run(["git", "rev-parse", "HEAD"], cwd=stars).strip()
        if head == pin["commit"]:
            return py, stars
    rmtree(venv)
    run([sys.executable, "-m", "venv", venv])
    run([py, "-m", "pip", "install", "--quiet", "--require-hashes", "--no-deps", "-r", req_path])
    open(marker, "w").write(want)
    rmtree(stars)
    run(["git", "-c", "core.autocrlf=false", "clone", "--quiet", pin["url"], stars])
    run(["git", "-c", "core.autocrlf=false", "checkout", "--quiet", pin["commit"]], cwd=stars)
    head = run(["git", "rev-parse", "HEAD"], cwd=stars).strip()
    if head != pin["commit"]:
        raise SystemExit("STARS commit is %s, pin is %s" % (head, pin["commit"]))
    for p in PATCHES:
        run(["git", "-c", "core.autocrlf=false", "apply", "--whitespace=nowarn", os.path.join(PROX_TOOLS, p)], cwd=stars)
    return py, stars


def run_stars(py, stars, model, outdir):
    os.makedirs(outdir, exist_ok=True)
    shutil.copy(model, outdir)
    run([py, os.path.join(stars, "autocoder", "Stars.py"), "-backend", "qf", "-noImpl", "-model", os.path.basename(model)], cwd=outdir)


def normalise(text, banner_text):
    return banner_text + text.replace("\r\n", "\n").lstrip("\n")


def check_counts(gen, chart_path):
    c = open(os.path.join(gen, "RadioTransceiver.c"), encoding="utf-8").read()
    h = open(os.path.join(gen, "RadioTransceiver.h"), encoding="utf-8").read()
    s = open(os.path.join(gen, "StatechartSignals.h"), encoding="utf-8").read()
    pl = open(chart_path, encoding="utf-8").read().splitlines()
    problems = []

    plant_rows = sum(1 for x in pl if re.search(r"-->.*:|: (Internal|Entry):", x) and "[*]" not in x)
    ext_rows = sum(1 for x in pl if "-->" in x and "[*]" not in x)

    want_sigs = sorted(sig + "_SIG" for sig in EXPECTED_SIGNALS)
    got_sigs = sorted(x for x in re.findall(r"^\s+([A-Z0-9_]+_SIG),", s, re.M))
    if want_sigs != got_sigs:
        problems.append("signals mismatch: want %s, got %s" % (want_sigs, got_sigs))

    want_states = ["RADIOTRANSCEIVER_ACTIVE"] + ["RADIOTRANSCEIVER_ACTIVE_" + n.upper() for n in EXPECTED_STATES]
    got_states = [x for x in re.findall(r"^\s+(RADIOTRANSCEIVER_ACTIVE\w*),", h, re.M)]
    if want_states != got_states:
        problems.append("states mismatch: want %s, got %s" % (want_states, got_states))

    got_hooks = sorted(set(re.findall(r"RadioTransceiverImpl_(\w+)\(me->impl\)", c)) - {"set_qactive"})
    if sorted(EXPECTED_HOOKS) != got_hooks:
        problems.append("hooks mismatch: missing %s, extra %s" % (
            sorted(set(EXPECTED_HOOKS) - set(got_hooks)),
            sorted(set(got_hooks) - set(EXPECTED_HOOKS))))

    trans = len(re.findall(r"return Q_TRAN\(", c))
    if trans != ext_rows + 2:
        problems.append("Q_TRAN count: expected %d, got %d" % (ext_rows + 2, trans))

    handlers = len(re.findall(r"^QState RadioTransceiver_\w+ \(RadioTransceiver \*me, QEvent \*e\) \{", c, re.M))
    if handlers != len(EXPECTED_STATES) + 2:
        problems.append("handlers count: expected %d, got %d" % (len(EXPECTED_STATES) + 2, handlers))

    if problems:
        raise SystemExit("ROW-COUNT CHECK FAILED:\n  " + "\n  ".join(problems))
    return dict(
        plant_rows=plant_rows,
        external_rows=ext_rows,
        hooks=len(got_hooks),
        signals=len(got_sigs),
        states=len(got_states),
        q_tran=trans,
        handlers=handlers,
    )


def collect(work, py, stars, pin):
    gen = os.path.join(work, "radio_gen")
    rmtree(gen)
    os.makedirs(gen)
    chart_abs = os.path.join(REPO, CHART)
    chart_hash = sha(chart_abs)
    run_stars(py, stars, chart_abs, gen)
    counts = check_counts(gen, chart_abs)
    banner = (
        "/* GENERATED FILE. DO NOT EDIT BY HAND.\n"
        " * Made by STARS (qf backend, commit %s, patches 01 to 03 of tools/stars_prox) from\n"
        " * %s (hand-written)\n"
        " * input chart sha256 %s\n"
        " * Regenerate: python tools/stars_radio/regenerate.py   Check: python tools/stars_radio/regenerate.py --check\n"
        " */\n" % (pin["commit"], CHART, chart_hash)
    )
    out = {}
    for f in ("RadioTransceiver.c", "RadioTransceiver.h", "StatechartSignals.h"):
        out[OUT_SRC + "/" + f] = normalise(open(os.path.join(gen, f), encoding="utf-8").read(), banner)
    return out, counts


def build_record(out, counts, pin, py):
    ver = run([py, "--version"]).strip()
    freeze = run([py, "-m", "pip", "freeze"]).replace("\r\n", "\n")
    r = dict(
        stars=dict(url=pin["url"], commit=pin["commit"], license="Apache-2.0", used="fetched at tool time"),
        patches={p: sha(os.path.join(PROX_TOOLS, p)) for p in PATCHES},
        tools={f: sha(os.path.join(HERE, f)) for f in ("regenerate.py", "check_committed.py")},
        python=ver,
        pip_freeze_sha256=hashlib.sha256(freeze.encode()).hexdigest(),
        inputs={CHART: sha(os.path.join(REPO, CHART))},
        counts=counts,
        outputs={k: hashlib.sha256(v.encode("utf-8")).hexdigest() for k, v in sorted(out.items())},
    )
    return json.dumps(r, indent=1) + "\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="diff against committed files, write nothing")
    ap.add_argument("--work", default=os.path.join(tempfile.gettempdir(), "stars_prox_work"))
    a = ap.parse_args()
    pin = pins()
    os.makedirs(a.work, exist_ok=True)
    py, stars = setup_tools(a.work, pin)
    out, counts = collect(a.work, py, stars, pin)
    rec = build_record(out, counts, pin, py)
    rec_path = OUT_TOOLS + "/GENERATION_RECORD.json"
    bad = []
    for rel, text in list(out.items()) + [(rec_path, rec)]:
        p = os.path.join(REPO, rel)
        if a.check:
            have = open(p, encoding="utf-8", newline="").read().replace("\r\n", "\n") if os.path.exists(p) else None
            if rel == rec_path and have is not None:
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
            print("CHECK FAILED. Regeneration differs from committed:\n  " + "\n  ".join(bad))
            return 1
        print("check ok: %d generated files and record match fresh regeneration; counts %s" % (len(out), counts))
        return 0
    print("wrote %d generated files + %s; counts %s" % (len(out), rec_path, counts))
    return 0


if __name__ == "__main__":
    sys.exit(main())
