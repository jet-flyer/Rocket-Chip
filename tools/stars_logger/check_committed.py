#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Rocket Chip Project
"""Offline ctest check: committed logger_gen/ files match FlightLogger.plantuml and GENERATION_RECORD.json."""
import hashlib
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))


def sha(p):
    with open(os.path.join(REPO, p), "rb") as f:
        return hashlib.sha256(f.read().replace(b"\r\n", b"\n")).hexdigest()


def main():
    rec_file = os.path.join(HERE, "generated", "GENERATION_RECORD.json")
    rec = json.load(open(rec_file, encoding="utf-8"))
    bad = []
    chart = "tools/stars_logger/FlightLogger.plantuml"
    chart_hash = sha(chart)
    if rec["inputs"].get(chart) != chart_hash:
        bad.append("chart changed since record: " + chart)
    for f, h in rec["outputs"].items():
        if sha(f) != h:
            bad.append("generated file differs from record: " + f)
        txt = open(os.path.join(REPO, f), encoding="utf-8").read()
        if f.endswith((".c", ".h")) and chart_hash not in txt:
            bad.append("banner missing chart hash: " + f)
    for f, h in rec["tools"].items():
        if sha("tools/stars_logger/" + f) != h:
            bad.append("tool file changed since record: " + f)
    for f, h in rec["patches"].items():
        if sha("tools/stars_prox/" + f) != h:
            bad.append("patch changed since record: " + f)
    if bad:
        print("LOGGER GENERATED-FILE CHECK FAILED:\n  " + "\n  ".join(bad))
        return 1
    print("logger generated-file check ok: %d outputs, %d tool files, %d patches" % (
        len(rec["outputs"]), len(rec["tools"]), len(rec["patches"])))
    return 0


if __name__ == "__main__":
    sys.exit(main())
