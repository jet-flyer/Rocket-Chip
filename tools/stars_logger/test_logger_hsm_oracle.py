#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Rocket Chip Project
"""Independent oracle & mutation tests for tools/stars_logger/FlightLogger.plantuml
and src/logging/logger_gen/FlightLogger.c (NPR 7150.2D SWE-146).
"""

from __future__ import annotations

from pathlib import Path
import re
import unittest

REPO_ROOT = Path(__file__).resolve().parents[2]
CHART = REPO_ROOT / "tools" / "stars_logger" / "FlightLogger.plantuml"
GEN_C = REPO_ROOT / "src" / "logging" / "logger_gen" / "FlightLogger.c"


def parse_chart_transitions(text: str) -> tuple[list[tuple[str, str, str, str]], list[tuple[str, str, str]]]:
    """Parse external (src, dst, ev, guard) and internal (state, ev, guard) rows."""
    ext: list[tuple[str, str, str, str]] = []
    internal: list[tuple[str, str, str]] = []
    ext_re = re.compile(
        r"^\s*([A-Za-z0-9_]+)\s*-->\s*([A-Za-z0-9_]+)\s*:\s*([A-Z0-9_]+)"
        r"(?:\s*\[([A-Za-z0-9_]+)\(\)\])?"
    )
    int_re = re.compile(
        r"^\s*([A-Za-z0-9_]+)\s*:\s*Internal:\s*([A-Z0-9_]+)"
        r"(?:\s*\[([A-Za-z0-9_]+)\(\)\])?"
    )
    for line in text.splitlines():
        m = ext_re.match(line)
        if m:
            ext.append((m.group(1), m.group(2), m.group(3), m.group(4) or ""))
            continue
        mi = int_re.match(line)
        if mi:
            internal.append((mi.group(1), mi.group(2), mi.group(3) or ""))
    return ext, internal


def verify_c_against_chart(c_text: str, chart_text: str) -> list[str]:
    """Independent check that every chart transition maps to the right Q_TRAN in C."""
    ext, internal = parse_chart_transitions(chart_text)
    errors: list[str] = []

    # Extract each state handler body from FlightLogger.c
    handlers: dict[str, str] = {}
    parts = re.split(r"(?=^QState FlightLogger_Active_\w+ \()", c_text, flags=re.M)
    for part in parts:
        m = re.match(r"^QState FlightLogger_Active_(\w+) \(", part)
        if m:
            handlers[m.group(1)] = part

    for src, dst, ev, guard in ext:
        body = handlers.get(src, "")
        if not body:
            errors.append(f"Missing handler for state {src}")
            continue
        sig = f"case {ev}_SIG:"
        if sig not in body:
            errors.append(f"State {src} missing {sig}")
            continue
        # Extract the switch case block up to next case/default
        case_start = body.index(sig)
        rest = body[case_start + len(sig):]
        next_case = re.search(r"^\s*(?:case |default:)", rest, flags=re.M)
        case_body = rest[:next_case.start()] if next_case else rest
        target_call = f"Q_TRAN(&FlightLogger_Active_{dst})"
        if target_call not in case_body:
            errors.append(f"State {src} on {ev} missing {target_call}")
        if guard and f"FlightLoggerImpl_{guard}(me->impl)" not in case_body:
            errors.append(f"State {src} on {ev} missing guard {guard}")

    for st, ev, guard in internal:
        body = handlers.get(st, "")
        if f"case {ev}_SIG:" not in body:
            errors.append(f"State {st} missing internal {ev}_SIG")
        if guard and f"FlightLoggerImpl_{guard}(me->impl)" not in body:
            errors.append(f"State {st} internal {ev} missing guard {guard}")

    # Safety invariant 1: EV_ERASE_REQ_SIG must ONLY appear in Idle handler
    for st, body in handlers.items():
        if st != "Idle" and "EV_ERASE_REQ_SIG" in body:
            errors.append(f"SAFETY VIOLATION: EV_ERASE_REQ_SIG handled in non-Idle state {st}")

    # Safety invariant 2: Full must NEVER transition directly to Logging or Armed
    full_body = handlers.get("Full", "")
    if "Q_TRAN(&FlightLogger_Active_Logging)" in full_body or "Q_TRAN(&FlightLogger_Active_Armed)" in full_body:
        errors.append("SAFETY VIOLATION: Full transitions directly to Armed/Logging")

    return errors


class TestLoggerHsmOracle(unittest.TestCase):
    def setUp(self) -> None:
        self.chart_text = CHART.read_text(encoding="utf-8")
        self.c_text = GEN_C.read_text(encoding="utf-8")

    def test_committed_c_matches_plantuml_and_safety_invariants(self) -> None:
        errs = verify_c_against_chart(self.c_text, self.chart_text)
        self.assertEqual(errs, [], f"Oracle mismatch: {errs}")

    def test_mutant_wrong_target_state_is_caught(self) -> None:
        mutated = self.c_text.replace(
            "Q_TRAN(&FlightLogger_Active_Stopped)",
            "Q_TRAN(&FlightLogger_Active_Idle)",
            1,
        )
        self.assertNotEqual(mutated, self.c_text)
        errs = verify_c_against_chart(mutated, self.chart_text)
        self.assertTrue(len(errs) > 0, "Oracle failed to catch mutated Q_TRAN target")

    def test_mutant_erase_in_logging_is_caught(self) -> None:
        mutated = self.c_text.replace(
            "case EV_LANDED_SIG:",
            "case EV_ERASE_REQ_SIG:\n        case EV_LANDED_SIG:",
            1,
        )
        errs = verify_c_against_chart(mutated, self.chart_text)
        self.assertTrue(any("EV_ERASE_REQ_SIG" in e for e in errs), errs)


if __name__ == "__main__":
    unittest.main()
