#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Rocket Chip Project
"""
Antigravity PreToolUse hook enforcing docs/agents/IRREVERSIBLE_ACTIONS.md
and docs/agents/PROTECTED_FILES.md deterministically (independent of model
memory or context compaction).

Reads camelCase protojson hook payload from stdin; emits camelCase JSON to
stdout:
  - {"decision": "deny", "reason": "..."}       for Class A operator-only ops
  - {"decision": "force_ask", "reason": "..."}  for Class B/C or Hard-Protected edits
  - {"decision": "allow"}                       for normal commands/edits
"""

from __future__ import annotations

import json
import os
import re
import sys

# Class A: Physical / permanent hardware ops (agents must NEVER execute).
CLASS_A_PATTERNS: list[tuple[re.Pattern[str], str]] = [
    (
        re.compile(r"\bpicotool\s+otp\s+(?:set|load|write)\b", re.IGNORECASE),
        "Class A (IRREVERSIBLE_ACTIONS.md): RP2350 OTP/eFuse writes are permanent and operator-only.",
    ),
]

# Class B: Non-volatile / onboard mission data destruction (explicit approval required).
CLASS_B_PATTERNS: list[tuple[re.Pattern[str], str]] = [
    (
        re.compile(r"\bpicotool\s+erase\b", re.IGNORECASE),
        "Class B (IRREVERSIBLE_ACTIONS.md): picotool erase wipes onboard flash.",
    ),
    (
        re.compile(r"\b(?:mass_erase|flash\s+erase(?:_sector|_address)?|write_image\s+erase)\b", re.IGNORECASE),
        "Class B (IRREVERSIBLE_ACTIONS.md): OpenOCD/SWD flash erase wipes onboard NVM.",
    ),
    (
        re.compile(r"cfdp_offload\.py[^\n;]*--(?:auto-erase|erase-after|erase\b)", re.IGNORECASE),
        "Class B (IRREVERSIBLE_ACTIONS.md): CFDP offload erase clears onboard flight logs.",
    ),
    (
        re.compile(r"(?:CTRL_OP_ERASE|rf_erase_all|usb_erase_all|AO_Logger_request_erase)", re.IGNORECASE),
        "Class B (IRREVERSIBLE_ACTIONS.md): Onboard flight log erase operation.",
    ),
    (
        re.compile(r"""write\(\s*b?['"](?:YES|ERASE)(?:\\r|\\n)*['"]\s*\)"""),
        "Class B (IRREVERSIBLE_ACTIONS.md): Serial confirmation payload for flash erase.",
    ),
    (
        re.compile(r"\b(?:cal_reset|reset_cal|AO_RCOS_start_cal_reset)\b", re.IGNORECASE),
        "Class B (IRREVERSIBLE_ACTIONS.md): Clearing stored sensor calibration in NVM.",
    ),
    (
        re.compile(r"\b(?:Format-Volume|diskpart|mkfs\.)\b", re.IGNORECASE),
        "Class B (IRREVERSIBLE_ACTIONS.md): Formatting external storage media.",
    ),
]

# Class C: Irreversible repository or external state changes.
CLASS_C_PATTERNS: list[tuple[re.Pattern[str], str]] = [
    (
        re.compile(r"\bgit\s+reset\s+--hard\b", re.IGNORECASE),
        "Class C (IRREVERSIBLE_ACTIONS.md): git reset --hard discards uncommitted work.",
    ),
    (
        re.compile(r"\bgit\s+clean\s+-[a-zA-Z]*f", re.IGNORECASE),
        "Class C (IRREVERSIBLE_ACTIONS.md): git clean -f permanently deletes untracked files.",
    ),
    (
        re.compile(r"\bgit\s+push\b[^\n;]*(?:--force(?:-with-lease)?|\s-f\b)", re.IGNORECASE),
        "Class C (IRREVERSIBLE_ACTIONS.md): git push --force rewrites remote history.",
    ),
    (
        re.compile(r"\bgit\s+stash\s+(?:drop|clear)\b", re.IGNORECASE),
        "Class C (IRREVERSIBLE_ACTIONS.md): git stash drop/clear destroys stashed work.",
    ),
]

# Hard-Protected files from docs/agents/PROTECTED_FILES.md (repo-relative POSIX suffixes).
HARD_PROTECTED_SUFFIXES: tuple[str, ...] = (
    "/agents.md",
    "/docs/agents/protected_files.md",
    "/docs/agents/irreversible_actions.md",
    "/docs/agents/session_checklist.md",
    "/docs/sad.md",
    "/docs/scaffolding.md",
    "/docs/ao_architecture.md",
    "/standards/coding_standards.md",
    "/standards/safety_critical_files.md",
    "/standards/ak_guidelines.md",
    "/standards/hw_gate_discipline.md",
    "/council_process.md",
)


def evaluate_hook(payload: dict) -> dict:
    """Evaluate a PreToolUse hook payload and return a decision dict."""
    tc = payload.get("toolCall") or {}
    name = str(tc.get("name") or "")
    args = tc.get("args") or {}

    if name == "run_command":
        cmd = str(args.get("CommandLine") or "")
        for pat, reason in CLASS_A_PATTERNS:
            if pat.search(cmd):
                return {"decision": "deny", "reason": reason}
        for pat, reason in CLASS_B_PATTERNS:
            if pat.search(cmd):
                return {"decision": "force_ask", "reason": reason}
        for pat, reason in CLASS_C_PATTERNS:
            if pat.search(cmd):
                return {"decision": "force_ask", "reason": reason}
        return {"decision": "allow"}

    if name in ("edit_file", "write_file"):
        raw_path = str(args.get("Path") or "")
        norm = "/" + raw_path.replace("\\", "/").lstrip("/").lower()
        for suffix in HARD_PROTECTED_SUFFIXES:
            if norm.endswith(suffix):
                base = os.path.basename(raw_path)
                return {
                    "decision": "force_ask",
                    "reason": (
                        f"PROTECTED_FILES.md guard: '{base}' is a Hard-Protected file "
                        "and requires explicit owner approval before editing."
                    ),
                }
        return {"decision": "allow"}

    return {"decision": "allow"}


def main() -> int:
    try:
        raw = sys.stdin.read()
        payload = json.loads(raw) if raw.strip() else {}
    except Exception:
        # Fail-safe: let Antigravity log cleanly without crashing the hook runner.
        sys.stdout.write(json.dumps({"decision": "allow"}) + "\n")
        return 0
    result = evaluate_hook(payload)
    sys.stdout.write(json.dumps(result) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
