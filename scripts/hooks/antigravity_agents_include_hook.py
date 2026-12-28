#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Rocket Chip Project
"""
Antigravity SessionStart / PreInvocation hook that parses `@path` include lines
directly from the repo-root AGENTS.md (no bespoke agent markdown files, zero
duplicated rule text) and injects compact policy includes (< 12 KB each) into
the conversation at SessionStart and after any context compaction.

Large reference docs referenced in AGENTS.md (e.g., LESSONS_LEARNED.md,
AGENT_WHITEBOARD.md, SESSION_CHECKLIST.md) are listed by path only so the
context stays compact while critical guardrails (AK_GUIDELINES.md,
PROTECTED_FILES.md, IRREVERSIBLE_ACTIONS.md) are always present verbatim.
"""

from __future__ import annotations

import json
import os
import re
import sys

# Max single included file size to inline verbatim (bytes). Larger files are
# referenced by path so we never bloat context or hit rule caps.
MAX_INLINE_BYTES = 12000

# Matches bare Claude/universal `@path/to/file.md` lines in AGENTS.md
AT_INCLUDE_RE = re.compile(r"^\s*@([A-Za-z0-9_./-]+\.md)\s*$")


def find_repo_root() -> str:
    """Resolve repo root relative to scripts/hooks/."""
    return os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def parse_agents_includes(agents_md_path: str) -> list[str]:
    """Return ordered list of relative `.md` paths from `@...` lines in AGENTS.md."""
    if not os.path.isfile(agents_md_path):
        return []
    out: list[str] = []
    with open(agents_md_path, "r", encoding="utf-8", errors="replace") as fh:
        for line in fh:
            m = AT_INCLUDE_RE.match(line)
            if m:
                rel = m.group(1)
                if rel not in out:
                    out.append(rel)
    return out


def build_injection_text(repo_root: str) -> str:
    """Build compact policy injection directly from AGENTS.md `@` includes."""
    agents_md = os.path.join(repo_root, "AGENTS.md")
    includes = parse_agents_includes(agents_md)
    if not includes:
        return ""

    inlined: list[str] = []
    deferred: list[str] = []
    for rel in includes:
        full = os.path.join(repo_root, rel.replace("/", os.sep))
        if not os.path.isfile(full):
            continue
        size = os.path.getsize(full)
        if size <= MAX_INLINE_BYTES:
            with open(full, "r", encoding="utf-8", errors="replace") as fh:
                body = fh.read().strip()
            inlined.append(f"<!-- AGENTS.md @{rel} -->\n{body}")
        else:
            deferred.append(f"- `{rel}` ({size // 1024} KiB — read on demand)")

    if not inlined:
        return ""

    parts = [
        "Mandatory project policies auto-included from `AGENTS.md` (single source of truth):",
        "\n\n---\n\n".join(inlined),
    ]
    if deferred:
        parts.append(
            "Additional large `AGENTS.md` references (read on demand):\n"
            + "\n".join(deferred)
        )
    return "\n\n".join(parts)


def count_compactions(transcript_path: str) -> int:
    """Count compaction markers in transcript.jsonl (0 if absent/unreadable)."""
    if not transcript_path or not os.path.isfile(transcript_path):
        return 0
    count = 0
    try:
        with open(transcript_path, "r", encoding="utf-8", errors="replace") as fh:
            for line in fh:
                if "CONTEXT_SUMMARY" in line or '"compaction"' in line.lower():
                    count += 1
    except OSError:
        return 0
    return count


def evaluate_hook(payload: dict, repo_root: str | None = None) -> dict:
    """Decide whether to inject AGENTS.md includes on SessionStart / PreInvocation."""
    event = str(payload.get("hookEventName") or "")
    root = repo_root or find_repo_root()

    if event == "SessionStart":
        text = build_injection_text(root)
        if not text:
            return {}
        return {"injectSteps": [{"systemMessage": {"systemMessage": text}}]}

    if event == "PreInvocation":
        # Debounce: only check at the start of a user turn (invocationNum == 0).
        if int(payload.get("invocationNum") or 0) != 0:
            return {}
        artifact_dir = str(payload.get("artifactDirectoryPath") or "")
        conv_id = str(payload.get("conversationId") or "default")
        transcript = str(payload.get("transcriptPath") or "")
        compactions = count_compactions(transcript)

        state_path = (
            os.path.join(artifact_dir, "scratch", ".agents_include_state.json")
            if artifact_dir
            else ""
        )
        state: dict = {}
        if state_path and os.path.isfile(state_path):
            try:
                with open(state_path, "r", encoding="utf-8") as fh:
                    state = json.load(fh)
            except Exception:
                state = {}

        prev_epoch = state.get(conv_id)
        if prev_epoch == compactions:
            return {}

        text = build_injection_text(root)
        if not text:
            return {}

        if state_path:
            try:
                os.makedirs(os.path.dirname(state_path), exist_ok=True)
                state[conv_id] = compactions
                with open(state_path, "w", encoding="utf-8") as fh:
                    json.dump(state, fh)
            except OSError:
                pass
        return {"injectSteps": [{"systemMessage": {"systemMessage": text}}]}

    return {}


def main() -> int:
    try:
        raw = sys.stdin.read()
        payload = json.loads(raw) if raw.strip() else {}
    except Exception:
        sys.stdout.write("{}\n")
        return 0
    out = evaluate_hook(payload)
    sys.stdout.write(json.dumps(out) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
