#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Rocket Chip Project
"""Unit tests for scripts/hooks/antigravity_irreversible_guard.py."""

import json
import os
import subprocess
import sys
import unittest

_HOOK_DIR = os.path.dirname(os.path.abspath(__file__))
if _HOOK_DIR not in sys.path:
    sys.path.insert(0, _HOOK_DIR)

import antigravity_agents_include_hook as inc_hook  # noqa: E402
import antigravity_irreversible_guard as guard  # noqa: E402
import tempfile


class TestAntigravityIrreversibleGuard(unittest.TestCase):
    def test_class_a_otp_denied(self) -> None:
        res = guard.evaluate_hook({
            "toolCall": {
                "name": "run_command",
                "args": {"CommandLine": "picotool otp set -r 0x100 0x1"},
            }
        })
        self.assertEqual(res["decision"], "deny")
        self.assertIn("Class A", res["reason"])

    def test_class_b_flash_erase_forces_ask(self) -> None:
        for cmd in [
            "picotool erase -a",
            "python scripts/cfdp_offload.py --port COM7 --rf --flight 2 --erase-after",
            "python scripts/cfdp_offload.py --port COM7 --rf --flight 2 --auto-erase",
            "python -c \"s.write(b'YES\\r\\n')\"",
            "openocd -c 'flash erase_sector 0 0 last'",
        ]:
            with self.subTest(cmd=cmd):
                res = guard.evaluate_hook({
                    "toolCall": {"name": "run_command", "args": {"CommandLine": cmd}}
                })
                self.assertEqual(res["decision"], "force_ask")
                self.assertIn("Class B", res["reason"])

    def test_class_c_destructive_git_forces_ask(self) -> None:
        for cmd in [
            "git reset --hard HEAD~1",
            "git clean -fd",
            "git push --force origin main",
            "git stash drop",
        ]:
            with self.subTest(cmd=cmd):
                res = guard.evaluate_hook({
                    "toolCall": {"name": "run_command", "args": {"CommandLine": cmd}}
                })
                self.assertEqual(res["decision"], "force_ask")
                self.assertIn("Class C", res["reason"])

    def test_normal_commands_allowed(self) -> None:
        for cmd in [
            "ctest --test-dir build_host --output-on-failure",
            "python scripts/cfdp_offload.py --port COM7 --rf --flight 2 --raw out.bin",
            "git push origin main",
            "picotool load rocketchip.uf2 -f --bus 3 --address 8",
        ]:
            with self.subTest(cmd=cmd):
                res = guard.evaluate_hook({
                    "toolCall": {"name": "run_command", "args": {"CommandLine": cmd}}
                })
                self.assertEqual(res["decision"], "allow")

    def test_hard_protected_file_edit_forces_ask(self) -> None:
        res = guard.evaluate_hook({
            "toolCall": {
                "name": "edit_file",
                "args": {"Path": r"C:\Users\pow-w\Documents\Rocket_Chip\Rocket-Chip\docs\agents\IRREVERSIBLE_ACTIONS.md"},
            }
        })
        self.assertEqual(res["decision"], "force_ask")
        self.assertIn("Hard-Protected", res["reason"])

        normal = guard.evaluate_hook({
            "toolCall": {
                "name": "edit_file",
                "args": {"Path": r"C:\Users\pow-w\Documents\Rocket_Chip\Rocket-Chip\src\logging\cfdp_rf_offload.cpp"},
            }
        })
        self.assertEqual(normal["decision"], "allow")

    def test_cli_stdio_contract(self) -> None:
        hook_py = os.path.join(_HOOK_DIR, "antigravity_irreversible_guard.py")
        payload = json.dumps({
            "hookEventName": "PreToolUse",
            "toolCall": {
                "id": "t1",
                "name": "run_command",
                "args": {"CommandLine": "git reset --hard"},
            },
        })
        proc = subprocess.run(
            [sys.executable, hook_py],
            input=payload,
            text=True,
            capture_output=True,
            check=True,
        )
        out = json.loads(proc.stdout)
        self.assertEqual(out["decision"], "force_ask")

    def test_agents_md_auto_include_session_and_compaction(self) -> None:
        root = inc_hook.find_repo_root()
        includes = inc_hook.parse_agents_includes(os.path.join(root, "AGENTS.md"))
        self.assertIn("docs/agents/IRREVERSIBLE_ACTIONS.md", includes)
        self.assertIn("docs/agents/PROTECTED_FILES.md", includes)

        # SessionStart injects compact policy includes verbatim
        start_out = inc_hook.evaluate_hook({"hookEventName": "SessionStart"}, repo_root=root)
        self.assertIn("injectSteps", start_out)
        msg = start_out["injectSteps"][0]["systemMessage"]["systemMessage"]
        self.assertIn("IRREVERSIBLE_ACTIONS.md", msg)
        self.assertIn("PROTECTED_FILES.md", msg)
        self.assertIn("LESSONS_LEARNED.md", msg)  # referenced on demand, not inlined

        # PreInvocation injects once per compaction epoch, debounced on invocationNum > 0
        with tempfile.TemporaryDirectory() as td:
            tr = os.path.join(td, "transcript.jsonl")
            with open(tr, "w", encoding="utf-8") as fh:
                fh.write('{"step": 1}\n')
            base = {
                "hookEventName": "PreInvocation",
                "conversationId": "conv-test",
                "artifactDirectoryPath": td,
                "transcriptPath": tr,
                "invocationNum": 0,
            }
            # First turn injects
            r1 = inc_hook.evaluate_hook(base, repo_root=root)
            self.assertIn("injectSteps", r1)
            # Same compaction epoch does NOT re-inject
            self.assertEqual(inc_hook.evaluate_hook(base, repo_root=root), {})
            # invocationNum > 0 is debounced
            self.assertEqual(
                inc_hook.evaluate_hook({**base, "invocationNum": 1}, repo_root=root), {}
            )
            # Compaction marker triggers re-injection automatically
            with open(tr, "a", encoding="utf-8") as fh:
                fh.write('{"text": "<CONTEXT_SUMMARY>"}\n')
            r2 = inc_hook.evaluate_hook(base, repo_root=root)
            self.assertIn("injectSteps", r2)
            self.assertEqual(inc_hook.evaluate_hook(base, repo_root=root), {})


if __name__ == "__main__":
    unittest.main()
