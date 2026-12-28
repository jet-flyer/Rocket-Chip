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

import antigravity_irreversible_guard as guard  # noqa: E402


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


if __name__ == "__main__":
    unittest.main()
