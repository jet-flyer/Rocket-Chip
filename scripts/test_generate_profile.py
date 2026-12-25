#!/usr/bin/env python3
"""Unit tests for scripts/generate_profile.py explicit enable/mode validation."""
from __future__ import annotations

import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
GEN = ROOT / "scripts" / "generate_profile.py"
ROCKET_CFG = ROOT / "profiles" / "rocket.cfg"
PASSIVE_CFG = ROOT / "profiles" / "passive.cfg"
VALIDATION_CFG = ROOT / "profiles" / "validation.cfg"


def _mutate_cfg(base_text: str, replacements: dict[str, str]) -> str:
    """Replace cfg keys in-place (preserving comments and unrelated lines)."""
    out_lines: list[str] = []
    seen: set[str] = set()
    for line in base_text.splitlines():
        stripped = line.strip()
        key = stripped.split()[0] if stripped and not stripped.startswith("#") else ""
        if key in replacements:
            out_lines.append(f"{key:<20s}{replacements[key]}")
            seen.add(key)
        else:
            out_lines.append(line)
    for key, val in replacements.items():
        if key not in seen:
            out_lines.append(f"{key:<20s}{val}")
    return "\n".join(out_lines) + "\n"


def _run_gen(cfg_path: Path, out_path: Path) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(GEN), str(cfg_path),
         "--symbol", "kTestProfile", "--output", str(out_path)],
        cwd=ROOT,
        capture_output=True,
        text=True,
    )


class TestGenerateProfile(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.tmp = Path(self._tmp.name)
        self.rocket_text = ROCKET_CFG.read_text(encoding="utf-8")

    def tearDown(self) -> None:
        self._tmp.cleanup()

    def _run_mutated(self, replacements: dict[str, str]) -> tuple[subprocess.CompletedProcess[str], str]:
        cfg = self.tmp / "test.cfg"
        out = self.tmp / "test_profile_data.h"
        cfg.write_text(_mutate_cfg(self.rocket_text, replacements), encoding="utf-8")
        proc = _run_gen(cfg, out)
        content = out.read_text(encoding="utf-8") if out.exists() else ""
        return proc, content

    def test_passive_cfg_validates_and_generates(self) -> None:
        out = self.tmp / "passive_profile_data.h"
        proc = _run_gen(PASSIVE_CFG, out)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        text = out.read_text(encoding="utf-8")
        self.assertIn(".descent_max_duration_ms = {.enabled = true, .value = 900000},", text)
        self.assertIn(".has_default_location = true,", text)
        self.assertIn(".met_start_mode = MetStartMode::kLaunch,", text)

    def test_descent_max_disabled_with_zero_succeeds(self) -> None:
        proc, text = self._run_mutated({
            "DESCENT_MAX_EN": "DISABLED",
            "DESCENT_MAX_MS": "0",
        })
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn(".descent_max_duration_ms = {.enabled = false, .value = 0},", text)

    def test_descent_max_enabled_with_zero_fails(self) -> None:
        proc, _ = self._run_mutated({
            "DESCENT_MAX_EN": "ENABLED",
            "DESCENT_MAX_MS": "0",
        })
        self.assertNotEqual(proc.returncode, 0)
        self.assertIn("DESCENT_MAX_MS", proc.stdout + proc.stderr)

    def test_default_location_enabled_zero_zero_succeeds(self) -> None:
        proc, text = self._run_mutated({
            "DEFAULT_LOCATION_EN": "ENABLED",
            "DEFAULT_LAT": "0.0",
            "DEFAULT_LON": "0.0",
        })
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn(".has_default_location = true,", text)

    def test_default_location_disabled_nonzero_succeeds(self) -> None:
        proc, text = self._run_mutated({
            "DEFAULT_LOCATION_EN": "DISABLED",
            "DEFAULT_LAT": "33.0",
            "DEFAULT_LON": "-97.0",
        })
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn(".has_default_location = false,", text)

    def test_met_start_plug_in_succeeds(self) -> None:
        proc, text = self._run_mutated({"MET_START": "plug_in"})
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn(".met_start_mode = MetStartMode::kPlugIn,", text)

    def test_met_start_launch_succeeds(self) -> None:
        proc, text = self._run_mutated({"MET_START": "launch"})
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn(".met_start_mode = MetStartMode::kLaunch,", text)

    def test_met_start_numeric_zero_fails(self) -> None:
        proc, _ = self._run_mutated({"MET_START": "0"})
        self.assertNotEqual(proc.returncode, 0)
        self.assertIn("MET_START", proc.stdout + proc.stderr)

    def test_validation_cfg_enables_tier2_diagnostics(self) -> None:
        out = self.tmp / "validation_profile_data.h"
        proc = _run_gen(VALIDATION_CFG, out)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        text = out.read_text(encoding="utf-8")
        self.assertIn(".log_post_landing_stop_ms = {.enabled = true, .value = 120000},", text)
        self.assertIn(".log_pretrigger_ms = 2000,", text)
        self.assertIn(".log_diagnostics_en = true,", text)
        self.assertIn(".log_full_policy = LogFullPolicy::kStop,", text)

    def test_log_post_land_disabled_zero_succeeds_and_enabled_zero_fails(self) -> None:
        proc, text = self._run_mutated({"LOG_POST_LAND_EN": "DISABLED", "LOG_POST_LAND_MS": "0"})
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn(".log_post_landing_stop_ms = {.enabled = false, .value = 0},", text)
        proc2, _ = self._run_mutated({"LOG_POST_LAND_EN": "ENABLED", "LOG_POST_LAND_MS": "0"})
        self.assertNotEqual(proc2.returncode, 0)
        self.assertIn("LOG_POST_LAND_MS", proc2.stdout + proc2.stderr)

    def test_log_full_policy_validation(self) -> None:
        proc, text = self._run_mutated({"LOG_FULL_POLICY": "trigger_ring"})
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn(".log_full_policy = LogFullPolicy::kTriggerRing,", text)
        proc2, _ = self._run_mutated({"LOG_FULL_POLICY": "wrap_bogus"})
        self.assertNotEqual(proc2.returncode, 0)
        self.assertIn("LOG_FULL_POLICY", proc2.stdout + proc2.stderr)


if __name__ == "__main__":
    unittest.main()
