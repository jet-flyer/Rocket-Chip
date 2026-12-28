#!/usr/bin/env python3
"""Unit tests (positive & negative controls) for check_field_elf_symbols.py."""
from __future__ import annotations

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_field_elf_symbols as checker  # noqa: E402


CLEAN_FIELD_NM = [
    "10000100 T main",
    "10000200 T rc_os_dev_mode_runtime()",
    "10010470 T fault_force_ao_queue_flood",
    "1001050c T fault_force_radio_dropout",
]

CLEAN_DESK_NM = [
    "10000100 T main",
    "1002495c T dio_bench_toggle_check()",
    "100086b4 T rc_os_dev_mode_toggle()",
    "10023404 T AO_RCOS_start_cal_reset()",
    "1000cbf8 T cli_debug_start_eskf_live()",
    "10022470 W post_tx_lock_note_poll(PostTxLockStats&, bool, bool, bool, unsigned long)",
    "20020000 B g_core1XipTrapProbe",
]


class CheckFieldElfSymbolsTest(unittest.TestCase):
    def test_clean_field_with_desk_positive_control_passes(self) -> None:
        ok, msgs = checker.analyze_nm_lines(CLEAN_FIELD_NM, CLEAN_DESK_NM)
        self.assertTrue(ok, "\n".join(msgs))
        joined = "\n".join(msgs)
        self.assertIn("Approach A", joined)
        self.assertIn("[PASS]", joined)

    def test_leaked_dio_bench_fails(self) -> None:
        leaked = CLEAN_FIELD_NM + ["1002495c T dio_bench_toggle_check()"]
        ok, msgs = checker.analyze_nm_lines(leaked, CLEAN_DESK_NM)
        self.assertFalse(ok)
        self.assertTrue(any("dio_bench_toggle_check" in m for m in msgs))

    def test_leaked_cal_reset_fails(self) -> None:
        leaked = CLEAN_FIELD_NM + ["10023404 T AO_RCOS_start_cal_reset()"]
        ok, msgs = checker.analyze_nm_lines(leaked, CLEAN_DESK_NM)
        self.assertFalse(ok)
        self.assertTrue(any("AO_RCOS_start_cal_reset" in m for m in msgs))

    def test_leaked_pio_backup_timer_fails(self) -> None:
        leaked = CLEAN_FIELD_NM + ["10025000 T pio_backup_timer_init()"]
        ok, msgs = checker.analyze_nm_lines(leaked, CLEAN_DESK_NM)
        self.assertFalse(ok)
        self.assertTrue(any("pio_backup_timer_" in m for m in msgs))

    def test_leaked_pyro_edge_logger_fails(self) -> None:
        leaked = CLEAN_FIELD_NM + ["10025100 T rc::pyro_edge_logger_dump_cli()"]
        ok, msgs = checker.analyze_nm_lines(leaked, CLEAN_DESK_NM)
        self.assertFalse(ok)
        self.assertTrue(any("pyro_edge_logger" in m for m in msgs))

    def test_leaked_fd_effect_log_pyro_fails(self) -> None:
        leaked = CLEAN_FIELD_NM + ["10025200 T rc::fd_effect_log_pyro()"]
        ok, msgs = checker.analyze_nm_lines(leaked, CLEAN_DESK_NM)
        self.assertFalse(ok)
        self.assertTrue(any("fd_effect_log_pyro" in m for m in msgs))

    def test_leaked_core1_xip_trap_probe_fails(self) -> None:
        leaked = CLEAN_FIELD_NM + ["20020000 B g_core1XipTrapProbe"]
        ok, msgs = checker.analyze_nm_lines(leaked, CLEAN_DESK_NM)
        self.assertFalse(ok)
        self.assertTrue(any("g_core1XipTrapProbe" in m for m in msgs))

    def test_missing_desk_positive_control_fails(self) -> None:
        incomplete_desk = [
            line for line in CLEAN_DESK_NM if "cli_debug_start_eskf_live" not in line
        ]
        ok, msgs = checker.analyze_nm_lines(CLEAN_FIELD_NM, incomplete_desk)
        self.assertFalse(ok)
        self.assertTrue(any("positive control failed" in m for m in msgs))

    def test_strict_prod_rejects_approach_a_fault_force(self) -> None:
        ok, msgs = checker.analyze_nm_lines(
            CLEAN_FIELD_NM, CLEAN_DESK_NM, strict_prod=True
        )
        self.assertFalse(ok)
        self.assertTrue(any("--strict-prod" in m for m in msgs))

    def test_empty_field_nm_fails(self) -> None:
        ok, _ = checker.analyze_nm_lines([])
        self.assertFalse(ok)


if __name__ == "__main__":
    unittest.main()
