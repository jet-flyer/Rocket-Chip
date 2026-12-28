#!/usr/bin/env python3
"""Unit tests (positive & negative controls) for check_core1_no_xip.py."""
from __future__ import annotations

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_core1_no_xip as checker  # noqa: E402


CLEAN_DISASM = """\
20008000 <core1_entry()>:
20008000: b510       push {r4, lr}
20008002: f000 f805  bl 20008010 <mpu_setup_stack_guard(unsigned int)>
20008006: f000 f810  bl 2000802a <core1_sensor_loop()>
2000800a: bd10       pop {r4, pc}

20008010 <mpu_setup_stack_guard(unsigned int)>:
20008010: 4b02       ldr r3, [pc, #8] ; (2000801c <mpu_setup_stack_guard(unsigned int)+0xc>)
20008012: 4a03       ldr r2, [pc, #12] ; (20008020 <mpu_setup_stack_guard(unsigned int)+0x10>)
20008014: 4770       bx lr
2000801c: 10080005   .word 0x10080005
20008020: 107fffe3   .word 0x107fffe3

2000802a <core1_sensor_loop()>:
2000802a: bf30       wfi
2000802c: e7fd       b.n 2000802a <core1_sensor_loop()>

20008040 <core1_fault_handler()>:
20008040: b672       cpsid i
20008042: bf20       wfe
20008044: e7fd       b.n 20008042 <core1_fault_handler()+0x2>

20008050 <rc::crash_record_capture(rc::CrashReason, unsigned long, unsigned long)>:
20008050: bf30       wfi
20008052: e7fd       b.n 20008050 <rc::crash_record_capture(rc::CrashReason, unsigned long, unsigned long)>
"""

CLEAN_NM = """\
20008000 T core1_entry()
20008010 T mpu_setup_stack_guard(unsigned int)
2000802a T core1_sensor_loop()
20008040 T core1_fault_handler()
20008050 T rc::crash_record_capture(rc::CrashReason, unsigned long, unsigned long)
"""


class CheckCore1NoXipTest(unittest.TestCase):
    def test_clean_sram_graph_passes(self) -> None:
        funcs, addr_to_func = checker.parse_disassembly(CLEAN_DISASM)
        sym_map = checker.parse_symbols(CLEAN_NM)
        viols, visited, sram_b = checker.analyze_core1_graph(
            funcs, addr_to_func, sym_map, checker.DEFAULT_ROOTS
        )
        self.assertEqual(viols, [])
        self.assertEqual(len(visited), 5)
        self.assertGreater(sram_b, 0)

    def test_planted_xip_callee_fails(self) -> None:
        bad = CLEAN_DISASM.replace(
            "2000802a: bf30       wfi",
            "2000802a: f000 f800  bl 10004000 <bad_flash_helper()>",
        ) + "\n10004000 <bad_flash_helper()>:\n10004000: 4770       bx lr\n"
        funcs, addr_to_func = checker.parse_disassembly(bad)
        sym_map = checker.parse_symbols(CLEAN_NM + "10004000 T bad_flash_helper()\n")
        viols, _, _ = checker.analyze_core1_graph(
            funcs, addr_to_func, sym_map, checker.DEFAULT_ROOTS
        )
        self.assertTrue(any(v.kind == "xip-function" and v.addr == 0x10004000 for v in viols))

    def test_planted_xip_rodata_literal_fails(self) -> None:
        bad = CLEAN_DISASM.replace(
            "2000802c: e7fd       b.n 2000802a <core1_sensor_loop()>",
            "2000802c: e7fd       b.n 2000802a <core1_sensor_loop()>\n"
            "20008030: 1003a100   .word 0x1003a100",
        )
        funcs, addr_to_func = checker.parse_disassembly(bad)
        sym_map = checker.parse_symbols(CLEAN_NM + "1003a100 r kBadFlashTable\n")
        viols, _, _ = checker.analyze_core1_graph(
            funcs, addr_to_func, sym_map, checker.DEFAULT_ROOTS
        )
        self.assertTrue(
            any(v.kind == "xip-literal-word" and v.target == "kBadFlashTable" for v in viols)
        )

    def test_planted_psram_literal_fails(self) -> None:
        bad = CLEAN_DISASM.replace(
            "2000802c: e7fd       b.n 2000802a <core1_sensor_loop()>",
            "2000802c: e7fd       b.n 2000802a <core1_sensor_loop()>\n"
            "20008030: 11000100   .word 0x11000100",
        )
        funcs, addr_to_func = checker.parse_disassembly(bad)
        sym_map = checker.parse_symbols(CLEAN_NM + "11000100 B g_psramRing\n")
        viols, _, _ = checker.analyze_core1_graph(
            funcs, addr_to_func, sym_map, checker.DEFAULT_ROOTS
        )
        self.assertTrue(
            any(v.kind == "xip-literal-word" and v.addr == 0x11000100 for v in viols)
        )

    def test_missing_root_fails(self) -> None:
        funcs, addr_to_func = checker.parse_disassembly(CLEAN_DISASM)
        sym_map = checker.parse_symbols(CLEAN_NM)
        viols, _, _ = checker.analyze_core1_graph(
            funcs, addr_to_func, sym_map, ("nonexistent_root()",)
        )
        self.assertTrue(any(v.kind == "missing-root" for v in viols))

    def test_dev_probe_xip_base_allowed_only_when_enabled(self) -> None:
        probe_disasm = CLEAN_DISASM.replace(
            "2000802c: e7fd       b.n 2000802a <core1_sensor_loop()>",
            "2000802c: e7fd       b.n 2000802a <core1_sensor_loop()>\n"
            "20008030: 10000000   .word 0x10000000",
        )
        funcs, addr_to_func = checker.parse_disassembly(probe_disasm)
        sym_map = checker.parse_symbols(CLEAN_NM)
        viols_field, _, _ = checker.analyze_core1_graph(
            funcs, addr_to_func, sym_map, checker.DEFAULT_ROOTS, allow_dev_probe=False
        )
        self.assertTrue(any(v.addr == 0x10000000 for v in viols_field))
        viols_desk, _, _ = checker.analyze_core1_graph(
            funcs, addr_to_func, sym_map, checker.DEFAULT_ROOTS, allow_dev_probe=True
        )
        self.assertEqual(viols_desk, [])


if __name__ == "__main__":
    unittest.main()
