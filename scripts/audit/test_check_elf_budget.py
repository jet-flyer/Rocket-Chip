#!/usr/bin/env python3
"""Unit tests for check_elf_budget.py."""
from __future__ import annotations

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_elf_budget as budget  # noqa: E402


SAMPLE_OK = """\
   text\t   data\t    bss\t    dec\t    hex\tfilename
 306676\t      0\t 328912\t 635588\t  9b2c4\tbuild_flight/rocketchip.elf
 304276\t      0\t 120316\t 424592\t  67a90\tbuild_station_flight/rocketchip.elf
"""


class CheckElfBudgetTest(unittest.TestCase):
    def test_valid_output_passes_under_thresholds(self) -> None:
        rows = budget.parse_size_output(SAMPLE_OK)
        self.assertEqual(len(rows), 2)
        ok, lines = budget.evaluate_sizes(rows)
        self.assertTrue(ok)
        self.assertTrue(all(line.startswith("[OK]") for line in lines))

    def test_sram_warn_band_warns_but_passes(self) -> None:
        # 80% of 520 KiB = 425984 bytes -> between 75% warn and 85% fail.
        rows = [budget.ElfSize("warn.elf", text=200000, data=1000, bss=425000)]
        ok, lines = budget.evaluate_sizes(rows)
        self.assertTrue(ok)
        self.assertTrue(lines[0].startswith("[WARN]"))

    def test_sram_over_ceiling_fails(self) -> None:
        # 90% of 520 KiB = 479232 bytes -> exceeds 85% ceiling.
        rows = [budget.ElfSize("fail_sram.elf", text=200000, data=1000, bss=479000)]
        ok, lines = budget.evaluate_sizes(rows)
        self.assertFalse(ok)
        self.assertTrue(lines[0].startswith("[FAIL]"))

    def test_flash_over_ceiling_fails(self) -> None:
        rows = [
            budget.ElfSize(
                "fail_flash.elf",
                text=(2 * 1024 * 1024) + 1024,
                data=0,
                bss=100000,
            )
        ]
        ok, lines = budget.evaluate_sizes(rows)
        self.assertFalse(ok)
        self.assertTrue(lines[0].startswith("[FAIL]"))

    def test_malformed_output_raises(self) -> None:
        with self.assertRaises(ValueError):
            budget.parse_size_output("text data bss\nnot_a_number 0 0 0 0 bad.elf\n")
        with self.assertRaises(ValueError):
            budget.parse_size_output("   text\t   data\t    bss\t    dec\t    hex\tfilename\n")

    def test_parse_flash_binary_end_extracts_symbol(self) -> None:
        nm_out = (
            "10000000 T __flash_binary_start\n"
            "100566e4 A __flash_binary_end\n"
            "20000158 T __data_start__\n"
            "20018d28 T __data_end__\n"
        )
        self.assertEqual(budget.parse_flash_binary_end(nm_out), 0x100566E4)
        flash_end, sram_data = budget.parse_nm_layout(nm_out)
        self.assertEqual(flash_end, 0x100566E4)
        self.assertEqual(sram_data, 0x18BD0)

    def test_sram_data_bytes_counts_toward_sram_budget(self) -> None:
        # arm-none-eabi-size puts executable .data into text (data=0);
        # sram_data_bytes captures __data_end__ - __data_start__ accurately.
        row = budget.ElfSize("sram_code.elf", text=350000, data=0, bss=130000,
                             sram_data_bytes=100000)
        self.assertEqual(row.sram_bytes, 230000)

    def test_parse_flash_binary_end_missing_raises(self) -> None:
        with self.assertRaises(ValueError):
            budget.parse_flash_binary_end("10000000 T __flash_binary_start\n")

    def test_flash_binary_end_under_log_start_passes(self) -> None:
        rows = [
            budget.ElfSize(
                "ok.elf",
                text=300000,
                data=0,
                bss=200000,
                flash_binary_end=0x100566E4,
            )
        ]
        ok, lines = budget.evaluate_sizes(rows)
        self.assertTrue(ok)
        self.assertTrue(lines[0].startswith("[OK]"))
        self.assertIn("End=0x100566e4", lines[0])

    def test_flash_binary_end_at_or_past_log_start_fails(self) -> None:
        for addr in (0x10080000, 0x10080004):
            rows = [
                budget.ElfSize(
                    "overlap.elf",
                    text=400000,
                    data=0,
                    bss=200000,
                    flash_binary_end=addr,
                )
            ]
            ok, lines = budget.evaluate_sizes(rows)
            self.assertFalse(ok)
            self.assertTrue(lines[0].startswith("[FAIL]"))
            self.assertIn("OVERLAPS kFlashLogStart", lines[0])


if __name__ == "__main__":
    unittest.main()
