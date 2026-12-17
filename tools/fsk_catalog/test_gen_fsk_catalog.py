#!/usr/bin/env python3
"""Positive and negative validation tests for tools/fsk_catalog/gen_fsk_catalog.py
and scripts/generate_profile.py §3.6(1) Part 15 FSK power guard.
"""
from __future__ import annotations

import copy
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parent.parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

import gen_fsk_catalog as gfc  # noqa: E402


class TestFskCatalogGenerator(unittest.TestCase):
    def setUp(self) -> None:
        self.spec = json.loads(gfc.DEFAULT_SPEC.read_text(encoding="utf-8"))

    def _validate_row(self, row: dict, coding: str = "conv_k7_r12") -> gfc.ResolvedFskEntry:
        return gfc.validate_entry(
            row,
            fxosc_hz=32000000,
            crystal_err_hz=915000000 * 20.0 * 1e-6,
            coding=coding,
            bt_shaping=2,
            preamble_detect_afc=True,
            is_catalog_row=True,
        )

    def test_committed_spec_and_header_match(self) -> None:
        catalog, bench = gfc.validate_spec(self.spec)
        self.assertEqual(len(catalog), 8)
        self.assertEqual(len(bench), 2)
        self.assertEqual(gfc.main(["--check"]), 0)

    def test_rejects_256k_h1_table7_overflow(self) -> None:
        row = copy.deepcopy(self.spec["catalog"][7])  # 256 kbps
        row["fdev_hz"] = 128000  # h = 1.0 -> 128 + 128 = 256 kHz > 250 kHz
        with self.assertRaisesRegex(ValueError, "Table 7"):
            self._validate_row(row)

    def test_rejects_coded_256k_info_rate(self) -> None:
        row = copy.deepcopy(self.spec["catalog"][7])
        row["info_rate_bps"] = 256000
        row["symbol_rate_bps"] = 512000
        row["fdev_hz"] = 128000
        with self.assertRaisesRegex(ValueError, "Table 7"):
            self._validate_row(row, coding="conv_k7_r12")

    def test_rejects_coding_rate_mismatch(self) -> None:
        row = copy.deepcopy(self.spec["catalog"][4])
        row["info_rate_bps"] = 32000  # uncoded mismatch under conv_k7_r12
        with self.assertRaisesRegex(ValueError, "2\\*info_rate_bps"):
            self._validate_row(row, coding="conv_k7_r12")

    def test_rejects_mod_index_below_half(self) -> None:
        row = copy.deepcopy(self.spec["catalog"][7])
        row["fdev_hz"] = 32000  # h = 0.25 < 0.5
        with self.assertRaisesRegex(ValueError, "modulation index"):
            self._validate_row(row)

    def test_rejects_mod_index_above_ten(self) -> None:
        row = copy.deepcopy(self.spec["catalog"][0])  # 2000 sym/s
        row["fdev_hz"] = 12000  # h = 12.0 > 10.0
        with self.assertRaisesRegex(ValueError, "modulation index"):
            self._validate_row(row)

    def test_rejects_fdev_below_600_hz(self) -> None:
        row = copy.deepcopy(self.spec["catalog"][0])
        row["fdev_hz"] = 500
        with self.assertRaisesRegex(ValueError, "fdev_hz"):
            self._validate_row(row)

    def test_rejects_brf_exceeding_two_rxbw(self) -> None:
        row = copy.deepcopy(self.spec["catalog"][7])  # 256 kbps
        row["rxbw_khz"] = 125.0  # 2*RxBw = 250 kHz <= 256 kbps
        with self.assertRaisesRegex(ValueError, "2\\*RxBw"):
            self._validate_row(row)

    def test_rejects_afcbw_too_narrow_for_crystal_offset(self) -> None:
        row = copy.deepcopy(self.spec["catalog"][4])  # 32k, fdev=16k -> sum=32k + 18.3k = 50.3k
        row["afcbw_khz"] = 41.7
        with self.assertRaisesRegex(ValueError, "AfcBw"):
            self._validate_row(row)

    def test_rejects_part15_power_above_2dbm(self) -> None:
        for bad_pwr in (3, 17, 20):
            row = copy.deepcopy(self.spec["catalog"][4])
            row["power_dbm"] = bad_pwr
            with self.assertRaisesRegex(ValueError, "Part 15"):
                self._validate_row(row)

    def test_rejects_non_ccsds_info_rate_or_wrong_table(self) -> None:
        row_bad_rate = copy.deepcopy(self.spec["catalog"][4])
        row_bad_rate["symbol_rate_bps"] = 50000
        row_bad_rate["info_rate_bps"] = 25000
        row_bad_rate["fdev_hz"] = 25000
        with self.assertRaisesRegex(ValueError, "CCSDS rate code"):
            self._validate_row(row_bad_rate)

        row_bad_table = copy.deepcopy(self.spec["catalog"][0])  # 1000 bps info
        row_bad_table["extended_rate_table"] = False
        with self.assertRaisesRegex(ValueError, "CCSDS rate code"):
            self._validate_row(row_bad_table)


class TestProfileGeneratorPart15FskGuard(unittest.TestCase):
    def test_profile_generator_rejects_fsk_above_2dbm_and_accepts_2dbm(self) -> None:
        base_cfg = (REPO_ROOT / "profiles" / "rocket.cfg").read_text(encoding="utf-8")
        gen_py = REPO_ROOT / "scripts" / "generate_profile.py"
        with tempfile.TemporaryDirectory() as td:
            td_path = Path(td)
            bad_cfg = td_path / "fsk_high_pwr.cfg"
            bad_cfg.write_text(
                base_cfg + "\nRADIO_MODEM 1\nRADIO_POWER_DBM 10\n",
                encoding="utf-8",
            )
            bad_out = td_path / "bad.h"
            res_bad = subprocess.run(
                [sys.executable, str(gen_py), str(bad_cfg), "--output", str(bad_out)],
                cwd=REPO_ROOT,
                capture_output=True,
                text=True,
            )
            self.assertNotEqual(res_bad.returncode, 0)
            self.assertIn("Part 15", res_bad.stdout + res_bad.stderr)

            ok_cfg = td_path / "fsk_2dbm.cfg"
            ok_cfg.write_text(
                base_cfg + "\nRADIO_MODEM 1\nRADIO_POWER_DBM 2\n",
                encoding="utf-8",
            )
            ok_out = td_path / "ok.h"
            res_ok = subprocess.run(
                [sys.executable, str(gen_py), str(ok_cfg), "--output", str(ok_out)],
                cwd=REPO_ROOT,
                capture_output=True,
                text=True,
            )
            self.assertEqual(res_ok.returncode, 0, res_ok.stdout + res_ok.stderr)


if __name__ == "__main__":
    unittest.main()
