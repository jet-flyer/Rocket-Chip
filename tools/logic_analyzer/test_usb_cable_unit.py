#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2025-2026 Rocket Chip Project
"""Unit tests for tools/logic_analyzer/test_usb_cable.py (no Teensy hardware required)."""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_usb_cable as tuc  # noqa: E402


class TestUsbCableUnit(unittest.TestCase):
    def test_classify_teensy_usb_speed(self) -> None:
        self.assertEqual(tuc.classify_teensy_usb_speed(3)[0], True)
        self.assertEqual(tuc.classify_teensy_usb_speed(2)[0], False)
        self.assertEqual(tuc.classify_teensy_usb_speed(None)[0], False)

    def test_parse_sump_metadata_matches_teensy_logic_analyzer(self) -> None:
        raw = (
            b"\x01Teensy\x00"
            b"\x02V4.2\x00"
            b"\x21\x00\x00\x10\x00"
            b"\x23\x00\x0f\x42\x40"
            b"\x40\x08"
            b"\x41\x02"
            b"\x00"
        )
        meta = tuc.parse_sump_metadata(raw)
        self.assertEqual(meta["name"], "Teensy")
        self.assertEqual(meta["fpga_version"], "V4.2")
        self.assertEqual(meta["sample_memory_bytes"], 4096)
        self.assertEqual(meta["max_sample_rate_hz"], 1_000_000)
        self.assertEqual(meta["probes"], 8)
        self.assertEqual(meta["protocol_version"], 2)

    def test_build_sump_capture_sequence_encodes_cnt_and_run(self) -> None:
        seq = tuc.build_sump_capture_sequence(samples=65536, rate_div=4)
        # 3 x 5-byte commands + 1-byte RUN = 16 bytes
        self.assertEqual(len(seq), 16)
        self.assertEqual(seq[0], tuc.SUMP_FLAGS)
        self.assertEqual(seq[5], tuc.SUMP_DIV)
        self.assertEqual(seq[10], tuc.SUMP_CNT)
        # (65536 / 4) - 1 = 16383 = 0x3FFF -> LE bytes FF, 3F
        self.assertEqual(seq[11:15], b"\xff\x3f\xff\x3f")
        self.assertEqual(seq[-1:], tuc.SUMP_RUN)

    def test_build_sump_capture_sequence_rejects_bad_counts(self) -> None:
        with self.assertRaises(ValueError):
            tuc.build_sump_capture_sequence(samples=5, rate_div=4)
        with self.assertRaises(ValueError):
            tuc.build_sump_capture_sequence(samples=300000, rate_div=4)


if __name__ == "__main__":
    unittest.main()
