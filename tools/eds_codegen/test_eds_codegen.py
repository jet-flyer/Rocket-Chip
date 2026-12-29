#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Rocket Chip Project
"""SWE-146 unit & negative validation tests for tools/eds_codegen/gen_eds.py."""

from __future__ import annotations

import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest

EDS_DIR = Path(__file__).resolve().parent
REPO_ROOT = EDS_DIR.parents[1]
if str(EDS_DIR) not in sys.path:
    sys.path.insert(0, str(EDS_DIR))

import gen_eds  # noqa: E402


class TestEdsCodegen(unittest.TestCase):
    def setUp(self) -> None:
        self.xsd = EDS_DIR / "seds_subset.xsd"
        self.xml = EDS_DIR / "rocketchip_packets.eds.xml"
        self.base_text = self.xml.read_text(encoding="utf-8")

    def _validate_mutated(self, xml_text: str) -> None:
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "mutated.eds.xml"
            p.write_text(xml_text, encoding="utf-8")
            gen_eds.load_and_validate_seds(p, self.xsd)

    def test_production_seds_validates_and_matches_committed(self) -> None:
        pkg = gen_eds.load_and_validate_seds(self.xml, self.xsd)
        self.assertEqual(pkg.name, "RocketChip")
        outputs = gen_eds.generate_all(REPO_ROOT)
        for path, expected in outputs.items():
            self.assertTrue(path.exists(), f"Missing generated file: {path}")
            actual = path.read_text(encoding="utf-8").replace("\r\n", "\n")
            self.assertEqual(actual, expected, f"Stale generated file: {path}")

    def test_generation_record_contains_all_hashes(self) -> None:
        rec = json.loads((EDS_DIR / "GENERATION_RECORD.json").read_text(encoding="utf-8"))
        self.assertEqual(rec["schema"], "NPR-7150.2D-SWE-146-generation-record/v1")
        self.assertIn("CCSDS 876.0-B-1", rec["standards"])
        self.assertIn("CCSDS 660.0-B-2", rec["standards"])
        self.assertIn("tools/eds_codegen/rocketchip_packets.eds.xml", rec["inputs"])
        self.assertIn("src/logging/log_ccsds_codecs_gen.h", rec["outputs"])
        self.assertIn("src/logging/log_ccsds_codecs_gen.cpp", rec["outputs"])
        self.assertIn("src/starcom_adapt/rf_ccsds_codecs_gen.h", rec["outputs"])
        self.assertIn("src/starcom_adapt/rf_ccsds_codecs_gen.cpp", rec["outputs"])
        self.assertIn("docs/gcs/yamcs/mdb/rocketchip.xml", rec["outputs"])
        self.assertIn("scripts/log_format3_spec_gen.py", rec["outputs"])

    def test_rf_sdu_byte_sizes_match_rc_sdu_codecs(self) -> None:
        """Pin exact byte sizes of 0x001, 0x002, 0x003, 0x006 against rc_sdu_codecs.h."""
        sys.path.insert(0, str(REPO_ROOT / "scripts"))
        import log_format3_spec_gen as spec  # noqa: E402

        self.assertEqual(struct.calcsize(spec.APID_SPECS[0x001]["struct_fmt"]), 51)
        self.assertEqual(struct.calcsize(spec.APID_SPECS[0x002]["struct_fmt"]), 37)
        self.assertEqual(struct.calcsize(spec.APID_SPECS[0x003]["struct_fmt"]), 24)
        self.assertEqual(struct.calcsize(spec.APID_SPECS[0x006]["struct_fmt"]), 6)
        self.assertEqual(struct.calcsize(spec.APID_SPECS[0x010]["struct_fmt"]), 38)
        self.assertEqual(struct.calcsize(spec.APID_SPECS[0x011]["struct_fmt"]), 12)
        self.assertEqual(struct.calcsize(spec.APID_SPECS[0x011]["list_elem_fmt"]), 13)
        self.assertEqual(struct.calcsize(spec.APID_SPECS[0x012]["struct_fmt"]), 14)
        self.assertEqual(struct.calcsize(spec.APID_SPECS[0x013]["struct_fmt"]), 12)
        self.assertEqual(struct.calcsize(spec.APID_SPECS[0x014]["struct_fmt"]), 44)
        self.assertEqual(struct.calcsize(spec.APID_SPECS[0x015]["struct_fmt"]), 11)
        self.assertEqual(struct.calcsize(spec.APID_SPECS[0x016]["struct_fmt"]), 58)

    def test_rejects_xsd_schema_violation(self) -> None:
        bad = self.base_text.replace("<EntryList>", "<BogusElement/><EntryList>", 1)
        with self.assertRaises(gen_eds.SedsValidationError) as ctx:
            self._validate_mutated(bad)
        self.assertIn("XSD validation failed", str(ctx.exception))

    def test_rejects_876_float_precision_size_mismatch(self) -> None:
        bad = self.base_text.replace(
            'encodingAndPrecision="IEEE754_2008_single" sizeInBits="32"',
            'encodingAndPrecision="IEEE754_2008_single" sizeInBits="64"',
        )
        with self.assertRaises(gen_eds.SedsValidationError) as ctx:
            self._validate_mutated(bad)
        self.assertIn("4.7.2.11", str(ctx.exception))

    def test_rejects_876_duplicate_entry_across_basetype(self) -> None:
        bad = self.base_text.replace(
            '<Entry name="baro_pressure_pa" type="Float32" unit="Pa"/>',
            '<Entry name="ccsds_apid" type="UInt16"/>',
        )
        with self.assertRaises(gen_eds.SedsValidationError) as ctx:
            self._validate_mutated(bad)
        self.assertIn("3.10.16", str(ctx.exception))

    def test_rejects_876_missing_list_length_field(self) -> None:
        bad = self.base_text.replace(
            'listLengthField="imu_sample_count"',
            'listLengthField="nonexistent_len"',
        )
        with self.assertRaises(gen_eds.SedsValidationError) as ctx:
            self._validate_mutated(bad)
        self.assertIn("3.10.20", str(ctx.exception))

    def test_rejects_133_idle_apid_0x7ff(self) -> None:
        bad = self.base_text.replace(
            '<ValueConstraint entry="ccsds_apid" value="22"/>',
            '<ValueConstraint entry="ccsds_apid" value="2047"/>',
        )
        with self.assertRaises(gen_eds.SedsValidationError) as ctx:
            self._validate_mutated(bad)
        self.assertIn("0x7FF", str(ctx.exception))

    def test_rejects_log_packet_exceeding_spg1_page(self) -> None:
        bad = self.base_text.replace('maxCount="14"', 'maxCount="20"')
        with self.assertRaises(gen_eds.SedsValidationError) as ctx:
            self._validate_mutated(bad)
        self.assertIn("exceeds SPG1 payload", str(ctx.exception))

    def test_mutant_in_seds_changes_generated_output(self) -> None:
        mutated = self.base_text.replace(
            '<Entry name="baro_temp_c" type="Float32" unit="degC"/>',
            '<Entry name="baro_temp_c" type="Int32" unit="degC"/>',
        )
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "mut.eds.xml"
            p.write_text(mutated, encoding="utf-8")
            pkg_orig = gen_eds.load_and_validate_seds(self.xml, self.xsd)
            pkg_mut = gen_eds.load_and_validate_seds(p, self.xsd)
            self.assertNotEqual(
                gen_eds.render_cpp_source(pkg_orig),
                gen_eds.render_cpp_source(pkg_mut),
            )
            self.assertNotEqual(
                gen_eds.render_xtce_xml(pkg_orig),
                gen_eds.render_xtce_xml(pkg_mut),
            )


if __name__ == "__main__":
    unittest.main()
