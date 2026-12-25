#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Rocket Chip Project
"""C++ -> Python -> XTCE 1.2 Format 3 SPG1 golden round-trip test.

Runs emit_sdu_vectors --emit-format3-pages to produce a real C++ Format 3 SPG1
binary (2 valid pages + 1 torn page), decodes it via scripts/decode_flight_log.py
into CSV + raw .ccsds stream, and verifies every exported Space Packet decodes
cleanly against docs/gcs/yamcs/mdb/rocketchip.xml (CCSDS 660.0-B-2 XTCE 1.2).
"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path
import struct
import subprocess
import sys
import tempfile

REPO_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_DIR = REPO_ROOT / "scripts"
YAMCS_TESTS = REPO_ROOT / "docs" / "gcs" / "yamcs" / "tests"
for p in (SCRIPTS_DIR, YAMCS_TESTS):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import decode_flight_log as dfl  # noqa: E402
import verify_xtce_parity as vxp  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--emitter", type=Path, required=True)
    args = ap.parse_args()

    with tempfile.TemporaryDirectory() as td:
        tdir = Path(td)
        bin_path = tdir / "flight_v3.bin"
        csv_path = tdir / "flight_v3.csv"
        ccsds_path = tdir / "flight_v3.ccsds"

        subprocess.run(
            [str(args.emitter), "--emit-format3-pages", str(bin_path)],
            check=True,
        )
        raw = bin_path.read_bytes()
        assert len(raw) == 3 * dfl.SPG1_PAGE_BYTES, f"Expected 3 pages, got {len(raw)} B"
        assert dfl.is_spg1_stream(raw)

        # Verify binary LOGDUMP BEGIN/END + CRC-32 framing matches log_page_download.cpp
        stream_crc = dfl.crc32(raw)
        framed = (
            f"LOGDUMP BEGIN 1 3 {len(raw)}\n".encode("ascii")
            + raw
            + f"LOGDUMP END {stream_crc:08X}\n".encode("ascii")
        )
        assert dfl.parse_logdump_binary(framed) == raw

        stats = dfl.decode_spg1_pages(raw, str(csv_path), str(ccsds_path))
        assert stats["valid_pages"] == 2, stats
        assert stats["torn_pages"] == 1, stats
        assert stats["bad_pages"] == 0, stats
        assert stats["packets"] == 7, stats  # 5 on page 0 + 2 on page 1
        assert stats["sessions"][1]["imu_samples"] == 3, stats
        assert stats["sessions"][1]["baro"] == 1, stats
        assert stats["sessions"][1]["events"] == 1, stats

        with csv_path.open("r", encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        assert len(rows) == 9, f"Expected 9 CSV rows (3 IMU samples + 6 other pkts), got {len(rows)}"
        assert rows[0]["packet_name"] == "LogSessionTm"
        assert rows[0]["fw_git_hash"] == "0x0B92453A"
        assert rows[3]["event_name"] == "TRIGGER_FIRED"

        # Cross-verify every exported raw Space Packet against XTCE 1.2 XML!
        xtce_path = REPO_ROOT / "docs" / "gcs" / "yamcs" / "mdb" / "rocketchip.xml"
        types, params, containers = vxp.parse_xtce(xtce_path)
        ccsds_bytes = ccsds_path.read_bytes()
        pos = 0
        decoded_containers: list[str] = []
        while pos < len(ccsds_bytes):
            _w0, _w1, data_len = struct.unpack_from(">HHH", ccsds_bytes, pos)
            pkt_len = 6 + data_len + 1
            pkt = ccsds_bytes[pos:pos + pkt_len]
            pos += pkt_len
            cname, _vals = vxp.decode_with_xtce(pkt, types, params, containers)
            decoded_containers.append(cname)

        expected_containers = [
            "LogSessionTm",
            "LogBaroTm",
            "LogMagTm",
            "LogEventTm",
            "LogStatusTm",
            "LogImuBatchTm",
            "LogDiagTier2Tm",
        ]
        assert decoded_containers == expected_containers, (
            f"XTCE stream mismatch: {decoded_containers} != {expected_containers}"
        )

    print("FORMAT 3 C++ -> PYTHON -> XTCE ROUND-TRIP PASS (7 packets, 2 valid + 1 torn page)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
