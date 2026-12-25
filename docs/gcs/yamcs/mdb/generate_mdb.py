#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2025-2026 Rocket Chip Project
"""Generate CCSDS 660.0-B-2 XTCE Mission Database (rocketchip.xml) from SEDS XML.

Delegates to tools/eds_codegen/gen_eds.py so rocketchip_packets.eds.xml
(CCSDS 876.0-B-1 SEDS) is the single source of truth for:
  - RF Space Packets: 0x001 NavTm, 0x002 DiagTm, 0x003 CmdTc, 0x006 CmdAckTm
  - Format 3 Flight Log Space Packets: 0x010..0x016

Usage:
  python docs/gcs/yamcs/mdb/generate_mdb.py           # write rocketchip.xml
  python docs/gcs/yamcs/mdb/generate_mdb.py --check   # verify rocketchip.xml is up to date
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

REPO_ROOT = Path(__file__).resolve().parents[4]
EDS_DIR = REPO_ROOT / "tools" / "eds_codegen"
if str(EDS_DIR) not in sys.path:
    sys.path.insert(0, str(EDS_DIR))

from gen_eds import build_xtce_system, load_and_validate_seds, render_xtce_xml  # noqa: E402


def build_system():
    pkg = load_and_validate_seds(
        EDS_DIR / "rocketchip_packets.eds.xml",
        EDS_DIR / "seds_subset.xsd",
    )
    return build_xtce_system(pkg)


def render_xml() -> str:
    pkg = load_and_validate_seds(
        EDS_DIR / "rocketchip_packets.eds.xml",
        EDS_DIR / "seds_subset.xsd",
    )
    return render_xtce_xml(pkg)


def main() -> int:
    default_out = Path(__file__).resolve().parent / "rocketchip.xml"
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=default_out)
    ap.add_argument(
        "--check",
        action="store_true",
        help="Exit non-zero if rocketchip.xml differs from generated XTCE",
    )
    args = ap.parse_args()

    rendered = render_xml()
    if args.check:
        if not args.out.exists():
            print(f"MISSING: {args.out}", file=sys.stderr)
            return 1
        existing = args.out.read_text(encoding="utf-8").replace("\r\n", "\n")
        if existing != rendered:
            print(
                f"STALE: {args.out} differs from SEDS-generated XTCE. "
                "Re-run: python tools/eds_codegen/gen_eds.py",
                file=sys.stderr,
            )
            return 1
        print(f"OK: {args.out} matches SEDS XML ({len(rendered)} bytes)")
        return 0

    args.out.write_text(rendered, encoding="utf-8", newline="\n")
    print(f"Wrote {args.out} ({len(rendered)} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
