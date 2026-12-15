#!/usr/bin/env python3
"""A/B drift check: committed board_expected_hw_gen.h vs board_profiles.json.

Host ctest: scripts_board_expected_hw.
"""
from __future__ import annotations

import difflib
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
GEN = ROOT / "scripts" / "generate_board_expected_hw.py"
SRC = ROOT / "scripts" / "ci" / "board_profiles.json"
COMMITTED = ROOT / "include" / "rocketchip" / "board_expected_hw_gen.h"


def _norm(p: Path) -> bytes:
    return p.read_bytes().replace(b"\r\n", b"\n")


def main() -> int:
    with tempfile.TemporaryDirectory() as td:
        fresh = Path(td) / COMMITTED.name
        r = subprocess.run(
            [sys.executable, str(GEN), "--input", str(SRC), "--output", str(fresh)],
            cwd=str(ROOT),
            capture_output=True,
            text=True,
            check=False,
        )
        if r.returncode != 0:
            sys.stderr.write(r.stdout + r.stderr)
            return r.returncode

        a = _norm(COMMITTED)
        b = _norm(fresh)
        if a == b:
            print(f"OK {COMMITTED.relative_to(ROOT).as_posix()}")
            return 0

        print("DRIFT: board_expected_hw_gen.h != generate_board_expected_hw(board_profiles.json)")
        for line in difflib.unified_diff(
            a.decode("utf-8").splitlines(True),
            b.decode("utf-8").splitlines(True),
            fromfile="committed/board_expected_hw_gen.h",
            tofile="generated/board_expected_hw_gen.h",
            n=3,
        ):
            sys.stdout.write(line)
        print("Re-run: python scripts/generate_board_expected_hw.py")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
