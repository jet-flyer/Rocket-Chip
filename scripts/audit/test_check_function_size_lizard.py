#!/usr/bin/env python3
"""Unit tests (positive & negative controls) for check_function_size_lizard.py."""
from __future__ import annotations

from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_function_size_lizard as checker  # noqa: E402


REPO_ROOT = Path(__file__).resolve().parents[2]


class CheckFunctionSizeLizardTest(unittest.TestCase):
    def test_commented_85_raw_line_function_passes(self) -> None:
        # 50+ comment/blank lines + ~25 code statements => raw lines > 75, K&R NLOC <= 55.
        lines = ["int well_commented_fn(int a) {"]
        lines.append("  int acc = 0;")
        for i in range(55):
            lines.append(f"  // Explanation line {i}: document why step runs.")
            if i % 3 == 0:
                lines.append(f"  acc += (a + {i});")
        lines.append("  return acc;")
        lines.append("}")
        src = "\n".join(lines) + "\n"
        self.assertGreater(len(lines), 75)

        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "commented.cpp"
            p.write_text(src, encoding="utf-8")
            rc = checker.main(["--repo-root", td, str(p)])
            self.assertEqual(rc, 0)

    def test_crammed_one_liner_fails_after_kr_reformat(self) -> None:
        # Raw file is 3 lines, but expands to >70 K&R NLOC after clang-format.
        stmts = " ".join(f"if (x == {i}) {{ y += {i}; }}" for i in range(28))
        src = f"int crammed(int x) {{\n  int y = 0; {stmts} return y;\n}}\n"
        self.assertLess(len(src.splitlines()), 10)

        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "crammed.cpp"
            p.write_text(src, encoding="utf-8")
            # cc <= 29 so make sure max-cc=50 isolates the K&R NLOC failure.
            rc = checker.main(["--repo-root", td, "--max-cc", "50", str(p)])
            self.assertEqual(rc, 1)

    def test_review_band_warns_by_default_and_fails_strict(self) -> None:
        # 63 statements -> NLOC in 61..70 review band.
        body = "\n".join(f"  acc += {i};" for i in range(62))
        src = f"int medium_fn(int acc) {{\n{body}\n  return acc;\n}}\n"

        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "review.cpp"
            p.write_text(src, encoding="utf-8")
            self.assertEqual(checker.main(["--repo-root", td, str(p)]), 0)
            self.assertEqual(checker.main(["--repo-root", td, "--strict-review", str(p)]), 1)

    def test_cyclomatic_complexity_over_20_fails(self) -> None:
        cases = "\n".join(f"    case {i}: return {i + 1};" for i in range(22))
        src = (
            "int high_cc(int k) {\n"
            "  switch (k) {\n"
            f"{cases}\n"
            "    default: return 0;\n"
            "  }\n"
            "}\n"
        )
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "high_cc.cpp"
            p.write_text(src, encoding="utf-8")
            self.assertEqual(checker.main(["--repo-root", td, str(p)]), 1)

    def test_stars_recorded_exception_passes_default_and_reviews_or_fails_without(self) -> None:
        prox_c = REPO_ROOT / "src/starcom_adapt/prox_gen/Prox.c"
        if not prox_c.is_file():
            self.skipTest("Prox.c not present")
        # Default allows recorded 4 STARS handlers (pass 0); --no-exceptions + --strict-review catches them (1).
        self.assertEqual(
            checker.main(["--repo-root", str(REPO_ROOT), str(prox_c)]),
            0,
        )
        self.assertEqual(
            checker.main(
                ["--repo-root", str(REPO_ROOT), "--no-exceptions", "--strict-review", str(prox_c)]
            ),
            1,
        )


if __name__ == "__main__":
    unittest.main()
