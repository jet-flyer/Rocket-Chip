#!/usr/bin/env python3
"""Holzmann Power-of-Ten Rule 4 + JSF AV Rule 3 function length and CC check.

Formats a copy of each target C/C++ file into K&R style with clang-format
(in-memory stdin/stdout — never modifies source files), then measures NLOC
(comments and blank lines stripped) and McCabe cyclomatic complexity with
lizard.

Usage:
  python scripts/audit/check_function_size_lizard.py [files...]
  python scripts/audit/check_function_size_lizard.py --strict-review [files...]
  python scripts/audit/check_function_size_lizard.py --no-exceptions [files...]

Exit codes:
  0: No FAIL violations (and no REVIEW violations under --strict-review).
  1: One or more FAIL violations (or REVIEW violations under --strict-review).
  2: Missing dependency (lizard or clang-format) or usage error.
"""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys

try:
    import lizard
except ImportError:
    print(
        "check_function_size_lizard: python package 'lizard' is required "
        "(install via: python -m pip install lizard).",
        file=sys.stderr,
    )
    sys.exit(2)


# Power of Ten Rule 4: K&R formatting with comments and blanks stripped.
K_AND_R_STYLE = (
    "{BasedOnStyle: LLVM, "
    "BreakBeforeBraces: Attach, "
    "AllowShortFunctionsOnASingleLine: None, "
    "AllowShortIfStatementsOnASingleLine: Never, "
    "AllowShortLoopsOnASingleLine: false, "
    "AllowShortCaseLabelsOnASingleLine: false, "
    "ColumnLimit: 120}"
)

DEFAULT_WARN_NLOC = 60
DEFAULT_FAIL_NLOC = 70
DEFAULT_MAX_CC = 20

# Recorded STARS exception: the 4 generated Prox-1 half-duplex handlers
# (Root, S50, S60, S61) in src/starcom_adapt/prox_gen/Prox.c.
RECORDED_STARS_EXCEPTIONS: dict[str, set[str]] = {
    "src/starcom_adapt/prox_gen/Prox.c": {
        "Prox_HalfDuplex",
        "Prox_HalfDuplex_S50_DataServicesSend",
        "Prox_HalfDuplex_S60_DataServicesReceive",
        "Prox_HalfDuplex_S61_AwaitingFirstFrame",
    }
}


def find_clang_format(explicit: str | None = None) -> str | None:
    """Resolve clang-format executable across OSes without silent fallback."""
    candidates: list[str] = []
    if explicit:
        candidates.append(explicit)
    env_cf = os.environ.get("CLANG_FORMAT")
    if env_cf:
        candidates.append(env_cf)
    which_cf = shutil.which("clang-format")
    if which_cf:
        candidates.append(which_cf)
    if os.name == "nt":
        # Windows-only fallback path (standard LLVM installer location).
        win_cf = Path("C:/Program Files/LLVM/bin/clang-format.exe")
        if win_cf.is_file():
            candidates.append(str(win_cf))
    for c in candidates:
        p = Path(c)
        if p.is_file() or shutil.which(c):
            return c
    return None


def default_repo_files(repo_root: Path) -> list[Path]:
    """Default scope: tracked src/**/*.(cpp|c) (minus exemptions) + starcom/src/ccsds/*.cpp."""
    cp = subprocess.run(
        ["git", "ls-files", "src/*.cpp", "src/*.c", "starcom/src/ccsds/*.cpp"],
        cwd=str(repo_root),
        capture_output=True,
        text=True,
        check=False,
    )
    if cp.returncode != 0:
        return []
    files: list[Path] = []
    for rel in sorted(cp.stdout.splitlines()):
        rel_norm = rel.replace("\\", "/").strip()
        if not rel_norm:
            continue
        if rel_norm.startswith("src/cli/") or rel_norm.endswith("/eskf_codegen.cpp") or rel_norm == "eskf_codegen.cpp":
            continue
        files.append(repo_root / rel_norm)
    return files


def format_kr_copy(file_path: Path, clang_format: str) -> str:
    """Format file contents into a K&R temporary copy via clang-format stdin/stdout."""
    raw = file_path.read_text(encoding="utf-8", errors="replace")
    cp = subprocess.run(
        [
            clang_format,
            f"--style={K_AND_R_STYLE}",
            f"--assume-filename={file_path.as_posix()}",
        ],
        input=raw,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    if cp.returncode != 0:
        raise RuntimeError(f"clang-format failed on {file_path}: {cp.stderr.strip()}")
    return cp.stdout


def rel_key(file_path: Path, repo_root: Path) -> str:
    try:
        return file_path.resolve().relative_to(repo_root.resolve()).as_posix()
    except ValueError:
        return file_path.as_posix()


def analyze_file(
    file_path: Path,
    repo_root: Path,
    clang_format: str,
    warn_nloc: int,
    fail_nloc: int,
    max_cc: int,
    use_exceptions: bool,
) -> tuple[int, int, int, list[str]]:
    """Return (fail_count, review_count, exempt_count, output_lines)."""
    formatted = format_kr_copy(file_path, clang_format)
    rel = rel_key(file_path, repo_root)
    result = lizard.analyze_file.analyze_source_code(rel, formatted)

    exempt_names = RECORDED_STARS_EXCEPTIONS.get(rel, set()) if use_exceptions else set()
    fails = 0
    reviews = 0
    exempts = 0
    lines: list[str] = []

    for fn in result.function_list:
        over_fail_nloc = fn.nloc > fail_nloc
        over_warn_nloc = fn.nloc > warn_nloc
        over_cc = fn.cyclomatic_complexity > max_cc
        if not (over_warn_nloc or over_cc):
            continue

        msg_tail = (
            f"{rel}:{fn.start_line}: {fn.name} "
            f"(K&R nloc={fn.nloc}, cc={fn.cyclomatic_complexity})"
        )
        if fn.name in exempt_names:
            exempts += 1
            lines.append(f"[EXEMPT] {msg_tail} [recorded STARS handler exception]")
            continue

        if over_fail_nloc or over_cc:
            fails += 1
            reasons: list[str] = []
            if over_fail_nloc:
                reasons.append(f"nloc>{fail_nloc}")
            if over_cc:
                reasons.append(f"cc>{max_cc}")
            lines.append(f"[FAIL]   {msg_tail} [{', '.join(reasons)}]")
        else:
            reviews += 1
            lines.append(
                f"[REVIEW] {msg_tail} [nloc {warn_nloc + 1}..{fail_nloc} review band]"
            )

    return fails, reviews, exempts, lines


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Holzmann K&R NLOC + lizard CC check")
    ap.add_argument("files", nargs="*", help="C/C++ files to check (default: tracked flight/starcom sources)")
    ap.add_argument("--repo-root", type=Path, default=Path(__file__).resolve().parents[2])
    ap.add_argument("--clang-format", default=None, help="Explicit clang-format path")
    ap.add_argument("--warn-nloc", type=int, default=DEFAULT_WARN_NLOC)
    ap.add_argument("--fail-nloc", type=int, default=DEFAULT_FAIL_NLOC)
    ap.add_argument("--max-cc", type=int, default=DEFAULT_MAX_CC)
    ap.add_argument("--strict-review", action="store_true", help="Treat REVIEW band as failure")
    ap.add_argument("--no-exceptions", action="store_true", help="Disable recorded STARS handler exceptions")
    args = ap.parse_args(argv)

    cf = find_clang_format(args.clang_format)
    if not cf:
        print(
            "check_function_size_lizard: clang-format not found (set CLANG_FORMAT or install LLVM).",
            file=sys.stderr,
        )
        return 2

    if args.files:
        targets = [
            Path(f) if Path(f).is_absolute() else (args.repo_root / f)
            for f in args.files
        ]
    else:
        targets = default_repo_files(args.repo_root)

    if not targets:
        print("check_function_size_lizard: no target files found.", file=sys.stderr)
        return 2

    total_fails = 0
    total_reviews = 0
    total_exempts = 0
    for fp in targets:
        if not fp.is_file():
            print(f"check_function_size_lizard: missing file {fp}", file=sys.stderr)
            return 2
        f, r, e, lines = analyze_file(
            fp,
            args.repo_root,
            cf,
            args.warn_nloc,
            args.fail_nloc,
            args.max_cc,
            use_exceptions=not args.no_exceptions,
        )
        total_fails += f
        total_reviews += r
        total_exempts += e
        for ln in lines:
            print(ln)

    print(
        f"check_function_size_lizard: scanned {len(targets)} file(s): "
        f"fail={total_fails} review={total_reviews} exempt={total_exempts} "
        f"(limits: warn_nloc>{args.warn_nloc}, fail_nloc>{args.fail_nloc}, max_cc>{args.max_cc})"
    )
    if total_fails > 0 or (args.strict_review and total_reviews > 0):
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
