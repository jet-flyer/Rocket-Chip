#!/usr/bin/env python3
"""Verify that field-image ELFs (ROCKETCHIP_DEV_MODE=OFF) omit dev/inject symbols.

Uses arm-none-eabi-nm -C --defined-only on field ELF(s) and optionally a desk
ELF as a positive control so symbol-matching mistakes cannot silently pass.

Exit codes:
  0  Field ELF is free of forbidden ROCKETCHIP_DEV_MODE-only symbols (and desk
     positive controls matched, if provided).
  1  Forbidden dev symbol leaked, positive control failed, Approach A inject
     symbols found under --strict-prod, or arm-none-eabi-nm failed.
"""
from __future__ import annotations

import argparse
from pathlib import Path
import shutil
import subprocess
import sys
from typing import Iterable, List, Optional, Sequence, Tuple

# Symbols that MUST NOT be linked when ROCKETCHIP_DEV_MODE=OFF (or
# ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER=OFF).
FORBIDDEN_FIELD_PATTERNS: Tuple[str, ...] = (
    "dio_bench_blocks_tx",
    "dio_bench_fifo_depth",
    "dio_bench_pending_tick",
    "dio_bench_toggle_check",
    "rc::dio_bench::",
    "post_tx_lock_format",
    "post_tx_lock_note_poll",
    "rc_os_dev_mode_toggle",
    "AO_RCOS_start_cal_reset",
    "cli_debug_start_eskf_live",
    "pio_backup_timer_",
    "pyro_edge_logger",
    "fd_effect_log_pyro",
    "radio_tx_force",
    "force_tx_timeout",
    "g_core1XipTrapProbe",
    "core1_check_xip_trap_probe",
)

# Positive-control patterns expected in desk ELFs (ROCKETCHIP_DEV_MODE=ON)
# for both Vehicle and Station roles.
DESK_POSITIVE_CONTROLS: Tuple[str, ...] = (
    "dio_bench_toggle_check",
    "rc_os_dev_mode_toggle",
    "AO_RCOS_start_cal_reset",
    "cli_debug_start_eskf_live",
    "post_tx_lock_note_poll",
    "g_core1XipTrapProbe",
)

# Approach A GDB inject symbols (AGENT_WHITEBOARD "First-flight prod strip").
# Informational by default; hard-fail when --strict-prod is passed.
APPROACH_A_PATTERNS: Tuple[str, ...] = (
    "fault_force_",
    "inject_arm_gate",
)


def resolve_binutil(tool: str) -> str:
    """Resolve an arm-none-eabi-* tool via PATH or ~/.pico-sdk/toolchain."""
    found = shutil.which(tool)
    if found:
        return found
    exe = f"{tool}.exe" if sys.platform.startswith("win") else tool
    tc_root = Path.home() / ".pico-sdk" / "toolchain"
    if tc_root.is_dir():
        for bin_dir in sorted(tc_root.glob("*/bin"), reverse=True):
            cand = bin_dir / exe
            if cand.is_file():
                return str(cand)
    raise FileNotFoundError(
        f"Could not find '{tool}' on PATH or under {tc_root}."
    )


def extract_symbol_names(nm_lines: Iterable[str]) -> List[str]:
    """Parse `arm-none-eabi-nm -C --defined-only` output lines to symbol names."""
    names: List[str] = []
    for raw in nm_lines:
        line = raw.strip()
        if not line:
            continue
        parts = line.split(None, 2)
        if len(parts) == 3:
            names.append(parts[2])
        elif len(parts) == 2:
            names.append(parts[1])
    return names


def match_patterns(
    symbols: Sequence[str], patterns: Sequence[str]
) -> List[Tuple[str, str]]:
    """Return sorted (pattern, symbol_name) matches for patterns found in symbols."""
    hits: List[Tuple[str, str]] = []
    seen = set()
    for sym in symbols:
        for pat in patterns:
            if pat in sym and (pat, sym) not in seen:
                seen.add((pat, sym))
                hits.append((pat, sym))
    return sorted(hits)


def analyze_nm_lines(
    field_lines: Iterable[str],
    desk_lines: Optional[Iterable[str]] = None,
    strict_prod: bool = False,
) -> Tuple[bool, List[str]]:
    """Analyze defined symbols from field (and optional desk) nm output.

    Returns (ok, report_lines).
    """
    field_syms = extract_symbol_names(field_lines)
    if not field_syms:
        return False, ["[FAIL] No defined symbols parsed from field ELF."]

    messages: List[str] = []
    ok = True

    forbidden_hits = match_patterns(field_syms, FORBIDDEN_FIELD_PATTERNS)
    if forbidden_hits:
        ok = False
        messages.append(
            f"[FAIL] Found {len(forbidden_hits)} forbidden DEV_MODE symbol(s) in field ELF:"
        )
        for pat, sym in forbidden_hits:
            messages.append(f"  - ({pat}) {sym}")

    if desk_lines is not None:
        desk_syms = extract_symbol_names(desk_lines)
        missing_pos = [
            pat
            for pat in DESK_POSITIVE_CONTROLS
            if not any(pat in sym for sym in desk_syms)
        ]
        if missing_pos:
            ok = False
            messages.append(
                "[FAIL] Desk ELF positive control failed; expected DEV_MODE symbols absent:"
            )
            for pat in missing_pos:
                messages.append(f"  - missing pattern: {pat}")

    approach_a_hits = match_patterns(field_syms, APPROACH_A_PATTERNS)
    if strict_prod and approach_a_hits:
        ok = False
        messages.append(
            f"[FAIL] --strict-prod: {len(approach_a_hits)} Approach A inject symbol(s) still linked:"
        )
        for pat, sym in approach_a_hits:
            messages.append(f"  - ({pat}) {sym}")
    elif approach_a_hits:
        messages.append(
            f"[INFO] Approach A GDB inject symbols linked (expected until prod strip): "
            f"{len(approach_a_hits)}"
        )

    if ok:
        pos_note = " + desk positive control OK" if desk_lines is not None else ""
        messages.append(
            f"[PASS] Field ELF clean of ROCKETCHIP_DEV_MODE-only symbols{pos_note}"
        )
    return ok, messages


def run_nm(nm_bin: str, elf_path: Path) -> List[str]:
    """Run arm-none-eabi-nm -C --defined-only on elf_path."""
    if not elf_path.is_file():
        raise FileNotFoundError(f"ELF not found: {elf_path}")
    proc = subprocess.run(
        [nm_bin, "-C", "--defined-only", str(elf_path)],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    if proc.returncode != 0:
        err = proc.stderr.strip() or proc.stdout.strip()
        raise RuntimeError(f"arm-none-eabi-nm failed on {elf_path}: {err}")
    return proc.stdout.splitlines()


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Verify field-image ELFs omit ROCKETCHIP_DEV_MODE-only symbols."
    )
    parser.add_argument(
        "--field-elf",
        required=True,
        type=Path,
        help="Path to field ELF built with ROCKETCHIP_DEV_MODE=OFF.",
    )
    parser.add_argument(
        "--desk-elf",
        type=Path,
        default=None,
        help="Optional desk ELF (ROCKETCHIP_DEV_MODE=ON) for positive control.",
    )
    parser.add_argument(
        "--strict-prod",
        action="store_true",
        help="Also fail if Approach A fault_force_* / inject_arm_gate symbols are linked.",
    )
    args = parser.parse_args(argv)

    try:
        nm_bin = resolve_binutil("arm-none-eabi-nm")
        field_lines = run_nm(nm_bin, args.field_elf)
        desk_lines = run_nm(nm_bin, args.desk_elf) if args.desk_elf else None
    except (FileNotFoundError, RuntimeError) as exc:
        print(f"check_field_elf_symbols: ERROR: {exc}", file=sys.stderr)
        return 1

    ok, messages = analyze_nm_lines(
        field_lines, desk_lines=desk_lines, strict_prod=args.strict_prod
    )
    print(f"check_field_elf_symbols ({args.field_elf}):")
    for line in messages:
        print(f"  {line}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
