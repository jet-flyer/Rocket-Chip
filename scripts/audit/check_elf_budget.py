#!/usr/bin/env python3
"""Lightweight RP2350 Flash/SRAM budget check from arm-none-eabi-size.

Prints a compact one-line summary per ELF and warns/fails against RP2350
Feather/Fruit Jam SRAM (520 KiB) and flash headroom ceilings.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import shutil
import subprocess
import sys
from typing import List, Optional, Sequence, Tuple

RP2350_SRAM_BYTES = 520 * 1024
RP2350_FLASH_WINDOW_BYTES = 4 * 1024 * 1024
DEFAULT_WARN_SRAM_PCT = 75.0
DEFAULT_MAX_SRAM_PCT = 85.0
DEFAULT_MAX_FLASH_BYTES = 2 * 1024 * 1024


@dataclass(frozen=True)
class ElfSize:
    filename: str
    text: int
    data: int
    bss: int

    @property
    def flash_bytes(self) -> int:
        return self.text + self.data

    @property
    def sram_bytes(self) -> int:
        return self.data + self.bss

    @property
    def sram_pct(self) -> float:
        return (self.sram_bytes * 100.0) / RP2350_SRAM_BYTES

    @property
    def flash_pct(self) -> float:
        return (self.flash_bytes * 100.0) / RP2350_FLASH_WINDOW_BYTES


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


def parse_size_output(text: str) -> List[ElfSize]:
    """Parse standard Berkeley output from arm-none-eabi-size."""
    rows: List[ElfSize] = []
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("text"):
            continue
        parts = line.split(None, 5)
        if len(parts) < 6:
            raise ValueError(f"Malformed arm-none-eabi-size line: {raw!r}")
        try:
            text_b = int(parts[0])
            data_b = int(parts[1])
            bss_b = int(parts[2])
        except ValueError as exc:
            raise ValueError(f"Non-integer size fields in line: {raw!r}") from exc
        rows.append(ElfSize(filename=parts[5], text=text_b, data=data_b, bss=bss_b))
    if not rows:
        raise ValueError("No ELF size rows found in arm-none-eabi-size output.")
    return rows


def evaluate_sizes(
    rows: Sequence[ElfSize],
    warn_sram_pct: float = DEFAULT_WARN_SRAM_PCT,
    max_sram_pct: float = DEFAULT_MAX_SRAM_PCT,
    max_flash_bytes: int = DEFAULT_MAX_FLASH_BYTES,
) -> Tuple[bool, List[str]]:
    """Evaluate parsed ELF sizes against budgets. Returns (ok, lines)."""
    lines: List[str] = []
    ok = True
    for row in rows:
        tag = "OK"
        if row.sram_pct > max_sram_pct or row.flash_bytes > max_flash_bytes:
            tag = "FAIL"
            ok = False
        elif row.sram_pct > warn_sram_pct:
            tag = "WARN"
        lines.append(
            f"[{tag}] {row.filename}: "
            f"Flash={row.flash_bytes / 1024.0:.1f} KiB ({row.flash_pct:.1f}% of 4 MiB)  "
            f"SRAM={row.sram_bytes / 1024.0:.1f} KiB ({row.sram_pct:.1f}% of 520 KiB; "
            f"text={row.text} data={row.data} bss={row.bss})"
        )
    return ok, lines


def run_size(size_bin: str, elfs: Sequence[Path]) -> str:
    """Run arm-none-eabi-size on one or more ELF files."""
    for elf in elfs:
        if not elf.is_file():
            raise FileNotFoundError(f"ELF not found: {elf}")
    proc = subprocess.run(
        [size_bin, *[str(p) for p in elfs]],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    if proc.returncode != 0:
        err = proc.stderr.strip() or proc.stdout.strip()
        raise RuntimeError(f"arm-none-eabi-size failed: {err}")
    return proc.stdout


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Check RP2350 Flash/SRAM budget from arm-none-eabi-size."
    )
    parser.add_argument("elfs", nargs="+", type=Path, help="ELF file paths.")
    parser.add_argument(
        "--warn-sram-pct", type=float, default=DEFAULT_WARN_SRAM_PCT
    )
    parser.add_argument(
        "--max-sram-pct", type=float, default=DEFAULT_MAX_SRAM_PCT
    )
    parser.add_argument(
        "--max-flash-bytes", type=int, default=DEFAULT_MAX_FLASH_BYTES
    )
    args = parser.parse_args(argv)

    try:
        size_bin = resolve_binutil("arm-none-eabi-size")
        raw = run_size(size_bin, args.elfs)
        rows = parse_size_output(raw)
    except (FileNotFoundError, RuntimeError, ValueError) as exc:
        print(f"check_elf_budget: ERROR: {exc}", file=sys.stderr)
        return 1

    ok, lines = evaluate_sizes(
        rows,
        warn_sram_pct=args.warn_sram_pct,
        max_sram_pct=args.max_sram_pct,
        max_flash_bytes=args.max_flash_bytes,
    )
    for line in lines:
        print(line)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
