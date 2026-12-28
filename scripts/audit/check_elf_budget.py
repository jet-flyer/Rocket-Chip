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
RP2350_XIP_BASE = 0x10000000
# Must match kFlashFirmwareReserve / kFlashLogStart in include/rocketchip/flash_layout.h.
DEFAULT_FLASH_LOG_START_OFFSET = 512 * 1024
DEFAULT_WARN_SRAM_PCT = 75.0
DEFAULT_MAX_SRAM_PCT = 85.0
DEFAULT_MAX_FLASH_BYTES = 2 * 1024 * 1024


@dataclass(frozen=True)
class ElfSize:
    filename: str
    text: int
    data: int
    bss: int
    flash_binary_end: Optional[int] = None
    sram_data_bytes: Optional[int] = None

    @property
    def flash_bytes(self) -> int:
        return self.text + self.data

    @property
    def sram_bytes(self) -> int:
        data_term = self.sram_data_bytes if self.sram_data_bytes is not None else self.data
        return data_term + self.bss

    @property
    def sram_pct(self) -> float:
        return (self.sram_bytes * 100.0) / RP2350_SRAM_BYTES

    @property
    def flash_pct(self) -> float:
        return (self.flash_bytes * 100.0) / RP2350_FLASH_WINDOW_BYTES

    @property
    def flash_binary_end_offset(self) -> Optional[int]:
        if self.flash_binary_end is None:
            return None
        return self.flash_binary_end - RP2350_XIP_BASE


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


def parse_nm_layout(nm_output: str) -> Tuple[int, Optional[int]]:
    """Extract (__flash_binary_end, __data_end__ - __data_start__) from nm output."""
    flash_end: Optional[int] = None
    data_start: Optional[int] = None
    data_end: Optional[int] = None
    for raw in nm_output.splitlines():
        parts = raw.strip().split()
        if len(parts) < 3:
            continue
        sym = parts[2]
        if sym in ("__flash_binary_end", "__data_start__", "__data_end__"):
            try:
                val = int(parts[0], 16)
            except ValueError as exc:
                raise ValueError(f"Malformed {sym} address in line: {raw!r}") from exc
            if sym == "__flash_binary_end":
                flash_end = val
            elif sym == "__data_start__":
                data_start = val
            elif sym == "__data_end__":
                data_end = val
    if flash_end is None:
        raise ValueError("Symbol '__flash_binary_end' not found in nm output.")
    sram_data = (
        (data_end - data_start)
        if (data_start is not None and data_end is not None and data_end >= data_start)
        else None
    )
    return flash_end, sram_data


def parse_flash_binary_end(nm_output: str) -> int:
    """Extract the __flash_binary_end address from arm-none-eabi-nm output."""
    flash_end, _ = parse_nm_layout(nm_output)
    return flash_end


def run_nm_layout(nm_bin: str, elf: Path) -> Tuple[int, Optional[int]]:
    """Run arm-none-eabi-nm on one ELF and return (flash_end, sram_data_bytes)."""
    if not elf.is_file():
        raise FileNotFoundError(f"ELF not found: {elf}")
    proc = subprocess.run(
        [nm_bin, str(elf)],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    if proc.returncode != 0:
        err = proc.stderr.strip() or proc.stdout.strip()
        raise RuntimeError(f"arm-none-eabi-nm failed on {elf}: {err}")
    return parse_nm_layout(proc.stdout)


def evaluate_sizes(
    rows: Sequence[ElfSize],
    warn_sram_pct: float = DEFAULT_WARN_SRAM_PCT,
    max_sram_pct: float = DEFAULT_MAX_SRAM_PCT,
    max_flash_bytes: int = DEFAULT_MAX_FLASH_BYTES,
    flash_log_start_offset: int = DEFAULT_FLASH_LOG_START_OFFSET,
) -> Tuple[bool, List[str]]:
    """Evaluate parsed ELF sizes against budgets. Returns (ok, lines)."""
    lines: List[str] = []
    ok = True
    for row in rows:
        tag = "OK"
        end_off = row.flash_binary_end_offset
        log_overlap = end_off is not None and (
            end_off < 0 or end_off >= flash_log_start_offset
        )
        if (
            row.sram_pct > max_sram_pct
            or row.flash_bytes > max_flash_bytes
            or log_overlap
        ):
            tag = "FAIL"
            ok = False
        elif row.sram_pct > warn_sram_pct:
            tag = "WARN"
        end_note = ""
        if end_off is not None:
            end_note = (
                f"  End=0x{row.flash_binary_end:08x} "
                f"({end_off / 1024.0:.1f} KiB / "
                f"{flash_log_start_offset / 1024.0:.0f} KiB log-start)"
            )
            if log_overlap:
                end_note += " [OVERLAPS kFlashLogStart!]"
        data_disp = row.sram_data_bytes if row.sram_data_bytes is not None else row.data
        lines.append(
            f"[{tag}] {row.filename}: "
            f"Flash={row.flash_bytes / 1024.0:.1f} KiB ({row.flash_pct:.1f}% of 4 MiB)  "
            f"SRAM={row.sram_bytes / 1024.0:.1f} KiB ({row.sram_pct:.1f}% of 520 KiB; "
            f"text={row.text} data={data_disp} bss={row.bss}){end_note}"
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
    parser.add_argument(
        "--flash-log-start-offset",
        type=int,
        default=DEFAULT_FLASH_LOG_START_OFFSET,
        help="Fail if __flash_binary_end reaches or exceeds XIP_BASE + offset.",
    )
    args = parser.parse_args(argv)

    try:
        size_bin = resolve_binutil("arm-none-eabi-size")
        nm_bin = resolve_binutil("arm-none-eabi-nm")
        raw = run_size(size_bin, args.elfs)
        parsed = parse_size_output(raw)
        if len(parsed) != len(args.elfs):
            raise ValueError(
                f"Expected {len(args.elfs)} size rows, got {len(parsed)}"
            )
        rows = []
        for row, elf in zip(parsed, args.elfs):
            flash_end, sram_data = run_nm_layout(nm_bin, elf)
            rows.append(
                ElfSize(
                    filename=row.filename,
                    text=row.text,
                    data=row.data,
                    bss=row.bss,
                    flash_binary_end=flash_end,
                    sram_data_bytes=sram_data,
                )
            )
    except (FileNotFoundError, RuntimeError, ValueError) as exc:
        print(f"check_elf_budget: ERROR: {exc}", file=sys.stderr)
        return 1

    ok, lines = evaluate_sizes(
        rows,
        warn_sram_pct=args.warn_sram_pct,
        max_sram_pct=args.max_sram_pct,
        max_flash_bytes=args.max_flash_bytes,
        flash_log_start_offset=args.flash_log_start_offset,
    )
    for line in lines:
        print(line)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
