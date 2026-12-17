#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2025-2026 Rocket Chip Project
"""Extract DCLK-synchronous FSK bits and timing metrics from sigrok/PulseView CSV exports."""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
from pathlib import Path
from typing import Any

CCSDS_ACQ_WORD = 0x352EF853
CCSDS_ASM_24 = 0xFAF320

_SAMPLE_RATE_RE = re.compile(
    r"^\s*;\s*Samplerate\s*:\s*([0-9]+(?:\.[0-9]+)?)\s*([kKmMgG]?[Hh][Zz])?\s*$"
)


def parse_sample_rate_hz(line: str) -> float | None:
    """Parse a '; Samplerate: ...' comment line into Hz, or return None."""
    match = _SAMPLE_RATE_RE.match(line)
    if not match:
        return None
    value = float(match.group(1))
    unit = (match.group(2) or "hz").lower()
    scale = {"hz": 1.0, "khz": 1e3, "mhz": 1e6, "ghz": 1e9}.get(unit)
    return value * scale if scale is not None else None


def resolve_column_index(header: list[str], spec: str) -> int:
    """Resolve a column by exact name (case-insensitive) or 0-based index."""
    trimmed = [col.strip() for col in header]
    lowered = [col.lower() for col in trimmed]
    spec_low = spec.strip().lower()
    if spec_low in lowered:
        return lowered.index(spec_low)
    if spec.strip().isdigit():
        idx = int(spec.strip())
        if 0 <= idx < len(trimmed):
            return idx
    raise ValueError(f"Column '{spec}' not found in CSV header {trimmed}")


def load_sigrok_csv(
    lines: list[str], dclk_col: str, data_col: str
) -> tuple[float | None, list[int], list[int]]:
    """Read DCLK and DATA sample streams and optional sample rate from sigrok CSV lines."""
    sample_rate_hz: float | None = None
    data_rows: list[str] = []
    for raw in lines:
        stripped = raw.strip()
        if not stripped:
            continue
        if stripped.startswith(";"):
            parsed = parse_sample_rate_hz(stripped)
            if parsed is not None:
                sample_rate_hz = parsed
            continue
        data_rows.append(stripped)

    if not data_rows:
        raise ValueError("CSV contains no header or sample rows")

    reader = csv.reader(data_rows)
    header = next(reader)
    dclk_idx = resolve_column_index(header, dclk_col)
    data_idx = resolve_column_index(header, data_col)

    dclk_samples: list[int] = []
    data_samples: list[int] = []
    for row in reader:
        if not row:
            continue
        dclk_samples.append(1 if int(row[dclk_idx].strip()) != 0 else 0)
        data_samples.append(1 if int(row[data_idx].strip()) != 0 else 0)
    return sample_rate_hz, dclk_samples, data_samples


def extract_bits_on_edges(
    dclk_samples: list[int], data_samples: list[int], edge: str = "rising"
) -> tuple[list[int], list[int]]:
    """Sample DATA at each rising or falling transition of DCLK."""
    if len(dclk_samples) != len(data_samples):
        raise ValueError("DCLK and DATA sample counts must match")
    if edge not in ("rising", "falling"):
        raise ValueError(f"Unsupported edge '{edge}'; expected 'rising' or 'falling'")

    want_prev, want_curr = (0, 1) if edge == "rising" else (1, 0)
    bits: list[int] = []
    edge_indices: list[int] = []
    for i in range(1, len(dclk_samples)):
        if dclk_samples[i - 1] == want_prev and dclk_samples[i] == want_curr:
            edge_indices.append(i)
            bits.append(data_samples[i])
    return bits, edge_indices


def find_pattern_offsets(bits: list[int], pattern: int, width: int) -> list[int]:
    """Return all bit indices where an MSB-first width-bit pattern matches."""
    if len(bits) < width:
        return []
    mask = (1 << width) - 1
    window = 0
    offsets: list[int] = []
    for idx, bit in enumerate(bits):
        window = ((window << 1) | (bit & 1)) & mask
        if idx + 1 >= width and window == pattern:
            offsets.append(idx + 1 - width)
    return offsets


def max_identical_runs(bits: list[int]) -> tuple[int, int, int]:
    """Return (max_zero_run, max_one_run, overall_max_run) over the extracted bits."""
    max_zero = 0
    max_one = 0
    cur_val: int | None = None
    cur_len = 0
    for bit in bits:
        if bit == cur_val:
            cur_len += 1
        else:
            cur_val = bit
            cur_len = 1
        if bit == 0 and cur_len > max_zero:
            max_zero = cur_len
        elif bit == 1 and cur_len > max_one:
            max_one = cur_len
    return max_zero, max_one, max(max_zero, max_one)


def pack_bits_msb(bits: list[int], bit_offset: int = 0) -> bytes:
    """Pack extracted bits MSB-first into bytes starting at bit_offset."""
    if bit_offset < 0 or bit_offset > len(bits):
        raise ValueError(f"bit_offset {bit_offset} out of range [0, {len(bits)}]")
    out = bytearray()
    cur = 0
    count = 0
    for bit in bits[bit_offset:]:
        cur = (cur << 1) | (bit & 1)
        count += 1
        if count == 8:
            out.append(cur)
            cur = 0
            count = 0
    if count > 0:
        out.append(cur << (8 - count))
    return bytes(out)


def compute_dclk_metrics(
    edge_indices: list[int],
    sample_rate_hz: float | None,
    expected_bps: float | None,
) -> dict[str, Any]:
    """Compute DCLK period and bitrate error metrics from detected edge indices."""
    periods = [edge_indices[i + 1] - edge_indices[i] for i in range(len(edge_indices) - 1)]
    if not periods:
        return {
            "edge_count": len(edge_indices),
            "sample_rate_hz": sample_rate_hz,
            "mean_period_samples": None,
            "min_period_samples": None,
            "max_period_samples": None,
            "measured_bps": None,
            "expected_bps": expected_bps,
            "rate_err_pct": None,
            "rate_err_ppm": None,
            "passes_ccsds_0_1_pct": None,
        }

    mean_p = sum(periods) / len(periods)
    measured_bps = (sample_rate_hz / mean_p) if (sample_rate_hz and mean_p > 0) else None
    rate_err_pct: float | None = None
    rate_err_ppm: float | None = None
    passes_gate: bool | None = None
    if measured_bps is not None and expected_bps is not None and expected_bps > 0:
        rel = (measured_bps - expected_bps) / expected_bps
        rate_err_pct = rel * 100.0
        rate_err_ppm = rel * 1e6
        passes_gate = math.fabs(rate_err_pct) < 0.1

    return {
        "edge_count": len(edge_indices),
        "sample_rate_hz": sample_rate_hz,
        "mean_period_samples": mean_p,
        "min_period_samples": min(periods),
        "max_period_samples": max(periods),
        "measured_bps": measured_bps,
        "expected_bps": expected_bps,
        "rate_err_pct": rate_err_pct,
        "rate_err_ppm": rate_err_ppm,
        "passes_ccsds_0_1_pct": passes_gate,
    }


def analyze_csv_lines(
    lines: list[str],
    dclk_col: str = "0",
    data_col: str = "1",
    edge: str = "rising",
    sample_rate_hz: float | None = None,
    expected_bps: float | None = None,
) -> tuple[dict[str, Any], list[int]]:
    """Run full extraction and CCSDS stream metrics on sigrok CSV lines."""
    csv_rate_hz, dclk_samples, data_samples = load_sigrok_csv(lines, dclk_col, data_col)
    effective_rate_hz = sample_rate_hz if sample_rate_hz is not None else csv_rate_hz
    bits, edges = extract_bits_on_edges(dclk_samples, data_samples, edge=edge)

    acq_offsets = find_pattern_offsets(bits, CCSDS_ACQ_WORD, 32)
    asm_offsets = find_pattern_offsets(bits, CCSDS_ASM_24, 24)
    max_zero, max_one, max_run = max_identical_runs(bits)
    dclk = compute_dclk_metrics(edges, effective_rate_hz, expected_bps)

    summary = {
        "samples": len(dclk_samples),
        "bits_extracted": len(bits),
        "edge": edge,
        "dclk": dclk,
        "ccsds_acq_0x352ef853_count": len(acq_offsets),
        "ccsds_acq_first_bits": acq_offsets[:8],
        "ccsds_asm_0xfaf320_count": len(asm_offsets),
        "ccsds_asm_first_bits": asm_offsets[:16],
        "max_zero_run": max_zero,
        "max_one_run": max_one,
        "max_identical_run": max_run,
        "passes_ds_16bit_run_limit": max_run < 16,
    }
    return summary, bits


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Extract DCLK-synchronous FSK bits from sigrok/PulseView CSV exports."
    )
    parser.add_argument("csv_path", help="Input sigrok/PulseView CSV path (or '-' for stdin)")
    parser.add_argument("--dclk-col", default="0", help="DCLK column name or 0-based index (default: 0)")
    parser.add_argument("--data-col", default="1", help="DATA column name or 0-based index (default: 1)")
    parser.add_argument("--edge", choices=("rising", "falling"), default="rising")
    parser.add_argument("--sample-rate-hz", type=float, default=None, help="Override CSV Samplerate header (Hz)")
    parser.add_argument("--expected-bps", type=float, default=None, help="Expected DCLK bitrate (bit/s)")
    parser.add_argument("--out-bin", type=Path, default=None, help="Optional output path for packed MSB-first bytes")
    parser.add_argument("--align-offset", type=int, default=0, help="Start bit offset when packing --out-bin")
    parser.add_argument("--json", action="store_true", help="Emit JSON summary to stdout")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    if args.csv_path == "-":
        lines = sys.stdin.read().splitlines()
    else:
        lines = Path(args.csv_path).read_text(encoding="utf-8").splitlines()

    summary, bits = analyze_csv_lines(
        lines,
        dclk_col=args.dclk_col,
        data_col=args.data_col,
        edge=args.edge,
        sample_rate_hz=args.sample_rate_hz,
        expected_bps=args.expected_bps,
    )

    if args.out_bin is not None:
        packed = pack_bits_msb(bits, bit_offset=args.align_offset)
        args.out_bin.parent.mkdir(parents=True, exist_ok=True)
        args.out_bin.write_bytes(packed)
        summary["out_bin"] = str(args.out_bin)
        summary["out_bytes"] = len(packed)

    if args.json:
        print(json.dumps(summary, indent=2))
    else:
        d = summary["dclk"]
        print(
            f"Samples: {summary['samples']}  Bits ({args.edge} DCLK): {summary['bits_extracted']}"
        )
        if d["measured_bps"] is not None:
            err_str = (
                f"  err={d['rate_err_pct']:+.4f}% ({d['rate_err_ppm']:+.1f} ppm)"
                if d["rate_err_pct"] is not None
                else ""
            )
            print(f"DCLK: {d['measured_bps']:.2f} bps (period {d['min_period_samples']}..{d['max_period_samples']} samples){err_str}")
        print(
            f"CCSDS patterns: 0x352EF853 x{summary['ccsds_acq_0x352ef853_count']}  "
            f"0xFAF320 x{summary['ccsds_asm_0xfaf320_count']} (first={summary['ccsds_asm_first_bits']})"
        )
        print(
            f"Max runs: 0x{summary['max_zero_run']}  1x{summary['max_one_run']} "
            f"(overall={summary['max_identical_run']}, <16={summary['passes_ds_16bit_run_limit']})"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
