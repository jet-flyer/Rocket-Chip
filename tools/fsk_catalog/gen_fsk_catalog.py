#!/usr/bin/env python3
"""Offline FSK Rate Catalog generator and validator (Stage 3).

Reads tools/fsk_catalog/spec/fsk_catalog.json, enforces SX1276 Rev. 4/7 Table 7
and §4.2.3.4 filter bounds, CCSDS 211.1-B-4 §3.3.6.2 bitrate accuracy,
CCSDS 211.0-B-6 §B1.2.6 / §B1.7.10 data-rate codes, and §3.6(1) Part 15 power
limits, and emits include/rocketchip/fsk_catalog_gen.h.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parent.parent
DEFAULT_SPEC = HERE / "spec" / "fsk_catalog.json"
DEFAULT_OUTPUT = REPO_ROOT / "include" / "rocketchip" / "fsk_catalog_gen.h"

# SX1276 Table 7 physical FSK limits
MIN_SYMBOL_RATE_BPS = 1200
MAX_SYMBOL_RATE_BPS = 300000
MIN_FDEV_HZ = 600
MAX_FDEV_HZ = 200000
MAX_TABLE7_SUM_HZ = 250000
MIN_MOD_INDEX = 0.5
MAX_MOD_INDEX = 10.0
MAX_BITRATE_REL_ERR = 0.001  # 211.1-B-4 §3.3.6.2 (< 0.1%)

# §3.6(1) Part 15 unlicensed narrowband FSK bounds
MIN_POWER_DBM = 2
MAX_PART15_FSK_POWER_DBM = 2

# CCSDS 211.0-B-6 §B1.2.6.3 / §B1.4.6.3 default rate table (non-coherent)
DEFAULT_PHY_RATES_NC: dict[int, int] = {
    2000: 0x08,
    4000: 0x09,
    8000: 0x00,
    16000: 0x0C,
    32000: 0x02,
    64000: 0x0D,
    128000: 0x04,
    256000: 0x06,
}

# CCSDS 211.0-B-6 §B1.7.10 extended Physical Layer Data Rate Set
EXTENDED_PHY_RATES: dict[int, int] = {
    1000: 0x00,
    2000: 0x01,
    4000: 0x02,
    8000: 0x03,
    16000: 0x04,
    32000: 0x05,
    64000: 0x06,
    128000: 0x07,
    256000: 0x08,
    512000: 0x09,
    1024000: 0x0A,
    2048000: 0x0B,
}

CODING_MAP: dict[str, tuple[int, int]] = {
    "uncoded": (0x02, 1),      # kPhyEncodingBypass
    "conv_k7_r12": (0x01, 2),  # kPhyEncodingConv
}

# SX1276 Table 39 RegRxBw / RegAfcBw: nominal kHz label -> (reg_byte, exact_hz)
# Formula: FXOSC / (Mant * 2^(Exp + 2)), Mant in {16(0), 20(1), 24(2)}, Exp in 1..7.
RXBW_TABLE_39: dict[float, tuple[int, float]] = {}
for _exp in range(1, 8):
    for _mant_code, _mant_val in ((0, 16), (1, 20), (2, 24)):
        _reg = (_mant_code << 3) | _exp
        _exact_hz = 32000000.0 / (_mant_val * (1 << (_exp + 2)))
        _khz_1 = round(_exact_hz / 1000.0, 1)
        _khz_2 = round(_exact_hz / 1000.0, 2)
        RXBW_TABLE_39[_khz_1] = (_reg, _exact_hz)
        RXBW_TABLE_39[_khz_2] = (_reg, _exact_hz)


@dataclass(frozen=True)
class ResolvedFskEntry:
    name: str
    symbol_rate_bps: int
    info_rate_bps: int
    bitrate_reg: int
    fdev_hz: int
    fdev_reg: int
    rxbw_reg: int
    afcbw_reg: int
    bt_shaping: int
    power_dbm: int
    phy_encoding: int
    rate_code: int
    extended_rate_table: bool
    preamble_detect_afc: bool
    nav_rate_hz: int
    vehicle_rx_ok: bool


def rxbw_reg_from_khz(khz: float) -> tuple[int, float]:
    """Map an SX1276 Table 39 bandwidth (kHz) to (RegRxBw byte, exact Hz)."""
    key = round(float(khz), 2)
    if key in RXBW_TABLE_39:
        return RXBW_TABLE_39[key]
    key1 = round(float(khz), 1)
    if key1 in RXBW_TABLE_39:
        return RXBW_TABLE_39[key1]
    raise ValueError(f"Unsupported SX1276 Table 39 RxBw/AfcBw value: {khz} kHz")


def _lookup_rate_code(info_rate_bps: int, extended_table: bool) -> int:
    table = EXTENDED_PHY_RATES if extended_table else DEFAULT_PHY_RATES_NC
    if info_rate_bps not in table:
        raise ValueError(
            f"info_rate_bps={info_rate_bps} has no CCSDS rate code in "
            f"{'extended §B1.7.10' if extended_table else 'default §B1.2.6'} table"
        )
    return table[info_rate_bps]


def validate_entry(
    raw: dict[str, Any],
    *,
    fxosc_hz: int,
    crystal_err_hz: float,
    coding: str,
    bt_shaping: int,
    preamble_detect_afc: bool,
    is_catalog_row: bool,
) -> ResolvedFskEntry:
    """Validate one FSK catalog or bench entry against datasheet and CCSDS rules."""
    name = str(raw["name"])
    sym_rate = int(raw["symbol_rate_bps"])
    info_rate = int(raw["info_rate_bps"])
    fdev_hz = int(raw["fdev_hz"])
    power_dbm = int(raw["power_dbm"])
    extended = bool(raw.get("extended_rate_table", False))
    nav_rate_hz = int(raw["nav_rate_hz"])
    vehicle_rx_ok = bool(raw["vehicle_rx_ok"])

    if coding not in CODING_MAP:
        raise ValueError(f"{name}: unsupported coding {coding!r}")
    phy_encoding, rate_mult = CODING_MAP[coding]

    if sym_rate != info_rate * rate_mult:
        raise ValueError(
            f"{name}: coding={coding} requires symbol_rate_bps == {rate_mult}*info_rate_bps "
            f"(got sym={sym_rate}, info={info_rate})"
        )
    if not (MIN_SYMBOL_RATE_BPS <= sym_rate <= MAX_SYMBOL_RATE_BPS):
        raise ValueError(
            f"{name}: symbol_rate_bps={sym_rate} outside SX1276 Table 7 "
            f"[{MIN_SYMBOL_RATE_BPS}, {MAX_SYMBOL_RATE_BPS}]"
        )
    if not (MIN_FDEV_HZ <= fdev_hz <= MAX_FDEV_HZ):
        raise ValueError(
            f"{name}: fdev_hz={fdev_hz} outside SX1276 Table 7 "
            f"[{MIN_FDEV_HZ}, {MAX_FDEV_HZ}]"
        )
    if (fdev_hz + (sym_rate / 2.0)) > MAX_TABLE7_SUM_HZ:
        raise ValueError(
            f"{name}: DS Table 7 violation FDA + BRF/2 = "
            f"{fdev_hz + sym_rate / 2.0:.1f} Hz > {MAX_TABLE7_SUM_HZ} Hz"
        )
    mod_index = (2.0 * fdev_hz) / sym_rate
    if mod_index < MIN_MOD_INDEX - 1e-9 or mod_index > MAX_MOD_INDEX + 1e-9:
        raise ValueError(
            f"{name}: modulation index h={mod_index:.3f} outside DS Table 7 "
            f"[{MIN_MOD_INDEX}, {MAX_MOD_INDEX}]"
        )
    if not (0 <= bt_shaping <= 3):
        raise ValueError(f"{name}: bt_shaping={bt_shaping} must be 0..3")
    if not (MIN_POWER_DBM <= power_dbm <= MAX_PART15_FSK_POWER_DBM):
        raise ValueError(
            f"{name}: power_dbm={power_dbm} violates §3.6(1) Part 15 FSK guard "
            f"[{MIN_POWER_DBM}, {MAX_PART15_FSK_POWER_DBM}] dBm"
        )
    if nav_rate_hz <= 0 or nav_rate_hz > 50:
        raise ValueError(f"{name}: nav_rate_hz={nav_rate_hz} out of range 1..50")

    rxbw_reg, rxbw_hz = rxbw_reg_from_khz(float(raw["rxbw_khz"]))
    afcbw_reg, afcbw_hz = rxbw_reg_from_khz(float(raw["afcbw_khz"]))
    if sym_rate >= 2.0 * rxbw_hz:
        raise ValueError(
            f"{name}: DS §4.2.3.4 violation BRF={sym_rate} >= 2*RxBw={2.0 * rxbw_hz:.1f}"
        )
    if (fdev_hz + (sym_rate / 2.0)) > rxbw_hz:
        raise ValueError(
            f"{name}: RxBw={rxbw_hz:.1f} Hz < FDA + BRF/2 = {fdev_hz + sym_rate / 2.0:.1f} Hz"
        )
    if (fdev_hz + (sym_rate / 2.0) + crystal_err_hz) > afcbw_hz:
        raise ValueError(
            f"{name}: AfcBw={afcbw_hz:.1f} Hz < FDA + BRF/2 + crystal_err "
            f"({fdev_hz + sym_rate / 2.0 + crystal_err_hz:.1f} Hz)"
        )

    bitrate_reg = round(fxosc_hz / sym_rate)
    if not (1 <= bitrate_reg <= 0xFFFF):
        raise ValueError(f"{name}: bitrate_reg={bitrate_reg} out of 16-bit range")
    actual_bps = fxosc_hz / bitrate_reg
    rel_err = abs(actual_bps - sym_rate) / sym_rate
    if rel_err >= MAX_BITRATE_REL_ERR:
        raise ValueError(
            f"{name}: bitrate divider error {rel_err * 100:.4f}% >= 0.1% "
            f"(211.1-B-4 §3.3.6.2)"
        )

    fdev_reg = ((fdev_hz << 19) + (fxosc_hz // 2)) // fxosc_hz
    if not (1 <= fdev_reg <= 0x3FFF):
        raise ValueError(f"{name}: fdev_reg={fdev_reg} out of 14-bit range")

    rate_code = _lookup_rate_code(info_rate, extended) if is_catalog_row else 0xFF

    return ResolvedFskEntry(
        name=name,
        symbol_rate_bps=sym_rate,
        info_rate_bps=info_rate,
        bitrate_reg=bitrate_reg,
        fdev_hz=fdev_hz,
        fdev_reg=fdev_reg,
        rxbw_reg=rxbw_reg,
        afcbw_reg=afcbw_reg,
        bt_shaping=bt_shaping,
        power_dbm=power_dbm,
        phy_encoding=phy_encoding,
        rate_code=rate_code,
        extended_rate_table=extended,
        preamble_detect_afc=preamble_detect_afc,
        nav_rate_hz=nav_rate_hz,
        vehicle_rx_ok=vehicle_rx_ok,
    )


def validate_spec(spec: dict[str, Any]) -> tuple[list[ResolvedFskEntry], list[ResolvedFskEntry]]:
    """Validate full FSK catalog spec and return (catalog_entries, bench_entries)."""
    fxosc_hz = int(spec["fxosc_hz"])
    ppm = float(spec["crystal_pair_ppm"])
    carrier_hz = int(spec["carrier_hz_nominal"])
    crystal_err_hz = carrier_hz * ppm * 1e-6
    coding = str(spec["default_coding"])
    bt = int(spec["default_bt_shaping"])
    pre_afc = bool(spec["default_preamble_detect_afc"])

    raw_catalog = spec.get("catalog", [])
    if len(raw_catalog) != 8:
        raise ValueError(f"Expected 8 catalog rows, got {len(raw_catalog)}")
    hailing_idx = int(spec["hailing_idx"])
    if not (0 <= hailing_idx < len(raw_catalog)):
        raise ValueError(f"hailing_idx={hailing_idx} out of range")

    catalog = [
        validate_entry(
            row,
            fxosc_hz=fxosc_hz,
            crystal_err_hz=crystal_err_hz,
            coding=coding,
            bt_shaping=bt,
            preamble_detect_afc=pre_afc,
            is_catalog_row=True,
        )
        for row in raw_catalog
    ]
    if not catalog[hailing_idx].vehicle_rx_ok:
        raise ValueError(f"Hailing row {hailing_idx} must have vehicle_rx_ok=true")

    seen_sym = {e.symbol_rate_bps for e in catalog}
    if len(seen_sym) != len(catalog):
        raise ValueError("Duplicate symbol_rate_bps in catalog")

    bench = [
        validate_entry(
            row,
            fxosc_hz=fxosc_hz,
            crystal_err_hz=crystal_err_hz,
            coding=coding,
            bt_shaping=bt,
            preamble_detect_afc=pre_afc,
            is_catalog_row=False,
        )
        for row in spec.get("bench_points", [])
    ]
    return catalog, bench


def _format_entry(e: ResolvedFskEntry) -> str:
    return (
        f"    {{ .symbol_rate_bps = {e.symbol_rate_bps}U, "
        f".info_rate_bps = {e.info_rate_bps}U, "
        f".bitrate_reg = 0x{e.bitrate_reg:04X}U, "
        f".fdev_hz = {e.fdev_hz}U, "
        f".fdev_reg = 0x{e.fdev_reg:04X}U, "
        f".rxbw_reg = 0x{e.rxbw_reg:02X}U, "
        f".afcbw_reg = 0x{e.afcbw_reg:02X}U, "
        f".bt_shaping = {e.bt_shaping}U, "
        f".power_dbm = {e.power_dbm}, "
        f".phy_encoding = 0x{e.phy_encoding:02X}U, "
        f".rate_code = 0x{e.rate_code:02X}U, "
        f".extended_rate_table = {'true' if e.extended_rate_table else 'false'}, "
        f".preamble_detect_afc = {'true' if e.preamble_detect_afc else 'false'}, "
        f".nav_rate_hz = {e.nav_rate_hz}U, "
        f".vehicle_rx_ok = {'true' if e.vehicle_rx_ok else 'false'} }},  // {e.name}"
    )


def render_header(spec: dict[str, Any], spec_sha256: str) -> str:
    """Validate spec and render include/rocketchip/fsk_catalog_gen.h."""
    catalog, bench = validate_spec(spec)
    hailing_idx = int(spec["hailing_idx"])
    preamble_octets = int(spec["default_preamble_octets"])
    acq_bits = int(spec["default_acq_info_bits"])
    tail_bits = int(spec["default_tail_info_bits"])

    lines: list[str] = [
        "// SPDX-License-Identifier: GPL-3.0-or-later",
        "// Copyright (c) 2025-2026 Rocket Chip Project",
        "// AUTO-GENERATED by tools/fsk_catalog/gen_fsk_catalog.py",
        f"// GENERATED_FROM: tools/fsk_catalog/spec/fsk_catalog.json (sha256: {spec_sha256[:16]})",
        "//",
        "// Do not edit this file directly.",
        "// Edit tools/fsk_catalog/spec/fsk_catalog.json and re-run tools/fsk_catalog/gen_fsk_catalog.py.",
        "",
        "#ifndef ROCKETCHIP_FSK_CATALOG_GEN_H",
        "#define ROCKETCHIP_FSK_CATALOG_GEN_H",
        "",
        "#include <stddef.h>",
        "#include <stdint.h>",
        "",
        "namespace rc {",
        "",
        "struct FskCatalogEntry {",
        "    uint32_t symbol_rate_bps;",
        "    uint32_t info_rate_bps;",
        "    uint16_t bitrate_reg;",
        "    uint32_t fdev_hz;",
        "    uint16_t fdev_reg;",
        "    uint8_t rxbw_reg;",
        "    uint8_t afcbw_reg;",
        "    uint8_t bt_shaping;",
        "    int8_t power_dbm;",
        "    uint8_t phy_encoding;",
        "    uint8_t rate_code;",
        "    bool extended_rate_table;",
        "    bool preamble_detect_afc;",
        "    uint8_t nav_rate_hz;",
        "    bool vehicle_rx_ok;",
        "};",
        "",
        f"inline constexpr size_t kFskCatalogSize = {len(catalog)}U;",
        f"inline constexpr uint8_t kFskHailingCatalogIdx = {hailing_idx}U;",
        "inline constexpr uint8_t kFskCatalogNoIndex = 0xFFU;",
        f"inline constexpr uint16_t kFskDefaultPreambleOctets = {preamble_octets}U;",
        f"inline constexpr uint32_t kFskDefaultAcqInfoBits = {acq_bits}U;",
        f"inline constexpr uint32_t kFskDefaultTailInfoBits = {tail_bits}U;",
        "",
        "inline constexpr FskCatalogEntry kFskCatalogTable[kFskCatalogSize] = {",
    ]
    lines.extend(_format_entry(e) for e in catalog)
    lines.append("};")
    lines.append("")
    lines.append("#if defined(ROCKETCHIP_DEV_MODE)")
    lines.append(f"inline constexpr size_t kFskBenchPointCount = {len(bench)}U;")
    lines.append("inline constexpr FskCatalogEntry kFskBenchPoints[kFskBenchPointCount] = {")
    lines.extend(_format_entry(e) for e in bench)
    lines.append("};")
    lines.append("#endif")
    lines.extend([
        "",
        "inline constexpr uint8_t fsk_catalog_find_by_symbol_rate(uint32_t symbol_rate_bps) {",
        "    for (size_t i = 0U; i < kFskCatalogSize; ++i) {",
        "        if (kFskCatalogTable[i].symbol_rate_bps == symbol_rate_bps) {",
        "            return static_cast<uint8_t>(i);",
        "        }",
        "    }",
        "    return kFskCatalogNoIndex;",
        "}",
        "",
        "inline constexpr uint8_t fsk_catalog_find_by_phy(uint8_t rate_code,",
        "                                                 uint8_t phy_encoding,",
        "                                                 bool extended_table) {",
        "    for (size_t i = 0U; i < kFskCatalogSize; ++i) {",
        "        const FskCatalogEntry& e = kFskCatalogTable[i];",
        "        if ((e.rate_code == rate_code) &&",
        "            (e.phy_encoding == phy_encoding) &&",
        "            (e.extended_rate_table == extended_table)) {",
        "            return static_cast<uint8_t>(i);",
        "        }",
        "    }",
        "    return kFskCatalogNoIndex;",
        "}",
        "",
        "inline constexpr uint32_t fsk_pltu_airtime_us(const FskCatalogEntry& e,",
        "                                              uint16_t pltu_bytes) {",
        "    if (e.symbol_rate_bps == 0U) {",
        "        return 0U;",
        "    }",
        "    const uint64_t mult = (e.phy_encoding == 0x01U) ? 2ULL : 1ULL;",
        "    const uint64_t total_bits = static_cast<uint64_t>(pltu_bytes) * 8ULL * mult;",
        "    const uint64_t num = total_bits * 1000000ULL + (e.symbol_rate_bps - 1U);",
        "    return static_cast<uint32_t>(num / e.symbol_rate_bps);",
        "}",
        "",
        "inline constexpr bool fsk_nav_fits_hz(const FskCatalogEntry& e,",
        "                                      uint8_t nav_hz,",
        "                                      uint16_t pltu_bytes) {",
        "    if (nav_hz == 0U) {",
        "        return false;",
        "    }",
        "    const uint32_t slot_us = 1000000U / static_cast<uint32_t>(nav_hz);",
        "    return fsk_pltu_airtime_us(e, pltu_bytes) < slot_us;",
        "}",
        "",
        "inline constexpr bool fsk_table7_check(const FskCatalogEntry& e) {",
        "    return (e.symbol_rate_bps >= 1200U) && (e.symbol_rate_bps <= 300000U) &&",
        "           ((static_cast<uint64_t>(e.fdev_hz) + (e.symbol_rate_bps / 2ULL)) <= 250000ULL);",
        "}",
        "",
        "static_assert(kFskHailingCatalogIdx < kFskCatalogSize,",
        '              "FSK hailing index out of range");',
        "static_assert(kFskCatalogTable[kFskHailingCatalogIdx].vehicle_rx_ok,",
        '              "FSK hailing row must fit Vehicle RX CPU budget");',
    ])
    for i in range(len(catalog)):
        lines.append(
            f"static_assert(fsk_table7_check(kFskCatalogTable[{i}U]), "
            f'"FSK catalog row {i} breaks DS Table 7");'
        )
        lines.append(
            f"static_assert(kFskCatalogTable[{i}U].power_dbm <= 2, "
            f'"FSK catalog row {i} breaks Part 15 power cap");'
        )
    lines.extend([
        "",
        "}  // namespace rc",
        "",
        "#endif  // ROCKETCHIP_FSK_CATALOG_GEN_H",
        "",
    ])
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Generate/check FSK catalog header")
    parser.add_argument("--spec", type=Path, default=DEFAULT_SPEC)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--check", action="store_true",
                        help="Verify committed header matches spec without writing")
    args = parser.parse_args(argv)

    raw_bytes = args.spec.read_bytes()
    spec_sha = hashlib.sha256(raw_bytes.replace(b"\r\n", b"\n")).hexdigest()
    spec = json.loads(raw_bytes.decode("utf-8"))
    rendered = render_header(spec, spec_sha)

    if args.check:
        if not args.output.exists():
            print(f"MISSING: {args.output}", file=sys.stderr)
            return 1
        existing = args.output.read_bytes().replace(b"\r\n", b"\n").decode("utf-8")
        if existing != rendered:
            print(f"DRIFT: {args.output} does not match {args.spec}", file=sys.stderr)
            return 1
        print(f"FSK catalog check OK ({args.output})")
        return 0

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(rendered, encoding="utf-8", newline="\n")
    print(f"Generated {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
