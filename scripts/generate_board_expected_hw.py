#!/usr/bin/env python3
"""Generate include/rocketchip/board_expected_hw_gen.h from scripts/ci/board_profiles.json.

Single source of truth for per-board expected hardware between push-gate CI
and firmware boot diagnostics (R-36). Do not hand-edit the generated header.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_INPUT = ROOT / "scripts" / "ci" / "board_profiles.json"
DEFAULT_OUTPUT = ROOT / "include" / "rocketchip" / "board_expected_hw_gen.h"

LEVEL_MAP = {
    "absent": "kAbsent",
    "optional": "kOptional",
    "expected": "kExpected",
    "required": "kRequired",
}

PARTS_ORDER = ("imu", "baro", "radio", "gps")


def format_struct_initializer(profile_name: str, parts: dict) -> list[str]:
    lines: list[str] = []
    for part in PARTS_ORDER:
        if part not in parts:
            raise ValueError(f"profile {profile_name!r} missing part {part!r}")
        raw = parts[part]
        if raw not in LEVEL_MAP:
            raise ValueError(f"profile {profile_name!r} part {part!r} has unknown level {raw!r}")
        lines.append(f"    SensorExpectation::{LEVEL_MAP[raw]},  // {part}")
    return lines


def render_header(data: dict) -> str:
    profiles = data.get("profiles")
    if not isinstance(profiles, dict):
        raise ValueError("board_profiles.json missing 'profiles' object")
    for req in ("feather_rp2350", "fruit_jam"):
        if req not in profiles or "parts" not in profiles[req]:
            raise ValueError(f"board_profiles.json missing profile {req!r}.parts")

    feather_lines = format_struct_initializer("feather_rp2350", profiles["feather_rp2350"]["parts"])
    jam_lines = format_struct_initializer("fruit_jam", profiles["fruit_jam"]["parts"])

    out: list[str] = [
        "// SPDX-License-Identifier: GPL-3.0-or-later",
        "// Copyright (c) 2025-2026 Rocket Chip Project",
        "// Generated from scripts/ci/board_profiles.json by scripts/generate_board_expected_hw.py.",
        "// Do not hand-edit. Edit scripts/ci/board_profiles.json and re-run the generator.",
        "",
        "#ifndef ROCKETCHIP_BOARD_EXPECTED_HW_GEN_H",
        "#define ROCKETCHIP_BOARD_EXPECTED_HW_GEN_H",
        "",
        '#include "rocketchip/sensor_check_policy.h"',
        "",
        "namespace rc {",
        "",
        "inline constexpr BoardExpectedHw kFeatherRp2350ExpectedHw = {",
        *feather_lines,
        "};",
        "",
        "inline constexpr BoardExpectedHw kFruitJamExpectedHw = {",
        *jam_lines,
        "};",
        "",
        "inline constexpr BoardExpectedHw kDefaultExpectedHw = {",
        "    SensorExpectation::kOptional,  // imu",
        "    SensorExpectation::kOptional,  // baro",
        "    SensorExpectation::kOptional,  // radio",
        "    SensorExpectation::kOptional,  // gps",
        "};",
        "",
        "inline constexpr BoardExpectedHw board_expected_hw() {",
        "#if defined(ADAFRUIT_FRUIT_JAM)",
        "    return kFruitJamExpectedHw;",
        "#elif defined(ADAFRUIT_FEATHER_RP2350) || defined(ROCKETCHIP_HOST_TEST)",
        "    return kFeatherRp2350ExpectedHw;",
        "#else",
        "    return kDefaultExpectedHw;",
        "#endif",
        "}",
        "",
        "}  // namespace rc",
        "",
        "#endif  // ROCKETCHIP_BOARD_EXPECTED_HW_GEN_H",
        "",
    ]
    return "\n".join(out)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--input", type=Path, default=DEFAULT_INPUT)
    ap.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = ap.parse_args(argv)

    data = json.loads(args.input.read_text(encoding="utf-8"))
    content = render_header(data)
    args.output.write_bytes(content.encode("utf-8"))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
