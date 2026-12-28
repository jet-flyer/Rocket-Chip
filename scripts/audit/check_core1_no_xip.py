#!/usr/bin/env python3
"""Authoritative link-time zero-XIP / zero-PSRAM checker for RP2350 Core 1.

Disassembles linked RP2350 ELF(s) and walks the complete transitive call graph
starting from Core 1's entry point (`core1_entry()`) and its SRAM vector-table
fault handlers (`core1_fault_handler()`, `rc::crash_record_capture(...)`).

Fails closed (exit 1) if ANY Core 1-reachable function, veneer, literal-pool
constant, `.rodata` symbol, `.data`/`.bss` symbol, or PSRAM symbol resides in
the XIP address window `0x10000000..0x1FFFFFFF` (which covers both QSPI Flash
at `0x10000000` and QMI CS1 PSRAM at `0x11000000`).

Explicitly audited non-dereferenced address-constant exceptions:
  - `mpu_setup_stack_guard(unsigned int)`: passes `XIP_BASE + kFlashFirmwareReserve`
    and `XIP_BASE + PICO_FLASH_SIZE_BYTES - 1` as numeric bounds to
    `mpu_compute_xn_region()` (programmed into MPU RBAR/RLAR, never read).
  - `core1_check_xip_trap_probe()`: DEV_MODE-only positive-control probe that
    intentionally reads `XIP_BASE` (0x10000000) to prove ACCESSCTRL.xip_main.CORE1=0
    traps in hardware. Absent from all field (DEV_MODE=OFF) ELFs.

Exit codes:
  0  All Core 1-reachable code and data reside strictly outside XIP/PSRAM.
  1  One or more XIP/PSRAM violations found, missing root symbol, or tool error.
"""
from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
from pathlib import Path
import re
import shutil
import subprocess
import sys
from typing import Dict, List, Optional, Sequence, Set, Tuple

XIP_START = 0x10000000
XIP_END = 0x1FFFFFFF
SRAM_START = 0x20000000
SRAM_END = 0x20081FFF

DEFAULT_ROOTS: Tuple[str, ...] = (
    "core1_entry()",
    "core1_fault_handler()",
    "rc::crash_record_capture(rc::CrashReason, unsigned long, unsigned long)",
)

# Non-dereferenced literal-pool addresses explicitly permitted in specific
# audited functions (mapped by demangled function name -> set of allowed words).
ALLOWED_LITERAL_XIP_WORDS: Dict[str, Set[int]] = {
    # MPU region 1 bounds (XIP_BASE + 512 KiB .. XIP_BASE + 4/8/16 MiB - 1),
    # including compile-time-folded PMSAv8 RBAR (AP=2, XN=1 -> |0x5) and
    # RLAR (AttrIdx=1, EN=1 -> align32 | 0x3). Never dereferenced.
    "mpu_setup_stack_guard(unsigned int)": {
        0x10080000,
        0x10080005,
        0x103FFFFF,
        0x103FFFE3,
        0x107FFFFF,
        0x107FFFE3,
        0x10FFFFFF,
        0x10FFFFE3,
    },
    # DEV_MODE positive-control probe: intentionally reads XIP_BASE.
    "core1_check_xip_trap_probe()": {
        0x10000000,
    },
    # Compiler may inline core1_check_xip_trap_probe() into core1_sensor_loop()
    # or core1_entry() in DEV_MODE builds; only literal XIP_BASE (0x10000000)
    # with no symbol attached is permitted when ROCKETCHIP_DEV_MODE is linked.
}

_FN_RE = re.compile(r"^([0-9a-f]{8}) <([^>]+)>:")
_BRANCH_RE = re.compile(
    r"\b(?:blx?|b(?:\.[wn])?|beq|bne|bgt|blt|bge|ble|bhi|bls|bcs|bcc|bmi|bpl|"
    r"bvs|bvc|bhs|blo|cbz|cbnz)\s+(?:r\d+,\s*)?([0-9a-f]+)\s+<([^>+]+)"
)
_SYM_COMMENT_RE = re.compile(r";\s*(?:0x)?([0-9a-f]{8})\s+<([^>+]+)(?:\+0x[0-9a-f]+)?>")
_WORD_RE = re.compile(r"\.word\s+0x([0-9a-f]{8})")
_LIT_COMMENT_RE = re.compile(r";\s*\(([0-9a-f]{8})\b")
_INST_ADDR_RE = re.compile(r"^\s*([0-9a-f]+):\s+([0-9a-f ]+?)\t")


@dataclass
class FuncInfo:
    name: str
    addr: int
    size_bytes: int
    lines: List[str]


@dataclass
class Violation:
    kind: str
    addr: int
    target: str
    path: List[str]


def is_xip(addr: int) -> bool:
    return XIP_START <= addr <= XIP_END


def resolve_binutil(tool: str) -> str:
    found = shutil.which(tool)
    if found:
        return found
    exe = f"{tool}.exe" if sys.platform.startswith("win") else tool
    sdk_root = Path.home() / ".pico-sdk" / "toolchain"
    if sdk_root.is_dir():
        for candidate in sorted(sdk_root.glob(f"*/bin/{exe}"), reverse=True):
            if candidate.is_file():
                return str(candidate)
    raise FileNotFoundError(f"Could not locate {tool} on PATH or in ~/.pico-sdk/toolchain")


def parse_disassembly(disasm_text: str) -> Tuple[Dict[str, FuncInfo], Dict[int, str]]:
    """Parse `arm-none-eabi-objdump -d -C` into function map and addr->name map."""
    funcs: Dict[str, FuncInfo] = {}
    addr_to_func: Dict[int, str] = {}

    cur_name: Optional[str] = None
    cur_addr = 0
    cur_lines: List[str] = []
    last_inst_addr = 0

    def flush() -> None:
        if cur_name is None:
            return
        size = max(2, (last_inst_addr - cur_addr) + 4) if last_inst_addr >= cur_addr else 0
        funcs[cur_name] = FuncInfo(cur_name, cur_addr, size, cur_lines)
        addr_to_func[cur_addr] = cur_name

    for line in disasm_text.splitlines():
        m = _FN_RE.match(line)
        if m:
            flush()
            cur_addr = int(m.group(1), 16)
            cur_name = m.group(2)
            cur_lines = []
            last_inst_addr = cur_addr
            continue
        if cur_name is not None:
            cur_lines.append(line)
            im = _INST_ADDR_RE.match(line)
            if im:
                last_inst_addr = int(im.group(1), 16)
    flush()
    return funcs, addr_to_func


def parse_symbols(nm_text: str) -> Dict[int, str]:
    """Parse `arm-none-eabi-nm -C --defined-only` into addr -> symbol name."""
    sym_map: Dict[int, str] = {}
    for line in nm_text.splitlines():
        parts = line.strip().split(None, 2)
        if len(parts) < 3:
            continue
        try:
            addr = int(parts[0], 16)
        except ValueError:
            continue
        sym_map[addr] = parts[2]
    return sym_map


def analyze_core1_graph(
    funcs: Dict[str, FuncInfo],
    addr_to_func: Dict[int, str],
    sym_map: Dict[int, str],
    roots: Sequence[str],
    allow_dev_probe: bool = False,
) -> Tuple[List[Violation], Set[str], int]:
    """Walk the Core 1 call graph and return (violations, visited_funcs, sram_bytes)."""
    violations: List[Violation] = []
    visited: Set[str] = set()
    parent_path: Dict[str, List[str]] = {}
    queue: deque[str] = deque()

    for r in roots:
        if r not in funcs:
            violations.append(Violation("missing-root", 0, r, [r]))
            continue
        if r not in parent_path:
            parent_path[r] = [r]
            queue.append(r)

    sram_bytes = 0
    seen_viol: Set[Tuple[str, int, str]] = set()

    def add_viol(kind: str, addr: int, target: str, path: List[str]) -> None:
        key = (kind, addr, target)
        if key not in seen_viol:
            seen_viol.add(key)
            violations.append(Violation(kind, addr, target, path))

    while queue:
        fn_name = queue.popleft()
        if fn_name in visited:
            continue
        visited.add(fn_name)
        info = funcs[fn_name]
        path = parent_path[fn_name]

        if is_xip(info.addr):
            add_viol("xip-function", info.addr, fn_name, path)
        else:
            sram_bytes += info.size_bytes

        allowed_lits = set(ALLOWED_LITERAL_XIP_WORDS.get(fn_name, ()))
        if allow_dev_probe and fn_name in ("core1_sensor_loop()", "core1_entry()"):
            # Compiler may inline core1_check_xip_trap_probe() at -Og/-O2.
            allowed_lits.add(0x10000000)

        for line in info.lines:
            # 1. Direct branches & calls
            for bm in _BRANCH_RE.finditer(line):
                t_addr = int(bm.group(1), 16)
                t_name = bm.group(2)
                if t_name in funcs:
                    if t_name not in parent_path:
                        parent_path[t_name] = path + [t_name]
                        queue.append(t_name)
                elif is_xip(t_addr):
                    add_viol("xip-branch-target", t_addr, t_name, path + [t_name])

            # 2. Symbol annotations from objdump (`; 1003xxxx <sym>`)
            for sm in _SYM_COMMENT_RE.finditer(line):
                r_addr = int(sm.group(1), 16)
                r_name = sm.group(2)
                # Thumb function pointers have bit 0 set in literal pools.
                fn_lookup = addr_to_func.get(r_addr & ~1)
                if fn_lookup is not None and fn_lookup in funcs:
                    if fn_lookup not in parent_path:
                        parent_path[fn_lookup] = path + [fn_lookup]
                        queue.append(fn_lookup)
                elif is_xip(r_addr) and r_addr not in allowed_lits:
                    add_viol("xip-symbol-ref", r_addr, r_name, path + [r_name])

            # 3. Raw literal pool `.word 0x10xxxxxx` / `0x11xxxxxx`
            wm = _WORD_RE.search(line)
            if wm:
                word_val = int(wm.group(1), 16)
                if is_xip(word_val):
                    fn_lookup = addr_to_func.get(word_val & ~1)
                    if fn_lookup is not None and fn_lookup in funcs:
                        if fn_lookup not in parent_path:
                            parent_path[fn_lookup] = path + [fn_lookup]
                            queue.append(fn_lookup)
                    elif word_val not in allowed_lits:
                        sym_label = sym_map.get(word_val, sym_map.get(word_val & ~1, "<literal>"))
                        add_viol("xip-literal-word", word_val, sym_label, path + [sym_label])

    return violations, visited, sram_bytes


def check_elf(elf_path: Path, roots: Sequence[str], objdump: str, nm: str) -> int:
    if not elf_path.is_file():
        print(f"FAIL {elf_path}: ELF not found", file=sys.stderr)
        return 1

    disasm = subprocess.check_output(
        [objdump, "-d", "-C", str(elf_path)], text=True, errors="replace"
    )
    nm_out = subprocess.check_output(
        [nm, "-C", "--defined-only", str(elf_path)], text=True, errors="replace"
    )
    funcs, addr_to_func = parse_disassembly(disasm)
    sym_map = parse_symbols(nm_out)
    allow_dev_probe = "g_core1XipTrapProbe" in nm_out

    violations, visited, sram_bytes = analyze_core1_graph(
        funcs, addr_to_func, sym_map, roots, allow_dev_probe=allow_dev_probe
    )

    if violations:
        print(
            f"[FAIL] {elf_path}: {len(violations)} Core 1 XIP/PSRAM violation(s) "
            f"(visited {len(visited)} funcs):",
            file=sys.stderr,
        )
        for v in violations[:40]:
            chain = " -> ".join(v.path[-5:])
            print(
                f"  [{v.kind}] 0x{v.addr:08x} {v.target}  via: {chain}",
                file=sys.stderr,
            )
        if len(violations) > 40:
            print(f"  ... and {len(violations) - 40} more", file=sys.stderr)
        return 1

    print(
        f"[PASS] {elf_path}: Core 1 zero-XIP/zero-PSRAM verified "
        f"({len(visited)} funcs, {sram_bytes / 1024.0:.1f} KiB in SRAM, "
        f"dev_probe={'ON' if allow_dev_probe else 'OFF'})"
    )
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elfs", nargs="+", type=Path, help="RP2350 ELF file(s) to audit")
    parser.add_argument(
        "--root",
        action="append",
        dest="roots",
        help="Override Core 1 entry root symbol(s) (repeatable)",
    )
    args = parser.parse_args(argv)
    roots = tuple(args.roots) if args.roots else DEFAULT_ROOTS
    objdump = resolve_binutil("arm-none-eabi-objdump")
    nm = resolve_binutil("arm-none-eabi-nm")

    rc = 0
    for elf in args.elfs:
        if check_elf(elf, roots, objdump, nm) != 0:
            rc = 1
    return rc


if __name__ == "__main__":
    sys.exit(main())
