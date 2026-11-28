#!/usr/bin/env python3
"""Wait for a Fruit Jam RPI-RP2 volume, copy a station UF2, wait for CDC.

No picotool -f. No CreateFile kill. Last-resort only: docs/FLASHING.md
rule 7 (CDC is dead and the probe cannot attach; Fruit Jam has no SWD).
The operator puts the board into BOOTSEL; this script copies the UF2
once the volume appears.
"""
from __future__ import annotations

import argparse
import ctypes
import shutil
import sys
import time
from pathlib import Path

import serial.tools.list_ports as lp

# docs/FLASHING.md: Jam chip serial BEC71B8EDC6AEBD1.
DEFAULT_JAM_SERIAL = "BEC71B8EDC6AEBD1"


def volumes() -> list[tuple[str, str]]:
    k = ctypes.windll.kernel32
    mask = k.GetLogicalDrives()
    out = []
    for i in range(26):
        if not (mask & (1 << i)):
            continue
        letter = chr(65 + i)
        buf = ctypes.create_unicode_buffer(64)
        k.GetVolumeInformationW(f"{letter}:\\", buf, 64, None, None, None, None, 0)
        out.append((letter, buf.value))
    return out


def jam_cdc(serial: str) -> str | None:
    for x in lp.comports():
        if x.serial_number == serial and x.pid == 0x0009:
            return x.device
    return None


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--uf2", required=True, type=Path, help="Station UF2 to copy")
    p.add_argument("--ser", default=DEFAULT_JAM_SERIAL,
                   help="Jam chip serial used to detect CDC after the copy")
    args = p.parse_args()
    uf2 = args.uf2
    if not uf2.is_file():
        print(f"UF2 not found: {uf2}", flush=True)
        return 2

    print("waiting for Jam BOOTSEL volume (RPI-RP2 / RP2350)...", flush=True)
    deadline = time.time() + 180.0
    copied = False
    while time.time() < deadline:
        for letter, name in volumes():
            n = name.upper()
            if "RPI" in n or "RP2" in n or "RP23" in n:
                dest = f"{letter}:\\rocketchip.uf2"
                print(f"copy {uf2} -> {dest} ({name})", flush=True)
                shutil.copy2(uf2, dest)
                copied = True
                print("UF2 copied", flush=True)
                break
        if copied:
            break
        time.sleep(0.15)
    if not copied:
        print("TIMEOUT no BOOTSEL volume", flush=True)
        return 2
    print("waiting for Jam CDC...", flush=True)
    t1 = time.time() + 30.0
    while time.time() < t1:
        port = jam_cdc(args.ser)
        if port:
            print(f"Jam CDC {port}", flush=True)
            return 0
        time.sleep(0.3)
    print("UF2 copied but CDC not back yet", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
