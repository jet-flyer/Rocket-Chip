#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2025-2026 Rocket Chip Project
"""Verify Teensy 4 High-Speed USB negotiation and stress-test USB CDC transfers via SUMP."""

from __future__ import annotations

import argparse
import struct
import sys
import time
from typing import Any

SUMP_RESET = b"\x00\x00\x00\x00\x00"
SUMP_RUN = b"\x01"
SUMP_ID = b"\x02"
SUMP_DESC = b"\x04"
SUMP_DIV = 0x80
SUMP_CNT = 0x81
SUMP_FLAGS = 0x82

TEENSY_VID = 0x16C0

USB_SPEED_NAMES = {
    0: "unknown",
    1: "Low-Speed (1.5 Mbit/s)",
    2: "Full-Speed (12 Mbit/s)",
    3: "High-Speed (480 Mbit/s)",
    4: "SuperSpeed (5 Gbit/s)",
    5: "SuperSpeed+ (10 Gbit/s)",
}


def classify_teensy_usb_speed(speed_code: int | None) -> tuple[bool, str]:
    """Return (passes_hs_check, human_label) for a libusb/pyusb device speed code."""
    if speed_code is None:
        return False, "unknown (no speed reported)"
    label = USB_SPEED_NAMES.get(speed_code, f"code={speed_code}")
    return speed_code >= 3, label


def parse_sump_metadata(raw: bytes) -> dict[str, Any]:
    """Decode TLV metadata returned by SUMP command 0x04."""
    idx = 0
    meta: dict[str, Any] = {}
    while idx < len(raw):
        tag = raw[idx]
        idx += 1
        if tag == 0x00:
            break
        key_group = tag & 0xE0
        if key_group == 0x00:
            end = raw.find(b"\x00", idx)
            if end < 0:
                break
            text = raw[idx:end].decode("ascii", errors="replace")
            idx = end + 1
            names = {0x01: "name", 0x02: "fpga_version", 0x03: "cpu_version"}
            meta[names.get(tag, f"str_0x{tag:02x}")] = text
        elif key_group == 0x20:
            if idx + 4 > len(raw):
                break
            val = struct.unpack(">I", raw[idx : idx + 4])[0]
            idx += 4
            names = {
                0x20: "probes_32",
                0x21: "sample_memory_bytes",
                0x22: "dynamic_memory_bytes",
                0x23: "max_sample_rate_hz",
                0x24: "protocol_version_32",
            }
            meta[names.get(tag, f"u32_0x{tag:02x}")] = val
        elif key_group == 0x40:
            if idx + 1 > len(raw):
                break
            val = raw[idx]
            idx += 1
            names = {0x40: "probes", 0x41: "protocol_version"}
            meta[names.get(tag, f"u8_0x{tag:02x}")] = val
        else:
            break
    return meta


def build_sump_cmd5(opcode: int, b1: int, b2: int, b3: int, b4: int) -> bytes:
    """Encode a 5-byte SUMP/OLS configuration command."""
    return bytes((opcode & 0xFF, b1 & 0xFF, b2 & 0xFF, b3 & 0xFF, b4 & 0xFF))


def build_sump_capture_sequence(samples: int, rate_div: int) -> bytes:
    """Build SUMP_FLAGS + SUMP_DIV + SUMP_CNT + SUMP_RUN for an 8-ch uncompressed capture."""
    if samples <= 0 or samples % 4 != 0:
        raise ValueError("samples must be a positive multiple of 4")
    if not (0 <= rate_div <= 0xFFFFFF):
        raise ValueError("rate_div must fit in 24 bits")
    word_count = (samples // 4) - 1
    if word_count > 0xFFFF:
        raise ValueError("samples exceeds 16-bit SUMP_CNT limit (max 262144)")

    flags_cmd = build_sump_cmd5(SUMP_FLAGS, 0x00, 0x00, 0x00, 0x00)
    div_cmd = build_sump_cmd5(
        SUMP_DIV, rate_div & 0xFF, (rate_div >> 8) & 0xFF, (rate_div >> 16) & 0xFF, 0x00
    )
    lo = word_count & 0xFF
    hi = (word_count >> 8) & 0xFF
    cnt_cmd = build_sump_cmd5(SUMP_CNT, lo, hi, lo, hi)
    return flags_cmd + div_cmd + cnt_cmd + SUMP_RUN


def check_usb_teensy() -> int:
    """Inspect connected PJRC Teensy USB devices and verify 480 Mbit/s High-Speed link."""
    try:
        import usb.core  # type: ignore[import-not-found]
    except ImportError as exc:
        print(f"ERROR: pyusb is required for --check-usb ({exc})", file=sys.stderr)
        return 2

    devs = [d for d in usb.core.find(find_all=True) if d.idVendor == TEENSY_VID]
    if not devs:
        print("No PJRC Teensy USB devices found (VID 0x16C0).")
        return 1

    all_ok = True
    for dev in devs:
        speed = getattr(dev, "speed", None)
        is_hs, label = classify_teensy_usb_speed(speed)
        mode = "HalfKay bootloader" if dev.idProduct == 0x0478 else "App / CDC"
        try:
            serial = dev.serial_number or "?"
        except Exception:
            serial = "(driver-bound)"
        status = "PASS" if is_hs else "WARN (not High-Speed)"
        if not is_hs:
            all_ok = False
        print(
            f"[{status}] VID=0x{dev.idVendor:04x} PID=0x{dev.idProduct:04x} "
            f"({mode}) serial={serial} bus={dev.bus} addr={dev.address} link={label}"
        )
    return 0 if all_ok else 1


def read_exact(ser: Any, count: int, deadline_s: float) -> bytes:
    """Read exact count bytes from serial before monotonic deadline."""
    buf = bytearray()
    while len(buf) < count:
        if time.monotonic() > deadline_s:
            raise TimeoutError(f"Short read: got {len(buf)} of {count} bytes")
        chunk = ser.read(count - len(buf))
        if chunk:
            buf.extend(chunk)
    return bytes(buf)


def run_sump_stress(
    port: str, iters: int, samples: int, rate_div: int, timeout_s: float
) -> int:
    """Run repeated SUMP captures over USB CDC and verify zero errors/drops."""
    try:
        import serial  # type: ignore[import-not-found]
    except ImportError as exc:
        print(f"ERROR: pyserial is required for --sump-stress ({exc})", file=sys.stderr)
        return 2

    ser = serial.Serial(port=port, baudrate=115200, timeout=0.2, write_timeout=timeout_s)
    try:
        ser.reset_input_buffer()
        ser.write(SUMP_RESET)
        time.sleep(0.05)
        ser.reset_input_buffer()

        ser.write(SUMP_ID)
        ident = read_exact(ser, 4, time.monotonic() + timeout_s)
        if ident != b"1ALS":
            print(f"FAIL: unexpected SUMP ID {ident!r} (expected b'1ALS')")
            return 1

        ser.write(SUMP_DESC)
        meta_raw = bytearray()
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            b = ser.read(1)
            if not b:
                continue
            meta_raw.extend(b)
            if b == b"\x00" and meta_raw[-1:] == b"\x00":
                # Keep reading briefly in case this 0x00 terminated a string rather than TLV end
                pass
            if len(meta_raw) >= 4 and parse_sump_metadata(bytes(meta_raw)):
                # Re-check if stream terminated cleanly on tag 0x00
                ser.timeout = 0.05
                tail = ser.read(64)
                meta_raw.extend(tail)
                break
        meta = parse_sump_metadata(bytes(meta_raw))
        print(f"SUMP ID=1ALS  Metadata={meta}")

        seq = build_sump_capture_sequence(samples, rate_div)
        total_bytes = 0
        t_start = time.monotonic()
        max_iter_ms = 0.0
        for i in range(1, iters + 1):
            t0 = time.monotonic()
            ser.write(SUMP_RESET)
            ser.write(seq)
            payload = read_exact(ser, samples, t0 + timeout_s)
            dt_ms = (time.monotonic() - t0) * 1000.0
            max_iter_ms = max(max_iter_ms, dt_ms)
            total_bytes += len(payload)
        elapsed_s = time.monotonic() - t_start
        kbps = (total_bytes / 1024.0) / elapsed_s if elapsed_s > 0 else 0.0
        print(
            f"SUMP_STRESS: PASS ({iters}/{iters} captures x {samples} B = "
            f"{total_bytes / (1024 * 1024):.2f} MiB in {elapsed_s:.2f}s, "
            f"{kbps:.1f} KiB/s, max_iter={max_iter_ms:.1f} ms)"
        )
        return 0
    finally:
        ser.close()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Check Teensy 4 USB High-Speed negotiation and SUMP USB CDC reliability."
    )
    parser.add_argument("--check-usb", action="store_true", help="Verify Teensy USB High-Speed (480 Mbit/s)")
    parser.add_argument("--sump-stress", metavar="COMx", help="Run SUMP capture stress test on serial port")
    parser.add_argument("--iters", type=int, default=20, help="Stress capture iterations (default: 20)")
    parser.add_argument("--samples", type=int, default=65536, help="Samples/bytes per capture (default: 65536)")
    parser.add_argument("--rate-div", type=int, default=4, help="SUMP clock divisor (default: 4)")
    parser.add_argument("--timeout", type=float, default=3.0, help="Per-capture read timeout seconds")
    args = parser.parse_args(argv)

    if not args.check_usb and not args.sump_stress:
        parser.print_help()
        return 2

    rc = 0
    if args.check_usb:
        rc = max(rc, check_usb_teensy())
    if args.sump_stress:
        rc = max(rc, run_sump_stress(args.sump_stress, args.iters, args.samples, args.rate_div, args.timeout))
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
