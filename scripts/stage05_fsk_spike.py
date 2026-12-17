#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2025-2026 Rocket Chip Project
"""Stage 0.5C automated two-board FSK Continuous-Mode physics sweep."""

from __future__ import annotations

import argparse
import json
import re
import sys
import time
from pathlib import Path
from typing import Any

import serial  # type: ignore[import-not-found]
import serial.tools.list_ports as lp  # type: ignore[import-not-found]

VEH_SERIAL = "02FBDDB8E1CA1281"
STN_SERIAL = "BEC71B8EDC6AEBD1"

TX_RE = re.compile(r"FSK_TX:\s+bps=(\d+)\s+pat=(\d+)\s+cnt=(\d+)\s+words=(\d+)\s+sent=(\d+)\s+kill=(\d+)")
RX_RE = re.compile(r"FSK_RX:\s+w=(\d+)\s+acq=(\d+)\s+asm=(\d+)\s+ok=(\d+)\s+err=(\d+)\s+slp=(\d+)")
RF_RE = re.compile(r"FSK_RF:\s+z=(\d+)\s+o=(\d+)\s+rssi_x2=(\d+)\s+fei=(-?\d+)\s+irq1=0x([0-9a-fA-F]+)")
HEX_RE = re.compile(r"FSK_HEX:\s+([0-9a-fA-F]+)")


def find_port(usb_serial: str, fallback: str) -> str:
    for p in lp.comports():
        if p.serial_number == usb_serial:
            return p.device
    return fallback


def open_cdc(port: str) -> serial.Serial:
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = 115200
    ser.timeout = 0.08
    ser.write_timeout = 1.0
    ser.dsrdtr = False
    ser.rtscts = False
    ser.dtr = False
    ser.rts = False
    ser.open()
    ser.dtr = True
    time.sleep(0.5)
    ser.reset_input_buffer()
    return ser


def read_until(ser: serial.Serial, marker: str | None, timeout_s: float) -> str:
    end = time.monotonic() + timeout_s
    chunks: list[str] = []
    while time.monotonic() < end:
        data = ser.read(1024)
        if data:
            chunks.append(data.decode("utf-8", errors="replace"))
            if marker is not None and marker in "".join(chunks[-4:]):
                break
        else:
            time.sleep(0.02)
    return "".join(chunks)


def enter_debug(veh: serial.Serial, stn: serial.Serial) -> None:
    _ = read_until(veh, None, 0.25)
    veh.write(b"q")
    out_v = read_until(veh, "FSK spike", 0.9)
    if "FSK spike" not in out_v:
        veh.write(b"h")
        out_v += read_until(veh, "FSK spike", 0.9)
    if "FSK spike" not in out_v:
        raise RuntimeError(f"Vehicle did not enter [debug]: {out_v!r}")

    _ = read_until(stn, None, 0.3)
    stn.write(b"x")
    _ = read_until(stn, None, 0.5)
    stn.write(b"q")
    out_s = read_until(stn, "FSK spike", 0.9)
    if "FSK spike" not in out_s:
        stn.write(b"h")
        out_s += read_until(stn, "FSK spike", 0.9)
    if "FSK spike" not in out_s:
        raise RuntimeError(f"Station did not enter [debug]: {out_s!r}")


def exit_debug_and_check_link(veh: serial.Serial, stn: serial.Serial) -> bool:
    veh.write(b"z")
    time.sleep(0.3)
    veh.write(b"t")
    out_v = read_until(veh, None, 0.8)
    stn.write(b"z")
    time.sleep(0.3)
    stn.write(b"t")
    out_s = read_until(stn, None, 0.8)
    return (
        "Audit: IQ=0x27(OK)" in out_v
        and "CRC=on" in out_v
        and "Audit: IQ=0x27(OK)" in out_s
        and "CRC=on" in out_s
    )


def calc_rx_ms(bps: int, pat: int, cnt: int, pre: int, ook_ms: int) -> int:
    plen = 64 if pat in (0, 1) else (243 if pat == 2 else 2048)
    total_bytes = pre + 16 + cnt * (plen + 16) + 16
    tx_ms = ook_ms + int((total_bytes * 8 * 1000) / bps) + 40
    return min(3800, tx_ms + 450)


def run_pair(
    veh: serial.Serial,
    stn: serial.Serial,
    *,
    bps: int,
    bt: int,
    h10: int,
    pre: int,
    ook_ms: int,
    pat: int,
    cnt: int,
    afc: int = 1,
    dump_bytes: int = 0,
    label: str = "",
) -> dict[str, Any]:
    rx_ms = calc_rx_ms(bps, pat, cnt, pre, ook_ms)
    stn.reset_input_buffer()
    veh.reset_input_buffer()

    stn.write(b"m")
    p_s = read_until(stn, "FSK_SPIKE>", 1.5)
    if "FSK_SPIKE>" not in p_s:
        raise RuntimeError(f"Station missing FSK_SPIKE> prompt: {p_s!r}")
    stn.write(f"rx {bps} {bt} {h10} {afc} {rx_ms} {dump_bytes}\n".encode("ascii"))

    time.sleep(0.06 if bps >= 128000 else 0.15)

    veh.write(b"m")
    p_v = read_until(veh, "FSK_SPIKE>", 1.5)
    if "FSK_SPIKE>" not in p_v:
        raise RuntimeError(f"Vehicle missing FSK_SPIKE> prompt: {p_v!r}")
    veh.write(f"tx {bps} {bt} {h10} {pre} {ook_ms} {pat} {cnt}\n".encode("ascii"))

    out_v = read_until(veh, "DIO bench restored LoRa RX", (rx_ms / 1000.0) + 3.0)
    out_s = read_until(stn, "DIO bench restored LoRa RX", (rx_ms / 1000.0) + 4.0)

    mtx = TX_RE.search(out_v)
    mrx = RX_RE.search(out_s)
    mrf = RF_RE.search(out_s)
    hex_chunks = HEX_RE.findall(out_s)
    raw_bytes = bytes.fromhex("".join(hex_chunks)) if hex_chunks else b""

    row: dict[str, Any] = {
        "label": label,
        "bps": bps,
        "bt": bt,
        "h": h10 / 10.0,
        "pre": pre,
        "ook_ms": ook_ms,
        "pat": pat,
        "cnt": cnt,
        "afc": afc,
        "tx_ok": bool(mtx),
        "rx_ok": bool(mrx and mrf),
        "kill": int(mtx.group(6)) if mtx else -1,
        "tx_words": int(mtx.group(4)) if mtx else 0,
        "rx_words": int(mrx.group(1)) if mrx else 0,
        "acq": int(mrx.group(2)) if mrx else 0,
        "asm": int(mrx.group(3)) if mrx else 0,
        "ok": int(mrx.group(4)) if mrx else 0,
        "err": int(mrx.group(5)) if mrx else 0,
        "slp": int(mrx.group(6)) if mrx else 0,
        "max_z": int(mrf.group(1)) if mrf else 0,
        "max_o": int(mrf.group(2)) if mrf else 0,
        "rssi_dbm": -(int(mrf.group(3)) / 2.0) if mrf else None,
        "fei_hz": int(mrf.group(4)) * 61.03515625 if mrf else None,
        "irq1": f"0x{mrf.group(5)}" if mrf else None,
        "hex_bytes": len(raw_bytes),
        "_raw": raw_bytes,
    }
    print(
        f"[{label:18s}] bps={bps:6d} bt={bt} h={h10/10:.1f} pre={pre} ook={ook_ms} afc={afc} "
        f"pat={pat} cnt={cnt:2d} -> ok={row['ok']:2d}/{cnt:2d} err={row['err']} slp={row['slp']} "
        f"acq={row['acq']:3d} asm={row['asm']:2d} w={row['rx_words']:4d} "
        f"rssi={row['rssi_dbm']} fei={row['fei_hz']:.0f}Hz irq1={row['irq1']}" if row["fei_hz"] is not None else
        f"[{label:18s}] FAIL raw_v={out_v!r} raw_s={out_s!r}"
    )
    return row


def run_bursts(
    veh: serial.Serial,
    stn: serial.Serial,
    *,
    label: str,
    bursts: int,
    cnt_per_burst: int,
    bps: int,
    bt: int,
    h10: int,
    pat: int,
    pre: int = 0,
    afc: int = 1,
    dump_last: Path | None = None,
) -> dict[str, Any]:
    totals = {"ok": 0, "err": 0, "slp": 0, "acq": 0, "asm": 0, "sent_frames": bursts * cnt_per_burst, "max_z": 0, "max_o": 0}
    last_raw = b""
    for b in range(bursts):
        dump = 4096 if (dump_last is not None and b == bursts - 1) else 0
        r = run_pair(
            veh, stn, bps=bps, bt=bt, h10=h10, pre=pre, ook_ms=0,
            pat=pat, cnt=cnt_per_burst, afc=afc, dump_bytes=dump,
            label=f"{label}_{b+1}/{bursts}",
        )
        totals["ok"] += r["ok"]
        totals["err"] += r["err"]
        totals["slp"] += r["slp"]
        totals["acq"] += r["acq"]
        totals["asm"] += r["asm"]
        totals["max_z"] = max(totals["max_z"], r["max_z"])
        totals["max_o"] = max(totals["max_o"], r["max_o"])
        if r["_raw"]:
            last_raw = r["_raw"]
    if dump_last is not None and last_raw:
        dump_last.parent.mkdir(parents=True, exist_ok=True)
        dump_last.write_bytes(last_raw)
        print(f"Saved raw capture ({len(last_raw)} B) -> {dump_last}")
    return {"label": label, "bps": bps, "pat": pat, **totals}


def main() -> int:
    parser = argparse.ArgumentParser(description="Stage 0.5C FSK continuous-mode physics sweep.")
    parser.add_argument("--veh-port", default=None)
    parser.add_argument("--stn-port", default=None)
    parser.add_argument("--json-out", type=Path, default=None)
    args = parser.parse_args()

    veh_port = args.veh_port or find_port(VEH_SERIAL, "COM5")
    stn_port = args.stn_port or find_port(STN_SERIAL, "COM7")
    print(f"Connecting Vehicle={veh_port} Station={stn_port}")

    veh = open_cdc(veh_port)
    stn = open_cdc(stn_port)
    results: dict[str, Any] = {"smoke": None, "s9": [], "s11": [], "s12_s17": [], "link_resumed": False}
    data_dir = Path(__file__).resolve().parent.parent / "test" / "data"

    try:
        enter_debug(veh, stn)

        # 1. Smoke tests (direct RSSI+AFC vs pre8 Preamble+AFC)
        smoke_direct = run_pair(
            veh, stn, bps=32000, bt=2, h10=5, pre=0, ook_ms=0,
            pat=0, cnt=10, afc=1, dump_bytes=2048, label="smoke_32k_direct",
        )
        smoke_pre8 = run_pair(
            veh, stn, bps=32000, bt=2, h10=5, pre=8, ook_ms=0,
            pat=0, cnt=10, afc=2, dump_bytes=2048, label="smoke_32k_pre8",
        )
        if smoke_direct["ok"] >= 8:
            sweep_pre, sweep_afc = 0, 1
            win_raw = smoke_direct["_raw"]
        elif smoke_pre8["ok"] >= 8:
            sweep_pre, sweep_afc = 8, 2
            win_raw = smoke_pre8["_raw"]
        else:
            win_raw = smoke_direct["_raw"] or smoke_pre8["_raw"]
            sweep_pre, sweep_afc = 0, 1
        if win_raw:
            p_smoke = data_dir / "fsk_stage05_32k_prbs.bin"
            p_smoke.parent.mkdir(parents=True, exist_ok=True)
            p_smoke.write_bytes(win_raw)
            print(f"Saved smoke capture ({len(win_raw)} B) -> {p_smoke}")
        smoke_direct.pop("_raw", None)
        smoke_pre8.pop("_raw", None)
        results["smoke"] = smoke_direct
        results["smoke_pre8"] = smoke_pre8
        results["sweep_acq"] = {"pre": sweep_pre, "afc": sweep_afc}
        if smoke_direct["ok"] < 8 and smoke_pre8["ok"] < 8:
            print("ABORT: Both smoke tests got ok < 8/10; stopping before full sweep.")
            return 2

        # 2. S9 (R2 OOK->FSK, R3 0x55 vs direct 0x352EF853)
        for bps in (32000, 256000):
            for pre, ook_ms, afc_pt, tag in [
                (0, 0, 0, "direct_noafc"),
                (0, 0, 1, "direct_rssiafc"),
                (3, 0, 1, "pre3_rssiafc"),
                (3, 0, 2, "pre3_preafc"),
                (8, 0, 2, "pre8_preafc"),
                (0, 5, 1, "ook5ms_rssiafc"),
                (8, 5, 2, "ook5ms_pre8afc"),
            ]:
                r = run_pair(
                    veh, stn, bps=bps, bt=2, h10=5, pre=pre, ook_ms=ook_ms,
                    pat=0, cnt=10, afc=afc_pt, label=f"s9_{bps//1000}k_{tag}",
                )
                r.pop("_raw", None)
                results["s9"].append(r)

        # 3. S11 (R1 zero-run edge checks: 200 nav, 20 zeros243, 12 zeros2048 at 32k & 256k)
        s11_plan = [
            ("s11_32k_nav", 32000, 1, 5, 40, None),
            ("s11_256k_nav", 256000, 1, 5, 40, data_dir / "fsk_stage05_256k_nav.bin"),
            ("s11_32k_z243", 32000, 2, 5, 4, None),
            ("s11_256k_z243", 256000, 2, 5, 4, None),
            ("s11_32k_z2048", 32000, 3, 4, 3, None),
            ("s11_256k_z2048", 256000, 3, 4, 3, None),
        ]
        for lbl, bps, pat, bursts, cnt, dump_path in s11_plan:
            summary = run_bursts(
                veh, stn, label=lbl, bursts=bursts, cnt_per_burst=cnt,
                bps=bps, bt=2, h10=5, pat=pat, pre=sweep_pre, afc=sweep_afc,
                dump_last=dump_path,
            )
            results["s11"].append(summary)

        # 4. S12 / S17 shaping & deviation sweep
        sweep_pts = [
            (32000, 5), (32000, 10),
            (128000, 5), (128000, 10),
            (256000, 5),
        ]
        for bps, h10 in sweep_pts:
            for bt in (0, 1, 2, 3):
                r = run_pair(
                    veh, stn, bps=bps, bt=bt, h10=h10, pre=sweep_pre, ook_ms=0,
                    pat=0, cnt=20, afc=sweep_afc, label=f"s12_{bps//1000}k_b{bt}_h{h10}",
                )
                r.pop("_raw", None)
                results["s12_s17"].append(r)

        results["link_resumed"] = exit_debug_and_check_link(veh, stn)
        print(f"Live LoRa link resumed after sweep: {results['link_resumed']}")
    finally:
        veh.close()
        stn.close()

    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(results, indent=2), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
