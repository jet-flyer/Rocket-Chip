#!/usr/bin/env python3
"""Stage 4b (S6 Book FEC Bench): Live two-board RF sweep across 3 coding modes and 6 LNA steps."""
from __future__ import annotations

import argparse
import json
import re
import sys
import time
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from radio_link_bench import steps, transport  # noqa: E402
import stage0_baseline as s0  # noqa: E402
import stage3_fsk_bench as s3  # noqa: E402

FEC_TX_RE = re.compile(
    r"FEC_BENCH_TX:\s+mode=(\d+)\s+bursts=(\d+)\s+frames=(\d+)\s+restored=(\d+)"
)
FEC_RX_RE = re.compile(
    r"FEC_BENCH_RX:\s+mode=(\d+)\s+lna=(\d+)\s+ok=(\d+)/100\s+bad_crc=(\d+)\s+"
    r"ovr=(\d+)\s+restored=(\d+)"
)
FEC_PERF_RE = re.compile(
    r"FEC_BENCH_PERF:\s+ldpc=(\d+)/(\d+)\s+iter_x10=(\d+)\s+"
    r"rssi=(-?\d+)/(-?\d+)\s+dec=(\d+)/(\d+)/(\d+)"
)

MODE_NAMES = {
    0: "Uncoded 32k",
    1: "Conv K=7 r=1/2 64k",
    2: "LDPC(2048,1024) 64k",
}
LNA_NAMES = {
    0: "AGC (0 dB)",
    1: "G4 (-24 dB)",
    2: "G5+boost (-36 dB)",
    3: "G5 (-36 dB)",
    4: "G6+boost (-48 dB)",
    5: "G6 (-48 dB)",
}


def parse_fec_tx(text: str) -> dict[str, int] | None:
    hits = FEC_TX_RE.findall(text or "")
    if not hits:
        return None
    m, b, f, r = hits[-1]
    return {"mode": int(m), "bursts": int(b), "frames": int(f), "restored": int(r)}


def parse_fec_rx(text: str) -> dict[str, int] | None:
    hits_rx = FEC_RX_RE.findall(text or "")
    hits_pf = FEC_PERF_RE.findall(text or "")
    if not hits_rx or not hits_pf:
        return None
    m, lna, ok_n, bad_crc, ovr, rst = (int(x) for x in hits_rx[-1])
    ld_ok, ld_fail, it_x10, r_pk, r_avg, d_avg, d_max, d_tot = (int(x) for x in hits_pf[-1])
    return {
        "mode": m,
        "lna": lna,
        "ok": ok_n,
        "bad_crc": bad_crc,
        "ovr": ovr,
        "restored": rst,
        "ldpc_ok": ld_ok,
        "ldpc_fail": ld_fail,
        "ldpc_iter_x10": it_x10,
        "rssi_peak": r_pk,
        "rssi_avg": r_avg,
        "dec_us_avg": d_avg,
        "dec_us_max": d_max,
        "dec_us_tot": d_tot,
    }


def ensure_vehicle_debug(bench: transport.Bench) -> bool:
    if not bench.vehicle_to_main():
        return False
    txt = bench.veh.snapshot_text()
    if txt.rfind("[debug]") > max(txt.rfind("[main]"), txt.rfind("[settings]")):
        return True
    mark = bench.veh.mark()
    bench.send_veh("q")
    return bench.wait(4.0, lambda: "[debug]" in bench.veh.snapshot_from(mark), "vehicle [debug]")


def ensure_station_debug(bench: transport.Bench) -> bool:
    if not bench.return_station_main():
        return False
    txt = bench.stn.snapshot_text()
    if txt.rfind("[debug]") > max(txt.rfind("[main]"), txt.rfind("=== RocketChip")):
        return True
    mark = bench.stn.mark()
    bench.send_stn("q")
    return bench.wait(4.0, lambda: "[debug]" in bench.stn.snapshot_from(mark), "station [debug]")


def trigger_board_bench(
    port: transport.PortLogger, send_fn, mode: int, lna: int, role: str
) -> bool:
    m0 = port.mark()
    send_fn("m")
    end = time.monotonic() + 4.0
    prompt_seen = False
    while time.monotonic() < end:
        if "FEC_BENCH?" in port.snapshot_from(m0):
            prompt_seen = True
            break
        time.sleep(0.04)
    if not prompt_seen:
        print(f"ERROR: {role} did not show FEC_BENCH? prompt", flush=True)
        return False
    send_fn(f"{mode}{lna}", after=0.08)
    end = time.monotonic() + 4.0
    while time.monotonic() < end:
        if "FEC_BENCH: starting" in port.snapshot_from(m0):
            return True
        time.sleep(0.04)
    print(f"ERROR: {role} did not confirm FEC_BENCH: starting: {port.snapshot_from(m0)[-200:]}", flush=True)
    return False


def run_point(bench: transport.Bench, mode: int, lna: int) -> dict[str, Any]:
    name = f"fec-m{mode}-lna{lna}"
    st_mark = bench.stn.mark()
    vh_mark = bench.veh.mark()
    if not trigger_board_bench(bench.stn, bench.send_stn, mode, lna, "station"):
        bench.record(name, False, "station start failed")
        return {"mode": mode, "lna": lna, "ok_run": False}
    time.sleep(0.35)
    if not trigger_board_bench(bench.veh, bench.send_veh, mode, 0, "vehicle"):
        bench.record(name, False, "vehicle start failed")
        return {"mode": mode, "lna": lna, "ok_run": False}

    tx_res: dict[str, int] | None = None
    rx_res: dict[str, int] | None = None
    deadline = time.monotonic() + 12.0
    while time.monotonic() < deadline:
        if tx_res is None:
            tx_res = parse_fec_tx(bench.veh.snapshot_from(vh_mark))
        if rx_res is None:
            rx_res = parse_fec_rx(bench.stn.snapshot_from(st_mark))
        if tx_res is not None and rx_res is not None:
            break
        time.sleep(0.1)

    ok_run = (
        tx_res is not None
        and rx_res is not None
        and tx_res["restored"] == 1
        and rx_res["restored"] == 1
        and rx_res["ovr"] == 0
    )
    detail = f"tx={tx_res} rx={rx_res}"
    bench.record(name, ok_run, detail)
    time.sleep(0.5)
    return {"mode": mode, "lna": lna, "tx": tx_res, "rx": rx_res, "ok_run": ok_run}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Stage 4b two-board S6 Book FEC hardware bench.")
    ap.add_argument("--vehicle-port", default=None)
    ap.add_argument("--station-port", default=None)
    ap.add_argument("--vehicle-serial", default=None)
    ap.add_argument("--station-serial", default=None)
    ap.add_argument("--out-dir", default="logs/soak/stage4b_fec_bench")
    args = ap.parse_args(argv)

    out_dir = Path(args.out_dir)
    bench, picks = s0._open_bench(args, out_dir)
    rows: list[dict[str, Any]] = []
    all_ok = False
    try:
        ok_p, _, _ = s3._check_power(bench, "init-lora-2dBm")
        if not ok_p:
            return 1
        s0._station_to_pad(bench)
        ack0, seq0 = steps.send_disarm(bench)
        bench.record("init-lora-2dBm", ack0, f"initial LoRa link 2dBm, DISARM ACK={ack0} seq={seq0}")
        if not ack0:
            return 1

        if not ensure_station_debug(bench) or not ensure_vehicle_debug(bench):
            return 1

        sweep_ok = True
        for lna in (0, 1, 2, 3, 4, 5):
            for mode in (0, 1, 2):
                row = run_point(bench, mode, lna)
                rows.append(row)
                if not row["ok_run"]:
                    sweep_ok = False

        bench.send_veh("z")
        bench.send_stn("z")
        time.sleep(2.0)
        s0._station_to_pad(bench)
        ack1, seq1 = steps.send_disarm(bench)
        bench.record("post-lora-restore", ack1, f"LoRa link after bench sweep, DISARM ACK={ack1} seq={seq1}")
        all_ok = sweep_ok and ack1
    finally:
        s0._close_bench(bench)

    print("\n=== Stage 4b S6 Live RF FEC Bench Summary ===", flush=True)
    print(
        "| LNA | Mode | ok/100 | FER | bad_crc | ldpc_ok/fail | iter | rssi_pk/avg | dec_avg/max/tot us | ovr |",
        flush=True,
    )
    print(
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|",
        flush=True,
    )
    for r in rows:
        rx = r.get("rx") or {}
        ok_n = rx.get("ok", -1)
        fer = f"{(100 - ok_n) / 100.0:.2f}" if ok_n >= 0 else "NA"
        ldpc_s = f"{rx.get('ldpc_ok', 0)}/{rx.get('ldpc_fail', 0)}"
        it_s = f"{rx.get('ldpc_iter_x10', 0) / 10.0:.1f}"
        rssi_s = f"{rx.get('rssi_peak', 'NA')}/{rx.get('rssi_avg', 'NA')}"
        dec_s = f"{rx.get('dec_us_avg', 'NA')}/{rx.get('dec_us_max', 'NA')}/{rx.get('dec_us_tot', 'NA')}"
        print(
            f"| {LNA_NAMES[r['lna']]} | {MODE_NAMES[r['mode']]} | {ok_n}/100 | {fer} | "
            f"{rx.get('bad_crc', 'NA')} | {ldpc_s} | {it_s} | {rssi_s} | {dec_s} | {rx.get('ovr', 'NA')} |",
            flush=True,
        )

    summary = {
        "picks": {r: {"port": p.port, "serial": p.serial} for r, p in picks.items()},
        "steps": [{"name": st.name, "ok": st.ok, "detail": st.detail, "rf": st.rf} for st in bench.steps],
        "rows": rows,
        "all_ok": all_ok and all(st.ok for st in bench.steps),
    }
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"\nStage 4b FEC Bench {'PASS' if summary['all_ok'] else 'FAIL'} -> {out_dir}", flush=True)
    return 0 if summary["all_ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
