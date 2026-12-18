#!/usr/bin/env python3
"""Stage 4a live two-board 211.0-B-6 §5 timing correlation bench across 2..256 ksym/s."""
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
from radio_link_bench.parsers import power_verdict  # noqa: E402
import stage0_baseline as s0  # noqa: E402
import stage3_fsk_bench as s3  # noqa: E402

TIME_LINE_RE = re.compile(
    r"\bTIME:\s+corr=(\d+)\s+synced=(\d+)\s+td_rx=(\d+)\s+"
    r"tx_ok=(\d+)\s+rx_ok=(\d+)\s+err_us=(-?\d+)\s+rx_err_us=(-?\d+)\s+"
    r"tx_fsn=(\d+)\s+rx_fsn=(\d+)"
)

RATE_SWEEP_ORDER = (4, 5, 6, 7, 0, 1, 2, 3)  # 32, 64, 128, 256, 2, 4, 8, 16 ksym/s
MAX_CORR_ERR_US = 1000


def parse_time_line(text: str) -> dict[str, int] | None:
    hits = TIME_LINE_RE.findall(text or "")
    if not hits:
        return None
    corr, synced, td_rx, tx_ok, rx_ok, err_us, rx_err_us, tx_fsn, rx_fsn = hits[-1]
    return {
        "corr": int(corr),
        "synced": int(synced),
        "td_rx": int(td_rx),
        "tx_ok": int(tx_ok),
        "rx_ok": int(rx_ok),
        "err_us": int(err_us),
        "rx_err_us": int(rx_err_us),
        "tx_fsn": int(tx_fsn),
        "rx_fsn": int(rx_fsn),
    }


def trigger_time_dist(
    bench: transport.Bench, name: str, timeout_s: float = 8.0, poll_s: float = 0.6
) -> tuple[bool, dict[str, int] | None, dict[str, int] | None]:
    """Send [debug] c on Station to distribute time and wait for DiagTm return."""
    before_st = parse_time_line(bench.station_t())
    before_veh = parse_time_line(bench.vehicle_t())
    st_prev = before_st["td_rx"] if before_st is not None else -1
    veh_prev = before_veh["td_rx"] if before_veh is not None else 0

    wait_s = timeout_s
    last_st: dict[str, int] | None = None
    last_err = ""
    for _attempt in range(2):
        if not bench.return_station_main():
            last_err = "station did not return to [main]"
            continue

        mq = bench.stn.mark()
        bench.send_stn("q")
        if not bench.wait(4.0, lambda: "[debug]" in bench.stn.snapshot_from(mq), "station [debug]"):
            last_err = "station did not enter [debug]"
            continue

        mc = bench.stn.mark()
        bench.send_stn("c", after=0.1)
        queued = bench.wait(
            3.0,
            lambda: "[SC] TIME DISTRIBUTION queued" in bench.stn.snapshot_from(mc),
            "TIME DISTRIBUTION queued",
        )
        mz = bench.stn.mark()
        bench.send_stn("z")
        bench.wait(4.0, lambda: "[main]" in bench.stn.snapshot_from(mz), "station [main] after z")
        if not queued:
            last_err = f"TIME DISTRIBUTION refused: {bench.stn.snapshot_from(mc)[-200:]}"
            continue

        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            time.sleep(poll_s)
            st_txt = bench.station_t()
            parsed = parse_time_line(st_txt)
            if parsed is not None:
                last_st = parsed
                if (
                    parsed["td_rx"] > veh_prev
                    and parsed["td_rx"] != st_prev
                    and parsed["corr"] == 1
                    and parsed["synced"] == 1
                    and parsed["tx_ok"] == 1
                    and parsed["rx_ok"] == 1
                ):
                    veh_txt = bench.vehicle_t()
                    return True, parsed, parse_time_line(veh_txt)
        last_err = (
            f"timeout waiting DiagTm corr (veh_prev={veh_prev}, st_prev={st_prev}, last={last_st})"
        )

    bench.record(name, False, last_err)
    return False, last_st, None


def run_rate_check(
    bench: transport.Bench, tx_idx: int, rx_idx: int, tag: str
) -> tuple[bool, dict[str, Any]]:
    kbps = s3.FSK_CAT_KBPS[tx_idx]
    name = f"corr-{tag}-{kbps}k"
    poll_s = 1.0 if tx_idx == 0 else 0.6
    timeout_s = 10.0 if tx_idx == 0 else 8.0
    ok, st_time, veh_time = trigger_time_dist(bench, name, timeout_s=timeout_s, poll_s=poll_s)
    if not ok or st_time is None:
        return False, {"name": name, "tx_idx": tx_idx, "rx_idx": rx_idx, "kbps": kbps, "ok": False}

    err_abs = abs(st_time["err_us"])
    rx_err_abs = abs(st_time["rx_err_us"])
    within_budget = (err_abs < MAX_CORR_ERR_US) and (rx_err_abs < MAX_CORR_ERR_US)
    detail = (
        f"tx={kbps}k rx={s3.FSK_CAT_KBPS[rx_idx]}k td_rx={st_time['td_rx']} "
        f"err_us={st_time['err_us']} rx_err_us={st_time['rx_err_us']} "
        f"tx_fsn={st_time['tx_fsn']} rx_fsn={st_time['rx_fsn']}"
    )
    bench.record(name, within_budget, detail)
    row = {
        "name": name,
        "tx_idx": tx_idx,
        "rx_idx": rx_idx,
        "kbps": kbps,
        "station": st_time,
        "vehicle": veh_time,
        "ok": within_budget,
    }
    return within_budget, row


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Stage 4a live timing correlation bench (2..256 ksym/s).")
    ap.add_argument("--vehicle-port", default=None)
    ap.add_argument("--station-port", default=None)
    ap.add_argument("--vehicle-serial", default=None)
    ap.add_argument("--station-serial", default=None)
    ap.add_argument("--out-dir", default="logs/soak/stage4a_time_bench")
    args = ap.parse_args(argv)

    out_dir = Path(args.out_dir)
    bench, picks = s0._open_bench(args, out_dir)
    rows: list[dict[str, Any]] = []
    all_pass = False
    try:
        steps._set_sc_trace_both(bench, True)
        ok_p, _, _ = s3._check_power(bench, "init-lora-2dBm")
        if not ok_p:
            return 1
        s0._station_to_pad(bench)
        ack0, seq0 = steps.send_disarm(bench)
        bench.record("init-lora-2dBm", ack0, f"initial LoRa link 2dBm, DISARM ACK={ack0} seq={seq0}")
        if not ack0:
            return 1

        if not s3.step_fsk_hop(bench, 4, 4, "enter-fsk-32k"):
            return 1

        sweep_ok = True
        for i, tx_idx in enumerate(RATE_SWEEP_ORDER):
            rx_idx = tx_idx if tx_idx <= 4 else 4
            if i > 0:
                hop_name = f"hop-{s3.FSK_CAT_KBPS[tx_idx]}k"
                if not s3.step_fsk_hop(bench, tx_idx, rx_idx, hop_name):
                    sweep_ok = False
                    break
            ok_r, row = run_rate_check(bench, tx_idx, rx_idx, f"rate{tx_idx}")
            rows.append(row)
            if not ok_r:
                sweep_ok = False
            if tx_idx in (4, 7, 0):
                time.sleep(2.0)
                ok_g, row_g = run_rate_check(bench, tx_idx, rx_idx, f"gap2s-{tx_idx}")
                rows.append(row_g)
                if not ok_g:
                    sweep_ok = False

        # Return to hailing (4/4) if needed, then back to LoRa.
        cur_sf = s3.last_fsk(bench.station_t())
        if cur_sf and (cur_sf["tx_idx"] != 4 or cur_sf["rx_idx"] != 4):
            # Step presets around until 4/4 before switching back to LoRa.
            idx = cur_sf["rx_idx"]
            while idx != 4:
                nxt_tx = (idx + 1) % 8
                nxt_rx = nxt_tx if nxt_tx <= 4 else 4
                if not s3.step_fsk_hop(bench, nxt_tx, nxt_rx, f"recenter-{nxt_tx}"):
                    break
                idx = nxt_tx
        _ = s3.step_od3_fsk_to_lora(bench)
        steps._set_sc_trace_both(bench, False)
        steps._return_to_pad(bench)
        all_pass = sweep_ok and all(r.get("ok", False) for r in rows)
    finally:
        s0._close_bench(bench)

    print("\n=== Stage 4a Correlation Summary ===", flush=True)
    for r in rows:
        st = r.get("station") or {}
        print(
            f"  {r['name']:22s} tx={r['kbps']:3d}k err_us={st.get('err_us', 'NA'):>7} "
            f"rx_err_us={st.get('rx_err_us', 'NA'):>7} td_rx={st.get('td_rx', 'NA')} ok={r.get('ok')}",
            flush=True,
        )

    summary = {
        "picks": {r: {"port": p.port, "serial": p.serial} for r, p in picks.items()},
        "steps": [{"name": st.name, "ok": st.ok, "detail": st.detail, "rf": st.rf} for st in bench.steps],
        "rows": rows,
        "all_ok": all_pass and all(st.ok for st in bench.steps),
    }
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"\nStage 4a Time Bench {'PASS' if summary['all_ok'] else 'FAIL'} -> {out_dir}", flush=True)
    return 0 if summary["all_ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
