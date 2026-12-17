#!/usr/bin/env python3
"""Stage 3 live two-board FSK acceptance & 300 s soak harness.

Reuses scripts/radio_link_bench (DTR-safe CDC, FORBIDDEN_KEYS, boards.local.json)
and scripts/stage0_baseline metrics. Does not mutate [gate] files.
"""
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
from radio_link_bench.constants import (  # noqa: E402
    OBSERVE_S,
    RX_PKTS_RE,
    TX_SENT_RE,
)
from radio_link_bench.parsers import has_copp_lock, last_int, power_verdict  # noqa: E402
import stage0_baseline as s0  # noqa: E402

FSK_LINE_RE = re.compile(
    r"\bFSK:\s+tx_idx=(\d+)\((\d+)k\)\s+rx_idx=(\d+)\((\d+)k\)\s+ovr=(\d+)\s+lock=(\d+)"
)
PA4_RE = re.compile(r"\[SC\] token pass limit, back to hail")

FSK_CAT_KBPS = (2, 4, 8, 16, 32, 64, 128, 256)
FSK_CAT_NAV_HZ = (1, 2, 5, 5, 10, 10, 10, 10)
DEFAULT_300S_SOAK_TX_IDX = 5  # 64 ksym/s Vehicle TX -> Station RX
DEFAULT_300S_SOAK_RX_IDX = 4  # 32 ksym/s Station TX -> Vehicle RX (K2.4 cap)


def last_fsk(text: str) -> dict[str, int] | None:
    hits = FSK_LINE_RE.findall(text or "")
    if not hits:
        return None
    tx_i, tx_k, rx_i, rx_k, ovr, lk = hits[-1]
    return {
        "tx_idx": int(tx_i),
        "tx_kbps": int(tx_k),
        "rx_idx": int(rx_i),
        "rx_kbps": int(rx_k),
        "ovr": int(ovr),
        "lock": int(lk),
    }


def _check_power(bench: transport.Bench, name: str) -> tuple[bool, str, str]:
    vt = bench.vehicle_t()
    st = bench.station_t()
    v_ok, v_msg = power_verdict(vt)
    s_ok, s_msg = power_verdict(st) if st else (False, "no station t output")
    if not (v_ok and s_ok):
        bench.record(name, False, f"power fail: veh={v_msg}; stn={s_msg}")
        return False, vt, st
    return True, vt, st


def _wait_fsk_state(
    bench: transport.Bench,
    exp_veh_tx: int,
    exp_veh_rx: int,
    name: str,
    timeout_s: float = 20.0,
) -> bool:
    deadline = time.monotonic() + timeout_s
    last_vf = last_sf = None
    vt1 = st1 = ""
    while time.monotonic() < deadline:
        vt = bench.vehicle_t()
        st = bench.station_t()
        vf = last_fsk(vt)
        sf = last_fsk(st)
        last_vf, last_sf = vf, sf
        if (
            vf
            and sf
            and vf["tx_idx"] == exp_veh_tx
            and vf["rx_idx"] == exp_veh_rx
            and sf["tx_idx"] == exp_veh_rx
            and sf["rx_idx"] == exp_veh_tx
            and vf["ovr"] == 0
            and sf["ovr"] == 0
        ):
            v_ok, _ = power_verdict(vt)
            s_ok, _ = power_verdict(st)
            if not (v_ok and s_ok):
                bench.record(name, False, f"power mismatch after hop to {exp_veh_tx}/{exp_veh_rx}")
                return False
            nav_hz = FSK_CAT_NAV_HZ[exp_veh_tx]
            obs_s = max(1.6, 2.5 if nav_hz <= 2 else 1.6)
            v_tx0 = last_int(vt, TX_SENT_RE)
            s_rx0 = last_int(st, RX_PKTS_RE)
            time.sleep(obs_s)
            vt1 = bench.vehicle_t()
            st1 = bench.station_t()
            v_tx1 = last_int(vt1, TX_SENT_RE)
            s_rx1 = last_int(st1, RX_PKTS_RE)
            if (
                v_tx0 is not None
                and v_tx1 is not None
                and s_rx0 is not None
                and s_rx1 is not None
                and v_tx1 > v_tx0
                and s_rx1 > s_rx0
            ):
                bench.record(
                    name,
                    True,
                    f"veh FSK {vf['tx_idx']}({vf['tx_kbps']}k)/{vf['rx_idx']}({vf['rx_kbps']}k) ovr=0, "
                    f"stn FSK {sf['tx_idx']}({sf['tx_kbps']}k)/{sf['rx_idx']}({sf['rx_kbps']}k) ovr=0, "
                    f"tx {v_tx0}->{v_tx1}, rx {s_rx0}->{s_rx1}, 2dBm OK",
                )
                return True
        time.sleep(0.8)
    bench.record(
        name,
        False,
        f"timeout waiting FSK {exp_veh_tx}/{exp_veh_rx}: veh={last_vf} stn={last_sf}",
    )
    return False


def step_fsk_hop(bench: transport.Bench, exp_tx: int, exp_rx: int, name: str) -> bool:
    if not bench.enter_station_settings():
        bench.record(name, False, "station did not enter [settings]")
        return False
    s_mark = bench.stn.mark()
    bench.send_stn("f")
    seen = bench.wait(
        15.0,
        lambda: (
            "FSK_PRESET COMM_CHANGE" in bench.stn.snapshot_from(s_mark)
            and "[SC] COMM_CHANGE ok" in bench.stn.snapshot_from(s_mark)
        )
        or ("FSK_PRESET COMM_CHANGE refused" in bench.stn.snapshot_from(s_mark))
        or ("COMM_CHANGE revert hail" in bench.stn.snapshot_from(s_mark)),
        f"station COMM_CHANGE ok for {exp_tx}/{exp_rx}",
    )
    tail = bench.stn.snapshot_from(s_mark)
    if not seen or "refused" in tail or "revert hail" in tail:
        bench.record(name, False, f"FSK COMM_CHANGE did not complete: {tail[-240:]}")
        return False
    return _wait_fsk_state(bench, exp_tx, exp_rx, name)


def step_fsk_asym(bench: transport.Bench) -> bool:
    name = "fsk-asymmetric-256k-16k"
    if not bench.return_station_main():
        bench.record(name, False, "station not at [main]")
        return False
    mq = bench.stn.mark()
    bench.send_stn("q")
    if not bench.wait(4.0, lambda: "[debug]" in bench.stn.snapshot_from(mq), "station [debug]"):
        bench.record(name, False, "station did not enter [debug]")
        return False
    ma = bench.stn.mark()
    bench.send_stn("a")
    ok_cmd = bench.wait(
        15.0,
        lambda: "FSK_PRESET COMM_CHANGE tx=7(256k) rx=3(16k)" in bench.stn.snapshot_from(ma)
        and "[SC] COMM_CHANGE ok" in bench.stn.snapshot_from(ma),
        "asymmetric COMM_CHANGE ok",
    )
    bench.send_stn("z")
    bench.wait(4.0, lambda: "[main]" in bench.stn.snapshot_from(ma), "station [main]")
    if not ok_cmd:
        bench.record(name, False, f"asym debug a did not complete: {bench.stn.snapshot_from(ma)[-240:]}")
        return False
    if not _wait_fsk_state(bench, 7, 3, name):
        return False
    ack_ok, seq = steps.send_disarm(bench)
    if not ack_ok:
        bench.record("fsk-asymmetric-disarm-ack", False, "DISARM not ACK'd on 256k/16k")
        return False
    bench.record("fsk-asymmetric-disarm-ack", True, f"DISARM ACK'd seq={seq} on 256k/16k")
    return True


def step_fsk_brief_fade(bench: transport.Bench) -> bool:
    name = "fsk-brief-fade-rideout"
    if not bench.vehicle_to_main():
        bench.record(name, False, "vehicle not at [main]")
        return False
    v_mark = bench.veh.mark()
    dev_on = steps._set_vehicle_dev_mode(bench, True)
    armed = False
    try:
        if dev_on:
            mq = bench.veh.mark()
            bench.send_veh("q")
            if bench.wait(4.0, lambda: "[debug]" in bench.veh.snapshot_from(mq), "veh [debug]"):
                mg = bench.veh.mark()
                bench.send_veh("g", after=0.1)
                armed = bench.wait(
                    3.0,
                    lambda: "RADIO: brief fade 1200ms armed" in bench.veh.snapshot_from(mg),
                    "brief fade 1200ms armed",
                )
                bench.send_veh("z")
        bench.vehicle_to_main()
    finally:
        if dev_on:
            steps._set_vehicle_dev_mode(bench, False)
    if not armed:
        bench.record(name, False, "could not arm debug g brief fade")
        return False
    time.sleep(2.5)
    v_tail = bench.veh.snapshot_from(v_mark)
    if PA4_RE.search(v_tail) or "[SC] COMM_CHANGE revert hail" in v_tail:
        bench.record(name, False, "premature hail revert during 1.2 s brief fade")
        return False
    vt = bench.vehicle_t()
    vf = last_fsk(vt)
    if not vf or vf["tx_idx"] != 7 or vf["rx_idx"] != 3:
        bench.record(name, False, f"expected vehicle to hold FSK 7/3 after fade, got {vf}")
        return False
    ack_ok, seq = steps.send_disarm(bench)
    bench.record(
        name,
        ack_ok,
        f"0 hail reverts, held FSK 7/3 ovr={vf['ovr']}, post-fade DISARM ACK={ack_ok} seq={seq}",
    )
    return ack_ok


def step_pa4_station_reboot(bench: transport.Bench) -> bool:
    name = "fsk-pa4-station-reboot-from-256k"
    v_mark = bench.veh.mark()
    why = bench.reboot_role("station")
    if why:
        bench.record(name, False, f"station reboot fail: {why}")
        return False
    bench.wait(
        8.0,
        lambda: "RocketChip" in bench.stn.snapshot_text(),
        "station boot banner after reboot",
    )
    steps._set_sc_trace(bench, "station", True)
    pa4_seen = bench.wait(
        20.0,
        lambda: PA4_RE.search(bench.veh.snapshot_from(v_mark)) is not None,
        "vehicle [SC] token pass limit, back to hail",
    )
    if not pa4_seen:
        bench.record(name, False, "vehicle did not log PA4 token pass limit back to hail")
        return False
    relinked, _ = steps.wait_relink(bench, 25.0)
    if not relinked:
        bench.record(name, False, "boards did not relink after PA4 hail revert")
        return False
    ack_ok, seq = steps.send_disarm(bench)
    steps._return_to_pad(bench)
    bench.record(
        name,
        ack_ok,
        f"PA4 hail revert seen from 256k/16k, relinked on LoRa hail, DISARM ACK={ack_ok} seq={seq}",
    )
    return ack_ok


def step_od3_fsk_to_lora(bench: transport.Bench) -> bool:
    name = "od3-fsk-to-lora-roundtrip"
    if not bench.enter_station_settings():
        bench.record(name, False, "station did not enter [settings]")
        return False
    sm = bench.stn.mark()
    bench.send_stn("m")
    ok_cmd = bench.wait(
        15.0,
        lambda: "MODEM_PRESET COMM_CHANGE LoRa idx=2" in bench.stn.snapshot_from(sm)
        and "[SC] COMM_CHANGE ok" in bench.stn.snapshot_from(sm),
        "LoRa modem COMM_CHANGE ok",
    )
    if not ok_cmd:
        bench.record(name, False, f"settings m did not complete: {bench.stn.snapshot_from(sm)[-240:]}")
        return False
    time.sleep(2.0)
    vt = bench.vehicle_t()
    st = bench.station_t()
    if last_fsk(vt) is not None or last_fsk(st) is not None:
        bench.record(name, False, f"expected LoRa (no FSK line), got veh={last_fsk(vt)} stn={last_fsk(st)}")
        return False
    v_ok, _ = power_verdict(vt)
    s_ok, _ = power_verdict(st)
    steps._return_to_pad(bench)
    ack_ok, seq = steps.send_disarm(bench)
    ok = v_ok and s_ok and ack_ok
    bench.record(name, ok, f"FSK -> LoRa idx=2 OK, 2dBm={v_ok and s_ok}, DISARM ACK={ack_ok} seq={seq}")
    return ok


def fsk_nav_airtime_us(symbol_rate_bps: int, pltu_bytes: int = 69) -> int:
    # 8B 0x55 preamble + (128 acq + pltu*8 + 128 tail)*2 coded channel symbols.
    syms = (8 * 8) + ((128 + (pltu_bytes * 8) + 128) * 2)
    return int(((syms * 1_000_000) + symbol_rate_bps - 1) // symbol_rate_bps)


def run_fsk_300s_soak(bench: transport.Bench, duration_s: float, out_dir: Path) -> dict[str, Any]:
    name = f"fsk-{int(duration_s)}s-soak-2dBm"
    v0_t = s0._cli_t_ext(bench, "vehicle")
    s0_t = s0._cli_t_ext(bench, "station")
    vf0 = last_fsk(v0_t)
    sf0 = last_fsk(s0_t)
    if not vf0 or not sf0 or vf0["tx_idx"] != DEFAULT_300S_SOAK_TX_IDX:
        raise RuntimeError(f"soak start rate mismatch: veh={vf0} stn={sf0}")
    if not s0._station_to_pad(bench):
        raise RuntimeError("station failed to return to ANSI pad")
    stn_mark = bench.stn.mark()
    t0 = time.monotonic()
    next_hb = 60.0
    while True:
        el = time.monotonic() - t0
        if el >= duration_s:
            break
        if el >= next_hb:
            smps = s0.parse_dashboard_samples(bench.stn.snapshot_from(stn_mark))
            ls = smps[-1] if smps else {}
            print(
                f"  [soak t={el:5.0f}s/{duration_s:.0f}s] samples={len(smps)} "
                f"RSSI={ls.get('rssi')} Pkts={ls.get('pkts')} Seq={ls.get('seq')}",
                flush=True,
            )
            next_hb += 60.0
        time.sleep(min(0.5, max(0.05, duration_s - (time.monotonic() - t0))))
    span_s = time.monotonic() - t0
    pad_text = bench.stn.snapshot_from(stn_mark)
    v1_t = s0._cli_t_ext(bench, "vehicle")
    s1_t = s0._cli_t_ext(bench, "station")
    v_diag = s0._diag_qd(bench, "vehicle")
    s_diag = s0._diag_qd(bench, "station")
    s0._station_to_pad(bench)

    row = s0.score_baseline_run(1, span_s, v0_t, s0_t, v1_t, s1_t, v_diag, s_diag, pad_text)
    vf1 = last_fsk(v1_t) or {}
    sf1 = last_fsk(s1_t) or {}
    nav_us = fsk_nav_airtime_us(64000, 69)
    rep_us = fsk_nav_airtime_us(32000, 14)
    row["toa_nav_us"] = nav_us
    row["toa_rep_us"] = rep_us
    row["air_us_per_payload_byte"] = nav_us / float(s0.NAV_USER_BYTES)
    row["veh_fsk_end"] = vf1
    row["stn_fsk_end"] = sf1

    ok = (
        (row["veh_tx_sent_delta"] or 0) > 0
        and (row["stn_rx_pkts_delta"] or 0) > 0
        and row["veh_copp_lock_end"]
        and row["stn_copp_lock_end"]
        and vf1.get("ovr", 1) == 0
        and sf1.get("ovr", 1) == 0
        and (row["tx_busy_drop_delta"] or 0) == 0
        and (row["veh_copp_sync_loss_delta"] or 0) == 0
        and (row["stn_copp_sync_loss_delta"] or 0) == 0
        and (row["dl_loss_pct"] is not None and row["dl_loss_pct"] <= 1.64)
        and (row["stn_rx_win_miss_delta"] or 0) <= 1
    )
    detail = (
        f"span={span_s:.1f}s veh_tx={row['veh_tx_sent_delta']} stn_rx={row['stn_rx_pkts_delta']} "
        f"loss={row['dl_loss_pct']:.2f}% air={row['air_us_per_payload_byte']:.1f}us/B "
        f"veh_duty={row['veh_duty_pct']:.2f}% ovr={vf1.get('ovr')}/{sf1.get('ovr')} "
        f"rx_win_miss={row['stn_rx_win_miss_delta']} tx_busy_drop={row['tx_busy_drop_delta']}"
    )
    bench.record(name, ok, detail)
    if not ok:
        raise RuntimeError(f"{name} failed acceptance gate: {detail}")
    return row


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Stage 3 live two-board FSK acceptance & soak")
    ap.add_argument("--vehicle-port", default=None)
    ap.add_argument("--station-port", default=None)
    ap.add_argument("--vehicle-serial", default=None)
    ap.add_argument("--station-serial", default=None)
    ap.add_argument("--soak-duration", type=float, default=300.0)
    ap.add_argument("--skip-soak", action="store_true")
    ap.add_argument("--out-dir", default="logs/soak/stage3_fsk_acceptance")
    args = ap.parse_args(argv)

    out_dir = Path(args.out_dir)
    bench, picks = s0._open_bench(args, out_dir)
    soak_row: dict[str, Any] | None = None
    rc = 1
    try:
        steps._set_sc_trace_both(bench, True)
        ok_p, _, _ = _check_power(bench, "init-lora-2dBm")
        if not ok_p:
            return 1
        s0._station_to_pad(bench)
        ack0, seq0 = steps.send_disarm(bench)
        bench.record("init-lora-2dBm", ack0, f"initial LoRa link 2dBm, DISARM ACK={ack0} seq={seq0}")
        if not ack0:
            return 1

        if not step_fsk_hop(bench, 4, 4, "od3-lora-to-fsk-32k"):
            return 1
        ack1, seq1 = steps.send_disarm(bench)
        bench.record("od3-fsk-32k-disarm", ack1, f"DISARM ACK={ack1} seq={seq1} on FSK 32k")
        if not ack1:
            return 1

        # 20-hop 8-rate FSK sweep: cycles indices 5,6,7,0,1,2,3,4 across 20 hops.
        cur_dl = 4
        for hop in range(1, 21):
            nxt_tx = (cur_dl + 1) % 8
            nxt_rx = nxt_tx if nxt_tx <= 4 else 4
            if not step_fsk_hop(bench, nxt_tx, nxt_rx, f"fsk-hop-{hop:02d}-{FSK_CAT_KBPS[nxt_tx]}k"):
                return 1
            cur_dl = nxt_tx
        s0._station_to_pad(bench)
        ack20, seq20 = steps.send_disarm(bench)
        bench.record("fsk-20hop-disarm", ack20, f"post-20-hop DISARM ACK={ack20} seq={seq20}")
        if not ack20:
            return 1

        if not step_fsk_asym(bench):
            return 1
        if not steps.step_forced_tx_timeout(bench):
            return 1
        ack_to, seq_to = steps.send_disarm(bench)
        bench.record("fsk-forced-timeout-disarm", ack_to, f"post-timeout DISARM ACK={ack_to} seq={seq_to}")
        if not ack_to:
            return 1

        if not step_fsk_brief_fade(bench):
            return 1
        if not step_pa4_station_reboot(bench):
            return 1

        if not step_fsk_hop(bench, 4, 4, "od3-fsk-32k-before-lora"):
            return 1
        if not step_od3_fsk_to_lora(bench):
            return 1

        if not args.skip_soak:
            if not step_fsk_hop(bench, 4, 4, "soak-setup-32k"):
                return 1
            if not step_fsk_hop(bench, DEFAULT_300S_SOAK_TX_IDX, DEFAULT_300S_SOAK_RX_IDX, "soak-setup-64k-32k"):
                return 1
            soak_row = run_fsk_300s_soak(bench, args.soak_duration, out_dir)
            if not step_od3_fsk_to_lora(bench):
                return 1

        steps._set_sc_trace_both(bench, False)
        steps._return_to_pad(bench)
        rc = 0
    finally:
        s0._close_bench(bench)

    summary = {
        "picks": {r: {"port": p.port, "serial": p.serial} for r, p in picks.items()},
        "steps": [{"name": st.name, "ok": st.ok, "detail": st.detail, "rf": st.rf} for st in bench.steps],
        "soak": soak_row,
        "all_ok": (rc == 0) and all(st.ok for st in bench.steps),
    }
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"\nStage 3 FSK Bench {'PASS' if summary['all_ok'] else 'FAIL'} ({len(bench.steps)} steps) -> {out_dir}", flush=True)
    return 0 if summary["all_ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
