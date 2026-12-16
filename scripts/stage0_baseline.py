#!/usr/bin/env python3
"""Stage 0 hardware measurement tool: B3 FEI soak and 3x300s LoRa baselines.

Reuses scripts/radio_link_bench transport and parsers (DTR held low on open,
FORBIDDEN_KEYS/STATION_FORBIDDEN_KEYS enforced, boards.local.json serial
matching, single-'x' station menu entry). Does not reboot boards or mutate
catalog/power settings. Sits outside [gate] in firmware_paths.txt so running
or updating it keeps the push-gate bench note intact.
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import math
import os
import re
import statistics
import sys
import time
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from radio_link_bench import transport  # noqa: E402
from radio_link_bench.constants import SEQ_MOD  # noqa: E402
from radio_link_bench.parsers import (  # noqa: E402
    FEI_RE,
    ID_FLIGHT_RE,
    LINK_EXT_RE,
    LINK_RE,
    RX_PKTS_RE,
    TX_FAIL_RE,
    TX_SENT_RE,
    has_copp_lock,
    last_cfg,
    last_fei,
    last_int,
    last_link,
    last_link_ext,
    last_preset,
    power_verdict,
)

NAV_USER_BYTES = 51
NAV_PLTU_BYTES = 69
REPORT_PLTU_BYTES = 14

RATE_HDR_RE = re.compile(r"(?m)^(?:\[[^\]]*\][ \t]*)?RATE:?[ \t]+window_ms=(\d+)")
RATE_INT_RE = re.compile(r"\b([A-Za-z_][A-Za-z0-9_]*)=(\d+)(?![\d.])")
RATE_KEYS = (
    "nav_submit",
    "pltu_post",
    "tx_start",
    "tx_done",
    "tx_busy_drop",
    "tx_hold_replace",
    "rx_crc_ok",
    "rx_crc_fail",
    "station_tx",
)
STAMP_LINE_RE = re.compile(r"^\[(\d{2}:\d{2}:\d{2}\.\d{3})\]\s*(.*)$")


def parse_rate_block(text: str) -> dict[str, int] | None:
    """Return the last RATE block dict {window_ms, ...} or None."""
    headers = list(RATE_HDR_RE.finditer(text or ""))
    if not headers:
        return None
    hdr = headers[-1]
    nl = text.find("\n", hdr.start())
    body = ""
    if nl >= 0:
        rows: list[str] = []
        for line in text[nl + 1 :].split("\n"):
            stripped = STAMP_LINE_RE.sub(r"\2", line)
            if stripped.startswith(" ") or stripped.startswith("\t"):
                rows.append(stripped)
                continue
            break
        body = "\n".join(rows)
    out: dict[str, int] = {"window_ms": int(hdr.group(1))}
    for m in RATE_INT_RE.finditer(body):
        out[m.group(1)] = int(m.group(2))
    return out


def parse_diag_block(text: str) -> dict[str, int | None]:
    """Extract AO_Radio queue high-water, MSP depth, and RcLog dropped/high."""
    msp_m = list(re.finditer(r"\[MSP\]\s+initial=\S+\s+min=\S+\s+depth=(\d+)\s+bytes", text or ""))
    q_m = list(re.finditer(r"AO_Radio\s+depth=(\d+)\s+use=(\d+)\s+high=(\d+)", text or ""))
    rc_m = list(re.finditer(r"\[RcLog\]\s+dropped=(\d+)\s+bytes\s+high_water=(\d+)\s+bytes", text or ""))
    return {
        "msp_depth_bytes": int(msp_m[-1].group(1)) if msp_m else None,
        "ao_radio_q_depth": int(q_m[-1].group(1)) if q_m else None,
        "ao_radio_q_high": int(q_m[-1].group(3)) if q_m else None,
        "rclog_dropped_bytes": int(rc_m[-1].group(1)) if rc_m else None,
        "rclog_high_water_bytes": int(rc_m[-1].group(2)) if rc_m else None,
    }


def lora_airtime_us(sf: int, bw_khz: int, payload_bytes: int, cr: int) -> int:
    """SX1276 DS §4.1.1.6 integer airtime matching rfm95w_airtime_us()."""
    bw = bw_khz if bw_khz > 0 else 125
    t_sym = (1 << sf) * 1000 // bw
    t_pre = (t_sym * 49) // 4
    num = 8 * payload_bytes - 4 * sf + 44
    den = 4 * sf
    chunks = 0 if num <= 0 else (num + den - 1) // den
    n_pay = 8 + chunks * cr
    return t_pre + n_pay * t_sym


def parse_dashboard_samples(text: str) -> list[dict[str, int]]:
    """Parse ANSI-stripped station dashboard paints into samples with RSSI/SNR/Pkts/Seq."""
    samples: list[dict[str, int]] = []
    rssi: int | None = None
    snr: int | None = None
    pkts: int | None = None
    crc: int | None = None
    for line in (text or "").splitlines():
        m_rssi = re.search(r"RSSI:\s*(-?\d+)\s*dBm", line)
        if m_rssi:
            rssi = int(m_rssi.group(1))
        m_snr = re.search(r"SNR:\s*(-?\d+)\s*dB", line)
        if m_snr:
            snr = int(m_snr.group(1))
        m_pkts = re.search(r"Pkts:\s*(\d+)\s+CRC:\s*(\d+)", line)
        if m_pkts:
            pkts = int(m_pkts.group(1))
            crc = int(m_pkts.group(2))
        m_seq = re.search(r"Seq:\s*(\d+)", line)
        if m_seq and rssi is not None:
            samples.append(
                {
                    "seq": int(m_seq.group(1)),
                    "rssi": rssi,
                    "snr": snr if snr is not None else 0,
                    "has_snr": 1 if snr is not None else 0,
                    "pkts": pkts if pkts is not None else -1,
                    "crc": crc if crc is not None else -1,
                }
            )
    return samples


def seq_gap(prev: int, cur: int) -> int:
    d = (cur - prev) % SEQ_MOD
    return 0 if d == 0 else d - 1


def longest_seq_miss(samples: list[dict[str, int]]) -> dict[str, int]:
    """Compute unique new-pkt paints, seq steps, total missed seqs, and max gap."""
    fresh_pkts = 0
    last_pkt = -1
    seqs: list[int] = []
    for s in samples:
        p = s["pkts"]
        if p > last_pkt:
            fresh_pkts += 1
            last_pkt = p
            seqs.append(s["seq"])
    longest = 0
    steps = 0
    missed = 0
    prev: int | None = None
    for seq in seqs:
        if prev is None:
            prev = seq
            continue
        if seq == prev:
            continue
        steps += 1
        gap = seq_gap(prev, seq)
        missed += gap
        if gap > longest:
            longest = gap
        prev = seq
    return {
        "fresh_pkts": fresh_pkts,
        "seq_steps": steps,
        "seq_missed": missed,
        "longest_drop_run": longest,
    }


def summary_stats(vals: list[float]) -> dict[str, float] | None:
    if not vals:
        return None
    return {
        "n": float(len(vals)),
        "mean": statistics.fmean(vals),
        "min": min(vals),
        "max": max(vals),
        "stdev": statistics.stdev(vals) if len(vals) >= 2 else 0.0,
    }


def linear_slope_per_min(t_sec: list[float], ys: list[float]) -> float | None:
    """Ordinary least-squares slope in units of y per minute."""
    if len(t_sec) < 2 or len(t_sec) != len(ys):
        return None
    x_min = [t / 60.0 for t in t_sec]
    xm = statistics.fmean(x_min)
    ym = statistics.fmean(ys)
    denom = sum((x - xm) ** 2 for x in x_min)
    if denom <= 0.0:
        return None
    numer = sum((x - xm) * (y - ym) for x, y in zip(x_min, ys))
    return numer / denom


def _delta(end: int | None, start: int | None) -> int | None:
    if end is None or start is None:
        return None
    return end - start


def _cli_t_ext(bench: transport.Bench, role: str) -> str:
    """Issue CLI `t` on `vehicle` or `station`, waiting for LINK_EXT line."""
    if role == "station" and not bench.return_station_main():
        return ""
    if role == "vehicle" and not bench.vehicle_to_main():
        return ""
    logger = bench.veh if role == "vehicle" else bench.stn
    mark = logger.mark()
    logger.send(b"t")
    bench.wait(
        3.5,
        lambda: "LINK_EXT " in logger.snapshot_from(mark),
        f"{role} CLI t (LINK_EXT)",
    )
    time.sleep(0.08)
    return logger.snapshot_from(mark)


def _diag_qd(bench: transport.Bench, role: str) -> str:
    """Run debug `q -> d -> z` on `vehicle` or `station`, returning diag text."""
    if role == "station" and not bench.return_station_main():
        return ""
    if role == "vehicle" and not bench.vehicle_to_main():
        return ""
    logger = bench.veh if role == "vehicle" else bench.stn
    send_fn = bench.send_stn if role == "station" else bench.send_veh

    m1 = logger.mark()
    send_fn("q")
    if not bench.wait(4.0, lambda: "[debug]" in logger.snapshot_from(m1), f"{role} [debug]"):
        return ""
    m2 = logger.mark()
    send_fn("d")
    bench.wait(
        4.0,
        lambda: "========================" in logger.snapshot_from(m2) or "[RcLog]" in logger.snapshot_from(m2),
        f"{role} diag output",
    )
    text = logger.snapshot_from(m2)
    m3 = logger.mark()
    send_fn("z")
    bench.wait(4.0, lambda: "[main]" in logger.snapshot_from(m3), f"{role} [main] after d")
    return text


def _station_to_pad(bench: transport.Bench) -> bool:
    if bench.stn_on_pad():
        return True
    if not bench.return_station_main():
        return False
    mark = bench.stn.mark()
    bench.send_stn("z")
    return bench.wait(
        5.0,
        lambda: "=== RocketChip Ground Station ===" in bench.stn.snapshot_from(mark),
        "station ANSI pad",
    )


def _verify_board_cfg(text: str, role: str) -> dict[str, int]:
    ok, msg = power_verdict(text)
    if not ok:
        raise RuntimeError(f"{role} power check failed: {msg}")
    m = re.search(r"CFG:\s*BW=(\d+)\s+SF=(\d+)\s+CR=(\d+)\s+nav=(\d+)Hz\s+pwr=(\d+)dBm", text)
    if m is None:
        raise RuntimeError(f"{role} CFG line missing")
    return {
        "bw": int(m.group(1)),
        "sf": int(m.group(2)),
        "cr": int(m.group(3)),
        "nav": int(m.group(4)),
        "pwr": int(m.group(5)),
    }


def _extract_t_snapshot(text: str, role: str) -> dict[str, Any]:
    tx_s = last_int(text, TX_SENT_RE)
    tx_f = last_int(text, TX_FAIL_RE)
    rx_p = last_int(text, RX_PKTS_RE)
    rx_c = last_int(text, r"(\d+)\s+CRC err")
    flight = re.findall(ID_FLIGHT_RE, text or "")
    return {
        "role": role,
        "flight": flight[-1] if flight else None,
        "cfg": last_cfg(text),
        "preset": last_preset(text),
        "copp_lock": has_copp_lock(text),
        "tx_sent": tx_s,
        "tx_fail": tx_f,
        "rx_pkts": rx_p,
        "rx_crc_err": rx_c,
        "fei": last_fei(text),
        "link": last_link(text),
        "link_ext": last_link_ext(text),
        "rate": parse_rate_block(text),
    }


def score_baseline_run(
    run_idx: int,
    span_s: float,
    v0_t: str,
    s0_t: str,
    v1_t: str,
    s1_t: str,
    v_diag_text: str,
    s_diag_text: str,
    pad_text: str,
) -> dict[str, Any]:
    """Compute all §5.1 + LINK_EXT + FEI metrics for one baseline window."""
    v0 = _extract_t_snapshot(v0_t, "vehicle")
    s0 = _extract_t_snapshot(s0_t, "station")
    v1 = _extract_t_snapshot(v1_t, "vehicle")
    s1 = _extract_t_snapshot(s1_t, "station")

    vcfg = _verify_board_cfg(v1_t, "vehicle")
    scfg = _verify_board_cfg(s1_t, "station")
    bw, sf, cr, nav_hz = vcfg["bw"], vcfg["sf"], vcfg["cr"], vcfg["nav"]

    vr0, vr1 = v0["rate"] or {}, v1["rate"] or {}
    sr0, sr1 = s0["rate"] or {}, s1["rate"] or {}
    veh_rate_span_s = ((vr1["window_ms"] - vr0["window_ms"]) / 1000.0) if ("window_ms" in vr0 and "window_ms" in vr1) else span_s
    stn_rate_span_s = ((sr1["window_ms"] - sr0["window_ms"]) / 1000.0) if ("window_ms" in sr0 and "window_ms" in sr1) else span_s

    d_tx_sent = _delta(v1["tx_sent"], v0["tx_sent"])
    d_rx_pkts = _delta(s1["rx_pkts"], s0["rx_pkts"])
    d_stn_crc_err = _delta(s1["rx_crc_err"], s0["rx_crc_err"])
    d_veh_rx_pkts = _delta(v1["rx_pkts"], v0["rx_pkts"])
    d_veh_crc_err = _delta(v1["rx_crc_err"], v0["rx_crc_err"])

    vl0, vl1 = v0["link"] or {}, v1["link"] or {}
    sl0, sl1 = s0["link"] or {}, s1["link"] or {}
    ve0, ve1 = v0["link_ext"] or {}, v1["link_ext"] or {}
    se0, se1 = s0["link_ext"] or {}, s1["link_ext"] or {}

    d_stn_tx = _delta(sr1.get("station_tx"), sr0.get("station_tx"))
    d_veh_tx_busy = _delta(vr1.get("tx_busy_drop"), vr0.get("tx_busy_drop"))
    d_veh_tx_hold = _delta(vr1.get("tx_hold_replace"), vr0.get("tx_hold_replace"))
    d_nav_submit = _delta(vr1.get("nav_submit"), vr0.get("nav_submit"))
    d_pltu_post = _delta(vr1.get("pltu_post"), vr0.get("pltu_post"))
    d_tx_start = _delta(vr1.get("tx_start"), vr0.get("tx_start"))
    d_tx_done = _delta(vr1.get("tx_done"), vr0.get("tx_done"))
    d_stn_crc_ok = _delta(sr1.get("rx_crc_ok"), sr0.get("rx_crc_ok"))
    d_stn_crc_fail = _delta(sr1.get("rx_crc_fail"), sr0.get("rx_crc_fail"))

    pad_samples = parse_dashboard_samples(pad_text)
    seq_info = longest_seq_miss(pad_samples)
    fresh_samples = []
    last_p = -1
    for smp in pad_samples:
        if smp["pkts"] > last_p:
            fresh_samples.append(smp)
            last_p = smp["pkts"]
    rssi_st = summary_stats([float(smp["rssi"]) for smp in fresh_samples])
    snr_st = summary_stats([float(smp["snr"]) for smp in fresh_samples if smp["has_snr"]])

    toa_nav_us = lora_airtime_us(sf, bw, NAV_PLTU_BYTES, cr)
    toa_rep_us = lora_airtime_us(sf, bw, REPORT_PLTU_BYTES, cr)
    air_per_payload_byte_us = toa_nav_us / float(NAV_USER_BYTES)

    loss_pct = (
        100.0 * (d_tx_sent - d_rx_pkts) / float(d_tx_sent)
        if d_tx_sent and d_rx_pkts is not None
        else None
    )
    up_loss_pct = (
        100.0 * (d_stn_tx - d_veh_rx_pkts) / float(d_stn_tx)
        if d_stn_tx and d_veh_rx_pkts is not None
        else None
    )

    def _turn_avg_run(e0: dict[str, int], e1: dict[str, int]) -> float | None:
        n0, n1 = e0.get("turn_n"), e1.get("turn_n")
        a0, a1 = e0.get("turn_avg_us"), e1.get("turn_avg_us")
        if n0 is None or n1 is None or a0 is None or a1 is None or n1 <= n0:
            return float(a1) if a1 is not None else None
        est_sum = (n1 * a1) - (n0 * a0)
        return est_sum / float(n1 - n0) if est_sum >= 0 else float(a1)

    v_diag = parse_diag_block(v_diag_text)
    s_diag = parse_diag_block(s_diag_text)

    d_veh_air_ms = _delta(vl1.get("air_ms"), vl0.get("air_ms"))
    d_stn_air_ms = _delta(sl1.get("air_ms"), sl0.get("air_ms"))

    return {
        "run": run_idx,
        "span_s": span_s,
        "veh_rate_span_s": veh_rate_span_s,
        "stn_rate_span_s": stn_rate_span_s,
        "veh_flight": v1["flight"],
        "stn_flight": s1["flight"],
        "cfg_veh": vcfg,
        "cfg_stn": scfg,
        "veh_copp_lock_end": v1["copp_lock"],
        "stn_copp_lock_end": s1["copp_lock"] or has_copp_lock(pad_text[-800:] if len(pad_text) > 800 else pad_text),
        "veh_tx_sent_delta": d_tx_sent,
        "stn_rx_pkts_delta": d_rx_pkts,
        "dl_missing_frames": (d_tx_sent - d_rx_pkts) if (d_tx_sent is not None and d_rx_pkts is not None) else None,
        "dl_loss_pct": loss_pct,
        "stn_crc_err_delta": d_stn_crc_err,
        "stn_rate_crc_ok_delta": d_stn_crc_ok,
        "stn_rate_crc_fail_delta": d_stn_crc_fail,
        "stn_link_delivered_delta": _delta(sl1.get("delivered"), sl0.get("delivered")),
        "stn_link_missing_delta": _delta(sl1.get("missing"), sl0.get("missing")),
        "stn_link_crc_fail_delta": _delta(sl1.get("crc_fail"), sl0.get("crc_fail")),
        "stn_copp_rtx_delta": _delta(sl1.get("copp_rtx"), sl0.get("copp_rtx")),
        "stn_copp_sync_loss_delta": _delta(sl1.get("copp_sync_loss"), sl0.get("copp_sync_loss")),
        "veh_link_delivered_delta": _delta(vl1.get("delivered"), vl0.get("delivered")),
        "veh_link_missing_delta": _delta(vl1.get("missing"), vl0.get("missing")),
        "veh_link_crc_fail_delta": _delta(vl1.get("crc_fail"), vl0.get("crc_fail")),
        "veh_copp_rtx_delta": _delta(vl1.get("copp_rtx"), vl0.get("copp_rtx")),
        "veh_copp_sync_loss_delta": _delta(vl1.get("copp_sync_loss"), vl0.get("copp_sync_loss")),
        "veh_rx_pkts_delta": d_veh_rx_pkts,
        "veh_crc_err_delta": d_veh_crc_err,
        "stn_tx_delta": d_stn_tx,
        "ul_loss_pct": up_loss_pct,
        "pad_fresh_pkts": seq_info["fresh_pkts"],
        "pad_seq_missed": seq_info["seq_missed"],
        "pad_longest_drop_run": seq_info["longest_drop_run"],
        "tx_busy_drop_delta": d_veh_tx_busy,
        "tx_hold_replace_delta": d_veh_tx_hold,
        "tx_consec_fail_end": v1["tx_fail"],
        "tx_start_minus_done": (d_tx_start - d_tx_done) if (d_tx_start is not None and d_tx_done is not None) else None,
        "rssi_n": int(rssi_st["n"]) if rssi_st else 0,
        "rssi_mean_dbm": rssi_st["mean"] if rssi_st else None,
        "rssi_min_dbm": rssi_st["min"] if rssi_st else None,
        "rssi_max_dbm": rssi_st["max"] if rssi_st else None,
        "rssi_stdev_db": rssi_st["stdev"] if rssi_st else None,
        "snr_n": int(snr_st["n"]) if snr_st else 0,
        "snr_mean_db": snr_st["mean"] if snr_st else None,
        "snr_min_db": snr_st["min"] if snr_st else None,
        "snr_max_db": snr_st["max"] if snr_st else None,
        "snr_stdev_db": snr_st["stdev"] if snr_st else None,
        "toa_nav_us": toa_nav_us,
        "toa_rep_us": toa_rep_us,
        "air_us_per_payload_byte": air_per_payload_byte_us,
        "veh_link_air_ms_delta": d_veh_air_ms,
        "veh_link_air_bytes_delta": _delta(vl1.get("air_bytes"), vl0.get("air_bytes")),
        "stn_link_air_ms_delta": d_stn_air_ms,
        "stn_link_air_bytes_delta": _delta(sl1.get("air_bytes"), sl0.get("air_bytes")),
        "payload_bps": (d_rx_pkts * NAV_USER_BYTES / span_s) if (d_rx_pkts is not None and span_s > 0) else None,
        "offered_nav_hz": (d_nav_submit / veh_rate_span_s) if (d_nav_submit is not None and veh_rate_span_s > 0) else None,
        "delivered_rx_hz": (d_rx_pkts / span_s) if (d_rx_pkts is not None and span_s > 0) else None,
        "veh_tx_hz": (d_tx_sent / veh_rate_span_s) if (d_tx_sent is not None and veh_rate_span_s > 0) else None,
        "stn_tx_hz": (d_stn_tx / stn_rate_span_s) if (d_stn_tx is not None and stn_rate_span_s > 0) else None,
        "veh_duty_pct": (100.0 * d_veh_air_ms / (veh_rate_span_s * 1000.0)) if (d_veh_air_ms is not None and veh_rate_span_s > 0) else None,
        "stn_duty_pct": (100.0 * d_stn_air_ms / (stn_rate_span_s * 1000.0)) if (d_stn_air_ms is not None and stn_rate_span_s > 0) else None,
        "veh_rx_win_miss_delta": _delta(ve1.get("rx_win_miss"), ve0.get("rx_win_miss")),
        "veh_turn_n_delta": _delta(ve1.get("turn_n"), ve0.get("turn_n")),
        "veh_turn_avg_us_run": _turn_avg_run(ve0, ve1),
        "veh_turn_max_us": ve1.get("turn_max_us"),
        "veh_asm_miss_delta": _delta(ve1.get("asm_miss"), ve0.get("asm_miss")),
        "stn_rx_win_miss_delta": _delta(se1.get("rx_win_miss"), se0.get("rx_win_miss")),
        "stn_turn_n_delta": _delta(se1.get("turn_n"), se0.get("turn_n")),
        "stn_turn_avg_us_run": _turn_avg_run(se0, se1),
        "stn_turn_max_us": se1.get("turn_max_us"),
        "stn_asm_miss_delta": _delta(se1.get("asm_miss"), se0.get("asm_miss")),
        "veh_ao_radio_q_high": v_diag["ao_radio_q_high"],
        "stn_ao_radio_q_high": s_diag["ao_radio_q_high"],
        "veh_msp_depth_bytes": v_diag["msp_depth_bytes"],
        "stn_msp_depth_bytes": s_diag["msp_depth_bytes"],
        "veh_rclog_dropped": v_diag["rclog_dropped_bytes"],
        "stn_rclog_dropped": s_diag["rclog_dropped_bytes"],
        "veh_fei_start": v0["fei"],
        "veh_fei_end": v1["fei"],
        "stn_fei_start": s0["fei"],
        "stn_fei_end": s1["fei"],
        "nav_submit_delta": d_nav_submit,
        "pltu_post_delta": d_pltu_post,
    }


def aggregate_runs(runs: list[dict[str, Any]]) -> dict[str, dict[str, float]]:
    """Compute mean/min/max/stdev across numeric scalar fields of all runs."""
    out: dict[str, dict[str, float]] = {}
    if not runs:
        return out
    keys = [
        k for k, v in runs[0].items()
        if isinstance(v, (int, float)) and not isinstance(v, bool)
    ]
    for k in keys:
        vals = [float(r[k]) for r in runs if isinstance(r.get(k), (int, float)) and not isinstance(r.get(k), bool)]
        st = summary_stats(vals)
        if st is not None:
            out[k] = st
    return out


def analyze_fei_samples(samples: list[dict[str, Any]]) -> dict[str, Any]:
    """Summarize FEI samples per board (count, mean/min/max/stdev, drift)."""
    out: dict[str, Any] = {}
    for role in ("vehicle", "station"):
        rows = [r for r in samples if r["role"] == role and r.get("ppm") is not None]
        ts_list = [float(r["t_s"]) for r in rows]
        hz_list = [float(r["hz"]) for r in rows]
        ppm_list = [float(r["ppm"]) for r in rows]
        out[role] = {
            "count": len(rows),
            "hz": summary_stats(hz_list),
            "ppm": summary_stats(ppm_list),
            "drift_ppm_per_min": linear_slope_per_min(ts_list, ppm_list),
        }
    v_ppm = out["vehicle"]["ppm"]
    s_ppm = out["station"]["ppm"]
    if v_ppm and s_ppm:
        out["sign_symmetry_sum_ppm"] = v_ppm["mean"] + s_ppm["mean"]
        out["diff_ppm"] = abs(v_ppm["mean"] - s_ppm["mean"]) / 2.0
    return out


def _open_bench(args: argparse.Namespace, out_dir: Path) -> tuple[transport.Bench, dict]:
    picks = transport.resolve_boards(args)
    if isinstance(picks, str):
        raise RuntimeError(f"resolve_boards failed: {picks}")
    out_dir.mkdir(parents=True, exist_ok=True)
    veh_ser = transport.open_cdc(picks["vehicle"].port)
    try:
        stn_ser = transport.open_cdc(picks["station"].port)
    except Exception:
        veh_ser.close()
        raise
    veh = transport.PortLogger("veh", veh_ser, str(out_dir / "veh_raw.log"))
    stn = transport.PortLogger("stn", stn_ser, str(out_dir / "stn_raw.log"))
    veh.start()
    stn.start()
    bench = transport.Bench(veh=veh, stn=stn, deadline=time.monotonic() + 3600.0, picks=picks)
    time.sleep(2.0)
    return bench, picks


def _close_bench(bench: transport.Bench) -> None:
    for lg in (bench.veh, bench.stn):
        lg.stop()
        try:
            lg.ser.close()
        except OSError:
            pass


def run_fei_mode(args: argparse.Namespace) -> int:
    out_dir = Path(args.out_dir)
    bench, picks = _open_bench(args, out_dir)
    samples: list[dict[str, Any]] = []
    try:
        if not bench.vehicle_to_main() or not bench.return_station_main():
            raise RuntimeError("failed to enter [main] on both boards")
        t0 = time.monotonic()
        next_t = 0.0
        v_end_text = ""
        s_end_text = ""
        v_start_text = ""
        s_start_text = ""
        while True:
            now = time.monotonic()
            elapsed = now - t0
            if elapsed >= next_t:
                vt = _cli_t_ext(bench, "vehicle")
                st = _cli_t_ext(bench, "station")
                if not v_start_text:
                    v_start_text, s_start_text = vt, st
                v_end_text, s_end_text = vt, st
                _verify_board_cfg(vt, "vehicle")
                _verify_board_cfg(st, "station")
                for role, txt in (("vehicle", vt), ("station", st)):
                    f = last_fei(txt)
                    samples.append(
                        {
                            "t_s": round(elapsed, 2),
                            "role": role,
                            "raw": f["raw"] if f else None,
                            "hz": f["hz"] if f else None,
                            "ppm": f["ppm"] if f else None,
                        }
                    )
                vf = last_fei(vt)
                sf = last_fei(st)
                print(
                    f"[FEI t={elapsed:5.1f}s] veh={vf['ppm'] if vf else None}ppm "
                    f"({vf['hz'] if vf else None}Hz)  "
                    f"stn={sf['ppm'] if sf else None}ppm ({sf['hz'] if sf else None}Hz)",
                    flush=True,
                )
                if elapsed >= args.duration:
                    break
                next_t += args.interval
            time.sleep(min(0.25, max(0.01, args.duration - (time.monotonic() - t0))))
        _station_to_pad(bench)
    finally:
        _close_bench(bench)

    csv_path = out_dir / "fei_samples.csv"
    with open(csv_path, "w", encoding="utf-8", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=["t_s", "role", "raw", "hz", "ppm"])
        w.writeheader()
        w.writerows(samples)

    analysis = analyze_fei_samples(samples)
    v_sum = analysis["vehicle"]
    s_sum = analysis["station"]
    if v_sum["count"] < 3 or s_sum["count"] < 3:
        raise RuntimeError(f"insufficient FEI samples: veh={v_sum['count']} stn={s_sum['count']}")

    summary = {
        "mode": "fei",
        "duration_s": args.duration,
        "interval_s": args.interval,
        "picks": {r: {"port": p.port, "serial": p.serial} for r, p in picks.items()},
        "veh_start": _extract_t_snapshot(v_start_text, "vehicle"),
        "veh_end": _extract_t_snapshot(v_end_text, "vehicle"),
        "stn_start": _extract_t_snapshot(s_start_text, "station"),
        "stn_end": _extract_t_snapshot(s_end_text, "station"),
        "analysis": analysis,
    }
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    md_lines = [
        "# Stage 0 B3 LoRa FEI Soak Summary",
        "",
        f"- Vehicle samples: {v_sum['count']}, mean={v_sum['ppm']['mean']:.2f} ppm "
        f"(min={v_sum['ppm']['min']:.2f}, max={v_sum['ppm']['max']:.2f}, stdev={v_sum['ppm']['stdev']:.2f}), "
        f"drift={v_sum['drift_ppm_per_min']:.3f} ppm/min",
        f"- Station samples: {s_sum['count']}, mean={s_sum['ppm']['mean']:.2f} ppm "
        f"(min={s_sum['ppm']['min']:.2f}, max={s_sum['ppm']['max']:.2f}, stdev={s_sum['ppm']['stdev']:.2f}), "
        f"drift={s_sum['drift_ppm_per_min']:.3f} ppm/min",
        f"- Sign-symmetry sum (veh + stn): {analysis.get('sign_symmetry_sum_ppm', 0.0):.2f} ppm",
    ]
    (out_dir / "summary.md").write_text("\n".join(md_lines) + "\n", encoding="utf-8")
    print(f"FEI soak PASS -> {out_dir}", flush=True)
    return 0


def run_baseline_mode(args: argparse.Namespace) -> int:
    out_dir = Path(args.out_dir)
    bench, picks = _open_bench(args, out_dir)
    run_rows: list[dict[str, Any]] = []
    try:
        for run_idx in range(1, args.runs + 1):
            print(f"\n=== Baseline Run {run_idx}/{args.runs} ({args.duration:.0f}s) ===", flush=True)
            v0_t = _cli_t_ext(bench, "vehicle")
            s0_t = _cli_t_ext(bench, "station")
            _verify_board_cfg(v0_t, "vehicle")
            _verify_board_cfg(s0_t, "station")
            if not _station_to_pad(bench):
                raise RuntimeError("failed to return station to ANSI pad before run")
            stn_pad_mark = bench.stn.mark()
            t0 = time.monotonic()
            next_hb = 60.0
            while True:
                elapsed = time.monotonic() - t0
                if elapsed >= args.duration:
                    break
                if elapsed >= next_hb:
                    pad_cur = bench.stn.snapshot_from(stn_pad_mark)
                    smps = parse_dashboard_samples(pad_cur)
                    last_s = smps[-1] if smps else {}
                    print(
                        f"  run {run_idx} t={elapsed:5.0f}s pad_samples={len(smps)} "
                        f"RSSI={last_s.get('rssi')} SNR={last_s.get('snr')} Pkts={last_s.get('pkts')}",
                        flush=True,
                    )
                    next_hb += 60.0
                time.sleep(min(0.5, max(0.05, args.duration - (time.monotonic() - t0))))
            span_s = time.monotonic() - t0
            pad_text = bench.stn.snapshot_from(stn_pad_mark)
            v1_t = _cli_t_ext(bench, "vehicle")
            s1_t = _cli_t_ext(bench, "station")
            v_diag = _diag_qd(bench, "vehicle")
            s_diag = _diag_qd(bench, "station")
            _station_to_pad(bench)

            row = score_baseline_run(run_idx, span_s, v0_t, s0_t, v1_t, s1_t, v_diag, s_diag, pad_text)
            if (row["veh_tx_sent_delta"] or 0) <= 0 or (row["stn_rx_pkts_delta"] or 0) <= 0:
                raise RuntimeError(f"run {run_idx} positive control failed: tx={row['veh_tx_sent_delta']} rx={row['stn_rx_pkts_delta']}")
            if not row["veh_copp_lock_end"] or not row["stn_copp_lock_end"]:
                raise RuntimeError(f"run {run_idx} COP-P lock lost")
            run_rows.append(row)
            print(
                f"  Run {run_idx} PASS: veh_tx={row['veh_tx_sent_delta']} stn_rx={row['stn_rx_pkts_delta']} "
                f"loss={row['dl_loss_pct']:.2f}% rssi={row['rssi_mean_dbm']:.2f}dBm "
                f"snr={row['snr_mean_db']:.2f}dB turn_n={row['stn_turn_n_delta']} "
                f"rx_win_miss={row['stn_rx_win_miss_delta']}",
                flush=True,
            )
    finally:
        _close_bench(bench)

    agg = aggregate_runs(run_rows)
    payload = {
        "mode": "baseline",
        "duration_s": args.duration,
        "runs_count": len(run_rows),
        "picks": {r: {"port": p.port, "serial": p.serial} for r, p in picks.items()},
        "runs": run_rows,
        "aggregate": agg,
    }
    (out_dir / "summary.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
    md_lines = [
        f"# Stage 0 LoRa Baseline ({len(run_rows)} x {args.duration:.0f}s)",
        "",
        "| Metric | " + " | ".join(f"Run {r['run']}" for r in run_rows) + " | Mean | Stdev |",
        "|---|" + "---|" * (len(run_rows) + 2),
    ]
    for metric in (
        "veh_tx_sent_delta",
        "stn_rx_pkts_delta",
        "dl_loss_pct",
        "pad_seq_missed",
        "pad_longest_drop_run",
        "rssi_mean_dbm",
        "snr_mean_db",
        "veh_duty_pct",
        "stn_duty_pct",
        "stn_rx_win_miss_delta",
        "stn_turn_n_delta",
        "stn_turn_avg_us_run",
        "stn_asm_miss_delta",
    ):
        vals = " | ".join(
            f"{r[metric]:.2f}" if isinstance(r.get(metric), float) else str(r.get(metric))
            for r in run_rows
        )
        ag = agg.get(metric, {})
        mean_s = f"{ag['mean']:.2f}" if "mean" in ag else "n/a"
        sd_s = f"{ag['stdev']:.2f}" if "stdev" in ag else "n/a"
        md_lines.append(f"| {metric} | {vals} | {mean_s} | {sd_s} |")
    (out_dir / "summary.md").write_text("\n".join(md_lines) + "\n", encoding="utf-8")
    print(f"\nBaseline suite PASS ({len(run_rows)} runs) -> {out_dir}", flush=True)
    return 0


def run_self_check() -> int:
    passed = 0
    failed = 0

    def chk(cond: bool, name: str) -> None:
        nonlocal passed, failed
        if cond:
            passed += 1
        else:
            failed += 1
            print(f"FAIL: {name}", file=sys.stderr)

    # 1. FEI & LINK_EXT & RATE parsing
    sample_t = (
        "TX: 100 sent  0 fail  tx=idle\n"
        "RX: 20 pkts  1 CRC err\n"
        "COP-P: lock  N(R)=1 V(S)=2 V(R)=0  MAC A/s50  nav\n"
        "CFG: BW=250 SF=7 CR=5 nav=10Hz pwr=2dBm\n"
        "ID: flight-d0f3e350 tree=9b068135\n"
        "PA: 2 dBm (reg)\n"
        "FEI: raw=210 err=12817Hz (+14.0ppm)\n"
        "RATE window_ms=10000 (boot-relative)\n"
        "  nav_submit=100 pltu_post=100 tx_start=100 tx_done=100\n"
        "  tx_busy_drop=1 tx_hold_replace=2 rx_crc_ok=20 rx_crc_fail=1 station_tx=15\n"
        "LINK delivered=20 missing=0 crc_fail=1 copp_rtx=0 air_ms=4500 air_bytes=6900 copp_sync_loss=0 plcw_tx=5\n"
        "LINK_EXT asm_miss=0 rx_win_miss=2 turn_n=18 turn_last_us=4200 turn_max_us=9000 turn_avg_us=5000\n"
    )
    snap = _extract_t_snapshot(sample_t, "vehicle")
    chk(snap["fei"] == {"raw": 210, "hz": 12817, "ppm": 14.0}, "last_fei positive parse")
    chk(snap["link_ext"]["rx_win_miss"] == 2 and snap["link_ext"]["turn_n"] == 18, "last_link_ext parse")
    chk(snap["rate"]["tx_busy_drop"] == 1 and snap["rate"]["station_tx"] == 15, "parse_rate_block parse")

    neg_fei = last_fei("FEI: raw=-150 err=-9155Hz (-10.0ppm)\n")
    chk(neg_fei == {"raw": -150, "hz": -9155, "ppm": -10.0}, "negative FEI parse")
    chk(last_fei("FEI: none\n") is None, "FEI none yields None")

    # 2. Dashboard RSSI/SNR/Seq + longest drop run modulo 16384
    pad = (
        "RSSI: -68 dBm  SNR: 7 dB  COP-P lock\nPkts: 10 CRC: 0\nSeq: 16382\n"
        "RSSI: -69 dBm  SNR: 6 dB  COP-P lock\nPkts: 10 CRC: 0\nSeq: 16382\n"  # idle repaint
        "RSSI: -67 dBm  SNR: 7 dB  COP-P lock\nPkts: 11 CRC: 0\nSeq: 2\n"      # missed 16383, 0, 1 -> 3 dropped
        "RSSI: -68 dBm  SNR: 8 dB  COP-P lock\nPkts: 12 CRC: 0\nSeq: 3\n"
    )
    smps = parse_dashboard_samples(pad)
    seq_res = longest_seq_miss(smps)
    chk(seq_res["fresh_pkts"] == 3, f"fresh_pkts={seq_res['fresh_pkts']}")
    chk(seq_res["seq_missed"] == 3 and seq_res["longest_drop_run"] == 3, "mod-16384 seq gap = 3")

    # 3. Linear drift slope ppm/min
    slope = linear_slope_per_min([0.0, 60.0, 120.0, 180.0], [10.0, 10.5, 11.0, 11.5])
    chk(slope is not None and abs(slope - 0.5) < 1e-6, f"slope_ppm_per_min={slope}")

    # 4. Run scoring & 3-run aggregate & FEI analysis
    fei_ana = analyze_fei_samples([
        {"t_s": 0.0, "role": "vehicle", "raw": 210, "hz": 12817, "ppm": 14.0},
        {"t_s": 60.0, "role": "vehicle", "raw": 218, "hz": 13305, "ppm": 14.5},
        {"t_s": 0.0, "role": "station", "raw": -210, "hz": -12817, "ppm": -14.0},
        {"t_s": 60.0, "role": "station", "raw": -218, "hz": -13305, "ppm": -14.5},
    ])
    chk(abs(fei_ana["vehicle"]["drift_ppm_per_min"] - 0.5) < 1e-6, "fei vehicle drift")
    chk(abs(fei_ana["sign_symmetry_sum_ppm"]) < 1e-6, "fei sign symmetry")
    v1_t = (
        "TX: 3100 sent  0 fail  tx=idle\nRX: 320 pkts  2 CRC err\n"
        "COP-P: lock  N(R)=1 V(S)=2 V(R)=0  MAC A/s50  nav\n"
        "CFG: BW=250 SF=7 CR=5 nav=10Hz pwr=2dBm\nID: flight-d0f3e350 tree=9b068135\nPA: 2 dBm (reg)\n"
        "FEI: raw=210 err=12817Hz (+14.0ppm)\n"
        "RATE window_ms=310000 (boot-relative)\n"
        "  nav_submit=3100 pltu_post=3100 tx_start=3100 tx_done=3100\n"
        "  tx_busy_drop=2 tx_hold_replace=4 rx_crc_ok=320 rx_crc_fail=2 station_tx=15\n"
        "LINK delivered=320 missing=1 crc_fail=2 copp_rtx=1 air_ms=154500 air_bytes=213900 copp_sync_loss=0 plcw_tx=5\n"
        "LINK_EXT asm_miss=0 rx_win_miss=5 turn_n=318 turn_last_us=4100 turn_max_us=9500 turn_avg_us=4000\n"
    )
    s0_t = (
        "RX: 20 pkts  seq=100  -68dBm  7dB SNR  0 CRC err\n"
        "CFG: BW=250 SF=7 CR=5 nav=10Hz pwr=2dBm\nID: flight-d0f3e350 tree=9b068135\nPA: 2 dBm (reg)\n"
        "FEI: raw=-210 err=-12817Hz (-14.0ppm)\n"
        "RATE window_ms=10000 (boot-relative)\n"
        "  nav_submit=0 pltu_post=0 tx_start=15 tx_done=15\n"
        "  tx_busy_drop=0 tx_hold_replace=0 rx_crc_ok=20 rx_crc_fail=0 station_tx=15\n"
        "LINK delivered=20 missing=0 crc_fail=0 copp_rtx=0 air_ms=200 air_bytes=210 copp_sync_loss=0 plcw_tx=5\n"
        "LINK_EXT asm_miss=0 rx_win_miss=1 turn_n=18 turn_last_us=5000 turn_max_us=8000 turn_avg_us=6000\n"
    )
    s1_t = (
        "RX: 3000 pkts  seq=3100  -67dBm  7dB SNR  1 CRC err\n"
        "CFG: BW=250 SF=7 CR=5 nav=10Hz pwr=2dBm\nID: flight-d0f3e350 tree=9b068135\nPA: 2 dBm (reg)\n"
        "FEI: raw=-210 err=-12817Hz (-14.0ppm)\n"
        "RATE window_ms=310000 (boot-relative)\n"
        "  nav_submit=0 pltu_post=0 tx_start=320 tx_done=320\n"
        "  tx_busy_drop=0 tx_hold_replace=0 rx_crc_ok=3000 rx_crc_fail=1 station_tx=320\n"
        "LINK delivered=3000 missing=20 crc_fail=1 copp_rtx=0 air_ms=4200 air_bytes=4270 copp_sync_loss=0 plcw_tx=150\n"
        "LINK_EXT asm_miss=0 rx_win_miss=4 turn_n=318 turn_last_us=4500 turn_max_us=8500 turn_avg_us=5000\n"
    )
    diag = "[MSP] initial=0x20080000 min=0x2007f000 depth=4096 bytes\n  AO_Radio             depth=16 use=0 high=3\n[RcLog] dropped=0 bytes  high_water=512 bytes\n"
    r1 = score_baseline_run(1, 300.0, sample_t, s0_t, v1_t, s1_t, diag, diag, pad)
    chk(r1["veh_tx_sent_delta"] == 3000 and r1["stn_rx_pkts_delta"] == 2980, "run deltas computed")
    chk(r1["stn_copp_lock_end"] is True, "station COP-P lock inferred from pad tail")
    chk(r1["stn_ao_radio_q_high"] == 3 and r1["veh_msp_depth_bytes"] == 4096, "diag parsed")
    agg = aggregate_runs([r1, dict(r1, veh_tx_sent_delta=3010), dict(r1, veh_tx_sent_delta=2990)])
    chk(abs(agg["veh_tx_sent_delta"]["mean"] - 3000.0) < 1e-6, "multi-run mean=3000")
    chk(abs(agg["veh_tx_sent_delta"]["stdev"] - 10.0) < 1e-6, "multi-run stdev=10")

    print(f"RESULT: {passed}/{passed + failed} PASS", flush=True)
    return 0 if failed == 0 else 1


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="Stage 0 B3 FEI soak and LoRa baseline runner")
    ap.add_argument("--self-check", action="store_true", help="Run offline parser/stat self-checks")
    ap.add_argument("--mode", choices=("fei", "baseline"), default="baseline")
    ap.add_argument("--duration", type=float, default=300.0)
    ap.add_argument("--interval", type=float, default=30.0)
    ap.add_argument("--runs", type=int, default=3)
    ap.add_argument("--out-dir", default="logs/soak/stage0_out")
    ap.add_argument("--vehicle-port", default=None)
    ap.add_argument("--station-port", default=None)
    ap.add_argument("--vehicle-serial", default=None)
    ap.add_argument("--station-serial", default=None)
    return ap.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    if args.self_check:
        return run_self_check()
    if args.mode == "fei":
        return run_fei_mode(args)
    return run_baseline_mode(args)


if __name__ == "__main__":
    raise SystemExit(main())
