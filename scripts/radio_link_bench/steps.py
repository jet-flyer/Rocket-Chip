"""Live two-board radio bench step runners and opt-in W2b checks."""
from __future__ import annotations

import argparse
import re
import threading
import time

from radio_link_bench.constants import *  # noqa: F403
from radio_link_bench.log_audit import finish, finish_run
from radio_link_bench.parsers import *  # noqa: F403
from radio_link_bench.transport import Bench


SC_TRACE_ON_LINE = "[SC] trace ON"
SC_TRACE_OFF_LINE = "[SC] trace OFF"


def _set_sc_trace(bench: "Bench", role: str, want_on: bool) -> bool:
    """Toggle CLI debug 't' (SC trace) on vehicle or station until it
    matches want_on. Returns True on confirmed state."""
    want_line = SC_TRACE_ON_LINE if want_on else SC_TRACE_OFF_LINE
    if role == "vehicle":
        if not bench.vehicle_to_main():
            return False
        send = bench.send_veh
        port = bench.veh
    else:
        if not bench.return_station_main():
            return False
        send = bench.send_stn
        port = bench.stn

    mark_q = port.mark()
    send("q")
    if not bench.wait(4.0, lambda: "[debug]" in port.snapshot_from(mark_q),
                      f"{role} [debug] prompt"):
        return False

    ok = False
    for _ in range(2):
        mark_t = port.mark()
        send("t", after=0.1)
        got = bench.wait(
            3.0,
            lambda: (
                SC_TRACE_ON_LINE in port.snapshot_from(mark_t)
                or SC_TRACE_OFF_LINE in port.snapshot_from(mark_t)
            ),
            f"{role} [SC] trace line",
        )
        if not got:
            break
        if want_line in port.snapshot_from(mark_t):
            ok = True
            break

    mark_z = port.mark()
    send("z")
    bench.wait(4.0, lambda: "[main]" in port.snapshot_from(mark_z),
               f"{role} [main] after z")
    return ok


def _set_sc_trace_both(bench: "Bench", want_on: bool) -> bool:
    v_ok = _set_sc_trace(bench, "vehicle", want_on)
    s_ok = _set_sc_trace(bench, "station", want_on)
    state = "ON" if want_on else "OFF"
    bench.log(f"  SC trace {state}: vehicle={v_ok} station={s_ok}")
    return v_ok and s_ok


def step_power(bench: "Bench", name: str) -> bool:
    """Hard check of the desk power rule on both boards (CLI t)."""
    if not bench.vehicle_to_main():
        bench.record(name, False,
                     "vehicle is not at the [main] prompt; will not send t")
        return False
    vt = bench.vehicle_t()
    st = bench.station_t()
    log_link(bench, f"vehicle ({name})", vt)
    log_link(bench, f"station ({name})", st)
    v_ok, v_msg = power_verdict(vt)
    s_ok, s_msg = power_verdict(st) if st else (False, "no station t output")
    bench.record(name, v_ok and s_ok, f"vehicle {v_msg}; station {s_msg}")
    return v_ok and s_ok



def _set_vehicle_dev_mode(bench: "Bench", want_on: bool) -> bool:
    """Toggle vehicle runtime DEV_MODE ('v' from [main]) until want_on matches."""
    want = "DEV_MODE on" if want_on else "DEV_MODE off"
    other = "DEV_MODE off" if want_on else "DEV_MODE on"
    for _ in range(2):
        mark_v = bench.veh.mark()
        bench.send_veh("v", after=0.1)
        seen = bench.wait(
            3.0,
            lambda: (want in bench.veh.snapshot_from(mark_v))
            or (other in bench.veh.snapshot_from(mark_v)),
            want,
        )
        if not seen:
            return False
        if want in bench.veh.snapshot_from(mark_v):
            return True
    return False


def step_forced_tx_timeout(bench: "Bench") -> bool:
    """Force one radio HW TX timeout on the vehicle (debug o) and see it
    fire. Then prove the link still runs: the forced path returns early in
    handle_tx_timeout (ao_radio.cpp), so a clean log line alone is not enough."""
    name = "forced-tx-timeout"
    if not bench.vehicle_to_main():
        bench.record(name, False,
                     "vehicle is not at the [main] prompt; will not send q or o")
        return False
    if not bench.stn_on_pad() and not _return_to_pad(bench):
        bench.record(name, False, "station is not on the ANSI pad; cannot read Pkts")
        return False
    vt0 = bench.vehicle_t()
    cfg = last_cfg(vt0)
    tx0 = last_int(vt0, TX_SENT_RE)
    fail0 = last_int(vt0, TX_FAIL_RE)
    if cfg is None or tx0 is None or fail0 is None:
        bench.record(name, False, "could not read CFG and TX counts from vehicle t")
        return False
    window = forced_tx_window_s(cfg[1])
    lock0 = has_copp_lock(vt0)

    dev_on = _set_vehicle_dev_mode(bench, True)
    in_debug = armed = fired = False
    fired_after = None
    if dev_on:
        mark_q = bench.veh.mark()
        bench.send_veh("q")
        in_debug = bench.wait(4.0, lambda: "[debug]" in bench.veh.snapshot_from(mark_q),
                              "vehicle [debug] prompt")
    if in_debug:
        mark_o = bench.veh.mark()
        t_o = time.monotonic()
        bench.send_veh("o", after=0.1)
        armed = bench.wait(3.0, lambda: TX_ARMED_LINE in bench.veh.snapshot_from(mark_o),
                           TX_ARMED_LINE)
        if armed:
            fired = bench.wait(window,
                               lambda: TX_FIRED_LINE in bench.veh.snapshot_from(mark_o),
                               TX_FIRED_LINE)
            fired_after = time.monotonic() - t_o
        bench.send_veh("z")
    back = bench.vehicle_to_main()
    if dev_on and back:
        _set_vehicle_dev_mode(bench, False)
    if not (dev_on and in_debug and armed and fired):
        bench.record(
            name, False,
            f"dev_on={dev_on} debug menu={in_debug} armed={armed} fired={fired} "
            f"(window {window:.1f}s, nav {cfg[1]}Hz). "
            f"o needs a ROCKETCHIP_DEV_MODE image (the gate presets have it).")
        return False
    if not back:
        bench.record(name, False, "vehicle did not return to [main] after z")
        return False

    # The link must still run after the forced timeout.
    pk_a = last_pkts(bench.stn.snapshot_text())
    s_mark = bench.stn.mark()
    time.sleep(min(OBSERVE_S, bench.cap(OBSERVE_S)))
    pk_b = last_pkts(bench.stn.snapshot_text())
    s_lock = has_copp_lock(bench.stn.snapshot_from(s_mark))
    vt1 = bench.vehicle_t()
    tx1 = last_int(vt1, TX_SENT_RE)
    fail1 = last_int(vt1, TX_FAIL_RE)
    lock1 = has_copp_lock(vt1)
    log_link(bench, "vehicle (forced-tx-timeout)", vt1)
    problems = []
    if tx1 is None or tx1 <= tx0:
        problems.append(f"vehicle TX did not rise ({tx0} -> {tx1})")
    if fail1 is None or fail1 > fail0:
        problems.append(f"vehicle TX fail count rose ({fail0} -> {fail1})")
    if pk_a is None or pk_b is None or pk_b <= pk_a:
        problems.append(f"station Pkts did not rise ({fmt_pkts(pk_a)} -> {fmt_pkts(pk_b)})")
    if lock0 and not (lock1 and s_lock):
        problems.append(f"COP-P lock was up and is not (vehicle={lock1} station={s_lock})")
    detail = (f"armed, fired after {fired_after:.2f}s (window {window:.1f}s, "
              f"nav {cfg[1]}Hz); vehicle TX {tx0} -> {tx1}, fail {fail0} -> {fail1}; "
              f"station Pkts {fmt_pkts(pk_a)} -> {fmt_pkts(pk_b)}; COP-P lock before={lock0} "
              f"after vehicle={lock1} station={s_lock}")
    if problems:
        detail += "; PROBLEM: " + "; ".join(problems)
    bench.record(name, not problems, detail)
    return not problems

def run_relay_bench(bench: Bench, args: argparse.Namespace) -> int:
    """Two-board relay check: station transmits hail PLTUs; relay forwards."""
    time.sleep(1.0)
    v_init = bench.veh.snapshot_text()
    if "'x' menu" in v_init or "=== RocketChip Ground Station ===" in v_init:
        mark = bench.veh.mark()
        bench.send_veh("x")
        bench.wait(
            4.0,
            lambda: "[main]" in bench.veh.snapshot_from(mark),
            "relay [main] after x",
        )
    t0 = time.monotonic()
    last_detail = "timed out waiting for relay status"
    while time.monotonic() - t0 < args.relay_timeout:
        mark = bench.veh.mark()
        bench.send_veh("t")
        bench.wait(
            1.5,
            lambda: "relayed=" in bench.veh.snapshot_from(mark)
            and "LINK " in bench.veh.snapshot_from(mark),
            "relay t output",
        )
        full_v = bench.veh.snapshot_text()
        st = parse_relay_status(bench.veh.snapshot_from(mark))
        ok, detail = relay_forward_verdict(st, full_v)
        last_detail = detail
        if ok:
            bench.record("relay-forward", True, detail)
            return finish(bench, 0)
        if "firmware fault" in detail:
            bench.record("relay-forward", False, detail)
            return finish(bench, 1)
        time.sleep(1.5)
    bench.record("relay-forward", False, last_detail)
    return finish(bench, 1)


def run_bench(bench: Bench, args: argparse.Namespace) -> int:
    # ------------------------------------------------------------------
    # Step: banners (no b / no k). Then link up from live counters.
    # ------------------------------------------------------------------
    def banners_ok() -> bool:
        v = bench.veh.snapshot_text()
        s = bench.stn.snapshot_text()
        veh_ok = bool(BANNER_RE.search(v) or "RocketChip" in v)
        stn_ok = bool(
            BANNER_RE.search(s)
            or "RocketChip Ground Station" in s
            or "RocketChip" in s
        )
        return veh_ok and stn_ok

    if not bench.wait(10.0, banners_ok, "connect banners on both boards"):
        v = bench.veh.snapshot_text()
        s = bench.stn.snapshot_text()
        bench.record(
            "link-up",
            False,
            "no RocketChip connect banner on "
            + ("vehicle" if "RocketChip" not in v else "station")
            + " (read banner/help, not CLI b)",
        )
        return finish(bench, 2)

    v_banner = BANNER_RE.search(bench.veh.snapshot_text())
    s_banner = BANNER_RE.search(bench.stn.snapshot_text())
    if v_banner:
        bench.log(f"  vehicle banner: RocketChip {v_banner.group(1)} "
                  f"{v_banner.group(2)}-{v_banner.group(3)}")
    if s_banner:
        bench.log(f"  station banner: RocketChip {s_banner.group(1)} "
                  f"{s_banner.group(2)}-{s_banner.group(3)}")
    v_up = last_int(bench.veh.snapshot_text(), UPTIME_RE)
    if v_up is not None:
        bench.log(f"  vehicle Uptime: {v_up}s (banner, not CLI b)")

    # Board image check before any 12/12 or --checks step (the user, 2026-12-05).
    # Not a counted STEP, so a full run is still 12 steps. A mismatch or an
    # unreadable banner is a setup fault (exit 2). Skipped for boards the
    # pre-push gate has just flashed and banner-verified
    # (--image-verified-by-flash). Standalone runs, including --checks, do
    # the check by default.
    skip = getattr(args, "verified_by_flash", set())
    if skip == {"vehicle", "station"}:
        bench.log("  image check skipped: both boards verified by flash")
    else:
        want = expected_images(args)
        if isinstance(want, str):
            print(f"image check: FAIL  {want}", flush=True)
            return finish(bench, 2)
        seen = board_images(bench.veh.snapshot_text(), bench.stn.snapshot_text())
        need_t = [r for r in ("vehicle", "station")
                  if r not in skip and not seen.get(r)]
        if need_t:
            if "vehicle" in need_t and bench.vehicle_to_main():
                bench.vehicle_t()
            if "station" in need_t:
                bench.station_t()
            seen = board_images(bench.veh.snapshot_text(),
                                bench.stn.snapshot_text())
            _return_to_pad(bench)
        image_err, hard, img_lines = image_check(seen, want, skip=skip)
        for ln in img_lines:
            bench.log("  " + ln)
        if hard:
            print("image check: FAIL. " + (image_err or "board image mismatch")
                  + ". Flash the expected build and run again.", flush=True)
            return finish(bench, 2)

    # Hardware count on the connect banner of each board, before any step.
    # A short count means a sensor did not ACK at boot, so the vehicle sends
    # no nav packets and the run would bench a setup fault (444dda3a bench,
    # 2026-12-08: vehicle 11/11). Not a counted STEP; exit 2 = setup fault.
    hw_problems = [m for m in (
        hw_count_problem("vehicle", bench.veh.snapshot_text()),
        hw_count_problem("station", bench.stn.snapshot_text())) if m]
    for role, port in (("vehicle", bench.veh), ("station", bench.stn)):
        c = last_hw_count(port.snapshot_text())
        bench.log(f"  {role} banner Hardware: "
                  + (f"{c[0]}/{c[1]} OK" if c else "no line")
                  + f" (expected {EXPECTED_HW_TOTAL[role]}/{EXPECTED_HW_TOTAL[role]})")
    if hw_problems:
        print("hardware check: FAIL. " + "; ".join(hw_problems), flush=True)
        short = [r for r, port in (("vehicle", bench.veh), ("station", bench.stn))
                 if hw_count_problem(r, port.snapshot_text())]
        for _ok, line in second_reset_short_boards(bench, short):
            print("hardware check: " + line, flush=True)
        return finish(bench, 2)

    def _end_fail(code: int) -> int:
        _set_sc_trace_both(bench, False)
        _return_to_pad(bench)
        return finish(bench, code)

    # Turn on per-turnaround [SC] trace for the R-63 log audit, then turn
    # it back off on exit so interactive operator terminals stay quiet.
    _set_sc_trace_both(bench, True)

    # Desk power rule on both boards. A wrong or unread value fails the run.
    # CLI t takes the station off the pad, so go back before link-up.
    if not step_power(bench, "power-2dBm"):
        return _end_fail(1)
    if not _return_to_pad(bench):
        bench.record("link-up", False,
                     "station did not return to the ANSI pad after CLI t")
        return _end_fail(1)

    # Baseline dashboard pkts, then wait for increment and/or COP-P lock.
    time.sleep(min(1.0, bench.cap(1.0)))
    s0 = bench.stn.snapshot_text()
    pkts0 = last_pkts(s0)
    # Vehicle t for TX / COP-P / CFG (t is radio status, not b).
    vt0 = bench.vehicle_t()
    tx0 = last_int(vt0, TX_SENT_RE)
    cfg0 = last_cfg(vt0) or last_cfg(bench.veh.snapshot_text())
    ident = ID_FLIGHT_RE.search(vt0) or ID_FLIGHT_RE.search(bench.veh.snapshot_text())
    if ident:
        bench.log(f"  vehicle ID: flight-{ident.group(1)} (CLI t, not b)")
    if cfg0:
        bench.log(f"  vehicle CFG at start: BW={cfg0[0]} nav={cfg0[1]}Hz pwr={cfg0[2]}dBm")

    def link_live() -> bool:
        s = bench.stn.snapshot_text()
        pkts = last_pkts(s)
        stn_ok = has_copp_lock(s) or (
            pkts is not None and pkts0 is not None and pkts > pkts0
        ) or (pkts is not None and pkts0 is None and pkts > 0)
        # Vehicle TX may increment without another t if we take a second sample.
        return stn_ok

    if not bench.wait(20.0, link_live, "station Pkts increment or COP-P lock"):
        # One more vehicle t before declaring fail, in case TX was zero at first.
        vt = bench.vehicle_t()
        tx = last_int(vt, TX_SENT_RE)
        s = bench.stn.snapshot_text()
        bench.record(
            "link-up",
            False,
            f"station Pkts={fmt_pkts(last_pkts(s))} (start {fmt_pkts(pkts0)}), "
            f"COP-P lock={has_copp_lock(s)}, vehicle TX={tx}",
        )
        return _end_fail(1)

    # Confirm vehicle TX as the other end of the link (second t if needed).
    time.sleep(min(2.0, bench.cap(2.0)))
    vt1 = bench.vehicle_t()
    tx1 = last_int(vt1, TX_SENT_RE)
    v_lock = has_copp_lock(vt1) or has_copp_lock(bench.veh.snapshot_text())
    s1 = bench.stn.snapshot_text()
    pkts1 = last_pkts(s1)
    stn_lock = has_copp_lock(s1)
    veh_live = v_lock or (tx0 is not None and tx1 is not None and tx1 > tx0) or (
        tx1 is not None and tx1 > 0
    )
    if not veh_live:
        bench.record(
            "link-up",
            False,
            f"vehicle TX={tx1} (start {tx0}), COP-P lock={v_lock}; "
            f"station Pkts={fmt_pkts(pkts1)} COP-P lock={stn_lock}",
        )
        return _end_fail(1)
    bench.record(
        "link-up",
        True,
        f"station Pkts={fmt_pkts(pkts1)} (was {fmt_pkts(pkts0)}) COP-P lock={stn_lock}; "
        f"vehicle TX={tx1} (was {tx0}) COP-P lock={v_lock}",
    )

    # ------------------------------------------------------------------
    # Step: short round trip (telemetry + uplink ACK via pad D / DISARM)
    # ------------------------------------------------------------------
    if not bench.stn_on_pad():
        # Should still be on the pad at this point; if we already left it,
        # we cannot send D without being on the pad. Do not send X (DISARM
        # on the menu). Fail this substep rather than risk X.
        if not _return_to_pad(bench):
            bench.record(
                "round-trip",
                False,
                "station is not on the ANSI pad; cannot send D (DISARM) "
                "without using menu X, which this script will not send",
            )
            return _end_fail(1)

    pkts_a = last_pkts(bench.stn.snapshot_text())
    time.sleep(min(OBSERVE_S, bench.cap(OBSERVE_S)))
    s_telem = bench.stn.snapshot_text()
    pkts_b = last_pkts(s_telem)
    telem_ok = (
        (pkts_a is not None and pkts_b is not None and pkts_b > pkts_a)
        or has_copp_lock(s_telem)
    )
    if not telem_ok:
        bench.record(
            "round-trip",
            False,
            f"station telemetry did not advance in the listen window "
            f"(Pkts {fmt_pkts(pkts_a)} -> {fmt_pkts(pkts_b)})",
        )
        return _end_fail(1)

    mark_ack = bench.stn.mark()
    # Capital D only, and only while the pad owns keys (poll_dashboard_keys).
    bench.send_stn("D", after=0.2)
    ack_ok = bench.wait(
        10.0,
        lambda: disarm_ack_seq(bench.stn.snapshot_from(mark_ack), None) is not None,
        "[CMD] ACK'd (seq=N) after pad D",
    )
    tail = bench.stn.snapshot_from(mark_ack)
    if not ack_ok:
        bench.record(
            "round-trip",
            False,
            "telemetry advanced, but no uplink ACK after pad D (DISARM). "
            f"Pkts {fmt_pkts(pkts_a)} -> {fmt_pkts(pkts_b)}. QUERY_RADIO_CONFIG has no CLI key.",
        )
        return _end_fail(1)
    ack_seq = disarm_ack_seq(tail, None)
    bench.last_ack_seq = ack_seq
    detail = f"station Pkts {fmt_pkts(pkts_a)} -> {fmt_pkts(pkts_b)}"
    if ack_seq is not None:
        detail += f", [CMD] ACK'd (seq={ack_seq})"
    bench.record("round-trip", True, detail)

    # ------------------------------------------------------------------
    # Step: forced radio HW TX timeout on the vehicle (debug o)
    # ------------------------------------------------------------------
    if not step_forced_tx_timeout(bench):
        return _end_fail(1)

    # ------------------------------------------------------------------
    # Step: hop 250/10 -> 500/10, then hop back to 250/10
    # ------------------------------------------------------------------
    current = _read_vehicle_preset(bench) or (cfg0[:2] if cfg0 else None)
    if current is None:
        bench.record("hop-500/10", False, "could not read vehicle CFG via CLI t")
        return _end_fail(1)
    if current != DEFAULT_PRESET:
        bench.log(
            f"  start preset is BW{current[0]} {current[1]}Hz, not 250/10; "
            f"hopping forward to 250/10 first"
        )
        if not _hop_until(bench, current, DEFAULT_PRESET, "setup-250/10",
                          name_125=args.include_125, setup=True):
            return _end_fail(1)
        current = DEFAULT_PRESET

    if not _one_hop(bench, current, TARGET_HOP, "hop-500/10"):
        return _end_fail(1)
    current = TARGET_HOP

    back_path = hop_path(TARGET_HOP, DEFAULT_PRESET)
    # back_path ends at 250/10 and includes 125 transits.
    if not _follow_path(
        bench,
        current,
        back_path,
        step_name="hop-back-250/10",
        name_125=args.include_125,
    ):
        return _end_fail(1)

    # Power again after the hops: a hop applies a new radio config.
    step_power(bench, "power-2dBm-after-hop")
    _return_to_pad(bench)

    # W2b opt-in checks run only on top of a clean default run.
    if args.check_list and all(s.ok for s in bench.steps):
        return run_checks(bench, args)

    if bench.remain() <= 0:
        bench.record(
            "deadline", False,
            f"overall deadline ({args.max_runtime:.0f}s) was reached; the run "
            f"is not complete",
        )

    _set_sc_trace_both(bench, False)
    _return_to_pad(bench)
    return finish_run(bench, 0 if all(s.ok for s in bench.steps) else 1)


def _return_to_pad(bench: Bench) -> bool:
    """Best-effort return to the ANSI pad via station main z. Never sends X."""
    if bench.stn_on_pad():
        return True
    if not bench.return_station_main():
        return False
    mark = bench.stn.mark()
    bench.send_stn("z")  # station main z is "pad" (kReturnPad)
    return bench.wait(
        6.0,
        lambda: "RocketChip Ground Station" in bench.stn.snapshot_from(mark)
        or "'x' menu" in bench.stn.snapshot_from(mark),
        "ANSI pad after main z",
    )


def _read_vehicle_preset(bench: Bench) -> tuple[int, int] | None:
    text = bench.vehicle_t()
    cfg = last_cfg(text) or last_cfg(bench.veh.snapshot_text())
    if cfg is None:
        return None
    return cfg[0], cfg[1]


def _one_hop(bench: Bench, src: tuple[int, int], dest: tuple[int, int],
             name: str) -> bool:
    """Press station settings n once and require dest plus link resume."""
    if not bench.enter_station_settings():
        bench.record(name, False, "could not open station settings menu (x then s)")
        return False

    v_mark = bench.veh.mark()
    s_mark = bench.stn.mark()
    v_tx_before = last_int(bench.veh.snapshot_text(), TX_SENT_RE)
    s_rx_before = last_pkts(bench.stn.snapshot_text())

    bench.send_stn("n")
    # Station accept line, then remote armed / remote apply / ok.
    def hop_ok() -> bool:
        s = bench.stn.snapshot_from(s_mark)
        v = bench.veh.snapshot_from(v_mark)
        if "NAV_PRESET COMM_CHANGE refused" in s or "NAV_PRESET: no catalog" in s:
            return False
        accept = last_hop_accept(s)
        if accept is not None and (accept[0], accept[1]) != dest:
            # Wrong preset - do not treat as success.
            return False
        armed = "[SC] COMM_CHANGE remote armed" in v
        apply = "[SC] COMM_CHANGE remote apply" in v
        ok = "[SC] COMM_CHANGE ok" in s
        return bool(accept) and armed and apply and ok

    def hop_refused() -> bool:
        s = bench.stn.snapshot_from(s_mark)
        return "NAV_PRESET COMM_CHANGE refused" in s or "NAV_PRESET: no radio" in s

    reached = bench.wait(15.0, hop_ok, f"remote armed / remote apply / ok for {dest}")
    s_tail = bench.stn.snapshot_from(s_mark)
    v_tail = bench.veh.snapshot_from(v_mark)
    if hop_refused():
        bench.record(name, False, "station refused COMM_CHANGE (see NAV_PRESET line)")
        return False
    accept = last_hop_accept(s_tail)
    armed = "[SC] COMM_CHANGE remote armed" in v_tail
    apply = "[SC] COMM_CHANGE remote apply" in v_tail
    ok_line = "[SC] COMM_CHANGE ok" in s_tail
    if "COMM_CHANGE no echo" in s_tail or "COMM_CHANGE revert hail" in s_tail:
        bench.record(
            name,
            False,
            "station reported no echo / revert hail during this hop "
            f"(armed={armed} apply={apply} ok={ok_line} accept={accept})",
        )
        return False
    if not reached:
        bench.record(
            name,
            False,
            f"missing hop lines for BW{dest[0]} {dest[1]}Hz: "
            f"accept={accept} remote armed={armed} remote apply={apply} "
            f"ok={ok_line}",
        )
        return False

    # Link resume + CFG on both sides. Need main menu for t.
    # Sample every ~1.5 s - do not send t on the 50 ms wait poll.
    time.sleep(min(2.0, bench.cap(2.0)))
    ok_resume = False
    resume_deadline = time.monotonic() + bench.cap(15.0)
    last_v = last_s = None
    while time.monotonic() < resume_deadline:
        vt2 = bench.vehicle_t()
        st2 = bench.station_t()
        last_v = last_cfg(vt2) or last_cfg(bench.veh.snapshot_text())
        last_s = last_cfg(st2) or last_cfg(bench.stn.snapshot_text())
        v_match = last_v is not None and (last_v[0], last_v[1]) == dest
        s_match = last_s is not None and (last_s[0], last_s[1]) == dest
        v_tx = last_int(vt2, TX_SENT_RE)
        s_rx = last_int(st2, RX_PKTS_RE) or last_pkts(bench.stn.snapshot_text())
        v_live = has_copp_lock(vt2) or (
            v_tx_before is not None and v_tx is not None and v_tx > v_tx_before
        )
        s_live = has_copp_lock(st2) or (
            s_rx_before is not None and s_rx is not None and s_rx > s_rx_before
        )
        if v_match and s_match and v_live and s_live:
            ok_resume = True
            break
        time.sleep(min(1.5, max(0.0, resume_deadline - time.monotonic())))
    if not ok_resume:
        bench.log(f"  timeout waiting for link resume on BW{dest[0]} {dest[1]}Hz")
    vt = last_v or last_cfg(bench.veh.snapshot_text())
    st = last_s or last_cfg(bench.stn.snapshot_text())
    if not ok_resume:
        bench.record(
            name,
            False,
            f"hop lines seen ({src} -> {dest}) but link did not resume or CFG "
            f"mismatch (vehicle={vt} station={st})",
        )
        return False
    bench.record(
        name,
        True,
        f"{src[0]}/{src[1]} -> {dest[0]}/{dest[1]}: "
        f"NAV_PRESET COMM_CHANGE, remote armed, remote apply, ok; "
        f"vehicle CFG={vt} station CFG={st}; link resumed",
    )
    return True


def _follow_path(
    bench: Bench,
    current: tuple[int, int],
    path: list[tuple[int, int]],
    step_name: str,
    name_125: bool,
    setup: bool = False,
) -> bool:
    cur = current
    transit_ok = True
    named_fail = False
    for dest in path:
        is_125 = dest[0] == 125
        if name_125 and is_125:
            hop_name = f"{'setup-' if setup else ''}hop-{dest[0]}/{dest[1]}"
        elif setup and dest == path[-1]:
            hop_name = f"setup-{dest[0]}/{dest[1]}"
        else:
            hop_name = f"transit-{dest[0]}/{dest[1]}"
        ok = _one_hop(bench, cur, dest, hop_name)
        if not ok:
            transit_ok = False
            named_fail = True
            break
        cur = dest
    if named_fail:
        return False
    # If 125 hops were recorded as their own STEPs, still record hop-back.
    last = path[-1] if path else current
    if step_name not in {s.name for s in bench.steps}:
        # If we already recorded hop-back via the loop, skip. Otherwise
        # summarise. When name_125, the loop used transit-/hop- names, so
        # we still want the umbrella hop-back step.
        bench.record(
            step_name,
            transit_ok,
            f"catalog path {' -> '.join(f'{a}/{b}' for a, b in [current, *path])}",
        )
    return transit_ok and cur == last


def _hop_until(
    bench: Bench,
    current: tuple[int, int],
    dest: tuple[int, int],
    name: str,
    name_125: bool,
    setup: bool,
) -> bool:
    try:
        path = hop_path(current, dest)
    except (ValueError, RuntimeError) as exc:
        bench.record(name, False, str(exc))
        return False
    return _follow_path(bench, current, path, name, name_125, setup=setup)


# ----------------------------------------------------------------------
# W2b opt-in checks (--checks). They run after the default steps, only when
# every default step passed. None of them writes the 12/12 record.
# ----------------------------------------------------------------------
def _vehicle_rx_age(bench: "Bench", first: str,
                    step_s: float = VEHICLE_RX_POLL_STEP_S,
                    max_wait_s: float = VEHICLE_RX_MAX_WAIT_S) -> tuple[str, float | None]:
    """Vehicle t has no last-RX age print. If the text already has one, use
    it. Otherwise poll in stepped intervals across max_wait_s (> one ~2.33 s
    station E49 cycle) and treat a rising RX packet count within a step as
    fresh (age = step duration, or 0.2 s for instant _SimBench polls)."""
    age = last_rx_age_s(first)
    if age is not None:
        return first, age
    pk_prev = last_pkts(first)
    if pk_prev is None:
        return first, None
    instant = type(bench).__name__ == "_SimBench"
    t_start = time.monotonic()
    t_prev = t_start
    last_sample = first
    while True:
        if not instant:
            time.sleep(min(step_s, bench.cap(step_s)))
        second = bench.vehicle_t()
        now = time.monotonic()
        dt = 0.2 if instant else (now - t_prev)
        last_sample = second
        pk_cur = last_pkts(second)
        if pk_cur is not None and pk_cur > pk_prev:
            return second, (dt if 0 <= dt < RX_FRESH_S else None)
        if instant or (now - t_start) >= max_wait_s:
            return last_sample, None
        t_prev = now
        if pk_cur is not None:
            pk_prev = pk_cur


def copp_both(bench: "Bench") -> dict:
    """Vehicle CLI t (COP-P line; last-RX age from a second sample if
    needed) and station debug q/s (COP-P line and Last: age). Leaves the
    station at [main], off the pad."""
    out: dict = {"vehicle": None, "station": None,
                 "vehicle_t": "", "station_t": "", "station_s": "",
                 "vehicle_rx_s": None, "station_rx_s": None}
    if bench.vehicle_to_main():
        vt = bench.vehicle_t()
        vt, v_age = _vehicle_rx_age(bench, vt)
        out["vehicle_t"] = vt
        out["vehicle"] = last_copp(vt)
        out["vehicle_rx_s"] = v_age
    st_s = bench.station_rx_status()
    out["station_s"] = st_s
    out["station"] = last_copp(st_s)
    out["station_rx_s"] = last_rx_age_s(st_s)
    return out


def fmt_end(state: dict, role: str) -> str:
    return end_link_up(state, role)[1]


def end_is_ready(state: dict, role: str) -> bool:
    return end_link_up(state, role)[0]


def link_is_active(bench: "Bench") -> tuple[bool, dict]:
    """Link up now on both ends: peer PLCW heard, MAC mode active, and a
    last-RX age under RX_FRESH_S. Fail if any of the three is missing."""
    if not getattr(bench.veh, "is_open", True) or not getattr(bench.stn, "is_open", True):
        return False, {}
    state = copp_both(bench)
    return end_is_ready(state, "vehicle") and end_is_ready(state, "station"), state


def disarm_ack_seq(tail: str, last_seq: int | None) -> int | None:
    """The seq of a `[CMD] ACK'd (seq=N)` line in tail that is newer than
    last_seq (8-bit serial order), or None. Only this line is ACK evidence.
    The screen row `ACK <n>ms` is held for about 3 s and redrawn, so it can
    show an older ACK (R-60). last_seq None: any seq counts."""
    newest = None
    for m in ACK_CMD_RE.finditer(tail):
        n = int(m.group(1))
        if last_seq is None or 0 < (n - last_seq) % 256 < 128:
            newest = n
    return newest


def send_disarm(bench: "Bench") -> tuple[bool, int | None]:
    """Pad D (DISARM) and wait for its uplink ACK. Returns (acked, seq).
    Acked only for a `[CMD] ACK'd (seq=N)` line after the press where N is
    newer than the last ACK'd seq (bench.last_ack_seq). A `skip submit` line
    means the station did not send this press: (False, None) at once."""
    if not bench.stn_on_pad() and not _return_to_pad(bench):
        return False, None
    last = getattr(bench, "last_ack_seq", None)
    mark = bench.stn.mark()
    bench.send_stn("D", after=0.2)

    def settled() -> bool:
        tail = bench.stn.snapshot_from(mark)
        return bool(SKIP_SUBMIT_RE.search(tail)) or disarm_ack_seq(tail, last) is not None

    bench.wait(10.0, settled, "[CMD] ACK'd (seq=N) or skip submit after pad D")
    tail = bench.stn.snapshot_from(mark)
    if SKIP_SUBMIT_RE.search(tail):
        bench.log("  DISARM not submitted: the station printed 'skip submit' "
                  "(its sender still has a command pending)")
        return False, None
    seq = disarm_ack_seq(tail, last)
    if seq is None:
        return False, None
    bench.last_ack_seq = seq
    return True, seq


def wait_relink(bench: "Bench", timeout_s: float, on_poll=None) -> tuple[bool, dict]:
    """Poll both ends until the link is up now (peer PLCW heard, MAC
    active, fresh last-RX) on each. on_poll(state) sees every poll.
    Harness patience, not a link limit."""
    end = time.monotonic() + bench.cap(timeout_s)
    while True:
        state = copp_both(bench)
        if on_poll is not None:
            on_poll(state)
        if end_is_ready(state, "vehicle") and end_is_ready(state, "station"):
            return True, state
        if time.monotonic() >= end:
            return False, state
        time.sleep(min(1.0, max(0.0, end - time.monotonic())))


def fail_inactive(bench: "Bench", name: str, state: dict) -> bool:
    bench.record(name, False,
                 f"link not up now before the check "
                 f"(vehicle: {fmt_end(state, 'vehicle')}; "
                 f"station: {fmt_end(state, 'station')})")
    return False


def step_reboot_one_end(bench: "Bench", end: str,
                        disarms: int = REBOOT_DISARMS,
                        relink_s: float = RELINK_S) -> bool:
    """W2b (a). Reboot one board only, then check the session and the uplink
    frame counter result (reboot_verdict). Vehicle reboot: the station V(S)
    carries over. Station reboot: the vehicle V(R) is resynchronised to the
    station NN(R) (SET V(R), 211.0-B-6 7.2.3.2); pass means the counters agree
    and a command gets through. W6 and W6b are checked with this step."""
    name = f"reboot-one-end-{end}"
    active, pre = link_is_active(bench)
    if not active:
        return fail_inactive(bench, name, pre)
    seqs: list = []
    for _ in range(disarms):
        ok, seq = send_disarm(bench)
        if not ok:
            bench.record(name, False, "a DISARM before the reboot was not ACK'd")
            return False
        seqs.append(seq)
    before = copp_both(bench)
    why = bench.reboot_role(end)
    if why:
        bench.record(name, False, f"reboot: {why}")
        return False
    relinked, mid = wait_relink(bench, relink_s)
    if not relinked:
        bench.record(name, False,
                     f"link did not return within {relink_s:.0f}s of the "
                     f"{end} reboot (vehicle: {fmt_end(mid, 'vehicle')}; "
                     f"station: {fmt_end(mid, 'station')})")
        return False
    ack_ok, seq_after = send_disarm(bench)
    after = copp_both(bench)
    ok, problems = reboot_verdict(end, before, after, ack_ok, disarms)
    detail = (f"rebooted {end} only; DISARM seq before {seqs}, after {seq_after}; "
              f"before: vehicle [{fmt_copp(before['vehicle'])}] "
              f"station [{fmt_copp(before['station'])}]; "
              f"after: vehicle [{fmt_copp(after['vehicle'])}] "
              f"station [{fmt_copp(after['station'])}]")
    if problems:
        detail += "; PROBLEM: " + "; ".join(problems)
    bench.record(name, ok, detail)
    return ok


def step_sweep(bench: "Bench", pairs: list, relink_s: float = RELINK_S) -> bool:
    """W2b (b). One n press per hop over a list of (preset, dwell ms) pairs.
    Each hop is a recorded step (_one_hop: the hop lines on both ends, both
    CFG lines at the new preset and a live link). Then the summary step
    (sweep_verdict) needs a counted contact line on each board for each hop,
    both CFG at the last preset, lock and MAC active, and an ACK'd DISARM.
    After the last hop the link is polled with wait_relink (up to relink_s)
    before the DISARM goes out. One sample pair can land on flat RX counts and
    miss a live link (R-60). If the link never comes up the DISARM is not sent
    and the verdict says so."""
    active, pre = link_is_active(bench)
    if not active:
        return fail_inactive(bench, "sweep", pre)
    cur = _read_vehicle_preset(bench)
    if cur is None:
        bench.record("sweep", False, "could not read vehicle CFG via CLI t")
        return False
    if cur != DEFAULT_PRESET:
        if not _hop_until(bench, cur, DEFAULT_PRESET, "sweep-setup-250/10",
                          name_125=False, setup=True):
            return False
        cur = DEFAULT_PRESET
    try:
        presses = sweep_presses(cur, pairs)
    except (ValueError, RuntimeError) as exc:
        bench.record("sweep", False, str(exc))
        return False
    seqs: list = []
    for _ in range(REBOOT_DISARMS):
        ok_d, seq = send_disarm(bench)
        if not ok_d or seq is None:
            bench.record("sweep", False, "a DISARM before the first hop was not ACK'd")
            return False
        seqs.append(seq)
    before = copp_both(bench)
    v_mark, s_mark = bench.veh.mark(), bench.stn.mark()
    start = cur
    hops_ok = 0
    for n, (dest, dwell_ms) in enumerate(presses, 1):
        name = f"sweep-{n:02d}-{dest[0]}/{dest[1]}"
        t0 = time.monotonic()
        if not _one_hop(bench, cur, dest, name):
            return False
        hops_ok += 1
        bench.log(f"  {name}: n press to link resume {time.monotonic() - t0:.1f}s "
                  f"(recorded, not a pass limit)")
        cur = dest
        if dwell_ms:
            time.sleep(bench.cap(dwell_ms / 1000.0))
    v_rows = contact_rows(bench.veh.snapshot_from(v_mark))
    s_rows = contact_rows(bench.stn.snapshot_from(s_mark))
    bench.log(f"  contact rx before each retune, vehicle: {contact_note(v_rows)}")
    bench.log(f"  contact rx before each retune, station: {contact_note(s_rows)}")
    active, post = wait_relink(bench, relink_s)
    ack_ok, seq_after = send_disarm(bench) if active else (False, None)
    after = copp_both(bench)
    v_cfg = last_cfg(bench.veh.snapshot_text())
    s_cfg = last_cfg(bench.stn.snapshot_text())
    final = {"vehicle": v_cfg[:2] if v_cfg else None,
             "station": s_cfg[:2] if s_cfg else None}
    ok, problems = sweep_verdict(len(presses), hops_ok, len(v_rows), len(s_rows),
                                 final, cur, active, ack_ok, before, after,
                                 seqs=seqs)
    detail = (f"{len(presses)} hops over {len(pairs)} targets, "
              f"{start[0]}/{start[1]} -> {cur[0]}/{cur[1]}; contact lines "
              f"vehicle {len(v_rows)} station {len(s_rows)}; after: vehicle "
              f"[{fmt_end(post, 'vehicle')}] station [{fmt_end(post, 'station')}]; "
              f"DISARM sent={active} ACK'd={ack_ok}; DISARM seq before {seqs}, after {seq_after}; "
              f"counters before: vehicle [{fmt_copp(before['vehicle'])}] "
              f"station [{fmt_copp(before['station'])}]; "
              f"after: vehicle [{fmt_copp(after['vehicle'])}] "
              f"station [{fmt_copp(after['station'])}]")
    if problems:
        detail += "; PROBLEM: " + "; ".join(problems)
    bench.record("sweep", ok, detail)
    return ok


def step_carrier_drop(bench: "Bench", relink_s: float = RELINK_S) -> bool:
    """W2b (c). Forced carrier drop. There is no transmitter-off hook, so the
    station (the caller) is rebooted: it is off the air until it boots and
    hails again. The responder (vehicle) must reach S2 (Waiting for Hail),
    then the link must come back and a DISARM must be ACK'd. S2 is latched
    from the CLI t polls and from the whole vehicle serial stream between the
    drop and the ACK (s2_in_stream), since S2 can be shorter than one poll.
    The drop lasts as long as the reboot, which is printed. A drop that ends
    before the responder's Carrier_Loss_Timer expires fails with 'S2 not
    seen': that is a drop too short for the timer, and it is reported as is."""
    name = "carrier-drop"
    active, pre = link_is_active(bench)
    if not active:
        return fail_inactive(bench, name, pre)
    result: dict = {}
    t_drop = time.monotonic()

    def reboot() -> None:
        result["why"] = bench.reboot_role("station")
        result["t"] = time.monotonic() - t_drop

    thr = threading.Thread(target=reboot, name="carrier-drop-reboot", daemon=True)
    samples: list = []
    v_mark = bench.veh.mark()
    thr.start()
    while thr.is_alive() and bench.remain() > 0:
        samples.append(last_copp(bench.vehicle_t()))
        time.sleep(0.3)
    thr.join(timeout=5.0)
    why = result.get("why")
    if why or "why" not in result:
        bench.record(name, False, f"station reboot: {why or 'did not finish'}")
        return False
    relinked, _ = wait_relink(bench, relink_s,
                              on_poll=lambda st: samples.append(st["vehicle"]))
    ack_ok, _seq = send_disarm(bench) if relinked else (False, None)
    poll_s2 = any(c is not None and c.state == 2 for c in samples)
    stream_s2 = s2_in_stream(bench.veh.snapshot_from(v_mark))
    ok, problems, s2 = carrier_drop_verdict(pre, samples, relinked, ack_ok,
                                            stream_s2=stream_s2)
    seen = sorted({f"{c.mode}/s{c.state}" + ("" if c.heard else " peer-PLCW-not-heard")
                   for c in samples if c is not None})
    detail = (f"station off the air for its reboot ({result['t']:.1f}s); "
              f"responder samples {len(samples)}, seen: {', '.join(seen) or 'none'}; "
              f"S2 seen={s2} (t polls={poll_s2}, vehicle log={stream_s2}); "
              f"relinked={relinked}; DISARM ACK'd={ack_ok}")
    if problems:
        detail += "; PROBLEM: " + "; ".join(problems)
    bench.record(name, ok, detail)
    return ok


def step_false_lock(bench: "Bench", window_s: float = FALSE_LOCK_WINDOW_S,
                    max_false: int | None = None) -> bool:
    """W2b (d). Count false carrier locks right after our own transmit from
    the firmware's 'RADIO: post-TX lock' lines on both boards (the first
    receiver poll after our own TxDone). P08 and P09 are the RegModemStat bit 0
    and bit 1 hit rates at that poll. Real-reception stability per poll is not
    covered. The step passes on a valid measurement (false_lock_verdict); the
    count limits nothing unless --max-false-locks is given."""
    name = "false-lock"
    active0, pre = link_is_active(bench)
    if not active0:
        return fail_inactive(bench, name, pre)
    v_before, s_before = bench.veh.snapshot_text(), bench.stn.snapshot_text()
    time.sleep(bench.cap(window_s))
    v_win = bench.veh.snapshot_from(len(v_before))
    s_win = bench.stn.snapshot_from(len(s_before))
    active1, _post = link_is_active(bench)
    reps = {"vehicle": false_lock_report(v_before, v_win),
            "station": false_lock_report(s_before, s_win)}
    parts = []
    for role in ("vehicle", "station"):
        r = reps[role]
        if r is None:
            parts.append(f"{role}: no post-TX line")
            continue
        line = (f"{role}: post-TX polls {r['polls']}, false locks {r['false']}, "
                f"P08 carrier bit {ratio(r['carrier'], r['polls'])}, "
                f"P09 lock bit {ratio(r['lock'], r['polls'])}, "
                f"ValidHeader {ratio(r['hdr'], r['polls'])} "
                f"(baseline: {r['baseline']})")
        parts.append(line)
        bench.log("  " + line)
    bench.log("  contact rx before each retune, vehicle: "
              + contact_note(contact_rows(v_win)))
    bench.log("  contact rx before each retune, station: "
              + contact_note(contact_rows(s_win)))
    ok, problems = false_lock_verdict(reps, max_false, active1)
    detail = f"window {window_s:.0f}s; " + "; ".join(parts)
    if problems:
        detail += "; PROBLEM: " + "; ".join(problems)
    bench.record(name, ok, detail)
    return ok


def step_station_tx_timeout(bench: "Bench") -> bool:
    """W2b (e). Force one radio TX timeout on the station (station debug o,
    needs the W2b firmware image) and see it fire, as the vehicle step does.
    The latch fires on the station's next TX start; a pad D DISARM makes one.
    Then a second D must be ACK'd and the link must still run."""
    name = "station-tx-timeout"
    active, pre = link_is_active(bench)
    if not active:
        return fail_inactive(bench, name, pre)
    vt0 = bench.vehicle_t()
    cfg = last_cfg(vt0)
    tx0 = last_int(vt0, TX_SENT_RE)
    if cfg is None or tx0 is None:
        bench.record(name, False, "could not read CFG and TX count from vehicle t")
        return False
    window = forced_tx_window_s(cfg[1])
    lock0 = has_copp_lock(vt0)
    if not bench.return_station_main():
        bench.record(name, False, "station did not reach its [main] prompt")
        return False
    mark_q = bench.stn.mark()
    bench.send_stn("q")
    in_debug = bench.wait(4.0, lambda: "[debug]" in bench.stn.snapshot_from(mark_q),
                          "station [debug] prompt")
    armed = fired = False
    if in_debug:
        mark_o = bench.stn.mark()
        bench.send_stn("o", after=0.1)
        armed = bench.wait(3.0, lambda: TX_ARMED_LINE in bench.stn.snapshot_from(mark_o),
                           TX_ARMED_LINE)
        bench.send_stn("z")
        if armed and _return_to_pad(bench):
            send_disarm(bench)  # starts a station TX; its own ACK is not judged
            fired = bench.wait(window,
                               lambda: TX_FIRED_LINE in bench.stn.snapshot_from(mark_o),
                               TX_FIRED_LINE)
    if not (in_debug and armed and fired):
        bench.record(name, False,
                     f"debug menu={in_debug} armed={armed} fired={fired} "
                     f"(window {window:.1f}s). Station o needs the W2b firmware "
                     f"image (ROCKETCHIP_DEV_MODE).")
        return False
    if not _return_to_pad(bench):
        bench.record(name, False, "station did not return to the ANSI pad")
        return False
    ack2, seq2 = send_disarm(bench)
    pk_a = last_pkts(bench.stn.snapshot_text())
    s_mark = bench.stn.mark()
    time.sleep(min(OBSERVE_S, bench.cap(OBSERVE_S)))
    pk_b = last_pkts(bench.stn.snapshot_text())
    s_lock = has_copp_lock(bench.stn.snapshot_from(s_mark))
    vt1 = bench.vehicle_t()
    tx1 = last_int(vt1, TX_SENT_RE)
    lock1 = has_copp_lock(vt1)
    problems = []
    if not ack2:
        problems.append("the DISARM after the forced timeout was not ACK'd")
    if tx1 is None or tx1 <= tx0:
        problems.append(f"vehicle TX did not rise ({tx0} -> {tx1})")
    if pk_a is None or pk_b is None or pk_b <= pk_a:
        problems.append(f"station Pkts did not rise ({fmt_pkts(pk_a)} -> {fmt_pkts(pk_b)})")
    if lock0 and not (lock1 and s_lock):
        problems.append(f"COP-P lock was up and is not (vehicle={lock1} station={s_lock})")
    detail = (f"armed, fired (window {window:.1f}s, nav {cfg[1]}Hz); second DISARM "
              f"ACK'd={ack2} seq={seq2}; vehicle TX {tx0} -> {tx1}; station Pkts "
              f"{fmt_pkts(pk_a)} -> {fmt_pkts(pk_b)}; COP-P lock before={lock0} after vehicle={lock1} "
              f"station={s_lock}")
    if problems:
        detail += "; PROBLEM: " + "; ".join(problems)
    bench.record(name, not problems, detail)
    return not problems


def run_checks(bench: Bench, args: argparse.Namespace) -> int:
    """The opt-in W2b checks, after the default steps. A failed check does not
    stop the next one while the link is still locked and active on both ends.
    Never writes a record."""
    for name in args.check_list:
        if name == "station-tx-timeout":
            oks = [step_station_tx_timeout(bench)]
        elif name == "false-lock":
            oks = [step_false_lock(bench, args.false_lock_window,
                                   args.max_false_locks)]
        elif name == "sweep":
            oks = [step_sweep(bench, args.sweep_pairs)]
        elif name == "carrier-drop":
            oks = [step_carrier_drop(bench)]
        else:
            oks = []
            for end in args.reboot_ends:
                oks.append(step_reboot_one_end(bench, end))
                if oks[-1]:
                    _set_sc_trace(bench, end, True)
                    if end == "station":
                        _return_to_pad(bench)
                if not oks[-1] and not link_is_active(bench)[0]:
                    break
        if not all(oks) and not link_is_active(bench)[0]:
            bench.log(f"  link is not up now after {name}; the "
                      f"remaining checks are skipped")
            break
    if bench.remain() <= 0:
        bench.record("deadline", False,
                     f"overall deadline ({args.max_runtime:.0f}s) was reached; "
                     f"the run is not complete")
    _set_sc_trace_both(bench, False)
    _return_to_pad(bench)
    return finish_run(bench, 0 if all(s.ok for s in bench.steps) else 1)


