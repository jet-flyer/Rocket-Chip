"""Log parsers, status extractors, and verdict rules for radio_link_bench."""
from __future__ import annotations

import datetime as dt
import os
import re
import subprocess

from radio_link_bench.constants import *  # noqa: F403
from radio_link_bench.constants import _ANSI_RE


def station_pkts_advanced(pkts0: int | None, pkts1: int | None) -> bool:
    """True when station packet count strictly advanced from pkts0 to pkts1."""
    if pkts1 is None:
        return False
    if pkts0 is not None:
        return pkts1 > pkts0
    return pkts1 > 0


def vehicle_tx_advanced(tx0: int | None, tx1: int | None) -> bool:
    """True when vehicle TX count strictly advanced from tx0 to tx1."""
    return tx0 is not None and tx1 is not None and tx1 > tx0


def hop_resume_ok(
    v_cfg: tuple[int, ...] | None,
    s_cfg: tuple[int, ...] | None,
    dest: tuple[int, ...],
    v_tx0: int | None,
    v_tx1: int | None,
    s_rx0: int | None,
    s_rx1: int | None,
) -> bool:
    """True when both ends hold dest preset and both TX/RX counters advanced post-hop."""
    if v_cfg is None or v_cfg[:len(dest)] != dest:
        return False
    if s_cfg is None or s_cfg[:len(dest)] != dest:
        return False
    if not vehicle_tx_advanced(v_tx0, v_tx1):
        return False
    return s_rx0 is not None and s_rx1 is not None and s_rx1 > s_rx0


def s2_in_stream(text: str) -> bool:
    """True if the vehicle printed S2 evidence anywhere in text."""
    return bool(S2_LOG_RE.search(text or ""))



def parse_relay_status(text: str) -> dict[str, int] | None:
    """Extract the latest RX, TX, fail, and relayed counts from relay CLI t."""
    relayed_matches = RELAY_COUNT_RE.findall(text or "")
    if not relayed_matches:
        return None
    rx_matches = RX_PKTS_RE.findall(text or "")
    tx_done_matches = RELAY_TX_DONE_RE.findall(text or "")
    tx_matches = tx_done_matches or TX_SENT_RE.findall(text or "")
    fail_done_matches = RELAY_TX_FAIL_RE.findall(text or "")
    fail_matches = fail_done_matches or TX_FAIL_RE.findall(text or "")
    return {
        "rx": int(rx_matches[-1]) if rx_matches else 0,
        "tx": int(tx_matches[-1]) if tx_matches else 0,
        "tx_fail": int(fail_matches[-1]) if fail_matches else 0,
        "relayed": int(relayed_matches[-1]),
    }


def relay_forward_verdict(status: dict[str, int] | None,
                          text: str) -> tuple[bool, str]:
    """Judge whether a relay board forwarded at least one PLTU without fault."""
    if "Q_ASSERT" in text or "HardFault" in text:
        return False, "firmware fault or assertion in relay serial log"
    if status is None:
        return False, "no relayed= line in relay t output (check relay image)"
    if status["tx_fail"] != 0:
        return False, f"relay tx_fail={status['tx_fail']}"
    if status["rx"] >= 1 and status["relayed"] >= 1 and status["tx"] >= 1:
        return True, (
            f"rx={status['rx']} relayed={status['relayed']} "
            f"tx={status['tx']} fail={status['tx_fail']}"
        )
    return False, (
        f"waiting for relay forward (rx={status['rx']} "
        f"relayed={status['relayed']} tx={status['tx']})"
    )

# --- W2b opt-in checks (--checks) --------------------------------------
# CLI COP-P line (vehicle t, and station debug s / cli_print_station_status).

def catalog_index(bw: int, nav: int, sf: int = 7) -> int | None:
    for i, row in enumerate(CATALOG):
        if row == (bw, nav, sf):
            return i
    return None


def next_fit(idx: int) -> int:
    """radio_config_next_fit: next row whose nav PLTU ToA fits commanded Hz."""
    n = len(CATALOG)
    start = 0 if idx < 0 or idx >= n else (idx + 1) % n
    for k in range(n):
        i = (start + k) % n
        if CATALOG[i] not in SKIP_FIT:
            return i
    raise RuntimeError("no catalog row fits nav ToA")


def hop_path(start: tuple[int, int, int], dest: tuple[int, int, int]) -> list[tuple[int, int, int]]:
    """Forward n path from start to dest, exclusive of start, inclusive of dest."""
    si = catalog_index(*start)
    di = catalog_index(*dest)
    if si is None or di is None:
        raise ValueError(f"preset not in catalog: {start} -> {dest}")
    out: list[tuple[int, int, int]] = []
    i = si
    for _ in range(len(CATALOG) + 1):
        i = next_fit(i)
        out.append(CATALOG[i])
        if i == di:
            return out
    raise RuntimeError(f"no forward path {start} -> {dest}")


def ts() -> str:
    return dt.datetime.now().strftime("%H:%M:%S.%f")[:-3]


def last_int(text: str, pattern: str | re.Pattern[str]) -> int | None:
    hits = list(re.finditer(pattern, text, re.I) if isinstance(pattern, str)
                else pattern.finditer(text))
    if not hits:
        return None
    return int(hits[-1].group(1))


def last_cfg(text: str) -> tuple[int, int, int] | None:
    """Last CLI t CFG: (bw, nav, pwr_dbm) or None."""
    hits = list(CFG_RE.finditer(text))
    if not hits:
        return None
    m = hits[-1]
    return int(m.group(1)), int(m.group(4)), int(m.group(5))


def last_preset(text: str) -> tuple[int, int, int] | None:
    """Last CLI t CFG: (bw, nav, sf) or None."""
    hits = list(CFG_RE.finditer(text))
    if not hits:
        return None
    m = hits[-1]
    return int(m.group(1)), int(m.group(4)), int(m.group(2))


def last_hop_accept(text: str) -> tuple[int, int, int, int] | None:
    """Last NAV_PRESET COMM_CHANGE accept: (bw, nav, sf, idx) or None."""
    hits = list(HOP_ACCEPT_RE.finditer(text))
    if not hits:
        return None
    m = hits[-1]
    return int(m.group(1)), int(m.group(2)), int(m.group(3)), int(m.group(4))


def has_copp_lock(text: str) -> bool:
    # Dashboard phrase "COP-P lock" (no colon) is printed only when peer
    # PLCW heard, MAC active and RF live. CLI "COP-P: lock" is the heard
    # latch only. This helper is for the 12/12 observe window, which reads
    # those printed phrases as they appear.
    return bool(re.search(r"COP-P:?\s+lock", text, re.I))



def latest_station_pad(text: str) -> str | None:
    """Text of the latest station pad frame (from its header to the next
    pad header or the end), or None when the text has no pad frame."""
    start = text.rfind(STATION_PAD_MARK)
    return None if start < 0 else text[start:]


def last_pkts(text: str) -> int | None:
    """Station packet count from the latest pad frame only.

    The pad shows "Pkts: N" only once it has vehicle packets; before that it
    says "Waiting for vehicle packets...". An earlier CLI t "RX: n pkts" or an
    earlier pad frame is not the current count, so it is not used: the result
    is None ("no data"). Text with no pad frame (a CLI t sample) keeps the old
    rule: the last "Pkts:" line, else the last "RX: n pkts" line."""
    pad = latest_station_pad(text)
    if pad is not None:
        return last_int(pad, DASH_PKTS_RE)
    v = last_int(text, DASH_PKTS_RE)
    return v if v is not None else last_int(text, RX_PKTS_RE)


def fmt_pkts(v: int | None) -> str:
    return "no data" if v is None else str(v)




def last_hw_count(text: str) -> tuple[int, int] | None:
    """Last banner "Hardware: P/T OK" as (pass, total), or None."""
    hits = list(HW_COUNT_RE.finditer(text))
    if not hits:
        return None
    return int(hits[-1].group(1)), int(hits[-1].group(2))


def hw_count_problem(role: str, text: str) -> str | None:
    """None when the latest banner hardware count is the expected N/N.
    Otherwise a message: the count is short (a sensor did not ACK at boot,
    for example after a warm reset, docs/FLASHING.md hard rule 2) or no
    hardware line was read."""
    want = EXPECTED_HW_TOTAL[role]
    got = last_hw_count(text)
    if got is None:
        return (f"{role}: no 'Hardware: P/T OK' line in the banner; "
                f"expected {want}/{want}")
    if got[0] < want or got[1] != want:
        return (f"{role}: banner Hardware {got[0]}/{got[1]} OK, expected "
                f"{want}/{want}. A sensor did not ACK at boot (a warm reset "
                f"or picotool flash can latch the I2C slaves; docs/FLASHING.md "
                f"hard rule 2). USB power-cycle the board and run again.")
    return None




def second_reset_verdict(role: str, after_text: str | None,
                         reset_why: str | None) -> tuple[bool, str]:
    """(sensors came back, log line) for ONE board after its 2nd warm MCU
    reset. after_text: what the board printed after that reset (None = no
    reset was done). reset_why: None when the reset was verified, else why
    not. Pure, so run_self_check tests it."""
    want = EXPECTED_HW_TOTAL[role]
    if after_text is None:
        return False, (f"{role}: {SECOND_RESET_NOT_TRIED} "
                       f"({reset_why or 'no picotool reset in this run'})")
    got = last_hw_count(after_text)
    seen = f"{got[0]}/{got[1]}" if got else "no Hardware line"
    if reset_why:
        return False, (f"{role}: 2nd warm reset not verified ({reset_why}); "
                       f"banner after it: {seen}, expected {want}/{want}; "
                       f"{SECOND_RESET_STILL_SHORT}")
    if hw_count_problem(role, after_text) is None:
        return True, (f"{role}: sensors came back: Hardware {seen} after the "
                      f"2nd warm reset; {SECOND_RESET_RECOVERED}")
    return False, (f"{role}: sensors did not come back: Hardware {seen} after "
                   f"the 2nd warm reset, expected {want}/{want}; "
                   f"{SECOND_RESET_STILL_SHORT}. Warm resets are exhausted "
                   f"(boot, gate reset, 2nd reset): USB power-cycle the board.")


def second_reset_short_boards(bench, roles: list[str],
                              wait_s: float = SECOND_RESET_BANNER_WAIT_S
                              ) -> list[tuple[bool, str]]:
    """One more verified warm MCU reset of each board in ``roles`` (only the
    RP2350; sensors and radio stay powered) and a new banner read. Returns
    second_reset_verdict for each. ``bench`` needs reboot_role, wait, veh and
    stn (the live Bench, or a stand-in in run_self_check)."""
    out: list[tuple[bool, str]] = []
    for role in roles:
        if getattr(bench, "picks", None) is None or not getattr(bench, "picotool", None):
            out.append(second_reset_verdict(role, None, "no picotool reset in this run"))
            continue
        why = bench.reboot_role(role)
        log = lambda: bench.veh if role == "vehicle" else bench.stn
        bench.wait(wait_s, lambda: last_hw_count(log().snapshot_text()) is not None,
                   f"{role} banner Hardware line after the 2nd warm reset")
        out.append(second_reset_verdict(role, log().snapshot_text(), why))
    return out



def all_copp(text: str) -> list[CoppState]:
    return [CoppState(m.group(1) == "lock", int(m.group(2)), int(m.group(3)),
                      int(m.group(4)), m.group(5), int(m.group(6)))
            for m in COPP_RE.finditer(text)]


def last_copp(text: str) -> CoppState | None:
    hits = all_copp(text)
    return hits[-1] if hits else None


def copp_heard_and_active(c: CoppState | None) -> bool:
    """Peer PLCW heard this session and MAC mode A. Not a live last-RX check."""
    return c is not None and c.heard and c.mode == "A"


def fmt_copp(c: CoppState | None) -> str:
    if c is None:
        return "no COP-P line"
    heard = "peer PLCW heard" if c.heard else "peer PLCW not heard"
    return (f"{heard} N(R)={c.nr} V(S)={c.vs} "
            f"V(R)={c.vr} MAC {c.mode}/s{c.state}")


def last_rx_age_s(text: str) -> float | None:
    """Last last=N.Ds ago or Last: N.Ds ago value, or None."""
    hits = list(LAST_RX_AGE_RE.finditer(text))
    if not hits:
        return None
    m = hits[-1]
    frac = m.group(2)
    return int(m.group(1)) + int(frac) / (10 ** len(frac))


def link_up_now(text: str = "", last_rx_s: float | None = None,
                copp: CoppState | None = None) -> tuple[bool, str]:
    """Link up now: peer PLCW heard, MAC mode active, last-RX age under
    RX_FRESH_S. Fail if any of the three is missing. Matches the dashboard
    rule (peer_plcw and MAC A and RF live) using CLI text. last_rx_s, if
    given, is the age already measured (including a two-sample RX count)."""
    c = copp if copp is not None else last_copp(text)
    age = last_rx_s if last_rx_s is not None else last_rx_age_s(text)
    pkts = last_pkts(text)
    if c is None:
        return False, "no COP-P line"
    if not c.heard:
        return False, "peer PLCW not heard this session"
    if c.mode != "A":
        return False, f"MAC {c.mode}/s{c.state}, not active"
    if age is None:
        return False, "no last-RX age"
    if pkts is not None and pkts <= 0:
        return False, "no RX packets"
    if age >= RX_FRESH_S:
        return False, (f"last RX {age:.1f}s ago "
                       f"(limit {RX_FRESH_S:.1f}s)")
    return True, (f"peer PLCW heard, MAC {c.mode}/s{c.state}, "
                  f"last RX {age:.1f}s ago")


def end_link_up(state: dict, role: str) -> tuple[bool, str]:
    """link_up_now for one end of a copp_both / verdict state dict."""
    text = state.get("vehicle_t") if role == "vehicle" else (
        state.get("station_s") or state.get("station_t") or "")
    return link_up_now(text or "", last_rx_s=state.get(f"{role}_rx_s"),
                       copp=state.get(role))


def seq_forward(before: int, after: int) -> int:
    return (after - before) % SEQ_MOD


def seq_carried(before: int, after: int) -> bool:
    """The counter moved forward by 1 to SEQ_FORWARD_MAX frames."""
    return 1 <= seq_forward(before, after) <= SEQ_FORWARD_MAX


def counter_carry_problems(role: str, before: dict, after: dict,
                           min_before: int, event: str) -> list[str]:
    """One board's uplink counter (station V(S), vehicle V(R)) across an
    event: it must have moved forward by 1 to SEQ_FORWARD_MAX from a valid
    baseline (at least min_before DISARMs ACK'd before the event)."""
    b, a = before.get(role), after.get(role)
    if b is None or a is None:
        return [f"{role}: counter not read before and after the {event}"]
    label = "V(S)" if role == "station" else "V(R)"
    sb, sa = (b.vs, a.vs) if role == "station" else (b.vr, a.vr)
    if sb < min_before:
        return [f"{role} {label} was {sb} before the {event}, under the "
                f"{min_before} DISARMs sent: the baseline is not valid"]
    if not seq_carried(sb, sa):
        return [f"{role} {label} did not carry over ({sb} -> {sa}); "
                f"the session restarted"]
    return []


def station_resync_problems(before: dict, after: dict,
                            min_before: int) -> list[str]:
    """Station reboot (211.0-B-6 7.2.3.2, Duke 2026-12-08). The vehicle V(R)
    was at least min_before before the reboot, so a resync is needed. The new
    station starts at 0; its SET V(R) sets the vehicle V(R) to the station
    NN(R). The vehicle V(R) does not have to move forward. Afterwards the
    ACK'd DISARM moved the station V(S) to 1 or more; the caller checks that
    V(S) and V(R) agree (counters_agree_problems)."""
    b, st = before.get("vehicle"), after.get("station")
    if b is None or st is None:
        return ["counters not read before and after the station reboot"]
    problems: list[str] = []
    if b.vr < min_before:
        problems.append(f"vehicle V(R) was {b.vr} before the station reboot, "
                        f"under the {min_before} DISARMs sent: the baseline "
                        f"is not valid")
    if st.vs < 1:
        problems.append(f"station V(S)={st.vs} after the DISARM: no command "
                        f"went through after the resync")
    return problems


def counters_agree_problems(after: dict) -> list[str]:
    st, ve = after.get("station"), after.get("vehicle")
    if st is not None and ve is not None and st.vs != ve.vr:
        return [f"station V(S)={st.vs} and vehicle V(R)={ve.vr} do not agree"]
    return []


def reboot_verdict(end: str, before: dict, after: dict, ack_ok: bool,
                   min_before: int = REBOOT_DISARMS) -> tuple[bool, list[str]]:
    """W2b (a). before / after: COP-P of both ends (and optional
    vehicle_rx_s / station_rx_s last-RX ages). end is the rebooted board.
    The rebooted end clears plcw_heard; the surviving end keeps 'heard'
    unless its session restarts, so the survivor's line is never proof of
    recovery. Recovery is: the rebooted end hears a peer PLCW again, and
    both ends show live signals (MAC active, fresh last-RX). The surviving
    board's uplink counter must carry over when the vehicle rebooted (station
    V(S)). When the station rebooted the vehicle V(R) is resynchronised to the
    new station's NN(R) (SET V(R), 7.2.3.2): the counters must agree and a
    command must get through (station_resync_problems)."""
    problems: list[str] = []
    for role in ("vehicle", "station"):
        a = after.get(role)
        if a is None:
            problems.append(f"{role}: no COP-P line after the reboot")
        elif a.mode != "A":
            problems.append(f"{role}: MAC {a.mode}/s{a.state}, not active")
        age = after.get(f"{role}_rx_s")
        if age is None:
            problems.append(f"{role}: no last-RX age after the reboot")
        elif age >= RX_FRESH_S:
            problems.append(f"{role}: last RX {age:.1f}s ago after the reboot "
                            f"(limit {RX_FRESH_S:.1f}s)")
    reb = after.get(end)
    if reb is not None and not reb.heard:
        problems.append(f"{end}: peer PLCW not heard again after the reboot")
    if not ack_ok:
        problems.append("the DISARM after the reboot was not ACK'd")
    survivor = "station" if end == "vehicle" else "vehicle"
    if end == "station":
        problems += station_resync_problems(before, after, min_before)
    else:
        problems += counter_carry_problems(survivor, before, after,
                                           min_before, "reboot")
    problems += counters_agree_problems(after)
    return not problems, problems


def carrier_drop_verdict(pre: dict, samples: list, relinked: bool,
                         ack_ok: bool,
                         stream_s2: bool = False) -> tuple[bool, list[str], bool]:
    """W2b (c). pre: both ends before the drop. samples: the responder's
    (vehicle) CoppState polls while the caller was off the air and until the
    link came back. stream_s2: S2 evidence latched from the vehicle serial
    stream over the same window (s2_in_stream). Pass needs a link that was up
    now before, the responder seen in S2 (Waiting for Hail) by either route,
    the link up now again, and an ACK'd DISARM. Returns (ok, problems,
    s2_seen)."""
    problems: list[str] = []
    v_ok, v_why = end_link_up(pre, "vehicle")
    if not v_ok:
        problems.append("vehicle: link not up now before the drop "
                        f"({v_why})")
    s_ok, s_why = end_link_up(pre, "station")
    if not s_ok:
        problems.append("station: link not up now before the drop "
                        f"({s_why})")
    s2 = stream_s2 or any(c is not None and c.state == 2 for c in samples)
    if not s2:
        problems.append("responder S2 not seen (CLI t polls and vehicle log)")
    if not relinked:
        problems.append("link did not return (peer PLCW heard, MAC active, "
                        "fresh last-RX)")
    if not ack_ok:
        problems.append("the DISARM after the reconnect was not ACK'd")
    return not problems, problems, s2


def parse_hop_pair(text: str) -> tuple[tuple[int, int, int], int]:
    """'500/10:3000' or '500/10/8:3000' -> ((bw, nav, sf), dwell_ms)."""
    m = re.fullmatch(r"\s*(\d+)/(\d+)(?:/(\d+))?\s*:\s*(\d+)\s*", text)
    if not m:
        raise ValueError(f"bad sweep pair {text!r}; want BW/NAV[/SF]:MS, e.g. 500/10:3000")
    sf = int(m.group(3)) if m.group(3) is not None else 7
    dest = (int(m.group(1)), int(m.group(2)), sf)
    if catalog_index(*dest) is None or dest in SKIP_FIT:
        raise ValueError(f"{dest[0]}/{dest[1]}/SF{dest[2]} is not a usable catalog preset")
    return dest, int(m.group(4))


def parse_sweep(spec: str) -> list[tuple[tuple[int, int, int], int]]:
    pairs = [parse_hop_pair(p) for p in spec.split(",") if p.strip()]
    if not pairs:
        raise ValueError("empty sweep list")
    return pairs


def default_sweep(start: tuple[int, int, int], hops: int,
                  dwell_ms: int) -> list[tuple[tuple[int, int, int], int]]:
    """The next `hops` presets on the forward n path from start."""
    out = []
    i = catalog_index(*start)
    if i is None:
        raise ValueError(f"preset not in catalog: {start}")
    for _ in range(hops):
        i = next_fit(i)
        out.append((CATALOG[i], dwell_ms))
    return out


def sweep_presses(start: tuple[int, int, int], pairs: list) -> list:
    """One entry per n press: (preset, dwell_ms after it). Transit presses
    on the way to a target dwell 0."""
    out = []
    cur = start
    for dest, ms in pairs:
        path = hop_path(cur, dest)
        for k, p in enumerate(path):
            out.append((p, ms if k == len(path) - 1 else 0))
        cur = dest
    return out


def contact_rows(text: str) -> list[tuple[int, int]]:
    """(headers, packets) of each contact a retune ended."""
    return [(int(m.group(1)), int(m.group(2))) for m in CONTACT_RE.finditer(text)]


def contact_note(rows: list[tuple[int, int]]) -> str:
    if not rows:
        return "no contact lines"
    silent = sum(1 for h, p in rows if h == 0 and p == 0)
    shown = " ".join(f"{h}/{p}" for h, p in rows)
    return f"{len(rows)} retunes, hdr/pkt: {shown} ({silent} with 0/0)"


def sweep_verdict(presses: int, hops_ok: int, v_contacts: int, s_contacts: int,
                  final_cfg: dict, want: tuple[int, int], link_active: bool,
                  ack_ok: bool, before: dict, after: dict,
                  min_before: int = REBOOT_DISARMS,
                  seqs: list | None = None) -> tuple[bool, list[str]]:
    """W2b (b). hops_ok: hops that passed _one_hop (each needs the hop lines on
    both ends, both CFG lines at the new preset and a live link). Contact
    lines are the per-retune receive counts: each PHY apply prints one on each
    board, so fewer than `presses` means a board did not print them. final_cfg:
    {"vehicle": (bw, nav)|None, "station": ...}. before / after: COP-P of both
    ends after the baseline DISARMs and after the last DISARM. Both uplink
    counters (station V(S), vehicle V(R)) must carry over the hops and agree.
    link_active False means the DISARM was not sent: the verdict says so and
    does not judge the ACK or the counter carry-over. seqs: the ACK'd seq of
    each baseline DISARM; a None means that press had no seq-checked ACK."""
    problems: list[str] = []
    if seqs is not None and any(q is None for q in seqs):
        problems.append(f"a baseline DISARM had no ACK'd seq (seqs {seqs})")
    if hops_ok != presses:
        problems.append(f"{hops_ok} of {presses} hops passed")
    for role, n in (("vehicle", v_contacts), ("station", s_contacts)):
        if n < presses:
            problems.append(f"{role}: {n} contact lines for {presses} retunes")
        if final_cfg.get(role) != want:
            problems.append(f"{role}: CFG {final_cfg.get(role)} at the end, "
                            f"want {want}")
    if not link_active:
        # step_sweep sends the DISARM only after the link is up, so no DISARM
        # went out: there is no ACK to judge and no counter movement to expect.
        problems.append("link not up, DISARM not sent")
    else:
        if not ack_ok:
            problems.append("the DISARM after the last hop was not ACK'd")
        for role in ("station", "vehicle"):
            problems += counter_carry_problems(role, before, after, min_before,
                                               "sweep")
    problems += counters_agree_problems(after)
    return not problems, problems



def parse_post_tx(text: str) -> list[PostTx]:
    return [PostTx(*(int(g) for g in m.groups())) for m in POST_TX_RE.finditer(text)]


def false_lock_report(before_text: str, window_text: str) -> dict | None:
    """Counts of one board over the window, from the cumulative post-TX
    lines, or None when the board printed none (no hook in its image)."""
    lines_b = parse_post_tx(before_text)
    lines_w = parse_post_tx(window_text)
    if not lines_b and not lines_w:
        return None
    if lines_b:
        base, how = lines_b[-1], "last line before the window"
    else:
        base, how = lines_w[0], "first line in the window"
    end = lines_w[-1] if lines_w else base
    if end.polls < base.polls or end.false_n < base.false_n:
        base, how = PostTx(0, 0, 0, 0, 0, 0), "zero (counters restarted)"
    return {"polls": end.polls - base.polls, "false": end.false_n - base.false_n,
            "carrier": end.carrier - base.carrier, "lock": end.lock - base.lock,
            "hdr": end.hdr - base.hdr, "last_dt": end.last_dt, "baseline": how}


def ratio(n: int, d: int) -> str:
    return f"{n}/{d}" if d > 0 else "n/a"


def false_lock_verdict(reps: dict, max_false: int | None,
                       link_active: bool) -> tuple[bool, list[str]]:
    """W2b (d). The check passes when the measurement is valid: the link was
    locked and active at the start and the end of the window, and each board
    printed post-TX lines that moved during the window (the hook ran and its
    polls were counted). The false-lock count itself is recorded and limits
    nothing unless max_false is given (W4 compares the count before and after
    its fix)."""
    problems: list[str] = []
    if not link_active:
        problems.append("link not up now at the start or the end "
                        "of the window")
    for role in ("vehicle", "station"):
        r = reps.get(role)
        if r is None:
            problems.append(f"{role}: no 'RADIO: post-TX lock' line "
                            f"(needs the W2b firmware image, ROCKETCHIP_DEV_MODE)")
        elif r["polls"] <= 0:
            problems.append(f"{role}: no post-TX poll counted in the window "
                            f"(a line prints every 16 polls)")
        elif max_false is not None and r["false"] > max_false:
            problems.append(f"{role}: {r['false']} false locks, limit {max_false}")
    return not problems, problems


def parse_checks(spec: str | None) -> list[str] | str:
    """--checks list -> names, or an error string."""
    names: list[str] = []
    for part in (spec or "").split(","):
        p = part.strip()
        if not p:
            continue
        if p == "all":
            names.extend(n for n in CHECK_ORDER if n not in names)
        elif p not in CHECK_ORDER:
            return (f"unknown check {p!r}; choose from "
                    f"{', '.join(CHECK_ORDER)} or all")
        elif p not in names:
            names.append(p)
    return names


def parse_reboot_ends(spec: str) -> list[str] | str:
    """--reboot-ends: vehicle, station, a comma list, or both (= vehicle,station, vehicle first)."""
    ends: list[str] = []
    for part in (p.strip() for p in spec.split(",")):
        if part == "both":
            ends += ["vehicle", "station"]
        elif part:
            ends.append(part)
    bad = [e for e in ends if e not in ("vehicle", "station")]
    if bad or not ends:
        return f"--reboot-ends wants vehicle, station or both; got {spec!r}"
    return list(dict.fromkeys(ends))



def last_link(text: str) -> dict[str, int] | None:
    """Last LINK line of a CLI t dump as {name: value}, or None."""
    hits = list(LINK_RE.finditer(text))
    if not hits:
        return None
    # plcw_tx is optional: a line from older firmware has None there.
    return {k: int(v) for k, v in zip(LINK_KEYS, hits[-1].groups())
            if v is not None}


def last_fei(text: str) -> dict[str, int | float] | None:
    """Last CLI t FEI line as {raw, hz, ppm}, or None."""
    hits = list(FEI_RE.finditer(text))
    if not hits:
        return None
    m = hits[-1]
    return {"raw": int(m.group(1)), "hz": int(m.group(2)), "ppm": float(m.group(3))}


def last_link_ext(text: str) -> dict[str, int] | None:
    """Last CLI t LINK_EXT line as {name: value}, or None."""
    hits = list(LINK_EXT_RE.finditer(text))
    if not hits:
        return None
    return {k: int(v) for k, v in zip(LINK_EXT_KEYS, hits[-1].groups())}


def log_link(bench: "Bench", label: str, text: str) -> None:
    """Print the LINK counters. Recorded only: no pass limit uses them."""
    link = last_link(text)
    shown = " ".join(f"{k}={v}" for k, v in link.items()) if link else "not printed"
    bench.log(f"  LINK {label}: {shown} (recorded, not a pass limit)")


def power_verdict(text: str) -> tuple[bool, str]:
    """Check one board's CLI t text against the desk power rule.
    Pass only for "PA: 2 dBm (reg)" and "pwr=2dBm" in the CFG line."""
    bad = PA_BAD_RE.search(text)
    if bad:
        return False, f"PA readback is {bad.group(1)} (the radio register was not verified)"
    pa = PA_RE.findall(text)
    if not pa:
        return False, "no PA line in the t output"
    cfg = last_cfg(text)
    if cfg is None:
        return False, "no CFG line in the t output"
    pa_dbm, cfg_dbm = int(pa[-1]), cfg[2]
    if pa_dbm != DESK_POWER_DBM or cfg_dbm != DESK_POWER_DBM:
        return False, (f"PA {pa_dbm} dBm (reg), CFG pwr={cfg_dbm} dBm; "
                       f"the desk rule is {DESK_POWER_DBM} dBm")
    return True, f"PA {pa_dbm} dBm (reg), CFG pwr={cfg_dbm} dBm"



def forced_tx_window_s(nav_hz: int) -> float:
    """Wait budget for the forced TX timeout: FORCED_TX_ALLOWANCE_PERIODS
    nav periods, not less than FORCED_TX_MIN_S. Harness patience."""
    if nav_hz <= 0:
        return FORCED_TX_MIN_S
    return max(FORCED_TX_MIN_S, FORCED_TX_ALLOWANCE_PERIODS / float(nav_hz))



def board_images(veh_text: str, stn_text: str) -> dict:
    """flight-<hash> of each board from its serial text: the last CLI t
    "ID: flight-<hash>", else the last connect banner. None when not read."""
    out: dict = {}
    for role, text in (("vehicle", veh_text), ("station", stn_text)):
        ids = ID_FLIGHT_RE.findall(text)
        banners = [m.group(3) for m in BANNER_RE.finditer(text)
                   if m.group(2).lower() == "flight"]
        out[role] = (ids or banners or [None])[-1]
    return out


def normalize_image_hash(value: str | None) -> str | None:
    """Strip an optional flight- prefix. None if the value is empty."""
    if not value:
        return None
    h = value.strip()
    if h.lower().startswith("flight-"):
        h = h[7:]
    h = h.strip()
    return h.lower() if h else None


def head_short_sha(repo: str | None = None) -> str | None:
    """Worktree HEAD short SHA (8 hex digits when git can abbreviate that far)."""
    repo = repo or os.getcwd()
    try:
        out = subprocess.check_output(
            ["git", "-C", repo, "rev-parse", "--short=8", "HEAD"],
            text=True, stderr=subprocess.DEVNULL)
    except (OSError, subprocess.CalledProcessError):
        return None
    sha = out.strip().lower()
    return sha if len(sha) >= 7 else None


def parse_expect_image(spec: str) -> dict[str, str] | str:
    """'VEH=<hash>,STA=<hash>' -> {vehicle, station} hashes, or an error string.
    Either role may be omitted. The flight- prefix is optional."""
    out: dict[str, str] = {}
    for part in spec.split(","):
        p = part.strip()
        if not p:
            continue
        if "=" not in p:
            return (f"bad --expect-image part {p!r}; want VEH=<hash>,STA=<hash>")
        key, raw = p.split("=", 1)
        role = {"VEH": "vehicle", "STA": "station",
                "VEHICLE": "vehicle", "STATION": "station"}.get(key.strip().upper())
        if role is None:
            return f"bad --expect-image role {key.strip()!r}; use VEH or STA"
        h = normalize_image_hash(raw)
        if not h or not re.fullmatch(r"[0-9a-f]{7,40}", h):
            return f"bad --expect-image hash {raw!r}"
        out[role] = h
    if not out:
        return "empty --expect-image"
    return out


def expected_images(args: argparse.Namespace, repo: str | None = None,
                    head_fn=head_short_sha) -> dict[str, str] | str:
    """Expected flight-<hash> for each board. Default is the worktree HEAD
    short SHA. --vehicle-image / --station-image (the gate) overlay that;
    --expect-image VEH=..,STA=.. overrides either."""
    head = head_fn(repo)
    want: dict[str, str] = {}
    if head:
        want = {"vehicle": head, "station": head}
    for role, flag in (("vehicle", "vehicle_image"), ("station", "station_image")):
        h = normalize_image_hash(getattr(args, flag, None))
        if h:
            want[role] = h
    spec = getattr(args, "expect_image", None)
    if spec:
        parsed = parse_expect_image(spec)
        if isinstance(parsed, str):
            return parsed
        want.update(parsed)
    missing = [r for r in ("vehicle", "station") if r not in want]
    if missing:
        return ("no expected image for " + " and ".join(missing)
                + " (not a git repo, and no --expect-image / --"
                + "-image / --".join(missing) + "-image)")
    return want


def parse_verified_by_flash(spec: str | None) -> set[str] | str:
    """Boards whose image was already flashed and verified just before this
    run. None (flag omitted) is an empty set: check both. A bare flag or
    'all'/'both' skips both boards."""
    if spec is None:
        return set()
    raw = spec.strip()
    if raw == "" or raw.lower() in ("all", "both"):
        return {"vehicle", "station"}
    out: set[str] = set()
    for part in raw.split(","):
        p = part.strip()
        if not p:
            continue
        role = {"VEH": "vehicle", "STA": "station",
                "VEHICLE": "vehicle", "STATION": "station"}.get(p.upper())
        if role is None:
            return (f"bad --image-verified-by-flash role {p!r}; "
                    "use vehicle, station, or both")
        out.add(role)
    return out or {"vehicle", "station"}


def image_check(seen: dict, want: dict,
                skip: set[str] | None = None) -> tuple[str | None, bool, list[str]]:
    """Check the image of both boards against the expected build. Returns
    (reason or None, hard_fail, note lines). A mismatch or an unreadable
    banner is a hard fail: the caller exits 2. Each line names the board,
    the expected hash and the actual hash. ``skip`` boards were flashed
    and verified just before this run, so they are not read again."""
    lines: list[str] = []
    errs: list[str] = []
    hard = False
    skip = skip or set()
    for role in ("vehicle", "station"):
        if role in skip:
            lines.append(f"image_check_radio: {role}: skipped "
                         f"(verified by flash)")
            continue
        w, g = want.get(role), seen.get(role)
        if not w:
            lines.append(f"image_check_radio: {role}: no expected image given")
            errs.append(f"{role}: no expected image given")
            hard = True
        elif not g:
            lines.append(f"image_check_radio: {role}: expected flight-{w}, "
                         f"actual not readable (no flight-<hash> in the "
                         f"banner or CLI t)")
            errs.append(f"{role}: expected flight-{w}, actual not readable")
            hard = True
        elif bench_record.same_image(g, w):
            lines.append(f"image_check_radio: {role} flight-{g} = gate build "
                         f"flight-{w}")
        else:
            lines.append(f"image_check_radio: {role}: expected flight-{w}, "
                         f"actual flight-{g}")
            errs.append(f"{role}: expected flight-{w}, actual flight-{g}")
            hard = True
    if not errs:
        lines.append("partner: each board is the partner of the other; both "
                     "images are checked above")
    return ("; ".join(errs) or None), hard, lines


def station_rf_line(steps: list) -> str:
    """station_rssi_snr: <check>=<RSSI/SNR or none> for each check."""
    parts = [f"{s.name}=" + (s.rf.replace(" ", "") if s.rf else "none")
             for s in steps]
    return ("station_rssi_snr: " + " ".join(parts)
            + " (station serial log status line during each check)")

