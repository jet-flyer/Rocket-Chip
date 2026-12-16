"""Uncounted post-run log audits (R-63: PLCW floor, S50 dwell, pad rate)."""
from __future__ import annotations

import glob
import os
from typing import TYPE_CHECKING

from radio_link_bench.constants import *  # noqa: F403
from radio_link_bench.constants import (
    _BOOT_NAV_CFG_RE,
    _BOOT_NAV_RADIO_RE,
    _DASH_MAC_MODE_RE,
    _REBOOT_SUFFIX_RE,
    _STAMP_RE,
)

if TYPE_CHECKING:
    from radio_link_bench.transport import Bench


def floor_slack_ms(bw: int, sf: int = 7) -> int:
    """Our own tolerance on the PLCW floor: 2 x nav-PLTU airtime + 10 ms."""
    air_ms = NAV_AIRTIME_MS_SF.get((bw, sf), NAV_AIRTIME_MS.get(bw, NAV_AIRTIME_MS[125]))
    return 2 * air_ms + 10


def board_log_files(path: str) -> list[str]:
    """The base log file of a board and each .rebootN.txt after it, in order
    (the base file, then by the last rebootN number: N is one counter for both
    boards and a second reboot of one board chains the names)."""
    m = _REBOOT_SUFFIX_RE.search(path)
    base = path[:m.start()] + ".txt" if m else path
    stem = os.path.basename(base)[:-4]
    folder = os.path.dirname(base) or "."
    pat = re.compile(re.escape(stem) + r"((?:\.reboot\d+)+)\.txt")
    later = []
    try:
        names = os.listdir(folder)
    except OSError:
        names = []
    for name in names:
        hit = pat.fullmatch(name)
        if hit:
            later.append((int(re.findall(r"\d+", hit.group(1))[-1]),
                          os.path.join(folder, name)))
    return [base] + [p for _n, p in sorted(later)]



def parse_board_log(texts: list[str]) -> BoardLog:
    """Parse the files of one board, base file first (plan 6e, 6.3 reboot rules).
    The start of each file is a planned reboot (the --mcu-reset banner in the base
    file, a reboot step in a .rebootN.txt) and starts a new segment; the first banner
    in each file belongs to it, and a file can start with no banner. Inside one file,
    a firmware t strictly lower than the last one on that board's [SC] lines is an
    unplanned reboot: it is recorded and starts a new segment (the check state
    resets). An equal t does not count, and t is never compared across files. A
    second banner without t going backwards is a note only."""
    log = BoardLog()
    for idx, text in enumerate(texts):
        seg: list = []
        log.segments.append(seg)
        prev_t = None
        banners = 0
        for line in text.splitlines():
            if BANNER_RE.search(line):
                banners += 1
                if banners > 1:
                    log.notes.append(f"file {idx}: banner again with no t going backwards"
                                     + (f" (last t={prev_t})" if prev_t is not None else ""))
            m = SC_T_RE.search(line)
            if m:
                t_any = int(m.group(1))
                if prev_t is not None and t_any < prev_t:
                    log.unplanned.append(t_any)
                    seg = []
                    log.segments.append(seg)
                prev_t = t_any
            if MAC_LOST_RE.search(line):
                log.events_lost += 1
            m = CFG_RE.search(line)
            if m:
                seg.append(("cfg", prev_t if prev_t is not None else -1,
                            (int(m.group(1)), int(m.group(2)))))
            m = PLCW_TX_RE.search(line)
            if m:
                seg.append(("plcw", int(m.group(1)), 0))
                log.plcw_lines += 1
            m = S50_DWELL_RE.search(line)
            if m:
                d, sd, t = int(m.group(1)), int(m.group(2)), int(m.group(3))
                seg.append(("dwell", t, (d, sd)))
                log.dwell_lines += 1
                log.dwells.append((t, d, sd))
            elif S50_DWELL_ANY_RE.search(line):
                tm = re.search(r"\bt=(\d+)", line)
                log.dwell_no_sd.append(int(tm.group(1)) if tm else None)
            m = MAC_ENTER_RE.search(line)
            if m:
                seg.append(("enter", int(m.group(2)), int(m.group(1))))
                if int(m.group(1)) == 50:
                    log.s50_enters += 1
            m = MAC_E49_RE.search(line)
            if m:
                seg.append(("e49", int(m.group(1)), 0))
    return log


def slack_between(seg: list, lo: int, hi: int) -> int:
    """Slack (2 x nav-PLTU airtime + 10 ms) of the preset in force at firmware t lo
    (the nearest preceding CFG: line; the boot preset before any), or the largest
    one seen after it up to hi."""
    cfgs = [(e[1], floor_slack_ms(*e[2]) if isinstance(e[2], tuple) else floor_slack_ms(e[2]))
            for e in seg if e[0] == "cfg"]
    cur = floor_slack_ms(BOOT_PRESET_BW)
    for pt, sl in cfgs:
        if pt <= lo:
            cur = sl
    best = cur
    for pt, sl in cfgs:
        if lo < pt <= hi:
            best = max(best, sl)
    return best


def segment_floor_misses(seg: list) -> tuple[list[str], int, int]:
    """Judge the PLCW floor of one segment (6.3). Returns (misses, judged by
    check A, judged by check B). A deadline is due = last plcw tx +
    PLCW_REPEAT_MS. Check A: due is inside a sending span whose end the dwell
    line proves, and not in the span's last slack: the next plcw tx must come by
    due + slack. Check B: otherwise (a receive period, the last slack, or a span
    end shown only by a state line, the next enter or the end of the log): the
    next plcw tx must come within slack of the next MAC enter S50."""
    plcws = [e[1] for e in seg if e[0] == "plcw"]
    enters = [e[1] for e in seg if e[0] == "enter" and e[2] == 50]
    last_t = max([e[1] for e in seg if e[0] != "cfg"] or [0])
    spans: list = []   # (start, end), end None when no dwell line proves it
    open_start = None
    for kind, t, val in seg:
        if kind == "enter" and val == 50:
            if open_start is not None:
                spans.append((open_start, None))
            open_start = t
        elif kind == "dwell":
            if open_start is not None:
                spans.append((open_start, t))
                open_start = None
        elif (kind == "enter" and val in (60, 61, 62)) or kind == "e49":
            if open_start is not None:
                spans.append((open_start, None))
                open_start = None
    if open_start is not None:
        spans.append((open_start, None))

    misses: list[str] = []
    n_a = n_b = 0
    for i, last in enumerate(plcws):
        nxt = plcws[i + 1] if i + 1 < len(plcws) else None
        due = last + PLCW_REPEAT_MS
        if nxt is not None and nxt <= due:
            continue
        slack = slack_between(seg, last, nxt if nxt is not None else last_t)
        inside = [(s, e) for s, e in spans if e is not None and s <= due <= e]
        if inside and due <= inside[0][1] - slack:
            kind, limit = "A", due + slack
        else:
            later = [t for t in enters if t >= due]
            if not later:
                continue          # the board never came back to S50: no deadline
            kind, limit = "B", later[0] + slack
        met = nxt is not None and nxt <= limit
        if not met and last_t < limit:
            continue              # the log ended before the deadline
        if kind == "A":
            n_a += 1
        else:
            n_b += 1
        if not met:
            misses.append(
                f"check {kind}: plcw tx at t={last} ms, due t={due} ms, next plcw "
                f"tx " + (f"at t={nxt} ms" if nxt is not None else "none")
                + f", limit t={limit} ms (slack {slack} ms)")
    return misses, n_a, n_b


def floor_check_board(role: str, log: BoardLog,
                      require_s50: bool = False) -> list[str]:
    """Failures of the PLCW floor check for one board (empty list: pass)."""
    out: list[str] = []
    if require_s50 and log.s50_enters == 0:
        out.append(f"{role}: no [SC] MAC enter S50 lines (SC trace off or session never entered S50)")
    if log.events_lost:
        out.append(f"{role}: MAC events lost x{log.events_lost}, so a missing "
                   f"plcw tx line cannot be told from a missing PLCW")
    if log.s50_enters and not log.plcw_lines:
        out.append(f"{role}: no plcw tx lines (the board reached S50)")
    for seg in log.segments:
        for miss in segment_floor_misses(seg)[0]:
            out.append(f"{role}: {miss}")
    return out


def segment_dwell_limits(seg: list) -> list[tuple[int, int, int]]:
    """(t, dwell ms, limit ms) for each dwell line of one segment. limit = sd + slack
    + 10 ms, sd from the same line, slack from the nearest preceding CFG: line, the
    largest since the last plcw tx (plan 6e, 6.2)."""
    out = []
    last_plcw = -1
    for kind, t, val in seg:
        if kind == "plcw":
            last_plcw = t
        elif kind == "dwell":
            dwell, sd = val
            out.append((t, dwell, sd + slack_between(seg, last_plcw, t) + DWELL_TICK_MS))
    return out


def dwell_check_board(role: str, log: BoardLog,
                      require_s50: bool = False) -> list[str]:
    """Failures of the S50 dwell check for one board: only the upper bound. Each
    over-limit dwell gives one detail in the fixed text (plan 6e)."""
    out: list[str] = []
    if require_s50 and log.s50_enters == 0:
        out.append(f"{role}: no [SC] MAC enter S50 lines (SC trace off or session never entered S50)")
    if log.s50_enters and not log.dwell_lines:
        out.append(f"{role}: no s50 dwell lines (the board reached S50)")
    for t in log.dwell_no_sd:
        out.append(f"{role}: s50 dwell line without sd"
                   + (f" at t={t} ms" if t is not None else ""))
    for seg in log.segments:
        for _t, dwell, limit in segment_dwell_limits(seg):
            if dwell > limit:
                out.append(DWELL_FAIL_TEXT.format(n=dwell, m=limit))
    return out


def reboot_check_board(role: str, log: BoardLog) -> list[str]:
    """Failures of the reboot check for one board: one per unplanned reboot."""
    return [f"{role} rebooted mid-run at t={t}" for t in log.unplanned]


def _stamps_in(line: str) -> list[tuple[int, float]]:
    return [(m.start(), int(m.group(1)) * 3600 + int(m.group(2)) * 60
             + int(m.group(3)) + int(m.group(4)) / 1000.0)
            for m in _STAMP_RE.finditer(line)]


def boot_nav_rate_hz(texts: list[str]) -> int:
    """Parse the boot preset nav rate (Hz) before the first hop, else BOOT_NAV_RATE_HZ."""
    saw_pkts = False
    for text in texts:
        for line in text.splitlines():
            if saw_pkts and ("COMM_CHANGE" in line or "NAV_PRESET" in line):
                return BOOT_NAV_RATE_HZ
            m = _BOOT_NAV_CFG_RE.search(line) or _BOOT_NAV_RADIO_RE.search(line)
            if m and int(m.group(1)) > 0:
                return int(m.group(1))
            if DASH_PKTS_RE.search(line):
                saw_pkts = True
    return BOOT_NAV_RATE_HZ


def station_pkts_lines(texts: list[str]) -> tuple[list[tuple[float, int]], list]:
    """The active pre-hop steady-state station Pkts lines as (host time in s, Pkts),
    and the first host stamp of each file (None when it has none). Stops appending
    once the first COMM_CHANGE/NAV_PRESET hop begins, and when dashboard MAC lines
    are present keeps only active session (MAC A/) frames."""
    raw: list[tuple[float, int, str | None]] = []
    firsts: list = []
    cur = None
    day = 0.0
    prev_raw = None
    hop_started = False
    pending: tuple[float, int] | None = None
    for file_idx, text in enumerate(texts):
        first = None
        for line in text.splitlines():
            stamps = []
            for pos, secs in _stamps_in(line):
                if prev_raw is not None and secs < prev_raw - 6 * 3600:
                    day += 86400.0
                prev_raw = secs
                stamps.append((pos, secs + day))
            if stamps and first is None:
                first = stamps[0][1]
            if file_idx == 0 and not hop_started:
                if (raw or pending is not None) and ("COMM_CHANGE" in line or "NAV_PRESET" in line):
                    if pending is not None:
                        raw.append((pending[0], pending[1], None))
                        pending = None
                    hop_started = True
                else:
                    m = DASH_PKTS_RE.search(line)
                    if m:
                        before = [s for pos, s in stamps if pos <= m.start()]
                        at = before[-1] if before else cur
                        if at is not None:
                            if pending is not None:
                                raw.append((pending[0], pending[1], None))
                            pending = (at, int(m.group(1)))
                    elif pending is not None:
                        mm = _DASH_MAC_MODE_RE.search(line)
                        if mm:
                            raw.append((pending[0], pending[1], mm.group(1)))
                            pending = None
            if stamps:
                cur = stamps[-1][1]
        if file_idx == 0 and pending is not None:
            raw.append((pending[0], pending[1], None))
            pending = None
        firsts.append(first)
    if any(mode is not None for _, _, mode in raw):
        pkts = [(t, c) for t, c, mode in raw if mode == "A"]
    else:
        pkts = [(t, c) for t, c, _ in raw]
    return pkts, firsts


def pad_rate_verdict(texts: list[str]) -> tuple[bool, str]:
    """Pre-hop steady-state pad rate on the boot preset (between the first and
    last Pkts line before the first COMM_CHANGE hop), checked against fractions
    of the parsed boot nav_rate_hz."""
    pkts, firsts = station_pkts_lines(texts)
    if not pkts:
        return False, "no Pkts lines in the station log"
    t0, c0 = pkts[0]
    t1, c1 = pkts[-1]
    span = t1 - t0
    guard_end = max(t1, t0 + PAD_MIN_WINDOW_S)
    for i, first in enumerate(firsts[1:], start=1):
        if first is not None and t0 <= first <= guard_end:
            return False, (f"station reboot step inside the steady-state window "
                           f"(file {i} starts {first - t0:.1f} s after the "
                           f"first Pkts line)")
    if span < PAD_MIN_WINDOW_S:
        return False, (f"pre-hop steady-state window too short "
                       f"({span:.1f} s < {PAD_MIN_WINDOW_S:.0f} s)")
    if c1 < c0 or t1 <= t0:
        return False, f"Pkts went from {c0} to {c1} over the window"
    nav_hz = boot_nav_rate_hz(texts)
    lo = nav_hz * PAD_RATE_MIN_FRAC
    hi = nav_hz * PAD_RATE_MAX_FRAC
    rate = (c1 - c0) / span
    detail = (f"{rate:.3f}/s ({c1 - c0} Pkts in {span:.3f} s; "
              f"nav={nav_hz}Hz band {lo:.3f} to {hi:.3f}/s)")
    return lo <= rate <= hi, detail


def uncounted_results(veh_texts: list[str], stn_texts: list[str],
                      require_s50: bool = False) -> list[tuple[str, bool, str]]:
    """The uncounted checks as (name, ok, detail). A check with more than one
    failure gives one FAIL entry per failure, so each prints on its own line. ok
    None is a reboot note (a second banner) printed next to a reboot FAIL."""
    veh = parse_board_log(veh_texts)
    stn = parse_board_log(stn_texts)
    boards = (("vehicle", veh), ("station", stn))
    floor = [f for r, lg in boards for f in floor_check_board(r, lg, require_s50=require_s50)]
    dwell = [f for r, lg in boards for f in dwell_check_board(r, lg, require_s50=require_s50)]
    reboot = [f for r, lg in boards for f in reboot_check_board(r, lg)]
    judged = {r: [sum(x) for x in zip(*[segment_floor_misses(sg)[1:] for sg in lg.segments])]
              for r, lg in boards}
    res: list[tuple[str, bool, str]] = []
    if floor:
        res += [("plcw floor", False, f) for f in floor]
    else:
        res.append(("plcw floor", True,
                    f"vehicle {veh.plcw_lines} plcw tx lines, station {stn.plcw_lines}; "
                    f"deadlines judged (A, B): vehicle {judged['vehicle'] or [0, 0]}, "
                    f"station {judged['station'] or [0, 0]}"))
    if dwell:
        res += [("s50 dwell", False, d) for d in dwell]
    else:
        def most(lg: BoardLog) -> str:
            rows = [(d, lim) for sg in lg.segments for _t, d, lim in segment_dwell_limits(sg)]
            if not rows:
                return "none"
            d, lim = max(rows, key=lambda r: r[0] - r[1])
            return f"closest {d} ms of limit {lim} ms"
        res.append(("s50 dwell", True,
                    f"vehicle {veh.dwell_lines} dwell lines ({most(veh)}), station "
                    f"{stn.dwell_lines} ({most(stn)}); limit sd + slack + {DWELL_TICK_MS} ms"))
    pad_ok, pad_detail = pad_rate_verdict(stn_texts)
    res.append(("pad rate", pad_ok, pad_detail))
    notes = [f"{r}: {n}" for r, lg in boards for n in lg.notes]
    if reboot:
        res += [("reboot", False, r) for r in reboot]
        res += [("reboot", None, n) for n in notes]   # printed as a note, not a result
    else:
        res.append(("reboot", True, "no unplanned reboot"
                    + (f"; notes: {'; '.join(notes)}" if notes else "")))
    return res


def _read_log(path: str) -> str:
    with open(path, encoding="utf-8", errors="replace") as fh:
        return fh.read()


def bench_uncounted_results(bench) -> list[tuple[str, bool, str]]:
    """Read the serial log files of a live run (base file plus each .rebootN.txt per
    board) and run the three checks. No files (a stand-in bench): no checks."""
    veh_path = getattr(bench.veh, "path", None)
    stn_path = getattr(bench.stn, "path", None)
    if not isinstance(veh_path, str) or not isinstance(stn_path, str):
        return []
    try:
        veh = [_read_log(p) for p in board_log_files(veh_path)]
        stn = [_read_log(p) for p in board_log_files(stn_path)]
    except OSError as exc:
        return [(n, False, f"cannot read the serial log files: {exc}")
                for n in ("plcw floor", "s50 dwell", "pad rate", "reboot")]
    return uncounted_results(veh, stn, require_s50=True)


def finish_run(bench, code: int, results=None) -> int:
    """finish() for the two normal ends of a run, plus the uncounted checks. When
    the counted steps passed and only an uncounted check failed, print its FAIL
    line and return 1 without finish(), which would print RESULT: 12/12 FAIL. The
    record is written only on return code 0, so none is written."""
    counted_ok = (code == 0 and bool(bench.steps)
                  and all(s.ok for s in bench.steps))
    if not counted_ok:
        return finish(bench, code)
    if results is None:
        results = bench_uncounted_results(bench)
    for name, ok, detail in results:
        word = "note" if ok is None else ("PASS" if ok else "FAIL")
        print(f"{name} check: {word}. {detail}", flush=True)
    if any(ok is False for _n, ok, _d in results):
        return 1
    return finish(bench, 0)


def finish(bench: Bench, code: int) -> int:
    passed = sum(1 for s in bench.steps if s.ok)
    total = len(bench.steps)
    # Hidden transit names still count; they are real steps.
    if any(s.ok is False for s in bench.steps) and code == 0:
        code = 1
    if code == 0 and total > 0 and passed == total:
        print(f"RESULT: {passed}/{total} PASS", flush=True)
        return 0
    print(f"RESULT: {passed}/{total} FAIL", flush=True)
    for s in bench.steps:
        if s.ok is False:
            print(f"  failed {s.name}: {s.detail}", flush=True)
    return code if code != 0 else 1

