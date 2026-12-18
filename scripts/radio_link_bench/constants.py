#!/usr/bin/env python3
"""Constants, regexes, and dataclasses for radio_link_bench."""
from __future__ import annotations

import os
import re
import sys
from dataclasses import dataclass, field

_SCRIPTS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _p in (_SCRIPTS_DIR, os.path.join(_SCRIPTS_DIR, "ci")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import _rc_test_common as rct  # noqa: E402
import bench_record  # noqa: E402
import board_config  # noqa: E402

# TinyUSB CDC identity: one definition, in scripts/_rc_test_common.py.
ROCKETCHIP_USB_VID = rct.ROCKETCHIP_USB_VID
ROCKETCHIP_USB_PID = rct.ROCKETCHIP_USB_PID

FORBIDDEN_KEYS = frozenset(b"bBkK")
STATION_FORBIDDEN_KEYS = FORBIDDEN_KEYS | frozenset(b"X")

# Desk radio power. Source: SESSION_CHECKLIST 6a item 2 (desk radio power
# stays at 2 dBm on both boards); the firmware default is the same
# (kDefaultRocketRadioConfig).
DESK_POWER_DBM = 2

# Forced TX timeout. The latch fires on the next TX start (ao_radio.cpp
# radio_start_tx). With the link up, a TX start happens at least once per
# nav period. The window is a number of nav periods, with a floor. It is
# harness patience, not a link limit.
FORCED_TX_ALLOWANCE_PERIODS = 10
FORCED_TX_MIN_S = 2.0
# Listen time for "packets keep rising". Same value the round-trip step used
# before this script had a forced-timeout step.
OBSERVE_S = 4.0

# Must match include/rocketchip/radio_config_table.h (do not reorder).
# idx 1 (125/10 SF7) is chip-legal leftover: nav PLTU ToA does not fit 10 Hz.
# Tuple format: (bw_khz, nav_rate_hz, sf).
CATALOG: tuple[tuple[int, int, int], ...] = (
    (125, 5, 7),
    (125, 10, 7),
    (250, 10, 7),
    (500, 10, 7),
    (125, 2, 7),
    (250, 5, 7),
    (500, 10, 8),
    (500, 5, 9),
)
SKIP_FIT = frozenset({(125, 10, 7)})
DEFAULT_PRESET = (250, 10, 7)
TARGET_HOP = (500, 10, 7)

_ANSI_RE = re.compile(
    rb"\x1b\[[?0-9;]*[A-Za-z]|\x1b\].*?(?:\x07|\x1b\\)|\x1b[()][0-9A-Za-z]"
)

# CLI t LINK line. Copied from soak_two_board.py / baseline_lora.py.
LINK_RE = re.compile(
    r"\bLINK delivered=(\d+) missing=(\d+) crc_fail=(\d+) "
    r"copp_rtx=(\d+) air_ms=(\d+) air_bytes=(\d+) copp_sync_loss=(\d+)"
    r"(?: plcw_tx=(\d+))?"
)
LINK_KEYS = ("delivered", "missing", "crc_fail", "copp_rtx", "air_ms",
             "air_bytes", "copp_sync_loss", "plcw_tx")
FEI_RE = re.compile(
    r"\bFEI:\s+raw=(-?\d+)\s+err=(-?\d+)Hz\s+\(([+-]?\d+\.\d+)ppm\)"
)
LINK_EXT_RE = re.compile(
    r"\bLINK_EXT asm_miss=(\d+) rx_win_miss=(\d+) turn_n=(\d+) "
    r"turn_last_us=(\d+) turn_max_us=(\d+) turn_avg_us=(\d+)"
)
LINK_EXT_KEYS = ("asm_miss", "rx_win_miss", "turn_n", "turn_last_us",
                 "turn_max_us", "turn_avg_us")
# R-63 item 8 firmware lines (byte_pump events printed by ao_telemetry.cpp).
# t is firmware ms. The dwell line is printed on every exit from S50.
S50_DWELL_RE = re.compile(r"\[SC\] s50 dwell=(\d+) sd=(\d+) t=(\d+) y=(\d)")
# Any dwell line, with or without sd: a line that is not S50_DWELL_RE fails the dwell check.
S50_DWELL_ANY_RE = re.compile(r"\[SC\] s50 dwell=(\d+)")
# Any firmware t= on a board [SC] line: the reboot check compares these within one file.
SC_T_RE = re.compile(r"\[SC\][^\n]*?\bt=(\d+)")
PLCW_TX_RE = re.compile(r"\[SC\] plcw tx t=(\d+)")
MAC_ENTER_RE = re.compile(r"\[SC\] MAC enter S(\d+) t=(\d+)")
MAC_E49_RE = re.compile(r"\[SC\] MAC E49 S51 t=(\d+)")
MAC_LOST_RE = re.compile(r"\[SC\] MAC events lost")
# Station CLI t (cmd_radio_status, kRadioModeRx): "    last=N.Ds ago".
# Firmware prints tenths of a second: (gap/1000) and ((gap%1000)/100).
# Responder S2 evidence in the vehicle serial stream (carrier-drop). The PA4
# line goes with the move to S2 (ao_telemetry.cpp starcom_back_to_hail); a
# COP-P line prints the state as MAC <mode>/s<n>. /s20 and the like do not
# match.
S2_LOG_RE = re.compile(r"\[SC\] token pass limit, back to hail|\bMAC [ILTA]/s2\b")



LAST_RX_AGE_RE = re.compile(r"\blast(?:=|:\s+)(\d+)\.(\d+)s(?:\s+ago)?", re.I)
# Station last-RX must be strictly under this many seconds. The slowest
# catalog nav is 2 Hz (500 ms). The 2026-12-05 W2b station log at 10 Hz
# showed last=0.0s and last=0.2s between polls. 3.0 s is six 2 Hz periods:
# enough slack for a missed packet, tight enough that a stale last-RX fails.
# When rx_count is 0 the firmware still prints last=0.0s, so readiness also
# needs a positive RX packet count. LINK delivered is cumulative since boot
# and is not enough by itself.
# Last-RX must be strictly under this many seconds (six periods at the
# slowest catalog nav of 2 Hz). Used on both ends.
RX_FRESH_S = 3.0
STATION_RX_FRESH_S = RX_FRESH_S  # alias
# Vehicle CLI t polls RX packet counts in steps across a window longer than one
# ~2.0-2.33 s half-duplex station E49 cycle so samples do not false-fail (R-46).
VEHICLE_RX_POLL_STEP_S = 1.0
VEHICLE_RX_MAX_WAIT_S = 3.2
CFG_RE = re.compile(
    r"CFG:\s*BW=(\d+)\s+SF=(\d+)\s+CR=(\d+)\s+nav=(\d+)Hz\s+pwr=(\d+)dBm",
    re.I,
)
HOP_ACCEPT_RE = re.compile(
    r"NAV_PRESET COMM_CHANGE BW(\d+)\s+(\d+)Hz SF(\d+)\s+\(idx\s+(\d+)",
    re.I,
)
TX_SENT_RE = re.compile(r"TX:\s+(\d+)\s+sent", re.I)
TX_FAIL_RE = re.compile(r"TX:\s+\d+\s+sent\s+(\d+)\s+fail", re.I)
RX_PKTS_RE = re.compile(r"RX:\s+(\d+)\s+pkts", re.I)
DASH_PKTS_RE = re.compile(r"Pkts:\s+(\d+)", re.I)
# Vehicle validates pad-D DISARM via command_handler_validate (C-M4).
# On the bench the vehicle is IDLE, so DISARM returns sequenced kDenied
# ("[CMD] DENIED (seq=N)"); both ACK'd and DENIED prove sequenced delivery.
ACK_CMD_RE = re.compile(r"\[CMD\]\s+(?:ACK'd|DENIED)\s+\(seq=(\d+)\)", re.I)
# The station refuses a new command while its sender still has one pending.
SKIP_SUBMIT_RE = re.compile(r"\[CMD\]\s+skip submit", re.I)
# The screen row "CMD: ARM/DISARM ACK <n>ms" is NOT ACK evidence: the station
# holds it for about 3 s and redraws it, so it can show an older ACK (R-60).
ID_FLIGHT_RE = re.compile(r"\bID:\s+flight-([0-9a-f]{7,40})\b", re.I)
BANNER_RE = re.compile(r"RocketChip\s+(\S+)\s+(\S+)-(\S+)")
UPTIME_RE = re.compile(r"Uptime:\s+(\d+)s", re.I)
# CLI t: "PA: 2 dBm (reg)" from the radio registers (rc_os_commands.cpp),
# or "PA: unread" / "PA: unverified" (rfm95w_decode_tx_power_dbm).
PA_RE = re.compile(r"\bPA:\s+(-?\d+)\s*dBm\s*\(reg\)", re.I)
PA_BAD_RE = re.compile(r"\bPA:\s+(unread|unverified)\b", re.I)
PROMPT_RE = re.compile(r"\[(main|cal|flight|debug|settings|clock|gps)\]")
TX_ARMED_LINE = "RADIO: TX timeout armed"
TX_FIRED_LINE = "RADIO: TX timeout fired"
RELAY_COUNT_RE = re.compile(r"\brelayed=(\d+)")
RELAY_TX_DONE_RE = re.compile(r"\btx_done=(\d+)(?!\.)")
RELAY_TX_FAIL_RE = re.compile(r"\btx_start_fail=(\d+)")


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
# Current firmware prints "sync" when fop.plcw_heard && fop.state == s1_active
# && mac_mode == active; legacy pre-sync-fix images print "lock" (kept for bisect).
# Counters: N(R)/V(S) are FOP, V(R) is FARM (211.0 §7). MAC mode I L T A
# (inactive, connecting-L, connecting-T, active) and the MAC S-number.
# The dashboard form ("COP-P sync"/"COP-P lock", no colon) is not matched here.
COPP_RE = re.compile(
    r"COP-P:\s+(sync|lock|waiting peer PLCW)\s+N\(R\)=(\d+)\s+V\(S\)=(\d+)\s+"
    r"V\(R\)=(\d+)\s+MAC\s+([ILTA])/s(\d+)"
)
# Receive counts of the contact a retune ended (ao_telemetry.cpp,
# AO_Telemetry_on_radio_phy_applied). One line on each board for each PHY
# apply. The chip counters reset in Sleep, so the line is the only record.
CONTACT_RE = re.compile(r"\[SC\] contact rx hdr=(\d+) pkt=(\d+)")
# W2b (d) firmware line (ao_radio.cpp, ROCKETCHIP_DEV_MODE images only; the
# format is post_tx_lock_format in src/active_objects/radio_post_tx_lock.h):
#   RADIO: post-TX lock polls=N false=N carrier=N lock=N hdr=N last_dt=N
# Cumulative counts of the first receiver poll after our own TxDone (within
# 50 ms). false = polls with any evidence; carrier, lock, hdr = per-flag
# counts (RegModemStat bit 0, bit 1, RegIrqFlags ValidHeader). Printed on
# each false hit and on every 16th checked poll.
POST_TX_RE = re.compile(
    r"RADIO: post-TX lock polls=(\d+) false=(\d+) carrier=(\d+) lock=(\d+) "
    r"hdr=(\d+) last_dt=(\d+)"
)

# Uplink counters. Only a pad D (DISARM) moves the station V(S) and the
# vehicle V(R): one accepted frame each (bench logs, 2026-11-28 and 12-04).
# The reboot check sends one DISARM after the reboot, so a counter that was
# carried over moves forward by one. SEQ_FORWARD_MAX leaves room for a few
# extra frames. A session restart puts the counter back to 0, so after the one
# DISARM it is a small number. Before the reboot it shows REBOOT_DISARMS or
# more (the baseline DISARMs), so a restart does not land one to
# SEQ_FORWARD_MAX above it: it reads as a restart, not a carry-over.
SEQ_MOD = 256
SEQ_FORWARD_MAX = 8

# Opt-in checks (--checks). Canonical order for "all": the checks that do not
# reboot a board first.
CHECK_ORDER = ("station-tx-timeout", "false-lock", "sweep", "carrier-drop",
               "reboot-one-end")
DEFAULT_RUNTIME_S = 120.0
CHECKS_RUNTIME_S = 1200.0
SWEEP_HOPS = 20
SWEEP_DWELL_MS = 3000
FALSE_LOCK_WINDOW_S = 30.0
RELINK_S = 60.0
REBOOT_DISARMS = 3


STATION_PAD_MARK = "=== RocketChip Ground Station ==="


# Expected "Hardware: P/T OK" totals on the connect banner (today's desk:
# vehicle Feather with IMU and baro 13, Fruit Jam station 11).
EXPECTED_HW_TOTAL = {"vehicle": 13, "station": 11}
HW_COUNT_RE = re.compile(r"Hardware:\s+(\d+)/(\d+)\s+OK", re.I)


# A short hardware count gets one more warm MCU reset (the user, 2026-12-08), so
# a report shows whether warm resets were tried to exhaustion before anyone asks
# for a USB replug. The run still stops (exit 2): a run that needed the extra
# reset is never a clean first run. pre_push_gate.py reads these marks.
SECOND_RESET_RECOVERED = "recovered after 2nd warm reset, not a clean run"
SECOND_RESET_STILL_SHORT = "still short after 2nd warm reset"
SECOND_RESET_NOT_TRIED = "2nd warm reset not tried"
SECOND_RESET_BANNER_WAIT_S = 10.0


# ----------------------------------------------------------------------
# W2b parsers and pass rules. Pure: they read text and numbers and open no
# port, so run_self_check tests them (with bad input as well as good).
# ----------------------------------------------------------------------
@dataclass
class CoppState:
    """One CLI COP-P line (vehicle t or station debug s)."""
    heard: bool  # peer PLCW heard this session (firmware prints "lock")
    nr: int
    vs: int
    vr: int
    mode: str   # I, L, T or A
    state: int  # MAC state number (2 = S2, Waiting for Hail)



@dataclass
class PostTx:
    polls: int
    false_n: int
    carrier: int
    lock: int
    hdr: int
    last_dt: int



@dataclass
class BoardPick:
    port: str
    serial: str | None
    how: str



@dataclass
class Step:
    name: str
    ok: bool | None = None
    detail: str = ""
    # Station RSSI and SNR seen during this check ('-62 dBm / 10 dB'), or None.
    rf: str | None = None


# ---------------------------------------------------------------------------
# R-63 item 8: checks that are not counted STEPs (PLCW floor, S50 dwell, pad rate).
# They read the serial log files after step 12 and do not change the 12-step
# count, the record file or the gate. The rules are in the R-63 plan, 6.2, 6.3
# and 6.5. Every function that takes log text is pure, so --self-check tests it.
# ---------------------------------------------------------------------------

# PLCW_Repeat_Interval is the vehicle Send_Duration on both ends (flight_mac_mib).
PLCW_REPEAT_MS = 1700
# S50 dwell limit (plan 6e, 6.2): sd + slack + one 10 ms tick. sd is the session
# send_duration printed on each dwell line, so no Send_Duration constant here.
DWELL_TICK_MS = 10
DWELL_FAIL_TEXT = ("S50 dwell {n} ms over limit {m} ms; a MAC-queue frame "
                   "(SET V(R), RNMD) is a legal cause, check the log")
# Nav-PLTU airtime per bandwidth/SF in whole ms (CR 4/5, 69 octets).
NAV_AIRTIME_MS = {125: 129, 250: 65, 500: 33}
NAV_AIRTIME_MS_SF = {
    (125, 7): 129,
    (250, 7): 65,
    (500, 7): 33,
    (500, 8): 57,
    (500, 9): 103,
}
BOOT_PRESET_BW = 250
# Steady-state pre-hop pad rate: fraction of the boot preset's nav_rate_hz
# (parsed from the station log's CFG/Radio line before the first hop, so future
# hop-speed changes and FSK/LoRa rate changes do not break the check).
BOOT_NAV_RATE_HZ = 10
PAD_RATE_MIN_FRAC = 0.80
PAD_RATE_MAX_FRAC = 1.05
PAD_MIN_WINDOW_S = 10.0
_BOOT_NAV_CFG_RE = re.compile(r"CFG:[^\n]*\bnav=(\d+)Hz")
_BOOT_NAV_RADIO_RE = re.compile(r"Radio:\s+BW\d+\s+(\d+)Hz")
_DASH_MAC_MODE_RE = re.compile(r"\bMAC\s+([A-Z])/")

_STAMP_RE = re.compile(r"\[(\d\d):(\d\d):(\d\d)\.(\d\d\d)\]")
_REBOOT_SUFFIX_RE = re.compile(r"((?:\.reboot\d+)+)\.txt$")



@dataclass
class BoardLog:
    """One board's serial log, cut at each reboot. segments: lists of
    (kind, t, value) in log order; kind is cfg (value = BW kHz; t is the last
    firmware t seen before it), enter (value = state), e49, dwell (value =
    (dwell ms, sd ms)) or plcw. The other fields count over the whole run."""
    segments: list = field(default_factory=list)
    s50_enters: int = 0
    plcw_lines: int = 0
    dwell_lines: int = 0
    dwell_no_sd: list = field(default_factory=list)   # t of each dwell line without sd
    events_lost: int = 0
    unplanned: list = field(default_factory=list)     # t of each unplanned reboot
    notes: list = field(default_factory=list)          # reboot check notes
    dwells: list = field(default_factory=list)         # (t, dwell_ms, sd_ms)

