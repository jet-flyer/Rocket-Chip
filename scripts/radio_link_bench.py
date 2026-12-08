#!/usr/bin/env python3
"""Two-board radio-link bench (SESSION_CHECKLIST 6a).

Before a radio push, this script checks the link between the vehicle board
and the station board. The pre-push gate runs it when a push changes a
[radio] path (scripts/ci/pre_push_gate.py):

    python scripts/radio_link_bench.py --commit <sha>

The gate also passes --vehicle-serial and --station-serial: the USB serials
the role benches used, so this script tests the same two boards.

MCU reset (--mcu-reset, the gate always passes it): before step 1 the
script resets the MCU of BOTH boards itself with
``picotool reboot -f --ser <serial>`` and checks each reset the way
scripts/warm_reboot_audit.py does (the port leaves the bus and comes back,
and the banner "Uptime: Ns" shows a new boot). So the link counters start
at zero, and the operator sends no CLI key for it (never b, never k). This
resets only the RP2350: the sensors and the radio stay powered. It is not
an SWD probe reset and not a power cycle. A reset that cannot be verified
is exit 2. The reset is not a STEP, so a full run is still 12 steps.

PASS record (--record-key KEY --record-base FILE, given by the gate for the
tip of a push only): after a full 12/12 PASS (no --include-125), the script
writes the rc-bench note on KEY itself (scripts/ci/bench_record.py): the
gate's base lines from FILE, then "radio-link: 12/12 PASS" and the
reset line. Any other result writes nothing. No commit message and no
person writes this record.

Record lines from this script (rev 3, PRELIMINARY: under testing until the
pre-FSK plan item 3 pushes are done and Nathan marks them active):

- image_check_radio: before any 12/12 or --checks step, the flight-<hash>
  of BOTH boards (connect banner, or CLI t "ID: flight-<hash>") is checked
  against the expected build. Default: the worktree HEAD short SHA. The
  gate passes --vehicle-image and --station-image; --expect-image VEH=..,STA=..
  overrides either. A mismatch or an unreadable banner is a setup fault:
  hard FAIL, exit 2, naming the board, the expected hash and the actual
  hash. The check is not a counted STEP, so a full run is still 12 steps.
  Standalone runs, including --checks, do this check by default. After a
  fresh flash, the pre-push gate banner-verifies the boards and passes
  --image-verified-by-flash (vehicle, station, or both) so this script
  skips its own read for those boards.
- station_rssi_snr: the last station dashboard status line
  ("RSSI: -62 dBm  SNR: 10 dB") seen in the station serial log during each
  check. "none" means no status line came during that check.
- vehicle_rssi_snr: not measured. The vehicle prints no RSSI or SNR to the
  bench. This needs a firmware or bench script change.
The supply voltage is not measured; the gate writes that line.

The gate runs the copy of this file in its own checkout. It does not need
the file in the pushed commit.

Steps. Each step prints "STEP <name>: PASS|FAIL". The last line is
"RESULT: n/m PASS" or "RESULT: n/m FAIL".

1. open-ports. Find both boards, check the USB serials, open the ports.
2. power-2dBm. CLI t on both boards: "PA: 2 dBm (reg)" (the radio
   register readback) and "pwr=2dBm" in the CFG line. Any other value,
   "PA: unread" or "PA: unverified" fails. This is the desk rule of
   SESSION_CHECKLIST 6a item 2.
3. link-up. Station packets rise or COP-P lock; vehicle TX rises.
4. round-trip. Telemetry rises, then a pad D (DISARM) gets an uplink ACK.
5. forced-tx-timeout. Vehicle debug menu: q, o, z. Both log lines
   "RADIO: TX timeout armed" and "RADIO: TX timeout fired" must appear.
   Then the link must still run: vehicle TX rises, the TX fail count does
   not rise, station packets rise, and COP-P lock stays if it was there.
   Vehicle only. The station o command (W2b firmware) is used by the opt-in
   station-tx-timeout check below.
6. hop-500/10, then hop-back-250/10. One NAV_PRESET hop (COMM_CHANGE)
   from 250/10 to 500/10, and the hops back to 250/10.
7. power-2dBm-after-hop. Same check as step 2, after the hops.

The script records the LINK counters (delivered, missing, crc_fail, ...)
of both boards in its output. It does not use them as pass limits.

Opt-in W2b checks (--checks, after the 12 default steps, only when all of them
passed; plan step W2b in docs/plans/ITEMS_3_4_RADIO_STATES_AND_BYTE_PUMP_PLAN_
2026-11-28.md). The gate does not pass --checks, a run with them never writes
the 12/12 record, and the default deadline becomes 1200 s. Each check ends in
a pass rule that a dead or broken link cannot meet (the link up now on
both ends before the check, rising counters, an ACK'd DISARM). "Link up
now" on each end is: peer PLCW heard this session, MAC mode active, and
last-RX age under RX_FRESH_S. The firmware word "lock" on the COP-P line
is only that latch (fop.plcw_heard), not a live book state; a bad PLCW
leaves it set. Vehicle CLI t prints the COP-P line but no last-RX age, so
freshness is taken from two t samples whose RX packet count rises.
Station last-RX and COP-P come from debug q then s (cli_print_station_status;
"Last:  N.Ds ago"), not from station t (no COP-P line). They need
the W2b firmware image on both boards (ROCKETCHIP_DEV_MODE):

- station-tx-timeout (e). Station debug q, o (armed line), a pad D to start a
  TX, "RADIO: TX timeout fired" in the STATION log. Then a second D is ACK'd
  and vehicle TX, station Pkts and peer PLCW heard / MAC active still run.
- false-lock (d). Passive window (--false-lock-window). Reads the cumulative
  "RADIO: post-TX lock polls=.. false=.." lines of both boards (first
  receiver poll after our own TxDone). Passes on a valid measurement: link
  active at both ends of the window, and each board's poll count moved. The
  false-lock count (and P08/P09, the RegModemStat bit 0 and 1 rates) is
  printed and limits nothing unless --max-false-locks is given.
- sweep (b). n presses over the next --sweep-hops presets from 250/10 (20),
  or --sweep BW/NAV:MS,.... Each hop is a recorded step with the hop
  lines on both ends. Then: contact lines ("[SC] contact rx hdr= pkt=", the
  receive counts before each retune) on each board for each hop, both CFG at
  the last preset, link up now (peer PLCW heard, MAC active, fresh
  last-RX), an ACK'd DISARM. Counter carry-over: 3 ACK'd DISARMs before the
  first hop set a baseline; after the last hop's DISARM the station V(S) and
  the vehicle V(R) must have moved forward by 1 to 8 from that baseline, not
  back to 0, and must agree. Expected to FAIL while a hop restarts the session
  (W6 keeps the session across a hop).
- carrier-drop (c). The station is rebooted (off the air), the responder
  (vehicle) must reach S2, then the link must come back and a DISARM must be
  ACK'd. S2 is latched from anything the vehicle printed between the drop
  and the ACK: a CLI t COP-P line with MAC x/s2, or the firmware line
  "[SC] token pass limit, back to hail" (PA4 to S2). S2 can last well under
  one t poll, so a point sample alone missed it. The drop is as long as the
  reboot. A drop shorter than the responder's carrier-loss timer fails with
  "S2 not seen".
- reboot-one-end (a). After 3 ACK'd DISARMs, reboot ONE board (--reboot-ends,
  picotool, verified like --mcu-reset), then the link must relink, a DISARM
  must be ACK'd. Vehicle reboot: the station V(S) must have moved forward by
  1 to 8 (the station keeps its session). Station reboot: the new station
  starts at 0, the vehicle keeps V(R) until the station's FOP-P finds the
  mismatch (SE3, SE4) and sends SET V(R) (211.0-B-6 7.2.3.2, Duke 2026-12-08);
  the vehicle V(R) then goes to the station NN(R) (0). Pass means the counters
  agree after the resync and the DISARM is ACK'd (V(S) 1 and V(R) 1).

Exit codes: 0 all steps passed. 1 a step failed. 2 setup failed (board
not found, serial mismatch, no banner, bad boards.local.json).

Board choice, in this order: --vehicle-serial / --station-serial, then
scripts/ci/boards.local.json (or RC_BOARDS_CONFIG), then the
RC_VEHICLE_USB_SERIAL / RC_STATION_USB_SERIAL variables, then the banner
peek of scripts/_rc_test_common.py (the same fallback the role benches
use). --vehicle-port and --station-port force a port.

Does not flash. Does not attach OpenOCD. Does not send CLI keys b, B, k or
K (main/pad b is the find-me beacon; debug k is I2C quiesce+reboot; see
src/cli/cli_menus.h). Version is read from the connect banner
(cli_print_boot_summary) or from CLI t (``ID: flight-<hash>``), never via
debug b. The script never sends v: in the cal menu v is "save cal".

Serial open matches soak_two_board.py / baseline_lora.py: dsrdtr=False,
dtr=False, open, then dtr=True so TinyUSB CDC talks (FLASHING rule 5).

Station hop key sequence, from source, not guesswork:

- The ANSI pad (ao_rcos.cpp poll_dashboard_keys) accepts only x (menu),
  a (ARM) and D (DISARM). n does nothing on the pad.
- After lowercase x, station main s opens settings; settings n is
  "next radio preset" (ActionId::kCatalogNavNext).
- Do not send X after leaving the pad: station main X is DISARM
  (fold_case false).

Catalog (include/rocketchip/radio_config_table.h) and the boot default
(kDefaultRocketRadioConfig: 250 kHz, 10 Hz, SF7, CR 4/5, 2 dBm):

    n: 250/10 -> 500/10

n only advances. Hop-back to 250/10 therefore transits
500/10 -> 125/2 -> 250/5 -> 125/5 -> 250/10 (next_fit skips leftover
125/10, whose nav PLTU does not fit a 100 ms slot). Those 125 transits
are required for hop-back; --include-125 reports them as named steps.

Later list (not in this script): a hook to drop the vehicle COMM_CHANGE echo
(host test only today: test_starcom_comm_change.cpp Sim.drop_vehicle_echoes).

Wait budgets in this file are harness patience. A step fails when the
expected line does not arrive in time. No wait budget is a link-quality
limit. Pass and fail use counters that must rise, lock flags and named log
lines. They never use a rate or a loss limit.

Positive-control signals (HW_GATE_DISCIPLINE Rule 1), not "nothing failed":

- Link up: station Pkts increment and/or dashboard "COP-P lock"; vehicle
  CLI t "TX: N sent" increment and/or "COP-P: lock".
- Round trip: further station packet increment plus an uplink ACK
  (DISARM from the pad, capital D only; look for "[CMD] ACK'd" or
  "ACK <ms>"). QUERY_RADIO_CONFIG has no CLI key in cli_menus.h.
- Hop: station "NAV_PRESET COMM_CHANGE BW..", vehicle
  "[SC] COMM_CHANGE remote armed" and "remote apply", station
  "[SC] COMM_CHANGE ok", then CFG on both sides and link resume.
"""
from __future__ import annotations

import argparse
import datetime as dt
import os
import re
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field

import serial
import serial.tools.list_ports

_HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (_HERE, os.path.join(_HERE, "ci")):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import _rc_test_common as rct  # noqa: E402
import board_config  # noqa: E402
import bench_record  # noqa: E402

# TinyUSB CDC identity: one definition, in scripts/_rc_test_common.py.
ROCKETCHIP_USB_VID = rct.ROCKETCHIP_USB_VID
ROCKETCHIP_USB_PID = rct.ROCKETCHIP_USB_PID

FORBIDDEN_KEYS = frozenset(b"bBkK")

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
# idx 1 (125/10) is chip-legal leftover: nav PLTU ToA does not fit 10 Hz.
CATALOG: tuple[tuple[int, int], ...] = (
    (125, 5),
    (125, 10),
    (250, 10),
    (500, 10),
    (125, 2),
    (250, 5),
)
SKIP_FIT = frozenset({(125, 10)})
DEFAULT_PRESET = (250, 10)
TARGET_HOP = (500, 10)

_ANSI_RE = re.compile(
    rb"\x1b\[[?0-9;]*[A-Za-z]|\x1b\].*?(?:\x07|\x1b\\)|\x1b[()][0-9A-Za-z]"
)

# CLI t LINK line. Copied from soak_two_board.py / baseline_lora.py.
LINK_RE = re.compile(
    r"\bLINK delivered=(\d+) missing=(\d+) crc_fail=(\d+) "
    r"copp_rtx=(\d+) air_ms=(\d+) air_bytes=(\d+) copp_sync_loss=(\d+)"
)
LINK_KEYS = ("delivered", "missing", "crc_fail", "copp_rtx", "air_ms",
             "air_bytes", "copp_sync_loss")
# Station CLI t (cmd_radio_status, kRadioModeRx): "    last=N.Ds ago".
# Firmware prints tenths of a second: (gap/1000) and ((gap%1000)/100).
# Responder S2 evidence in the vehicle serial stream (carrier-drop). The PA4
# line goes with the move to S2 (ao_telemetry.cpp starcom_back_to_hail); a
# COP-P line prints the state as MAC <mode>/s<n>. /s20 and the like do not
# match.
S2_LOG_RE = re.compile(r"\[SC\] token pass limit, back to hail|\bMAC [ILTA]/s2\b")


def s2_in_stream(text: str) -> bool:
    """True if the vehicle printed S2 evidence anywhere in text."""
    return bool(S2_LOG_RE.search(text or ""))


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
ACK_CMD_RE = re.compile(r"\[CMD\]\s+ACK'd\s+\(seq=(\d+)\)", re.I)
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

# --- W2b opt-in checks (--checks) --------------------------------------
# CLI COP-P line (vehicle t, and station debug s / cli_print_station_status).
# The firmware prints "lock" for fop.plcw_heard: peer PLCW heard this session,
# a latch, not a live book state. Counters: N(R)/V(S) are FOP, V(R) is FARM
# (211.0 §7). MAC mode I L T A (inactive, connecting-L, connecting-T, active)
# and the MAC S-number. The dashboard form ("COP-P lock", no colon) is not
# matched by this regex.
COPP_RE = re.compile(
    r"COP-P:\s+(lock|waiting peer PLCW)\s+N\(R\)=(\d+)\s+V\(S\)=(\d+)\s+"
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
def catalog_index(bw: int, nav: int) -> int | None:
    for i, row in enumerate(CATALOG):
        if row == (bw, nav):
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


def hop_path(start: tuple[int, int], dest: tuple[int, int]) -> list[tuple[int, int]]:
    """Forward n path from start to dest, exclusive of start, inclusive of dest."""
    si = catalog_index(*start)
    di = catalog_index(*dest)
    if si is None or di is None:
        raise ValueError(f"preset not in catalog: {start} -> {dest}")
    out: list[tuple[int, int]] = []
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


def last_hop_accept(text: str) -> tuple[int, int, int] | None:
    """Last NAV_PRESET COMM_CHANGE accept: (bw, nav, idx) or None."""
    hits = list(HOP_ACCEPT_RE.finditer(text))
    if not hits:
        return None
    m = hits[-1]
    return int(m.group(1)), int(m.group(2)), int(m.group(4))


def has_copp_lock(text: str) -> bool:
    # Dashboard phrase "COP-P lock" (no colon) is printed only when peer
    # PLCW heard, MAC active and RF live. CLI "COP-P: lock" is the heard
    # latch only. This helper is for the 12/12 observe window, which reads
    # those printed phrases as they appear.
    return bool(re.search(r"COP-P:?\s+lock", text, re.I))


STATION_PAD_MARK = "=== RocketChip Ground Station ==="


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


# Expected "Hardware: P/T OK" totals on the connect banner (today's desk:
# vehicle Feather with IMU and baro 13, Fruit Jam station 11).
EXPECTED_HW_TOTAL = {"vehicle": 13, "station": 11}
HW_COUNT_RE = re.compile(r"Hardware:\s+(\d+)/(\d+)\s+OK", re.I)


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


# A short hardware count gets one more warm MCU reset (the user, 2026-12-08), so
# a report shows whether warm resets were tried to exhaustion before anyone asks
# for a USB replug. The run still stops (exit 2): a run that needed the extra
# reset is never a clean first run. pre_push_gate.py reads these marks.
SECOND_RESET_RECOVERED = "recovered after 2nd warm reset, not a clean run"
SECOND_RESET_STILL_SHORT = "still short after 2nd warm reset"
SECOND_RESET_NOT_TRIED = "2nd warm reset not tried"
SECOND_RESET_BANNER_WAIT_S = 10.0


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


def parse_hop_pair(text: str) -> tuple[tuple[int, int], int]:
    """'500/10:3000' -> ((500, 10), 3000): target preset, dwell in ms."""
    m = re.fullmatch(r"\s*(\d+)/(\d+)\s*:\s*(\d+)\s*", text)
    if not m:
        raise ValueError(f"bad sweep pair {text!r}; want BW/NAV:MS, e.g. 500/10:3000")
    dest = (int(m.group(1)), int(m.group(2)))
    if catalog_index(*dest) is None or dest in SKIP_FIT:
        raise ValueError(f"{dest[0]}/{dest[1]} is not a usable catalog preset")
    return dest, int(m.group(3))


def parse_sweep(spec: str) -> list[tuple[tuple[int, int], int]]:
    pairs = [parse_hop_pair(p) for p in spec.split(",") if p.strip()]
    if not pairs:
        raise ValueError("empty sweep list")
    return pairs


def default_sweep(start: tuple[int, int], hops: int,
                  dwell_ms: int) -> list[tuple[tuple[int, int], int]]:
    """The next `hops` presets on the forward n path from start."""
    out = []
    i = catalog_index(*start)
    if i is None:
        raise ValueError(f"preset not in catalog: {start}")
    for _ in range(hops):
        i = next_fit(i)
        out.append((CATALOG[i], dwell_ms))
    return out


def sweep_presses(start: tuple[int, int], pairs: list) -> list:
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


@dataclass
class PostTx:
    polls: int
    false_n: int
    carrier: int
    lock: int
    hdr: int
    last_dt: int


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


def open_cdc(port: str) -> serial.Serial:
    """Open TinyUSB CDC without peek_banner / find_target_port.

    Open with DTR low (FLASHING rule 5: pyserial default DTR-high pulse
    USB-resets Core 0 into bootrom). Then SETDTR so tud_cdc_connected()
    is true and rc_log drains. Do not use DTR_CONTROL_HANDSHAKE
    (dsrdtr=True) - that never presents CDC DTR.
    """
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = 115200
    ser.timeout = 0.2
    ser.write_timeout = 1.0
    ser.dsrdtr = False
    ser.rtscts = False
    ser.dtr = False
    ser.rts = False
    ser.open()
    ser.dtr = True
    time.sleep(0.5)
    return ser


def attached_ports() -> dict[str, str]:
    """USB serial (upper case) -> COM port of the attached RocketChip CDC ports."""
    out: dict[str, str] = {}
    for info in serial.tools.list_ports.comports():
        if (getattr(info, "vid", None) == ROCKETCHIP_USB_VID
                and getattr(info, "pid", None) == ROCKETCHIP_USB_PID
                and info.serial_number and info.device):
            out[info.serial_number.upper()] = info.device
    return out


def port_serial(port: str) -> str | None:
    """USB serial of a RocketChip CDC port (enumeration only), or None."""
    return rct.board_usb_serial(port)


@dataclass
class BoardPick:
    port: str
    serial: str | None
    how: str


def resolve_boards(args: argparse.Namespace,
                   cfg_fn=board_config.load,
                   ports_fn=attached_ports,
                   serial_of=port_serial,
                   banner_fn=rct.find_vehicle_and_station_ports,
                   ) -> dict[str, BoardPick] | str:
    """Pick the vehicle and station port. Returns {role: BoardPick} or an
    error string. Order: --<role>-serial, boards.local.json, RC_*_USB_SERIAL
    (board_config.role_serial), then the banner peek."""
    try:
        cfg = cfg_fn()
    except board_config.BoardConfigError as exc:
        return str(exc)
    attached = ports_fn()
    picks: dict[str, BoardPick] = {}
    banner_roles: list[str] = []
    for role in ("vehicle", "station"):
        port_arg = getattr(args, f"{role}_port")
        serial_arg = getattr(args, f"{role}_serial")
        if serial_arg:
            want, source, strict = serial_arg.strip().upper(), f"--{role}-serial", True
        else:
            want, source, strict = board_config.role_serial(role, cfg)
        if port_arg:
            picks[role] = BoardPick(port_arg, want, f"{role}: --{role}-port {port_arg}")
        elif want:
            port = attached.get(want)
            if port is None:
                return (f"{role} board {want} ({source}) is not attached. "
                        f"Attached: {', '.join(sorted(attached)) or 'none'}")
            picks[role] = BoardPick(port, want,
                                    f"{role}: USB serial {want} ({source}) -> {port}")
        elif strict:
            return (f"no {role} board is listed in {board_config.config_path()}. "
                    f"Add it, then run again.")
        else:
            banner_roles.append(role)
    if banner_roles:
        veh_p, stn_p, _vb, _sb, reason = banner_fn(
            station_override=picks["station"].port if "station" in picks else None,
            vehicle_override=picks["vehicle"].port if "vehicle" in picks else None,
        )
        if veh_p is None or stn_p is None:
            return f"banner peek found no board pair: {reason}"
        found = {"vehicle": veh_p, "station": stn_p}
        for role in banner_roles:
            picks[role] = BoardPick(found[role], None,
                                    f"{role}: banner peek -> {found[role]}")
    for role, pick in picks.items():
        got = serial_of(pick.port)
        if pick.serial and got and got.upper() != pick.serial.upper():
            return (f"{role} {pick.port}: USB serial {got} does not match "
                    f"{pick.serial}")
        if got:
            pick.serial = got.upper()
    if picks["vehicle"].port == picks["station"].port:
        return "vehicle and station resolved to the same port"
    return picks

class PortLogger:
    def __init__(self, name: str, ser: serial.Serial, path: str) -> None:
        self.name = name
        self.ser = ser
        self.path = path
        self.raw = bytearray()
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._fh = open(path, "wb")
        self._thr = threading.Thread(target=self._run, name=f"log-{name}", daemon=True)

    def start(self) -> None:
        self._thr.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                chunk = self.ser.read(4096)
            except serial.SerialException as exc:
                line = f"[{ts()}] SERIAL_ERR {exc}\n".encode()
                with self._lock:
                    self.raw.extend(line)
                    self._fh.write(line)
                    self._fh.flush()
                break
            if not chunk:
                continue
            stamped = f"[{ts()}] ".encode() + chunk.replace(b"\r\n", b"\n")
            with self._lock:
                self.raw.extend(chunk)
                self._fh.write(stamped)
                self._fh.flush()

    def send(self, data: bytes) -> None:
        for b in data:
            if b in FORBIDDEN_KEYS:
                raise RuntimeError(
                    f"refusing to send CLI key {data!r} on {self.name}: "
                    f"b/B is the find-me beacon, k/K is I2C quiesce+reboot"
                )
        note = f"[{ts()}] >>> {data!r}\n".encode()
        with self._lock:
            self._fh.write(note)
            self._fh.flush()
        self.ser.write(data)
        self.ser.flush()

    def snapshot_text(self) -> str:
        with self._lock:
            blob = bytes(self.raw)
        clean = _ANSI_RE.sub(b"", blob)
        return clean.decode("utf-8", errors="replace")

    def snapshot_from(self, origin: int) -> str:
        text = self.snapshot_text()
        return text[origin:] if origin <= len(text) else ""

    def mark(self) -> int:
        return len(self.snapshot_text())

    def stop(self) -> None:
        self._stop.set()
        self._thr.join(timeout=2.0)
        try:
            self._fh.close()
        except OSError:
            pass


@dataclass
class Step:
    name: str
    ok: bool | None = None
    detail: str = ""
    # Station RSSI and SNR seen during this check ('-62 dBm / 10 dB'), or None.
    rf: str | None = None


@dataclass
class Bench:
    veh: PortLogger
    stn: PortLogger
    deadline: float
    key_gap_s: float = 0.45
    steps: list[Step] = field(default_factory=list)
    # Station log position at the end of the last check (RSSI/SNR window).
    stn_mark: int = 0
    # For reboot_role (W2b checks): the board picks, the picotool to use, a
    # stand-in for the reset (host tests) and the number of resets so far.
    picks: dict | None = None
    picotool: str = "picotool"
    reboot_fn: object = None
    reboots: int = 0
    # Seq of the last DISARM ACK'd by send_disarm (R-60). None after a reboot:
    # a session restart can start the seq count again.
    last_ack_seq: int | None = None

    def remain(self) -> float:
        return max(0.0, self.deadline - time.monotonic())

    def cap(self, seconds: float) -> float:
        return min(seconds, self.remain())

    def log(self, msg: str) -> None:
        print(msg, flush=True)

    def record(self, name: str, ok: bool, detail: str) -> Step:
        window = self.stn.snapshot_from(self.stn_mark)
        self.stn_mark = self.stn.mark()
        step = Step(name, ok, detail, rf=bench_record.last_rssi_snr(window))
        self.steps.append(step)
        status = "PASS" if ok else "FAIL"
        self.log(f"STEP {name}: {status}  {detail}")
        self.log(f"  station RSSI/SNR during {name}: {step.rf or 'none seen'}")
        return step

    def wait(self, timeout: float, pred, label: str) -> bool:
        timeout = self.cap(timeout)
        if timeout <= 0:
            return False
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pred():
                return True
            time.sleep(0.05)
        self.log(f"  timeout ({timeout:.0f}s) waiting for {label}")
        return False

    def send_stn(self, keys: str, after: float | None = None) -> None:
        gap = self.key_gap_s if after is None else after
        for ch in keys:
            self.stn.send(ch.encode("ascii"))
            time.sleep(gap)

    def send_veh(self, keys: str, after: float | None = None) -> None:
        gap = self.key_gap_s if after is None else after
        for ch in keys:
            self.veh.send(ch.encode("ascii"))
            time.sleep(gap)

    def stn_on_pad(self, text: str | None = None) -> bool:
        t = self.stn.snapshot_text() if text is None else text
        # After x, enter_cli_menu prints "Station RX" and help, then [main].
        menu = max(t.rfind("Station RX"), t.rfind("[main]"), t.rfind("[settings]"),
                   t.rfind("[debug]"), t.rfind("[clock]"), t.rfind("[gps]"))
        pad = max(t.rfind("=== RocketChip Ground Station ==="),
                  t.rfind("'x' menu"))
        return pad >= 0 and pad > menu

    def enter_station_settings(self, timeout: float = 8.0) -> bool:
        """Leave the ANSI pad if needed, then open the settings menu."""
        text = self.stn.snapshot_text()
        if "[settings]" in text[text.rfind("[main]") if "[main]" in text else 0:]:
            # In settings if the latest prompt is [settings], not a later [main].
            last_settings = text.rfind("[settings]")
            last_main = text.rfind("[main]")
            last_pad = max(text.rfind("=== RocketChip Ground Station ==="),
                           text.rfind("'x' menu"))
            if last_settings > last_main and last_settings > last_pad:
                return True
        if self.stn_on_pad(text):
            mark = self.stn.mark()
            self.send_stn("x")
            if not self.wait(
                timeout,
                lambda: (
                    "[main]" in self.stn.snapshot_from(mark)
                    or "Station RX" in self.stn.snapshot_from(mark)
                ),
                "station menu after x",
            ):
                return False
        mark = self.stn.mark()
        self.send_stn("s")
        return self.wait(
            timeout,
            lambda: "[settings]" in self.stn.snapshot_from(mark),
            "[settings] prompt",
        )

    def return_station_main(self, timeout: float = 6.0) -> bool:
        text = self.stn.snapshot_text()
        if self.stn_on_pad(text):
            mark = self.stn.mark()
            self.send_stn("x")
            return self.wait(
                timeout,
                lambda: "[main]" in self.stn.snapshot_from(mark)
                or "Station RX" in self.stn.snapshot_from(mark),
                "station menu after x",
            )
        last_settings = text.rfind("[settings]")
        last_main = text.rfind("[main]")
        last_debug = text.rfind("[debug]")
        if last_settings > last_main or last_debug > last_main:
            mark = self.stn.mark()
            self.send_stn("z")
            return self.wait(
                timeout,
                lambda: "[main]" in self.stn.snapshot_from(mark),
                "[main] after z",
            )
        return True

    def vehicle_t(self) -> str:
        """Send t on the vehicle. Wait for the last line (LINK) so the PA
        and CFG lines are in the text that comes back."""
        mark = self.veh.mark()
        self.send_veh("t")
        self.wait(
            3.0,
            lambda: "LINK delivered=" in self.veh.snapshot_from(mark),
            "vehicle CLI t (LINK line)",
        )
        return self.veh.snapshot_from(mark)

    def station_t(self) -> str:
        if not self.return_station_main():
            return ""
        mark = self.stn.mark()
        self.send_stn("t")
        self.wait(
            3.0,
            lambda: "LINK delivered=" in self.stn.snapshot_from(mark),
            "station CLI t (LINK line)",
        )
        return self.stn.snapshot_from(mark)

    def station_rx_status(self, timeout: float = 6.0) -> str:
        """Station debug q then s (RX status): cli_print_station_status.
        From the pad: x to [main], q to [debug], s. Returns to [main] with z.
        This is the CLI output that prints the station COP-P line and
        Last: N.Ds ago. Station t does not print COP-P."""
        if not self.return_station_main(timeout):
            return ""
        mark = self.stn.mark()
        self.send_stn("q")
        if not self.wait(
            timeout,
            lambda: "[debug]" in self.stn.snapshot_from(mark),
            "station [debug] after q",
        ):
            return ""
        mark = self.stn.mark()
        self.send_stn("s")
        self.wait(
            timeout,
            lambda: (
                "=== RocketChip Station ===" in self.stn.snapshot_from(mark)
                or "COP-P:" in self.stn.snapshot_from(mark)
                or "Radio: not initialized" in self.stn.snapshot_from(mark)
            ),
            "station RX status after debug s",
        )
        text = self.stn.snapshot_from(mark)
        back = self.stn.mark()
        self.send_stn("z")
        self.wait(
            timeout,
            lambda: "[main]" in self.stn.snapshot_from(back),
            "[main] after z from debug",
        )
        return text

    def vehicle_menu(self, timeout: float = 4.0) -> str | None:
        """Name of the vehicle menu from its newest prompt. h is help in
        every menu, so it is safe and gives a fresh prompt."""
        mark = self.veh.mark()
        self.send_veh("h")
        self.wait(
            timeout,
            lambda: PROMPT_RE.search(self.veh.snapshot_from(mark)) is not None,
            "vehicle prompt after h",
        )
        hits = PROMPT_RE.findall(self.veh.snapshot_from(mark)) or \
            PROMPT_RE.findall(self.veh.snapshot_text())
        return hits[-1] if hits else None

    def vehicle_to_main(self, timeout: float = 4.0) -> bool:
        """True when the vehicle is at [main]. Leaves debug, settings,
        flight, clock and gps with z. Does not leave the cal menu (back is x
        there, and cal has write keys), so that case returns False."""
        menu = self.vehicle_menu(timeout)
        if menu == "main":
            return True
        if menu in ("debug", "settings", "flight", "clock", "gps"):
            mark = self.veh.mark()
            self.send_veh("z")
            return self.wait(
                timeout,
                lambda: "[main]" in self.veh.snapshot_from(mark),
                "[main] after z",
            )
        return False

    def reboot_role(self, role: str) -> str | None:
        """Reset the MCU of ONE board (picotool reboot -f --ser, verified the
        way mcu_reset does) and reopen its port with a new logger. The other
        board is not touched. None on success, else the reason."""
        self.last_ack_seq = None
        if self.picks is None:
            return "no board picks (reboot_role needs a live run)"
        pick = self.picks[role]
        if not pick.serial:
            return (f"{role}: no USB serial, so picotool cannot pick the "
                    f"board (name it in boards.local.json or --{role}-serial)")
        old = self.veh if role == "vehicle" else self.stn
        old.stop()
        try:
            old.ser.close()
        except OSError:
            pass
        reboot = self.reboot_fn or picotool_reboot_fn(self.picotool)
        why = None
        if not reboot(role, pick.serial, pick.port):
            why = f"{role} board {pick.serial}: reset not verified (see above)"
        port = attached_ports().get(pick.serial.upper(), pick.port)
        try:
            ser = open_cdc(port)
        except (serial.SerialException, OSError, PermissionError) as exc:
            return f"{role}: could not reopen {port} after the reset: {exc}"
        pick.port = port
        self.reboots += 1
        base = old.path[:-4] if old.path.endswith(".txt") else old.path
        new = PortLogger(old.name, ser, f"{base}.reboot{self.reboots}.txt")
        new.start()
        if role == "vehicle":
            self.veh = new
        else:
            self.stn = new
            self.stn_mark = 0
        return why


def last_link(text: str) -> dict[str, int] | None:
    """Last LINK line of a CLI t dump as {name: value}, or None."""
    hits = list(LINK_RE.finditer(text))
    if not hits:
        return None
    return dict(zip(LINK_KEYS, (int(v) for v in hits[-1].groups())))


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


def forced_tx_window_s(nav_hz: int) -> float:
    """Wait budget for the forced TX timeout: FORCED_TX_ALLOWANCE_PERIODS
    nav periods, not less than FORCED_TX_MIN_S. Harness patience."""
    if nav_hz <= 0:
        return FORCED_TX_MIN_S
    return max(FORCED_TX_MIN_S, FORCED_TX_ALLOWANCE_PERIODS / float(nav_hz))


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

    mark_q = bench.veh.mark()
    bench.send_veh("q")
    in_debug = bench.wait(4.0, lambda: "[debug]" in bench.veh.snapshot_from(mark_q),
                          "vehicle [debug] prompt")
    armed = fired = False
    fired_after = None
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
    if not (in_debug and armed and fired):
        bench.record(
            name, False,
            f"debug menu={in_debug} armed={armed} fired={fired} "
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


class _FakeLog:
    """Station log stand-in for the self-check (no port)."""

    def __init__(self) -> None:
        self.text = ""

    def snapshot_text(self) -> str:
        return self.text

    def snapshot_from(self, origin: int) -> str:
        return self.text[origin:] if origin <= len(self.text) else ""

    def mark(self) -> int:
        return len(self.text)


def run_self_check() -> int:
    """Catalog / key-guard / parser checks. Opens no ports."""
    checks: list[tuple[bool, str]] = []

    def check(cond: bool, msg: str) -> None:
        checks.append((cond, msg))
        print(f"  {'PASS' if cond else 'FAIL'}  {msg}")

    check(next_fit(0) == 2, "next_fit(0) == 2 (125/5 skips 125/10 -> 250/10)")
    check(next_fit(1) == 2, "next_fit(1) == 2 (leftover 125/10 -> 250/10)")
    check(next_fit(2) == 3, "next_fit(2) == 3 (250/10 -> 500/10)")
    check(next_fit(3) == 4, "next_fit(3) == 4 (500/10 -> 125/2)")
    check(next_fit(5) == 0, "next_fit(5) == 0 (250/5 wrap -> 125/5)")
    path = hop_path((250, 10), (250, 10))
    check(
        path == [(500, 10), (125, 2), (250, 5), (125, 5), (250, 10)],
        f"hop-back path from 250/10: {path}",
    )
    check(hop_path((250, 10), (500, 10)) == [(500, 10)], "250/10 -> 500/10 is one n")
    check(ord("b") in FORBIDDEN_KEYS and ord("K") in FORBIDDEN_KEYS, "forbidden b/B/k/K")
    check(ord("x") not in FORBIDDEN_KEYS and ord("D") not in FORBIDDEN_KEYS,
          "x and D remain allowed (pad menu / DISARM)")
    check(ord("n") not in FORBIDDEN_KEYS and ord("s") not in FORBIDDEN_KEYS,
          "s and n remain allowed (settings / next preset)")
    check(all(ord(c) not in FORBIDDEN_KEYS for c in "qozht"),
          "q o z h t remain allowed (debug menu, help, radio status)")

    good = ("CFG: BW=250 SF=7 CR=5 nav=10Hz pwr=2dBm\nPA: 2 dBm (reg)\n"
            "LINK delivered=5 missing=1 crc_fail=2 copp_rtx=3 air_ms=4 "
            "air_bytes=6 copp_sync_loss=7\n")
    check(power_verdict(good)[0], "power: PA 2 dBm (reg) and pwr=2dBm passes")
    check(not power_verdict(good.replace("PA: 2 dBm", "PA: 5 dBm"))[0],
          "power: PA 5 dBm fails")
    check(not power_verdict(good.replace("pwr=2dBm", "pwr=5dBm"))[0],
          "power: CFG pwr=5dBm fails")
    check(not power_verdict(good.replace("PA: 2 dBm (reg)", "PA: unread"))[0],
          "power: PA unread fails")
    check(not power_verdict(good.replace("PA: 2 dBm (reg)", "PA: unverified"))[0],
          "power: PA unverified fails")
    check(not power_verdict("CFG: BW=250 SF=7 CR=5 nav=10Hz pwr=2dBm\n")[0],
          "power: no PA line fails")
    check(not power_verdict("PA: 2 dBm (reg)\n")[0], "power: no CFG line fails")
    link = last_link(good)
    check(link is not None and link["crc_fail"] == 2 and link["copp_sync_loss"] == 7,
          "LINK line parses")
    check(forced_tx_window_s(10) == FORCED_TX_MIN_S and forced_tx_window_s(2) == 5.0
          and forced_tx_window_s(0) == FORCED_TX_MIN_S,
          "forced-timeout window: floor at 10 Hz, 5 s at 2 Hz, floor at 0 Hz")
    check(last_int("TX: 12 sent  3 fail  tx=idle", TX_FAIL_RE) == 3,
          "TX fail count parses")

    # Board choice. No port opens: the config, the port list and the serial
    # lookup are stubs.
    check(ROCKETCHIP_USB_PID == 0x0009 and ROCKETCHIP_USB_VID == 0x2E8A,
          "USB VID:PID come from _rc_test_common (2E8A:0009)")
    cfg = {
        "AAAA": board_config.Board("AAAA", "vehicle"),
        "BBBB": board_config.Board("BBBB", "station"),
    }
    ports = {"AAAA": "COM_V", "BBBB": "COM_S"}
    ns = argparse.Namespace(vehicle_port=None, station_port=None,
                            vehicle_serial=None, station_serial=None)
    got = resolve_boards(ns, cfg_fn=lambda: cfg, ports_fn=lambda: ports,
                         serial_of=lambda p: {"COM_V": "AAAA", "COM_S": "BBBB"}.get(p))
    check(isinstance(got, dict) and got["vehicle"].port == "COM_V"
          and got["station"].port == "COM_S",
          "boards: boards.local.json serials pick the ports")
    got = resolve_boards(ns, cfg_fn=lambda: cfg, ports_fn=lambda: {"AAAA": "COM_V"},
                         serial_of=lambda p: "AAAA")
    check(isinstance(got, str) and "BBBB" in got and "not attached" in got,
          "boards: an unattached listed board is an error")
    ns2 = argparse.Namespace(vehicle_port=None, station_port=None,
                             vehicle_serial="bbbb", station_serial="aaaa")
    got = resolve_boards(ns2, cfg_fn=lambda: cfg, ports_fn=lambda: ports,
                         serial_of=lambda p: {"COM_V": "AAAA", "COM_S": "BBBB"}.get(p))
    check(isinstance(got, dict) and got["vehicle"].port == "COM_S",
          "boards: --vehicle-serial beats boards.local.json")
    got = resolve_boards(ns, cfg_fn=lambda: {"AAAA": cfg["AAAA"]}, ports_fn=lambda: ports,
                         serial_of=lambda p: None)
    check(isinstance(got, str) and "no station board" in got,
          "boards: a role missing from boards.local.json is an error")
    calls: list[dict] = []

    def fake_banner(**kw):
        calls.append(kw)
        return "COM_V", "COM_S", None, None, ""

    got = resolve_boards(ns, cfg_fn=lambda: None, ports_fn=lambda: {},
                         serial_of=lambda p: None, banner_fn=fake_banner)
    check(isinstance(got, dict) and got["station"].port == "COM_S" and len(calls) == 1,
          "boards: without a config the banner peek picks the pair")

    # Rev 3 record lines (PRELIMINARY).
    v_txt = "RocketChip v0.4 flight-abc1234\nUptime: 3s\nID: flight-abc1234def\n"
    s_txt = "RocketChip v0.4 flight-abc1234\n"
    seen = board_images(v_txt, s_txt)
    check(seen == {"vehicle": "abc1234def", "station": "abc1234"},
          f"image: CLI t ID beats the banner; banner when no ID ({seen})")
    err, bad, lines = image_check(seen, {"vehicle": "abc1234def", "station": "abc1234"})
    check(err is None and not bad and len(lines) == 3 and "partner:" in lines[-1],
          "image: both boards match the expected build -> pass")
    err, bad, lines = image_check(seen, {"vehicle": "abc1234def", "station": "fff9999"})
    check(err is not None and bad and "station: expected flight-fff9999, actual flight-abc1234" in err,
          "image: a board with another build -> hard FAIL, names expected and actual")
    err, bad, lines = image_check({"vehicle": "abc1234", "station": None},
                              {"vehicle": "abc1234", "station": "abc1234"})
    check(err is not None and bad
          and "station: expected flight-abc1234, actual not readable" in err,
          "image: missing banner / unreadable hash -> hard FAIL")
    parsed = parse_expect_image("VEH=abc1234def,STA=flight-abc1234")
    check(parsed == {"vehicle": "abc1234def", "station": "abc1234"},
          "image: --expect-image VEH=..,STA=.. parses (flight- prefix optional)")
    ns = argparse.Namespace(vehicle_image="gateveh0", station_image=None,
                            expect_image="STA=abc1234")
    got = expected_images(ns, head_fn=lambda repo: "headsha0")
    check(got == {"vehicle": "gateveh0", "station": "abc1234"},
          "image: default is HEAD; --vehicle-image overlays it; --expect-image wins")
    check(isinstance(parse_expect_image("VEH=zz"), str)
          and isinstance(parse_expect_image("FOO=abc1234"), str),
          "image: a bad --expect-image hash or role is refused")
    check(parse_verified_by_flash(None) == set(),
          "image: standalone default is to check both boards")
    check(parse_verified_by_flash("vehicle,station")
          == {"vehicle", "station"}
          and parse_verified_by_flash("all") == {"vehicle", "station"}
          and parse_verified_by_flash("STA") == {"station"},
          "image: --image-verified-by-flash parses per board or both")
    err, bad, lines = image_check(
        {"vehicle": "deadbeef", "station": "deadbeef"},
        {"vehicle": "abc1234", "station": "abc1234"},
        skip={"vehicle", "station"})
    check(err is None and not bad
          and all("verified by flash" in ln for ln in lines
                  if ln.startswith("image_check_radio:")),
          "image: both boards verified by flash -> check skipped, no hard FAIL")
    err, bad, _ = image_check(
        {"vehicle": "abc1234def", "station": "fff9999"},
        {"vehicle": "abc1234def", "station": "abc1234"},
        skip={"station"})
    check(err is None and not bad,
          "image: a skipped board is not judged; the other board still checked")
    err, bad, _ = image_check(
        {"vehicle": "deadbeef", "station": "abc1234"},
        {"vehicle": "abc1234", "station": "abc1234"},
        skip={"station"})
    check(err is not None and bad and "vehicle:" in err,
          "image: skip one board; a mismatch on the other still hard FAILs")
    a0 = parse_args([])
    a_flash = parse_args(["--image-verified-by-flash"])
    a_checks = parse_args(["--checks", "all"])
    check(a0.verified_by_flash == set()
          and a_flash.verified_by_flash == {"vehicle", "station"}
          and a_checks.verified_by_flash == set()
          and a_checks.check_list == list(CHECK_ORDER),
          "image: standalone and --checks check by default; "
          "a bare --image-verified-by-flash skips both")
    check(bench_record.last_rssi_snr("RSSI: -70 dBm  SNR: 8 dB\nRSSI: -62 dBm  SNR: 10 dB")
          == "-62 dBm / 10 dB", "rf: last RSSI and SNR of the status line")
    stn = _FakeLog()
    fake = Bench(veh=_FakeLog(), stn=stn, deadline=time.monotonic() + 1.0)
    stn.text += "Pkts: 3  RSSI: -62 dBm  SNR: 10 dB\n"
    fake.record("a", True, "")
    fake.record("b", True, "")
    stn.text += "RSSI: -80 dBm  SNR: -2.5 dB\n"
    fake.record("c", True, "")
    check([s.rf for s in fake.steps] == ["-62 dBm / 10 dB", None, "-80 dBm / -2.5 dB"],
          "rf: each check reads only the station lines since the last check")
    check(station_rf_line(fake.steps).startswith(
        "station_rssi_snr: a=-62dBm/10dB b=none c=-80dBm/-2.5dB"),
          "rf: note line names each check")

    # Stale packet count (444dda3a bench, 2026-12-08): the pad had no
    # "Pkts:" line, and last_pkts fell back to an earlier CLI t "RX: 33 pkts".
    pad_hdr = "=== RocketChip Ground Station ===\n"
    stale = ("RX: 33 pkts  seq=0  -57dBm  10dB SNR  0 CRC err\n"
             + pad_hdr + "Waiting for vehicle packets...\n"
             + pad_hdr + "Waiting for vehicle packets...\n")
    check(last_pkts(stale) is None and fmt_pkts(last_pkts(stale)) == "no data",
          "pkts: pad without a Pkts line -> no data, not an earlier RX: 33 pkts")
    older_pad = (pad_hdr + "Pkts: 33     CRC: 0     Last: 0.0s\n"
                 + pad_hdr + "Waiting for vehicle packets...\n")
    check(last_pkts(older_pad) is None,
          "pkts: latest pad without a Pkts line -> no data, not an earlier pad's 33")
    live_pad = ("RX: 33 pkts  seq=0\n" + pad_hdr + "Pkts: 40     CRC: 0\n")
    check(last_pkts(live_pad) == 40,
          "pkts: latest pad with a Pkts line -> that value")
    check(last_pkts("RX: 7 pkts  seq=0\n") == 7,
          "pkts: a CLI t sample with no pad frame still reads RX: n pkts")

    # Short hardware count on the banner (vehicle 11/11 on the 444dda3a bench).
    v_ok = "  RocketChip 0.16.3-dev flight-90d227ff\nHardware: 13/13 OK\n"
    v_short = "  RocketChip 0.16.3-dev flight-444dda3a\nHardware: 11/11 OK\n"
    s_ok = "  board: adafruit fruit jam\nHardware: 11/11 OK\n"
    check(hw_count_problem("vehicle", v_ok) is None
          and hw_count_problem("station", s_ok) is None,
          "hardware: vehicle 13/13 and station 11/11 pass")
    msg = hw_count_problem("vehicle", v_short)
    check(msg is not None and "11/11" in msg and "13/13" in msg,
          "hardware: vehicle 11/11 -> abort message names 11/11 and 13/13")
    check(hw_count_problem("station", "Hardware: 10/11 OK (1 FAIL)\n") is not None,
          "hardware: station 10/11 -> abort")
    check(hw_count_problem("vehicle", v_ok + v_short) is not None,
          "hardware: the latest banner counts, not an earlier good one")
    check(hw_count_problem("vehicle", "no banner here\n") is not None,
          "hardware: no Hardware line -> abort")

    # 2nd warm reset on a short hardware count (the user, 2026-12-08).
    ok, line = second_reset_verdict("vehicle", v_short + v_ok, None)
    check(ok and SECOND_RESET_RECOVERED in line and "13/13" in line,
          "2nd reset: vehicle back to 13/13 -> recovered, marked not a clean run")
    ok, line = second_reset_verdict("vehicle", v_short + v_short, None)
    check(not ok and SECOND_RESET_STILL_SHORT in line and "11/11" in line
          and "power-cycle" in line,
          "2nd reset: vehicle still 11/11 -> still short, warm resets exhausted")
    ok, line = second_reset_verdict("vehicle", v_ok, "port did not come back")
    check(not ok and "not verified" in line,
          "2nd reset: an unverified reset never counts as recovered")
    ok, line = second_reset_verdict("station", None, None)
    check(not ok and SECOND_RESET_NOT_TRIED in line,
          "2nd reset: no reset done -> not tried, not recovered")

    class _ResetBench:
        def __init__(self, after: str, why=None, picotool="picotool"):
            self.veh, self.stn = _FakeLog(), _FakeLog()
            self.veh.text = v_short
            self.stn.text = s_ok
            self.picks, self.picotool = {"vehicle": None, "station": None}, picotool
            self.after, self.why, self.reboots = after, why, []

        def reboot_role(self, role):
            self.reboots.append(role)
            new = _FakeLog()
            new.text = self.after
            if role == "vehicle":
                self.veh = new
            else:
                self.stn = new
            return self.why

        def wait(self, timeout, pred, label):
            return pred()

    rb = _ResetBench(v_ok)
    res = second_reset_short_boards(rb, ["vehicle"], wait_s=0.0)
    check(rb.reboots == ["vehicle"] and res[0][0] and SECOND_RESET_RECOVERED in res[0][1],
          "2nd reset flow: resets only the short board, reads its new banner")
    rb = _ResetBench(v_short)
    res = second_reset_short_boards(rb, ["vehicle"], wait_s=0.0)
    check(not res[0][0] and SECOND_RESET_STILL_SHORT in res[0][1],
          "2nd reset flow: still short after the reset -> still short")
    rb = _ResetBench(v_ok, picotool="")
    res = second_reset_short_boards(rb, ["vehicle"], wait_s=0.0)
    check(rb.reboots == [] and SECOND_RESET_NOT_TRIED in res[0][1],
          "2nd reset flow: no picotool -> no reset, not tried")

    run_w2b_self_check(check)

    passed = sum(1 for ok, _ in checks if ok)
    total = len(checks)
    print(f"RESULT: {passed}/{total} {'PASS' if passed == total else 'FAIL'}")
    return 0 if passed == total else 1


class _FakeSerial:
    """Serial stand-in for the self-check: no data, close is safe."""

    def read(self, _n: int = 1) -> bytes:
        time.sleep(0.01)
        return b""

    def close(self) -> None:
        pass


class _SimBench:
    """Bench stand-in for the W2b step flow: two boards with COP-P counters
    that move the way the bench logs show (a pad D moves the station V(S) and
    the vehicle V(R) by one). No port, no sleep. survive: a reboot keeps the
    session (vehicle reboot) or the vehicle V(R) is resynchronised to the new
    station (station reboot, SET V(R)); False: a reboot restarts the session
    (vehicle) or the vehicle V(R) is not resynchronised (station)."""

    def __init__(self, survive: bool, ack: bool = True, reboot_ok: bool = True,
                 relink: bool = True, drop: bool = False,
                 show_s2: bool = True, log_s2: bool = False,
                 flat_polls: int = 0, d_reply: str | None = None) -> None:
        self.survive, self.ack, self.reboot_ok, self.relink = survive, ack, reboot_ok, relink
        self.drop, self.show_s2, self.log_s2 = drop, show_s2, log_s2
        # The next flat_polls vehicle t polls show an unchanged RX count
        # (R-60: a sample pair taken between two receptions).
        self.flat_polls = flat_polls
        # What a pad D prints besides the counter move: None = the normal
        # "[CMD] ACK'd (seq=N)"; "stale" = only the held screen row
        # "ACK 350ms" (R-60); "skip" = "skip submit" (a command is pending).
        self.d_reply = d_reply
        self.last_ack_seq: int | None = None
        self.stn = _FakeLog()
        self.veh = _FakeLog()
        self.steps: list = []
        self.vs = 0   # station V(S)
        self.vr = 0   # vehicle V(R)
        self.state = 60          # responder MAC state
        self.down = False        # link down (not up now)
        self.polls_down = 0
        # Station debug-s last-RX age in seconds.
        self.stn_last_s = 0.2
        self.stn_pkts = 1038
        self.veh_pkts = 200
        self.veh_heard = True
        self.stn_heard = True

    def remain(self) -> float:
        return 1000.0

    def cap(self, seconds: float) -> float:
        return seconds

    def log(self, msg: str) -> None:
        pass

    def record(self, name: str, ok: bool, detail: str):
        self.steps.append(Step(name, ok, detail))
        return self.steps[-1]

    def wait(self, timeout: float, pred, label: str) -> bool:
        return bool(pred())

    def stn_on_pad(self, text=None) -> bool:
        return True  # the sim station takes a D wherever it is

    def send_stn(self, keys: str, after=None) -> None:
        if keys == "D" and not self.down:
            self.vs = (self.vs + 1) % 256
            self.vr = (self.vr + 1) % 256
            if self.d_reply == "stale":
                self.stn.text += "CMD: ARM/DISARM ACK 350ms\n"
            elif self.d_reply == "skip":
                self.stn.text += "[CMD] skip submit, FOP resends pending 400\n"
            elif self.ack:
                self.stn.text += f"[CMD] ACK'd (seq={self.vs})\n"

    def vehicle_to_main(self, timeout: float = 4.0) -> bool:
        return True

    def return_station_main(self, timeout: float = 6.0) -> bool:
        return True

    def _age_text(self, last: float) -> tuple[int, int]:
        whole = int(last)
        tenth = int(round((last - whole) * 10))
        if tenth >= 10:
            whole += 1
            tenth = 0
        return whole, tenth

    def _copp_line(self, vs: int, vr: int, heard: bool) -> str:
        if self.down or not heard:
            word, mode, st = "waiting peer PLCW", "L", self.state
        else:
            word, mode, st = "lock", "A", self.state
        return (f"COP-P: {word}  N(R)=0 V(S)={vs} V(R)={vr}  "
                f"MAC {mode}/s{st}\n")

    def vehicle_t(self) -> str:
        """Real vehicle CLI t: COP-P line, RX pkts, no last-RX age."""
        if self.down:
            self.polls_down += 1
            if self.show_s2 and self.polls_down >= 1:
                self.state = 2
        elif self.flat_polls > 0:
            self.flat_polls -= 1
        elif self.veh_heard:
            self.veh_pkts += 1
        return (
            "TX: 10 sent  0 fail  tx=idle\n"
            f"RX: {self.veh_pkts} pkts  0 CRC err\n"
            + self._copp_line(0, self.vr, self.veh_heard and not self.down)
            + "CFG: BW=250 SF=7 CR=5 nav=10Hz pwr=2dBm\n"
            "ID: flight-deadbeef tree=deadbeef\n"
            f"LINK delivered={self.veh_pkts} missing=0 crc_fail=0 copp_rtx=0 "
            "air_ms=100 air_bytes=100 copp_sync_loss=0\n"
        )

    def station_t(self) -> str:
        """Real station CLI t (cmd_radio_status RX path): no COP-P line."""
        last = 30.0 if self.down else self.stn_last_s
        pkts = self.stn_pkts
        whole, tenth = self._age_text(last)
        return (
            f"RX: {pkts} pkts  seq=0  -61dBm  10dB SNR  3 CRC err\n"
            f"    last={whole}.{tenth}s ago  tx=idle\n"
            "CFG: BW=250 SF=7 CR=5 nav=10Hz pwr=2dBm\n"
            "ID: flight-deadbeef tree=deadbeef\n"
            "PA: 2 dBm (reg)  OCP=0x31 Imax=140 mA\n"
            f"LINK delivered={pkts} missing=3 crc_fail=3 copp_rtx=0 "
            f"air_ms=3510 air_bytes=2088 copp_sync_loss=0\n"
        )

    def station_rx_status(self, timeout: float = 6.0) -> str:
        """Real station debug-s / cli_print_station_status format."""
        last = 30.0 if self.down else self.stn_last_s
        whole, tenth = self._age_text(last)
        heard = self.stn_heard and not self.down
        return (
            "\n=== RocketChip Station ===\n"
            + self._copp_line(self.vs, self.vr, heard)
            + "Link age: -- (needs GPS time on both)\n"
            f"State: PAD       Pkts: {self.stn_pkts} (0 lost)\n"
            "RSSI:  -61 dBm  SNR: 10 dB\n"
            f"Last:  {whole}.{tenth}s ago  MET: 10.0s  seq=0\n"
        )

    def reboot_role(self, role: str):
        self.last_ack_seq = None
        if not self.reboot_ok:
            return "reset not verified"
        if self.drop:
            # Carrier drop: the station is off the air for a while. After one
            # CLI t poll the responder shows S2 (if show_s2), then the link
            # comes back. The rebooted station clears plcw_heard.
            self.stn_heard = False
            self.down = True
            if self.log_s2:
                # S2 between two polls: only the firmware line shows it.
                self.veh.text += "[SC] token pass limit, back to hail\n"
            time.sleep(1.0)
            self.down = not self.relink
            self.state = 60
            if self.relink:
                self.stn_heard = True
            return None
        # The rebooted end clears plcw_heard (coppReset). The survivor keeps it.
        if role == "vehicle":
            self.veh_heard = False
        else:
            self.stn_heard = False
        if role == "station":
            self.vs = 0   # the new station starts at 0
            if self.survive:
                self.vr = 0   # SET V(R): the vehicle goes to the station NN(R)
        elif not self.survive:
            self.vs = self.vr = 0
        else:
            self.vr = self.vs   # rebooted end is resynchronised to the survivor
        self.down = not self.relink
        if self.relink:
            # After a recovered hail the rebooted end hears a peer PLCW again.
            if role == "vehicle":
                self.veh_heard = True
            else:
                self.stn_heard = True
        return None


def run_w2b_self_check(check) -> None:
    """W2b opt-in checks: parsers, pass rules and the step flow on canned and
    simulated boards. Opens no port. Each pass rule is tried on bad input as
    well as good."""
    def tline(vs: int, vr: int, mode: str = "A", st: int = 60,
              heard: str = "lock", last: str = "0.2", pkts: int = 10) -> str:
        # Firmware still prints the word "lock" for peer PLCW heard.
        return (f"COP-P: {heard}  N(R)=3 V(S)={vs} V(R)={vr}  MAC {mode}/s{st}\n"
                f"RX: {pkts} pkts\n"
                f"    last={last}s ago  tx=idle\n")

    c = last_copp("x\n" + tline(7, 9) + tline(8, 9, "T", 2, "waiting peer PLCW"))
    check(c is not None and c.vs == 8 and c.vr == 9 and c.mode == "T"
          and c.state == 2 and not c.heard,
          "copp: the last CLI COP-P line parses (heard flag, V(S), V(R), MAC)")
    check(last_copp("COP-P: lock  N(R)=1 V(S)=2%\n") is None
          and last_copp("Air: starcom  COP-P lock  N(R)=0 V(S)=0 V(R)=0  MAC A/s60\n") is None,
          "copp: the dashboard form (no V(R), no colon) is not read")
    check(copp_heard_and_active(last_copp(tline(1, 1)))
          and not copp_heard_and_active(last_copp(tline(1, 1, "T")))
          and not copp_heard_and_active(last_copp(tline(1, 1, heard="waiting peer PLCW")))
          and not copp_heard_and_active(None),
          "copp: heard-and-active means peer PLCW heard and MAC mode A")

    # Real station debug s / cli_print_station_status format.
    STN_S_FRESH = (
        "\n=== RocketChip Station ===\n"
        "COP-P: lock  N(R)=0 V(S)=3 V(R)=4  MAC A/s60  nav\n"
        "Link age: -- (needs GPS time on both)\n"
        "State: PAD       Pkts: 1038 (3 lost)\n"
        "RSSI:  -61 dBm  SNR: 10 dB\n"
        "Last:  0.2s ago  MET: 10.0s  seq=0\n"
    )

    def stn_s(heard: str = "lock", last: str = "0.2", pkts: int = 1038,
              mode: str = "A", st: int = 60) -> str:
        return (
            "\n=== RocketChip Station ===\n"
            f"COP-P: {heard}  N(R)=0 V(S)=3 V(R)=4  MAC {mode}/s{st}\n"
            "Link age: -- (needs GPS time on both)\n"
            f"State: PAD       Pkts: {pkts} (0 lost)\n"
            "RSSI:  -61 dBm  SNR: 10 dB\n"
            f"Last:  {last}s ago  MET: 10.0s  seq=0\n"
        )

    # Real vehicle CLI t: COP-P line, RX pkts, no last-RX age print.
    VEH_T_REAL = (
        "TX: 500 sent  0 fail  tx=idle\n"
        "RX: 200 pkts  0 CRC err\n"
        "COP-P: lock  N(R)=0 V(S)=0 V(R)=3  MAC A/s60\n"
        "CFG: BW=250 SF=7 CR=5 nav=10Hz pwr=2dBm\n"
        "LINK delivered=200 missing=0 crc_fail=0 copp_rtx=0 "
        "air_ms=100 air_bytes=100 copp_sync_loss=0\n"
    )

    ok_s, why_s = link_up_now(STN_S_FRESH)
    check(ok_s and "peer PLCW heard" in why_s and "last RX 0.2s" in why_s
          and last_rx_age_s(STN_S_FRESH) == 0.2,
          "station s: real firmware format, heard + MAC A + fresh Last: -> up now")
    ok_s, why_s = link_up_now(stn_s(last="30.0"))
    check(not ok_s and "30.0s ago" in why_s,
          "station s: stale last-RX -> not up now")
    ok_s, why_s = link_up_now(stn_s(last="8.0"))
    check(not ok_s and "last RX 8.0s" in why_s,
          "link up now: peer PLCW heard and MAC A but stale last-RX -> FAIL")
    ok_s, why_s = link_up_now(stn_s(mode="T", st=3))
    check(not ok_s and "not active" in why_s,
          "link up now: peer PLCW heard but MAC inactive -> FAIL")
    ok_s, why_s = link_up_now("COP-P: lock  N(R)=0 V(S)=3 V(R)=0  MAC A/s60\n"
                               "RX: 10 pkts\n")
    check(not ok_s and "no last-RX age" in why_s,
          "link up now: heard + MAC A but no last-RX age -> FAIL")
    ok_s, why_s = link_up_now(VEH_T_REAL)
    check(not ok_s and "no last-RX age" in why_s,
          "vehicle t: real firmware format has no last-RX age, so one sample is not up now")
    ok_s, why_s = link_up_now(stn_s(pkts=0, last="0.0"))
    check(not ok_s and "no RX packets" in why_s,
          "station s: zero Pkts is not up now even if Last: 0.0s")
    check(not link_up_now(stn_s(last="3.0"))[0]
          and link_up_now(stn_s(last="2.9"))[0],
          "link up now: last-RX at the 3.0s limit is not fresh; 2.9s is")
    check(seq_carried(10, 11) and seq_carried(10, 18) and not seq_carried(10, 10)
          and not seq_carried(10, 19) and not seq_carried(10, 9)
          and seq_carried(254, 3) and not seq_carried(37, 0) and not seq_carried(3, 2),
          "seq: forward 1..8 mod 256 is carried; no move, a step back and a restart are not")

    def pair(sv, st, v_rx=0.2, s_rx=0.2):
        return {"vehicle": last_copp(sv), "station": last_copp(st),
                "vehicle_t": sv, "station_s": st,
                "vehicle_rx_s": v_rx, "station_rx_s": s_rx}

    # Vehicle rebooted: the station V(S) is the surviving counter.
    ok, why = reboot_verdict("vehicle", pair(tline(0, 3), tline(3, 0)),
                             pair(tline(0, 4), tline(4, 0)), True)
    check(ok and not why, "reboot: station V(S) 3 -> 4 and V(R)=4 agree, ACK'd -> pass")
    ok, why = reboot_verdict("vehicle", pair(tline(0, 3), tline(3, 0)),
                             pair(tline(0, 1), tline(1, 0)), True)
    check(not ok and any("did not carry" in w for w in why),
          "reboot: surviving station V(S) back to 1 (restart) -> fail")
    ok, why = reboot_verdict("vehicle", pair(tline(0, 200), tline(200, 0)),
                             pair(tline(0, 3), tline(3, 0)), True)
    check(not ok, "reboot: restart plus a few frames, counter high before (200 -> 3) -> fail")
    # Station rebooted: the vehicle V(R) is the surviving counter.
    # Station rebooted (Duke 2026-12-08): the vehicle V(R) is resynced to the
    # new station's NN(R) = 0, then the DISARM moves both counters to 1.
    ok, why = reboot_verdict("station", pair(tline(0, 3), tline(3, 0)),
                             pair(tline(0, 1), tline(1, 0)), True)
    check(ok and not why,
          "reboot: station rebooted, vehicle V(R) resynced (3 -> 1), counters agree -> pass")
    ok, why = reboot_verdict("station", pair(tline(0, 3), tline(3, 0)),
                             pair(tline(0, 4), tline(4, 0)), True)
    check(ok, "reboot: station rebooted, counters agree at 4 -> pass")
    ok, why = reboot_verdict("station", pair(tline(0, 5), tline(5, 0)),
                             pair(tline(0, 5), tline(1, 0)), True)
    check(not ok and any("do not agree" in w for w in why),
          "reboot: station rebooted, vehicle V(R) not resynced (5 vs V(S) 1) -> fail")
    ok, why = reboot_verdict("station", pair(tline(0, 5), tline(5, 0)),
                             pair(tline(0, 0), tline(0, 0)), True)
    check(not ok and any("no command went through" in w for w in why),
          "reboot: station rebooted, no command after the resync (V(S) 0) -> fail")
    ok, why = reboot_verdict("station", pair(tline(0, 1), tline(1, 0)),
                             pair(tline(0, 1), tline(1, 0)), True)
    check(not ok and any("baseline" in w for w in why),
          "reboot: station rebooted, vehicle V(R) under the DISARMs sent -> baseline not valid")
    ok, why = reboot_verdict("vehicle", pair(tline(0, 3), tline(3, 0)),
                             pair(tline(0, 4), tline(5, 0)), True)
    check(not ok and any("do not agree" in w for w in why),
          "reboot: station V(S) and vehicle V(R) must agree after the ACK")
    ok, why = reboot_verdict("vehicle", pair(tline(0, 3), tline(3, 0)),
                             pair(tline(0, 4), tline(4, 0)), False)
    check(not ok and any("not ACK" in w for w in why), "reboot: no ACK -> fail")
    ok, why = reboot_verdict("vehicle", pair(tline(0, 3), tline(3, 0)),
                             pair(tline(0, 4, "L"), tline(4, 0)), True)
    check(not ok, "reboot: a board not in MAC mode A after the reboot -> fail")
    ok, why = reboot_verdict("vehicle", pair(tline(0, 3), tline(3, 0)),
                             pair(tline(0, 4, heard="waiting peer PLCW"), tline(4, 0)), True)
    check(not ok and any("peer PLCW not heard again" in w for w in why),
          "reboot: rebooted end did not hear a peer PLCW again -> fail")
    # Survivor still heard + MAC A + fresh RX is not proof of recovery.
    ok, why = reboot_verdict("vehicle", pair(tline(0, 3), tline(3, 0)),
                             pair(tline(0, 4, heard="waiting peer PLCW"), tline(4, 0)), True)
    check(not ok and any("not heard again" in w for w in why)
          and not any("station: peer PLCW not heard" in w for w in why),
          "reboot: survivor-only evidence (heard still set on survivor) is not recovery")
    ok, why = reboot_verdict("vehicle", pair(tline(0, 3), tline(3, 0)),
                             pair(tline(0, 4), tline(4, 0), v_rx=8.0, s_rx=0.2), True)
    check(not ok and any("vehicle: last RX 8.0s" in w for w in why),
          "reboot: heard and MAC A but stale last-RX on an end -> not recovered")
    ok, why = reboot_verdict("vehicle", pair(tline(0, 3), tline(3, 0)),
                             {"vehicle": None, "station": None}, True)
    check(not ok and len(why) >= 2, "reboot: no COP-P line after the reboot -> fail")
    ok, why = reboot_verdict("vehicle", pair(tline(0, 1), tline(1, 0)),
                             pair(tline(0, 2), tline(2, 0)), True)
    check(not ok and any("baseline" in w for w in why),
          "reboot: a counter under the DISARMs sent before the reboot -> baseline not valid")

    def drop_pre(sv: str, stn: str) -> dict:
        return {"vehicle": last_copp(sv), "station": last_copp(stn),
                "vehicle_t": sv, "station_s": stn,
                "vehicle_rx_s": last_rx_age_s(sv),
                "station_rx_s": last_rx_age_s(stn)}

    ok, why, s2 = carrier_drop_verdict(drop_pre(tline(0, 3), STN_S_FRESH),
                                       [last_copp(tline(0, 3)), last_copp(tline(0, 3, "L", 2))],
                                       True, True)
    check(ok and s2, "carrier drop: S2 seen, relinked, ACK'd -> pass")
    ok, why, s2 = carrier_drop_verdict(drop_pre(tline(0, 3), STN_S_FRESH),
                                       [last_copp(tline(0, 3)), None], True, True)
    check(not ok and not s2 and any("S2" in w for w in why),
          "carrier drop: S2 never seen -> fail")
    ok, _, _ = carrier_drop_verdict(drop_pre(tline(0, 3), STN_S_FRESH),
                                    [last_copp(tline(0, 3, "L", 2))], False, False)
    check(not ok, "carrier drop: S2 seen but no relink and no ACK -> fail")
    ok, _, _ = carrier_drop_verdict(drop_pre(tline(0, 3, "L"), STN_S_FRESH),
                                    [last_copp(tline(0, 3, "L", 2))], True, True)
    check(not ok, "carrier drop: vehicle not up now before the drop -> fail")
    ok, why, _ = carrier_drop_verdict(drop_pre(tline(0, 3), stn_s(last="8.0")),
                                      [last_copp(tline(0, 3, "L", 2))], True, True)
    check(not ok and any("last RX" in w for w in why),
          "carrier drop: stale last-RX before the drop -> fail")
    ok, why, s2 = carrier_drop_verdict(drop_pre(tline(0, 3), STN_S_FRESH),
                                       [last_copp(tline(0, 3)), None], True, True,
                                       stream_s2=True)
    check(ok and s2,
          "carrier drop: S2 only in the vehicle log (between polls) -> pass")
    ok, why, s2 = carrier_drop_verdict(drop_pre(tline(0, 3), STN_S_FRESH),
                                       [last_copp(tline(0, 3))], False, False,
                                       stream_s2=True)
    check(not ok and s2 and len(why) == 2,
          "carrier drop: S2 in the log but no relink and no ACK -> fail")
    check(s2_in_stream("[23:50:02.370] [SC] token pass limit, back to hail\n")
          and s2_in_stream("COP-P: lock  N(R)=0 V(S)=0 V(R)=0  MAC L/s2\n")
          and s2_in_stream("COP-P: lock  N(R)=0 V(S)=0 V(R)=0  MAC L/s2  nav\n"),
          "s2 log: the PA4 line and a MAC x/s2 COP-P line are S2")
    check(not s2_in_stream("COP-P: lock  N(R)=0 V(S)=1 V(R)=1  MAC A/s20\n"
                           "COP-P: lock  N(R)=0 V(S)=1 V(R)=1  MAC A/s62\n"
                           "[SC] MAC enter S62 t=80363\n[SC] COMM_CHANGE revert hail\n"),
          "s2 log: s20, s62, MAC enter lines and a COMM_CHANGE revert are not S2")

    check(parse_hop_pair("500/10:3000") == ((500, 10), 3000)
          and parse_sweep("500/10:100, 125/2:0") == [((500, 10), 100), ((125, 2), 0)],
          "sweep: pairs parse")
    for bad in ("500/10", "125/10:1", "300/10:1", "x"):
        try:
            parse_hop_pair(bad)
            check(False, f"sweep: bad pair {bad!r} is refused")
        except ValueError:
            check(True, f"sweep: bad pair {bad!r} is refused")
    d = default_sweep(DEFAULT_PRESET, 20, 3000)
    check(len(d) == 20 and d[0][0] == (500, 10) and d[1][0] == (125, 2)
          and all(p not in SKIP_FIT for p, _ in d) and all(ms == 3000 for _, ms in d),
          "sweep: the default list is 20 forward n presses and skips 125/10")
    pr = sweep_presses(DEFAULT_PRESET, [((250, 10), 500)])
    check(pr == [((500, 10), 0), ((125, 2), 0), ((250, 5), 0), ((125, 5), 0),
                 ((250, 10), 500)], "sweep: transit presses dwell 0, the target dwells")
    check(len(sweep_presses(DEFAULT_PRESET, default_sweep(DEFAULT_PRESET, 20, 1))) == 20,
          "sweep: a list of next presets is one press each")
    fin = {"vehicle": (250, 10), "station": (250, 10)}
    sb, sa = pair(tline(0, 3), tline(3, 0)), pair(tline(0, 4), tline(4, 0))
    ok, why = sweep_verdict(20, 20, 20, 21, fin, (250, 10), True, True, sb, sa)
    check(ok, "sweep verdict: all hops, contact lines, CFG, link, ACK -> pass")
    ok, why = sweep_verdict(20, 19, 20, 20, fin, (250, 10), True, True, sb, sa)
    check(not ok, "sweep verdict: a hop short -> fail")
    ok, why = sweep_verdict(20, 20, 19, 20, fin, (250, 10), True, True, sb, sa)
    check(not ok and any("vehicle: 19 contact" in w for w in why),
          "sweep verdict: a board with fewer contact lines than retunes -> fail")
    ok, why = sweep_verdict(20, 20, 20, 20, {"vehicle": (250, 10), "station": (500, 10)},
                            (250, 10), True, True, sb, sa)
    check(not ok and any("station: CFG" in w for w in why),
          "sweep verdict: a board on another preset at the end -> fail")
    ok, _ = sweep_verdict(20, 20, 20, 20, fin, (250, 10), False, True, sb, sa)
    check(not ok, "sweep verdict: link not active after the last hop -> fail")
    ok, _ = sweep_verdict(20, 20, 20, 20, fin, (250, 10), True, False, sb, sa)
    check(not ok, "sweep verdict: DISARM not ACK'd -> fail")
    ok, why = sweep_verdict(20, 20, 20, 20, fin, (250, 10), True, True,
                            sb, pair(tline(0, 1), tline(1, 0)))
    check(not ok and any("station V(S) did not carry" in w for w in why)
          and any("vehicle V(R) did not carry" in w for w in why),
          "sweep verdict: a hop restarts the session (V(S)/V(R) 3 -> 1) -> fail")
    ok, why = sweep_verdict(20, 20, 20, 20, fin, (250, 10), True, True,
                            sb, pair(tline(0, 4), tline(5, 0)))
    check(not ok and any("do not agree" in w for w in why),
          "sweep verdict: station V(S) and vehicle V(R) must agree after the ACK")
    ok, why = sweep_verdict(20, 20, 20, 20, fin, (250, 10), True, True,
                            pair(tline(0, 1), tline(1, 0)), pair(tline(0, 2), tline(2, 0)))
    check(not ok and any("baseline" in w for w in why),
          "sweep verdict: a counter under the baseline DISARMs -> baseline not valid")
    check(contact_rows("[SC] contact rx hdr=3 pkt=2\n[SC] contact rx hdr=0 pkt=0\n")
          == [(3, 2), (0, 0)] and "2 retunes" in contact_note([(3, 2), (0, 0)])
          and "1 with 0/0" in contact_note([(3, 2), (0, 0)])
          and contact_note([]) == "no contact lines", "contact: lines parse, 0/0 counted")

    # The firmware line, as post_tx_lock_format prints it.
    fw = "RADIO: post-TX lock polls=32 false=3 carrier=2 lock=1 hdr=3 last_dt=10\n"
    pt = parse_post_tx("junk\n" + fw)
    check(len(pt) == 1 and pt[0] == PostTx(32, 3, 2, 1, 3, 10),
          "false-lock: the firmware line parses")

    def ptx(*n):
        return "RADIO: post-TX lock polls=%d false=%d carrier=%d lock=%d hdr=%d last_dt=%d\n" % n

    rep_ = false_lock_report(ptx(16, 1, 1, 0, 1, 8), ptx(32, 2, 1, 1, 2, 9) + ptx(48, 2, 1, 1, 2, 9))
    check(rep_ is not None and rep_["polls"] == 32 and rep_["false"] == 1
          and rep_["carrier"] == 0 and rep_["lock"] == 1 and rep_["hdr"] == 1
          and "before the window" in rep_["baseline"],
          "false-lock: counts are the delta from the last line before the window")
    rep_ = false_lock_report("", ptx(16, 0, 0, 0, 0, 8) + ptx(48, 1, 0, 1, 0, 8))
    check(rep_ is not None and rep_["polls"] == 32 and "first line" in rep_["baseline"],
          "false-lock: no earlier line, baseline is the first in the window")
    rep_ = false_lock_report(ptx(500, 9, 9, 9, 9, 1), ptx(32, 0, 0, 0, 0, 8))
    check(rep_ is not None and rep_["polls"] == 32 and "restarted" in rep_["baseline"],
          "false-lock: counters that go down mean a reboot, baseline zero")
    check(false_lock_report("junk", "junk") is None, "false-lock: no line is None (no hook)")
    good = {"polls": 32, "false": 0}
    ok, why = false_lock_verdict({"vehicle": good, "station": good}, None, True)
    check(ok, "false-lock verdict: lines on both boards, polls moved, link active -> pass")
    ok, why = false_lock_verdict({"vehicle": good, "station": None}, None, True)
    check(not ok and "station" in why[0], "false-lock verdict: a board with no line -> fail")
    ok, why = false_lock_verdict({"vehicle": good, "station": {"polls": 0, "false": 0}},
                                 None, True)
    check(not ok and any("no post-TX poll" in w for w in why),
          "false-lock verdict: counters did not move in the window -> fail")
    ok, why = false_lock_verdict({"vehicle": good, "station": good}, None, False)
    check(not ok and any("not up now" in w for w in why),
          "false-lock verdict: link not up now -> fail (a dead link prints lines too)")
    r3 = {"polls": 32, "false": 3}
    check(false_lock_verdict({"vehicle": good, "station": r3}, None, True)[0]
          and not false_lock_verdict({"vehicle": good, "station": r3}, 2, True)[0]
          and false_lock_verdict({"vehicle": good, "station": good}, 0, True)[0],
          "false-lock verdict: a count limit applies only with --max-false-locks")
    check(ratio(3, 0) == "n/a" and ratio(3, 120) == "3/120", "false-lock: ratio text")

    check(parse_checks(None) == [] and parse_checks("") == [],
          "checks: none given means the default 12-step run")
    check(parse_checks("sweep, false-lock") == ["sweep", "false-lock"],
          "checks: a list keeps its order")
    check(parse_checks("all") == list(CHECK_ORDER), "checks: all is the canonical order")
    check(isinstance(parse_checks("bogus"), str), "checks: an unknown name is an error")
    check(parse_reboot_ends("vehicle, station") == ["vehicle", "station"]
          and parse_reboot_ends("station") == ["station"]
          and parse_reboot_ends("both") == ["vehicle", "station"]
          and parse_reboot_ends("station,both") == ["station", "vehicle"]
          and isinstance(parse_reboot_ends("both,nope"), str)
          and isinstance(parse_reboot_ends(""), str), "checks: --reboot-ends parses")
    a0 = parse_args([])
    a1 = parse_args(["--checks", "all"])
    check(a0.check_list == [] and a0.max_runtime == DEFAULT_RUNTIME_S
          and a1.check_list == list(CHECK_ORDER) and a1.max_runtime == CHECKS_RUNTIME_S
          and len(a1.sweep_pairs) == SWEEP_HOPS,
          "args: no --checks keeps the 120 s run; --checks raises the deadline")
    ns3 = argparse.Namespace(check_list=["sweep"], include_125=False,
                             record_base="x")
    check(write_record(ns3, [Step("s", True)] * 12, ".", [], None).startswith(
        "record: not written (extra"),
          "record: a run with extra checks never writes the 12/12 record")
    check(all(ord(c) not in FORBIDDEN_KEYS for c in "DqozntsxZ"),
          "checks: keys the new checks send are allowed (D q o z n t s x)")
    src_text = open(os.path.abspath(__file__), encoding="utf-8").read()
    body = src_text[src_text.index("\ndef step_station_tx_timeout("):
                    src_text.index("\ndef run_checks(")]
    check('send_stn("o"' in body and "send_veh" not in body,
          "station-tx-timeout: sends o to the station, not the vehicle")

    # The step flow on simulated boards. Station debug s supplies the COP-P
    # line and Last: age; vehicle t freshness is a rising RX packet count.
    sim = _SimBench(survive=True)
    ok = step_reboot_one_end(sim, "vehicle", relink_s=1.0)
    check(ok, "reboot step flow: session carried, rebooted end heard again, both up now")
    sim = _SimBench(survive=True)
    check(step_reboot_one_end(sim, "station", relink_s=1.0),
          "reboot step flow: station reboot, vehicle V(R) resynced to the station, both up now")
    sim = _SimBench(survive=False)
    ok = step_reboot_one_end(sim, "vehicle", relink_s=1.0)
    check(not ok and "did not carry" in sim.steps[-1].detail,
          "reboot step flow: vehicle reboot, session restart -> fail on counter carry-over")
    sim = _SimBench(survive=False)
    check(not step_reboot_one_end(sim, "station", relink_s=1.0)
          and "do not agree" in sim.steps[-1].detail,
          "reboot step flow: station reboot, vehicle V(R) not resynced -> fail")
    sim = _SimBench(survive=True, reboot_ok=False)
    check(not step_reboot_one_end(sim, "vehicle", relink_s=1.0)
          and "reset not verified" in sim.steps[-1].detail,
          "reboot step flow: an unverified reset -> fail")
    sim = _SimBench(survive=True, ack=False)
    check(not step_reboot_one_end(sim, "vehicle", relink_s=1.0)
          and "not ACK" in sim.steps[-1].detail,
          "reboot step flow: DISARM never ACK'd -> fail")
    sim = _SimBench(survive=True, relink=False)
    check(not step_reboot_one_end(sim, "vehicle", relink_s=0.0)
          and "did not return" in sim.steps[-1].detail,
          "reboot step flow: link never comes back -> fail")
    sim = _SimBench(survive=True)
    ok_l, st_l = link_is_active(sim)
    check(ok_l and end_is_ready(st_l, "vehicle") and end_is_ready(st_l, "station")
          and "peer PLCW heard" in end_link_up(st_l, "station")[1]
          and "last RX 0.2s" in end_link_up(st_l, "station")[1]
          and "last RX 0.2s" in end_link_up(st_l, "vehicle")[1],
          "precondition: both ends up now (heard, MAC A, fresh last-RX)")
    sim = _SimBench(survive=True)
    sim.stn_last_s = 8.0
    ok_l, st_l = link_is_active(sim)
    check(not ok_l and "last RX 8.0s" in end_link_up(st_l, "station")[1],
          "precondition: heard and MAC A but stale last-RX -> not up now")
    sim = _SimBench(survive=True)
    sim.stn_last_s = 8.0
    check(not step_reboot_one_end(sim, "vehicle", relink_s=0.0)
          and "not up now before" in sim.steps[-1].detail
          and "last RX" in sim.steps[-1].detail,
          "reboot step flow: stale last-RX -> fail without a reboot")
    sim = _SimBench(survive=True)
    sim.down = True
    check(not step_reboot_one_end(sim, "vehicle", relink_s=0.0)
          and "not up now before" in sim.steps[-1].detail,
          "reboot step flow: a dead link before the check -> fail without a reboot")
    sim = _SimBench(survive=True, drop=True)
    ok = step_carrier_drop(sim, relink_s=1.0)
    check(ok and "S2 seen=True" in sim.steps[-1].detail,
          f"carrier drop step flow: S2 seen, link back, ACK'd -> pass ({sim.steps[-1].detail[:90]})")
    sim = _SimBench(survive=True, drop=True, show_s2=False)
    check(not step_carrier_drop(sim, relink_s=1.0)
          and "S2 not seen" in sim.steps[-1].detail,
          "carrier drop step flow: responder never reaches S2 -> fail")
    sim = _SimBench(survive=True, drop=True, show_s2=False, log_s2=True)
    check(step_carrier_drop(sim, relink_s=1.0)
          and "vehicle log=True" in sim.steps[-1].detail
          and "t polls=False" in sim.steps[-1].detail,
          "carrier drop step flow: S2 only in the vehicle log, between polls -> pass")
    sim = _SimBench(survive=True, drop=True, relink=False)
    check(not step_carrier_drop(sim, relink_s=0.0)
          and "did not return" in sim.steps[-1].detail,
          "carrier drop step flow: link never comes back -> fail")
    sim = _SimBench(survive=True, drop=True, reboot_ok=False)
    check(not step_carrier_drop(sim, relink_s=1.0)
          and "reset not verified" in sim.steps[-1].detail,
          "carrier drop step flow: an unverified reset -> fail")

    # sweep step flow (R-60). The hops are stubbed: this checks the last part,
    # the link poll before the DISARM and the verdict.
    def sweep_sim(flat: int = 0, down: bool = False, relink_s: float = 3.0):
        sim = _SimBench(survive=True)
        sim.vs = sim.vr = 0

        def fake_hop(bench, src, dest, name):
            for log in (bench.veh, bench.stn):
                log.text += (f"[SC] contact rx hdr=5 pkt=9\n"
                             f"CFG: BW={dest[0]} SF=7 CR=5 nav={dest[1]}Hz pwr=2dBm\n")
            bench.flat_polls = flat
            bench.down = down
            return True

        real_hop = globals()["_one_hop"]
        try:
            globals()["_one_hop"] = fake_hop
            ok = step_sweep(sim, [((500, 10), 0)], relink_s=relink_s)
        finally:
            globals()["_one_hop"] = real_hop
        return sim, ok

    probe = _SimBench(survive=True, flat_polls=2)
    check(not link_is_active(probe)[0],
          "sweep step flow: one sample pair on a flat RX count reads the link as down")
    sim, ok = sweep_sim(flat=2)
    detail = sim.steps[-1].detail
    check(ok and "DISARM sent=True ACK'd=True" in detail and sim.vs == 4 and sim.vr == 4
          and "not ACK" not in detail and "restarted" not in detail,
          f"sweep step flow: first vehicle t pair flat, a later pair rises -> DISARM sent and pass ({detail[-60:]})")
    sim, ok = sweep_sim(down=True, relink_s=0.0)
    detail = sim.steps[-1].detail
    check(not ok and "link not up, DISARM not sent" in detail and sim.vs == 3
          and "not ACK" not in detail and "restarted" not in detail
          and "did not carry" not in detail,
          f"sweep step flow: link never comes up -> DISARM not sent, no 'not ACK'd' or 'session restarted' ({detail[-90:]})")

    # send_disarm takes only a seq-checked `[CMD] ACK'd (seq=N)` (R-60).
    sim = _SimBench(survive=True, d_reply="stale")
    sim.last_ack_seq = 1
    check(send_disarm(sim) == (False, None) and sim.last_ack_seq == 1,
          "send_disarm: only a stale 'ACK 350ms' screen row after the press -> not ACK'd")
    sim = _SimBench(survive=True, d_reply="skip")
    sim.last_ack_seq = 1
    check(send_disarm(sim) == (False, None) and sim.last_ack_seq == 1,
          "send_disarm: 'skip submit' after the press -> not submitted, no ACK")
    sim = _SimBench(survive=True)
    sim.vs = sim.vr = 1
    sim.last_ack_seq = 1
    check(send_disarm(sim) == (True, 2) and sim.last_ack_seq == 2,
          "send_disarm: [CMD] ACK'd (seq=2) after last seq 1 -> ACK'd, seq 2")
    sim = _SimBench(survive=True)
    sim.stn.text = "[CMD] ACK'd (seq=2)\n"
    sim.last_ack_seq = 2
    sim.ack = False
    check(send_disarm(sim) == (False, None),
          "send_disarm: only the ACK of an earlier seq (not newer) -> not ACK'd")
    check(disarm_ack_seq("[CMD] ACK'd (seq=1)\n", 255) == 1
          and disarm_ack_seq("[CMD] ACK'd (seq=255)\n", 1) is None
          and disarm_ack_seq("CMD: ARM/DISARM ACK 350ms\n", None) is None,
          "disarm_ack_seq: newer seq counts (8-bit wrap), older or the ms row does not")
    sim = _SimBench(survive=True, d_reply="stale")
    check(not step_reboot_one_end(sim, "vehicle", relink_s=1.0)
          and "not ACK" in sim.steps[-1].detail,
          "reboot step flow: a held 'ACK 350ms' row is not an ACK -> fail")
    ok_v, why_v = sweep_verdict(1, 1, 1, 1, {"vehicle": (250, 10), "station": (250, 10)},
                                (250, 10), True, True,
                                {"station": None, "vehicle": None},
                                {"station": None, "vehicle": None}, seqs=[1, None, 2])
    check(not ok_v and any("no ACK'd seq" in w for w in why_v),
          "sweep verdict: a baseline DISARM seq of None -> FAIL")

    # reboot_role on stand-in ports: a new logger, the other board untouched.
    import tempfile
    real_open, real_ports = open_cdc, attached_ports
    with tempfile.TemporaryDirectory() as tmp:
        try:
            globals()["open_cdc"] = lambda port: _FakeSerial()
            globals()["attached_ports"] = lambda: {"S1": "COM_NEW"}
            veh = PortLogger("veh", _FakeSerial(), os.path.join(tmp, "v.txt"))
            stn = PortLogger("stn", _FakeSerial(), os.path.join(tmp, "s.txt"))
            veh.start()
            stn.start()
            picks = {"vehicle": BoardPick("COM_V", "V1", "v"),
                     "station": BoardPick("COM_S", "S1", "s")}
            calls: list = []
            b = Bench(veh=veh, stn=stn, deadline=time.monotonic() + 5.0, picks=picks,
                      reboot_fn=lambda r, s, p: calls.append((r, s, p)) or True)
            b.stn_mark = 99
            why = b.reboot_role("station")
            check(why is None and calls == [("station", "S1", "COM_S")]
                  and b.stn is not stn and b.veh is veh and b.stn_mark == 0
                  and picks["station"].port == "COM_NEW"
                  and b.stn.path.endswith("s.reboot1.txt"),
                  f"reboot_role: resets only the named board, new logger and port ({why})")
            b2 = Bench(veh=veh, stn=b.stn, deadline=time.monotonic() + 5.0, picks=picks,
                       reboot_fn=lambda r, s, p: False)
            why = b2.reboot_role("station")
            check(why is not None and "not verified" in why,
                  "reboot_role: an unverified reset is reported")
            picks["vehicle"].serial = None
            b3 = Bench(veh=veh, stn=b2.stn, deadline=time.monotonic() + 5.0, picks=picks,
                       reboot_fn=lambda r, s, p: True)
            why = b3.reboot_role("vehicle")
            check(why is not None and "serial" in why,
                  "reboot_role: no USB serial -> refused before any reset")
            check(Bench(veh=veh, stn=stn, deadline=0.0).reboot_role("vehicle") is not None,
                  "reboot_role: no board picks -> refused")
            for lg in (veh, stn, b.stn, b2.stn):
                lg.stop()
        finally:
            globals()["open_cdc"] = real_open
            globals()["attached_ports"] = real_ports


def parse_args(argv: list[str]) -> argparse.Namespace:
    ap = argparse.ArgumentParser(
        description="Two-board radio-link bench (power, round trip, forced TX "
                    "timeout, preset hop and back)."
    )
    ap.add_argument("--commit", default=None,
                    help="commit sha; accepted for pre_push_gate.py --commit")
    ap.add_argument("--vehicle-port", default=None)
    ap.add_argument("--station-port", default=None)
    ap.add_argument("--vehicle-serial", default=None,
                    help="vehicle USB serial (default: boards.local.json)")
    ap.add_argument("--station-serial", default=None,
                    help="station USB serial (default: boards.local.json)")
    ap.add_argument("--include-125", action="store_true",
                    help="name the 125 kHz transits on the hop-back path as steps")
    ap.add_argument("--max-runtime", type=float, default=None,
                    help=f"overall deadline in seconds (default "
                         f"{DEFAULT_RUNTIME_S:.0f}, or {CHECKS_RUNTIME_S:.0f} "
                         f"with --checks)")
    ap.add_argument("--log-dir", default=None,
                    help="log directory (default <repo>/logs/radio_link_bench)")
    ap.add_argument("--self-check", action="store_true",
                    help="catalog, key-guard and parser checks only; opens no ports")
    ap.add_argument("--key-gap", type=float, default=0.45,
                    help="seconds between station/vehicle CLI keys")
    ap.add_argument("--mcu-reset", action="store_true",
                    help="reset the MCU of both boards with picotool reboot -f "
                         "before step 1 and verify each reset; sensors and "
                         "radio stay powered (the gate passes it)")
    ap.add_argument("--picotool", default="picotool",
                    help="picotool for --mcu-reset (the gate passes the "
                         "one in the bench key)")
    ap.add_argument("--record-key", default=None,
                    help="bench key; on a full 12/12 PASS write the rc-bench "
                         "note on it (the gate passes it for the push tip)")
    ap.add_argument("--record-base", default=None,
                    help="file with the gate's note lines for --record-key")
    ap.add_argument("--checks", default=None,
                    help="opt-in W2b checks after the default steps (comma list "
                         "or 'all'): " + ", ".join(CHECK_ORDER) + ". They are "
                         "not part of the gate run, and a run with them never "
                         "writes the 12/12 record")
    ap.add_argument("--reboot-ends", default="vehicle,station",
                    help="reboot-one-end: which board to reboot, vehicle, "
                         "station or both (default both, vehicle first)")
    ap.add_argument("--sweep", default=None,
                    help="sweep: BW/NAV:MS,... target presets and the dwell "
                         "after each (default: the next --sweep-hops presets "
                         "on the n path from 250/10)")
    ap.add_argument("--sweep-hops", type=int, default=SWEEP_HOPS,
                    help=f"sweep: hops of the default list (default {SWEEP_HOPS})")
    ap.add_argument("--sweep-dwell-ms", type=int, default=SWEEP_DWELL_MS,
                    help=f"sweep: dwell after each hop of the default list "
                         f"(default {SWEEP_DWELL_MS})")
    ap.add_argument("--false-lock-window", type=float, default=FALSE_LOCK_WINDOW_S,
                    help=f"false-lock: window in seconds (default "
                         f"{FALSE_LOCK_WINDOW_S:.0f})")
    ap.add_argument("--max-false-locks", type=int, default=None,
                    help="false-lock: fail when a board counts more false locks "
                         "than this (default: the count is recorded, not limited)")
    ap.add_argument("--vehicle-image", default=None,
                    help="flight-<hash> of the expected vehicle image "
                         "(the gate passes it); overrides the HEAD default")
    ap.add_argument("--station-image", default=None,
                    help="flight-<hash> of the expected station image "
                         "(the gate passes it); overrides the HEAD default")
    ap.add_argument("--expect-image", default=None,
                    help="override expected images: VEH=<hash>,STA=<hash> "
                         "(either role may be omitted; flight- prefix optional)")
    ap.add_argument("--image-verified-by-flash", nargs="?",
                    const="vehicle,station", default=None, metavar="ROLES",
                    help="skip the image check for these boards (vehicle, "
                         "station, or both). The pre-push gate passes this "
                         "after it has flashed and banner-verified the "
                         "boards. Standalone runs do the check by default.")
    args = ap.parse_args(argv)
    names = parse_checks(args.checks)
    if isinstance(names, str):
        ap.error(names)
    args.check_list = names
    verified = parse_verified_by_flash(args.image_verified_by_flash)
    if isinstance(verified, str):
        ap.error(verified)
    args.verified_by_flash = verified
    ends = parse_reboot_ends(args.reboot_ends)
    if isinstance(ends, str):
        ap.error(ends)
    args.reboot_ends = ends
    try:
        args.sweep_pairs = (parse_sweep(args.sweep) if args.sweep else
                            default_sweep(DEFAULT_PRESET, args.sweep_hops,
                                          args.sweep_dwell_ms))
    except ValueError as exc:
        ap.error(str(exc))
    if args.max_runtime is None:
        args.max_runtime = CHECKS_RUNTIME_S if names else DEFAULT_RUNTIME_S
    return args


def mcu_reset(picks: dict, picotool: str, reboot=None) -> str | None:
    """Reset the MCU of both boards (picotool reboot -f --ser), each a
    verified reset (scripts/warm_reboot_audit.reboot_step). Only the RP2350
    resets; sensors and radio stay powered. None on success, else the
    reason. ``reboot(role, serial, port) -> bool`` is for host tests."""
    for role in ("vehicle", "station"):
        if not picks[role].serial:
            return (f"{role}: no USB serial, so picotool cannot pick the "
                    f"board (name it in boards.local.json or --{role}-serial)")
    if reboot is None:
        reboot = picotool_reboot_fn(picotool)
    for role in ("vehicle", "station"):
        p = picks[role]
        if not reboot(role, p.serial, p.port):
            return f"{role} board {p.serial}: reset not verified (see above)"
    return None


def picotool_reboot_fn(picotool: str):
    """reboot(role, usb_serial, port) -> bool: one verified MCU reset with
    picotool reboot -f --ser, as scripts/warm_reboot_audit.reboot_step checks
    it (the port leaves the bus and comes back, and the banner uptime shows a
    new boot). Sensors and the radio stay powered."""
    import warm_reboot_audit as wra

    def reboot(role: str, ser: str, port: str) -> bool:
        board = wra.Board(port=port, usb_serial=ser)
        return wra.reboot_step(
            "mcu-reset", f"{role} picotool reboot -f", board,
            lambda: wra._popen([picotool, "reboot", "-f", "--ser", ser]),
            wra.PICOTOOL_TIMEOUT_S, wra.PICOTOOL_RESET_SETTLE_S)
    return reboot

def write_record(args: argparse.Namespace, steps: list, repo: str,
                 extra: list[str] | None = None,
                 image_err: str | None = None) -> str:
    """Write the PASS record when --record-key is set, the run is a full
    12/12 and the image of both boards matches the gate build. ``extra``:
    this script's record lines (image check, RSSI and SNR); None means no
    image check was done, so no record. Returns the line to print."""
    if getattr(args, "check_list", None):
        return ("record: not written (extra checks ran: --checks "
                + ",".join(args.check_list) + ")")
    passed = sum(1 for s in steps if s.ok)
    total = len(steps)
    if not bench_record.radio_full_pass(passed, total, args.include_125):
        return (f"record: not written ({passed}/{total}; only a full "
                f"{bench_record.RADIO_PASS} run without --include-125 writes it)")
    if not args.record_base:
        return "record: not written (--record-key needs --record-base)"
    if extra is None:
        return "record: not written (no image check of the two boards)"
    if image_err:
        return f"record: not written (image check: {image_err})"
    with open(args.record_base, encoding="utf-8") as f:
        base = [ln.rstrip("\r\n") for ln in f if ln.strip()]
    from pathlib import Path
    bench_record.write_note(Path(repo), args.record_key,
                            bench_record.radio_record_lines(base, extra))
    return (f"record: written on bench key {args.record_key[:12]} "
            f"({bench_record.NOTES_REF}, {bench_record.RADIO_PASS})")


def main(argv: list[str] | None = None) -> int:
    args = parse_args(sys.argv[1:] if argv is None else argv)
    if args.self_check:
        return run_self_check()

    if args.commit:
        print(f"commit: {args.commit}", flush=True)

    t_start = time.monotonic()
    deadline = t_start + args.max_runtime

    log_dir = args.log_dir or os.path.normpath(os.path.join(_HERE, "..", "logs", "radio_link_bench"))
    os.makedirs(log_dir, exist_ok=True)
    stamp = dt.datetime.now().strftime("%Y-%m-%d_%H%M%S")
    veh_path = os.path.join(log_dir, f"{stamp}_veh.txt")
    stn_path = os.path.join(log_dir, f"{stamp}_stn.txt")

    picks = resolve_boards(args)
    if isinstance(picks, str):
        print(f"STEP open-ports: FAIL  {picks}", flush=True)
        print("RESULT: 0/1 FAIL", flush=True)
        return 2
    if args.mcu_reset:
        why = mcu_reset(picks, args.picotool)
        if why:
            print(f"STEP open-ports: FAIL  MCU reset: {why}", flush=True)
            print("RESULT: 0/1 FAIL", flush=True)
            return 2
        print("MCU reset: both RP2350s reset by picotool (verified); "
              "sensors and radio stayed powered; no CLI key sent",
              flush=True)
        picks = resolve_boards(args)  # a port can move on re-enumeration
        if isinstance(picks, str):
            print(f"STEP open-ports: FAIL  after the MCU reset: {picks}",
                  flush=True)
            print("RESULT: 0/1 FAIL", flush=True)
            return 2
    veh_port, stn_port = picks["vehicle"].port, picks["station"].port
    print(picks["vehicle"].how, flush=True)
    print(picks["station"].how, flush=True)
    print(f"  vehicle {veh_port} -> {veh_path}", flush=True)
    print(f"  station {stn_port} -> {stn_path}", flush=True)

    veh_ser = None
    stn_ser = None
    veh = None
    stn = None
    bench = None
    try:
        try:
            veh_ser = open_cdc(veh_port)
            print(f"  {veh_port} open ok", flush=True)
        except (serial.SerialException, OSError, PermissionError) as exc:
            print(f"STEP open-ports: FAIL  vehicle {veh_port}: {exc}", flush=True)
            print("RESULT: 0/1 FAIL", flush=True)
            return 2
        try:
            stn_ser = open_cdc(stn_port)
            print(f"  {stn_port} open ok", flush=True)
        except (serial.SerialException, OSError, PermissionError) as exc:
            print(f"STEP open-ports: FAIL  station {stn_port}: {exc}", flush=True)
            print("RESULT: 0/1 FAIL", flush=True)
            return 2

        print(f"board_usb_serial: {picks['vehicle'].serial or 'unknown'}", flush=True)
        print(f"board_usb_serial: {picks['station'].serial or 'unknown'}", flush=True)

        veh = PortLogger("veh", veh_ser, veh_path)
        stn = PortLogger("stn", stn_ser, stn_path)
        veh.start()
        stn.start()
        bench = Bench(veh=veh, stn=stn, deadline=deadline, key_gap_s=args.key_gap,
                      picks=picks, picotool=args.picotool)
        bench.record("open-ports", True, f"vehicle {veh_port}, station {stn_port}")

        rc = run_bench(bench, args)
    finally:
        time.sleep(0.3)
        if bench is not None:
            # A W2b reboot check replaces a logger and its port: close the
            # current ones, not the ones the run opened.
            veh, stn = bench.veh, bench.stn
            veh_ser, stn_ser = veh.ser, stn.ser
        if veh is not None:
            veh.stop()
        if stn is not None:
            stn.stop()
        for ser in (veh_ser, stn_ser):
            if ser is not None:
                try:
                    ser.close()
                except OSError:
                    pass

    elapsed = time.monotonic() - t_start
    print(f"elapsed: {elapsed:.1f}s (budget {args.max_runtime:.0f}s)", flush=True)
    extra: list[str] | None = None
    image_err: str | None = None
    if bench is not None:
        skip = getattr(args, "verified_by_flash", set())
        seen = board_images(bench.veh.snapshot_text(), bench.stn.snapshot_text())
        want = expected_images(args)
        if skip == {"vehicle", "station"}:
            image_err, img_lines = None, [
                "image_check_radio: vehicle: skipped (verified by flash)",
                "image_check_radio: station: skipped (verified by flash)",
            ]
            for ln in img_lines:
                print(ln, flush=True)
        elif isinstance(want, str):
            print(f"image check: FAIL  {want}", flush=True)
            image_err, img_lines = want, []
            rc = 2
        else:
            image_err, hard, img_lines = image_check(seen, want, skip=skip)
            for ln in img_lines:
                print(ln, flush=True)
            if hard:
                print("image check: FAIL. A board does not run the expected "
                      "image, so this run would test another image. Setup "
                      f"fault: exit 2. {image_err}. Flash the expected build "
                      "and run again.", flush=True)
                rc = 2
        extra = [*img_lines, station_rf_line(bench.steps),
                 bench_record.VEHICLE_RF_LINE]
        print(extra[-2], flush=True)
        print(extra[-1], flush=True)
    if args.record_key and bench is not None:
        try:
            print(write_record(args, bench.steps if rc == 0 else [],
                               os.getcwd(), extra, image_err), flush=True)
        except (OSError, RuntimeError) as exc:
            print(f"record: NOT written: {exc}", flush=True)
            return 1
    return rc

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

    # Desk power rule on both boards. A wrong or unread value fails the run.
    # CLI t takes the station off the pad, so go back before link-up.
    if not step_power(bench, "power-2dBm"):
        return finish(bench, 1)
    if not _return_to_pad(bench):
        bench.record("link-up", False,
                     "station did not return to the ANSI pad after CLI t")
        return finish(bench, 1)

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
        return finish(bench, 1)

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
        return finish(bench, 1)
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
            return finish(bench, 1)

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
        return finish(bench, 1)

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
        return finish(bench, 1)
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
        return finish(bench, 1)

    # ------------------------------------------------------------------
    # Step: hop 250/10 -> 500/10, then hop back to 250/10
    # ------------------------------------------------------------------
    current = _read_vehicle_preset(bench) or (cfg0[:2] if cfg0 else None)
    if current is None:
        bench.record("hop-500/10", False, "could not read vehicle CFG via CLI t")
        return finish(bench, 1)
    if current != DEFAULT_PRESET:
        bench.log(
            f"  start preset is BW{current[0]} {current[1]}Hz, not 250/10; "
            f"hopping forward to 250/10 first"
        )
        if not _hop_until(bench, current, DEFAULT_PRESET, "setup-250/10",
                          name_125=args.include_125, setup=True):
            return finish(bench, 1)
        current = DEFAULT_PRESET

    if not _one_hop(bench, current, TARGET_HOP, "hop-500/10"):
        return finish(bench, 1)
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
        return finish(bench, 1)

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

    return finish(bench, 0 if all(s.ok for s in bench.steps) else 1)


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
def _vehicle_rx_age(bench: "Bench", first: str) -> tuple[str, float | None]:
    """Vehicle t has no last-RX age print. If the text already has one, use
    it. Otherwise take a second t and treat a rising RX packet count in
    under RX_FRESH_S as fresh (age = the interval, or a short stand-in
    when the second sample is instant, as in the self-check sim)."""
    age = last_rx_age_s(first)
    if age is not None:
        return first, age
    pk0 = last_pkts(first)
    instant = type(bench).__name__ == "_SimBench"
    t0 = time.monotonic()
    if not instant:
        time.sleep(min(1.0, bench.cap(1.0)))
    second = bench.vehicle_t()
    dt = time.monotonic() - t0
    if instant:
        dt = 0.2
    pk1 = last_pkts(second)
    if pk0 is not None and pk1 is not None and pk1 > pk0 and 0 <= dt < RX_FRESH_S:
        return second, dt
    return second, None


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
    return finish(bench, 0 if all(s.ok for s in bench.steps) else 1)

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


if __name__ == "__main__":
    sys.exit(main())
