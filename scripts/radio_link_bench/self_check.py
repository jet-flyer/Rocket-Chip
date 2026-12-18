"""Offline self-check suite (--self-check): parsers, W2b rules, and R-63 checks."""
from __future__ import annotations

import argparse
import os
import re
import time

import radio_link_bench.steps as _steps_mod
import radio_link_bench.transport as _transport_mod
from radio_link_bench.cli import parse_args, write_record
from radio_link_bench.constants import *  # noqa: F403
from radio_link_bench.log_audit import (
    dwell_check_board,
    finish_run,
    floor_check_board,
    floor_slack_ms,
    pad_rate_verdict,
    parse_board_log,
    reboot_check_board,
    uncounted_results,
)
from radio_link_bench.parsers import *  # noqa: F403
from radio_link_bench.steps import (
    _vehicle_rx_age,
    disarm_ack_seq,
    end_is_ready,
    link_is_active,
    send_disarm,
    step_carrier_drop,
    step_reboot_one_end,
    step_sweep,
)
from radio_link_bench.transport import (
    Bench,
    PortLogger,
    _reopen_cdc_with_retry,
    _stamp_chunk,
    attached_ports,
    open_cdc,
    resolve_boards,
)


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
    check(next_fit(5) == 6, "next_fit(5) == 6 (250/5 -> 500/10 SF8)")
    check(next_fit(6) == 7, "next_fit(6) == 7 (500/10 SF8 -> 500/5 SF9)")
    check(next_fit(7) == 0, "next_fit(7) == 0 (500/5 SF9 wrap -> 125/5)")
    path = hop_path((250, 10, 7), (250, 10, 7))
    check(
        path == [
            (500, 10, 7), (125, 2, 7), (250, 5, 7),
            (500, 10, 8), (500, 5, 9), (125, 5, 7), (250, 10, 7),
        ],
        f"hop-back path from 250/10/7: {path}",
    )
    check(hop_path((250, 10, 7), (500, 10, 7)) == [(500, 10, 7)], "250/10 -> 500/10 is one n")
    check(ord("b") in FORBIDDEN_KEYS and ord("K") in FORBIDDEN_KEYS, "forbidden b/B/k/K")
    check(ord("x") not in FORBIDDEN_KEYS and ord("D") not in FORBIDDEN_KEYS,
          "x and D remain allowed (pad menu / DISARM)")
    check(ord("n") not in FORBIDDEN_KEYS and ord("s") not in FORBIDDEN_KEYS,
          "s and n remain allowed (settings / next preset)")
    check(all(ord(c) not in FORBIDDEN_KEYS for c in "qozhtv"),
          "q o z h t v remain allowed (debug menu, help, radio status, dev mode)")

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
    run_r63_self_check(check)
    run_stage0a_self_check(check)

    passed = sum(1 for ok, _ in checks if ok)
    total = len(checks)
    print(f"RESULT: {passed}/{total} {'PASS' if passed == total else 'FAIL'}")
    return 0 if passed == total else 1


class _FakeSerial:
    """Serial stand-in for the self-check: no data, write/flush/close safe."""

    def read(self, _n: int = 1) -> bytes:
        time.sleep(0.01)
        return b""

    def write(self, data: bytes) -> int:
        return len(data)

    def flush(self) -> None:
        pass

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
    check(has_copp_lock("COP-P: sync  N(R)=0 V(S)=1 V(R)=1  MAC A/s60\n")
          and has_copp_lock("Air: starcom  COP-P sync  N(R)=0 V(S)=0 V(R)=0  MAC A/s60  nav"),
          "copp: has_copp_lock accepts current 'COP-P sync' format")
    c_sync = last_copp("COP-P: sync  N(R)=1 V(S)=2 V(R)=3  MAC A/s50\n")
    check(c_sync is not None and c_sync.heard and c_sync.nr == 1 and c_sync.vs == 2 and c_sync.vr == 3,
          "copp: last_copp parses current 'COP-P: sync' format")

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

    check(parse_hop_pair("500/10:3000") == ((500, 10, 7), 3000)
          and parse_hop_pair("500/10/8:3000") == ((500, 10, 8), 3000)
          and parse_hop_pair("500/5/9:3000") == ((500, 5, 9), 3000)
          and parse_sweep("500/10:100, 125/2:0") == [((500, 10, 7), 100), ((125, 2, 7), 0)],
          "sweep: pairs parse")
    for bad in ("500/10", "125/10:1", "300/10:1", "500/10/9:1", "x"):
        try:
            parse_hop_pair(bad)
            check(False, f"sweep: bad pair {bad!r} is refused")
        except ValueError:
            check(True, f"sweep: bad pair {bad!r} is refused")
    d = default_sweep(DEFAULT_PRESET, 20, 3000)
    check(len(d) == 20 and d[0][0] == (500, 10, 7) and d[1][0] == (125, 2, 7)
          and all(p not in SKIP_FIT for p, _ in d) and all(ms == 3000 for _, ms in d),
          "sweep: the default list is 20 forward n presses and skips 125/10")
    pr = sweep_presses(DEFAULT_PRESET, [((250, 10, 7), 500)])
    check(pr == [((500, 10, 7), 0), ((125, 2, 7), 0), ((250, 5, 7), 0),
                 ((500, 10, 8), 0), ((500, 5, 9), 0), ((125, 5, 7), 0),
                 ((250, 10, 7), 500)], "sweep: transit presses dwell 0, the target dwells")
    check(len(sweep_presses(DEFAULT_PRESET, default_sweep(DEFAULT_PRESET, 20, 1))) == 20,
          "sweep: a list of next presets is one press each")
    fin = {"vehicle": (250, 10, 7), "station": (250, 10, 7)}
    sb, sa = pair(tline(0, 3), tline(3, 0)), pair(tline(0, 4), tline(4, 0))
    ok, why = sweep_verdict(20, 20, 20, 21, fin, (250, 10, 7), True, True, sb, sa)
    check(ok, "sweep verdict: all hops, contact lines, CFG, link, ACK -> pass")
    ok, why = sweep_verdict(20, 19, 20, 20, fin, (250, 10, 7), True, True, sb, sa)
    check(not ok, "sweep verdict: a hop short -> fail")
    ok, why = sweep_verdict(20, 20, 19, 20, fin, (250, 10, 7), True, True, sb, sa)
    check(not ok and any("vehicle: 19 contact" in w for w in why),
          "sweep verdict: a board with fewer contact lines than retunes -> fail")
    ok, why = sweep_verdict(20, 20, 20, 20, {"vehicle": (250, 10, 7), "station": (500, 10, 7)},
                            (250, 10, 7), True, True, sb, sa)
    check(not ok and any("station: CFG" in w for w in why),
          "sweep verdict: a board on another preset at the end -> fail")
    ok, _ = sweep_verdict(20, 20, 20, 20, fin, (250, 10, 7), False, True, sb, sa)
    check(not ok, "sweep verdict: link not active after the last hop -> fail")
    ok, _ = sweep_verdict(20, 20, 20, 20, fin, (250, 10, 7), True, False, sb, sa)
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
    src_text = open(os.path.abspath(_steps_mod.__file__), encoding="utf-8").read()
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
                             f"CFG: BW={dest[0]} SF={dest[2]} CR=5 nav={dest[1]}Hz pwr=2dBm\n")
            bench.flat_polls = flat
            bench.down = down
            return True

        real_hop = _steps_mod.__dict__["_one_hop"]
        try:
            _steps_mod.__dict__["_one_hop"] = fake_hop
            ok = step_sweep(sim, [((500, 10, 7), 0)], relink_s=relink_s)
        finally:
            _steps_mod.__dict__["_one_hop"] = real_hop
        return sim, ok

    probe = _SimBench(survive=True, flat_polls=2)
    check(not link_is_active(probe)[0],
          "sweep step flow: one sample pair on a flat RX count reads the link as down")

    # R-46: _vehicle_rx_age polls past one station E49 cycle before failing.
    class _RxStepBench:
        def __init__(self, counts: list[int], dt_step: float = 0.05) -> None:
            self._counts = counts
            self._dt = dt_step
            self._idx = 0

        def cap(self, seconds: float) -> float:
            return min(seconds, self._dt)

        def remain(self) -> float:
            return 100.0

        def vehicle_t(self) -> str:
            i = min(self._idx, len(self._counts) - 1)
            self._idx += 1
            return (
                "TX: 10 sent  0 fail  tx=idle\n"
                f"RX: {self._counts[i]} pkts  0 CRC err\n"
                "COP-P: lock  N(R)=0 V(S)=0 V(R)=3  MAC A/s60\n"
            )

    t1, age1 = _vehicle_rx_age(_RxStepBench([10, 12]), _RxStepBench([10, 12]).vehicle_t())
    check(age1 is not None and 0 <= age1 < RX_FRESH_S and "RX: 12 pkts" in t1,
          "R-46: immediate vehicle RX rise returns fresh age")
    b_delay = _RxStepBench([10, 10, 13], dt_step=0.05)
    t2, age2 = _vehicle_rx_age(b_delay, b_delay.vehicle_t(),
                               step_s=0.05, max_wait_s=0.5)
    check(age2 is not None and 0 <= age2 < RX_FRESH_S and "RX: 13 pkts" in t2,
          "R-46: delayed vehicle RX rise across station E49 cycle still returns fresh age")
    b_dead = _RxStepBench([10, 10, 10, 10, 10], dt_step=0.05)
    _, age3 = _vehicle_rx_age(b_dead, b_dead.vehicle_t(),
                              step_s=0.05, max_wait_s=0.16)
    check(age3 is None,
          "R-46: flat vehicle RX across full wait window returns None")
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
          and disarm_ack_seq("[CMD] DENIED (seq=4)\n", 3) == 4
          and disarm_ack_seq("[CMD] DENIED (seq=2)\n", 3) is None
          and disarm_ack_seq("CMD: ARM/DISARM ACK 350ms\n", None) is None,
          "disarm_ack_seq: newer ACK'd/DENIED seq counts (8-bit wrap), older or the ms row does not")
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
    real_open, real_ports = _transport_mod.open_cdc, _transport_mod.attached_ports
    with tempfile.TemporaryDirectory() as tmp:
        try:
            _transport_mod.open_cdc = lambda port: _FakeSerial()
            _transport_mod.attached_ports = lambda: {"S1": "COM_NEW"}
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
            _transport_mod.open_cdc = real_open
            _transport_mod.attached_ports = real_ports


def run_r63_self_check(check) -> None:
    """R-63 item 8 script cases (plan C3 tests T5 to T13): LINK plcw_tx, the PLCW
    floor, span ends, reboot, zero lines, dwell and events lost, pad rate, and the
    output of an uncounted failure."""
    import contextlib
    import io
    from types import SimpleNamespace

    # T5: LINK_RE with and without plcw_tx.
    old = ("LINK delivered=5 missing=1 crc_fail=2 copp_rtx=3 air_ms=4 "
           "air_bytes=6 copp_sync_loss=7")
    new = old + " plcw_tx=9"
    got_new, got_old = last_link(new + "\n"), last_link(old + "\n")
    check(got_new is not None and got_new.get("plcw_tx") == 9
          and got_new["copp_sync_loss"] == 7,
          "R-63 T5: a LINK line with plcw_tx=9 parses, last_link has plcw_tx 9")
    check(got_old is not None and "plcw_tx" not in got_old
          and got_old["copp_sync_loss"] == 7 and len(got_old) == 7,
          "R-63 T5: a baseline LINK line without plcw_tx still parses (no plcw_tx key)")

    def floor(*lines: str) -> list[str]:
        return floor_check_board("vehicle", parse_board_log(["\n".join(lines) + "\n"]))

    def enter(t: int, st: int = 50) -> str:
        return f"[SC] MAC enter S{st} t={t}"

    def plcw(t: int) -> str:
        return f"[SC] plcw tx t={t}"

    def dwell(t: int, d: int = 1700, sd: int = 1700) -> str:
        return f"[SC] s50 dwell={d} sd={sd} t={t} y=0"

    cfg250 = "CFG: BW=250 SF=7 CR=5 nav=10Hz pwr=2dBm"
    cfg125 = "CFG: BW=125 SF=7 CR=5 nav=5Hz pwr=2dBm"

    # T6: plain pass and fail.
    check(floor(enter(0), plcw(10), dwell(1700), enter(2000), plcw(2010), dwell(3700)) == [],
          "R-63 T6: a PLCW at the next contact's start, due in the receive period, passes (B)")
    check(floor(cfg250, enter(0), plcw(10), plcw(1800), dwell(3500)) == [],
          "R-63 T6: the next plcw tx inside due + slack in a proven span passes (A)")
    miss = floor(cfg250, enter(0), plcw(10), plcw(1900), dwell(3500))
    check(len(miss) == 1 and "check A" in miss[0],
          "R-63 T6: the next plcw tx later than due + slack in a proven span fails (A)")
    miss = floor(cfg250, enter(0), plcw(10), dwell(1700), enter(2000), plcw(2200), dwell(3700))
    check(len(miss) == 1 and "check B" in miss[0],
          "R-63 T6: a first PLCW later than the next enter + slack fails (B)")

    # T7: the preset hop between the last plcw tx and the judged line.
    check(len(floor(cfg250, enter(0), plcw(10), plcw(1960), plcw(3600), dwell(5400))) == 1,
          "R-63 T7: 250 kHz only: slack 140 ms, a plcw tx at due + 250 ms fails")
    check(floor(cfg250, enter(0), plcw(10), cfg125, plcw(1960), plcw(3600), dwell(5400)) == [],
          "R-63 T7: a hop 250 -> 125 kHz after the last plcw tx uses slack 268 ms: passes")
    check((floor_slack_ms(125), floor_slack_ms(250), floor_slack_ms(500)) == (268, 140, 76),
          "R-63 T7: slack is 268 / 140 / 76 ms at 125 / 250 / 500 kHz")

    # T8: each way a span ends. A due time after the board left S50 and before the
    # next MAC enter S50 is judged by check B: the plcw tx at 2900 would fail
    # check A (limit 1850) and passes check B (next enter 3000, limit 3140).
    ends = {"MAC enter S60": enter(1500, 60), "MAC enter S61": enter(1500, 61),
            "MAC enter S62": enter(1500, 62), "MAC E49 S51": "[SC] MAC E49 S51 t=1500",
            "the next MAC enter S50": enter(3000)}
    for name, end in ends.items():
        tail = [] if name == "the next MAC enter S50" else [enter(3000)]
        ok_late = floor(cfg250, enter(0), plcw(10), end, *tail, plcw(2900), dwell(4700))
        bad = floor(cfg250, enter(0), plcw(10), end, *tail, plcw(3200), dwell(4700))
        check(ok_late == [] and len(bad) == 1 and "check B" in bad[0],
              f"R-63 T8: a span ended by {name}: judged by check B (2900 passes, 3200 fails)")
    check(floor(cfg250, enter(0), plcw(10), dwell(1700)) == []
          and floor(cfg250, enter(0), plcw(10)) == [],
          "R-63 T8: a span ended by the dwell line, or by the end of the log, with no later enter: passes")
    check(len(floor(cfg250, enter(0), plcw(10), dwell(3500))) == 1
          and floor(cfg250, enter(0), plcw(10), enter(1500, 62)) == [],
          "R-63 T8: the same times fail with the dwell line (A) and pass with only a state line (B)")
    # A station reboot step (carrier-drop), from the reboot-90d227ff vehicle log: the
    # vehicle cycles S50 -> S62 -> S61 -> S60 -> S51 -> S50 with the due times in the
    # receive periods, and prints token pass limit later. It must not fail.
    veh = [cfg250, enter(13156), plcw(13170), enter(14896, 62), enter(14926, 61),
           enter(14957, 60), "[SC] MAC E49 S51 t=15026", enter(15090), plcw(15104),
           enter(16877, 62), enter(16917, 61), enter(16956, 60),
           "[SC] MAC E49 S51 t=17017", enter(17077), plcw(17091),
           enter(18806, 62), enter(18856, 61), enter(18908, 60),
           "[SC] MAC E49 S51 t=18986", "[SC] token pass limit, back to hail",
           enter(19700), plcw(19710), dwell(21400)]
    check(floor(*veh) == [],
          "R-63 T8: a station reboot step (S62/S51 cycles, token pass limit): judged by B, no fail")

    # T9: reboot (revision 6e, 6.3).
    banner = "  RocketChip 0.16.3-dev flight-abc1234"

    def reboot(*texts: str) -> tuple[BoardLog, list[str]]:
        lg = parse_board_log(["\n".join(x) + "\n" for x in texts])
        return lg, reboot_check_board("vehicle", lg)

    lg, rb = reboot([banner, enter(0), plcw(3000), enter(50), plcw(400), dwell(1750)])
    check(rb == ["vehicle rebooted mid-run at t=50"] and len(lg.segments) == 2
          and floor_check_board("vehicle", lg) == [],
          "R-63 T9: t going backwards inside one file: 'vehicle rebooted mid-run at t=50', state reset")
    lg, rb = reboot([banner, enter(0), plcw(10), dwell(1700), banner, enter(2000),
                     plcw(2010), dwell(3700)])
    check(rb == [] and len(lg.notes) == 1 and len(lg.segments) == 1,
          "R-63 T9: a second banner without t going backwards is a note, reboot check PASS")
    lg, rb = reboot([banner, enter(0), plcw(10)],
                    [">>> b'h'", "  h  help", enter(100), plcw(110), dwell(1800)])
    check(rb == [] and lg.notes == [] and len(lg.segments) == 2
          and floor_check_board("vehicle", lg) == [],
          "R-63 T9: a .rebootN.txt that starts with no banner is its planned reboot: PASS")
    lg, rb = reboot(["[I2C] POR=1", banner, "[SC] hail ok", enter(100), plcw(110), dwell(1800)])
    check(rb == [] and lg.notes == [] and len(lg.segments) == 1,
          "R-63 T9: the --mcu-reset banner at the start of the base file: PASS")
    lg, rb = reboot([banner, enter(100), plcw(100), dwell(1800, 1700), enter(1800)])
    check(rb == [] and len(lg.segments) == 1,
          "R-63 T9: an equal t inside one file is not a reboot: PASS")
    lg, rb = reboot([banner, enter(9000), plcw(9010)],
                    ["=== Ground Station ===", "Pkts: 0", banner, enter(100), plcw(110), dwell(1800)])
    check(rb == [] and lg.notes == [] and len(lg.segments) == 2,
          "R-63 T9: a lower t at the start of a new reboot file is not compared with the last file: PASS")

    # T10: zero lines.
    miss = floor(enter(0), dwell(1700))
    check(any("no plcw tx lines" in m for m in miss),
          "R-63 T10: S50 reached with no plcw tx lines fails: no plcw tx lines")
    log = parse_board_log([enter(0) + "\n" + plcw(10) + "\n"])
    check(any("no s50 dwell lines" in m for m in dwell_check_board("vehicle", log)),
          "R-63 T10: S50 reached with no s50 dwell lines fails: no s50 dwell lines")
    check(floor("[SC] hail ok") == []
          and dwell_check_board("vehicle", parse_board_log(["[SC] hail ok\n"])) == [],
          "R-63 T10: a board that never reached S50 has nothing to fail")

    # T11: dwell upper bound (sd + slack + 10 ms, sd from the line) and events lost.
    cfg500 = "CFG: BW=500 SF=7 CR=5 nav=20Hz pwr=2dBm"

    def dwell_fails(cfg: str, d: int, sd: int) -> list[str]:
        return dwell_check_board("vehicle", parse_board_log(
            ["\n".join([cfg, enter(0), plcw(10), dwell(d, d, sd)]) + "\n"]))

    for who, cfg, sd, lim in (("station", cfg250, 65, 215), ("station", cfg125, 65, 343),
                              ("vehicle", cfg250, 1700, 1850), ("vehicle", cfg500, 1700, 1786),
                              ("another sd,", cfg250, 100, 250)):
        bw = CFG_RE.search(cfg).group(1)
        over = dwell_fails(cfg, lim + 1, sd)
        check(dwell_fails(cfg, lim, sd) == [] and len(over) == 1
              and f"over limit {lim} ms" in over[0],
              f"R-63 T11: {who} sd={sd} at {bw} kHz: limit {lim} ms; a dwell of {lim} passes, {lim + 1} fails")
    no_sd = dwell_check_board("vehicle", parse_board_log(
        ["\n".join([enter(0), plcw(10), "[SC] s50 dwell=1700 t=1700 y=0"]) + "\n"]))
    check(any("s50 dwell line without sd at t=1700 ms" in f for f in no_sd),
          "R-63 T11: a dwell line without sd (the older form) fails the dwell check")
    miss = floor(enter(0), plcw(10), "[SC] MAC events lost n=3", dwell(1700))
    check(len(miss) == 1 and "events lost" in miss[0],
          "R-63 T11: a [SC] MAC events lost line fails the floor check")

    # T11a: the exact dwell FAIL text, printed through the uncounted output.
    veh_txt = "\n".join([cfg250, enter(0), plcw(10), dwell(1851, 1851, 1700)]) + "\n"
    stn_txt = "\n".join([cfg125, enter(0), plcw(10), dwell(344, 344, 65)]) + "\n"
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        finish_run(SimpleNamespace(steps=[Step(f"s{i}", True) for i in range(12)]), 0,
                   uncounted_results([veh_txt], [stn_txt]))
    lines = out.getvalue().splitlines()
    for n, m in ((1851, 1850), (344, 343)):
        want = (f"s50 dwell check: FAIL. S50 dwell {n} ms over limit {m} ms; a MAC-queue frame "
                f"(SET V(R), RNMD) is a legal cause, check the log")
        check(want in lines, f"R-63 T11a: the dwell FAIL line is exactly the plan text ({n} over {m})")

    # T12: adaptive pre-hop steady-state pad rate. Pkts lines carry the host stamp of their chunk.
    def hms(sec: float) -> str:
        whole = int(sec)
        return (f"[{whole // 3600 % 24:02d}:{whole // 60 % 60:02d}:{whole % 60:02d}."
                f"{int(round((sec - whole) * 1000)):03d}]")

    def pad_log(end_off: float, count: int, start: float = 70000.0,
                extra_lines: list[str] | None = None) -> str:
        rows = [f"{hms(start)} Pkts: 2      CRC: 0     Last: 0.0s"]
        rows += ["Pkts: 3      CRC: 0     Last: 0.0s",
                 f"{hms(start + 7)} CLI poll (no Pkts here)",
                 f"{hms(start + end_off)} Pkts: {count}     CRC: 0"]
        if extra_lines:
            rows += extra_lines
        return "\n".join(rows) + "\n"

    ok, detail = pad_rate_verdict([pad_log(15.0, 2 + round(9.6 * 15.0))])
    check(ok and "9.6" in detail and "nav=10Hz" in detail,
          f"R-63 T12: steady-state 9.6/s passes at default 10 Hz ({detail})")
    ok, detail = pad_rate_verdict([pad_log(15.0, 2 + 90)])
    check(not ok and "6.0" in detail,
          f"R-63 T12: low rate 6.0/s fails ({detail})")
    ok, detail = pad_rate_verdict([pad_log(15.0, 2 + 180)])
    check(not ok and "12.0" in detail,
          f"R-63 T12: over-band rate 12.0/s fails ({detail})")
    ok, detail = pad_rate_verdict([pad_log(6.0, 2 + 57)])
    check(not ok and "too short" in detail,
          f"R-63 T12: short pre-hop window fails ({detail})")
    hop_tail = [f"{hms(70016.0)} [SC] COMM_CHANGE queued idx=3",
                f"{hms(70045.0)} Pkts: 180     CRC: 0"]
    ok, detail = pad_rate_verdict([pad_log(15.0, 2 + round(9.6 * 15.0), extra_lines=hop_tail)])
    check(ok and "in 15.000 s" in detail,
          f"R-63 T12: stops before first COMM_CHANGE hop ({detail})")
    cfg_after_hop = [f"{hms(70016.0)} [SC] COMM_CHANGE queued idx=3",
                     f"{hms(70017.0)} CFG: BW=250 SF=7 CR=5 nav=20Hz pwr=2dBm"]
    ok, detail = pad_rate_verdict(
        [pad_log(15.0, 2 + round(19.0 * 15.0), extra_lines=cfg_after_hop)])
    check(not ok, f"R-63 T12: 19.0/s fails at default 10 Hz when CFG=20Hz is post-hop ({detail})")
    ok, detail = pad_rate_verdict(
        [f"{hms(69999.0)} CFG: BW=250 SF=7 CR=5 nav=20Hz pwr=2dBm\n"
         + pad_log(15.0, 2 + round(19.0 * 15.0))])
    check(ok and "19.0" in detail and "nav=20Hz" in detail,
          f"R-63 T12: adapts band to parsed boot nav=20Hz ({detail})")
    rb = f"{hms(70010.0)} === RocketChip Ground Station ===\nPkts: 0\n"
    ok, detail = pad_rate_verdict([pad_log(15.0, 2 + round(9.6 * 15.0)), rb])
    check(not ok and "station reboot step inside" in detail and "/s" not in detail,
          f"R-63 T12: a station .rebootN.txt starting inside the window fails with no rate ({detail})")
    rb_late = f"{hms(70050.0)} === RocketChip Ground Station ===\nPkts: 0\n"
    ok, _detail = pad_rate_verdict([pad_log(15.0, 2 + round(9.6 * 15.0)), rb_late])
    check(ok, "R-63 T12: a station .rebootN.txt starting after the window does not matter")
    mac_i_log = "\n".join([
        f"{hms(70000.0)} Pkts: 10     CRC: 0     Last: 0.0s",
        f"{hms(70000.0)} Air: starcom  COP-P waiting  MAC I/s1",
        f"{hms(70004.0)} Pkts: 20     CRC: 0     Last: 2.0s",
        f"{hms(70004.0)} Air: starcom  COP-P waiting  MAC I/s1",
        f"{hms(70006.0)} Pkts: 21     CRC: 0     Last: 0.0s",
        f"{hms(70006.0)} Air: starcom  COP-P lock  N(R)=0 V(S)=0 V(R)=0  MAC A/s60  nav",
        f"{hms(70018.0)} Pkts: {21 + 114}     CRC: 0     Last: 0.0s",
        f"{hms(70018.0)} Air: starcom  COP-P lock  N(R)=0 V(S)=0 V(R)=0  MAC A/s60  nav",
    ]) + "\n"
    ok, detail = pad_rate_verdict([mac_i_log])
    check(ok and "9.500/s" in detail and "12.000 s" in detail,
          f"R-63 T12: excludes pre-session MAC I/ lines from active rate ({detail})")

    # T13: an uncounted miss prints its FAIL line and exits 1 with no RESULT line.
    def run_finish(steps, results):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            rc = finish_run(SimpleNamespace(steps=steps), 0, results)
        return rc, out.getvalue()

    twelve = [Step(f"s{i}", True) for i in range(12)]
    fail_res = [("plcw floor", False, "vehicle: check A: plcw tx at t=1 ms"),
                ("s50 dwell", True, "ok"), ("pad rate", True, "7.650/s")]
    rc, out = run_finish(twelve, fail_res)
    check(rc == 1 and "plcw floor check: FAIL. vehicle: check A" in out
          and "RESULT:" not in out,
          "R-63 T13: an uncounted floor miss prints 'plcw floor check: FAIL. ...', exit 1, no RESULT line")
    for name in ("s50 dwell", "pad rate", "reboot"):
        res = [(n, True, "ok") for n in ("plcw floor", "s50 dwell", "pad rate", "reboot")]
        res = [(n, n != name, "bad" if n == name else d) for n, _o, d in res]
        rc, out = run_finish(twelve, res)
        check(rc == 1 and f"{name} check: FAIL. bad" in out and "RESULT: 12/12" not in out,
              f"R-63 T13: an uncounted {name} miss gives exit 1 and no 'RESULT: 12/12 FAIL'")
    res = uncounted_results(["\n".join([banner, enter(0), plcw(3000), enter(50), plcw(400)]) + "\n"],
                            ["[SC] hail ok\n"])
    rc, out = run_finish(twelve, res)
    check(rc == 1 and "reboot check: FAIL. vehicle rebooted mid-run at t=50" in out.splitlines()
          and "RESULT:" not in out,
          "R-63 T13: an unplanned reboot prints 'reboot check: FAIL. vehicle rebooted mid-run at t=50', exit 1")
    rc, out = run_finish(twelve, [(n, True, "ok") for n in ("plcw floor", "s50 dwell", "pad rate", "reboot")])
    check(rc == 0 and "RESULT: 12/12 PASS" in out and "reboot check: PASS. ok" in out,
          "R-63 T13: all four uncounted checks pass: PASS lines, then RESULT: 12/12 PASS")
    bad_steps = twelve[:11] + [Step("s11", False, "x")]
    rc, out = run_finish(bad_steps, fail_res)
    check(rc == 1 and "RESULT: 11/12 FAIL" in out and "check:" not in out,
          "R-63 T13: a counted step failure still runs finish() as before")

    # Step 2c relay-forward bench helpers
    a_relay = parse_args(["--relay-bench"])
    check(a_relay.relay_bench and a_relay.relay_timeout == 35.0,
          "relay-bench: CLI flag and default timeout")
    sample_relay_t = (
        "RX: 3 pkts  seq=0  -61dBm  6dB SNR  0 CRC err\n"
        "    last=0.5s ago  tx=idle\n"
        "    relayed=2\n"
        "  tx_start=2  tx_done=2\n"
        "  tx_busy_drop=0  tx_hold_replace=0  tx_start_fail=0\n"
        "RATE_HZ window_s=48 (Hz = n / window_s)\n"
        "  tx_start=0.3 tx_done=0.3\n"
    )
    st_ok = parse_relay_status(sample_relay_t)
    check(st_ok == {"rx": 3, "tx": 2, "tx_fail": 0, "relayed": 2},
          "relay-bench: parse_relay_status extracts rx/tx_done/tx_start_fail/relayed")
    sample_relay_legacy = "RX: 3 pkts\nTX: 2 sent  0 fail\n    relayed=2\n"
    check(parse_relay_status(sample_relay_legacy) == {"rx": 3, "tx": 2, "tx_fail": 0, "relayed": 2},
          "relay-bench: parse_relay_status supports TX: sent fallback")
    check(parse_relay_status("RX: 3 pkts\nTX: 2 sent  0 fail\n") is None,
          "relay-bench: parse_relay_status returns None without relayed=")
    ok_r, d_r = relay_forward_verdict(st_ok, sample_relay_t)
    check(ok_r and "relayed=2" in d_r,
          "relay-bench: verdict passes when rx>=1, relayed>=1, tx>=1, fail=0")
    check(not relay_forward_verdict({"rx": 2, "tx": 0, "tx_fail": 0, "relayed": 0}, "")[0],
          "relay-bench: verdict fails when relayed=0")
    check(not relay_forward_verdict({"rx": 2, "tx": 1, "tx_fail": 1, "relayed": 1}, "")[0],
          "relay-bench: verdict fails when tx_fail!=0")
    check(not relay_forward_verdict(None, "")[0],
          "relay-bench: verdict fails when status is None")
    check(not relay_forward_verdict(st_ok, "Q_ASSERT failed")[0],
          "relay-bench: verdict fails on Q_ASSERT")

    reopen_attempts = {"n": 0}
    def fake_open(p: str):
        reopen_attempts["n"] += 1
        if reopen_attempts["n"] < 3:
            raise FileNotFoundError(2, "transient", p)
        return f"ser:{p}"
    re_port, re_ser = _reopen_cdc_with_retry(
        BoardPick("COM7", "BEC71B8EDC6AEBD1", "test"),
        attempts=4,
        delay_s=0.0,
        open_fn=fake_open,
        ports_fn=lambda: {"BEC71B8EDC6AEBD1": "COM8"},
        sleep_fn=lambda _s: None,
    )
    check(re_port == "COM8" and re_ser == "ser:COM8" and reopen_attempts["n"] == 3,
          "reopen retry: recovers after transient FileNotFoundError on re-enumerated port")

    raised = False
    try:
        _reopen_cdc_with_retry(
            BoardPick("COM7", "BEC71B8EDC6AEBD1", "test"),
            attempts=2,
            delay_s=0.0,
            open_fn=lambda p: (_ for _ in ()).throw(PermissionError("busy")),
            ports_fn=lambda: {},
            sleep_fn=lambda _s: None,
        )
    except PermissionError:
        raised = True
    check(raised, "reopen retry: raises last error after exhausting attempts")

    class ClosedStub:
        is_open = False
    check(link_is_active(type("ClosedBench", (), {"veh": ClosedStub(), "stn": ClosedStub()})()) == (False, {}),
          "link_is_active: returns (False, {}) when logger is closed")


def run_stage0a_self_check(check) -> None:
    """Stage 0A negative tests for defects D1, D2, D4, D5."""
    import tempfile

    # D1: live counter advancement helpers (no sticky COP-P or tx1>0 bypass)
    check(not station_pkts_advanced(5, 5) and not station_pkts_advanced(None, 0)
          and not station_pkts_advanced(5, None),
          "Stage 0A D1: flat or missing station Pkts fails")
    check(station_pkts_advanced(5, 6) and station_pkts_advanced(None, 1),
          "Stage 0A D1: rising station Pkts passes")
    check(not vehicle_tx_advanced(10, 10) and not vehicle_tx_advanced(None, 5)
          and not vehicle_tx_advanced(10, None),
          "Stage 0A D1: flat or missing vehicle TX fails (even when tx1 > 0)")
    check(vehicle_tx_advanced(10, 11),
          "Stage 0A D1: rising vehicle TX passes")
    cfg_ok = (500, 10, 2)
    cfg_wrong = (250, 10, 2)
    check(not hop_resume_ok(cfg_ok, cfg_ok, (500, 10), 10, 10, 20, 21),
          "Stage 0A D1: hop_resume_ok rejects frozen vehicle TX even when CFG matches")
    check(not hop_resume_ok(cfg_ok, cfg_ok, (500, 10), 10, 11, 20, 20),
          "Stage 0A D1: hop_resume_ok rejects frozen station RX even when CFG matches")
    check(not hop_resume_ok(cfg_wrong, cfg_ok, (500, 10), 10, 11, 20, 21),
          "Stage 0A D1: hop_resume_ok rejects mismatched CFG")
    check(hop_resume_ok(cfg_ok, cfg_ok, (500, 10), 10, 11, 20, 21),
          "Stage 0A D1: hop_resume_ok passes only when CFG matches and TX+RX rise")

    # D2: live R-63 check fails when SC trace never produced S50 entries
    res_no_sc = uncounted_results([""], [""], require_s50=True)
    by_name = {n: ok for n, ok, _ in res_no_sc}
    check(by_name.get("plcw floor") is False and by_name.get("s50 dwell") is False,
          "Stage 0A D2: require_s50=True fails plcw floor and s50 dwell when S50 is absent")

    # D4: line-boundary stamping, multi-event line parsing, raw byte mark()
    s1, bol = _stamp_chunk(b"[SC] s50 dwell=17", True, "01:02:03.456")
    s2, bol = _stamp_chunk(b"20 sd=1700 t=100 y=0\n", bol, "01:02:03.789")
    combined = (s1 + s2).decode("utf-8")
    check(combined == "[01:02:03.456] [SC] s50 dwell=1720 sd=1700 t=100 y=0\n" and bol,
          f"Stage 0A D4: split-read chunk only stamps at BOL ({combined!r})")
    lg_multi = parse_board_log(["[SC] plcw tx t=10 [SC] MAC enter S50 t=10\n"])
    check(lg_multi.plcw_lines == 1 and lg_multi.s50_enters == 1,
          "Stage 0A D4: parse_board_log keeps multiple events on one line")

    with tempfile.TemporaryDirectory() as tmp:
        lg = PortLogger("stn", _FakeSerial(), os.path.join(tmp, "s.txt"))
        lg.raw.extend(b"\x1b[32mbefore ")
        mk = lg.mark()
        lg.raw.extend(b"[CMD] ACK'd (seq=7)\n")
        tail = lg.snapshot_from(mk)
        check(tail == "[CMD] ACK'd (seq=7)\n",
              f"Stage 0A D4: raw-byte mark() handles prior ANSI escape without offset drift ({tail!r})")

        # D5: Station 'X' blocked while 'x' and 'D' remain allowed
        check(ord("X") in STATION_FORBIDDEN_KEYS and ord("x") not in STATION_FORBIDDEN_KEYS,
              "Stage 0A D5: STATION_FORBIDDEN_KEYS blocks X and allows x")
        x_blocked = False
        try:
            lg.send(b"X")
        except RuntimeError:
            x_blocked = True
        lg.send(b"x")
        lg.send(b"D")
        veh_lg = PortLogger("veh", _FakeSerial(), os.path.join(tmp, "v.txt"))
        veh_lg.send(b"X")
        check(x_blocked, "Stage 0A D5: PortLogger('stn').send(b'X') raises RuntimeError while x/D and veh X succeed")
        lg.stop()
        veh_lg.stop()

    # Stage 0B: BW500 SF8/SF9 slack, FEI parser, LINK_EXT parser
    check(floor_slack_ms(500, 8) == 124 and floor_slack_ms(500, 9) == 216,
          "Stage 0B: floor_slack_ms(500, 8)==124 and floor_slack_ms(500, 9)==216")
    fei_ok = last_fei("FEI: raw=-38147 err=-10000Hz (-10.9ppm)\n")
    check(fei_ok == {"raw": -38147, "hz": -10000, "ppm": -10.9}
          and last_fei("FEI: none\n") is None,
          "Stage 0B: last_fei parses FEI readout and returns None for FEI: none")
    ext_ok = last_link_ext(
        "LINK_EXT asm_miss=1 rx_win_miss=2 turn_n=3 turn_last_us=1800 "
        "turn_max_us=2400 turn_avg_us=1500\n"
    )
    check(ext_ok == {"asm_miss": 1, "rx_win_miss": 2, "turn_n": 3,
                     "turn_last_us": 1800, "turn_max_us": 2400, "turn_avg_us": 1500},
          "Stage 0B: last_link_ext parses LINK_EXT line")

