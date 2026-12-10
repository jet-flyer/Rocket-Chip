#!/usr/bin/env python3
"""Negative tests for prox_check.py. The check must pass on the committed chart, hooks and book (the positive case). Then each
deliberate error below, made in a scratch copy, must make it fail with a message that names the row.

  python tools/stars_prox/test_prox_check.py      (ctest: stars_prox_check_negative)

Kinds: chart (a wrong target, a wrong from-state, a lost or doubled row, a wrong event, a wrong guard presence), tags (a wrong tag
text, a missing tag, a missing printed effect, a lost or unknown ruling), book and rulings (the verdict follows the book, not the
chart), and the ruling exercise report."""
import json
import os
import re
import shutil
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import book_model as bm  # noqa: E402
import prox_check as pc  # noqa: E402


class Scratch:
    def __init__(self):
        self.d = tempfile.mkdtemp(prefix="prox_neg_")
        self.chart = os.path.join(self.d, "chart.plantuml")
        self.impl = os.path.join(self.d, "impl")
        self.book = os.path.join(self.d, "book_tables.md")
        self.rulings = os.path.join(self.d, "project_rulings.md")
        shutil.copy(pc.CHART, self.chart)
        shutil.copytree(pc.IMPL, self.impl)
        shutil.copy(bm.BOOK_MD, self.book)
        shutil.copy(bm.RULINGS_MD, self.rulings)
        self.addendum = os.path.join(self.d, "project_rulings_addendum.md")
        shutil.copy(bm.RULINGS_ADDENDUM_MD, self.addendum)
        self.hailing = os.path.join(self.d, "project_rulings_hailing.md")
        shutil.copy(bm.RULINGS_HAILING_MD, self.hailing)
        self.token = os.path.join(self.d, "project_rulings_token.md")
        shutil.copy(bm.RULINGS_TOKEN_MD, self.token)
        self.step3 = os.path.join(self.d, "project_rulings_step3.md")
        shutil.copy(bm.RULINGS_STEP3_MD, self.step3)

    def sub(self, path, old, new, count=1):
        s = open(path, encoding="utf-8", newline="").read()
        if old not in s:
            raise SystemExit("test setup: %r not found in %s" % (old, os.path.basename(path)))
        open(path, "w", encoding="utf-8", newline="").write(s.replace(old, new, count))

    def chart_sub(self, old, new, count=1):
        self.sub(self.chart, old, new, count)

    def tag(self, hook, fn):
        """Edit the tag line of a hook: fn(line) -> new line, or None to delete the line."""
        for f in os.listdir(self.impl):
            p = os.path.join(self.impl, f)
            if not f.endswith(".cpp"):
                continue
            lines = open(p, encoding="utf-8", newline="").read().split("\n")
            for i, l in enumerate(lines):
                if re.match(r"^(bool|void) ProxImpl_%s\(" % re.escape(hook), l):
                    j = i - 1
                    while lines[j].startswith("//") and not pc.RX_TAG.match(lines[j]):
                        j -= 1
                    new = fn(lines[j])
                    if new is None:
                        del lines[j]
                    else:
                        lines[j] = new
                    open(p, "w", encoding="utf-8", newline="").write("\n".join(lines))
                    return
        raise SystemExit("test setup: hook %s not found" % hook)

    def run(self, report=None):
        return pc.run(self.chart, self.impl, self.book, [self.rulings, self.addendum, self.hailing, self.token, self.step3], None, report)[0]

    def close(self):
        shutil.rmtree(self.d, ignore_errors=True)


def case(name, named, mutate, report=None):
    s = Scratch()
    try:
        mutate(s)
        try:
            problems = s.run(report)
        except SystemExit as e:  # the oracle refused the inputs
            problems = [str(e)]
    finally:
        s.close()
    ok = bool(problems) and any(named in p for p in problems)
    if os.environ.get("PROX_NEG_VERBOSE"):
        print("      first message: " + (problems[0] if problems else "-")[:200])
    print("%-44s %-8s %s" % (name, named, "caught" if ok else "NOT CAUGHT: " + ("; ".join(problems[:2]) if problems else "no problem reported")))
    return ok


def main():
    sys.stdout.reconfigure(encoding="utf-8")  # case names hold U+2260; a cp1252 pipe (ctest) cannot print it
    s = Scratch()
    try:
        base = s.run()
    finally:
        s.close()
    if base:
        print("the committed chart, hooks and book do not pass:\n  " + "\n  ".join(base))
        return 1
    tx = lambda a, b: (lambda x: x.chart_sub(a, b))
    results = []
    # ---- chart: the topology of every row, by S and E number
    results += [
        case("wrong target (E55 drawn to S55, book S54)", "E55", tx("S50_DataServicesSend --> S54_TerminateReply : NO_FRAMES_PENDING [E55_guard()]", "S50_DataServicesSend --> S55_TailBeforeQuit : NO_FRAMES_PENDING [E55_guard()]")),
        case("wrong target (E49 from S61 only)", "E49", tx("S61_AwaitingFirstFrame --> S51_RadiateCarrierOnly : RECEIVE_TOKEN_SET_CONTROL_PARAMETERS", "S61_AwaitingFirstFrame --> S50_DataServicesSend : RECEIVE_TOKEN_SET_CONTROL_PARAMETERS")),
        case("wrong target (E39 drawn to S54)", "E39", tx("S50_DataServicesSend --> S56_TokenPassOrCOMMCHANGE : NO_FRAMES_PENDING [E39_guard()]", "S50_DataServicesSend --> S54_TerminateReply : NO_FRAMES_PENDING [E39_guard()]")),
        case("wrong from-state (E42 from S58)", "E42", tx("S56_TokenPassOrCOMMCHANGE --> S58_TailBeforeSwitch : NO_FRAMES_PENDING [E42_guard()]", "S58_TailBeforeSwitch --> S58_TailBeforeSwitch : NO_FRAMES_PENDING [E42_guard()]")),
        case("wrong event (E43 on the Receive timer)", "E43", tx("S58_TailBeforeSwitch --> S62_WaitForCarrier : WT_TIMEOUT_Tail_Idle_Duration [E43_guard()]", "S58_TailBeforeSwitch --> S62_WaitForCarrier : WT_TIMEOUT_Receive_Duration [E43_guard()]")),
        case("lost row E43", "E43", tx("    S58_TailBeforeSwitch --> S62_WaitForCarrier : WT_TIMEOUT_Tail_Idle_Duration [E43_guard()] / E43_WT_set_Receive_Duration(); E43_PERSISTENCE_set_false(); E43_MODULATION_set_off(); E43_SWITCH_TRANSMIT_TO_RECEIVE()\n", "")),
        case("doubled row E43", "E43", tx("    S52_RadiateAcquisitionIdle --> S50_DataServicesSend", "    S58_TailBeforeSwitch --> S62_WaitForCarrier : WT_TIMEOUT_Tail_Idle_Duration [E43_guard()] / E43_WT_set_Receive_Duration(); E43_PERSISTENCE_set_false(); E43_MODULATION_set_off(); E43_SWITCH_TRANSMIT_TO_RECEIVE()\n    S52_RadiateAcquisitionIdle --> S50_DataServicesSend")),
        case("lost row E47 (E number on the label)", "E47", tx("    S62_WaitForCarrier --> S61_AwaitingFirstFrame : CARRIER_LOCK_TRUE  / E47_no_effect()\n", "")),
        case("E47 without its number on the label", "E47", tx("CARRIER_LOCK_TRUE  / E47_no_effect()", "CARRIER_LOCK_TRUE")),
        case("lost row E61 (not shown in the diagram)", "E61", tx("    HalfDuplex --> S1_Inactive : LOCAL_SET_MODE_INACTIVE  / E61_SET_MODE_INACTIVE(); E61_NOTIFY_end_of_session_octets_received()\n", "")),
        case("lost row E69 from S61", "E69", tx("    S61_AwaitingFirstFrame --> S51_RadiateCarrierOnly : RECEIVE_COMM_CHANGE  / E69_CVB_set_TRANSMITTER_AND_RECEIVER_PARAMETERS(); E69_NEED_PLCW_set_true()\n", "")),
        case("lost row PA2", "PA2", tx("    HalfDuplex : Internal: LOCAL_COMM_CHANGE [PA2_guard()] / PA2_REPLY_change_in_progress()\n", "")),
        case("lost entry row E64", "E64", tx("        S50_DataServicesSend : Entry: E64_entry()\n", "")),
        case("guard lost (E66 has no guard)", "E66", tx("NO_FRAMES_PENDING [E66_guard()]", "NO_FRAMES_PENDING")),
        case("guard added where the book has none (E29)", "E29", tx("LOCAL_SET_MODE_connecting_L  / E29_NEED_PLCW_set_true()", "LOCAL_SET_MODE_connecting_L [E43_guard()] / E29_NEED_PLCW_set_true()")),
        case("internal drawn as external (E53)", "E53", tx("        S50_DataServicesSend : Internal: NO_FRAMES_PENDING [E53_guard()] / E53_MAC_QUEUE_set_RNMD(); E53_X_set_2(); E53_SEND_RNMD()", "        S50_DataServicesSend --> S50_DataServicesSend : NO_FRAMES_PENDING [E53_guard()] / E53_MAC_QUEUE_set_RNMD(); E53_X_set_2(); E53_SEND_RNMD()")),
        case("a chart row the book does not have", "E48", tx("    S60_DataServicesReceive --> S51_RadiateCarrierOnly : WT_TIMEOUT_Receive_Duration [E48_guard()]", "    S60_DataServicesReceive --> S1_Inactive : WT_TIMEOUT_Receive_Duration [E48_guard()]")),
        case("row id missing from the hook names", "chart line", tx("S54_TerminateReply --> S55_TailBeforeQuit : NO_FRAMES_PENDING [E56_guard()] / E56_WT_set_Tail_Idle_Duration(); E56_X_set_0()", "S54_TerminateReply --> S55_TailBeforeQuit : NO_FRAMES_PENDING [guard()] / WT_set_Tail_Idle_Duration(); X_set_0()")),
        case("a line STARS would not parse", "chart line", tx("    HalfDuplex : Internal: RECEIVE_LNMD [E51_guard()] / E51_X_set_1()\n", "    HalfDuplex : Internal RECEIVE_LNMD [E51_guard()] / E51_X_set_1()\n")),
    ]
    # ---- tags
    def tag_edit(hook, f):
        return lambda x: x.tag(hook, f)

    results += [
        case("wrong tag text (E31 effect)", "E31", tag_edit("E31_PERSISTENCE_set_true", lambda l: l.replace("Set PERSISTENCE = true", "Set PERSISTENCE = false"))),
        case("wrong tag text (E42 guard)", "E42", tag_edit("E42_guard", lambda l: l.replace("Y = 0", "Y = 1"))),
        case("wrong tag text (book typo corrected, E59)", "E59", tag_edit("E59_WT_set_Carrier_Only_Duration", lambda l: l.replace("WT = Carrier_Duration_Only", "WT = Carrier_Only_Duration"))),
        case("wrong tag text (E57 event, typo corrected)", "E57", tag_edit("E57_SET_MODE_INACTIVE", lambda l: l.replace("Tail_Duration", "Tail_Idle_Duration"))),
        case("tag text cut short (E37 effect)", "E37", tag_edit("E37_PERSISTENCE_set_false", lambda l: l.replace("Set PERSISTENCE = false (get ready for next transmit contact)", "Set PERSISTENCE = false"))),
        case("missing tag (E43 guard)", "E43", tag_edit("E43_guard", lambda l: None)),
        case("missing tag (E47)", "E47", tag_edit("E47_no_effect", lambda l: None)),
        case("missing tag (E83 effect)", "E83", tag_edit("E83_TRANSMIT_set_off", lambda l: None)),
        case("a printed effect with no tag (E58)", "E58", tag_edit("E58_X_set_0", lambda l: "// E58: SET MODE Inactive")),
        case("a condition with no tag (E39 NEED_PLCW)", "E39", tag_edit("E39_guard", lambda l: l.replace("Y = 0 .AND. NEED_PLCW is false", "Y = 0"))),
        case("lost ruling citation (E59)", "E59", tag_edit("E59_WT_set_Carrier_Only_Duration", lambda l: re.sub(r" \[ruling [^\]]*\]", "", l))),
        case("lost ruling citation (E62)", "E62", tag_edit("E62_guard", lambda l: re.sub(r" \[ruling [^\]]*\]", "", l))),
        case("unknown ruling in a tag", "U99", tag_edit("E43_guard", lambda l: l + " [ruling U99: made up]")),
        case("ruling that does not list the row", "U10", tag_edit("E43_guard", lambda l: l + " [ruling U10: not for this row]")),
        case("tag names another row (E44 tag says E45)", "E44", tag_edit("E44_guard", lambda l: l.replace("// E44:", "// E45:"))),
    ]
    # ---- the verdict follows the book and the rulings, not the chart
    results += [
        case("book changed: E55 now goes to S56", "E55", lambda x: x.sub(x.book, "| E55 | No Frames Pending .AND. X = 4 | S50 X=4 | S54 X=5 |", "| E55 | No Frames Pending .AND. X = 4 | S50 X=4 | S56 X=5 |")),
        case("book changed: E43 condition Y ≠ 3", "E43", lambda x: x.sub(x.book, "Tail_Idle_Duration Timeout .AND. Y ≠ 2 | S58 Y≠2 |", "Tail_Idle_Duration Timeout .AND. Y ≠ 3 | S58 Y≠3 |")),
        case("book changed: an effect word", "E32", lambda x: x.sub(x.book, "- WT = Acquisition_Idle_Duration ¶ - Set MODULATION = on | 4068-4069", "- WT = Acquisition_Idle_Duration ¶ - Set MODULATION = off | 4068-4069")),
        case("ruling removed (U10 no longer listed)", "U10", lambda x: x.sub(x.rulings, "| U10 | Duke D-STATES 8 | E57, E59, E60 |", "| U10x | Duke D-STATES 8 | E57, E59, E60 |")),
        case("ruling lists too few rows (U9 without E50)", "U9", lambda x: x.sub(x.rulings, "| U9 | Duke D-STATES 7 | E44, E45, E47, E48, E50 |", "| U9 | Duke D-STATES 7 | E44, E45, E47, E48 |")),
        case("comment piece not in the book row", "E34", lambda x: x.sub(x.rulings, "| E34 | Hail Radiated | U1 |", "| E34 | Hail Radiated twice | U1 |")),
        # ---- the dated addendum (new ruling, amendments, scope)
        case("addendum amendment with a wrong 'was' (N4)", "N4", lambda x: x.sub(x.addendum, "| N4 | Source | agent, accepted in the D-STATES chart, open for Duke |", "| N4 | Source | Duke, 2026-11-28 |")),
        case("addendum ruling reuses an id (PA2)", "PA2", lambda x: x.sub(x.addendum, "| PA3 | Duke, 2026-11-28 (room) | PA2 |", "| PA2 | Duke, 2026-11-28 (room) | PA2 |")),
        case("addendum scope on a row the ruling does not list", "PA3", lambda x: x.sub(x.addendum, "| PA3 | PA2 | S56 | Y = 2 |", "| PA3 | E62 | S56 | Y = 2 |")),
        case("lost ruling citation (PA2, PA3)", "PA3", tag_edit("PA2_guard", lambda l: re.sub(r" \[ruling [^\]]*\]", "", l))),
        case("U3 amendment whose 'was' is not the current list", "U3", lambda x: x.sub(x.addendum, "E59, E60, E62, E63, E64, E66, E67, E68 |", "E59, E60, E62, E63, E64, E67, E68 |")),
        # ---- the second addendum (HC1: the hailing row is the boot default)
        case("lost ruling citation (HC1 on the PA1 return to hailing)", "HC1", tag_edit("PA1_S80_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE", lambda l: re.sub(r" \[ruling [^\]]*\]", "", l))),
        case("lost ruling citation (HC1 on E83)", "HC1", tag_edit("E83_RECONFIGURE_TRANSCEIVER_TO_INITIAL_HAIL_SETTINGS", lambda l: re.sub(r" \[ruling [^\]]*\]", "", l))),
        case("HC1 removed from the second addendum", "HC1", lambda x: x.sub(x.hailing, "| HC1 | Nathan + Duke, 2026-11-28 |", "| HC1x | Nathan + Duke, 2026-11-28 |")),
        case("HC1 lists too few rows (E83 missing)", "HC1", lambda x: x.sub(x.hailing, "| E83, PA1_S80, PA1_S2 |", "| PA1_S80, PA1_S2 |")),
        # ---- the third addendum (PA4: the responder at the token pass limit; E83 is the caller's)
        case("lost row PA4", "PA4", tx("    S50_DataServicesSend --> S2_WaitingForHail : TOKEN_PASS_ATTEMPTS_EXCEEDED_Maximum_Failed_Token_Passes [PA4_guard()] / PA4_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE(); PA4_TRANSMIT_set_off(); PA4_Y_set_0(); PA4_KEEP_FARM_P_AND_FOP_P_VALUES()\n", "")),
        case("PA4 goes to S80, not S2", "PA4", lambda x: x.chart_sub("S50_DataServicesSend --> S2_WaitingForHail : TOKEN_PASS_ATTEMPTS_EXCEEDED", "S50_DataServicesSend --> S80_Reconnect : TOKEN_PASS_ATTEMPTS_EXCEEDED")),
        case("E83 lost its Role = caller guard", "E83", lambda x: x.chart_sub("TOKEN_PASS_ATTEMPTS_EXCEEDED_Maximum_Failed_Token_Passes [E83_guard()] /", "TOKEN_PASS_ATTEMPTS_EXCEEDED_Maximum_Failed_Token_Passes  /")),
        case("lost ruling citation (PA4 on the E83 guard)", "PA4", tag_edit("E83_guard", lambda l: re.sub(r" \[ruling [^\]]*\]", "", l))),
        case("PA4 retune lost its book words", "PA4", tag_edit("PA4_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE", lambda l: l.replace("hailing channel and rate", "hail preset"))),
        case("PA4 removed from the third addendum", "PA4", lambda x: x.sub(x.token, "| PA4 | Duke, 2026-11-28 (room) |", "| PA4x | Duke, 2026-11-28 (room) |")),
        # ---- N9 and Step 3 addendum (J5/J10 N9: PA1_S2 and CVB clears removed)
        case("E83 lost its Y := 0 (N9)", "E83", lambda x: x.chart_sub("E83_TRANSMIT_set_off(); E83_Y_set_0();", "E83_TRANSMIT_set_off();")),
        case("PA4 lost its Y := 0 (N9)", "PA4", lambda x: x.chart_sub("PA4_TRANSMIT_set_off(); PA4_Y_set_0();", "PA4_TRANSMIT_set_off();")),
        case("stray PA1_S2 row in chart", "chart line", lambda x: x.chart_sub("@enduml", "    HalfDuplex --> S2_WaitingForHail : COMM_CHANGE_LIFETIME_EXPIRES [PA1_S80_guard()] / PA1_S80_Y_set_0()\n@enduml")),
        case("stray Clear the Comm Value Buffer tag on E83", "E83", tag_edit("E83_Y_set_0", lambda l: l.replace("Set Y = 0", "Clear the Comm Value Buffer"))),
        case("invalid removal target in Step 3 addendum", "unknown", lambda x: x.sub(x.step3, "| project_row | PA1_S2 |", "| project_row | PA1_NO_SUCH_ROW |")),
        case("N9 added action on a row that is not a book row", "E99", lambda x: x.sub(x.token, "| E83 | Set Y = 0 | N9 |", "| E99 | Set Y = 0 | N9 |")),
        case("N9 added action removed from the third addendum", "N9", lambda x: x.sub(x.token, "| E83 | Set Y = 0 | N9 |\n", "")),
        case("N2 Y := 0 removed from the PA1_S80 actions", "N2", lambda x: x.sub(x.rulings, "| PA1_S80 | Set Y = 0 | Duke N2 |\n", "")),
        case("lost ruling citation (N9 on E83)", "N9", tag_edit("E83_Y_set_0", lambda l: re.sub(r" \[ruling [^\]]*\]", "", l))),
        case("N9 added action on a row N9 does not list", "N9", lambda x: x.sub(x.token, "| E83 | Set Y = 0 | N9 |", "| E84 | Set Y = 0 | N9 |")),
    ]
    # ---- the exercise report
    d = tempfile.mkdtemp(prefix="prox_neg_rep_")
    try:
        rep = os.path.join(d, "rep.json")
        m = bm.Model()
        json.dump(dict(cases={r: (0 if r == "U5" else 5) for r in m.rulings}, cases_total=1), open(rep, "w"))
        results.append(case("a behavior ruling exercised by no case (U5)", "U5", lambda x: None, report=rep))
    finally:
        shutil.rmtree(d, ignore_errors=True)
    bad = results.count(False)
    if bad:
        print("%d deliberate error(s) were NOT caught" % bad)
        return 1
    print("prox check negative tests ok: %d deliberate errors, all caught" % len(results))
    return 0


if __name__ == "__main__":
    sys.exit(main())