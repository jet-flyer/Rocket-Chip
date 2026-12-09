# Generates book_tables.md and checks it, and ProxHalfDuplex.plantuml, against the book text.
#
# Usage (from any folder):
#   python gen_book_tables.py [--text <211.0-B-6 text file>]
# Without --text, the script runs `pdftotext -layout` on the repo copy of the book:
#   starcom/standards/ccsds/CCSDS-211.0-B-6-EC1.pdf   (found relative to this script)
# The line numbers cited in the rows and in the chart refer to that text.
# The script exits with an error if any check fails. It also checks the chart (ProxHalfDuplex.plantuml
# next to this script). Run `plantuml -checkonly ProxHalfDuplex.plantuml` as a separate syntax check.
#
# Row text is copied from the book text (line ranges cited per row).
# Wrapped lines are rejoined with one space. Words split by a hard wrap (SET_TRANSMITTER_PARA|METERS etc.) are rejoined.
import argparse, hashlib, os, subprocess, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
_ap = argparse.ArgumentParser()
_ap.add_argument("--text", help="211.0-B-6 text made with pdftotext -layout (line numbers in this file refer to it)")
_ARGS = _ap.parse_args()
PDF_REL = "starcom/standards/ccsds/CCSDS-211.0-B-6-EC1.pdf"
PDF_SHA256 = "59b16ea2ccb85de890c860d17a6116b365448c21fd2a2ceb2a628ea24a5a3720"
CHART = os.path.join(HERE, "ProxHalfDuplex.plantuml")
OUTMD = os.path.join(HERE, "book_tables.md")
if _ARGS.text:
    SRC = _ARGS.text
else:
    _root = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
    _pdf = os.path.join(_root, *PDF_REL.split("/"))
    if hashlib.sha256(open(_pdf, "rb").read()).hexdigest() != PDF_SHA256:
        sys.exit("book PDF hash differs from the one the line numbers were made from: " + _pdf)
    SRC = os.path.join(tempfile.mkdtemp(), "211x0b6e1.txt")
    subprocess.run(["pdftotext", "-layout", _pdf, SRC], check=True)
_chk = open(SRC, encoding="utf-8").read().split("\n")
if "Table 6-11" not in _chk[4205] or "Table 6-10" not in _chk[4045] or "Table 6-12" not in _chk[4240]:
    sys.exit("book text does not match: Table 6-10, 6-11, 6-12 are not at lines 4046, 4206, 4241")
A = " ¶ "
rows = [
# (table, id, description, start, result, actions, lines, page, flag)
("6-10","E29","Local Directive – SET MODE connecting-L","S1","S2","- Set NEED_PLCW = true","4051-4052","6-27",""),
("6-10","E30","Hail Received Receive (if present) SET PL EXTENSIONS (TX), SET_TRANSMITTER_PARAMETERS, (if present) SET PL EXTENSIONS (RX), SET_RECEIVER_PARAMETERS Directives","S2","S51",
 A.join(["- WT = Carrier_Only_Duration","- Set Receiver and Transmitter values per HAIL directives","- Set TRANSMIT = on","- Send Hail_Notification to C&DH"]),"4053-4061","6-27",""),
("6-10","E31","Local Directive – SET MODE connecting-T","S1","S11",
 A.join(["- WT = Carrier_Only_Duration","- Load HAIL directives to Comm Value Buffer","- Set PERSISTENCE = true","- Set Receiver Values per HAIL directive"]),"4062-4067","6-27",""),
("6-10","E32","WT = 1 Carrier_Only_Duration Timeout","S11","S12",A.join(["- WT = Acquisition_Idle_Duration","- Set MODULATION = on"]),"4068-4069","6-27",""),
("6-10","E33","WT = 1 Acquisition_Idle_Duration Timeout","S12","S13",
 A.join(["- Radiate Hail","- Transmit (if present) SET PL EXTENSIONS (TX), SET_TRANSMITTER_PARAMETERS,","- (if present) SET PL EXTENSIONS (RX), SET_RECEIVER_PARAMETERS Directives"]),"4070-4078","6-27","Line-wrap rejoin only: SET_TRANSMITTER_PARA|METERS and SET_RECEIVER_PARAMETE|RS."),
("6-10","E34","Output FIFO=empty","S13","S14",A.join(["Hail Radiated","- WT = Tail_Idle_Duration"]),"4079-4080","6-27","UNCLEAR (p.6-27, lines 4079-4080): 'Hail Radiated' is on the first action line with no dash. Comment or action? Figure 6-2 uses it as the E34 label “Hail Radiated”."),
("6-10","E35","WT = 1 Tail_Idle_Duration Timeout","S14","S36",A.join(["- WT = Hail_Wait_Duration (see 6.2.4.11)","- Set MODULATION = off","- Set TRANSMIT = off"]),"4081-4084","6-27",""),
("6-10","E36","WT = 1 Hail_Wait_Duration Timeout","S36","S11",
 A.join(["- Set TRANSMIT = on","- WT = Carrier_Only_Duration","- Set Load HAIL directives to Comm Value Buffer","- If CARRIER ONLY RECEIVED, send carrier received notification to C&DH"]),"4085-4091","6-27","UNCLEAR (p.6-27, line 4088): text reads 'Set Load HAIL directives to Comm Value Buffer'. The word 'Set' looks stray. Copied as printed."),
("6-10","E37","Valid Transfer Frame Received (or SYMBOL_INLOCK_STATUS = true)—implementation option. (See Hail_Response MIB parameter.)","S36","S60",
 A.join(["- Set Transmitter values per Comm Value Buffer","- Set PERSISTENCE = false (get ready for next transmit contact)","- WT = Receive_Duration","- Send Hail_Notification to C&DH"]),"4092-4099","6-27","Book allows either trigger (implementation option). Relates to project stand-in C3."),
("6-10","E38","(Transmit Timer Event – End of Send Period) WT = 1 Send_Duration Timeout","S50","S50 Y=0",
 A.join(["- Set PERSISTENCE = true","Setting PERSISTENCE blocks the transmission of data from data services. Now only send from the MAC queue. Therefore, no frames pending occurs."]),"4112-4118","6-28","UNCLEAR (p.6-28, lines 4112-4113): result cell is 'S50 / Y=0' (column check: Y=0 is under the result column). No action sets Y. See U3."),
("6-10","E39","No Frames Pending AND. Y = 0 .AND. NEED_PLCW is false","S50 Y=0","S56","- Form and load the token via SET CONTROL PARAMETERS Directive into the MAC queue","4119-4121","6-28","Printed 'AND. Y = 0' (stray period) copied as printed."),
("6-10","E40","WT = 1 Carrier_Only_Duration Timeout","S51","S52",A.join(["- WT = Acquisition_Idle_Duration","- Set MODULATION = on"]),"4122-4123","6-28",""),
("6-10","E41","(End of Acquire) WT = 1 Acquisition_Idle_Duration Timeout","S52","S50","- WT = Send_Duration","4124-4126","6-28",""),
("6-10","E42","No Frames Pending (Y = 0)","S56, Y = 0","S58","- WT = Tail_Idle_Duration","4127-4128","6-28",""),
("6-10","E43","WT = 1 Tail_Idle_Duration Timeout .AND. Y ≠ 2","S58 Y≠2","S62",A.join(["- WT = Receive_Duration","- Set PERSISTENCE = false","- Set MODULATION = off","- Switch transmit to receive"]),"4129-4132","6-28",""),
("6-10","E44","WT = 1 Receive_Duration Timeout .AND. Carrier Lock = true","S60","S60",A.join(["- WT = Receive_Duration","- Notify vehicle controller: Sender exceeded prescribed transmission interval"]),"4133-4136","6-28","'Carrier Lock' is not defined in the three tables. See U9."),
("6-10","E45","WT=1 Receive_Duration Timeout .AND. Carrier Lock = true","S61","S61",A.join(["- WT = Receive_Duration","- Notify vehicle controller: No data transferred during contact period"]),"4137-4140","6-28","See U9."),
("6-10","E46","Receive Valid frame .AND. Y ≠ 3","S61 Y≠3","S60","(blank in book)","4141-4142","6-28",""),
("6-10","E47","Carrier Lock = true","S62","S61","(blank in book)","4143","6-28","See U9. Same event is repeated in Table 6-11 (line 4229)."),
("6-10","E48","WT = 1 Receive_Duration Timeout .AND. Carrier Lock = false","S60","S51",A.join(["- WT = Carrier_Only_Duration","back-up action for missed token","- Switch receive to transmit"]),"4144-4146","6-28","See U9. 'back-up action for missed token' has no dash (comment)."),
("6-10","E49","Receive Token - SET CONTROL PARAMETERS Directive","S60/S61","S51",A.join(["- WT = Carrier_Only_Duration","- Switch receive to transmit"]),"4147-4148","6-28",""),
("6-10","E50","WT = 1 Receive_Duration Timeout .AND. Carrier Lock = false","S62/S61","S51",
 A.join(["- WT = Carrier_Only_Duration","- Notify vehicle controller: S62: No carrier received for contact period / S61: No data transferred during contact period","- Switch receive to transmit"]),"4149-4155","6-28","See U9."),
("6-10","E83","Token Pass attempts exceeded (Maximum_Failed_Token_Passes)","S50","S80",
 A.join(["- WT = Reconnect_Wait_Duration","- Set TRANSMIT = off","- Reconfigure caller’s Transceiver back to initial Hail settings as detailed in the SET TRANSMITTER and SET RECEIVER PARAMETERS directives","- Utilize (do not reset) existing FARM-P and FOP-P variable values"]),"4168-4178","6-29",""),
("6-10","E84","WT = 1 Reconnect_Wait_Duration Timeout","S80","S11",
 A.join(["- Set TRANSMIT = on","WT = Carrier_Only_Duration","- Set PERSISTENCE = true","- Form and load HAIL directives into Comm Value Buffer","- Implementations may consider alternative values for: Carrier_Only_Duration, Acquisition_Idle_Duration, Tail_Idle_Duration, Hail_Wait_Duration for reconnections."]),"4179-4190","6-29","'WT = Carrier_Only_Duration' printed without a dash. Treated as an action (same as other rows)."),
("6-10","E85","Responder’s CARRIER_LOSS_TIMER expires","S60","S2",A.join(["- Set TRANSMIT = off","- Utilize (do not reset) existing FARM-P and FOP-P variable values"]),"4191-4194","6-29",""),
# Table 6-11
("6-11","E62","Receive Local COMM_CHANGE Directive (LCCD)","Any State other than State S50 Y=0","No State Change Y=1","- Load SET TRANSMITTER/SET RECEIVER PARAMETERS Directives values into Comm Value Buffer","4211-4214","6-30","UNCLEAR (p.6-30, lines 4211-4214): 'Any State other than State S50 Y=0'. Reads as (any state except S50) AND Y=0, or as any state except (S50 with Y=0). Both readings include S56 with Y=0."),
("6-11","E63","Receive Local COMM_CHANGE Directive (LCCD)","S50","S50 Y=2",A.join(["- Set PERSISTENCE = true","- SET RECEIVER PARAMETERS from Comm Value Buffer"]),"4215-4217","6-30","No Y condition in the start cell."),
("6-11","E64","Transition to State 50","Y = 1 .OR. Y=3","S50 Y=2",A.join(["- Set Y = 2, Set PERSISTENCE = true","- SET RECEIVER PARAMETERS from Comm Value Buffer"]),"4218-4221","6-30","UNCLEAR (p.6-30, lines 4218-4219): the start-state cell has only 'Y = 1 .OR. Y=3', with no S number. The event text is 'Transition to State 50'."),
("6-11","E65","No Frames Pending .AND. Y = 2","S50 Y=2","S56","- Form and load into the Comm Value Buffer the COMM_CHANGE Directives","4222-4224","6-30",""),
("6-11","E66","No Frames Pending","S56 Y=2","S58 Y=2",A.join(["- WT = Tail_Idle_Duration","COMM_CHANGE Sent"]),"4225-4226","6-30","UNCLEAR (p.6-30, line 4226): 'COMM_CHANGE Sent' has no dash. Comment or action?"),
("6-11","E67","WT = 1 Tail_Idle_Duration Timeout .AND. Y = 2","S58 Y=2","S62 Y=3",A.join(["-WT = Receive_Duration","- Switch transmit to receive"]),"4227-4228","6-30",""),
("6-11","E47 (repeat)","Carrier Lock = true","S62","S61","Same event - provided for clarity","4229","6-30","Repeat of Table 6-10 E47. Not a new event."),
("6-11","E68","Receive Valid Frame","S61 Y=3","S60 Y=0",A.join(["- SET TRANSMITTER PARAMETERS from Comm Value Buffer","- Set Y = 0","- PERSISTENCE = false"]),"4230-4234","6-30","Book's own confirmation step for a COMM_CHANGE (Duke)."),
("6-11","E69","Receive COMM_CHANGE (Not Shown in State Transition Diagram)","S60/S61","S51",A.join(["- Set Transmitter and Receiver Parameters into Comm Value Buffer","- Set NEED_PLCW = true"]),"4235-4238","6-30",""),
# Table 6-12
("6-12","E51","Receive LNMD (can be received at any time)","X=0","X=1","- Set X = 1","4246-4247","6-30","No S state in start or result cell."),
("6-12","E52","Receive LNMD (can be received at any time)","X=3","X=4","- Set X = 4","4248-4249","6-30","No S state in start or result cell."),
("6-12","E53","No Frames Pending .AND. X = 1","S50 X=1","S50 X=2",A.join(["- Form and Load RNMD into the MAC queue,","- Set X = 2","- Send RNMD"]),"4250-4253","6-30",""),
("6-12","E55","No Frames Pending .AND. X = 4","S50 X=4","S54 X=5",A.join(["- Form and Load RNMD into the MAC queue,","- Set X = 5; Send RNMD"]),"4266-4268","6-31","No E54 row in Table 6-12. See U8."),
("6-12","E56","No Frames Pending .AND. X = 5","S54 X=5","S55 X=0",A.join(["- WT = Tail_Idle_Duration","- Set X = 0","Transmission of RNMD complete"]),"4269-4272","6-31","'Transmission of RNMD complete' has no dash (comment)."),
("6-12","E57","WT = 1 Tail_Duration Timeout","S55","S1",A.join(["- SET MODE Inactive","- Notify vehicle controller: End of Session(# octets received)"]),"4273-4275","6-31","Printed 'Tail_Duration', not 'Tail_Idle_Duration'. See U10."),
("6-12","E58","Receive RNMD .AND. X = 2","S60/S61 X=2","S1 X=0",A.join(["- SET MODE Inactive","- Set X = 0","Both nodes have no more data to send; Notify vehicle controller: End of Session(# octets received)"]),"4276-4281","6-31",""),
("6-12","E59","Receive RNMD .AND. X = 0","S60/S61 X=0","S51 X=3",A.join(["- Set X = 3","WT = Carrier_Duration_Only"]),"4282-4283","6-31","Printed 'Carrier_Duration_Only'. See U10."),
("6-12","E60","Receive RNMD .AND. X = 1","S60/S61 X=1","S51 X=4",A.join(["- Set X = 4","WT = Carrier_Duration_Only"]),"4284-4285","6-31","Printed 'Carrier_Duration_Only'. See U10."),
("6-12","E61","Receive a Local SET MODE Inactive directive","any","S1",A.join(["- SET MODE Inactive","- Notify vehicle controller: End of Session(# octets received)","Not shown on half duplex state transition diagram"]),"4286-4290","6-31",""),
]

# ---- Duke D-STATES rulings (2026-11-28) applied to the Notes column. Row text above is unchanged (verbatim). ----
NOTES = {
 ("6-10","E33"): "Line-wrap rejoin only: SET_TRANSMITTER_PARA|METERS and SET_RECEIVER_PARAMETE|RS.",
 ("6-10","E34"): "RESOLVED (Duke 1): 'Hail Radiated' is a comment, not an action.",
 ("6-10","E36"): "RESOLVED (Duke 2): 'Set' is stray. The action is to load the HAIL directives into the Comm Value Buffer, as in E31 and E84.",
 ("6-10","E37"): "RESOLVED (Duke 9): VALID_FRAME is an implementation choice (the Hail_Response setting), not a deviation. The book's other option relates to project stand-in C3.",
 ("6-10","E38"): "Book ambiguity kept (Duke 3): result cell reads 'S50 Y=0' (column check: under the result column) but no action sets Y. The chart leaves Y unchanged. The self-transition is internal (Duke 10a). The undashed 'Setting PERSISTENCE blocks…' text is a comment (Duke 1).",
 ("6-10","E39"): "The chart adds 'X!=1 && X!=4' to the guard: project choice PC1 (third in the S50 order).",
 ("6-10","E44"): "'Carrier Lock' = CARRIER_ACQUIRED (Duke 7: 6.5.2, Table 6-4 S62). The self-transition is internal (Duke 10a).",
 ("6-10","E45"): "'Carrier Lock' = CARRIER_ACQUIRED (Duke 7). The self-transition is internal (Duke 10a).",
 ("6-10","E47"): "'Carrier Lock' = CARRIER_ACQUIRED (Duke 7). Same event is repeated in Table 6-11 (line 4229).",
 ("6-10","E48"): "'Carrier Lock' = CARRIER_ACQUIRED (Duke 7). 'back-up action for missed token' is a comment (Duke 1).",
 ("6-10","E50"): "'Carrier Lock' = CARRIER_ACQUIRED (Duke 7).",
 ("6-10","E84"): "RESOLVED (Duke, N1): 'WT = Carrier_Only_Duration' is printed without a dash. It is an action in the actions column, matching E83's dashed WT load.",
 ("6-11","E62"): "RESOLVED (Duke 4): the start cell means 'not S50 AND Y==0'. S56 with Y=0 is buffered, so today's firmware refusal is the deviation (C1). PA2 (project addition) covers Y!=0.",
 ("6-11","E63"): "Project choice PC2 (Duke, N3): the chart adds the guard Y==0. The book row has no Y condition. The guard narrows E63 and aligns it with E62 ('not S50 AND Y==0'). It also lets PA2 take precedence. CONFORMANCE has its own row for PC2. The self-transition is internal (Duke 10a).",
 ("6-11","E64"): "RESOLVED (Duke 5): a guarded entry action on S50 (Y==1 || Y==3). No synthetic event.",
 ("6-11","E65"): "The chart adds 'X!=1 && X!=4' to the guard: project choice PC1 (second in the S50 order).",
 ("6-11","E66"): "RESOLVED (Duke 1): 'COMM_CHANGE Sent' is a comment. Sending COMM_CHANGE is S56's job in Table 6-4, not an E66 action.",
 ("6-11","E68"): "Book's own confirmation step for a COMM_CHANGE (Duke).",
 ("6-12","E53"): "Project choice PC1: priority 1 in S50, with E55. The self-transition is internal (Duke 10a).",
 ("6-12","E55"): "Project choice PC1: priority 1 in S50, with E53. There is no E54 row: numbering gap in the book (Duke 6). No row added.",
 ("6-12","E56"): "'Transmission of RNMD complete' is a comment (Duke 1).",
 ("6-12","E57"): "Printed 'Tail_Duration' is a typo for Tail_Idle_Duration (6.2.4.5) (Duke 8). Printed text kept.",
 ("6-12","E59"): "Printed 'Carrier_Duration_Only' is a typo for Carrier_Only_Duration (6.2.4.3) (Duke 8). Printed text kept. RESOLVED (Duke, N1): the undashed 'WT = …' line is an action.",
 ("6-12","E60"): "Same typo as E59 (Duke 8). Printed text kept. RESOLVED (Duke, N1): the undashed 'WT = …' line is an action.",
}
rows = [list(r) for r in rows]
for r in rows:
    r[8] = NOTES.get((r[0], r[1]), "")
rows = [tuple(r) for r in rows]

states = [
("S1","Inactive","Table 6-2","2887"),
("S2","Waiting for Hail","Table 6-2","2895"),
("S11","Start Hail Action","Table 6-4","2991"),
("S12","Send Hail Acquisition","Table 6-4","2994"),
("S13","Send Hail Directives","Table 6-4","2997"),
("S14","Send Hail Tail","Table 6-4","3010"),
("S36","Wait for Hail Response","Table 6-4","3014"),
("S50","Data Services (send)","Table 6-4","3023"),
("S51","Radiate Carrier Only","Table 6-4","3017"),
("S52","Radiate Acquisition Idle","Table 6-4","3020"),
("S54","Terminate Reply","Table 6-4","3030"),
("S55","Tail before Quit","Table 6-4","3041"),
("S56","Token Pass or COMM_CHANGE","Table 6-4","3043"),
("S58","Tail before Switch","Table 6-4","3046"),
("S60","Data Services (receive)","Table 6-4","3048"),
("S61","Awaiting First Frame","Table 6-4","3050"),
("S62","Wait for Carrier","Table 6-4","3053"),
("S80","Reconnect","Table 6-2","2907"),
]

out = []
w = out.append
w("# Book tables for the Prox-1 half-duplex chart (CCSDS 211.0-B-6)")
w("")
w("Prepared 2026-11-28 (America/Chicago); revised the same day after Duke's D-STATES rulings. Draft for Duke's review and for the host-test oracle. This file is made by `gen_book_tables.py` in the same folder. Do not edit it by hand.")
w("")
w("## Source and method")
w("")
w(f"- Source (the only source used): CCSDS 211.0-B-6 EC1, July 2020, the repo copy `{PDF_REL}` (SHA-256 `{PDF_SHA256}`), as text made with `pdftotext -layout`. All line numbers in this file and in the chart refer to that text. The page numbers were checked against the PDF.")
w("- Row text is copied from that file. Each row cites the file line numbers. Lines that the layout wrapped are joined with one space. Where a hard wrap split a word (E33), I rejoined it and said so in the Notes column.")
w("- **Page numbers.** `Page 6-N` lines in the text file are page **footers** (checked against the PDF: Table 6-11 is on PDF page 89, whose footer reads 6-30). The page given for a row is the printed page that the row is on.")
w("- `¶` separates the lines of the Actions cell. A leading `-` is as printed. A line with no dash is copied as printed (`Hail Radiated`, `COMM_CHANGE Sent`). Duke ruling 1: such lines are comments. Duke, N1: the undashed 'WT = …' lines of E84, E59 and E60 are actions.")
w("- Nothing was added to the row text. The Notes column carries the rulings from Duke's D-STATES review (2026-11-28). Project additions are not rows in these tables. They are listed after the rulings.")
w("- **Scope.** Only Tables 6-10, 6-11, 6-12. The Actions column in these tables is 'Action(s) in Addition to Tables 6-2, 6-4, and Comments' (Table 6-10 heading, lines 4046-4052) or 'additional' (Tables 6-11 and 6-12). State actions in Tables 6-2 and 6-4 are **not** transcribed here. The chart is therefore not a full behavior model. Section 6.4.1 (lines 3721-3725) says column 5 lists actions that take place as a result of entering the state.")
w("")
w("## States used by these three tables")
w("")
w("Names are from Table 6-2 (S1, S2, S80) and Table 6-4 (the rest), as printed there. Source lines are given for the name.")
w("")
w("| State | Name | Table | File line |")
w("|---|---|---|---|")
for s in states:
    w(f"| {s[0]} | {s[1]} | {s[2]} | {s[3]} |")
w("")
w("Counts: 18 states. Variables used in conditions and results: X (termination, Table 6-12), Y (comm change, Table 6-11; also read by E38, E39, E42, E43, E46 in Table 6-10).")
w("")
for tbl, title, rng, pages in [
    ("6-10","Table 6-10: Half Duplex Session Establishment and Data Services","file lines 4046-4195 (title at 4046; NOTE at 4195-4196)","pages 6-27, 6-28, 6-29"),
    ("6-11","Table 6-11: Half Duplex Communication Change State Table","file lines 4206-4238","page 6-30"),
    ("6-12","Table 6-12: Half Duplex Session Termination State Table","file lines 4241-4290","pages 6-30, 6-31"),
]:
    w(f"## {title}")
    w("")
    w(f"Source: {rng}; {pages}.")
    w("")
    w("| Event | Event causing the transition (description) | Starting state (from) | Resulting state (to) | Action(s) / comments | File lines | Page | Notes |")
    w("|---|---|---|---|---|---|---|---|")
    for r in rows:
        if r[0] == tbl:
            def esc(x): return x.replace("|","\\|")
            w(f"| {r[1]} | {esc(r[2])} | {esc(r[3])} | {esc(r[4])} | {esc(r[5])} | {r[6]} | {r[7]} | {esc(r[8])} |")
    w("")
    if tbl == "6-10":
        w("Table note (line 4195-4196): 'NOTE – FOP-P Data operations occur within State 50 and are described in 7.2. FARM-P operations occur within States 60 and 61 are described in 7.3.1.' (copied as printed)")
        w("")
w("## Counts")
w("")
t610 = [r for r in rows if r[0]=="6-10"]; t611=[r for r in rows if r[0]=="6-11"]; t612=[r for r in rows if r[0]=="6-12"]
w(f"- Table 6-10: {len(t610)} rows (E29–E50 = 22 events, E83–E85 = 3 events).")
w(f"- Table 6-11: {len(t611)} rows = 8 new events (E62–E69) + 1 repeat row of E47.")
w(f"- Table 6-12: {len(t612)} rows (E51, E52, E53, E55–E61). There is no E54 row (numbering gap, Duke 6).")
w(f"- Total rows {len(rows)}. Distinct events {len(t610)+ (len(t611)-1) + len(t612)}.")
w("- Chart lines (the book events E49, E50, E69, E58, E59, E60 have two starting states each, so two lines): Table 6-10 = 27, Table 6-11 = 9, Table 6-12 = 13, total 49.")
w("- Form of the 49 lines: 40 external (including E61 from the root), 5 internal rows on a state (E38, E44, E45, E53, E63), 3 internal rows on the root (E51, E52, E62), 1 entry action (E64, S50).")
w("- Project rows in the chart: PA1 (2 lines: caller to S80, responder to S2) and PA2 (1 line). Project choices: PC1 and PC2 (the Y==0 guard on E63). Project inputs: C2, C3.")
w("")
w("## Rulings (Duke, D-STATES review of this chart, 2026-11-28)")
w("")
w("The earlier UNCLEAR list (U1–U12) is closed by these rulings. Each is recorded as resolved. 'Old id' is the id used in the first version of this file.")
w("")
w("| Duke # | Old id | Where | Ruling | In the chart |")
w("|---|---|---|---|---|")
RUL = [
("1","U1, U6, U7","E34 'Hail Radiated'; E66 'COMM_CHANGE Sent'; E48 'back-up action for missed token'; E56 'Transmission of RNMD complete'","RESOLVED. Undashed lines are comments. Sending COMM_CHANGE is S56's job in Table 6-4, not an E66 action.","Removed from the effect lists of E34 and E66."),
("2","U2","E36 'Set Load HAIL directives…'","RESOLVED. 'Set' is stray. The action is to load the HAIL directives into the Comm Value Buffer, as in E31 and E84.","E36 effect is CVB:=HAIL_directives."),
("3","U3","Result-cell X or Y values","RESOLVED. A Y or X value in a result cell is an assignment. Exception: E38. Leave Y unchanged there and mark it as a book ambiguity.","Assignments written for E62, E63, E67 and the explicit rows. E38 has no Y assignment."),
("4","U4","E62 start cell","RESOLVED. E62 means not S50 AND Y==0. S56 with Y=0 is buffered, so today's firmware refusal is the deviation (C1). Add project addition PA2.","Guard [state!=S50 && Y==0]. PA2 added (see below)."),
("5","U5","E64 start cell","RESOLVED. E64 is a guarded entry action on S50 (Y==1 || Y==3). The synthetic ENTER_S50 internal transition is dropped.","S50 : Entry: E64 [Y==1 || Y==3] / …"),
("6","U8","No E54 row","RESOLVED. E54 is a numbering gap in the book. No row added.","No E54."),
("7","U9","'Carrier Lock'","RESOLVED. Carrier Lock is CARRIER_ACQUIRED (6.5.2, Table 6-4 S62). The note is kept.","Guard name CarrierLock; note on C2."),
("8","U10","E57 'Tail_Duration'; E59, E60 'Carrier_Duration_Only'","RESOLVED. Tail_Duration is a typo for Tail_Idle_Duration (6.2.4.5). Carrier_Duration_Only is a typo for Carrier_Only_Duration (6.2.4.3). The printed text is kept and the note is added.","Printed names kept, with a note on each line."),
("9","U11","E37 trigger","RESOLVED. VALID_FRAME is an implementation choice, the Hail_Response setting. It is not a deviation.","Trigger VALID_FRAME."),
("10a","U12(a)","Self-transitions (E38, E44, E45, E53, E63)","RESOLVED. Self-transitions are internal: no exit and no re-entry.","Drawn as internal rows on the state."),
("10b","U12(b)","S50, NO_FRAMES_PENDING","RESOLVED as project choice PC1. Order of guards in S50: E53/E55 first, then E65, then E39. Reason: each directive put into the MAC queue ends with 'no frames pending'.","E65 guard adds X!=1 && X!=4. E39 guard adds X!=1 && X!=4. E53 and E55 are first."),
]
for r in RUL: w("| " + " | ".join(r) + " |")
w("")
w("### Project rows from the rulings")
w("")
w("- **PA1.** Trigger: expiry of Comm_Change_Lifetime (6.2.4.10, lines 3349-3356; a duration or a maximum repeat count, 6.2.4.10.2). Book effects (4.2.2.5.3 to 4.2.2.5.5, lines 2275-2282): the activity is deemed failed and aborted if the E68 response is not detected within the lifetime; the vehicle controller is notified; PERSISTENCE is set to false. The book is silent on Y and on the Comm Value Buffer. Project-added effects (Duke, N2): Y:=0, clear the Comm Value Buffer, and switch TX and RX to the hailing channel and rate (precedent E83, lines 4170-4175). Without them Y stays at 2 or 3, PA2 would refuse every later local COMM_CHANGE, and E64 would run on the next S50 entry against a stale or overwritten buffer. Inside the lifetime the book retries on its own (E50 S61/S62 to S51, then E40 and E41 back to S50 with Y still 3, then E64 and E65), so there is no timer line on S61 or S62. Source and destination are a project choice that Duke accepted: source = any state while Y==2 or Y==3; destination = S80 for the caller and S2 for the responder. The row carries the full action list of the copied row, not only its end state: caller to S80 = E83 actions (lines 4168-4178) WT:=Reconnect_Wait_Duration, TRANSMIT:=off, FARM-P and FOP-P values kept, not reset (without the WT load E84 never fires); responder to S2 = E85 actions (lines 4191-4194) TRANSMIT:=off and FARM-P and FOP-P values kept (the buffer clear matters here). The Comm_Change_Lifetime value is an open Nathan value.")
w("- **PA2.** A local COMM_CHANGE with Y!=0 is refused with a 'change in progress' reply. The buffer and Y are left unchanged. Reason: no buffer swap in the middle of a handshake.")
w("- **PC1.** See ruling 10b.")
w("- **PC2.** The guard Y==0 on E63 is a project choice (Duke, N3). The book row has no Y condition. The guard narrows E63 and aligns it with E62. It has its own CONFORMANCE row, separate from the PA2 row.")
w("")
w("## Answered by Duke (items raised while applying the rulings)")
w("")
w("| # | Where | Question | Answer (Duke, 2026-11-28) |")
w("|---|---|---|---|")
w("| N1 | E84, E59, E60 | These rows print 'WT = …' without a dash. Action or comment? | RESOLVED. They are actions, in the actions column, matching E83's dashed WT load. E59 and E60 'Carrier_Duration_Only' is the ruling-8 typo for Carrier_Only_Duration (6.2.4.3). |")
w("| N2 | PA1 | After the abort Y stays at 2 or 3. Does Y need a reset? | RESOLVED. PA1 adds Y:=0 and clears the Comm Value Buffer. Both are labeled as part of the project addition (the book is silent; 4.2.2.5.4–5 gives only abort, notify and PERSISTENCE:=false). PA1 carries the full action list of the copied row: E83 (WT, TRANSMIT off, FARM-P/FOP-P kept) for the caller to S80, and E85 (TRANSMIT off, FARM-P/FOP-P kept) for the responder to S2. |")
w("| N3 | E63 | The chart adds the guard Y==0, which is not in the book row. | RESOLVED. Keep it as a labeled project choice (PC2). It narrows E63 and aligns it with E62. It has its own CONFORMANCE row, separate from PA2. |")
w("")
w("**D-STATES status:** passed from the book side (Duke, 2026-11-28), with N1 to N3 folded in.")
w("")
w("## Rows to review for order-dependent work (rule 3.D) — inference, not from the book")
w("")
w("Rule 3.D: no order-dependent work in transition actions; put it in entry or exit actions. The book lists these effects per transition, not per state. The only entry action in the chart is E64. Candidates for Duke's review before the hand code, because one effect reads or changes something that another effect or an exit action may also touch:")
w("")
w("- Rows with 'Switch transmit to receive' or 'Switch receive to transmit': E43, E48, E49, E50, E67.")
w("- Rows that read the Comm Value Buffer: E37, E63, E64, E68. Rows that load it: E31, E36, E62, E65, E69, E84. (E36 and E84 load HAIL directives while also setting TRANSMIT.)")
w("- Rows with Set X / Set Y plus another effect that reads X or Y: E53, E55, E56, E58–E60, E64, E68.")
w("- PA1: the hailing-channel switch, the Y:=0 and buffer clear, and the copied E83 or E85 actions on entry to S80 or S2.")
w("")
w("Whether any of these is truly order-dependent is not decided here.")
w("")
open(OUTMD,"w",encoding="utf-8",newline="\n").write("\n".join(out)+"\n")


# =====================================================================================
# CHECKS. The generator exits with an error if any check fails.
# =====================================================================================
import re
src = open(SRC, encoding="utf-8").read().split("\n")
fail = 0
def tok(x): return re.findall(r"[A-Za-z_0-9≠’\-]+", x)
# 1. word check: every word of every cell appears in the cited source lines
for r in rows:
    a_, b_ = (map(int, r[6].split("-")) if "-" in r[6] else (int(r[6]), int(r[6])))
    seg = " ".join(src[a_-1:b_])
    segtok = set(tok(seg.replace("_ ", "_")))
    segj = re.sub(r"\s+", "", seg)
    for field in (r[2], r[3], r[4], r[5]):
        for t in tok(field):
            if t in ("blank", "in", "book", "no", "action", "text"): continue
            if t not in segtok and t not in segj:
                print("WORD CHECK FAIL", r[1], t); fail += 1
# 2. chart check
chart = open(CHART, encoding="utf-8").read().split("\n")
expected_lines = {"E49":2,"E50":2,"E69":2,"E58":2,"E59":2,"E60":2}
book_rows = [r for r in rows if "repeat" not in r[1]]
exp_ids = [r[1] for r in book_rows]
pat = re.compile(r"^\s*(?:(\S+)\s*(?:-->\s*(\S+)\s*)?:\s*)(?:Entry:\s*)?(E\d+|PA\d+)\b")
found = {}
for l in chart:
    if l.lstrip().startswith("'"): continue
    m = pat.match(l)
    if m: found.setdefault(m.group(3), []).append(l)
for e in exp_ids:
    n = len(found.get(e, []))
    if n != expected_lines.get(e, 1):
        print("CHART LINE COUNT FAIL", e, n, "expected", expected_lines.get(e, 1)); fail += 1
extra = [e for e in found if e.startswith("E") and e not in exp_ids]
if extra: print("CHART HAS EVENTS NOT IN BOOK ROWS", extra); fail += 1
if "E54" in found: print("CHART HAS E54"); fail += 1
# BOOK comment lines: table, event, page, source lines must match the rows
ctext = "\n".join(chart)
for r in book_rows:
    key = f"' BOOK {r[0]} {r[1]} | p.{r[7]} | L{r[6].replace('-', '-')}"
    if key not in ctext:
        print("CHART COMMENT MISMATCH", key); fail += 1
tot = sum(len(v) for k, v in found.items() if k.startswith("E"))
if tot != 49: print("BOOK LINE TOTAL", tot, "expected 49"); fail += 1
if len(found.get("PA1", [])) != 2 or len(found.get("PA2", [])) != 1:
    print("PA LINES", len(found.get("PA1", [])), len(found.get("PA2", []))); fail += 1
# undashed comments must not be effects
for bad in ("HAIL_RADIATED", "COMM_CHANGE_SENT", "ENTER_S50"):
    if any(bad in l for l in chart if not l.lstrip().startswith("'")): print("REMOVED NAME STILL IN CHART", bad); fail += 1
# N1: WT actions kept in E84, E59, E60
for e, tokn in (("E84","WT:=Carrier_Only_Duration"),("E59","WT:=Carrier_Duration_Only"),("E60","WT:=Carrier_Duration_Only")):
    if not all(tokn in l for l in found[e]): print("N1 WT ACTION MISSING", e); fail += 1
# N2: PA1 effects. Caller branch carries all E83 actions, responder branch carries all E85 actions.
common = ("PERSISTENCE:=false","Y:=0","CVB:=clear","SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE","NOTIFY(comm_change_failed","KEEP_FARM_P_AND_FOP_P_VALUES","TRANSMIT:=off")
for l in found["PA1"]:
    need = common + (("WT:=Reconnect_Wait_Duration",) if "CALLER==true" in l else ())
    for n in need:
        if n not in l: print("PA1 EFFECT MISSING", n); fail += 1
e83 = found["E83"][0]; e85 = found["E85"][0]
for n in ("WT:=Reconnect_Wait_Duration","TRANSMIT:=off","KEEP_FARM_P_AND_FOP_P_VALUES"):
    if n not in e83: print("E83 LINE LACKS", n); fail += 1
for n in ("TRANSMIT:=off","KEEP_FARM_P_AND_FOP_P_VALUES"):
    if n not in e85: print("E85 LINE LACKS", n); fail += 1
if any(re.match(r"^\s*S6[12]\s*-->.*PA1", l) for l in chart): print("PA1 HAS A TIMER LINE ON S61/S62"); fail += 1
# N3: E63 keeps Y==0
if "[Y==0]" not in found["E63"][0]: print("E63 LACKS Y==0 GUARD"); fail += 1
if "PC2" not in ctext: print("PC2 NOT LABELED"); fail += 1
# form counts
internal_state = sum(1 for e in ("E38","E44","E45","E53","E63") for l in found[e] if re.match(r"^\s*S\d+\s*:", l))
entry = sum(1 for l in found["E64"] if "Entry:" in l)
root_internal = sum(1 for e in ("E51","E52","E62") for l in found[e] if re.match(r"^\s*HalfDuplex\s*:", l))
if (internal_state, entry, root_internal) != (5, 1, 3): print("FORM COUNTS", internal_state, entry, root_internal); fail += 1
if fail:
    print("CHECKS FAILED:", fail); sys.exit(1)
print("checks ok: rows", len(rows), "book lines", tot, "internal", internal_state, "root internal", root_internal, "entry", entry)
