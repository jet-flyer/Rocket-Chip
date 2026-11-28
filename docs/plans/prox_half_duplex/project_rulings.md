# Project rulings for the Prox-1 half-duplex machine (CCSDS 211.0-B-6 Tables 6-10, 6-11, 6-12)

Written 2026-11-28 (America/Chicago). This file is the second input of the independent oracle (`tools/stars_prox/book_model.py`). The first input is `book_tables.md`. Nothing else feeds the oracle: not the chart, not `rows.json`, not the guard and action code.

**What this file is.** `book_tables.md` copies the book. Wherever the project reads the book in a way that is not the plain words, adds a row, adds a condition or leaves out a printed line, that fact is one row of this file, with its source. The oracle refuses to apply any of these silently: it looks the ruling up here, by id and by row, every time it uses one, and it stops with an error if the row is not listed. `tools/stars_prox/prox_check.py` and the host test then fail if a ruling is never used (structural rulings) or never exercised by a case (behavior rulings).

**Sources.** `Duke D-STATES` is Duke's review of the book-first chart on 2026-11-28 (the rulings table of `book_tables.md`, "Duke 1" to "Duke 10b", and his answers N1 to N3). `plan` is `docs/plans/ITEM3_STARS_CODEGEN_ROUTE_PLAN_2026-11-28.md`. `CONFORMANCE Cn` is the project row id of the chart header (`docs/plans/prox_half_duplex/ProxHalfDuplex.plantuml`) and of `starcom/docs/CONFORMANCE.md`. `agent` marks a reading that the first chart made without a separate ruling and that Duke's D-STATES pass accepted as part of the chart. These are listed so that they are visible. They are still open for Duke to confirm.

Grammar for the machine-readable tables: conditions use the book's words `X = n`, `Y = n`, `Y ≠ n`, `Y = a .OR. Y = b`, `NEED_PLCW is true|false`, `Carrier Lock = true|false` and the project words `Role = caller|responder`, `State ≠ Sn`, joined by `.AND.`. Quoted texts are copied from `book_tables.md` character for character, including the book's typos.

## Rulings

Kind: `behavior` (the oracle's expected result depends on it, so a case must exercise it), `structural` (it shapes which rows exist; the oracle must apply it while building the rows), `reading` (it fixes the meaning of printed text; applied while building rows).

| Id | Source | Applies to | Kind | Ruling |
|---|---|---|---|---|
| U1 | Duke D-STATES 1 | E34, E38 | behavior | Undashed lines are comments, not actions. E34 'Hail Radiated'. E38 'Setting PERSISTENCE blocks the transmission of data from data services. …'. |
| U2 | Duke D-STATES 2 | E36 | reading | In E36 'Set Load HAIL directives to Comm Value Buffer' the word 'Set' is stray. The action loads the HAIL directives into the Comm Value Buffer, as in E31 and E84. |
| U3 | Duke D-STATES 3 | E38, E51, E52, E53, E55, E56, E58, E59, E60, E62, E63, E64, E66, E67, E68 | behavior | A Y or X value in a result cell is an assignment. Exception: E38 (the result cell 'S50 Y=0' assigns nothing; book ambiguity kept, Y stays unchanged). |
| U4 | Duke D-STATES 4 | E62 | behavior | The start cell 'Any State other than State S50 Y=0' means: not S50 AND Y = 0. |
| U5 | Duke D-STATES 5 | E64 | behavior | E64 is an entry action of S50, guarded by Y = 1 .OR. Y = 3. There is no synthetic event. |
| U6 | Duke D-STATES 1 | E66 | behavior | 'COMM_CHANGE Sent' is a comment. Sending COMM_CHANGE is S56's job in Table 6-4, not an E66 action. |
| U7 | Duke D-STATES 1 | E48, E56 | behavior | 'back-up action for missed token' (E48) and 'Transmission of RNMD complete' (E56) are comments. |
| U8 | Duke D-STATES 6 | E53, E55 | structural | There is no E54 row in the book (numbering gap). No row is added. |
| U9 | Duke D-STATES 7 | E44, E45, E47, E48, E50 | behavior | 'Carrier Lock' is CARRIER_ACQUIRED (211.0-B-6 6.5.2, Table 6-4 S62). Project input CONFORMANCE C2. |
| U10 | Duke D-STATES 8 | E57, E59, E60 | behavior | 'Tail_Duration' (E57) means Tail_Idle_Duration (211.0-B-6 section 6.2.4.5). 'Carrier_Duration_Only' (E59, E60) means Carrier_Only_Duration (211.0-B-6 section 6.2.4.3). The printed text is quoted; the code uses the real names. |
| U11 | Duke D-STATES 9 | E37 | behavior | VALID_FRAME is an implementation choice (the Hail_Response setting), not a deviation. The book's other trigger, SYMBOL_INLOCK_STATUS = true, relates to CONFORMANCE C3. |
| U12a | Duke D-STATES 10a | E38, E44, E45, E53, E63 | behavior | Self-transitions are internal: no exit, no re-entry. |
| U12b | Duke D-STATES 10b | E39, E65, E53, E55 | behavior | Project choice PC1: see below. |
| N1 | Duke D-STATES N1 | E59, E60, E84 | reading | The undashed 'WT = …' lines of E84, E59 and E60 are actions. |
| N2 | Duke D-STATES N2 | PA1_S80, PA1_S2 | behavior | PA1 adds Y := 0 and the Comm Value Buffer clear, and carries the full action list of the copied row (E83 for the caller, E85 for the responder). See PA1 below. |
| N3 | Duke D-STATES N3 | E63 | behavior | E63 carries the guard Y = 0: project choice PC2. |
| N4 | agent, accepted in the D-STATES chart, open for Duke | E84 | reading | The last dashed line of E84, 'Implementations may consider alternative values for: Carrier_Only_Duration, …', states an option. It is not an action. |
| N5 | agent, accepted in the D-STATES chart, open for Duke | E58, E61 | reading | E58: the undashed line 'Both nodes have no more data to send; Notify vehicle controller: End of Session(# octets received)' holds a comment ('Both nodes have no more data to send') and an action (the Notify). E61: 'Not shown on half duplex state transition diagram' is a comment. |
| N6 | agent, accepted in the D-STATES chart, open for Duke | E66 | behavior | The result cell 'S58 Y=2' repeats the start cell 'S56 Y=2'. The assignment Y := 2 would change nothing, so it is not made. |
| N7 | agent, accepted in the D-STATES chart, open for Duke | E47 | structural | The second E47 row of Table 6-11 (file line 4229, 'Same event - provided for clarity') is the same event as Table 6-10 E47. It is not a second row. |
| N8 | agent, accepted in the D-STATES chart, open for Duke | E85 | behavior | E85 reads 'Responder’s CARRIER_LOSS_TIMER expires'. The event exists only for the responder, so the row carries no role condition. |
| PA1 | CONFORMANCE C5; plan 3.5 | PA1_S80, PA1_S2 | behavior | Project addition: Comm_Change_Lifetime expiry (211.0-B-6 6.2.4.10, 4.2.2.5.3 to 4.2.2.5.5). See the project rows. The value of Comm_Change_Lifetime is an open value (Nathan). |
| PA2 | CONFORMANCE C8 | PA2 | behavior | Project addition: a local COMM_CHANGE with Y ≠ 0 is refused with a 'change in progress' reply. The Comm Value Buffer and Y stay as they are. |
| PC1 | CONFORMANCE C9; Duke D-STATES 10b | E39, E65 | behavior | Project choice: S50 guard order for No Frames Pending: E53 and E55 first (X), then E65 (Y = 2), then E39 (Y = 0). E39 and E65 add X ≠ 1 .AND. X ≠ 4. |
| PC2 | CONFORMANCE C10; Duke D-STATES N3 | E63 | behavior | Project choice: E63 carries the guard Y = 0. It narrows E63 and aligns it with E62, so PA2 handles Y ≠ 0. |

## Comment pieces (printed lines that are not actions)

| Row | Exact book text | Ruling |
|---|---|---|
| E34 | Hail Radiated | U1 |
| E38 | Setting PERSISTENCE blocks the transmission of data from data services. Now only send from the MAC queue. Therefore, no frames pending occurs. | U1 |
| E48 | back-up action for missed token | U7 |
| E56 | Transmission of RNMD complete | U7 |
| E66 | COMM_CHANGE Sent | U6 |
| E84 | Implementations may consider alternative values for: Carrier_Only_Duration, Acquisition_Idle_Duration, Tail_Idle_Duration, Hail_Wait_Duration for reconnections. | N4 |
| E58 | Both nodes have no more data to send | N5 |
| E61 | Not shown on half duplex state transition diagram | N5 |

## Name corrections (printed name, real name)

| Printed | Real | Where | Ruling |
|---|---|---|---|
| Tail_Duration | Tail_Idle_Duration | E57 event | U10 |
| Carrier_Duration_Only | Carrier_Only_Duration | E59, E60 action | U10 |

## Condition readings (a book cell is read in a way that is not its plain words)

| Row | Cell | Exact book text | Reading | Ruling |
|---|---|---|---|---|
| E62 | start | Any State other than State S50 Y=0 | State ≠ S50 .AND. Y = 0 | U4 |
| E64 | start | Y = 1 .OR. Y=3 | entry of S50 .AND. Y = 1 .OR. Y = 3 | U5 |
| E44, E45, E47, E48, E50 | event | Carrier Lock = true | Carrier Lock = true (CARRIER_ACQUIRED) | U9 |
| E37 | event | Valid Transfer Frame Received (or SYMBOL_INLOCK_STATUS = true)—implementation option. (See Hail_Response MIB parameter.) | trigger VALID_FRAME | U11 |
| E85 | event | Responder’s CARRIER_LOSS_TIMER expires | trigger CARRIER_LOSS_TIMER_EXPIRES, no role condition | N8 |

## Result-cell assignments that are not made

| Row | Result cell | Why | Ruling |
|---|---|---|---|
| E38 | S50 Y=0 | book ambiguity kept: Y is left unchanged | U3 |
| E66 | S58 Y=2 | equals the start cell condition Y = 2: no change | N6 |

## Citations (a tag of the row must quote this text and cite this ruling)

| Ruling | Row | Quoted text |
|---|---|---|
| U1 | E34 | Hail Radiated |
| U1 | E38 | Setting PERSISTENCE blocks the transmission of data from data services. Now only send from the MAC queue. Therefore, no frames pending occurs. |
| U2 | E36 | Set Load HAIL directives to Comm Value Buffer |
| U3 | E38 | S50 Y=0 |
| U3 | E62 | Y=1 |
| U3 | E63 | Y=2 |
| U3 | E67 | Y=3 |
| U4 | E62 | Any State other than State S50 Y=0 |
| U5 | E64 | Y = 1 .OR. Y=3 |
| U6 | E66 | COMM_CHANGE Sent |
| U7 | E48 | back-up action for missed token |
| U7 | E56 | Transmission of RNMD complete |
| U9 | E44 | Carrier Lock = true |
| U9 | E45 | Carrier Lock = true |
| U9 | E47 | Carrier Lock = true |
| U9 | E48 | Carrier Lock = false |
| U9 | E50 | Carrier Lock = false |
| U10 | E57 | WT = 1 Tail_Duration Timeout |
| U10 | E59 | WT = Carrier_Duration_Only |
| U10 | E60 | WT = Carrier_Duration_Only |
| U11 | E37 | Valid Transfer Frame Received (or SYMBOL_INLOCK_STATUS = true)—implementation option. (See Hail_Response MIB parameter.) |
| N1 | E84 | WT = Carrier_Only_Duration |
| N4 | E84 | Implementations may consider alternative values for: Carrier_Only_Duration, Acquisition_Idle_Duration, Tail_Idle_Duration, Hail_Wait_Duration for reconnections. |
| N5 | E58 | Both nodes have no more data to send |
| N5 | E61 | Not shown on half duplex state transition diagram |
| N6 | E66 | Y=2 |
| N8 | E85 | Responder’s CARRIER_LOSS_TIMER expires |
| N2 | PA1_S80 | Set Y = 0 |
| N2 | PA1_S2 | Set Y = 0 |
| N3 | E63 | Y = 0 |
| U12b | E39 | X ≠ 1 .AND. X ≠ 4 |
| PC1 | E39 | X ≠ 1 .AND. X ≠ 4 |
| PC1 | E65 | X ≠ 1 .AND. X ≠ 4 |
| PC2 | E63 | Y = 0 |

## Project choices (conditions added to a book row, and the order of rows)

| Id | Row | Kind | Value |
|---|---|---|---|
| PC1 | E39 | add condition | X ≠ 1 .AND. X ≠ 4 |
| PC1 | E65 | add condition | X ≠ 1 .AND. X ≠ 4 |
| PC1 | S50 No Frames Pending | priority | E53, E55, E65, E39 |
| PC2 | E63 | add condition | Y = 0 |

## Project rows (rows that are not in Tables 6-10, 6-11, 6-12)

| Row | Event | From | To | Condition | Ruling |
|---|---|---|---|---|---|
| PA2 | Receive Local COMM_CHANGE Directive (LCCD) | any | no state change | Y ≠ 0 | PA2 |
| PA1_S80 | Comm_Change_Lifetime expires | any | S80 | Y = 2 .OR. Y = 3 .AND. Role = caller | PA1 |
| PA1_S2 | Comm_Change_Lifetime expires | any | S2 | Y = 2 .OR. Y = 3 .AND. Role = responder | PA1 |

## Project row actions

Each piece is a book line copied from the cited row, or project text. The 'From' column names where the text comes from.

| Row | Piece | From |
|---|---|---|
| PA2 | Reply to the local controller: change in progress | CONFORMANCE C8 |
| PA1_S80 | Notify vehicle controller: Comm_Change failed | 211.0-B-6 4.2.2.5.4 |
| PA1_S80 | Set PERSISTENCE = false | 211.0-B-6 4.2.2.5.5 |
| PA1_S80 | Set Y = 0 | Duke N2 |
| PA1_S80 | Clear the Comm Value Buffer | Duke N2 |
| PA1_S80 | Reconfigure the transceiver back to the hailing channel and rate | Duke N2; E83 precedent |
| PA1_S80 | WT = Reconnect_Wait_Duration | E83 |
| PA1_S80 | Set TRANSMIT = off | E83 |
| PA1_S80 | Utilize (do not reset) existing FARM-P and FOP-P variable values | E83 |
| PA1_S2 | Notify vehicle controller: Comm_Change failed | 211.0-B-6 4.2.2.5.4 |
| PA1_S2 | Set PERSISTENCE = false | 211.0-B-6 4.2.2.5.5 |
| PA1_S2 | Set Y = 0 | Duke N2 |
| PA1_S2 | Clear the Comm Value Buffer | Duke N2 |
| PA1_S2 | Reconfigure the transceiver back to the hailing channel and rate | Duke N2; E85 precedent |
| PA1_S2 | Set TRANSMIT = off | E85 |
| PA1_S2 | Utilize (do not reset) existing FARM-P and FOP-P variable values | E85 |