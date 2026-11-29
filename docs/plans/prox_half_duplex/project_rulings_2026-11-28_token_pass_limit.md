# Project rulings, addendum 2026-11-28 (the token pass limit: E83 for the caller, PA4 for the responder; PA5, a new COP-P session after a one-end reboot)

Written 2026-11-28 (America/Chicago), after `project_rulings.md`, `project_rulings_2026-11-28_duke_addendum.md` and `project_rulings_2026-11-28_hailing_default.md` were committed. All three are under `docs/plans/`, which freezes on commit (`PROTECTED_FILES.md`), so none is edited. This file is a third **dated addendum**. The oracle (`tools/stars_prox/book_model.py`) reads the four files in this order: `project_rulings.md`, `project_rulings_2026-11-28_duke_addendum.md`, `project_rulings_2026-11-28_hailing_default.md`, this file. Same table grammar.

Source: Duke, ruling in the room, 2026-11-28, after Buzz's bench of `a1beaa83`: a station-only reboot with the session on 500/10 never relocked. The station came back on the hail preset (HC1) and hailed; the vehicle on 500 heard nothing, reached the limit, went to S2 and stayed on 500, because nothing reconfigured its transceiver. Duke named this addition PA3; PA3 is already the id of his S56 ruling in `project_rulings_2026-11-28_duke_addendum.md` (an id that exists is an error), so it is PA4 here.

PA5 source: Nathan, 2026-11-28 23:01 (America/Chicago), approved fixing the reboot command stall; Duke's preferred book fix, a one-end reboot starts a new session. Buzz's bench of `96e59d5e` (23:03): a vehicle-only reboot with the session on 250/10 relocked, then DISARM got no ACK. The station kept its V(S) while the new vehicle FARM-P started at V(R) = 0 (211.0-B-6 7.3.1 RE0). PA5 is the next free project-addition id (PA1 to PA4 exist; `prox_check` and `git grep` find no other PA5).

## Rulings

| Id | Source | Applies to | Kind | Ruling |
|---|---|---|---|---|
| PA4 | Duke, 2026-11-28 (room) | E83, PA4 | behavior | Project addition for the responder at the token pass limit. Trigger: E83's event, 'Token Pass attempts exceeded (Maximum_Failed_Token_Passes)'. 211.0-B-6 Annex C counts the S50-S56-S58-S62-E50-S51-S52-S50 cycles of 'the transceiver' before E83 and names no role. Table 6-10 E83 is the caller's row: it reconfigures the caller's transceiver and goes to S80, so it carries the added condition Role = caller, and its book actions are unchanged. The responder takes PA4 to S2 (as PA1_S2 and E85, not S80): reconfigure the transceiver back to the hailing channel and rate (E83's reconfigure action; the value is HC1), set TRANSMIT off and keep the FARM-P and FOP-P values (E85), and Y := 0 and the Comm Value Buffer clear (N9). The book has no responder row here: E85 needs a CARRIER_LOSS_TIMER expiry in S60, which a lost partner never gives. Basis: Annex C and E83 for the trigger, E85 and PA1_S2 for where it lands. Maximum_Failed_Token_Passes is Optional in Annex C with no default; the project value is 4 (`flight_mac_mib`, `src/starcom_adapt/byte_pump.cpp`), recorded in `starcom/docs/CONFORMANCE.md` beside Comm_Change_Lifetime. |
| PA5 | Nathan + Duke, 2026-11-28 | E83, PA4, E85 | project step | A new COP-P session after a one-end reboot. Trigger: a PLCW whose N(R) is behind NN(R), 'Invalid N(R)—too small' (211.0-B-6 7.2.3.3 note 5 b). Within one session the far FARM-P V(R) only moves on (RE4) or is set by this end's own SET V(R) (RE2, which carries NN(R), 7.2.3.2.2 b), so N(R) < NN(R) means the far end ran RE0 (7.3.1): it started a new session (7.2.3.3 note 1). The book's own recovery is SE4 (Resync if Resync_Local, otherwise the local controller decides: 4.3.3, Annex C Resync_Local), and with the project Synch_Timeout of 0 the SYNCH_TIMER never expires (7.2.3.1.3), so SE4 never comes. The local controller then starts a new session at this end too: FOP-P Initialize (7.2.3.1.1, through SE7: V(S) = 0, the Sent queue cleared) and FARM-P RE0 (7.3.1: V(R) = 0). It runs only while Synch_Timeout is 0 and no SET V(R) activity of this end is running. Not a chart row: COP-P owns it (`coppOnPlcw`, `starcom/src/ccsds/copp.cpp`), for both roles. It narrows the 'Utilize (do not reset)' of E83, PA4 and E85: the values are kept until the far end's PLCW shows it started a new session. A station-only reboot is not covered: the vehicle sends only expedited frames, so the new station FARM-P never reports an N(R) the vehicle FOP-P can judge (see `starcom/docs/CONFORMANCE.md`). |
| N9 | Duke, 2026-11-28 (room) | E83, PA4 | behavior | E83 (caller) and PA4 (responder) add Y := 0 and the Comm Value Buffer clear, as N2 does for PA1. The book row E83 is silent on Y. If the limit is reached while a COMM_CHANGE is in flight (Y = 1, 2 or 3), the end would otherwise hail with a stale Y, and PA2 would refuse every later local COMM_CHANGE. The buffer still holds the ended change's value, and E64 would run on a later S50 entry against it. A reset that happens only as a side effect of the adapter's radio restart cannot be seen by the chart, the oracle or prox_check, so both are actions of both rows. Labeled as a project addition. |

## Amendments

| Id | Field | Was | Now |
|---|---|---|---|
| HC1 | Applies to | E83, PA1_S80, PA1_S2 | E83, PA1_S80, PA1_S2, PA4 |

HC1 also gives the value of PA4's return to the hailing channel and rate: the one Hailing_Channel and Hailing_Data_Rate setting, the boot default.

## Project choices (conditions added to a book row, and the order of rows)

| Id | Row | Kind | Value |
|---|---|---|---|
| PA4 | E83 | add condition | Role = caller |

## Project actions added to a book row

A piece the project adds to the printed effects of a book row. The oracle adds it to the row's required effects (and its assignment), so the chart must carry a hook tagged with it.

| Row | Piece | Ruling |
|---|---|---|
| E83 | Set Y = 0 | N9 |
| E83 | Clear the Comm Value Buffer | N9 |

## Project rows (rows that are not in Tables 6-10, 6-11, 6-12)

| Row | Event | From | To | Condition | Ruling |
|---|---|---|---|---|---|
| PA4 | Token Pass attempts exceeded (Maximum_Failed_Token_Passes) | S50 | S2 | Role = responder | PA4 |

## Project row actions

Each piece is a book line copied from the cited row, or project text. The 'From' column names where the text comes from.

| Row | Piece | From |
|---|---|---|
| PA4 | Reconfigure the transceiver back to the hailing channel and rate | Duke, 2026-11-28; E83 precedent; value HC1 |
| PA4 | Set TRANSMIT = off | E85 |
| PA4 | Set Y = 0 | Duke N9 |
| PA4 | Clear the Comm Value Buffer | Duke N9 |
| PA4 | Utilize (do not reset) existing FARM-P and FOP-P variable values | E85 |

## Citations (a tag of the row must quote this text and cite this ruling)

| Ruling | Row | Quoted text |
|---|---|---|
| PA4 | E83 | Role = caller |
| HC1 | PA4 | Reconfigure the transceiver back to the hailing channel and rate |
| N9 | E83 | Set Y = 0 |
| N9 | PA4 | Set Y = 0 |
