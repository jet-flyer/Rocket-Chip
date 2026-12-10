# Project rulings, addendum 2026-12-09 (Step 3 reconnect: J5 and J10 N9)

Written 2026-12-09 (America/Chicago) for Step 3a of `docs/plans/active/ITEM3_CLOSEOUT_PLAN_2026-12-09.md`. Earlier rulings files are frozen under `tools/stars_prox/spec/`, so this file records Step 3 amendments and removals.

## Amendments

| Id | Field | Was | Now |
|---|---|---|---|
| PA1 | Applies to | PA1_S80, PA1_S2 | PA1_S80 |
| N2 | Applies to | PA1_S80, PA1_S2 | PA1_S80 |
| HC1 | Applies to | E83, PA1_S80, PA1_S2, PA4 | E83, PA1_S80, PA4 |

## Removals

| Kind | Row | Value | Reason |
|---|---|---|---|
| project_row | PA1_S2 | | J5: 211.0-B-6 §6.2.4.10.1 makes Comm_Change_Lifetime a caller activity only; responder recovers via E85 or PA4 |
| project_action | PA1_S80 | Clear the Comm Value Buffer | J5: E64 requires Y=1 or Y=3 and E84 reloads HAIL into CVB |
| added_action | E83 | Clear the Comm Value Buffer | J10 N9: E84 reloads HAIL into CVB and Y=0 prevents E64 |
| project_action | PA4 | Clear the Comm Value Buffer | J10 N9: Y=0 prevents E64 and E62/E69 reload CVB |
| citation | PA1_S2 | Set Y = 0 | J5: PA1_S2 removed |
| citation | PA1_S2 | Reconfigure the transceiver back to the hailing channel and rate | J5: PA1_S2 removed |
