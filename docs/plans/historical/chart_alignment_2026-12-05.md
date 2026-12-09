# W1: Chart alignment with 211.0-B-6 Chapter 6 (2026-12-05)

Record of plan step W1. Read-only against the chart and the code: no change to `ProxHalfDuplex.plantuml`, to `src/starcom_adapt/prox_gen/`, to STARS, or to its template. Code pointers are on `grok/p33-step-list` at `64ebdb01` (same tree as `origin/main` `ba5a816d` for the firmware). Book text is the box copy `/workspace/211x0b6e1.txt` (CCSDS 211.0-B-6, July 2020). Line numbers in this file are newline counts in that text, the same method as `book_tables.md`.

Duke's rulings on the first W1 findings came in the same day and are folded in here. They are review input, not approval of CONFORMANCE wording.

## Counts

The book's half-duplex set is Table 6-2 (S1, S2, S80; lines 2887, 2895, 2907) plus Table 6-4 (15 states; lines 2991-3053). That is 18 states, and it matches the chart (`tools/stars_prox/ProxHalfDuplex.plantuml` and `tools/stars_prox/generated/rows.json`: 18 leaves). Table 6-3 is full duplex. Table 6-5 is simplex.

Tables 6-10, 6-11 and 6-12 have 44 printed rows and 43 distinct event numbers (E29 to E53, E55 to E69, E83 to E85). E54 does not appear anywhere in the book. E47 is printed twice: once in Table 6-10 (line 4143) and once in Table 6-11 (line 4229, "Same event - provided for clarity").

Six book rows have two starting states (E49, E50, E58, E59, E60, E69). The chart splits each of those into two lines. The chart also has four project rows: PA1_S80, PA1_S2, PA2 and PA4.

Confirmed: 43 event numbers + 6 two-source splits + 4 project rows = 53 chart rows. `rows.json` has 53. The book does not support 52. CONFORMANCE line 54 still says "18 states, 52 rows"; that wording is for W12, after Duke signs off.

Hail_Lifetime expiry has no state-table row (confirmed, §6.2.4.14, lines 3387-3393). E80 and E81 are Table 6-7, full duplex, and are not in this chart. E82, the full-duplex responder row, is the precedent for PA4's retune.

## States (Tables 6-2 and 6-4)

Mode, TRANSMIT (T) and SS in `kStateFx` (`starcom/src/ccsds/mac.cpp:63-92`) match the book for all 18 states. Receiver on/off in `macPhy` (`mac.cpp:1369-1396`) also matches (receive is off in S1 and in the half-duplex send states, on otherwise).

| State | Book name | Table | File line | MODE | T | SS | Rx (book) | Chart | `kStateFx` |
|---|---|---|---|---|---|---|---|---|---|
| S1 | Inactive | 6-2 | 2887 | inactive | off | 0 | off | yes | yes |
| S2 | Waiting for Hail | 6-2 | 2895 | connecting-L | off | 0 | on | yes | yes |
| S80 | Reconnect | 6-2 | 2907 | active | off | 0 | on | yes | yes |
| S11 | Start Hail Action | 6-4 | 2991 | connecting-T | on | 1 | off | yes | yes |
| S12 | Send Hail Acquisition | 6-4 | 2994 | connecting-T | on | 2 | off | yes | yes |
| S13 | Send Hail Directives | 6-4 | 2997 | connecting-T | on | 3 | off | yes | yes |
| S14 | Send Hail Tail | 6-4 | 3010 | connecting-T | on | 4 | off | yes | yes |
| S36 | Wait for Hail Response | 6-4 | 3014 | connecting-T | off | 5 | on | yes | yes |
| S51 | Radiate Carrier Only | 6-4 | 3017 | active | on | 1 | off | yes | yes |
| S52 | Radiate Acquisition Idle | 6-4 | 3020 | active | on | 2 | off | yes | yes |
| S50 | Data Services (send) | 6-4 | 3023 | active | on | 0 | off | yes | yes |
| S54 | Terminate Reply | 6-4 | 3030 | active | on | 3 | off | yes | yes |
| S55 | Tail before Quit | 6-4 | 3041 | active | on | 7 | off | yes | yes |
| S56 | Token Pass or COMM_CHANGE | 6-4 | 3043 | active | on | 6 | off | yes | yes |
| S58 | Tail before Switch | 6-4 | 3046 | active | on | 4 | off | yes | yes |
| S60 | Data Services (receive) | 6-4 | 3048 | active | off | 0 | on | yes | yes |
| S61 | Awaiting First Frame | 6-4 | 3050 | active | off | 1 | on | yes | yes |
| S62 | Wait for Carrier | 6-4 | 3053 | active | off | 2 | on | yes | yes |

## Row table

"Chart" is yes (same from, to, and guards as the book), no (missing), or different (present, with a project or code difference). "Live path" is how the firmware takes the row today: through the generated machine (`prox_run` / `runChart` / `proxLocalCommChange`), as hand-written code in `mac.cpp`, both (the chart runs when a dispatcher is bound, and `mac.cpp` still has a fallback), or not wired (the chart row exists but is not sent). Hook lines are the first hook body for that row under `src/starcom_adapt/prox/`.

### Table 6-10 (lines 4046-4196, pages 6-27 to 6-29)

| Book row | From → to | Chart | Hook | Live path / `mac.cpp` | Note |
|---|---|---|---|---|---|
| E29 (4051-4052) | S1 → S2 | yes | `prox_other_rows_impl.cpp:34` | hand-coded `macSetMode` 866-874 | NEED_PLCW true on half duplex. |
| E30 (4053-4061) | S2 → S51 | different | `prox_other_rows_impl.cpp:39` | hand-coded `macOnHailReceived` 941-956 | Chart adds PA7, `START_NEW_COP_P_SESSION` (J14, to replace with J11). |
| E31 (4062-4067) | S1 → S11 | yes | `prox_other_rows_impl.cpp:64` | hand-coded `macSetMode` 876-893 | |
| E32 (4068-4069) | S11 → S12 | yes | `prox_other_rows_impl.cpp:84` | hand-coded `macWaitExpiredConnect` 405-408 | |
| E33 (4070-4078) | S12 → S13 | yes | `prox_other_rows_impl.cpp:94` | hand-coded 410-412 | |
| E34 (4079-4080) | S13 → S14 | yes | `prox_other_rows_impl.cpp:104` | hand-coded `macOnFifoEmpty` 1019-1026 | "Hail Radiated" is a comment (Duke ruling 1). |
| E35 (4081-4084) | S14 → S36 | yes | `prox_other_rows_impl.cpp:109` | hand-coded 414-418 | |
| E36 (4085-4091) | S36 → S11 | different in code | `prox_other_rows_impl.cpp:124` | hand-coded 420-424 | Book notify is "If CARRIER ONLY RECEIVED, send carrier received notification to C&DH" (also Annex D notice 11, DLL-196, lines 6907-6910, which cites Table 6-10 E36). `mac.cpp:424` always sends `hail_repeat`. That name hides which notice it is. Duke, 2026-12-05: the notify must be conditional; fix in W5. The chart hook already names the condition. |
| E37 (4092-4099) | S36 → S60 | yes | `prox_other_rows_impl.cpp:144` | hand-coded `macOnValidFrame` 976-983 | VALID_FRAME is in `prox_run` but this path is not dispatched through the chart. |
| E38 (4112-4118) | S50 → S50 (internal) | yes (chart) / different in code | `prox_other_rows_impl.cpp:164` | hand-coded `halfExpiredS50` 585-598 | Book has no Y condition on the event. "Y=0" sits in the resulting-state column (line 4113). The chart has no Y guard, which matches the book. `mac.cpp:595` applies the row only when Y is 0. Duke, 2026-12-05: remove that guard, or justify it with a three-part entry (plan J28, to replace in W5). |
| E39 (4119-4121) | S50 Y=0 → S56 | different | `prox_guards_impl.cpp:25` | hand-coded `macOnNoFramesPending` 1088-1092 | Chart adds `X!=1 && X!=4` (PC1). The book gives no priority among the S50 "no frames pending" rows. Duke, 2026-12-05: the chart order (E53 and E55 first) is a book reading where the book is silent, not a deviation, and it is the only order that lets the RNMD go out. The hand-coded path takes E39 first and has no X guard, so when NEED_PLCW is already false it starves E53 and E55. Host test in `starcom/tests/unit/test_mac.cpp` (`test_half_s50_e39_before_e53_e55`). Ran 2026-12-05 in a standalone starcom host build: confirmed on both X=1 (E39 to S56, X stays 1) and X=4 (E39 to S56, X stays 4). The test pins that starvation until W5. Fix in W5. |
| E40 (4122-4123) | S51 → S52 | yes | `prox_other_rows_impl.cpp:174` | hand-coded `macWaitExpiredHalf` 714-717 | |
| E41 (4124-4126) | S52 → S50 | yes | `prox_other_rows_impl.cpp:184` | both, `halfExpiredS52` 631 | Live: `MacChartEvent::wt_timeout_acquisition_idle`. |
| E42 (4127-4128) | S56 Y=0 → S58 | yes | `prox_guards_impl.cpp:31` | hand-coded 1042-1046 and 1094-1097 | `runChart` is not called on this path. |
| E43 (4129-4132) | S58 Y≠2 → S62 | yes | `prox_guards_impl.cpp:37` | hand-coded `halfExpiredS58` 664-668 | `runChart` is used only for the Y=2 sister row E67. |
| E44 (4133-4136) | S60 → S60 (internal) | yes | `prox_guards_impl.cpp:43` | hand-coded `halfExpiredS60` 674-677 | |
| E45 (4137-4140) | S61 → S61 (internal) | yes | `prox_guards_impl.cpp:49` | hand-coded `halfExpiredS61` 688-691 | |
| E46 (4141-4142) | S61 Y≠3 → S60 | yes | `prox_guards_impl.cpp:55` | hand-coded `macOnValidFrame` 990-993 | Actions blank in the book. `valid_frame` is dispatched only for E68. |
| E47 (4143) | S62 → S61 | yes | `prox_other_rows_impl.cpp:469` (`E47_no_effect`) | both, `runE47FromValidFrame` 784-794; also hand-coded `macSetCarrierAcquired` 1294-1296 | Book actions are blank (ruling N7). |
| E47 repeat (4229, Table 6-11) | S62 → S61 | yes (same chart line) | same | same | Not a second chart row. "Same event - provided for clarity." |
| E48 (4144-4146) | S60 → S51 | yes | `prox_guards_impl.cpp:61` | hand-coded `halfExpiredS60` 680-683 | |
| E49 (4147-4148) | S60 → S51 and S61 → S51 | yes (split) | `prox_other_rows_impl.cpp:244` | hand-coded `macOnToken` 1277-1284 | Two chart lines, one hook. |
| E50 (4149-4155) | S62 → S51 and S61 → S51 | yes (split) | `prox_guards_impl.cpp:67` | hand-coded `halfExpiredMiss` 528-544, 694-703 | Two notify hooks, one per from-state. |
| E83 (4168-4178) | S50 → S80 | different | `prox_guards_impl.cpp:175` | hand-coded `onTokenPassLimit` 563-583 | Chart adds the caller-only guard, plus Y:=0 and a CVB clear (N9). Y:=0 is kept as a book reading (J10 N9). The clear is to be dropped (J10 N9, W5 or W8). Not dispatched through the chart. |
| E84 (4179-4190) | S80 → S11 | yes | `prox_other_rows_impl.cpp:333` | hand-coded `macWaitExpiredFull` 443-456 | That function also handles half-duplex S80 (E84). |
| E85 (4191-4194) | S60 → S2 | different | `prox_other_rows_impl.cpp:353` | hand-coded `macTickCarrierLoss` 370-375 | Book row: "Responder's CARRIER_LOSS_TIMER expires", Table 6-10, page 6-29 (lines 4191-4194). (A first note said Table 6-11; the printed row is the last row of Table 6-10, just before the page 6-29 footer at line 4201. Table 6-11 starts at line 4206.) The chart has no responder guard. The hand-coded path does (`role == responder`). Duke, 2026-12-05: the chart needs the responder guard. The caller's S60 carrier loss has no half-duplex row (E80 is Table 6-7, full duplex only). That gap needs an existing or new project row; Duke will check it against the restored PA rows in W2. The underflow owes notice 9 (DLL-194, mandatory, lines 5590-5591 and 6889). Add the notice in W5; add the chart guard in W8. |

### Table 6-11 (lines 4206-4238, page 6-30)

| Book row | From → to | Chart | Hook | Live path / `mac.cpp` | Note |
|---|---|---|---|---|---|
| E62 (4211-4214) | not S50 and Y=0 → no state change, Y=1 | yes | `prox_guards_impl.cpp:73` | live, `proxLocalCommChange` (`byte_pump.cpp:176-191`); fallback `macLocalCommChange` 1237-1241 | |
| E63 (4215-4217) | S50 → S50 Y=2 (internal) | different | `prox_guards_impl.cpp:85` | live, same as E62; fallback 1230-1235 | Chart adds the guard Y==0 (PC2, J9, keep). Fallback in `mac.cpp` has no Y==0 guard. |
| E64 (4218-4221) | entry of S50, Y is 1 or 3 → Y=2 | yes | `prox_comm_change_impl.cpp:90` (`E64_entry`) | both, after E41 at `halfExpiredS52` 630-644 | Guard is inside the hook (STARS Entry limit, not a book difference). |
| E65 (4222-4224) | S50 Y=2 → S56 | different | `prox_guards_impl.cpp:91` | both, `macOnNoFramesPending` 1100-1107 | Chart adds `X!=1 && X!=4` (PC1). |
| E66 (4225-4226) | S56 Y=2 → S58 Y=2 | yes | `prox_guards_impl.cpp:97` | both, 1035-1039 and 1109-1115 | "COMM_CHANGE Sent" is a comment (Duke ruling 1). |
| E67 (4227-4228) | S58 Y=2 → S62 Y=3 | yes | `prox_guards_impl.cpp:103` | both, `halfExpiredS58` 652 | Live: `wt_timeout_tail_idle`. |
| E68 (4230-4234) | S61 Y=3 → S60 Y=0 | yes | `prox_guards_impl.cpp:109` | both, `macOnValidCommChange` 807 | Live: `valid_frame`. |
| E69 (4235-4238) | S60 → S51 and S61 → S51 | different in code | `prox_comm_change_impl.cpp:152` | both, `macOnRemoteCommChange` 1262-1273 | Chart matches the book row. After the chart (or the fallback), `mac.cpp:1267-1272` sets Y=2 (the COMM_CHANGE echo, J1, to replace in W7). |

### Table 6-12 (lines 4241-4290, pages 6-30 to 6-31)

| Book row | From → to | Chart | Hook | Live path / `mac.cpp` | Note |
|---|---|---|---|---|---|
| E51 (4246-4247) | X=0 → X=1 (root) | yes | `prox_guards_impl.cpp:115` | hand-coded `macLocalNoMoreData` 1162-1164 | |
| E52 (4248-4249) | X=3 → X=4 (root) | yes | `prox_guards_impl.cpp:121` | hand-coded 1166-1168 | |
| E53 (4250-4253) | S50 X=1 → S50 X=2 (internal) | yes | `prox_guards_impl.cpp:127` | hand-coded 1118-1122 | Chart places this before E39 (PC1). The hand-coded path does not. See E39. |
| E55 (4266-4268) | S50 X=4 → S54 X=5 | yes | `prox_guards_impl.cpp:133` | hand-coded 1124-1129 | Same order issue as E53. |
| E56 (4269-4272) | S54 X=5 → S55 X=0 | yes | `prox_guards_impl.cpp:139` | hand-coded 1131-1136 | |
| E57 (4273-4275) | S55 → S1 | yes | `prox_other_rows_impl.cpp:413` | hand-coded `macWaitExpiredHalf` 725-726 | Printed "Tail_Duration" is a typo for Tail_Idle_Duration (Duke 8). |
| E58 (4276-4281) | S60 X=2 → S1 and S61 X=2 → S1 | yes (split) | `prox_guards_impl.cpp:145` | hand-coded `macOnRnmd` 1197-1200 | |
| E59 (4282-4283) | S60 X=0 → S51 X=3 and S61 X=0 → S51 X=3 | yes (split) | `prox_guards_impl.cpp:151` | hand-coded 1202-1207 | Printed "Carrier_Duration_Only" typo (Duke 8). |
| E60 (4284-4285) | S60 X=1 → S51 X=4 and S61 X=1 → S51 X=4 | yes (split) | `prox_guards_impl.cpp:157` | hand-coded 1209-1213 | Same typo as E59. |
| E61 (4286-4290) | any → S1 | yes | `prox_other_rows_impl.cpp:458` | hand-coded `macSetMode` 857-860 (`enterS1`) | |

### Project rows already in the chart

| Row | From → to | Chart | Hook | Live path | Note |
|---|---|---|---|---|---|
| PA2 | root, Y≠0, local COMM_CHANGE, no state change | yes | `prox_guards_impl.cpp:79` | live, `proxLocalCommChange` | J6, keep. |
| PA4 | S50, responder, token-pass limit → S2 | yes | `prox_guards_impl.cpp:181` | hand-coded `onTokenPassLimit` 551-583 | J10, keep. Not dispatched through the chart. |
| PA1_S80 | root, Y is 2 or 3, caller, lifetime expiry → S80 | yes | `prox_guards_impl.cpp:163` | not wired | Live path is `abortCommChange` (`mac.cpp:518-525`), which stays in the same state. Wire the caller row in W9; do not wire PA1_S2 (J5). |
| PA1_S2 | root, Y is 2 or 3, responder, lifetime expiry → S2 | yes | `prox_guards_impl.cpp:169` | not wired | Same live path. J5: no book basis for this trigger. |

## Chart versus the book (summary)

Matching book rows on the chart, including the six splits and the E47 repeat as one line: all 43 event numbers are present, and every from-state and to-state matches.

Differences that stay as labeled project readings or additions (already in "Deviations to justify"):

- PC1 on E39 and E65 (`X!=1 && X!=4`, and E53/E55 first in the chart). Duke, 2026-12-05: a book reading where the book is silent, not a deviation (J8, keep). The hand-coded path does not follow it yet (W5).
- PC2, the Y==0 guard on E63 (J9, keep).
- PA7 on E30 (J14, to replace with J11).
- N9 on E83 and PA4: Y:=0 is kept as a book reading; the CVB clear is to be dropped (J10 N9).
- PA1, PA2, PA4: see the project-row table and J5, J6, J10.
- E47 has no effect, because the book row is blank.

New in this check:

- E85 on the chart has no responder guard. The book row is the responder's. Fix the chart in W8.
- The caller in S60 has no half-duplex carrier-loss row. E80 is full duplex only (Table 6-7). This needs an existing or new project row. Duke will check it against the restored PA rows in W2.
- E36 in `mac.cpp` always notifies; the book notify is conditional on CARRIER ONLY RECEIVED (fix in W5). The chart hook already states the condition.
- E38 in `mac.cpp` has a Y==0 guard that the book and the chart do not have (J28, to replace in W5).
- Hail_Lifetime abort is not in the chart. Named below as PA8.
- The COMM_CHANGE echo after E69 is in `mac.cpp`, not in the chart row (J1, W7).

## What `mac.cpp` still hand-codes

The eight events `prox_run` can dispatch are: local COMM_CHANGE (E62, E63, PA2), receive COMM_CHANGE (E69), no frames pending (E39, E42, E53, E55, E56, E65, E66), WT timeout for Tail_Idle (E43, E67), valid frame (E37, E46, E68), lifetime expiry (PA1), WT timeout for Acquisition_Idle (E41), and carrier lock true (E47). PA1 is not sent through the seam (`mac.h:315-319`).

What actually runs through the generated machine today:

- E62, E63 and PA2, from `byte_pump.cpp:176-191` (`proxLocalCommChange`).
- E41 and then the E64 entry, from `mac.cpp:631`.
- E67, from `mac.cpp:652`.
- E47, from a valid frame heard in S62 (`mac.cpp:788`).
- E68, from `mac.cpp:807`.
- E65 and E66, from `mac.cpp:1035`, `1102` and `1111`.
- E69, from `mac.cpp:1262`.

Every other half-duplex row still runs only as hand-written code in `mac.cpp`: E29 to E40, E42 to E46, E47 when `macSetCarrierAcquired` is the trigger, E48 to E50, E51 to E61, E83, PA4, E84 and E85. Several of the "live" rows also keep a `mac.cpp` fallback if the dispatcher is null or declines (E41, E64, E65, E66, E67, E68, E69, E47 from a valid frame).

## Findings in `mac.cpp` (no fix in W1)

1. **E39 is taken before E53 and E55, with no X guard** (`macOnNoFramesPending`, `mac.cpp:1088`). The chart's order (E53 and E55 first) is the only one that lets the RNMD go out. Duke, 2026-12-05: this is a book reading where the book is silent, not a deviation. The host test `test_half_s50_e39_before_e53_e55` exercises X=1 and X=4 in S50 with Y=0 and NEED_PLCW already false. Ran 2026-12-05 in a standalone starcom host build: confirmed on both cases (E39 taken, RNMD not queued). The test pins that starvation (the repo has no expected-failure helper, and this step does not change `mac.cpp`). Fix in W5; flip the CHECKs to the book result when that lands. The Rocket Chip host ctest does not run `starcom.unit` (`STARCOM_BUILD_TESTS` is forced off when Starcom is nested).

2. **E85 on the chart has no responder guard.** The hand-coded path does (`mac.cpp:370-375`). Duke: add the guard to the chart (W8). The caller's S60 carrier loss has no half-duplex row; Duke will check that gap in W2. The underflow owes DLL-194 (W5).

3. **E36 always sends `hail_repeat`** (`mac.cpp:424`). The book notify is conditional on CARRIER ONLY RECEIVED (Table 6-10, lines 4089-4091; Annex D notice 11, DLL-196). The name `hail_repeat` hides which notice it is. Fix in W5.

4. **E38 is guarded with Y==0 in `mac.cpp:595`, not in the book or the chart.** Duke: remove the guard, or justify it with a three-part entry. Plan entry J28, to replace in W5.

5. **The live Comm_Change_Lifetime abort stays in the same state** (`abortCommChange`, `mac.cpp:518-525`). The chart rows go to S80 or S2. Already planned as W9 (wire PA1_S80 only).

6. **E69 is followed by the project echo** (`mac.cpp:1267-1272`, Y=2). Already J1, to replace in W7.

7. **Hail_Lifetime expiry has no chart row.** The code goes to S1 through `enterS1` and `MacNotify::hail_fail` (`macTickHail`, `mac.cpp:316-323`). `enterS1` also sends `end_session` and can overwrite `hail_fail` (W5, c9). Duke, 2026-12-05: name the row "Hail_Lifetime abort (§4.2.2.5.4, §6.2.4.14)". It is a project row, PA8 (the next free project-row number; the old step-12 label "PA8/G2" was a post-hop gap check, not a chart row). S1 is a project choice. The code should send the DLL-186 failure notice there (§4.2.2.5.5, lines 2281-2282, PERSISTENCE = false). Add the chart row in a later step with the W5 lifetime fixes; W1 only names it.

## Duke rulings (2026-12-05, after the first W1 pass)

Recorded as given, with book line numbers checked against `/workspace/211x0b6e1.txt`.

1. E39/E53/E55 order: the book gives no priority, and the chart's order (E53 and E55 first) is the only one that lets the RNMD go out. Record that as a book reading where the book is silent, not as a deviation. The fix to `mac.cpp:1088` is W5. Keep the host test.

2. E85: the book row is the responder's CARRIER_LOSS_TIMER, S60 to S2, Table 6-10, page 6-29 (lines 4191-4194). The chart needs the responder guard. The caller's S60 carrier loss has no half-duplex row (E80 is full duplex only, Table 6-7). It needs an existing or new project row; Duke will check this against the restored PA rows in W2. The underflow owes notice 9 (DLL-194, mandatory).

3. E36: the notify must be conditional on CARRIER ONLY RECEIVED (Table 6-10, lines 4089-4091; Annex D notice 11, DLL-196, lines 5594-5595 and 6907-6910). The name `hail_repeat` hides which notice it is.

4. E38: the book has no Y condition, because Y=0 sits in the resulting-state column (line 4113). The guard at `mac.cpp:595` differs from the book: remove it, or justify it with a three-part entry (J28).

5. Hail_Lifetime abort: name the row "Hail_Lifetime abort (§4.2.2.5.4, §6.2.4.14)". It is a project row with the next free PA number (PA8). S1 is a project choice. The code should send the DLL-186 failure notice there (§4.2.2.5.5, PERSISTENCE = false).

## Still open

- The caller's S60 carrier-loss gap: existing or new project row, for Duke in W2.
- CONFORMANCE line 54, for W12 after Duke signs off: it says "52 rows" (the chart has 53; PA4 is the row that takes the count from 52 to 53), and it says E64 to E69 "stay live in `mac.cpp`", which is out of date now that those rows are dispatched through the chart when a dispatcher is bound.
- A name and chart row for PA8 (named here; not added to the chart in W1).

## Sources

- CCSDS 211.0-B-6, box text `/workspace/211x0b6e1.txt`.
- `tools/stars_prox/ProxHalfDuplex.plantuml`, `tools/stars_prox/generated/rows.json`.
- `docs/plans/prox_half_duplex/book_tables.md` (row text and earlier rulings; W1 also read the book text).
- `starcom/src/ccsds/mac.cpp`, `starcom/include/starcom/ccsds/mac.h`, `src/starcom_adapt/prox/prox_run.h`, `prox_comm.cpp`, hook files under `src/starcom_adapt/prox/`.
- Duke, 2026-12-05, rulings on the first W1 findings.
