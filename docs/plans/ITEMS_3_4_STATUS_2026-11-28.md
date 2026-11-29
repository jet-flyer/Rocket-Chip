# Items 3 and 4: status after the item 3 stall fixes (dated note)

- **Written:** 2026-11-29 00:55 (America/Chicago), in the sitting that started 2026-11-28. By Hamilton.
- **Why a new file:** `docs/plans/*` freezes on commit (`docs/agents/PROTECTED_FILES.md`). This note does not edit `ITEMS_3_4_RADIO_STATES_AND_BYTE_PUMP_PLAN_2026-11-28.md`, `FSK_PIVOT_PLAN_ADDENDUM_2026-11-25.md` or the rulings files. Read it together with them.
- **Branch:** `grok/item3-step34`, at `7b1229ee` when written. Not merged to `main`, not pushed.
- **Terms:** S and E numbers are the states and events of CCSDS 211.0-B-6 (Proximity-1 Data Link Layer) Tables 6-10, 6-11 and 6-12. PA, PC, N and HC ids are project rulings in `docs/plans/prox_half_duplex/`. COP-P is the Proximity-1 COP (FOP-P sends, FARM-P receives). V(S) and V(R) are their sequence counters.

## 1. The variable-length SPDU header is no longer deferred

Problem report R-38 (the directives went on the air with no variable-length SPDU header) is fixed in item 3, commit `7b1229ee`, and closed in `docs/PROBLEM_REPORTS.md` (2026-11-29). The directives now go behind a Type 1 SPDU header (211.0-B-6 3.2.4.2.2, 3.2.4.4.1, 3.2.4.4.2), and every receiver reads a P-frame SPDU by SPDU, Format ID first. Audit item PR-40 (`starcom/docs/audits/STARCOM_AUDIT_2026-10-29.md`) is resolved by the same change.

This supersedes two frozen lines:
- `FSK_PIVOT_PLAN_ADDENDUM_2026-11-25.md` section A5: "Deferred to FSK planning because it changes the bytes on air."
- `ITEMS_3_4_RADIO_STATES_AND_BYTE_PUMP_PLAN_2026-11-28.md` section 10, line 279: "Plan addendum A5 / R-38 variable-length SPDU header | Changes bytes on air. Not in 3/4; FSK planning".

Reason it moved into item 3: Buzz's bench of `a1beaa83` (2026-11-28) showed the missing header broke the link. The station read the vehicle PLCW after the 3rd sequence-controlled command as SET V(R), so the 4th command hung. The bytes on the air changed, so both boards are flashed together. The FSK pivot inherits the header; it no longer has to add it.

Bench (Buzz, 2026-11-29, exact tree `a2f9a39c`, the firmware of `7b1229ee`; that commit adds doc notes only): 9 sequenced DISARMs on 250 all acknowledged (V(S) 1 to 9, no hang at the 4th); station-only reboot on 250 relocked at 11.0 s, next DISARM acknowledged in 590 ms; vehicle-only reboot on 250 relocked at 9.1 s, acknowledged in 580 ms; hop 250 to 500 to 125 to 250, each COMM_CHANGE ok, acknowledged in 1240 ms. Vehicle UF2 `9a7de347a1b6e29d`, station UF2 `dcb6982ad425e2e5`. Duke decoded the new on-air hail `04 21 80 21 82` by hand against 211.0-B-6 and found it matches the book (header 0x04: Type 1, length 4; SET TRANSMITTER PARAMETERS; SET RECEIVER PARAMETERS).

## 2. Project rulings made in this sitting (record)

Full text: `docs/plans/prox_half_duplex/project_rulings_2026-11-28_token_pass_limit.md` (PA4 to PA7, N9) and `project_rulings_2026-11-28_hailing_default.md` (HC1). Summary only; the rulings files govern.

| Id | Ruling | Commit | Bench |
|---|---|---|---|
| Maximum_Failed_Token_Passes = 4 | Optional in 211.0-B-6 Annex C, no book default. Project value 4 (`kMaxFailedTokenPasses`, `src/starcom_adapt/byte_pump.h`). | `31f486ae` | tree `96e59d5e` (2026-11-28), tree `a2f9a39c` (2026-11-29) |
| PA4 | At the token pass limit the responder retunes to the hailing channel and rate and goes to S2 (E83's event; E85's actions; Y := 0 and the Comm Value Buffer cleared). The caller keeps the book row E83, with the added condition Role = caller. | `31f486ae` | tree `96e59d5e`, tree `a2f9a39c` |
| N9 | E83 and PA4 also set Y := 0 and clear the Comm Value Buffer, as N2 does for PA1. | `31f486ae` | tree `96e59d5e`, tree `a2f9a39c` |
| PA5 | A PLCW with N(R) behind NN(R) ('Invalid N(R)—too small', 211.0-B-6 7.2.3.3 note 5 b) starts a new COP-P session at the receiving end: FOP-P Initialize (7.2.3.1.1) and FARM-P RE0 (7.3.1). Only while Synch_Timeout is 0. | `5201b7dd` | tree `1b6ee045` (2026-11-28: vehicle-only reboot on 250, DISARM acknowledged in 611 ms), tree `a2f9a39c` |
| PA6 | After power-on the station stays off the air for a post-boot wait, (Maximum_Failed_Token_Passes + 1) x 1771 ms = 8855 ms, before its first hail (Table 6-10 E31), so the first hail meets the vehicle in S2 (E30). Cost: a station power-on takes about 9 s longer to relock. | `7b1229ee` | tree `a2f9a39c` |
| PA7 | Every hail heard in S2 (Table 6-10 E30) starts a new COP-P session: FARM-P RE0 (7.3.1) and FOP-P SE0 Initialize (7.2.3.3 note 1, 7.2.3.1.1). Half duplex only. | `7b1229ee` | tree `a2f9a39c` |
| Bit order | Directives go on the air in the book's bit order, bit 0 first (211.0-B-6 1.5.3). Not a project ruling: a deviation fixed (Duke, 2026-11-28). | `7b1229ee` | tree `a2f9a39c` |

## 3. Item 3 status against the plan

Item 3 in `ITEMS_3_4_RADIO_STATES_AND_BYTE_PUMP_PLAN_2026-11-28.md` section 8 has phases 3.0 to 3.6. The route changed after that plan: STARS now generates the half-duplex machine (`ITEM3_STARS_CODEGEN_ROUTE_PLAN_2026-11-28.md`, `ITEM3_STARS_CODEGEN_DECISION_B_2026-11-28.md`). Status at `7b1229ee`:

| Phase | Status | Evidence |
|---|---|---|
| 3.0 Design-lock docs (chart, top-edge text, CONFORMANCE rows, design lock) | Done | `docs/plans/prox_half_duplex/`, `tools/stars_prox/ProxHalfDuplex.plantuml`, D-STATES passed (Duke, 2026-11-28) |
| 3.1 Driver top edge (MODE, DUPLEX, TRANSMIT, MODULATION down; CARRIER_ACQUIRED, SYMBOL_INLOCK_STATUS up; RegModemStat bits 0 and 1) | Not started | No change to `src/drivers/rfm95w.*` on the branch; no RegModemStat read |
| 3.2 Driver register layer (read-back, LDRO, airtime for CR other than 4/5, RegOcp) | Not started | No change to `src/drivers/` on the branch |
| 3.3 Book states in the radio active object | Not started as planned | The half-duplex machine is generated (`src/starcom_adapt/prox_gen/`). Only a local COMM_CHANGE (E62, E63, PA2) runs through it live; E64 to E69 and PA1 stay live in `starcom/src/ccsds/mac.cpp` until a core event seam exists (route plan section 6). `ao_radio.cpp` and the dead `tick_symmetric_revert` block are unchanged |
| 3.4 Table 6-11 E62 to E69, PA2 | Done in host tests; partly benched | `test/test_starcom_prox.cpp` (E62 to E69, PA2), `test/test_starcom_comm_change.cpp`; hop 250 to 500 to 125 to 250 benched on `a2f9a39c`. The plan's repeated two-board 20-hop sweep has not been run |
| 3.5 PA1 Comm_Change_Lifetime abort | Host code and tests only | `StarcomProxRows.Pa1LifetimeExpiry`, `StarcomCommChange.LostRequestRecoversAtFlightLifetime`. `kCommChangeLifetime` = 2 is still an open value for Nathan (`src/starcom_adapt/prox/prox_config.h`). The deliberate no-link wake bench has not been run |
| 3.6 Close-out | Partly done | This note; CONFORMANCE bench citations; function-length exception CG-2 in `standards/ACCEPTED_STANDARDS_DEVIATIONS.md` |

Also done in item 3, outside the plan's phase list: HC1 (hailing channel and rate are the boot default), the token pass limit (E83, PA4, N9), PA5, PA6, PA7, R-38 and the book bit order. Each was benched on both boards before it was committed.

**Item 3 is not complete against the plan.** Phases 3.1, 3.2 and 3.3 are not started, and 3.5 waits on Nathan's Comm_Change_Lifetime value and its bench. Whether item 3 closes now, with those phases moved to a later item, is Nathan's call.
