# Items 3 and 4: formal plan (item 3 design-lock draft, then byte_pump split)

Status: **Item 3 is a design-lock draft.** The locked rules in section 3 are room consensus (Nathan, Duke, Goddard; 2026-11-28, America/Chicago). They are not yet in `starcom/docs/CONFORMANCE.md` or in the standards. **Item 4 stays a plan draft.** It is not locked.
Duke D-STATES review of this draft (2026-11-28, America/Chicago): sections 3.B, 3.C and 3.D passed, and the findings in the first D-STATES addendum are applied.
Duke then reviewed the draft chart (`docs/plans/prox_half_duplex/ProxHalfDuplex.plantuml`, `book_tables.md`, `gen_book_tables.py`). **The transcription passes.** His rulings and his answers to N1 to N3 are applied to the chart and to this file (see the "chart rulings" addendum at the end). **D-STATES passed from the book side (Duke, 2026-11-28, America/Chicago).** The firmware-phase gate before 3.3, 3.4 and 3.5 code still applies: Duke checks the hand code against the chart.
Prepared 2026-11-28 (America/Chicago) by Hamilton. Committed to the repo as a draft on 2026-11-28 (America/Chicago). Active plans may be edited; completed plans are historical logs (`docs/agents/PROTECTED_FILES.md`; the user, 2026-12-05 4:23 PM). The chart folder is `docs/plans/prox_half_duplex/`.
Repo state when the code facts were read: `main` = `origin/main` = `dd3b5c2d`, tree clean.
Labels: **fact** = read in a file or in code (path given). **Duke** = Duke's book check, re-checked by Duke (room, 2026-11-28; I did not open the books). **Inference** = mine, not tested. **Open** = only Nathan can answer.

---

## 1. Where items 3 and 4 stand

**What 3 and 4 are** (fact: `AGENT_WHITEBOARD.md`, "AO / QEP order", Council 2026-10-21, Nathan took both split picks):
order is Standby-before-write patch (item 1) -> measure flash stall (item 2) -> **driver rewrite + QEP states on LoRa (item 3)** -> **byte_pump split in its own sitting (item 4)** -> FSK.

**Done:**
- Item 1: R-35 Standby-before-write, on main (`rfm95w_apply_modem_config`, host test `test/test_rfm95w_config_standby.cpp`).
- Item 2: flash stall measured and instrumented (CHANGELOG 2026-11-25-001).
- Also landed this session: R-37 COMM_CHANGE hop fix (rx-window sizing, logging, overrun test), the two-board radio check in the push gate (`scripts/radio_link_bench.py`), 12 split pushes. Bench passed on all pushes; two flaky bench failures (push 1 hop refusal, push 5 no echo) did not repeat.
- +20 dBm is opt-in only and 18-19 dBm rejected (`7abfea14`); default cap +17 dBm (plan N1, closed 2026-10-22).

**Not done (this is the work):**
- Driver `src/drivers/rfm95w.cpp` (496 lines) still: no read-back or error return on register writes; `RegOcp` never written (TODO at l.389-390); airtime assumes CR 4/5 with LDRO off; 3 packet-done paths; validation spread over 3 layers; reads only RxDone and CRC error (grep: no ValidHeader / ModemStat use). `tick_symmetric_revert` in `ao_radio.cpp` only compiles under `ROCKETCHIP_RADIO_PERSIST`, which is off and broken (CW-B39-01).
- `AO_Radio` (`ao_radio.cpp`, 980 lines) is a QP/C `QState` AO with a flat `radio_ao_running` state and mode flags, not the book MAC states (S50, S56, S58, S60–S62 and the rest from Tables 6-10, 6-11 and 6-12).
- `byte_pump.cpp` (953 lines) + `byte_pump.h` (225 lines) hold MAC adapter, framing, timers, COMM_CHANGE glue, catalog lookup and the Space Packet lanes in one unit.
- No other PlantUML chart exists for the radio states in the repo. The draft book-first chart is `docs/plans/prox_half_duplex/ProxHalfDuplex.plantuml`, with the row-by-row oracle `book_tables.md` and its generator `gen_book_tables.py` (the generator checks every cell against the source lines and the chart against the rows).

## 2. Goals

- **Item 3 goal:** a radio driver with a book-shaped top edge, and AO_Radio states that match the book's MAC tables, on LoRa, with no change in on-air behavior except where the book says we deviate today (see section 5).
- **Item 4 goal:** `byte_pump` split along the 211.0 sublayers (Frame, MAC, Data Services, I/O) so the FSK bearer (T1-B) can be added without touching shared code; plan T1-A's deciding test is host tests on LoRa plus an FSK stub.
- **Dependency 3 -> 4:** item 4 needs item 3's driver top edge as its I/O boundary and item 3's MAC state fix (phase 3.4) so the split moves book behavior, not the refusal bug. Item 3's MAC phase touches `byte_pump.cpp` (`pump_begin_comm_change`), so item 4 must wait until that lands, or the two will conflict. Council order (3 then 4) stands.

---

## 3. Item 3 design lock

This section is the locked design for item 3. Later phases must follow it. A change here needs a new room decision.

### 3.A Spec hierarchy

1. **Top source (Duke):** CCSDS 211.0-B-6 Tables 6-10 (session start and data), 6-11 (comm change) and 6-12 (termination), half-duplex.
2. **The PlantUML chart** is a transcription of those tables. It is not a drawing of today's code.
3. **Every state and every event** in the chart must carry its book number (examples: S50, S56, S58, S60–S62, E62–E69).
4. **Anything that is not in those tables** must be labeled **PROJECT ADDITION** in the chart and listed in CONFORMANCE. Known additions:
   - **PA1.** On expiry of Comm_Change_Lifetime (211.0-B-6 §6.2.4.10, a duration or a maximum repeat count), the COMM_CHANGE activity fails. The book effects (§4.2.2.5.3 to §4.2.2.5.5) are only these: the activity is deemed failed and aborted, the vehicle controller is notified, and PERSISTENCE goes false. The book is silent on Y and on the Comm Value Buffer. **Project-added effects** (Duke, N2): Y:=0, clear the Comm Value Buffer, and switch TX and RX to the hailing channel and hailing rate (211.1-B-4 §3.3.2.3 and 211.0-B-6 §6.2.4.15-16 already define them; E83 "back to initial Hail settings" is the precedent). Without Y:=0 and the buffer clear, Y stays at 2 or 3, PA2 would refuse every later local COMM_CHANGE, and E64 would run on the next entry to S50 against a stale or overwritten buffer. Inside the lifetime the book retries by itself (E50, E40, E41, then E64 and E65), so PA1 has no timer on S61 or S62. The source states (any state while Y is 2 or 3) and the destination states (S80 for the caller, S2 for the responder) are a project choice that Duke accepted. PA1 carries the full action list of the copied row, not only its end state. Caller to S80: the E83 actions WT = Reconnect_Wait_Duration, TRANSMIT = off, and FARM-P and FOP-P values kept, not reset (without the WT load, E84 never fires). Responder to S2: the E85 actions TRANSMIT = off and FARM-P and FOP-P values kept (the buffer clear matters here). The Comm_Change_Lifetime value is an open Nathan value. The RC link-loss timers are not PA1's trigger: if Nathan keeps them (open question 3, addendum A7), a link-loss fallback to the hailing channel is a separate project row.
   - **PA2.** A local COMM_CHANGE with Y not 0 is refused with a "change in progress" reply. The buffer and Y are left unchanged. Reason: no buffer swap in the middle of a handshake.
   - **PC1 (project choice).** The S50 guard order for "no frames pending" is E53 and E55 first, then E65, then E39. Reason: each directive put into the MAC queue ends with "no frames pending".
   - **PC2 (project choice, Duke N3).** E63 carries the guard Y==0. The book row has no Y condition. The guard narrows E63 and aligns it with E62 ("not S50 AND Y is 0"). It also lets PA2 take precedence. It has its own CONFORMANCE row (C10), separate from the PA2 row.
   - LoRa stand-ins for 211.1-B-4 §3.2 controls and signals (MODE, DUPLEX, TRANSMIT, MODULATION down; CARRIER_ACQUIRED and SYMBOL_INLOCK_STATUS up). CARRIER_ACQUIRED = RegModemStat (0x18) bit 0 'signal detected' (polled over SPI; no DIO mapping in LoRa mode). SYMBOL_INLOCK_STATUS = RegModemStat bit 1 'signal synchronized', with ValidHeader as fallback (Starcom CONFORMANCE.md ~line 616, row X31, 211.1-B-4 §3.2.3.4.1). Carrier comes before symbol lock (211.1-B-4 §3.2). Carrier loss = a timeout.

The 211.1-B-4 §3.2 top edge (four controls down, two signals up, Tables 3-2 and 3-3) stays in the driver contract. LoRa stand-ins for that edge are PROJECT ADDITION, as above.

### 3.B Code route (locked)

- AO_Radio QEP handlers are **hand-written in C++**, in the same form as the existing active objects (`QActive` as the first member, `extern "C"` around `qp_port.h`, `Q_TRAN` / `Q_HANDLED` / `Q_UNHANDLED` / `Q_SUPER`). Its QEP states are idle / tx / rx / retune-in-progress.
- Nathan option (a) supersedes the earlier rule that the build must not generate state-machine code, and that STARS is a reference tool only. The live half-duplex machine is generated by STARS from the hand-written file `tools/stars_prox/ProxHalfDuplex.plantuml`. The output is committed in `src/starcom_adapt/prox_gen/`. Do not hand-edit generated files. The Starcom core includes no generated file. `mac.cpp` posts events to the adapter through the event seam. S, Y, and the Comm Value Buffer stay in `MacSession`. The STARS trial record remains in section 3.F.

### 3.C One-way flow (locked)

The book flow is **book -> the 3.0 PlantUML chart -> the STARS input chart -> generated machine and hook bodies**. Host tests check the generated files against the committed record (`regenerate.py --check`, `check_committed.py`) and against the book rows (`prox_check.py`). Do not hand-edit the generated files. Do not regenerate the frozen 3.0 book chart from the code.

### 3.D Chart and handler rules (locked)

- **Guard false must bubble.** If every guarded transition for an event in a state is false, and there is no unguarded fallback, the handler must return `Q_UNHANDLED()`. QP/C 8.1.3 then sends the event to the parent (`Q_UNHANDLED` / `qep_hsm.c`). Do not return `Q_HANDLED()` in that case. (Fact from the STARS trial: the STARS qf template swallowed the event with `Q_HANDLED()`. That is why we write the handlers by hand and test this case.)
- **Self-transitions are internal (Duke).** A transition from a state to itself (E38, E44, E45, E53, E63) has no exit and no re-entry. E64 is a guarded entry action on S50 (Y is 1 or 3), not a transition.
- **Action order (Duke).** 876.0-B-1 §4.6.2.7 uses UML order: exit action, then transition action, then entry action. QEP does the opposite for the transition action: it runs the transition action in the handler **before** the exit actions. **Rule:** do not put order-dependent work in transition actions. Put that work in entry actions or exit actions, so UML order and QEP order give the same result. The host test must still include a case that would show an order difference if a transition action were added later.

### 3.E Host test (locked)

A host test (new `test/test_ao_radio_states.cpp`, inference for the name) must:

1. Extract the transition table from the PlantUML chart.
2. Dispatch events through the hand-written handlers with the QP/C 8.x API (`QASM_INIT` / `QASM_DISPATCH`) and check each result against that table.
3. Include **guard-false** cases, and require `Q_UNHANDLED()` / parent handling as in 3.D.
4. Produce a **list of differences from the book**: every PROJECT ADDITION row (PA1, PA2, C2, C3), every project choice (PC1, PC2), and a pass/fail that the chart and the code still carry the label and the CONFORMANCE row.
5. Include the ordered-guard cases for PC1 (S50 with X=1 and Y=2 takes E53, not E65) and the PA2 refusal case (Y not 0, buffer and Y unchanged).

The test is the check. It does not write the chart or the handlers.

### 3.F STARS trial, as history (not a build input)

Record only. Do not put STARS in the firmware tree.

- Repo used: `https://github.com/fprime-community/STARS`, commit `b2f356d99f3a35596631adb63ab51d5ba2af9e51` (2026-09-16). (Goddard: the old JPL URL redirects here.)
- The qf backend emits QP/C. It builds against vendored QP/C 8.1.3 with small shims (`QEvent` to `QEvt`, `QHsm_init` / `QHsm_dispatch` to `QASM_INIT` / `QASM_DISPATCH`). The bundled STARS harness is QP/C 4.2 and has no `Q_UNHANDLED`.
- A failed guard in the qf template returned `Q_HANDLED()` and swallowed the event. Patch: `/workspace/stars-trial/trial/stars_qf_guard.patch` (on the Grok Bot box only, not in the repo; against that STARS commit). After the patch, 1056 host cases matched UML destinations, including the eight `Tx` + `STOP` guard-false cases. Hook order still differed when a transition action was present (QEP runs the action first). That result is why 3.D forbids order-dependent work in transition actions.
- Pin `pyparsing==3.1.1` if STARS is run again. Version 3.3.3 dropped entry and exit actions with no error (fact, trial).
- Recommendation to file an upstream STARS issue or PR was recorded. Nothing was filed.

### 3.G Standards for item 3 (locked)

The radio AO and the hand-written chart handlers are **native code**. They must meet `standards/CODING_STANDARDS.md`. They are not generated code and not adopted code, so they do not go on the vendored-code register.

### 3.H First firmware unit (locked)

The first item-3 firmware work is **phase 3.4**: implement all of 211.0-B-6 Table 6-11, E62–E69. Do not refuse a local COMM_CHANGE in S56.
- E62 (Duke: not S50 AND Y is 0): a local COMM_CHANGE goes into the Communication Value Buffer and Y becomes 1. S56 with Y=0 is buffered, so today's firmware refusal is the deviation.
- E64: a guarded entry action on S50 (Y is 1 or 3). It sets Y=2, sets PERSISTENCE and sets the receiver parameters from the buffer. E65 to E67 then send the COMM_CHANGE.
- E63: a local COMM_CHANGE in S50 applies the receiver settings at once, with no buffer. The chart adds the guard Y==0 as project choice PC2 (the book row has no Y condition; the guard aligns E63 with E62).
- E68: transmitter settings leave the Communication Value Buffer only after a valid frame is received on the new settings (S61→S60, Y=0). E68 is the book's own confirmation step.
- E69: a remote COMM_CHANGE in S60 or S61.
- PA2 (project addition): a local COMM_CHANGE with Y not 0 is refused with a "change in progress" reply.
PA1 (phase 3.5, C5) fires on Comm_Change_Lifetime expiry. It is layered on top of E68. It is not the only confirmation. Phase 3.4 also removes the cause of push 1's flaky hop. It needs no STARS work and no research gate.

---

## 4. Book requirements folded in (Duke, re-checked)

**Item 3 driver top edge, 211.1-B-4 §3.2:**
- Four controls **down** to the driver: MODE, DUPLEX, TRANSMIT, MODULATION.
- Two signals **up**: CARRIER_ACQUIRED, SYMBOL_INLOCK_STATUS.
- Driver states follow Table 3-2 (TX) and Table 3-3 (RX).
- Carrier lost = CARRIER_ACQUIRED goes false (§3.2.3.3.2). It is not a separate signal.
- LoRa stand-ins are **project substitutions** and get CONFORMANCE rows. Carrier comes before symbol lock (211.1-B-4 §3.2):
  - C2: CARRIER_ACQUIRED = RegModemStat (0x18) bit 0 'signal detected', polled over SPI. There is no DIO mapping for this bit in LoRa mode. The FSK equivalent is RegIrqFlags1 bit 1 PreambleDetect, which can be routed to DIO4 via MapPreambleDetect in RegDioMapping2.
  - C3: SYMBOL_INLOCK_STATUS = RegModemStat bit 1 'signal synchronized' (Starcom CONFORMANCE.md ~line 616, row X31, 211.1-B-4 §3.2.3.4.1), with ValidHeader as fallback. Today `byte_pump.cpp` never reads bit 1, and it sets SYMBOL_INLOCK with carrier, never false (X31).
  - C4: carrier loss = a timeout.
  Stability of RegModemStat bits 0 and 1 is unmeasured (Duke: Buzz bench parked rows P08/P09). This corrects addendum A1, which had used preamble detect for CARRIER_ACQUIRED and sync/valid-header for SYMBOL_INLOCK.

**Item 3 MAC states, 211.0-B-6 half duplex:** Table 6-10, 6-11, 6-12, as locked in section 3.A.
- Phase 3.4 covers all of Table 6-11, E62–E69, not only E62 and E64–E67.
  - E62 (Duke: not S50 AND Y is 0): a local COMM_CHANGE goes into the Communication Value Buffer and Y becomes 1. It is **not refused**. Today it is refused: `pump_begin_comm_change` (`byte_pump.cpp` l.917-936) returns false when `mac.state == s56 && mac.y == 0`. That refusal is the push-1 hop-500/10 flake ("NAV_PRESET COMM_CHANGE refused idx=3"). **No CONFORMANCE row for S56 exists today** (grep of `starcom/docs/CONFORMANCE.md`: no S56 hit), so this plan adds one now (C1) and removes it when 3.4 lands.
  - E64: a guarded entry action on S50 (Y is 1 or 3): Y becomes 2, PERSISTENCE is set, and the receiver parameters are set from the buffer.
  - E63: a local COMM_CHANGE in S50 applies the receiver settings at once, with no buffer. The chart adds the guard Y==0 as project choice PC2 (C10).
  - E68: transmitter settings leave the Communication Value Buffer only after a valid frame is received on the new settings (S61→S60, Y=0). E68 is the book's own confirmation step.
  - E69: a remote COMM_CHANGE in S60 or S61.
- PA1 (apply, then abort on Comm_Change_Lifetime expiry, with the project-added Y:=0, buffer clear and switch to the hailing channel and rate) is a **PROJECT ADDITION** layered on top of E68. It is not the only confirmation. See C5 and phase 3.5. PA2 (refuse a local COMM_CHANGE when Y is not 0) is a project addition (C8). PC2 is the Y==0 guard on E63 (C10).

**Item 4 split, along 211.0 sublayers:** Frame, MAC, Data Services, I/O. Coding and Synchronization (211.2) stays **below** Frame. Session-level settings (e.g. the RX window) are fixed for the session (changed only at session start, never mid-session).

**Council 2026-10-21 (stands, Nathan's, except the state names):** chart is PlantUML only, checked by a host test against the transition table. Chart states are the book states (S50, S56, S58, S60–S62 and the rest from Tables 6-10, 6-11 and 6-12). The Oct 21 names (rx, tx, applying-with-revert-watch) may only label groups of book states, or must be marked PROJECT ADDITION. They are not standing states. COP-P stays in `copp.cpp`; persisting moves to the flash owner. The design lock in section 3 adds the book-first labeling, the hand-written code route, and the test duties.

## 5. CONFORMANCE rows this work adds or changes

(Edits to `starcom/docs/CONFORMANCE.md` need the usual approval path; listed here so each phase knows its row.)

| # | Row | When | Status |
|---|---|---|---|
| C1 | Table 6-11 E62–E69 not fully implemented. Today a local COMM_CHANGE in S56 with Y=0 is refused (should buffer in the CVB per E62 and apply at next S50 per E64–E67). Also missing or unverified: E63 (local COMM_CHANGE in S50 applies receiver settings at once, no buffer); E68 (transmitter settings leave the CVB only after a valid frame on the new settings, S61→S60, Y=0 — the book's confirmation); E69 (remote COMM_CHANGE in S60 or S61). | Add now (phase 3.0). Remove at 3.4. | Stated deviation, Rocket Chip |
| C2 | CARRIER_ACQUIRED = LoRa RegModemStat (0x18) bit 0 'signal detected' (polled over SPI; no DIO mapping in LoRa mode). FSK equivalent: RegIrqFlags1 bit 1 PreambleDetect, routable to DIO4 via MapPreambleDetect in RegDioMapping2. | 3.1 | Project substitution |
| C3 | SYMBOL_INLOCK_STATUS = LoRa RegModemStat bit 1 'signal synchronized' (Starcom CONFORMANCE.md ~line 616, row X31, 211.1-B-4 §3.2.3.4.1), ValidHeader as fallback. Today `byte_pump.cpp` never reads bit 1 and sets SYMBOL_INLOCK with carrier, never false (X31). | 3.1 | Project substitution |
| C4 | Carrier loss = timeout (LoRa stand-in) | 3.1 | Project substitution. Related rows already there: "CARRIER_LOSS_TIMER (half duplex)" (Gap, 4 listed deviations) and DLL-81 |
| C5 | PA1: on expiry of Comm_Change_Lifetime (§6.2.4.10) the book aborts the COMM_CHANGE activity, notifies the vehicle controller and sets PERSISTENCE false (§4.2.2.5.3 to §4.2.2.5.5). The book is silent on Y and on the buffer. Project-added effects: Y:=0, clear the Comm Value Buffer, and switch TX and RX to the hailing channel and hailing rate (precedent E83). Source and destination states are a project choice (accepted by Duke). Caller to S80 carries the E83 actions (WT = Reconnect_Wait_Duration, TRANSMIT = off, FARM-P and FOP-P kept); responder to S2 carries the E85 actions (TRANSMIT = off, FARM-P and FOP-P kept). Layered on top of E68, not the only confirmation. | 3.5 | Project addition |
| C6 | Table 3-2 carrier-only state not supported on LoRa | 3.1 | Stated deviation until FSK (gated by research b) |
| C7 | DLL-101 half-duplex: tests that pin book-failing behavior (Table 6-11 E65, Table 6-10 E47; "Fix is a later step") | Review in 3.4 | Existing row; re-evaluate whether 3.4 fixes them |
| C8 | PA2: a local COMM_CHANGE with Y not 0 is refused with a "change in progress" reply; the buffer and Y are unchanged (no buffer swap in the middle of a handshake). | 3.4 | Project addition |
| C9 | PC1: in S50, "no frames pending" takes E53/E55 first, then E65, then E39 (the book gives no priority). | 3.3 | Project choice |
| C10 | PC2: E63 carries the guard Y==0. The book row has no Y condition. The guard narrows E63 and aligns it with E62 ("not S50 AND Y==0"). Separate from the PA2 row (C8). | 3.4 | Project choice |

## 6. Research gates

Design lock for item 3 is this section 3 plus the end of phase 3.0 (chart and top-edge text frozen). Item 4 locks again at 4.0 (sublayer map frozen).

| Gate | Research item | Needed by (phase) | Blocks | Status |
|---|---|---|---|---|
| **(a)** | STARS PlantUML to QP generator. | None in item 3. | Nothing in item 3. Codegen is not in the build (section 3.B). | **Done, as reference only.** See section 3.F. Do not start a new STARS integration. |
| **(b)** | SX1276 carrier-only tick feasibility (zero-deviation FSK / continuous mode) and duty-cycle limits at +20 dBm (SX1276 DS Table 35: 1% duty at +20, continuous to +17; whiteboard open: Semtech source for damage beyond heating). | 3.1 (FSK column of the Table 3-2 contract and C6), 3.2 (the +20 dBm RegOcp + airtime-budget sub-unit) | The carrier-only state on FSK (A2 in addendum; later T1-B), and the +20 dBm opt-in budget sub-unit 3.2d. **Does not block** any LoRa work at the +17 dBm default. | Open research. Can start now (datasheet + Semtech read). Bench tone test waits for Nathan's go. |
| **(c)** | FCC Part 15.247 vs 15.249 for our FSK and LoRa modes (limits FSK settings). Addendum A2: pure tone vs 6 dB BW 500 kHz DTS rule; check current eCFR text. | 3.1 (MODULATION control value set: which FSK settings the contract may offer) and all FSK phases (T1-B, T1-E, T1-C2) | **FSK settings only.** Does not block LoRa code in 3.2-3.6 or item 4. | Open research. Can start now. Must be done before the FSK column of the contract is locked. |
| **(d)** | NASA EdsLib fit, and the item-4 Data Services choice. See section 6.1. | 4.4 (if EDS enters item 4), later T1-F | **Only an EDS path that flies the EdsLib runtime, or that generates packet code in item 4.** Hand-written Data Services in item 4 is not blocked. | Audit of the pack/unpack core is recorded (section 6.1). The product choice is Open (section 13, question 2). |
| **(e)** | Split-band radio survey, **only if** an FSK step needs it. | None in items 3 or 4 | Nothing in 3/4. Parked. The DUPLEX control in 3.1 must stay able to give one direction to a second radio later. That needs no survey. | Do not start. |

**What is blocked now:**
- **Blocked by a research gate:** 3.1 FSK column + C6 (b, c); 3.2d +20 dBm budget (b); 4.4 only if Nathan picks an EDS path that needs (d).
- **Can start now:** 3.0, 3.1 LoRa column, 3.2a-c, 3.4, 3.5 (the Comm_Change_Lifetime value and the hailing channel and rate are still Open), 3.6, 4.0-4.3, 4.5, 4.6.
- The critical path for item 3 is 3.4 (the MAC fix). It is the first firmware unit (section 3.H).

### 6.1 EdsLib and item 4 Data Services (not locked)

This is for a later item-4 or data decision. It is not part of the item 3 lock.

**If the EdsLib runtime is pulled into the firmware,** it is **adopted code**. It must get a vendored-code register entry in `standards/ACCEPTED_STANDARDS_DEVIATIONS.md` before it flies. Do not auto-accept findings. A rule whose violation is an active safety hazard is never vendor-accepted (`CODING_STANDARDS.md`, Adopted Code).

**Audit (fact, host clang-tidy 21.1.8 + lizard + manual grep; artifacts on the Grok Bot box only, not in the repo: `/workspace/stars-trial/trial/standards-audit/`).** Scope was `EDSLIB_BASE_SOURCES` (the pack/unpack core, 11 `.c` files, 7,360 lines) at EdsLib commit `127cb8da` (2026-11-23). Lua, JSON, Python, display DB, and `edslib_binding_objects.c` were excluded.

- No `malloc` in that core. `malloc` / `free` and `setjmp` are in the excluded binding file. Keep that file out of a flight image.
- No `goto`.
- **Recursion:** `EdsLib_DataTypeDB_ConstraintIterator_Impl` calls itself when `CtlBlock->Recursive` is set. Depth follows the EDS derivative graph, not a compile-time cap. This is a stack concern on the RP2350. Do not auto-accept it.
- **Loops without a static bound:** `while (true)` / `while (1)` in lookup, pack/unpack, and constraints. They have `break` conditions, but P10-2 wants a visible fixed bound.
- **Function pointers** are used for pack, unpack, iterators, calibrators and CRC. P10-9 bans function pointers; the project already treats that as most-restrictive (FP-1 style). This would need its own adopted-code evaluation.
- **clang-analyzer hits** in pack/unpack and constraints (null dereference, uninitialized assign, shift overflow, uninitialized argument). These are not naming noise. They need a review before any exemption.
- Style and size: PascalCase vs house naming, signed bitwise in the packer, many functions over the 60-line / CCN-20 / cognitive-25 caps (`DoBitwiseUnpack` CCN 34; `DoFloatPack_Ieee754` cognitive complexity 106). Those can be accepted-via-vendoring only if recorded.
- The core is C only (`edslib_database_types.h` errors on C++). Build it as C11 with `-D_EDSLIB_BUILD_` and wrap it with `extern "C"`.

**Item 4 options for Data Services (Open; Nathan decides):**

- **(a)** Keep Data Services hand-written in item 4. Decide EDS later. This is the path that does not wait on (d).
- **(b)** Use EDS as a **generator source** for C headers and XTCE. Write our own fixed-size pack/unpack. Check that pack/unpack against Space Packet Protocol 133.0-B-2. **Inference, not verified:** the EdsLib runtime then need not fly, and the adopted-code register for EdsLib runtime would not apply. The generator and its output would still need a standards path (generator + input are the source of truth; see Auto-Generated Code in `CODING_STANDARDS.md`).

**Duke, on option (b) (room, 2026-11-28; I did not open the books):**
- 876.0-B-1 §1.1 describes a format and a toolchain. It does **not** define an onboard engine.
- 870.0-G-1 §4.4.4 and p.5-3: "a tool chain can use the information above to generate C header files or interface declarations." 870.0-G-1 is **Green** (guidance, not binding).
- The EdsLib runtime walk is **one implementation**. CCSDS does not require it.
- Own generated fixed-size pack/unpack, checked against 133.0-B-2, **stays within the EDS family**.
- The own generator **must** be tested against 876.0-B-1:
  - §4.7.2: encode via the type's encoding specification;
  - §4.7.2.3: every encoded scalar has an encoding specification;
  - §4.7.2.4: the encoding covers the full valid range.

If Nathan picks (b), those three 876.0-B-1 tests are a gate on the generator before any generated headers are used in firmware.

## 7. Duke review gate

Rule: **before code lands in each relevant phase, Duke reviews the book mapping.** These are docs-only reviews against the books. No firmware is required to run them.

- **Duke gate D-TOP (before 3.2 code):** the driver top edge (4 controls, 2 signals, Tables 3-2 / 3-3 state mapping, LoRa stand-ins, rows C2-C4, C6).
- **Duke gate D-STATES (before 3.3, 3.4 and 3.5 code):** the PlantUML chart against 211.0-B-6 Tables 6-10 / 6-11 / 6-12 (every state and event has its book number; states are book states, not the Oct 21 names); PROJECT ADDITION labels; Table 6-11 E62–E69 (including E63, E68 as the book's confirmation, and E69); PA1 (C5, a PROJECT ADDITION on top of E68, fired by Comm_Change_Lifetime expiry), PA2 (C8), PC1 (C9) and PC2 (C10); the host-test duties in 3.E; the action-order and internal-self-transition rules in 3.D. **Review of this design-lock draft: sections 3.B, 3.C and 3.D passed.** **Review of the draft chart (Duke, 2026-11-28, America/Chicago): the transcription passes, the rulings are applied, N1 to N3 are answered and folded in. D-STATES passed from the book side.** The firmware-phase gate still applies: Duke checks the hand code against the chart before 3.3, 3.4 and 3.5 code lands.
- **Duke gate D-SPLIT (before 4.1 code):** the sublayer map (Frame / MAC / Data Services / I/O; 211.2 below Frame) and which settings are session-fixed.
- **If option (b) or another EDS path is chosen:** Duke gate D-EDS checks packet defs against 133.0-B-2 and 876.0-B-1 (including §4.7.2, §4.7.2.3 and §4.7.2.4 for an own generator) before any generated headers or pack/unpack land.

Gate pass is recorded in the commit message of the first code commit of that phase ("Duke gate: <date>, <result>"). A fail blocks the phase.

## 8. Phases, verifiable units, push grouping

Gate rules assumed (fact, from this session's pushes): max 5 firmware commits per push; radio-adapter / turnaround classified commits go in isolated pushes; every firmware push is hardware-benched (Buzz flashes vehicle and station; bench key + firmware tree); doc-only commits ride along without a bench. Each push below that touches firmware needs a flash by Buzz.

### Item 3: driver rewrite + QEP states on LoRa

| Phase | What | Files touched | Tests / verification | Bench | Push grouping | Gates |
|---|---|---|---|---|---|---|
| **3.0** Design-lock docs | (i) PlantUML chart transcribed from 211.0-B-6 Tables 6-10 / 6-11 / 6-12, every state and event labeled with its book number, PROJECT ADDITION rows labeled; (ii) top-edge contract text (4 controls, 2 signals, Table 3-2 / 3-3); (iii) CONFORMANCE rows C1-C7 as proposals; (iv) this design lock, including the STARS trial record and the EdsLib audit summary | new `docs/plans/` or `docs/design/` files; `starcom/docs/CONFORMANCE.md` (needs approval) | Doc review; Duke gates D-TOP, D-STATES | None | 1 doc push (no firmware) | Research (b), (c) for the FSK column only. LoRa column and the chart can start now |
| **3.1** Top-edge header + stand-ins | New driver interface header: `set_mode / set_duplex / set_transmit / set_modulation` down; `carrier_acquired / symbol_inlock` up. LoRa implementation: read RegModemStat bits 0 and 1 on the radio tick, plus the existing ValidHeader / RxDone IRQs. Bit 0 reports CARRIER_ACQUIRED. Bit 1 reports SYMBOL_INLOCK_STATUS, with ValidHeader as fallback. Timeout for carrier loss. Today `byte_pump.cpp` never reads bit 1 and sets SYMBOL_INLOCK with carrier, never false (X31). Stability of these bits is unmeasured (Buzz bench parked rows P08/P09). No change to the on-air waveform. | `src/drivers/rfm95w.h/.cpp`, new interface header, `byte_pump.cpp` (only to consume the two signals, replacing the software flag set at l.659) | Host: fake-SPI test per signal (bit 0, bit 1, ValidHeader fallback); ctest unchanged elsewhere | **Yes** (firmware) | Push A: 3.1 alone (radio-adapter classified, isolated) | Duke D-TOP; (b),(c) for FSK column |
| **3.2** Driver register layer | (a) read-back + error return on every register write; (b) LDRO computed from SF/BW (symbol > 16 ms) on both ends; (c) airtime formula fixed for CR other than 4/5 (`rfm95w_airtime.cpp`); collapse 3 packet-done paths into 1; validation in one layer; (d) RegOcp OcpTrim 17 (~140 mA) for +20 dBm, PA readback print | `src/drivers/rfm95w.*`, `rfm95w_airtime.cpp`, `include/rocketchip/radio_config_*.h`, `rc_os_commands.cpp` (the fixed "20dBm" debug line) | Host: extend `test_rfm95w_config_standby.cpp` style fake SPI; new tests for read-back failure, LDRO, CR != 4/5 airtime; existing `test_radio_*` still pass | **Yes** each push | 3.2a-c: Push B (one commit per sub-unit, max 5 firmware commits); 3.2d: own push after (b) answer | Duke D-TOP; 3.2d blocked by (b). LDRO change affects both ends: vehicle and station flash together |
| **3.3** Radio state chart in AO_Radio | Steps 1–12 of the ordered 3.3 list sit inside phase 3.3 (list: "Phase 3.3 ordered steps, original" below this table; status: "Phase 3.3 ordered steps, updated 2026-12-05"). AO_Radio's QEP states are idle / tx / rx / retune-in-progress (settings and when they are applied), not book S-states. The book machine is the STARS-generated machine, seeded from MacSession. The generated output is committed in `src/starcom_adapt/prox_gen/`. Do not hand-edit those files. The Starcom core includes no generated file. PA1 live wiring is phase 3.5, not step 1. Ruling HC1 stands. Step 2: Remove the dead `ROCKETCHIP_RADIO_PERSIST` revert and persist block from AO_Radio (`tick_symmetric_revert`, `ao_radio_revert_to_prev_config`, `tick_persist_debounce`, the persist `#if` in `ao_radio_boot_seed_runtime_config`, and the apply-watch fields that exist only for that watchdog: `prev_config`, `apply_in_progress`, `tx_since_apply`, `rx_at_apply`). Do not add a new revert watchdog in this step; the C5 revert to the hailing channel on link-loss timeout stays planned as its own project-addition row. Boot stays on `kDefaultRocketRadioConfig` / the hail default (HC1) until G6. AO_Radio does not call `radio_config_storage_write`. Radio-config persist, when G6 allows it, is a request to the flash owner; only that owner writes, under the 2026-11-22 flash rule (`TINY2350_AND_LOGGING_PLAN` section 19.1): only flight logging may program flash while ARMED, so a radio-config write happens only while disarmed. The flash owner itself is not created in this step: several modules still write flash directly. Confirm after E68 (or an explicit ground confirm) is a later G5/G6 item, not the old TX-count revert. Transition actions have no order-dependent work (section 3.D). | `src/active_objects/ao_radio.cpp/.h`, chart files, new `test/test_ao_radio_states.cpp` | Host test as in section 3.E (table from the chart, code against the table, guard-false, PROJECT ADDITION list) | **Yes** | Push C: alone (turnaround-sensitive, isolated) | Duke D-STATES |
| **3.4** MAC: Table 6-11 E62–E69 | Implement all of Table 6-11, E62–E69. Remove the S56/Y=0 refusal in `pump_begin_comm_change`. E62 (not S50 AND Y is 0): a local COMM_CHANGE is stored in the CVB (Y becomes 1). E64: a guarded entry action on S50 (Y is 1 or 3). E63: a local COMM_CHANGE in S50 sets the receiver parameters from the Comm Value Buffer at once (book E63: "SET RECEIVER PARAMETERS from Comm Value Buffer"; chart guard Y==0). (Wording corrected 2026-12-05 after Duke's book check: the earlier text said "no buffer".) The book wording stands. Step 1 only stages a pending RX set at E63/E64 (deviation pending step 4). The caller's live RX switch at E63/E64 moves to step 4 with G5. PA2: a local COMM_CHANGE with Y not 0 is refused with a "change in progress" reply. Self-transitions (E38, E44, E45, E53, E63) are internal. E68: transmitter settings leave the CVB only after a valid frame on the new settings (S61→S60, Y=0); this is the book's confirmation. E69: remote COMM_CHANGE in S60 or S61. Review the E65 and E47 tests that pin book-failing behavior (C7). | `src/starcom_adapt/byte_pump.cpp/.h`, `starcom/src/ccsds/mac.cpp` if the core needs it, `test/test_starcom_comm_change.cpp`, `starcom/tests/unit/test_mac.cpp` | Host: tests for E62–E69, including "local COMM_CHANGE in S56 Y=0 buffers and applies at next S50" (the push-1 flake), E63 apply-at-once in S50, E64 entry action, E68 S61→S60 Y=0 after a valid frame, E69 remote COMM_CHANGE in S60/S61, and the PA2 refusal (buffer and Y unchanged); two-board 20-hop sweep (radio_link_bench) with repeated runs to show the refusal never appears | **Yes**, repeat hop step several times | Push D: alone (radio-adapter) | Duke D-STATES. No research gate. **First firmware unit** (section 3.H) |
| **3.5** Comm_Change_Lifetime abort (PA1) | PA1 is a PROJECT ADDITION layered on E68, not the only confirmation. Part of PA1 is already live in the core: `abortCommChange` (`starcom/src/ccsds/mac.cpp` about lines 516 to 535 and 623 to 628) sets Y to 0, clears the pending value, sets PERSISTENCE false and notifies, from E50 and S52, and stays in S51/S50. The S80/S2 path of this phase replaces that live path; do not add a second abort path (added 2026-12-05, Duke's book check). Inside the lifetime the book retries by itself (E50, E40, E41, then E64 and E65), so there is no timer on S61 or S62. On expiry of Comm_Change_Lifetime (§6.2.4.10): the activity is deemed failed and aborted, the vehicle controller is notified, PERSISTENCE goes false (§4.2.2.5.3 to §4.2.2.5.5). Project-added effects (the book is silent): Y:=0, clear the Comm Value Buffer, and switch TX and RX to the hailing channel and hailing rate (precedent E83). Destination: S80 for the caller, S2 for the responder (project choice). The caller branch carries the E83 actions (WT = Reconnect_Wait_Duration, TRANSMIT = off, FARM-P and FOP-P kept); the responder branch carries the E85 actions (TRANSMIT = off, FARM-P and FOP-P kept). Persisting a confirmed configuration, and the rule that the vehicle falls back to the hailing channel only when it wakes in a ground state, are separate project choices to settle with Duke. E68 still stands: transmitter settings leave the CVB only after a valid frame on the new settings (S61→S60, Y=0). COP-P counters must survive the abort. | `ao_radio.cpp` (states from 3.3), `radio_config_storage.h`, flash owner | Host tests listed in the Council row: PLCW repeat, nonzero sync timeout, command resend, COP-P sequence numbers across the abort; plus a case that E68 still confirms on a valid frame before the lifetime expires, and cases that expiry sends PA1 to S80 (caller, WT loaded so E84 fires) or S2 (responder) with PERSISTENCE false, Y=0 and the buffer cleared | **Yes**, plus a deliberate no-link wake test (ground state only) | Push E: alone | Duke D-STATES (C5, C8, C10). Needs the Comm_Change_Lifetime value and the hailing channel and rate values (Open, section 13) |
| **3.6** Close-out | CHANGELOG, CONFORMANCE rows C1-C10 final, plan N1 note (RegOcp + PA readback done), whiteboard rows | docs | Doc review | None | doc push | Nathan approval for protected files |

Item 3 push count: about 5-6 firmware pushes (A, B, B2 for 3.2d, C, D, E) + 2 doc pushes. (Inference.)

#### Phase 3.3 ordered steps, original (room, 2026-11-29 10:32 PM; recorded 2026-12-05)

The phase 3.3 row cites "Steps 1–12 of the ordered 3.3 list". That list was posted in the Rocket Chip room by Hamilton on 2026-11-29 at 10:32 PM America/Chicago. It was not written into a repo file until 2026-12-05. The text below is the post as written, with no edits.

> Here's the order for step 3.3. It follows the numbered list in `docs/plans/ITEM3_P33_SCOPE_2026-11-29.md`, after the radio state chart that the item 3 plan puts first.
>
> 1. **Radio state chart in AO_Radio.** Hand-write the state machine for the book's link states (S50, S56, S58, S60–S62 and the rest) in place of today's flags. Move the COMM_CHANGE handling (E64–E69) and our abort hook (PA1) out of `mac.cpp` into `ao_radio`, and add a host test that checks the code against the chart. Duke checks the chart against the code before it lands. Needs a bench.
> 2. **Remove the dead persist/revert block** (`tick_symmetric_revert`). Saving settings moves to the single flash owner and only happens while disarmed.
> 3. **Keep the session across a radio settings change.** Stop restarting the Starcom session after every hop. That restart is why the station's frame counter goes back to 1 each time. Needs a bench.
> 4. **Rework the COMM_CHANGE handshake to follow the book.** The book's split: E63/E64 set the new receive settings, E68 sets transmit, and any valid frame heard on the new settings counts as the response. This is where tonight's refused hop 8 and 3.1's hop 6 get fixed. Needs a bench.
> 5. **Store receive and transmit settings separately, above the chip.** They're loaded at each half-duplex turnaround, since the SX1276 holds only one setting for both directions. It goes with step 4 on the same bench.
> 6. **500 kHz errata fix** (section 2.1: registers 0x36 and 0x3A). Needs a bench of the 500 kHz contacts.
> 7. **Fix two bugs in the code that runs when the hail window expires,** before that window is ever set above zero. Host tests only.
> 8. **Route our own radio retunes (SET_RADIO_CONFIG) through the book's local COMM_CHANGE.** Also stop a saved boot preset from overriding the hail default. Needs a bench.
> 9. **Fix the first MAC tick after init,** which counts the whole uptime as elapsed time. Host test only.
> 10. **Decide whether receive and transmit settings apply only in active mode.** This is the PC3 row, which follows the book less strictly than it could. Docs only if we keep it as is.
> 11. **The token-pass limit question is already closed** by Duke's ruling and Nathan's OK on the CONFORMANCE edit.
> 12. **Last, and only if still needed:** the responder half of the S2 stall fix and the ~6 s gap after a hop, but only if reruns after steps 3–5 still show them.
>
> On every 3.3 bench, Buzz, please log the chip's received-header and received-packet counters before each retune, since they reset in Sleep.
>
> The errata PDF only exists on mirror sites, because Semtech's link opens a web page instead of the file. Whoever can save it by hand from semtech.com, please do, and I'll add it under `docs/hardware/datasheets/`. Until then the fix cites the errata note by section.
>
> I'm starting step 1 now with the state chart, and Duke gets it before any code goes in.

**Same-evening revisions (2026-11-29, America/Chicago, Rocket Chip room).** The step numbers did not change.

- **10:42 PM (Hamilton, after Duke's ownership ruling):** Step 1 does not move E62 to E69 or PA1 out of `mac.cpp`. The S, Y and Comm Value Buffer machine stays in Starcom. AO_Radio gets QEP states for idle, transmit, receive and a retune in progress. The driver keeps separate receive and transmit settings, and the turnaround writes the matching set. This pulls the settings split of step 5 into step 1. E63 and E64 load only the receive settings. E64 stays the only entry action.
- **11:00 PM (Hamilton, STARS route):** Step 1 adds a core event seam in `mac.cpp` and routes E64 to E69 through the generated machine, with hook bodies under `src/starcom_adapt/prox/`. Proof is `regenerate.py --check` and the table tests. Errata registers 0x36 and 0x3A go in each settings set and are written at every switch, through Standby, never Sleep. This pulls step 6 into step 1.
- **11:07 PM (Hamilton):** PA1 live wiring stays in phase 3.5. When E69 moves to the generated machine, the COMM_CHANGE echo stays applied beside the book hook until step 4. The Starcom core includes no generated file. Steps 3 and 4 land together on one bench.
- **11:13 PM (Duke):** Step 1 passes D-STATES with one finding.

#### Phase 3.3 ordered steps, updated 2026-12-05

- **Written:** 2026-12-05, America/Chicago. The user asked (room, 3:32 PM to 3:34 PM) to throw out the old list where a better plan gets the same result with more conformance, and to rework the rest of item 3 (phases 3.4, 3.5, 3.6) in the same way. This section is therefore a new plan, not a patch on the 12 steps. The original list stays above, word for word. The mapping table below says what happened to each old step.
- **Phase rows 3.0 to 3.6 in the table above stay as written.** This section supersedes them where the mapping table says so. Two places in those rows were corrected in place on 2026-12-05 (the E63 wording in the 3.4 row and the `abortCommChange` sentence in the 3.5 row).
- **Inputs:** Duke's book check report of 2026-12-05, both passes, and his plan-rewrite book check of 2026-12-05 (main at `ba5a816d`; books 211.0-B-6, Proximity-1 Data Link Layer, and 211.1-B-4, Proximity-1 Physical Layer). The reports are review input, not approval. A second reader checks them before any commit (`standards/AUDIT_GUIDANCE.md`, as the reports say). The user (room, 2026-12-05 3:48 PM) said calls 1 to 4 would be settled by the plan-rewrite check; this section records those recommendations as the plan's settings, cited as "Duke book check 2026-12-05". Duke (3:57 PM): the Comm_Change_Lifetime and Hail_Lifetime values are project choices (his reasoning, not book text); the CONFORMANCE check covers only the book claims in the rows, not approval of the row wording. Duke's book notes are in `docs/debugging/2026-12-05/README.md`. Problem reports R-38, R-44 and R-45 are in `docs/PROBLEM_REPORTS.md`. The STARS route is in `ITEM3_STARS_CODEGEN_ROUTE_PLAN_2026-11-28.md`, `ITEM3_STARS_CODEGEN_DECISION_B_2026-11-28.md` and `docs/tools/STARS_CODEGEN_APPROACH.md`.
- **Duke book check:** each step and each pushed part has four parts, the scope the user set on 2026-12-03: (1) PICS status (PICS is the Protocol Implementation Conformance Statement, Annex A of each book): implemented, partial, missing or not claimed, with code pointers; (2) code that does something the book forbids or does differently; (3) implementation gaps; (4) code written from scratch where a book already gives a solution or guidance. Parts 1 to 3 come from Duke's first pass. Part 4 comes from his from-scratch pass (findings F1 to F11 of his follow-up section). "None found" means his pass found nothing; it does not mean the part is proven empty.
- **Change marks:** each new step says which old steps it replaces. Each step has a label (see "How STARS and codegen fit"): chart, hook, driver, core, adapter or doc-only.
- **Terms:** CVB is the Comm Value Buffer (211.0-B-6 Table 6-11). E and S numbers are the book's event and state numbers (Tables 6-10 to 6-12). PA is a project addition and PC a project choice (`docs/plans/prox_half_duplex/project_rulings*.md`). N9, U and HC are rulings in the same files. C1 to C10 are the CONFORMANCE-plan rows in section 5 of this plan. G1 to G8 are the groups of `ITEM3_DEVIATION_SWEEP_2026-11-29.md`. c9, c10 and c12 are sweep finding numbers. W1 to W12 are the new steps below. J1 to J27 are the deviation entries below. J22, and the Comm_Change_Lifetime half of the old J20, are not deviations.
- **A deviation label is not an exception** (the user, room, 2026-12-05 3:34 PM and 3:38 PM). Every project-only state, event or action, and every existing deviation this plan touches, has an entry in "Deviations to justify". The default is to replace it with the book's own mechanism, and that replacement needs no extra OK from the user (settled 2026-12-05, 3:32 PM and 3:38 PM). Entry (b) names the book mechanism (section, table or PICS row) and what the replacement takes (chart, hook, driver or doc change). A deviation stays only where the book has no mechanism that fits (for example a LoRa-only limit), with the reason. The keep, replace and "not a deviation" statuses in this section are the plan's settings from the Duke book check 2026-12-05 (the user, 3:48 PM). CONFORMANCE row text in W2 and W12 is approved once Duke signs off on it (the user, 2026-12-05 4:23 PM).

##### Goals: what the old list had to deliver

The new steps must deliver the same outcomes, with more of the book and less project code.

1. **One rule table for the Prox-1 half-duplex MAC.** The state machine of 211.0-B-6 Tables 6-10 to 6-12 runs from the STARS chart (old 1, phase 3.3).
2. **Boot on the hail default, no dead revert or persist code** (old 2, done).
3. **A COMM_CHANGE hop that keeps the session and follows the book handshake**: E62 to E69, no echo, separate receive and transmit settings, Semtech errata (old 3 to 6, phase 3.4).
4. **A Comm_Change_Lifetime abort that fails the activity, notifies the vehicle controller and gets the link back** (old 7 in part, phase 3.5).
5. **Notifications that are never lost** (old 7).
6. **Local retunes go through COMM_CHANGE** (old 8).
7. **A correct first MAC tick** (old 9).
8. **Radio gates that follow 211.1-B-4 Tables 3-2 and 3-3** (old 10, R-45, and the 2026-12-05 findings 10a to 10d).
9. **A token pass limit and reconnect that reach a responder in S2** (old 11, old 12).
10. **A CONFORMANCE record that matches the code**, with every deviation justified or removed (old 11, phase 3.6).
11. **Every radio push benched on two boards** (checklist item 6a).

##### How STARS and codegen fit

- **Flow (route plan, decision B):** the book tables are read into a hand-written chart, `tools/stars_prox/ProxHalfDuplex.plantuml`. `tools/stars_prox/regenerate.py` runs STARS (pinned commit, three patches) and writes `src/starcom_adapt/prox_gen/` (`Prox.c`, `Prox.h`, `StatechartSignals.h`, `prox_hooks.h`, `prox_trace.c`, `prox_trace.h`). The generated files are committed. Hand-written hook bodies in `src/starcom_adapt/prox/` do the work, each with the book words beside it as a tag. `prox_check.py` and the independent oracle table test check chart, tags and book on every commit.
- **Fixed rules:** never hand-edit `prox_gen/`; do not change STARS, its patches or its template; a change to the chart, the checker or the rulings needs regeneration, the generated diff in the same commit, a refreshed `GENERATION_RECORD.json`, host ctest and both flight roles built (approach doc, section 10). The Starcom core includes no generated file and has no QP or RC types. The machine runs on the Rocket Chip side. It is built on the stack for each event (`prox_run`), seeded from `MacSession::state`, and keeps no state between calls.
- **What the chart covers today:** 18 states (S1, S2, S11 to S14, S36, S50 to S52, S54 to S56, S58, S60 to S62, S80) and the rows of Tables 6-10 to 6-12 (E29 to E69 without E54, which is a numbering gap in the book, ruling U8; and E83 to E85), plus the project rows PA1 (two rows), PA2 and PA4. The approach doc counts 53 rows; CONFORMANCE line 54 says 52 (W1 settles it).
- **What is live today:** `prox_run` takes 8 events (`prox_run.h`): local COMM_CHANGE (E62, E63, PA2), receive COMM_CHANGE (E69), no frames pending, WT timeout for Tail_Idle, valid frame (E37, E46, E68), lifetime expiry (PA1), WT timeout for Acquisition_Idle (E41), carrier lock true (E47). Rows that need any other event run as hand-written code in `starcom/src/ccsds/mac.cpp`. The 79 hook bodies in `prox_other_rows_impl.cpp` are not wired; STARS needs them only to link. PA1 is not sent through the seam (`mac.h:315-319`).
- **Direction of this plan:** move each row group from `mac.cpp` into the chart, so that the chart is the single rule table. `mac.cpp` keeps what a sans-I/O core must own: timers, counters, queues and the applying of effects. Each move is one chart-and-hook step (not safety-critical) followed by one wiring step that deletes the `mac.cpp` duplicate (safety-critical, alone in its push).
- **Limits of generation, plainly:** STARS emits calls, not bodies, so every guard and action is hand-written. An `Entry:` line takes no guard, so E64's guard is in its hook (approach doc, section 9). A hook does not drive the radio; it records an effect name for the owner of the mechanics (`ProxImpl`, `PROX_EFFECT_CAP` 12, `effects_lost` counter). So every step that makes a row live also needs an owner that applies each effect name.
- **Labels:** *chart* = change to `ProxHalfDuplex.plantuml`, then regenerate. *hook* = change under `src/starcom_adapt/prox/` (hand-written, book tag required). *core* = Starcom core (`starcom/src/ccsds/mac.*`), host-tested. *driver* = radio driver or `AO_Radio` (`rfm95w.*`, `ao_radio.*`). *adapter* = `src/starcom_adapt/` outside `prox/` and `prox_gen/`, and `ao_telemetry.cpp`. *doc-only* = no code.
- **Safety class and bench class** (`scripts/ci/firmware_paths.txt`): `src/starcom_adapt/prox/` and `prox_gen/` are listed as not safety-critical, but all of `src/starcom_adapt/` is a radio push (bench both boards, two-board round trip). `mac.cpp`, `byte_pump.*`, `rfm95w.*`, `ao_radio.*` and `ao_telemetry.cpp` are safety-critical: such a commit goes in a push with no other firmware commit (checklist item 6b).
- **AO_Radio finding (the question the user asked):** the states of `AO_Radio` are hand-written, not STARS-generated. `src/active_objects/ao_radio.cpp` defines QP/C state handlers by hand (`radio_ao_initial`, `radio_ao_active`, `radio_ao_idle`, `radio_ao_tx`, `radio_ao_rx`, `radio_ao_retune`, lines 96 to 102 and 610 to 832) and a follow function (`radio_ao_next_qstate`, `ao_radio_qstate.h`) that picks idle, tx, rx or retune-in-progress. These are radio-hardware states, not book states. The book machine is the separate generated machine in `prox_gen/`. It is not hosted inside `AO_Radio`; it is called per event through `prox_run`. So the project has two machines in two places. This plan keeps `AO_Radio` as the hand-written radio host and puts no book rule in it. The old phase 3.3 row, "Radio state chart in AO_Radio", is superseded: the chart that carries the book rules is the STARS chart (W1, W7, W8, W9).
- **`mac.cpp` logic that duplicates the chart and is flagged for removal:** `abortCommChange` (`mac.cpp:516-535`, `623-628`; replaced by the PA1 rows, W9); the S52 project case (`mac.cpp:610-628`; replaced by E68, W7); the COMM_CHANGE echo in `macOnRemoteCommChange` (about `mac.cpp:1267-1268`; W7); the hand-written token pass limit (`mac.cpp:563-583`; replaced by E83, E84, E85 and PA4, W8). The other hand-written half-duplex transitions in `mac.cpp` (the rows outside the 8 live events) are not inventoried yet; W1 does that. The Hail_Lifetime expiry (`macTickHail`, `mac.cpp:316-325`) stays in the core: the book gives it in text (4.2.2.5.3 to 4.2.2.5.5) and has no state-table row (Duke book check 2026-12-05, confirmed). The chart has no row for it. W1 names the state after a Hail_Lifetime abort (the book has none; E36 only loops S36 to S11).

##### Chart alignment, what is known now (W1 does the full check)

Hamilton's first count was from `book_tables.md`, the chart and the rulings files on `ba5a816d`. Duke's plan-rewrite book check (2026-12-05) then settled the book side, as follows. W1 still confirms the chart splits.
- **States:** the book's half-duplex set is Table 6-2 (S1, S2, S80) plus Table 6-4 (15 states), which is exactly the chart's 18. Table 6-3 is full duplex and Table 6-5 is simplex.
- **Rows:** Tables 6-10 to 6-12 have 43 event numbers (E29 to E53, E55 to E69, E83 to E85; E54 does not appear anywhere in the book) and 44 printed rows (E47 is repeated in Table 6-11, "Same event - provided for clarity"). 53 = 43 event numbers + 6 two-source splits (E49, E50, E58, E59, E60 and E69 each have two from-states) + 4 project rows (PA1 twice, PA2, PA4). That matches the approach doc's 53 if the chart splits two-source rows; W1 confirms the chart. The book does not support 52.
- **Project-only rows in the chart:** PA1_S80, PA1_S2, PA2, PA4. W1 also names PA8 (Hail_Lifetime abort, not yet in the chart).
- **Project conditions on book rows:** PC1 (E39, E65; priority with E53 and E55), PC2 (E63), and PA4's "Role = caller" on E83.
- **Project actions added to book rows:** N2 (PA1 rows), N9 (E83 and PA4), PA7 (E30).
- **Hooks with no book words:** `E47_no_effect` (the book row is blank, ruling N7). E64's guard is inside its hook (STARS limit, not a book difference).
- **Events named by the project:** `COMM_CHANGE_LIFETIME_EXPIRES` (PA1), `TOKEN_PASS_ATTEMPTS_EXCEEDED_Maximum_Failed_Token_Passes`, `CARRIER_LOCK_TRUE` (reading U9), `VALID_FRAME` (reading U11, the Hail_Response option).
- **Not in the chart:** Hail_Lifetime expiry has no state-table row (confirmed). W1 names it PA8, "Hail_Lifetime abort (§4.2.2.5.4, §6.2.4.14)", destination S1 (a project choice). E80 and E81 are Table 6-7, full duplex (Duke, 2026-12-05 3:44 PM and the plan-rewrite check): E80 is the caller's carrier-loss timer expiring in S40, go to S80, WT = Reconnect_Wait_Duration; E81 is that wait expiring in S80, go to S31, TRANSMIT on. They are the full-duplex pair to E83 and E84. Half-duplex uses E83 and E84; E80 and E81 are not applicable. E82, the full-duplex responder row, is the precedent for PA4's retune. The caller in S60 has no half-duplex carrier-loss row; Duke will check that gap against the restored PA rows in W2.
- **Not in the live path:** every row whose trigger is not one of the 8 live events.

##### Pushed parts of item 3 (before phase 3.3), with the 2026-12-05 book check

These are on main. They are not re-planned; each entry says where its open items went.

- **3.0 Design lock** (docs, `docs/plans/prox_half_duplex/`, D-STATES passed 2026-11-28). **Done. Plan fixes made in place on 2026-12-05.**
  - **Duke book check:**
    1. PICS status: partial. Tables 6-10, 6-11 and 6-12 are transcribed. The planned CONFORMANCE rows C2, C3, C4, C6 and PC3 are not on main (report finding 9).
    2. Book forbids or does differently: the phase 3.4 row said E63 applies the receiver settings "at once, no buffer". Book E63 says "SET RECEIVER PARAMETERS from Comm Value Buffer". The code matches the book (`prox_comm_change_impl.cpp:76-79`); the plan text did not. Fixed in place in the 3.4 row on 2026-12-05 (report finding 8).
    3. Implementation gaps: the CONFORMANCE rows above (W2 and W12).
    4. From scratch where the book gives guidance: none found. (Duke's F9: Hail_Wait_Duration at 918 ms, Receive_Duration, Send_Duration and Carrier_Loss_Timer_Duration already use the book's parameters; the Interval_Clock row appears as DLL-79 and DLL-163 because the book's PICS lists it twice.)
- **3.1 Radio top edge** (`57ad1e18`, pushed 2026-12-05 00:38). **Done. Follow-up work is in W4 and the deviation entries.**
  - **Duke book check:**
    1. PICS status: implemented in the core, partial on the hardware. `include/rocketchip/radio_top_edge.h:68-90` matches 211.1-B-4 Table 3-2 and Table 3-3 row for row, tested in `test/test_radio_top_edge.cpp:46-95`.
    2. Book forbids or does differently: (a) TRANSMIT on does not turn the receiver off inside MODE active. 211.1-B-4 Table 3-3 says that in half duplex with TRANSMIT on the receiver is off; Table 3-2 note 1 says a change of TRANSMIT tells the physical layer to switch. `rfm95w_set_transmit` (`src/drivers/rfm95w.cpp:972-990`) only stores a flag. The chip stays in RX continuous through E48, E49 or E50, then S51, S52 and S50. The first Standby is at `rfm95w_send_start` (`rfm95w.cpp:446`). W4 (report finding 1). (b) The gates apply Tables 3-2 and 3-3 only in MODE active: R-45, W11. (c) The 10 ms carrier hold reuses Tail_Idle_Duration as a receiver hold; 211.0-B-6 §6.2.4.5 defines it as sender idle time, so it is a project choice (`docs/debugging/2026-12-05/README.md`, book notes). Deviation entry J19. (d) A carrier flag set at the first poll after our own transmit cannot be a real lock (211.1-B-4 Table 3-3, §3.2.3.3.2) (same record). W4.
    3. Implementation gaps: no CONFORMANCE rows for the LoRa stand-ins C2, C3, C4 and C6 (only X41 and the terms note at CONFORMANCE line 623) (report finding 9).
    4. From scratch where the book gives guidance: no change needed (Duke's F8). The book has no parameter for a receiver carrier hold. 211.1-B-4 section 3.2 gives no duration, and Tail_Idle_Duration (211.0-B-6 6.2.4.5) is the sender's radiated idle. So the 10 ms hold is a named project constant, not a book parameter. It still has a deviation entry (J19); "named project constant" is not an exception.
- **3.2 Register layer** (`d6baf8a0`, pushed 2026-12-05 11:43). **Done.**
  - **Duke book check:**
    1. PICS status: not claimed. No CCSDS content. LDRO, airtime and OCP follow Semtech.
    2. Book forbids or does differently: none found.
    3. Implementation gaps: none found.
    4. From scratch where the book gives guidance: none found.
- **R-44 fix, lost RxDone** (`96ea9a1e`, pushed 2026-12-05 11:39). **Done. Option B stays a later design (later item L2).**
  - **Duke book check:**
    1. PICS status: implemented, against 211.1-B-4 §3.2.3.2 NOTE (`rfm95w.cpp:1011-1018`). Duke cleared Option A from the book side.
    2. Book forbids or does differently: none found in the fix. Follow-up (1) of the record, the polling gap after E48, is the hardware side of 3.1 finding 2(a) (W4).
    3. Implementation gaps: the record follow-ups (1) to (5) are open (W3, W4, W11 and the later items).
    4. From scratch where the book gives guidance: none found.

##### Done work from the old list (old steps 1, 2, 5, 6)

These landed on main before this review. They are not new steps. Open items went to the steps named.

- **Old 1: radio state chart, core event seam, settings layer** (`23756ad0`, restack of the tree Buzz benched on 2026-11-30, firmware tree `d71da675`; gate PASS 2026-12-05 11:45, radio link 12/12). The STARS Prox chart is bound at the MAC seam. E63 and E64 stage pending receive settings (the live switch is W7). If the chart declines a row, the core still runs E47 then E68.
  - **Duke book check:**
    1. PICS status: implemented with stated deviations. Table 6-11 E62 to E69; DLL-70, DLL-88, DLL-153 to DLL-155. The hooks match the book wording row by row (`prox_comm_change_impl.cpp:57-159`).
    2. Book forbids or does differently: E64 stages pending only (J2, W7). E68 also clears the CVB, which the book does not say (J3). The comment at `ao_radio.cpp:170` cites "Table 6-12 send then receive"; Table 6-12 is session termination and send/receive is Table 6-10 (report finding 7); fix it in W4. The E69 settings-index encoding (catalog index in the SET PL EXTENSIONS field, `byte_pump.cpp:154-164`, `333-400`) is recorded at CONFORMANCE line 61, "Interim PL-extension field use" ("Stated deviation until D13"), and at X38 (line 664). Duke's first-pass statement "no CONFORMANCE row" was wrong, and he corrected it. The record is not a justification: see J21.
    3. Implementation gaps: the section 3.E host test ("table from the chart") is not done for the AO_Radio QEP states (`test/test_ao_radio_states.cpp:116` tests only the follow function). The Prox machine has this test (`prox_check`, table tests). Goes into W4 (report finding 10).
    4. From scratch where the book gives guidance: the settings-index encoding in the Mode Select and Scrambler fields (`byte_pump.cpp:154-164`, `384-385`) has book fields for the job: SET TRANSMITTER/RECEIVER PARAMETERS frequency field with the extended channels 8 to 15 selected by PL-EXT bit 1 (B1.7.12), the 4-bit data rate field with the extended rate set selected by bit 2 (B1.7.10, B1.7.11), and Carrier Modulation (B1.7.9), where '10' is FSK. Book bits B1.7.6 and B1.7.7 have defined meanings (01 CCITT, 11 IESS scrambling, Mode Select 10 and 11 reserved). The book rates are bit rates (1000 to 2048000 b/s) that LoRa presets do not match, so a rate-code-to-preset table would still be a project mapping. Duke: low value now (both ends are ours); do it at D13 or the FSK switch. This plan: later item L1, deviation J21.
  - **Sources:** Rocket Chip room, 2026-11-29, 10:32 PM to 11:13 PM; scope note items 2 and 3; route plan section 6; `ITEM3_P33_AO_RADIO_STATE_CHART_2026-11-29.md`; commit `23756ad0`; Duke report, step 1 row, correction, findings 7, 10, F6.
- **Old 2: remove the dead persist and revert block** (`dfc6b995`, gate PASS 2026-12-05 12:32, radio link 12/12). Boot stays on `kDefaultRocketRadioConfig` and the hail default (ruling HC1). AO_Radio does not call `radio_config_storage_write`. A radio-config persist, when allowed, is a request to the flash owner, only while disarmed (2026-11-22 flash rule).
  - **Duke book check:**
    1. PICS status: implemented. 211.0-B-6 §6.2.4.15 and HC1: boot is on the hail default.
    2. Book forbids or does differently: none found.
    3. Implementation gaps: none found.
    4. From scratch where the book gives guidance: the old line "the planned C5 revert to the hailing channel on link-loss timeout stays its own project-addition row" is dropped. The book already covers link loss with the CARRIER_LOSS_TIMER (6.3.1.3.1; its NOTE says the vehicle controller is notified and decides on reconnect), E85 for the responder (S60 to S2) and E83, S80, E84 for the caller (reconfigure back to the initial Hail settings). Do not add a new link-loss timer or watchdog. The name "C5" is also used twice: section 5 C5 of this plan is PA1 (the Comm_Change_Lifetime abort), and the old step 2 text used "C5" for a link-loss revert. Do not use "C5" for the link-loss revert. E85 does not retune the responder to the hailing channel; PA4 adds that for the token pass path. If the room wants a responder "back to hail" retune, it is a labelled project action on E85 and goes in the deviations list (J10, J23).
  - **Sources:** Rocket Chip room, 2026-11-29, 10:32 PM; commit `dfc6b995`; Duke report, step 2 row and F4.
- **Old 5: store receive and transmit settings separately** (done inside `23756ad0`). E63 and E64 set receive, E68 sets transmit; `rfm95w.cpp:452` writes the transmit set at send; `stage_pending_rx` at line 871. The live receiver switch is W7.
  - **Duke book check:** 1. implemented (in old step 1). 2. none found. 3. none found. 4. none found.
- **Old 6: 500 kHz errata fix** (registers 0x36 and 0x3A; done inside `23756ad0`). Semtech SX1276/77/78 Errata Note Rev 1 §2.1.
  - **Duke book check:** 1. not claimed (Semtech, no CCSDS content). 2. none found. 3. none found. 4. none found.

##### New ordered steps

Order: record and analysis first, then the bench tooling (W2b), then the fixes that make the bench trustworthy (W3 to W5), then one chart-driven row group at a time (W6, W6b, W7 to W9), then the link-loss timer replacement (W13, after W5 and W8), then local retunes, the deferred gates and the close-out. Every step that changes a flight file waits for its bench; a safety-critical commit goes alone in its push (checklist item 6b). The order of W3 to W5 is the room's call from the plan, rules and repo; the user can change it.

**W1. Chart alignment.** *Label: doc-only. New.* **Done, 2026-12-05.** Record: `docs/plans/prox_half_duplex/chart_alignment_2026-12-05.md`.
- Compare `ProxHalfDuplex.plantuml` (and the hooks' tags) with the Chapter 6 tables of 211.0-B-6 (Tables 6-2 and 6-4 for the states, Tables 6-10, 6-11, 6-12 for the rows, Annex C for the parameters). List every state, event and action that is missing, extra or project-only, and give each project-only item its entry in "Deviations to justify". Confirm the chart splits: 43 event numbers + 6 two-source splits (E49, E50, E58, E59, E60, E69) + 4 project rows = 53 (the book does not support 52; CONFORMANCE line 54 says 52). Inventory the half-duplex transitions that `mac.cpp` still hand-codes (rows outside the 8 live events). Hail_Lifetime expiry has no state-table row (confirmed); name the project state after that abort. E80 and E81 are Table 6-7, full duplex, and are not applicable to this chart; E82 is the precedent for PA4's retune.
- Output: one new dated file in `docs/plans/prox_half_duplex/` (the rulings files freeze on commit; section 10 of the approach doc). No chart change in this step. The known part is in "Chart alignment, what is known now". Duke does the book side. `prox_check.py` already checks the chart against `book_tables.md`; it does not read the book text again.
- **Duke book check:**
  1. PICS status: implemented as a table (chart, checker and oracle; CONFORMANCE line 54 "Half-duplex MAC rules generated by STARS", Partial).
  2. Book forbids or does differently: see the project-only list above and J1 to J27.
  3. Implementation gaps: the live path covers 8 events; confirm the 53-row split on the chart; `mac.cpp` duplicates are not inventoried; name the state after a Hail_Lifetime abort.
  4. From scratch where the book gives guidance: none found.
- **Sources:** user, room, 2026-12-05 3:33 PM; Duke, structure for the chart, 3:33 PM; route plan; approach doc sections 1 and 9.
- **Done, 2026-12-05.** The chart has 53 rows (43 event numbers + 6 two-source splits + 4 project rows). All 18 states match Tables 6-2 and 6-4. Duke's rulings on the first findings are in the record and in W2, W5 and W8 below. Hail_Lifetime abort is named PA8, "Hail_Lifetime abort (§4.2.2.5.4, §6.2.4.14)", destination S1 (a project choice). The host test `test_half_s50_e39_before_e53_e55` is in `starcom/tests/unit/test_mac.cpp`. This step did not change the chart or `mac.cpp`.

**W2. Restore the missing CONFORMANCE rows.** *Label: doc-only. Replaces old 11 (record part), phase 3.6 (part).* **Done, 2026-12-05.** The token-pass row still waits until after W8 (W12).
- The PA4 to PA7 and N9 rows are not on main's `starcom/docs/CONFORMANCE.md`; main has rows at lines 51 to 58 for the COMM_CHANGE timers, the echo, PA2, the S56 hold, the hailing default and PC2. Also missing: the stand-in rows C2, C3, C4, C6 and PC3 (J15 to J18). Restore or write each of those rows with the three parts of its deviation entry, not with an accepted label. When writing C3, cite 211.1-B-4 §3.2.3.4.1 and §3.2.3.4.2. When writing C4, say the book's carrier loss is CARRIER_ACQUIRED false. Cite 211.1 PICS at the subclause level (2.1 Transmitter 3.2.2, 2.2 Receiver 3.2.3), not finer items. The PA6 row must not say "Like Reconnect_Wait_Duration (Annex C)" (Reconnect_Wait_Duration has no Annex C entry).
- **The token-pass row is restored after W8, in W12, not in this step.** The side-branch text (`7adafb34`, `3d352c17`, `ec59215a`, `6d5c83cb`) carries Deviation 1 (S80 skipped by the re-init, J24) and Deviation 2 (COP-P reset, J25), which W6 and W8 remove, and Deviation 3 (J10), which is replaced after the W4 bench. The simpler path is one write of that row after W8, already current, rather than restoring it now as stale and editing it again. This step still restores every other missing row.
- Code for the token-pass limit is on main already (`a1f64cfc`). CONFORMANCE row text in W2 and W12 is approved once Duke signs off on it (the user, 2026-12-05 4:23 PM), after the fix is benched and the gates clear (R6).
- **Caller's S60 carrier loss (from W1, closed by Duke 2026-12-05).** E48 (Table 6-10, page 6-28, lines 4144-4146) is the book path for the caller in S60 (WT = 1 Receive_Duration Timeout and Carrier Lock false, S60 to S51, no role limit). E85 remains the responder's only (Table 6-10, lines 4191-4194, page 6-29). E80 is still Table 6-7, full duplex. Caller underflow of CARRIER_LOSS_TIMER (possible only if that timer is shorter than Receive_Duration) is a DLL-194 notice gap, closed in W5, not a new project row. PA9 is dropped. Docs in this step must describe today's code; the notice itself lands in W5.
- **Duke book check:**
  1. PICS status: code implemented; record missing. PICS numbers, confirmed: E83, E84 and E85 are DLL-101 (half-duplex operations, optional, Tables 6-10 to 6-12). The E83 trigger is DLL-166 (Maximum_Failed_Token_Passes, optional, 6.4.3 and Table 6-10; the Annex C cycle text is correct). The E85 trigger is DLL-151 (Carrier_Loss_Timer_Duration, mandatory, 6.2.4.6). Drop_Carrier_Duration is DLL-172, mandatory, 6.2.1 and Table 6-2, and Annex C has a full mandatory session-static entry for it. DLL-153 is mandatory. Reconnect_Wait_Duration has no PICS row and no Annex C entry (it appears only in E80, E81, E83 and E84).
  2. Book forbids or does differently: Deviations 1, 2 and 3 in the side-branch token-pass row (J24, J25, J10). The PA6 "Like Reconnect_Wait_Duration (Annex C)" claim is wrong.
  3. Implementation gaps: the missing rows; add the missing DLL-194 notice at E85 as a gap (W5).
  4. From scratch where the book gives guidance: none found here. (Duke's F1 on the same code is under W8.)
- **Sources:** scope note item 8; Duke book check 2026-12-05, call 4. Hamilton checked main's CONFORMANCE on 2026-12-05: no token-pass, PA4 or Deviation 3 text.
- **Done, 2026-12-05.** The missing rows other than the token-pass row are in starcom/docs/CONFORMANCE.md (PA5, PA6, PA7, PA8, C2, C3, C4, C6, PC3, the CARRIER_LOSS_TIMER addition, and X31, X35, X41, X72, X88-X97). Duke signed off on the row text at 5:09 PM and rechecked the rewritten lines at 5:20 PM CT, with no further changes. The user approved. The token-pass row (E83, PA4), including N9, still waits for W12.

**W2b. Bench tooling.** *Label: scripts (`scripts/radio_link_bench.py`) and driver (`ao_radio`, the debug hook).* **Done, 2026-12-05. Pushed (script `57e2fa4b`, then firmware `35192c76`) and benched on both boards: `--checks all` passed 36 of 38, and only `reboot-one-end` failed, at each end, as expected until W6 and W6b. Before W3. The script commit adds the opt-in `--checks` (`reboot-one-end`, `sweep`, `carrier-drop`, `false-lock`, `station-tx-timeout`). The firmware commit adds the (d) false-lock log line and the (e) station `o` debug item; it is safety-critical and went alone in its own push with a two-board bench.**
- `scripts/radio_link_bench.py` cannot yet give the pass/fail proof that several later steps ask for. This step adds that proof. Buzz found the gaps (2026-12-05).
- **(a) One-end reboot.** Reboot one end only, then check that the session and the frame counter carry over. W6 and W6b need this as their pass/fail.
- **(b) Multi-hop sweep.** A multi-hop sweep for the 20-hop bench (W7, the item that was at about line 448). Today the script runs only the single hop (500, 10) (`scripts/radio_link_bench.py`, `TARGET_HOP = (500, 10)` and the `hop-500/10` / `hop-back-250/10` steps).
- **(c) Forced carrier drop.** A forced carrier drop that checks the responder reaches S2 and then reconnects. W8 needs this as its pass/fail. See R14: whether W8 leaves less for PA4 and PA8/G2 is unverified until this bench has run.
- **(d) False carrier locks after our own transmit.** A log line and a parser that count false carrier locks right after our own transmit. W4 and J10 Deviation 3 depend on this count. Also add the header and packet counters before each retune (the request at the old "On every 3.3 bench" line, around line 251: they reset in Sleep) and the RegModemStat stability rows P08/P09.
- **(e) Station-side forced TX timeout hook.** A station-side forced TX timeout hook for W3. Without it, W3's bench covers the vehicle only, and W3's text must say so.
- **Push shape.** This step is two pushes. The script commit (`scripts/radio_link_bench.py`) is a non-radio push, with no firmware tree change. The firmware commit adds the (d) false-lock log line and the (e) station debug hook, probably in `ao_radio`. That firmware commit is safety-critical: it goes alone in its own push, with a two-board bench, ahead of W3.
- **Board time.** The new bench steps ran once on the boards before W3 relies on them (2026-12-05, Buzz).
- **Link-up rule and image check (Duke and the user, 2026-12-05).** The `COP-P: lock` that the firmware prints on the vehicle `t` and the station status is `peer_plcw = fop.plcw_heard`: a latch set by the first valid PLCW and cleared only by `coppReset` at session start or power-on. It means "peer PLCW heard this session", not a live lock, and the script never calls it a lock. "Link up now" on each end is peer PLCW heard, MAC mode active (`A`), and last-RX age under 3.0 s; a missing one fails. In `reboot-one-end` the surviving end keeps "heard", so only the rebooted end's flag coming back, plus MAC active and fresh RX on both ends, counts as recovery. Before a standalone or `--checks` run the script also confirms each board runs the expected image unless the board was flashed and verified just before (`standards/HW_GATE_DISCIPLINE.md` Rule 9).
- **Duke book check:** 1. not claimed (bench tooling). 2. none found. 3. none found. 4. none found.
- **Sources:** Buzz, bench lane, 2026-12-05; checklist item 6a (R7 stays a note only: the checklist is a protected file).

**W3. Fix the forced-TX-timeout stall (dev builds only).** *Label: driver (AO_Radio, hand-written). Replaces old 2a.* **Done, 2026-12-05. Pushed (firmware `67eb393c` with its docs commit; `origin/main` at `9b63eff9`). Bench: the first gate run was clean (vehicle 3/3, station 4/4, radio 12/12); the station TX-timeout check passed 3 of 3; the old stall showed in 1 of 6 runs on `35192c76` and in 0 of 9 on W3 (weak evidence, the stall was intermittent); `--checks all` passed 35 of 38: `reboot-one-end` failed at both ends, as expected until W6 and W6b, and `carrier-drop` failed on a script sampling miss (S2 shorter than one CLI poll; the script now latches S2 from the vehicle serial stream). Data logs from these benches: `docs/debugging/2026-12-05/replug-log.md` and `docs/debugging/2026-12-05/warm-reset-nogo-log.md`.**
- After `RADIO: TX timeout fired`, the vehicle stays at `MAC A/s56` with `tx=idle`. Theory (UNCONFIRMED, not tested): the dev-mode forced-timeout branch in `handle_tx_timeout` (about `ao_radio.cpp:311`) returns without `AO_Telemetry_drain_after_tx()`. Seen on 3.2 run 3 and on `57ad1e18` (diag7); not seen on `86ab084c`.
- **Fix.** Reading `ao_radio.cpp` on `35192c76` shows the forced branch in `handle_tx_timeout` clears `tx_active` and returns, while the normal timeout path and `handle_tx_done` both call `AO_Telemetry_drain_after_tx()` after clearing it. The fix adds that call to the forced branch (`ao_radio.cpp:305`, under `ROCKETCHIP_DEV_MODE` only). The forced timeout still does not count as a failure. The theory stays unconfirmed until the bench: the stall was intermittent and the W2b bench did not show it. There is no AO_Radio host test yet (W4 adds one), so there is no host test for this line.
- Why first: every radio push must force a TX timeout and see it fire (checklist item 6a, precondition 3). An intermittent stall there can block or flake the later pushes. The flight build does not have this code. Before calling it pre-existing, bench the previous push's image (the user's rule, 2026-12-04).
- **Duke book check:** 1. not claimed (dev-mode bench code). 2. none found. 3. none found by Duke; the stall is a bench finding. 4. none found.
- **Bench:** both boards, forced TX timeout, with the W2b hook now in place. The pass/fail is `--checks station-tx-timeout` (station) and the default run's forced-tx-timeout step (vehicle). The stall was intermittent, so run each more than once. The precondition on each end is the W2b link-up rule (peer PLCW heard, MAC `A`, last-RX under 3.0 s) and the image check (Rule 9). If a stall shows, bench the previous push's image before calling it pre-existing.
- **Sources:** `docs/debugging/2026-12-05/README.md`, follow-up 4; checklist item 6a.

**W4. Receiver off when TRANSMIT goes on; no stale carrier or lock from our own transmit.** *Label: driver (`rfm95w.cpp`, `ao_radio.cpp`, `byte_pump.cpp`). Replaces old 10a and 10b; takes the AO_Radio host test and the Table 6-10 comment fix; replaces J16 (C3).* **Fix written (`bf1be5b2`, branch `grok/w4-item3`), not yet benched.**
- **Found on main (`9b63eff9`, checked 2026-12-06).** Three of the first W4 bullets were already done before this step:
  1. RegIrqFlags is cleared on every RX entry: `start_rx_core` writes `irq::kAll` (0xFF) before RX Continuous (`rfm95w.cpp:932`).
  2. J16: `rfm95w_read_modem_sample` reads RegModemStat bit 1 into `lock_seen`, with ValidHeader as fallback, since `57ad1e18` (phase 3.1). `tracker_tick` sets SYMBOL_INLOCK_STATUS false after Tail_Idle_Duration with no lock evidence, or with the carrier (`radio_top_edge.h` `tracker_tick`, `byte_pump.cpp` `tick_phy_signals`). CONFORMANCE X31 still describes `4780ecbb`, before that commit (text update needs Duke's sign-off).
  3. The AO_Radio follow-table host test: `test/test_ao_radio_states.cpp`, `NextQstateFollowsIdleTxRxRetune` (`23756ad0`).
- **Book (room ruling 2026-12-06).** 211.1-B-4 §3.2.3.1 Table 3-3: half duplex, TRANSMIT on means the receiver is off. CARRIER_ACQUIRED (211.1-B-4 §3.2.3.3.2) and SYMBOL_INLOCK_STATUS (211.1-B-4 §3.2.3.4.2) are false when the receiver is not in lock, so both go false at the TRANSMIT edge, not after Tail_Idle_Duration. Tail_Idle_Duration (211.0-B-6 §6.2.4.5) is send-side idle and has nothing to do with our receiver. The carrier-loss timer runs only while TRANSMIT is off (211.0-B-6 §6.3.1.3.2 d).
- **Hardware (Goddard, SX1276 Rev 4).** RegModemStat is live, not latched (reset 0x10, bit 1 = 0). After TX the chip returns to Standby by itself (§4.1.6). Only RegIrqFlags latch, and those are cleared on RX entry (item 1 above). So a stale lock can only come from firmware: a cached value (tracker state, `g_modemSample`) or a modem read taken before RX entry.
- **Remaining scope, done in `bf1be5b2`:**
  - TRANSMIT off-to-on edge (MODE active, half duplex): `AO_Radio_set_controls` reads out a frame whose RxDone is already set (`handle_rx_poll`), then `rfm95w_receiver_off` takes the chip from RX Continuous to Standby (`radio_ao_receiver_off`). Standby abandons a frame still coming in; the LoRa FIFO keeps its data in Standby and clears only in Sleep. `rfm95w_set_transmit` still only stores the flag; the AO acts on the edge.
  - Same edge, any MODE but inactive (half duplex): the pump clears the tracker outputs and sets SYMBOL_INLOCK_STATUS and CARRIER_ACQUIRED false in the MAC right then (`follow_transmit`, run on every pump entry). The MAC starts no carrier-loss timer for it. While TRANSMIT is on, samples and decoded frames add counts only and set no signal. In the connecting modes the chip still receives in hardware (W11, R-45); only the signals follow Table 3-3 there.
  - TRANSMIT on-to-off edge: `g_modemSample` is cleared on both edges, and `handle_radio_tick` reads RegModemStat only when the chip is in RX Continuous after the RX entry. Both signals start false and go true only from a sample taken after RX entry.
  - Tail_Idle_Duration hold kept: it is the only signal drop while TRANSMIT stays off (a long receive with no evidence). Its comment now says the value is a project reuse of a send-side parameter (J19).
  - Comment fix: `ao_radio.cpp:173` now says Table 6-10.
  - Host tests: `StarcomBytePump.TransmitOnDropsBothSignalsAtOnce`, `StarcomBytePump.TransmitOffNeedsFreshLockSample`, `AoRadioStates.ReceiverOffLeavesRxForStandby`.
- **Why it is a bug fix.** Table 6-10 Event 37 (Hail_Response, 211.0-B-6 §6.2.4.12) uses the SYMBOL_INLOCK option in our code: `starcom/src/ccsds/mac.cpp:1319` (`macSetSymbolInlock` in S35 calls `macOnValidFrame`). A lock cached from before our own send could be taken as a hail response.
- **Known limits.** Semtech calls the RegModemStat bits debug indicators. The datasheet gives no settling time after RX entry; none is added. A frame published before the edge but handled after it still decodes; it sets no signal.
- Bench: both boards, using the W2b (d) check as the pass/fail: the log line and parser that count false carrier locks right after our own transmit (W4 and J10 Deviation 3 depend on this count). Include the header and packet counters before each retune, and the RegModemStat stability rows P08/P09. A forced TX timeout remains a radio-push precondition (item 6a). Duke asks that the relay bench for W11 run with it.
- **Duke book check:**
  1. PICS status: partial before W4 (3.1 core tables implemented; the hardware did not follow the TRANSMIT edge). After `bf1be5b2`: the edge is followed in MODE active; other MODEs are W11.
  2. Book forbids or does differently: before W4, `rfm95w_set_transmit` only stored a flag and the chip received until `rfm95w_send_start`; SYMBOL_INLOCK_STATUS and CARRIER_ACQUIRED dropped only after Tail_Idle_Duration.
  3. Implementation gaps: the polling gap after E48 (record follow-up 1), closed by the edge readout above; bench pending.
  4. From scratch where the book gives guidance: none found.
- **Sources:** Duke report, finding 1; Duke ruling, room 2026-12-06 12:09 AM; Goddard, RegModemStat and RegIrqFlags, 2026-12-05 and 2026-12-06; room summary 2026-12-05; `docs/debugging/2026-12-05/README.md`, follow-ups 1 and 3; plan row C3.

**W5. MAC core fixes: the notification path, the Hail_Lifetime expiry bugs and the first tick.** *Label: core (`mac.cpp`, `mac.h`), host tests. Replaces old 7 and old 9.* **Not done.**
- **Notification split (c9 rides with it, HW gate Rule 7).** `notify()` (`mac.cpp:27-30`) holds one value and `macPollNotify` (about line 1362) reads one; a second notification in the same call overwrites the first (c9(ii): hail_fail is overwritten by end_session). The same slot carries vehicle-controller notices (hail_fail, end_session, carrier_only_heard, sender_overran, no_data_this_contact) and adapter PHY commands (comm_change_apply_rx, comm_change_ok, comm_change_revert, token_pass_limit, which applies hail_cv). Book: Annex D is a normative list of 11 numbered vehicle-controller conditions. The PICS marks DLL-186, 187, 188, 189, 193, 194, 195 and 196 mandatory, and DLL-190 to 192 optional. The PHY actions are separate state-table actions (SET RECEIVER/TRANSMITTER PARAMETERS, "Reconfigure ... back to initial Hail settings"). Split: a radio-request field where the latest value wins, plus a small queue (a 4-entry ring and one extra poll) for the Annex D notifications. The `MacNotify` enum (`mac.h:75-98`, verified) then maps one to one to Annex D numbers, which also helps the CONFORMANCE rows. A lost PHY command leaves the radio on the wrong settings; a lost mandatory notice breaks the matching PICS row. Duke found only c9(ii) as a real double write; other paths are unverified. Interim: W7 to W9 move the PHY requests to chart effects; delete the request field when it is empty. Missing mandatory notices to add in this step (or in W8 where the event is wired): DLL-194 (Annex D #9) at E85, because `macTickCarrierLoss` (`mac.cpp:348-378`, verified) notifies nothing and `MacNotify` has no carrier-loss value; DLL-186 (Annex D #1) when a COMM_CHANGE is in flight at the token-pass limit (`onTokenPassLimit` at `mac.cpp:563-583`, verified, sends only `token_pass_limit`). DLL-193 (Annex D #8) cannot fire while Synch_Timeout is 0 (`byte_pump.cpp:549`, verified); that notice comes with J11.
- **c9 and c10** in `macTickHail` (`mac.cpp:316-325`), against 211.0-B-6 §4.2.2.5.3 to §4.2.2.5.5 and Annex D. Fix them before Hail_Lifetime is ever set above zero. Host tests only. (These are not the plan's CONFORMANCE rows C9 and C10, which are PC1 and PC2.)
- **First tick (c12).** `macInit` (about `mac.cpp:827`) sets `last_now` to 0, and `macTick` (about 1325-1330) then takes dt = now - 0, so any wait timer loaded before the first tick (for example Carrier_Only from E31) expires at once. Confirmed by code read. Fix: start `last_now` at `now` in `macInit` (book 6.3.1.1.2: a timer counts down when not zero, the event fires at 1, zero is inactive; 6.3.1.2: counting is on Interval_Clock). One line plus a host test. Effect today is negligible (harmless on LoRa, C6, and while Hail_Lifetime is 0).
- **Lifetime labels** (J20): fix the code comments. "Hail_Lifetime 0 means no abort" (`byte_pump.cpp:125`, which cites §6.2.4.14.2) is a project convention and is replaced by a finite value after this step's c9 and c10 fixes (project choice, about 20 s; see "Project choices"). "Comm_Change_Lifetime 0 means no repeat" is a book reading of §6.2.4.10.2, not a deviation; relabel the comment to say so. Comm_Change_Lifetime stays a count of 2, below Maximum_Failed_Token_Passes (4), as a project choice; add the `static_assert`.
- **S50 "no frames pending" order (from W1).** The book gives no priority. The chart's order (E53 and E55 first, then E65, then E39) is a book reading where the book is silent, not a deviation (J8), and it is the only order that lets the RNMD go out. `macOnNoFramesPending` (`mac.cpp:1088`) takes E39 first and has no X guard, so when NEED_PLCW is already false it starves E53 and E55. Make the hand-coded path match the chart. Host test already in W1: `test_half_s50_e39_before_e53_e55`. Flip that test's checks to the book result when this lands.
- **E36 notify (from W1).** The notify must be conditional on CARRIER ONLY RECEIVED (Table 6-10, lines 4089-4091; Annex D notice 11, DLL-196). `mac.cpp:424` always sends `hail_repeat`. That name hides which notice it is. Send notice 11 only when the condition holds, and name it so the notice is visible.
- **E38 Y==0 guard (J28, from W1).** The book has no Y condition; "Y=0" sits in the resulting-state column (Table 6-10, line 4113). The chart has no Y guard. Remove the guard at `mac.cpp:595`. Takes: this step, plus a host test.
- **Hail_Lifetime abort as PA8 (from W1).** Named "Hail_Lifetime abort (§4.2.2.5.4, §6.2.4.14)". S1 is a project choice. After the c9 and c10 fixes, send the DLL-186 failure notice and set PERSISTENCE false (§4.2.2.5.5). The chart row is added when the chart is next opened for this (not in W1).
- Push shape: the notification split with c9 and c10 is one commit (Rule 7); the first tick is a second commit. Both are safety-critical (`mac.cpp`), so two pushes unless the room merges them into one commit.
- **Duke book check:**
  1. PICS status: missing (planned); the first tick is not a PICS row (211.0-B-6 §6.3.1.1, timers count down on the interval clock).
  2. Book forbids or does differently: the Hail_Lifetime zero convention (J20); the first tick counts the whole uptime. Comm_Change_Lifetime 0 = no repeat is a book reading, not a wrong citation.
  3. Implementation gaps: the single-slot `notify()` (report finding 5); missing mandatory notices DLL-194 at E85, DLL-186 at the token-pass limit, and DLL-193 while Synch_Timeout is 0. Not every path that fires two notifications is listed (unverified).
  4. From scratch where the book gives guidance: `notify()` mixes PHY commands with Annex D notifications; use the book split above (Duke's F3; advantage moderate; do it as part of this step, not as a reorder). Start `last_now` at `now` (Duke's F7; advantage small but free).
- **Sources:** scope note items 5 and 6; room, 2026-11-29, 10:32 PM; Duke report, findings 3, 5, 6 and F3, F7.

**W6. Keep the session across a radio settings change (G1).** *Label: adapter (`ao_telemetry.cpp`, `byte_pump.cpp`). Replaces old 3, J24 and J25.* **Not done. Depends on J11 and J14.**
- Stop `AO_Telemetry_on_radio_phy_applied` from restarting the Starcom session (`boot_starcom_session`, `src/active_objects/ao_telemetry.cpp:1426-1434` on `ba5a816d`). `pump_init` and `pump_start_session` (`byte_pump.cpp:529-567`, `926-942`) re-init the MAC and COP-P on every hop. Book: keep the existing FARM-P and FOP-P values across a reconnect (Table 6-10 E83 and E85, Table 6-2 S80, and §1.5.1.2). Do not cite §6.3.3.1.2 here: that clause is SET INITIALIZE MODE, which does reset (SE0/RE0). Removing the restart removes Deviations 1 and 2 (J24, J25).
- **Order with J11 and J14.** This step removes today's only COP-P reset. After it, a reboot at one end leaves mismatched V(S)/V(R) unless PA7 stays or SE3, SE4 and SET V(R) are turned on (J11). Keep PA7 through this step as the interim reboot cover. Turning on Synch_Timeout > 0 (and Resync_Local or SE7) and removing PA7 is W6b, the next step. Do not remove PA7 before J11 is live.
- **Bench:** both boards, using the W2b (a) check as the pass/fail: reboot one end only, then check that the session and the frame counter carry over. A settings change in this step can also use the W2b (b) multi-hop sweep. W8 (c) follows this step, because W6 stops the restart that skips S80.
- **Duke book check:**
  1. PICS status: missing (planned). The plan line matches the book.
  2. Book forbids or does differently: the present re-init has no book row.
  3. Implementation gaps: the step itself.
  4. From scratch where the book gives guidance: none found.
- **Sources:** scope note item 1; room, 2026-11-29, 10:32 PM, 11:07 PM, 11:47 PM; Duke report, step 3 row; checklist item 6b.

**W6b. Synch_Timeout > 0 (J11) and remove PA7 (J14).** *Label: adapter (`byte_pump.cpp`). Safety-critical.* **Not done. After W6, before W8.**
- J14 (removing PA7) goes with J11 (Synch_Timeout > 0) in `byte_pump.cpp`, which R5 lists as safety-critical. This is its own numbered step: own commit, own push, two-board bench. It is not folded into W6.
- After W6, today's only COP-P reset is gone. A reboot at one end leaves mismatched V(S)/V(R) unless PA7 stays or SE3, SE4 and SET V(R) are turned on (J11). This step turns on Synch_Timeout > 0 (and Resync_Local or SE7) and removes PA7. Do not remove PA7 before J11 is live.
- **Bench:** both boards, using the W2b (a) check as the pass/fail: reboot one end only, then check that the session and the frame counter carry over.
- **Duke book check:** 1. pending (planned; J11 is the book path). 2. removing PA7 before Synch_Timeout is live would leave a reboot with no recovery. 3. the step itself. 4. none found.
- **Sources:** Gene, 2026-12-05; J11 and J14 in this plan; R5.

**W7. COMM_CHANGE by the book: E63, E64, E68, E69 live; the echo gate goes (G5).** *Labels: (a) chart and hook, (b) core and adapter. Replaces old 4, phase 3.4 and C1; replaces J1, J2, J3.* **Not done. Planned replacement:** E63, E64, E68 and E69 replace the echo gate. This needs no extra OK from the user.
- **Book method:** E63 and E64 put the caller's receiver on the new settings (from the CVB) before it listens. E68 (S61, Y=3): any valid frame on the new settings is the response (211.0-B-6 §6.2.4.8 points to E68). E50, E41, E64 repeat the activity inside Comm_Change_Lifetime. E69 loads the responder's CVB.
- **(a) chart and hook commit (not safety-critical, radio push):** make E63, E64, E68 and E69 effects real: add the effect names the owner applies (live receiver switch at E63 and E64; transmit set at E68; responder apply at E69 per J4), update the tags, regenerate with `regenerate.py`, commit the generated diff and the refreshed `GENERATION_RECORD.json`, run the table test and `--check`. Any chart change goes through `ProxHalfDuplex.plantuml`, never `prox_gen/`.
- **(b) wiring commit (safety-critical, alone in its push):** the `mac.cpp` seam routes E64 to E68 and E69 effects to the radio. Delete: the echo transmission (about `mac.cpp:1267-1268`), the hop-wait peer-echo gate (`byte_pump.cpp:752-756`, `772-797`), the catalog compare for the echo (`byte_pump.cpp:367-373`), the S52 project case (`mac.cpp:610-628`, which the comment calls a "project case because the adapter echo gate blocks E68") and the lost-echo split (R-37). The CONFORMANCE "COMM_CHANGE echo" row is replaced in W12.
- **Caveat (coding rate):** LoRa decodes any coding rate (CR is in the explicit header). A hop that changes only CR or TX power can be "confirmed" by a frame sent on the old settings. That is harmless, because those settings still talk to each other.
- **Duke's effect list:** the book method removes one extra frame of airtime per hop, the catalog compare, the S52 project case, the lost-echo split and the CONFORMANCE echo deviation. Cost: the live receiver switch at E63 and E64, and the responder-apply rule at E69.
- STARS route: hook changes under `src/starcom_adapt/prox/`; chart changes through the STARS tool chain. Needs a two-board bench with a 20-hop sweep, using the W2b (b) multi-hop sweep as the pass/fail (today the script runs only the single hop (500, 10)).
- **Duke book check:**
  1. PICS status: missing (planned). Direction matches E63, E64, E68, E69 and §6.2.4.8. E68 is the operative row for "any valid frame on the new settings is the response".
  2. Book forbids or does differently: the COMM_CHANGE echo and the echo gate (J1); E64 stages pending only (J2).
  3. Implementation gaps: the step itself.
  4. From scratch where the book gives guidance: the hop_wait and echo gate (`byte_pump.cpp:752-756`, `772-797`, `367-373`; `mac.cpp:1267-1268`, `610-628`) are a from-scratch substitute for E63/E64 and E68 (Duke's F2). Using the book method removes the echo transmission, the catalog compare, the S52 case, the lost-echo split (R-37) and the CONFORMANCE echo deviation. Duke: advantage notable, the largest code and deviation removal in item 3. Caveat as above.
- **Sources:** scope note item 2; phase 3.3 and 3.4 rows; room, 2026-11-29, 10:32 PM to 11:28 PM; Duke report, step 4 row and F2.

**W8. Token pass limit and reconnect by the book: E83, E84, E85, S80 and PA4 live (G8, G2).** *Labels: (a) chart and hook, (b) core and adapter, (c) driver and adapter value change. Replaces old 11 (code part), old 12, PA6, J12 and J13. Keeps PA4 (J10). Does not replace PA4 with E85.* **Not done. Planned replacement:** Drop_Carrier_Duration and Reconnect_Wait_Duration are sized with the `pump_post_boot_wait_ms` formula so S80 works as 211.0-B-6 Table 6-2 says, and the separate PA6 post-boot wait is removed. This needs no extra OK from the user.
- **(a) chart and hook:** add the events the chart needs to `prox_run` (the token-pass-limit event, the carrier-loss timer, WT timeout for Reconnect_Wait_Duration). The chart already has E83, E84, E85 and PA4. Add a responder guard on E85: the book row is the responder's CARRIER_LOSS_TIMER, S60 to S2 (Table 6-10, lines 4191-4194). The caller's S60 carrier-loss gap stays open until Duke checks it against the restored PA rows in W2; if a new project row is needed, add it here with that row. Keep PA4 live: E85 fires only from S60, and a lost partner never reaches S60, so PA4 is what takes the responder to S2 at the token-pass limit. Base PA4's retune wording on full-duplex E82. Apply the effects (TRANSMIT off, WT loads, reconfigure to the hail setting, do not reset FARM-P and FOP-P). After S80 is sized, remove the project hail transition `macOnHailReceived` (J26, `mac.cpp:914-931`, verified).
- **(b) wiring (safety-critical):** the core keeps counting failed token passes (Annex C Maximum_Failed_Token_Passes; DLL-166). The hand-written limit logic (`mac.cpp:563-583`, `a1f64cfc`, verified) is deleted, and the chart row E83 (caller) or PA4 (responder) runs instead. Drop the N9 CVB clear; keep Y:=0 as a book reading; add the Annex D #1 failure notice when a COMM_CHANGE is in flight (if W5 has not already added it). Count only the Annex C cycle (S62 to E50) after the W4 bench (J10 Deviation 3).
- **(c) sizing (after W6):** `kDropCarrierMs` is 20 ms (`byte_pump.h:129`; its comment calls the value a project choice). Book Table 6-2, S80: "the caller's transmitter is turned off (for Drop_Carrier_Duration) to force the responder to drop carrier lock and transition into State S2". 20 ms cannot do that, because the responder's carrier-loss timer runs for a whole contact. `pump_post_boot_wait_ms` (`byte_pump.cpp:895-910`) computes the PA6 boot wait, (Maximum_Failed_Token_Passes + 1) x (Carrier_Loss_Timer_Duration + Receive_Duration), which exists to make the responder reach S2. That is the S80 job. Plan: size Drop_Carrier_Duration and Reconnect_Wait_Duration with that formula, start the boot caller in S80 instead of waiting, and remove the separate PA6 wait. That turns two mechanisms into one book state and gives E84's re-hail a responder in S2. Annex C has a full mandatory entry for Drop_Carrier_Duration (J13). The row tables never load WT with Drop_Carrier_Duration: S80 lasts WT = Reconnect_Wait_Duration, so Drop_Carrier ≤ Reconnect_Wait. Today E80 and E83 load the S80 wait from `drop_carrier_duration` (`mac.cpp:359` and `573`, verified), which merges the two names; set two named values (equal is fine). E84 also allows a longer Hail_Wait for reconnections ("Implementations may consider alternative values for: Carrier_Only_Duration, Acquisition_Idle_Duration, Tail_Idle_Duration, Hail_Wait_Duration for reconnections"). After a token-pass-limit abort the caller stays silent for several seconds. DEVIATION_SWEEP b5 notes that S80 is bypassed when the E83 retune is a PHY change; check that. Whether less is left for PA8/G2 to cover is unverified and needs a bench. Half-duplex uses E83 and E84; E80 and E81 are the full-duplex pair (Table 6-7) and are not applicable.
- The old step 12 (PA8/G2, the about 6 s post-hop gap on tree `0b4f337b`) is a check after this step, not a step: run the reruns after W6 to W8 and reopen it only if the stall remains.
- Fix the wrong citations when the files are touched: `byte_pump.h:126-128` should say Table 6-2, not Table 6-3, and must not say the book names Drop_Carrier_Duration only in the S80 row or that it has no 6.2.4 entry (Annex C has a full mandatory entry). `byte_pump.cpp:903` says "Like Reconnect_Wait_Duration (Annex C)", but Reconnect_Wait_Duration has no Annex C entry (`ITEM3_DEVIATION_SWEEP_2026-11-29.md:22` already says "No Annex C entry").
- **Bench:** both boards, using the W2b (c) check as the pass/fail: a forced carrier drop that checks the responder reaches S2 and then reconnects. See R14: whether W8 leaves less for PA4 and PA8/G2 is unverified until that bench has run.
- **Duke book check:**
  1. PICS status: code implemented (`mac.cpp:563-583`); chart row implemented; the PICS numbers are in W2 (E83 to E85 DLL-101, E83 trigger DLL-166, E85 trigger DLL-151 mandatory, S80 DLL-172 mandatory, Reconnect_Wait_Duration has no row).
  2. Book forbids or does differently: Deviation 3 (Annex C counts only the S62 to E50 cycle, replace after W4); Drop_Carrier_Duration of 20 ms cannot force S2; the PA6 wait (J12, J13); the S80 wait loaded from `drop_carrier_duration` (`mac.cpp:359`, `573`).
  3. Implementation gaps: the token-pass CONFORMANCE row is restored after this step (W12); the missing DLL-194 notice, if not already added in W5.
  4. From scratch where the book gives guidance: Drop_Carrier_Duration of 20 ms against the book's S80 job, and the PA6 boot wait as a second mechanism for the same job (Duke's F1; advantage notable). Using the book approach removes a project wait and aligns reconnect with the book.
- **Sources:** scope note items 8 and 9; Duke report, finding 2, F1 and the PICS numbers; `project_rulings_2026-11-28_token_pass_limit.md`.

**W9. One Comm_Change_Lifetime abort: the PA1 chart rows (3.5).** *Labels: (a) hook, (b) core and adapter. Replaces phase 3.5 and the live `abortCommChange`.* **Not done. After W7 and W8.**
- The chart has the PA1 rows (`PA1_S80` for the caller, `PA1_S2` for the responder; generated hooks at `prox_comm_change_impl.cpp:168-223`, not wired). Book: §4.2.2.5.3 to §4.2.2.5.5 and §6.2.4.10 read as one abort on lifetime expiry, with the notify and PERSISTENCE false. Wire the lifetime expiry event through the seam (`mac.h:315-319` says PA1 is not sent through it today) for the caller to S80 (`PA1_S80`), then delete the core routine `abortCommChange` (`mac.cpp:516-525`, used at 533-535 and 623-628). Do not wire `PA1_S2`: that trigger has no book basis (§6.2.4.10.1 makes the lifetime the caller's activity); the responder recovers by E85 or PA4 (J5). Drop the CVB clear; keep Y:=0 as a book reading; keep the caller return to hail and S80. Once W7 lands, the S52 case is gone too. There must be no second abort path.
- Comm_Change_Lifetime is 211.0-B-6 §6.2.4.10, DLL-153 (mandatory). The value stays a count of 2 (`prox_config.h:27`), a project choice, below Maximum_Failed_Token_Passes (4); see "Project choices".
- **Duke book check:**
  1. PICS status: partial; the abort is live in `abortCommChange`, and the chart rows are generated but not wired.
  2. Book forbids or does differently: the project effects of PA1 beyond the book (J5).
  3. Implementation gaps: the event seam for PA1.
  4. From scratch where the book gives guidance: two implementations of the lifetime abort (Duke's F5). The live core routine is `abortCommChange` (`mac.cpp:516-525`). The generated PA1 hooks (`prox_comm_change_impl.cpp:168-223`) are not wired. Using one path, the generated, chart-checked one, deletes the core routine. Advantage moderate, mainly less code to review; the benefit is low until W7 lands.
- **Sources:** route plan phase 3.5; Duke report, F5 and plan-line effects; `mac.h:315-319`.

**W10. Route local retunes through COMM_CHANGE (G6).** *Label: adapter (AO_Radio). Replaces old 8.* **Not done.**
- SET_RADIO_CONFIG goes through the local COMM_CHANGE (E62 and E63). `apply_config_now` (`ao_radio.cpp:927-949`) bypasses COMM_CHANGE today. A saved boot preset that differs from the hail default goes against §6.2.4.15 and HC1. Book: §6.3.3.1.3, E62, E63. Needs a bench.
- **Duke book check:** 1. missing (planned); the plan line matches the book. 2. `apply_config_now` bypasses COMM_CHANGE. 3. the step itself. 4. none found.
- **Sources:** scope note item 4; Duke report, step 8 row.

**W11. Apply the receive and transmit gates in every MODE (R-45).** *Label: driver. Replaces old 10 (PC3).* **Deferred. Not started.**
- Phase 3.1 applies the gates only while MODE is active. R-45 records this as a link-layer deviation, not a project choice. Rule: 211.1-B-4 Table 3-2 (transmitter) and Table 3-3 (receiver). The half-duplex receiver is off in S11 to S14 per Table 6-4 (Receive "off") and §6.2.2.1(b) "(In half duplex, only the transmitter is powered on.)", not per Table 6-10 (Duke book check 2026-12-05). The station opens its receiver between hail frames there. The present behavior is not an option to keep.
- Direction (parked Option A, R-45): apply Tables 3-2 and 3-3 in every MODE, with a separate policy outside Prox-1 for the relay forward path and the bench tools (`AO_Radio_apply_config_now`, DEV_MODE `AO_Radio_restore_lora_rx`); close the boot window before the first `AO_Radio_set_controls` read; host tests for the gates and the relay path. Deferred until there is bench proof that the relay still forwards (a third board, or a relay bench step for the vehicle and station pair); bench together with W4.
- **Duke book check:** 1. missing (deferred). 2. MODE inactive and the connecting states keep the receiver and transmitter available (R-45). 3. the step itself. 4. none found.
- **Sources:** scope note item 7 (superseded note); `docs/PROBLEM_REPORTS.md` row R-45; Duke report, step 10 row.


**W13. Replace the Rocket Chip link-loss timers with the book path (J23, addendum A7).** *Label: driver (`ao_radio.cpp` and the link-health path). Replaces J23. After W5 and W8.* **Not done.**
- Item 3 is the driver rewrite (this plan, line 15 and heading line 218). This step is the J23 replacement inside item 3. It runs after E83, E84, E85 and S80 are live (W8) and the DLL-194 notice at E85 exists (W5).
- Book path: the carrier-loss timer, E85 on the responder, E83 to S80 to E84 on the caller, and Annex D #5, #6, #7 and #9 notices. Remove the overlapping link-loss behaviour in `handle_link_quality`, `rf_link_health` and Stage T. Keep pure link-quality publishing if it changes no radio state (`handle_link_quality` at `ao_radio.cpp:665-682` already publishes only, on the lines that were read). Drive any remaining app timers from the Annex D notices through the W5 queue.
- Needs a two-board bench. Safety-critical (`ao_radio.cpp`): this commit goes in a push of its own.
- **Duke book check:** 1. the book path is as in J23 (DLL-151, E85, E83 to E84, Annex D #5/#6/#7/#9). 2. the overlap is J23. 3. the DLL-194 notice must already exist (W5). 4. none found beyond J23.
- **Sources:** the user, room, 2026-12-05 4:23 PM; Duke book check 2026-12-05, call 3 and J23; plan addendum A7 (now settled).

**W12. Close-out: CONFORMANCE and the deviation record (3.6).** *Label: doc-only. Replaces phase 3.6; goes after the fixes pass bench and gates, and after W8 and W13.* **Not done. Row text is approved once Duke signs off (the user, 2026-12-05 4:23 PM).**
- Restore the token-pass row here, after W8, so Deviations 1 and 2 are already removed and Deviation 3 has the W4 bench result (see W2). Replace the "COMM_CHANGE echo" row (after W7). Write or update the rows for the C2, C3, C4, C6 and PC3 stand-ins (C3 cites §3.2.3.4.1 and §3.2.3.4.2; C4 says carrier loss is CARRIER_ACQUIRED false), a row for each deviation that stays, the responder-apply entry (W7, J4), the lifetime labels (W5), the project choices for the two lifetimes, the rows for the changes in W8, W9 and W13, and the settlement of addendum A7. No row says "accepted". Draft, bench and gates first, then Duke signs off on the wording, then the trigger commit (item 5).
- **Duke book check:** 1. pending (planned). 2. none found. 3. the rows above. 4. none found.

**Later items (not steps of this list)**
- **L1. D13 or the FSK switch: replace the interim PL-extension use.** Replaces J21. Book fields: B1.7.9 to B1.7.12 (Carrier Modulation, data rate, frequency). Driver and adapter. The rate-code-to-preset table is still a project mapping (J21).
- **L2. Option B for the ValidHeader write** (old 10d). Drop the ValidHeader write from the sampler; it closes the small gap Option A leaves but can leave `header_seen` latched, which feeds lock evidence. Needs Duke's review against 211.1-B-4 §3.2.3.3.2 before code. Duke book check: 1. not claimed (design not written). 2. none found yet. 3. none found. 4. none found.
- **L3. The receiver carrier hold design** (old 10c): see J19. Design and bench first; Duke checks the design.

##### Push order and dependencies

Keep this order for pushes and merges to main. A safety-critical commit goes in a push with no other firmware commit (checklist item 6b). A push has at most five firmware commits. A change under `src/starcom_adapt/`, `ao_radio`, `rfm95w` or `ao_telemetry` is a radio push: bench both boards, with a forced TX timeout (item 6a). Run `python scripts/ci/pre_push_gate.py --plan` on the branch before each handoff and put the planned split in the handoff.

1. **W1** (doc-only): chart alignment. First.
2. **W2** (doc-only): restore the missing CONFORMANCE rows other than the token-pass row. **Done, 2026-12-05.** Duke signed off (5:09 PM, rechecked 5:20 PM CT); the user approved. The token-pass row waits for W12.
3. **W2b script** (non-radio): the pass/fail checks in `scripts/radio_link_bench.py`. No firmware tree change. Before the W2b firmware push and before W3.
4. **W2b firmware** (driver, safety-critical, alone): the (d) false-lock log line and the (e) station debug hook, probably in `ao_radio`. Own push, two-board bench, ahead of W3. This is the first step that waits for the user to free the boards (Antigravity is using them now).
5. **W3** (driver, safety-critical, alone): forced-TX-timeout stall, before the W6 and W7 benches. Until the W2b (e) hook exists, the W3 bench covers the vehicle only.
6. **W4** (driver, safety-critical, alone): receiver off on the TRANSMIT edge, no stale carrier or lock. The J10 Deviation 3 replace waits for the W2b (d) bench. The RegIrqFlags clear on each RX entry and J16 were already on main (see W4).
7. **W5** (core, safety-critical): notification split with c9 and c10, including the DLL-194 notice at E85, then the first-tick fix. Two commits, so two pushes, unless the room merges them into one commit. Needed before W13.
8. **W6** (adapter, safety-critical, alone): keep the session across a hop. Keep PA7 through this step as the interim reboot cover. W6b follows. W8 (c) follows W6. Bench pass/fail is W2b (a).
9. **W6b** (adapter, safety-critical, alone): Synch_Timeout > 0 (J11) and remove PA7 (J14) in `byte_pump.cpp`. After W6, before W8. Own commit, own push, two-board bench. Bench pass/fail is W2b (a).
10. **W7 (a)** chart and hook (not safety-critical, radio push), then **W7 (b)** wiring (safety-critical, alone). The 20-hop bench uses the W2b (b) multi-hop sweep.
11. **W8 (a)** chart and hook, then **W8 (b)** and **(c)** (safety-critical, alone): E83, E84, E85 and S80 live, PA4 kept, Drop_Carrier sized, `macOnHailReceived` removed (J26). After W6 and W6b. Bench pass/fail is W2b (c); see R14.
12. **W13** (driver, safety-critical, alone): J23 link-loss timers. After W5 (DLL-194 at E85) and W8 (E83, E84, E85 and S80 live).
13. **W9 (a)** hook, then **W9 (b)** (safety-critical, alone): one PA1 abort. After W7 and W8.
14. **W10** (adapter, safety-critical, alone): local retunes through COMM_CHANGE. After W7.
15. **W11** (driver, deferred): gates in every MODE (R-45). Bench together with W4 when the relay bench exists.
16. **W12** (doc-only): close-out, including the token-pass CONFORMANCE row, after W8 and after the fixes pass the bench and the gates. Wording is approved once Duke signs off.

##### Mapping: old steps and phases to the new steps

| Old item | New step | What happened |
|---|---|---|
| 1 Radio state chart, core seam, settings layer | Done (`23756ad0`) | Open gaps go to W4 (AO_Radio host test, comment fix) and W7 (live switch). |
| 2 Remove dead persist and revert block | Done (`dfc6b995`) | The "C5 link-loss revert" wording is dropped, because the book covers link loss (E85, E83 to E84; Duke F4). |
| 2a Forced-TX-timeout stall | W3 | Kept, as a driver fix before the benches. Until the W2b (e) hook exists, the W3 bench covers the vehicle only. |
| (new) Bench tooling for `radio_link_bench.py` | W2b | New step, before W3. Adds the pass/fail checks that W3, W4, W6, W6b, W7 and W8 need. Two pushes: the script commit is a non-radio push; the firmware commit (the (d) false-lock log line and the (e) station debug hook, probably in `ao_radio`) is safety-critical, alone, with a two-board bench. First step that waits for the user to free the boards. |
| 3 Keep the session across a hop (G1) | W6 | Kept. Keep PA7 through W6 as the interim reboot cover. Cite E83, E85, S80 and §1.5.1.2, not §6.3.3.1.2. Bench pass/fail is W2b (a). |
| J11 Synch_Timeout > 0 and J14 remove PA7 (was inside W6) | W6b | Split out of W6: safety-critical, own commit, own push, two-board bench, after W6 and before W8. Bench pass/fail is W2b (a). |
| 4 COMM_CHANGE handshake (G5) | W7 | Changed: built as chart and hook rows (E63, E64, E68, E69), then wiring that deletes the echo, the gate and the S52 case. Planned replacement; no extra OK needed. |
| 5 Separate receive and transmit settings | Done (in 1) | None open. |
| 6 500 kHz errata fix | Done (in 1) | None open. |
| 7 Hail_Lifetime expiry bugs (c9, c10), notification slot | W5 | Changed: adds the radio-request field plus the Annex D queue, and the lifetime-zero relabel. |
| 8 Local retunes through COMM_CHANGE (G6) | W10 | Kept. |
| 9 First MAC tick (c12) | W5 | Merged into W5, fix is `last_now` = `now` at `macInit`. |
| 10 Gates in every MODE (R-45, PC3) | W11 | Kept, deferred. |
| 10a Receiver off on TRANSMIT edge | W4 | Moved up (before the chart work), because it changes what the bench can show. |
| 10b Stale carrier after our own transmit | W4 | Merged with 10a. |
| 10c Carrier hold | J19 and L3 | A deviation entry and a design item, not a step. |
| 10d Option B (ValidHeader) | L2 | Later item. |
| 11 Token pass limit (G8) | W8 (code), W12 (record) | Changed: the hand-written limit is replaced by the chart rows E83, E84, E85 and S80. PA4 stays live (not replaced by E85). The missing record is restored after W8, in W12. |
| 12 PA8 / G2 | Check after W8 | Dropped as a step, because W8 sizes the S80 wait to reach S2 and the PA6 wait goes. It is reopened only if the reruns still stall (unverified; needs a bench). |
| Phase 3.0 Design lock | Done | C-rows go to W2 and W12. |
| Phase 3.1 Radio top edge | Done | Gaps go to W4, W2, J15 to J19. |
| Phase 3.2 Register layer | Done | None open. |
| Phase 3.3 Radio state chart in AO_Radio | W1, W7, W8, W9 | Superseded. `AO_Radio` states are hand-written radio states; the book machine is the STARS chart. |
| Phase 3.4 Table 6-11 (E62 to E69) | Done through old 1; W7 | The live parts are in W7. |
| Phase 3.5 Comm_Change_Lifetime abort (PA1) | W9 | One abort path, the chart rows; `abortCommChange` is deleted. |
| Phase 3.6 Close-out | W2, W12 | Split: restore now (W2), write the rest after proof (W12). Row text is approved once Duke signs off (the user, 2026-12-05 4:23 PM). |
| Addendum A7 / J23 link-loss timers | W13 | Settled (the user, 2026-12-05 4:23 PM): done inside item 3, after W5 and W8. Item 3 is the driver rewrite. |

##### Deviations to justify

Each entry has three parts. (a) Why the book method does not work here. (b) The book mechanism that replaces it (section, table or PICS row) and what the replacement takes (chart, hook, driver or doc change). (c) Status from the Duke book check 2026-12-05, recorded as the plan's setting (the user, 3:48 PM): "to replace in step N" (no extra OK needed), "keep", "deferred, with the replacement named", or "not a deviation" (moved out below). A reason written here is a claim to check, not an approval of CONFORMANCE wording. Where a line was checked in the repo, the citation uses the verified line.

**Replace**

- **J1. COMM_CHANGE echo and echo gate** (the responder sends the COMM_CHANGE back; only the echo may run E68; the S52 project case; the lost-echo split R-37; CONFORMANCE "COMM_CHANGE echo (half duplex)").
  (a) The echo exists because the live receiver switch at E63 and E64 is not built (CONFORMANCE line 52). No other reason found; none stops the book method.
  (b) Book: Table 6-11 E63 and E64 (SET RECEIVER PARAMETERS from the CVB), E68 (any valid frame in S61 with Y=3 is the response; §6.2.4.8), E50, E41, E64 repeating inside Comm_Change_Lifetime. Takes: chart-and-hook commit plus wiring commit (W7).
  (c) To replace in W7.
- **J2. C1: E64 stages pending only; E63 and E68 do not fully apply.** (a) Not built yet. (b) Table 6-11 E63, E64, E68; hook and wiring (W7). (c) To replace in W7.
- **J3. E68 also clears the CVB** (not in the book row). (a) Not needed. (b) E68 as printed (SET TRANSMITTER PARAMETERS from the CVB, Y=0, PERSISTENCE false). The E64 guard (Y is 1 or 3) already stops a repeat once Y is 0 (Duke book check: the inference holds). Takes: hook change and table test (W7). (c) To replace in W7: drop the clear.
- **J5 (part). PA1 Comm Value Buffer clear, and the PA1_S2 responder trigger.** (a) The CVB clear is not needed: E64 needs Y=1 or 3, E62 reloads the CVB, and E84 reloads it with HAIL. The PA1_S2 trigger has no book basis: §6.2.4.10.1 makes the lifetime the caller's activity. The responder-side lifetime in the adapter ("the peer hop ends at its lifetime", `byte_pump.cpp:376`, verified) is a project timer that belongs with this part. (b) Drop the CVB clear (hook, W9). Responder recovery: E85 (from S60) or PA4 (from the token-pass limit). Cost: slower, up to the PA6 window, about 8.9 s. Takes: W9 (do not wire PA1_S2) and the adapter timer. (c) To replace in W9. The kept parts of PA1 are under **Keep** below. (Duke book check 2026-12-05.)
- **J10 Deviation 3** (E50 counted from S61 with no carrier). (a) The recorded reason, "can reach E83 sooner", describes the behaviour; it does not justify it. The likely cause is a false carrier lock right after our own transmit, which W4 fixes. (b) Annex C counts only the cycle S50, S56, S58, S62, E50, S51, S52, S50. Count only S62 to E50. Keep the deviation only if the bench after W4 shows a lost partner still exits through S61. Takes: counter change after the W4 bench (W8). (c) To replace after W4.
- **J10 N9 (part). Comm Value Buffer clear at the token-pass limit; missing failure notice.** (a) The clear is not needed: E84 already loads HAIL into the CVB, and at Y=0 E64 cannot run. When Y is not 0 at the limit, §4.2.2.5.5 needs the COMM_CHANGE failure notification (Annex D #1, DLL-186, mandatory). `onTokenPassLimit` (`mac.cpp:563-583`, verified) sends only `token_pass_limit`. (b) Drop the clear. Add the #1 notice (W5 or W8). Y:=0 stays, as a book reading, under **Keep**. (c) To replace in W5 and W8.
- **J11. PA5: a new COP-P session after a one-end reboot** (a PLCW whose N(R) is behind NN(R)). (a) The project's `synch_timeout = 0` (`byte_pump.cpp:549`, verified) turns the book recovery off (211.0-B-6 §7.2.3.1.3 NOTE: the timer "never expires"). DLL-193 is dead today. (b) Book replacement: Synch_Timeout > 0 (DLL-182, mandatory). An invalid PLCW then gives SE3, then SE4 "Notify vehicle controller" (Annex D #8, DLL-193, mandatory). With Resync_Local true (DLL-175, mandatory), SET V(R) follows (§7.2.3.2) and RE2 sets the far V(R). With Resync_Local false, the controller decides, and SE7 "Reset Request: Initialize" is the book's tool. Takes: a COP-P change, tied to W6 (see W6 order). (c) Deferred, with the replacement named. Do it with J14, with or right after W6.
- **J12. PA6: the post-boot wait before the caller's first hail** (`pump_post_boot_wait_ms`). (a) It does the job of S80: make the responder reach S2. (b) Table 6-2 S80 with Drop_Carrier_Duration (DLL-172, mandatory; Annex C has a full session-static entry) and E83, E84, sized with the same formula. Takes: W8 (c). (c) To replace in W8.
- **J13. Drop_Carrier_Duration is 20 ms** (`byte_pump.h:129`). (a) 20 ms cannot force the responder to S2. The comment at `byte_pump.h:126-128` (verified) says the book names the parameter only in the S80 row of Table 6-3 and has no 6.2.4 entry; that is wrong. Annex C has a full mandatory entry (used in full- and half-duplex data services, session static, "Used to force the responder to lose carrier lock and therefore transition to State S2"). DLL-172 is correct. The row tables never load WT with Drop_Carrier_Duration: S80 lasts WT = Reconnect_Wait_Duration (E83, E84), so Drop_Carrier ≤ Reconnect_Wait. (b) Size Drop_Carrier_Duration and Reconnect_Wait_Duration with the PA6 formula (W8 (c)). Use two named values (equal is fine). (c) To replace in W8. Fix the comment when the file is touched (citation fixes).
- **J14. PA7: a new COP-P session on every hail heard in S2.** (a) The conflict with reconnect is confirmed. Reconnect: "the FARM-P and FOP-P variables of the caller and responder are not reset" (§1.5.1.2). Table 6-2 S80 says the same, and E85 says "Utilize (do not reset)". E84 re-hails a responder that E85 or PA4 put in S2, so PA7 resets exactly the variables the book keeps. (b) A new session comes through S1, where SET INITIALIZE MODE triggers SE0/RE0 (§6.3.3.1.2). A reconnect comes through E85 or PA4. Reset only at session startup, and cover the reboot mismatch with SE3, SE4 and SET V(R) (J11). Takes: hook change, with J11. Until J11 is live, PA7 is the only reboot cover, so it stays through W6 (see W6 order). (c) To replace, with J11.
- **J16. C3: SYMBOL_INLOCK is set with carrier and never false** (X31). (a) No reason found. (b) 211.1-B-4 §3.2.3.4.1 ("notify … symbol synchronization has been acquired") and §3.2.3.4.2 ("false when the receiver is not in symbol lock"). Read RegModemStat bit 1 ("signal synchronized"), with ValidHeader as fallback (plan C3). The register bit is Semtech, not the book. Takes: driver (W4). (c) Replaced: in the code since `57ad1e18`; the TRANSMIT-edge drop is W4 (`bf1be5b2`). X31 text update pending Duke's sign-off.
- **J20 (Hail_Lifetime only). "Hail_Lifetime 0 means no abort".** (a) That reading is the opposite of the book's count wording (§6.2.4.14.2). The book defines zero as infinite only for PLCW_Repeat_Interval (§6.2.4.19.2). (b) Replace "0 = never abort" with a finite value (project choice, about 20 s; see "Project choices" below), then have the local controller hail again after the failure notice (Annex D #1, DLL-186). Takes: W5 (c9 and c10 first), then the value, and W1 to name the state after the abort (the book has no row; E36 only loops S36 to S11). (c) To replace in W5. W1 named the abort PA8, "Hail_Lifetime abort (§4.2.2.5.4, §6.2.4.14)", destination S1 (a project choice). After the c9 and c10 fixes, send the DLL-186 failure notice and set PERSISTENCE false (§4.2.2.5.5). The Comm_Change_Lifetime half is not a deviation (see below).
- **J21. Interim PL-extension field use** (rate or catalog index in Mode Select and Scrambler; CONFORMANCE line 61). (a) The LoRa presets do not match the book's rate set (1000 to 2048000 b/s). (b) B1.7.9 (Carrier Modulation), B1.7.10 and B1.7.11 (data rate, extended set by bit 2), B1.7.12 (frequency, extended channels by PL-EXT bit 1). Takes: driver and adapter (L1). A rate-code-to-preset table stays a project mapping. (c) To replace in L1 (D13 or the FSK switch).
- **J23. Rocket Chip link-loss timers** (`handle_link_quality`, `rf_link_health`, Stage T; plan addendum A7). (a) They overlap the MAC carrier-loss timer. Item 3 is the driver rewrite (this plan, line 15 and heading line 218: "Item 3: driver rewrite + QEP states on LoRa"), so the replacement is inside item 3, not later. `handle_link_quality` (`ao_radio.cpp:665-682`, verified) publishes link quality; those lines do not change radio state (every line of `ao_rf_manager.cpp` was not read). (b) Book path: the carrier-loss timer (DLL-151, mandatory) and E85 for the responder; E83, S80, E84 for the caller (DLL-166, optional); Annex D #5 (E50), #6 (E45/E50), #7 (E44) and #9 CARRIER_LOSS_TIMER UNDERFLOWS (DLL-194, mandatory). 6.3.1.3.1 NOTE: the vehicle controller is notified and decides. Gap: `macTickCarrierLoss` (`mac.cpp:348-378`, verified) sends no notice at E85 (or E80/E82), and `MacNotify` (`mac.h:75-98`, verified) has no carrier-loss value, so DLL-194 is not met. Add that notice in W5. Then, in W13, drive any remaining app timers from those Annex D notices through the W5 queue, and remove the overlapping link-loss behaviour in `handle_link_quality`, `rf_link_health` and Stage T. Keep pure link-quality publishing if it changes no radio state. (c) To replace in W13, after W5 (the DLL-194 notice at E85) and W8 (E83, E84, E85 and S80 live). Addendum A7 is settled: done inside item 3 (the user, 2026-12-05 4:23 PM).
- **J24. Token-pass Deviation 1: S80 is skipped by the adapter re-init** (Reconnect_Wait effectively 0). (a) The re-init is today's hop restart (W6). (b) Stop the re-init (W6) and size S80 (W8) so the book wait runs. Takes: W6 and W8. (c) To replace in W6 and W8. The token-pass CONFORMANCE row is restored after W8 (see W2).
- **J25. Token-pass Deviation 2: COP-P is reset on re-init, against E83 and E85 "Utilize (do not reset)".** (a) The same re-init is today's only COP-P reset. (b) Keep FARM-P and FOP-P across a hop (§1.5.1.2, Table 6-2 S80, Table 6-10 E83 and E85). Takes: W6. Cover a one-end reboot with J11, not with a hop reset. (c) To replace in W6.
- **J26. `macOnHailReceived`: a hail heard by an active half-duplex responder outside S2 moves it to S2** (`mac.cpp:914-931`, verified; the comment is at 917-922). (a) This is a project transition. In S60 or S61 the book reads that frame as E69. (b) Once W8 sizes S80, the responder reaches S2 by E85 or PA4 before E84's hail, so the project step is not needed. Takes: remove the project transition after W8. (c) To replace after W8.
- **J27. The Comm Value Buffer load inside the E63 hook.** (a) E63 as printed has no CVB load. (b) The book loads the CVB with the LOAD COMMUNICATIONS VALUE BUFFER directive (§6.3.3.1.4, DLL-89, mandatory). Takes: hook and directive path; see J9 for the Y==0 guard, which stays. (c) To replace (default), with J9.
- **J28. E38 is guarded with Y==0 in `mac.cpp:595`.** (a) No reason found that the book method does not work. The book has no Y condition on the event: "Y=0" sits in the resulting-state column (Table 6-10, line 4113). The chart already has no Y guard. (b) Remove the guard so the hand-coded path matches Table 6-10 E38 (lines 4112-4118) and the chart. Takes: W5, plus a host test. (c) To replace in W5.

**Keep**

- **J4. Responder apply time after E69.** (a) E69 only puts the values "into Comm Value Buffer". No row says when the responder applies them. Full-duplex E20 also says only "into Comm Value Buffer", so it is not a precedent for the apply time. (b) No book mechanism for the instant of apply. The tables do force the timing: the caller listens on the new settings after E63 and E64 and keeps its old transmitter until E68, so the responder transmits on the new settings from its first transmission after E69, and receives on the new settings from its next receive turn (the E43 switch). If the response is lost, the Comm_Change_Lifetime abort covers it. (c) Keep, with this reason (Duke book check 2026-12-05). A real book gap.
- **J5 (part). PA1: Y:=0, and the caller return to hail and S80.** (a) The book is silent on the state after the abort. (b) Y:=0 is a book reading, not an addition: §6.2.3.2(a) "Y=0: No COMM_CHANGE in progress", plus §4.2.2.5.4 "deemed failed and aborted". Label it that way. Reconfigure the caller to hail and go to S80: keep, reusing E83's action list. (c) Keep (Duke book check 2026-12-05). The dropped parts are under **Replace** above.
- **J6. PA2 and PA3: refuse a local COMM_CHANGE while a change is in progress** (Y not 0; S50, or S56 with Y=2). (a) No book row exists: E62 needs Y=0, and E63 has no Y≠0 branch. Annex D #2 does not fit (it covers MODE, DUPLEX, TRANSMIT and SS; Y is an operational variable). (b) Send the refusal as Annex D #1 "RESULT OF PERSISTENT ACTIVITY … success or failure" (DLL-186, mandatory), labelled as a refused start. READ STATUS (§6.3.3.1.8, DLL-93, optional) lets the controller check Y first. Takes: W5 queue. (c) Keep the refusal, delivered as Annex D #1 (Duke book check 2026-12-05).
- **J7. A local COMM_CHANGE pressed in S56 with Y=0 is held by the adapter.** (a) Book gap, verified: E62 sets Y=1 in any state other than S50; S56 is left only by E42 at Y=0 or E66 at Y=2; no row leaves S56 at Y=1. (b) No book mechanism found. (c) Keep (Duke book check 2026-12-05).
- **J8. PC1: the order of "no frames pending" rows in S50.** (a) The book gives no priority (Table 6-14 picks frames, not events). The Y guards already keep E39 (Y=0) and E65 (Y=2) apart, and the X guards keep E53 (X=1) and E55 (X=4) apart. Only the X family against the Y family needs an order. E53 loops back to S50, so "E53 and E55 before E39 and E65" is the only order in which E53's loop matters. Duke, after W1: this is a book reading where the book is silent, not a deviation, and it is the only order that lets the RNMD go out. The hand-coded path at `macOnNoFramesPending` (`mac.cpp:1088`) does not yet follow it; W5 makes it match the chart. W1 host test: `test_half_s50_e39_before_e53_e55`. (b) None found: a deterministic machine needs that order. (c) Keep, with this narrower wording (Duke book check 2026-12-05, and the W1 ruling the same day).
- **J9. PC2: E63 carries the guard Y == 0.** (a) E63 as printed has no Y guard and no CVB load. The project's E63 hook loads the CVB itself, so a second local COMM_CHANGE at Y=2 would change the target mid-change. That is the reason for the guard. The hook load itself is J27 (to replace with the DLL-89 directive). (b) Keep the guard together with J6. Label the hook's CVB load as a project action until J27 lands. (c) Keep, together with J6 (Duke book check 2026-12-05).
- **J10. PA4: the responder at the token pass limit.** (a) "Replace PA4 by E85" is wrong. E85 fires only from S60. A lost partner keeps the responder in the S50, S56, S58, S62, E50 cycle and never reaches S60, so the timer in those states has no book row. S80 is the caller's state. Without PA4 the responder never reaches S2 after a token-pass limit. (b) No responder row for the Annex C trigger. Keep PA4 live. Base the retune wording on full-duplex E82 ("Reconfigure responder's transceiver back to initial Hail settings"), a better precedent than E83. Takes: W8 keeps the PA4 chart row. (c) Keep PA4 (Duke book check 2026-12-05).
- **J10 N9 (part). Y:=0 at the token-pass limit.** (a) Same reading as J5. (b) §6.2.3.2(a). (c) Keep Y:=0 as a book reading (Duke book check 2026-12-05). The clear and the missing notice are under **Replace**.
- **J15. C2: CARRIER_ACQUIRED is read from LoRa RegModemStat bit 0, polled.** (a) 211.1-B-4 §3.2.3.3.2 sets only what the signal means, not how it is read. Polling is not a deviation. The weaker meaning (detection, not lock) is the LoRa limit. The chip has no DIO mapping for it in LoRa mode (plan C2). (b) None on LoRa. At the FSK switch: RegIrqFlags1 PreambleDetect on DIO4 (plan C2). Cite 211.1 PICS at the subclause level (2.1 Transmitter 3.2.2, 2.2 Receiver 3.2.3). (c) Keep (LoRa limit; Duke book check 2026-12-05).
- **J17. C4: carrier loss is a timeout** (LoRa stand-in). (a) The book has no separate carrier-loss signal: carrier loss is CARRIER_ACQUIRED false "when not in lock" (211.1-B-4 §3.2.3.3.2), which arms CARRIER_LOSS_TIMER (§6.3.1.3.2). LoRa has no RF between packets, so the timeout stands in for "not in lock". It is the same stand-in as J19. (b) None on LoRa. (c) Keep (LoRa limit; Duke book check 2026-12-05). Cross-ref J19.
- **J18. C6: the Table 3-2 carrier-only state is not supported on LoRa.** (a) LoRa has no unmodulated carrier. Book: 211.1-B-4 Table 3-2 "on, radiated output is carrier only"; Carrier_Only_Duration is DLL-152, mandatory. (b) The Table 3-2 carrier-only state at the FSK switch. Takes: driver (L1). (c) Keep (LoRa limit; Duke book check 2026-12-05).
- **J19. The 10 ms receiver carrier hold, which reuses Tail_Idle_Duration.** (a) The book has no hold parameter. Tail_Idle_Duration (§6.2.4.5) is the sender's radiated idle. The book keeps carrier lock across frames by having the sender keep radiating: Table 6-14 loads IDLE when nothing is pending, and §6.3.2.2 says the FIFO keeps "the output bitstream synchronous". LoRa packets cannot do that, so a named hold is the stand-in for CARRIER_ACQUIRED false, the same stand-in as J17. (b) No book parameter. A named project constant is the right form. At FSK, check whether continuous idle is possible (chip ability not verified). Takes: design and bench (L3). A hold that is too short turns E44 or E45 into E48 or E50. (c) Keep (no book parameter; Duke book check 2026-12-05). Cross-ref J17.

**Not a deviation** (moved out of the keep/replace list)

- **J22 (old). HC1: one Hailing_Channel and Hailing_Data_Rate setting, equal to the boot default.** This is conforming. §6.2.4.15: "The default configuration of the Physical Layer parameters … defines the hailing channel." 211.1-B-4 §3.3.2.3.1 NOTE: enterprise-specific hailing channel frequencies can be defined in the default configuration. The project uses one carrier frequency, so §3.3.2.3.2 applies: "hailing channel shall be the same as the working channel." Annex C gives each as one MIB value; HC1 sets it. The 902-928 MHz band against the book's 435-450 / 390-405 MHz rows (211.1 PICS 3.1) is a separate, permanent band deviation, not HC1. (Duke book check 2026-12-05.)
- **Old J20 (Comm_Change_Lifetime half). "Comm_Change_Lifetime 0 means no repeat".** This is a book reading of §6.2.4.10.2 ("maximum number of times this activity is to be repeated"): 0 repeats = one send. Relabel the comment in W5 to say so. It is not a deviation. (Duke book check 2026-12-05.)

**Project choices** (Duke's reasoning, not book text; Duke, 2026-12-05 3:57 PM)

The book allows both lifetimes to be "a duration or a maximum number of times this activity is to be repeated" (§6.2.4.10.2, §6.2.4.14.2, and the 4.2.2.4 NOTE). Both are mandatory and session static in Annex C (PICS DLL-153 and DLL-157, mandatory). The book gives no default and no range.
- **Comm_Change_Lifetime stays a count of 2** (3 sends; `prox_config.h:27`). Each repeat costs one caller contact cycle (about 1.8 s by the `prox_config.h` reasoning), so the worst-case abort is about 5.4 s. A project choice, not book text: keep it below Maximum_Failed_Token_Passes, which is 4 (`byte_pump.h:135`). `halfExpiredMiss` increments `token_fail_n` at `mac.cpp:532` (verified; S61 and S62 misses share this, including a failed COMM_CHANGE cycle), so with 2 repeats the abort and its mandatory #1 notice come on the 3rd miss, before E83 or PA4 on the 4th. Make this a `static_assert`. It stays session static (not changed by a hop).
- **Hail_Lifetime is a duration of about 20 s**, about twice the time a lost responder takes to reach S2 (the PA6 window: (Maximum_Failed_Token_Passes + 1) × (Carrier_Loss_Timer_Duration + Receive_Duration) = 5 × (1453 + 318) ms ≈ 8.9 s; those are the ruling PA6 numbers, not re-derived). Set it after the W5 c9 and c10 fixes. After the failure notice, the local controller hails again, so "hail until heard" stays at the controller and the mandatory #1 notice is real. W1 named the abort PA8, destination S1 (a project choice).

##### Rule check (2026-12-05)

Checked against `docs/agents/SESSION_CHECKLIST.md` items 4, 4c, 5, 6, 6a and 6b, `standards/HW_GATE_DISCIPLINE.md`, `standards/SAFETY_CRITICAL_FILES.md`, `docs/agents/PROTECTED_FILES.md`, the STARS route plan and decision B, the rule to bench the previous push before calling a fault pre-existing, and the rule against a role-to-board default in code. Pushed work is from `docs/debugging/ITEM3_PUSH_SERIES_RECORD_2026-12-03_to_2026-12-05.md`.

- **R1. The plan-edit rule was approved (the user, 2026-12-05 4:23 PM) and is applied in this pass.** `docs/agents/PROTECTED_FILES.md` now says: `- `docs/plans/*` - Plans. Active plans may be edited. Completed plans are historical logs.` The line was moved out of the Historical (frozen) list so the heading does not contradict it. The `SESSION_CHECKLIST.md` trigger-map row for `docs/plans/*.md` now says: "Active plans may be edited in place (no addendum files). Completed plans are historical logs: typo fixes only." That row was moved to Mixed-mode docs so it is not under "historical-record, typo-correction only".
- **R2. A pushed record cites a CONFORMANCE row that is not on main.** `a1f64cfc` (pushed 2026-12-04 23:20) landed without its CONFORMANCE change, while CHANGELOG `2026-11-27-010` and the old step 11 cite the row. This breaks the item 7 principle that the diff and the doc are consistent in git history. Fix: W2 now, and the token-pass row in W12, with Duke's sign-off on the wording (the user, 2026-12-05 4:23 PM).
- **R3. A pushed commit message carries a bench result written by hand.** `23756ad0` has a "Bench: Buzz 2026-11-30 ... 12/12" paragraph. Checklist item 4 says not to write a bench result into a commit message by hand. The commit is on the remote, so do not rewrite it (item 4c). The gate PASS note for that tip is 2026-12-05 11:45.
- **R4. A pushed commit names a problem report that does not exist.** `a27273fd` (subject labels R-40) has no R-40 row in `docs/PROBLEM_REPORTS.md` on main. Add the row or note the label, doc-only.
- **R5. Push shape.** `mac.cpp`, `byte_pump.*`, `rfm95w.*`, `ao_radio.*` and `ao_telemetry.cpp` are safety-critical: W3, W4, W5 (two commits), W6, W6b, W7(b), W8(b) and (c), W9, W10 and W13 each go as one commit in a push of their own (item 6b). The chart and hook commits (W7(a), W8(a), W9(a)) are not safety-critical and may share a push (up to five firmware commits), but they are a radio push (two-board bench). The W2b script commit is a non-radio push, with no firmware tree change. The W2b firmware commit (the (d) false-lock log line and the (e) station debug hook, probably in `ao_radio`) is safety-critical: it goes alone in its own push, with a two-board bench, ahead of W3, and is the first step that waits for the user to free the boards. See "Push order and dependencies". Run `python scripts/ci/pre_push_gate.py --plan` on the branch before each handoff and put the planned split in the handoff.
- **R6. Doc edits wait for proof.** CONFORMANCE row text in W2 and W12 is approved once Duke signs off on it (the user, 2026-12-05 4:23 PM), after the fix is benched and the gates clear, then the trigger commit (item 5). The PROTECTED_FILES and checklist wording was approved and is applied in this pass (the user, 4:23 PM). W2 restores the other missing rows now; the token-pass row waits until after W8 (W12).
- **R7. Every radio step benches both boards.** W3 to W11 and W13 change `[radio]` paths: two-board bench with a forced TX timeout (item 6a). Item 6a still says the round-trip script is "Not built yet", but `scripts/radio_link_bench.py` now writes `radio-link: 12/12 PASS` notes. That item text looks stale; the checklist is protected, so this is only a note.
- **R8. Surfaced bugs ride with the fix that surfaced them.** The notification split rides with the c9 fix (W5, `HW_GATE_DISCIPLINE.md` Rule 7).
- **R9. Verified is not closed.** R-38 and R-44 stay "verified" until the audit-suite regression runs (`HW_GATE_DISCIPLINE.md` Rule 6).
- **R10. Pre-existing claims.** The R-44 hop fault was checked against the previous push's image (`86ab084c`, diag5, 6 of 6 PASS) before it was called new in 3.1. That follows the rule. The forced-TX-timeout stall (W3) is not yet checked that way; do so before calling it pre-existing.
- **R11. Role-to-board default in code (not an item 3 change).** `CMakeLists.txt` lines 261 to 267 still default `PICO_BOARD` to `adafruit_fruit_jam` when `ROCKETCHIP_JOB_STATION=1`. The user's rule (2026-12-04 2:51 PM) forbids this. On the follow-up list, not in item 3; listed so it is not lost.
- **R12. STARS route.** Every chart change goes through `ProxHalfDuplex.plantuml`, `regenerate.py` and the hook bodies under `src/starcom_adapt/prox/`. Never edit the codegen, its template, STARS, its patches or `prox_gen/` by hand. The book words stay beside the hook code as tags. W1, W7, W8 and W9 follow this.
- **R13. A deviation label is not an exception** (the user, 2026-12-05 3:34 PM and 3:38 PM). Every project-only item has an entry with the three parts. The default is to replace it with the book's own mechanism, and that replacement needs no extra OK (settled 2026-12-05, 3:32 PM and 3:38 PM). The keep, replace and "not a deviation" statuses in this section are the plan's settings from the Duke book check 2026-12-05 (the user, 3:48 PM). Existing CONFORMANCE rows that say "Stated deviation" do not count as a justification (J21 is one case). CONFORMANCE row text in W2 and W12 is approved once Duke signs off on it (the user, 2026-12-05 4:23 PM).
- **R14. The old step 12 and the Drop_Carrier change depend on a bench that has not run.** Whether W8 leaves less for PA4 and PA8/G2 is unverified. The pass/fail for that bench is the W2b (c) forced carrier drop (responder reaches S2, then reconnects).
- **R15. Starcom pre-commit hook (proposal only; do not edit `scripts/hooks/pre-commit` or `starcom/docs/TESTING.md` until the user says yes).** A later Starcom hook should run the standalone Starcom ctest when staged paths are under `starcom/` (`TESTING.md` lines 46–50 already describe this as later). On this PC, a default Clang MSVC-target configure does not make `-Wl,--wrap=malloc` take effect: lld-link supports `-wrap` only in MinGW mode, and the MSVC runtime imports `malloc` from a DLL. The proven route is MinGW g++ (g++ 15.2.0 on this PC: clean about 5.55 s, incremental about 1.82 s, 2026-12-05 about 4:59 PM America/Chicago). Pin MinGW g++ in the hook and in `starcom/docs/TESTING.md`. Clang with `--target=x86_64-w64-mingw32` is untested.

##### Open questions

For the user:
- None open in this section. The PROTECTED_FILES and checklist wording was approved and is applied in this pass (the user, 2026-12-05 4:23 PM). CONFORMANCE row text in W2 and W12 is approved once Duke signs off on it (the user, 4:23 PM). Addendum A7 is settled: the link-loss timer replacement is inside item 3 (W13). The order of W3 to W5 is a room call.

For Duke:
- W2 CONFORMANCE row text: signed off 2026-12-05 5:09 PM, rechecked 5:20 PM CT, no further changes; the user approved, and the rows are applied. Sign off on the token-pass CONFORMANCE row in W12 (the user, 2026-12-05 4:23 PM: approved once Duke signs off), after the fix is benched and the gates clear.
- W1: confirm that the chart splits the six two-source rows, so the count is 53, and name the state after a Hail_Lifetime abort (the book has no row).
- Option B against 211.1-B-4 §3.2.3.3.2 (L2) and whether continuous idle is possible at FSK (L3).
- A second reader for his 2026-12-05 reports before any commit that uses them.

##### Citation fixes to make when the file is next touched (do not edit code in this pass)

Hamilton read each line on `ba5a816d` on 2026-12-05. The line numbers below were checked again against the repo for the plan-rewrite book check.
- `src/starcom_adapt/byte_pump.h:126-128` (verified) says the book names Drop_Carrier_Duration only in the S80 Reconnect row of Table 6-3 and has no 6.2.4 entry. It should say Table 6-2, and Annex C has a full mandatory entry for Drop_Carrier_Duration (W8, J13).
- `src/starcom_adapt/byte_pump.cpp:903` says "Like Reconnect_Wait_Duration (Annex C)"; Reconnect_Wait_Duration has no Annex C entry. `docs/plans/ITEM3_DEVIATION_SWEEP_2026-11-29.md:22` already says "No Annex C entry", so the code comment is the one that is wrong (W8). The same wrong phrase must not appear in the PA6 CONFORMANCE row.
- `src/active_objects/ao_radio.cpp:170` said "211.0 table 6-12 send then receive"; it should say Table 6-10. Fixed in W4 (`bf1be5b2`, now line 173).
- `src/starcom_adapt/byte_pump.cpp:125` cites §6.2.4.14.2 for the Hail_Lifetime zero; "0 = never abort" is a project convention, not book text (W5, J20).
- `starcom/src/ccsds/mac.cpp:359` and `573` (verified; E80 and E83) load the S80 wait from `drop_carrier_duration`. The book loads Reconnect_Wait_Duration. Set two named values in W8 (equal is fine).

### Item 4: byte_pump split (own sitting, after 3.4 at least)

| Phase | What | Files touched | Tests / verification | Bench | Push grouping | Gates |
|---|---|---|---|---|---|---|
| **4.0** Sublayer map | Table of every function/struct in `byte_pump.cpp/.h` -> Frame / MAC / Data Services / I/O; mark C&S (211.2) pieces that must sit below Frame; list session-level settings (RX window etc.) | doc only | Duke D-SPLIT | None | doc push | None; **can start now** |
| **4.1** I/O + C&S edge | Move bearer-facing code (FIFO fill/drain, ASM/CRC placement) behind the item-3.1 interface. Pure move, no behavior change | `src/starcom_adapt/` new files | Existing `test_starcom_byte_pump.cpp` and `test_starcom_comm_change.cpp` pass unchanged (this is the "no behavior change" proof); golden on-air byte stream compare before/after | **Yes** (every split push; bench key will show the same firmware behavior) | Push F | Duke D-SPLIT |
| **4.2** Frame sublayer | Extract frame build/parse | same | same + byte-stream golden | Yes | Push G | Duke D-SPLIT |
| **4.3** MAC adapter | Extract `flight_mac_mib`, `pump_tick`, MAC timers; remove LoRa numbers (the 10 ms timers at l.27-29 stay as LoRa values supplied by a config object, not shared code; T1-C1 later swaps the values). Hand-written, same as item 3. | same + `starcom_adapt` | host tests; FSK-stub test (T1-A deciding test): same MAC code runs against a stub bearer with different numbers | Yes | Push H | Duke D-SPLIT |
| **4.4** Data Services boundary | Keep `SpaceSeqLane` (seq_nav, seq_cmd) and `extract_ccsds_seq` behind a Data Services interface; do **not** do T1-F (Space Packet object) here | same | host tests; if option (b) is picked, also the 876.0-B-1 §4.7.2 / §4.7.2.3 / §4.7.2.4 generator tests and a 133.0-B-2 pack/unpack check | Yes | Push I | (d) and Duke D-EDS only if Nathan picks an EDS path (section 6.1). Default in this draft: hand-written, option (a) |
| **4.5** Session-fixed settings | Settings that the book fixes per session (RX window etc.) are read once at session start; mid-session changes only through COMM_CHANGE at S50 | `byte_pump.cpp`, `ao_radio.cpp` | `test_radio_rx_window.cpp` extended; host test: mid-session set does not apply until next session | Yes | Push J | Duke D-SPLIT |
| **4.6** Close-out | FSK stub test, CHANGELOG, plan T1-A marked done, whiteboard/CONFORMANCE. Then the plan's §5.1 checkpoint run (needs Nathan's go and layout briefing) | docs, test | §5.1 script rerun vs LoRa baseline: no regression beyond run-to-run spread | the §5.1 run | doc push | Nathan's go |

Item 4 push count: about 5 firmware pushes (F-J) + 2 doc pushes. (Inference.) Behavior must stay the same in 4.1-4.4; if a bench step differs, that is a bug in the move.

### Proposed overall order

3.0 (docs) -> 3.4 first firmware, in parallel with 3.0 review -> 3.1 -> 3.2a-c -> 3.3 -> 3.5 -> 3.2d (after b) -> 3.6 -> 4.0 -> 4.1 -> 4.2 -> 4.3 -> 4.4 -> 4.5 -> 4.6.

Research (b), (c) and (d) can run in parallel from now. (a) is closed.

Why 3.4 first: it needs no research, it removes the known flake, and item 4 must not move buggy behavior. Why 3.1 before 3.2/3.3: the top edge is the boundary the other two sit on.

## 9. Firmware hooks: dev-build gated or not

| Hook | Where | Gate |
|---|---|---|
| Force-TX-timeout (`force_tx_timeout`) | `rfm95w.h/.cpp` | `ROCKETCHIP_DEV_MODE` (exists, 4 gated spots in `ao_radio.cpp`) |
| `radio_tx_force.h` | `src/active_objects/` | dev (exists) |
| New: read-back failure injection for 3.2 | driver | **Proposed: dev-build gated**, host-only fake SPI covers most |
| New: CARRIER_ACQUIRED / SYMBOL_INLOCK counters (plan §5.1 COP-P sync, ASM misses) | driver / byte_pump | **Not gated** (plan T1-0: counters appear in §5.1 script output; they are read-only and cheap) |
| New: state-change log lines from the chart (needed by bench logs) | `ao_radio.cpp` | **Not gated** (bench script parses logs; same as the R-37 log lines) |
| New: hop-refusal log (existing `NAV_PRESET COMM_CHANGE refused`) | `cli_actions.cpp` l.160 | Stays; should disappear in practice after 3.4 |
| LNA lowest-step near-edge test mode (plan §5.1, optional) | driver | Dev-gated if ever built |

## 10. Later-list items that fold in

| Item | Folds into |
|---|---|
| `radio_link_bench.py` retry-on-refusal | Not needed after 3.4 (refusal removed); keep as a small fix only if the bench still sees refusals. Today it treats refusal as a hard failure, no retry (`scripts/radio_link_bench.py` ~l.1213-1232) |
| `split_push.py` orders by date, not topology | Fix before the item 3/4 pushes (about 11 pushes planned); I built a topology-correct plan by hand last time. Script change goes under the push-gate scripts |
| Stale test comments citing `134db12d` (`test/test_starcom_comm_change.cpp` ~l.963, 1104) | Left on purpose this session as historical bench data; revisit in 3.4 when that file is touched |
| Whiteboard line 120 says the `radio_link_bench.py` rewrite is "staged on main and not committed yet" | Stale (1cca9e46 landed). Correct it in 3.6 (protected file; needs approval) |
| Debug HW line always prints `20dBm` (`rc_os_commands.cpp` ~l.813) | 3.2d |
| Power SET reject codes on hardware | After 3.2; still needs Nathan's route pick |
| COP-P open checks (PLCW repeat, SYNCH_TIMER = 0, command resend, "lock" never stale) | Host tests in 3.5; the "lock" rename is outside 3/4 unless Nathan adds it |
| Plan addendum A7: RC link-loss timers overlap the MAC carrier-loss timer | Settled 2026-12-05 4:23 PM (the user): done inside item 3. Item 3 is the driver rewrite (section 1 and heading "Item 3: driver rewrite + QEP states on LoRa"). Replacement is step W13, after E83/E84/E85 and S80 are live and the DLL-194 notice at E85 exists. |
| Plan addendum A5 / R-38 variable-length SPDU header | Changes bytes on air. Not in 3/4; FSK planning |
| QP 8.1.3 -> 8.1.5 re-vendor ("Anytime, not during a bench run") | Separate; do not mix with 3/4 pushes (it changes the firmware tree) |
| Whiteboard "Needs rework" row: `tick_symmetric_revert` dead code | 3.3 |

## 11. Risks

- **Bench flakiness:** two flaky bench failures this session (push 1 hop refusal, push 5 no echo). Inference: the refusal is the S56 rule; the no-echo is unexplained. Expect more reruns; 3.4 removes the first cause.
- **Same-firmware-tree rule:** every firmware commit changes the tree id and forces a re-bench and Buzz re-flash. Plan for about 10-11 flash sessions (inference). Batch commits to the 5-per-push limit where the gate allows.
- **LDRO change (3.2b)** must hit both ends; a half-flashed pair will not talk. Flash both roles per push (the gate already enforces this).
- **Item 4 "no behavior change"** is easy to claim and hard to prove; the byte-stream golden compare is the proof, so build it first (in 4.0).
- **EdsLib, if it ever flies:** recursion, unbounded loops, function pointers and analyzer hits in the pack/unpack core are not style-only (section 6.1). Option (b) may avoid flying the runtime. That is inference, not verified.

## 12. What I did not check

- Apart from the 211.0-B-6 text that I read for the chart, I did not open the CCSDS books. Book clause numbers come from Duke (re-checked), via the room. Row X31 (~line 616 of `starcom/docs/CONFORMANCE.md`) and Buzz bench parked rows P08/P09 are Duke's, from the D-STATES review. I did not re-open those files in this pass. I did read the repo copy of 211.0-B-6 (`starcom/standards/ccsds/CCSDS-211.0-B-6-EC1.pdf`, as `pdftotext -layout` text) for the chart: Tables 6-10, 6-11, 6-12, Tables 6-2 and 6-4 (state names), §4.2.2.5 and §6.2.4.10 (lines cited in `book_tables.md`).
- STARS and the EdsLib pack/unpack core were built and checked on the box (sections 3.F and 6.1). I did not flash a board for this draft. I did not file a STARS upstream issue.
- No bench was run for this draft. Phase estimates (push counts, commit counts) are inference.
- Files read for the code facts: `docs/plans/FSK_PIVOT_PLAN_2026-10-08.md` (sections 0-9.3), addendum 2026-11-25, `AGENT_WHITEBOARD.md` (AO/QEP, refactor inputs, needs-rework, COP-P, small fixes), `docs/decisions/QP_C_VS_QP_CPP_2026-09-07.md`, `standards/AO_COMMANDMENTS.md` (head), `standards/CODING_STANDARDS.md` (Adopted Code, Auto-Generated Code), `src/drivers/rfm95w.h/.cpp` (structure, grep), `src/starcom_adapt/byte_pump.cpp/.h` (l.905-945 and grep), `src/active_objects/ao_radio.cpp` (structure), `starcom/docs/CONFORMANCE.md` (grep), `docs/PROBLEM_REPORTS.md` (R-37/R-38 rows).

## 13. Open questions only Nathan can answer

These three are not locked. Duke's chart items N1 to N3 are answered (chart addendum below). Everything else in section 3 is locked.

1. **Open values.** (a) The Comm_Change_Lifetime value, as a duration or a maximum repeat count (§6.2.4.10.2). (b) The hailing channel and hailing rate values. The names "hailing channel" and "hailing rate" are locked (use them in code and in CONFORMANCE). 3.5 needs both values. Who picks them?
2. **Data Services in item 4:** (a) keep them hand-written and decide EDS later, or (b) use EDS only as a generator source for C headers and XTCE, with our own fixed-size pack/unpack checked against 133.0-B-2 and the own generator tested against 876.0-B-1 §4.7.2, §4.7.2.3 and §4.7.2.4? Option (b) is inference until a trial shows the EdsLib runtime need not fly.
3. **Addendum A7 (settled 2026-12-05 4:23 PM, the user):** the RC link-loss timers (`handle_link_quality`, `rf_link_health`, Stage T) are replaced inside item 3, because item 3 is the driver rewrite. The work is step W13 in the updated 3.3 list, after E83, E84, E85 and S80 are live and the DLL-194 notice at E85 exists. Book path: the carrier-loss timer, E85 on the responder, E83 to S80 to E84 on the caller, and Annex D #5, #6, #7 and #9. Overlapping link-loss behaviour is removed; pure link-quality publishing stays if it changes no radio state. PA1 (3.A, C5) fires on Comm_Change_Lifetime expiry, not on a link-loss timer.

Other decisions (CONFORMANCE and whiteboard edits, 3.2a-c batching, whether 3.2d waits on research b) are not part of this design lock. They can stay on the later list.

---

## Addendum (Duke, room 2026-11-28, America/Chicago): hailing names

Fall-back on link loss maps to the Prox-1 hailing channel: 211.1-B-4 §3.3.2.3 (default hailing channel, enterprise-set), 211.0-B-6 §6.2.4.15 (default configuration lets radios talk before session setup) and §6.2.4.16 (Hailing_Data_Rate). Name it "hailing channel" and "hailing rate" in the code and in CONFORMANCE. Only the timeout trigger that reverts to them is a project addition. Question 1 is the values.

## Addendum (Duke, room 2026-11-28, America/Chicago): item 4 option (b) sources

876.0-B-1 §1.1 is a format and a toolchain. It does not define an onboard engine. 870.0-G-1 §4.4.4 and p.5-3 say a toolchain can generate C header files or interface declarations. 870.0-G-1 is Green (guidance, not binding). The EdsLib runtime is one implementation, not a CCSDS requirement. Own generated fixed-size pack/unpack checked against 133.0-B-2 stays in the EDS family. An own generator must be tested against 876.0-B-1 §4.7.2, §4.7.2.3 and §4.7.2.4.

## Addendum (Duke, room 2026-11-28, America/Chicago): UML vs QEP action order

876.0-B-1 §4.6.2.7 uses UML order: exit, then transition action, then entry. QEP runs the transition action before the exit actions. Locked rule: no order-dependent work in transition actions. Put that work in entry or exit actions so both orders give the same result.

## Addendum (Duke, D-STATES review, 2026-11-28, America/Chicago)

Duke reviewed the item 3 design lock. Sections 3.B, 3.C and 3.D passed. D-STATES on this draft is **cleared pending these edits**. Findings applied in this file:

1. Phase 3.4 covers all of 211.0-B-6 Table 6-11, E62–E69, not only E62 and E64–E67. E63: local COMM_CHANGE in S50 applies receiver settings at once, no buffer. The book wording stands. Step 1 only stages a pending RX set at E63/E64 (deviation pending step 4). The caller's live RX switch at E63/E64 moves to step 4 with G5. E68: transmitter settings leave the Communication Value Buffer only after a valid frame is received on the new settings (S61→S60, Y=0). E68 is the book's own confirmation step. E69: remote COMM_CHANGE in S60 or S61. Revert-on-timeout (C5) is a PROJECT ADDITION layered on top of E68, not the only confirmation.
2. C2: CARRIER_ACQUIRED = LoRa RegModemStat (0x18) bit 0 'signal detected' (polled over SPI; no DIO mapping in LoRa mode; FSK equivalent RegIrqFlags1 bit 1 PreambleDetect, routable to DIO4 via MapPreambleDetect in RegDioMapping2). C3: SYMBOL_INLOCK_STATUS = RegModemStat bit 1 'signal synchronized' (row X31, 211.1-B-4 §3.2.3.4.1), ValidHeader as fallback. Carrier comes before symbol lock (211.1-B-4 §3.2). This corrects addendum A1. Today `byte_pump.cpp` never reads bit 1 and sets SYMBOL_INLOCK with carrier, never false (X31). Stability of these bits is unmeasured (Buzz bench parked rows P08/P09). Phase 3.1 reads RegModemStat bits 0 and 1 on the radio tick, plus ValidHeader / RxDone.
3. Chart states are the book states (S50, S56, S58, S60–S62 and the rest from Tables 6-10, 6-11 and 6-12). The Oct 21 names (rx, tx, applying-with-revert-watch) may only label groups of book states, or must be marked PROJECT ADDITION. They are not standing states.
4. Revert to the hailing channel and rate, and a project link-loss timer as that trigger, are not added as a second timer set. Addendum A7 is settled: the book path in W13 replaces the overlapping RC link-loss timers inside item 3.

The D-STATES gate before 3.3, 3.4 and 3.5 code still applies: Duke reviews the PlantUML chart against these rules.

## Addendum (Duke, chart review, 2026-11-28, America/Chicago): chart rulings

Duke reviewed `docs/plans/prox_half_duplex/`. The transcription passes. His rulings, as applied to the chart (full table with old ids in `book_tables.md`):

1. Undashed lines are comments (Hail Radiated, COMM_CHANGE Sent, back-up action for missed token, Transmission of RNMD complete). Sending COMM_CHANGE is S56's job in Table 6-4, not an E66 action.
2. E36: "Set" is stray. The action is to load the HAIL directives into the Comm Value Buffer, as in E31 and E84.
3. A Y or X value in a result cell is an assignment. E38 is the exception: Y is left unchanged and the cell is a recorded book ambiguity.
4. E62 means not S50 AND Y==0. S56 with Y=0 is buffered, so today's firmware refusal is the deviation (C1). PA2 is added (C8).
5. E64 is a guarded entry action on S50 (Y is 1 or 3). The synthetic ENTER_S50 event is dropped.
6. E54 is a numbering gap in the book. No row is added.
7. Carrier Lock is CARRIER_ACQUIRED (§6.5.2, Table 6-4 S62). The note is kept.
8. Tail_Duration is a typo for Tail_Idle_Duration (§6.2.4.5). Carrier_Duration_Only is a typo for Carrier_Only_Duration (§6.2.4.3). The printed text is kept, with a note.
9. VALID_FRAME for E37 is an implementation choice, the Hail_Response setting. It is not a deviation.
10. (a) Self-transitions are internal. (b) PC1 sets the S50 guard order to E53/E55, then E65, then E39 (C9).
11. PA1 is redrawn on Comm_Change_Lifetime expiry (§6.2.4.10), with the book effects from §4.2.2.5.3 to §4.2.2.5.5 (abort, notify, PERSISTENCE:=false). The timer lines on S61 and S62 are removed because they competed with E50. The source and destination states are a project choice. The Comm_Change_Lifetime value is an open Nathan value.

Answers from Duke to the items raised while applying the rulings (2026-11-28, America/Chicago), folded into the chart, `book_tables.md`, the generator and this file:
- **N1.** The undashed "WT = ..." lines in E84, E59 and E60 are actions, in the actions column, matching E83's dashed WT load. E59 and E60 "Carrier_Duration_Only" is the ruling-8 typo for Carrier_Only_Duration (§6.2.4.3).
- **N2.** PA1 adds Y:=0 and clears the Comm Value Buffer, labeled as part of the project addition (the book is silent; §4.2.2.5.4 to §4.2.2.5.5 give only abort, notify and PERSISTENCE:=false). PA1 carries the full action list of the copied row. Caller to S80: the E83 actions WT = Reconnect_Wait_Duration, TRANSMIT = off, FARM-P and FOP-P kept. Responder to S2: the E85 actions TRANSMIT = off, FARM-P and FOP-P kept.
- **N3.** The Y==0 guard on E63 stays as a labeled project choice (PC2). It narrows E63 and aligns it with E62. It has its own CONFORMANCE row (C10), separate from the PA2 row (C8).

**D-STATES passed from the book side (Duke, 2026-11-28, America/Chicago).**
