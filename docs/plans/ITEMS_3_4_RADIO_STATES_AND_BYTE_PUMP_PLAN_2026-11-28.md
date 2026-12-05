# Items 3 and 4: formal plan (item 3 design-lock draft, then byte_pump split)

Status: **Item 3 is a design-lock draft.** The locked rules in section 3 are room consensus (Nathan, Duke, Goddard; 2026-11-28, America/Chicago). They are not yet in `starcom/docs/CONFORMANCE.md` or in the standards. **Item 4 stays a plan draft.** It is not locked.
Duke D-STATES review of this draft (2026-11-28, America/Chicago): sections 3.B, 3.C and 3.D passed, and the findings in the first D-STATES addendum are applied.
Duke then reviewed the draft chart (`docs/plans/prox_half_duplex/ProxHalfDuplex.plantuml`, `book_tables.md`, `gen_book_tables.py`). **The transcription passes.** His rulings and his answers to N1 to N3 are applied to the chart and to this file (see the "chart rulings" addendum at the end). **D-STATES passed from the book side (Duke, 2026-11-28, America/Chicago).** The firmware-phase gate before 3.3, 3.4 and 3.5 code still applies: Duke checks the hand code against the chart.
Prepared 2026-11-28 (America/Chicago) by Hamilton. Committed to the repo as a draft on 2026-11-28 (America/Chicago). `docs/plans/*` is frozen on commit (`docs/agents/PROTECTED_FILES.md`): later changes go in a new dated file. The chart folder is `docs/plans/prox_half_duplex/`.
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
| **3.3** Radio state chart in AO_Radio | Steps 1–12 of the ordered 3.3 list sit inside phase 3.3. AO_Radio's QEP states are idle / tx / rx / retune-in-progress (settings and when they are applied), not book S-states. The book machine is the STARS-generated machine, seeded from MacSession. The generated output is committed in `src/starcom_adapt/prox_gen/`. Do not hand-edit those files. The Starcom core includes no generated file. PA1 live wiring is phase 3.5, not step 1. Ruling HC1 stands. Step 2: Remove the dead `ROCKETCHIP_RADIO_PERSIST` revert and persist block from AO_Radio (`tick_symmetric_revert`, `ao_radio_revert_to_prev_config`, `tick_persist_debounce`, the persist `#if` in `ao_radio_boot_seed_runtime_config`, and the apply-watch fields that exist only for that watchdog: `prev_config`, `apply_in_progress`, `tx_since_apply`, `rx_at_apply`). Do not add a new revert watchdog in this step; the C5 revert to the hailing channel on link-loss timeout stays planned as its own project-addition row. Boot stays on `kDefaultRocketRadioConfig` / the hail default (HC1) until G6. AO_Radio does not call `radio_config_storage_write`. Radio-config persist, when G6 allows it, is a request to the flash owner; only that owner writes, under the 2026-11-22 flash rule (`TINY2350_AND_LOGGING_PLAN` section 19.1): only flight logging may program flash while ARMED, so a radio-config write happens only while disarmed. The flash owner itself is not created in this step: several modules still write flash directly. Confirm after E68 (or an explicit ground confirm) is a later G5/G6 item, not the old TX-count revert. Transition actions have no order-dependent work (section 3.D). | `src/active_objects/ao_radio.cpp/.h`, chart files, new `test/test_ao_radio_states.cpp` | Host test as in section 3.E (table from the chart, code against the table, guard-false, PROJECT ADDITION list) | **Yes** | Push C: alone (turnaround-sensitive, isolated) | Duke D-STATES |
| **3.4** MAC: Table 6-11 E62–E69 | Implement all of Table 6-11, E62–E69. Remove the S56/Y=0 refusal in `pump_begin_comm_change`. E62 (not S50 AND Y is 0): a local COMM_CHANGE is stored in the CVB (Y becomes 1). E64: a guarded entry action on S50 (Y is 1 or 3). E63: a local COMM_CHANGE in S50 applies receiver settings at once, no buffer (chart guard Y==0). The book wording stands. Step 1 only stages a pending RX set at E63/E64 (deviation pending step 4). The caller's live RX switch at E63/E64 moves to step 4 with G5. PA2: a local COMM_CHANGE with Y not 0 is refused with a "change in progress" reply. Self-transitions (E38, E44, E45, E53, E63) are internal. E68: transmitter settings leave the CVB only after a valid frame on the new settings (S61→S60, Y=0); this is the book's confirmation. E69: remote COMM_CHANGE in S60 or S61. Review the E65 and E47 tests that pin book-failing behavior (C7). | `src/starcom_adapt/byte_pump.cpp/.h`, `starcom/src/ccsds/mac.cpp` if the core needs it, `test/test_starcom_comm_change.cpp`, `starcom/tests/unit/test_mac.cpp` | Host: tests for E62–E69, including "local COMM_CHANGE in S56 Y=0 buffers and applies at next S50" (the push-1 flake), E63 apply-at-once in S50, E64 entry action, E68 S61→S60 Y=0 after a valid frame, E69 remote COMM_CHANGE in S60/S61, and the PA2 refusal (buffer and Y unchanged); two-board 20-hop sweep (radio_link_bench) with repeated runs to show the refusal never appears | **Yes**, repeat hop step several times | Push D: alone (radio-adapter) | Duke D-STATES. No research gate. **First firmware unit** (section 3.H) |
| **3.5** Comm_Change_Lifetime abort (PA1) | PA1 is a PROJECT ADDITION layered on E68, not the only confirmation. Inside the lifetime the book retries by itself (E50, E40, E41, then E64 and E65), so there is no timer on S61 or S62. On expiry of Comm_Change_Lifetime (§6.2.4.10): the activity is deemed failed and aborted, the vehicle controller is notified, PERSISTENCE goes false (§4.2.2.5.3 to §4.2.2.5.5). Project-added effects (the book is silent): Y:=0, clear the Comm Value Buffer, and switch TX and RX to the hailing channel and hailing rate (precedent E83). Destination: S80 for the caller, S2 for the responder (project choice). The caller branch carries the E83 actions (WT = Reconnect_Wait_Duration, TRANSMIT = off, FARM-P and FOP-P kept); the responder branch carries the E85 actions (TRANSMIT = off, FARM-P and FOP-P kept). Persisting a confirmed configuration, and the rule that the vehicle falls back to the hailing channel only when it wakes in a ground state, are separate project choices to settle with Duke. E68 still stands: transmitter settings leave the CVB only after a valid frame on the new settings (S61→S60, Y=0). COP-P counters must survive the abort. | `ao_radio.cpp` (states from 3.3), `radio_config_storage.h`, flash owner | Host tests listed in the Council row: PLCW repeat, nonzero sync timeout, command resend, COP-P sequence numbers across the abort; plus a case that E68 still confirms on a valid frame before the lifetime expires, and cases that expiry sends PA1 to S80 (caller, WT loaded so E84 fires) or S2 (responder) with PERSISTENCE false, Y=0 and the buffer cleared | **Yes**, plus a deliberate no-link wake test (ground state only) | Push E: alone | Duke D-STATES (C5, C8, C10). Needs the Comm_Change_Lifetime value and the hailing channel and rate values (Open, section 13) |
| **3.6** Close-out | CHANGELOG, CONFORMANCE rows C1-C10 final, plan N1 note (RegOcp + PA readback done), whiteboard rows | docs | Doc review | None | doc push | Nathan approval for protected files |

Item 3 push count: about 5-6 firmware pushes (A, B, B2 for 3.2d, C, D, E) + 2 doc pushes. (Inference.)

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
| Plan addendum A7: RC link-loss timers overlap the MAC carrier-loss timer | Not automatically in 3/4. The addendum says do it in the driver rewrite, with the removal proposed first. Decision: Open, section 13 |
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
3. **Addendum A7:** should the RC link-loss timers (`handle_link_quality`, `rf_link_health`, Stage T) be proposed for removal inside item 3, or left until after the driver rewrite? PA1 (3.A, C5) fires on Comm_Change_Lifetime expiry, not on a link-loss timer. If Nathan keeps the RC link-loss timers, any link-loss fallback to the hailing channel and rate is a separate PROJECT ADDITION row and must be drawn on the chart. If they go, there is nothing more to add.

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
4. Revert to the hailing channel and rate, and the link-loss timer as that trigger, are one PROJECT ADDITION row. The row splits only if Nathan keeps both timer sets (open question 3).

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
