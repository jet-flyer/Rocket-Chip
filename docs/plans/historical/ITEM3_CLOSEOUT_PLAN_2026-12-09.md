# Pre-FSK Item 3 close-out plan (2026-12-09)

- **Status:** Closed 2026-12-09 (Steps 0–5 complete at `d5366356`; archived to `docs/plans/historical/`).
- **Baseline:** `main` = `origin/main` = `54e7dcdd`.
- **Supersedes:** `docs/plans/ITEMS_3_4_RADIO_STATES_AND_BYTE_PUMP_PLAN_2026-11-28.md` (now frozen as a historical record; do not edit it).

## 1. Overall intent of Pre-FSK Item 3

Council order (`2026-10-21`) sets the path: Item 1 (Standby-before-write) -> Item 2 (flash stall measurement) -> **Item 3 (driver rewrite and QEP radio states on LoRa)** -> **Item 4 (sublayer and monolith split)** -> **FSK (T1-A / T1-B)**.

Pre-FSK Item 3 delivers three results:

1. Give the LoRa radio driver a CCSDS `211.1-B-4` `§3.2` top edge (`MODE`, `DUPLEX`, `TRANSMIT`, `MODULATION` down; `CARRIER_ACQUIRED`, `SYMBOL_INLOCK_STATUS` up) and a reliable SX1276 register and split RX/TX settings layer.
2. Make half-duplex Proximity-1 MAC operations follow CCSDS `211.0-B-6` Tables `6-10`, `6-11`, and `6-12` through STARS codegen, and remove project workarounds (session reset on hop, `COMM_CHANGE` echo and echo gate, duplicate aborts, and overlapping link-loss timers).
3. Hand off a conforming MAC and clean `AO_Radio` to Item 4 so Item 4 splits clean protocol behavior instead of moving protocol bugs, before FSK work starts.

### Already completed on `main` (`54e7dcdd`)

- **3.0** design lock (`211.0-B-6` Tables `6-10` to `6-12` transcription).
- **3.1** driver top edge (`57ad1e18`).
- **3.2** SX1276 register read-back, LDRO, and airtime layer (`d6baf8a0`).
- **R-44** lost `RxDone` fix (`96ea9a1e`).
- STARS chart-to-MAC interface, split RX/TX settings hold, and Semtech `§2.1` 500 kHz errata (`23756ad0`).
- Dead `ROCKETCHIP_RADIO_PERSIST` revert and persist removal (`dfc6b995`).
- **W1** chart alignment (`6260ba64` series), **W2** missing `CONFORMANCE.md` rows, and **W2b** bench tooling (`57e2fa4b`, `35192c76`).
- **W3** forced TX timeout drain (`67eb393c`).
- **W4** receiver off at `TRANSMIT` edge (`bf1be5b2`).
- **W5** MAC notification split, `Hail_Lifetime` fixes, and first-tick `dt` (`747db984`, `e5ad8e7a`).
- **W6** keep session across radio settings change (`4394b8ed`) and **W6b** `Synch_Timeout > 0` plus `PA7` removal (`90d227ff`).
- **R-61** station command latch on FOP-P (`5f063d8f`..`82589db8`).
- **R-63 C1–C4** (`0b75324d`, `8621c4bb`, `08ff2f45`, `2fb29f15`, `05a0019d`): `NEED_PLCW` / `NEED_STATUS_REPORT`, `§4.1.3.3` selection with `u_frame_last_sent`, `PLCW TIMER` reload at selection, `R-70` shared TX ring and `AO_Radio` hold paths, and partial `R-68` `ExecAckLatch`.

---

## 2. Standing rules for this plan

1. **CCSDS-first across all 9 official categories (`ccsds.org`):**
   - **Normative** (binding requirements): **Blue** (Recommended Standards), **Magenta** (Recommended Practices), and **Orange** (Experimental Specifications).
   - **Non-normative / Informative** (guidance, rationale, concepts): **Green** (Informational Reports) and **Yellow** (Administrative Records). Always evaluate Green Books when feasibility is good.
   - **Pre-normative drafts:** **Red** (Draft Standards/Practices under review) and **Pink** (Pink Books / Pink Sheets revising Blue or Magenta Books), plus **White** (early working drafts). Accept Red and Pink drafts (for example Lunar Prox-1 and `235.1-R-1`) when helpful, and mark every draft citation `[draft]`.
   - **Obsolete:** **Silver** (Historical/Superseded). Never cite Silver books for new work.
   - Add explicit normative vs. non-normative definitions to `starcom/docs/GLOSSARY.md` and `starcom/standards/ccsds/README.md`.
2. **Pre-step and wrap-up CCSDS 4-part review gate:** Create a workspace review skill/protocol in **Step 0b** (authored fresh in ASD-STE100, no copy-paste from `duke-instructions.md`; not yet created). Use it before each step and at close-out to verify: (a) PICS status, (b) book violations, (c) implementation gaps, and (d) house-made code where a CCSDS book across any color already defines a solution or guidance.
3. **Codegen-first:** Keep STARS for the half-duplex Prox-1 MAC (`src/starcom_adapt/prox_gen/` and the 79,488-case oracle), evaluate STARS for `AO_Radio` 4-state QEP HSM (`idle`/`tx`/`rx`/`retune`), use mission-profile `.cfg` codegen for time-first LOS limits, and reserve CCSDS EDS (`876.0-B-1` -> C headers and XTCE `660.0-B-2`) for Item 4 Data Services.
4. **Rework over patching:** Rework high-churn legacy files cleanly (`ao_radio.cpp`, `ao_rf_manager.cpp`, and the MAC chart-to-MAC interface) instead of layering small patches. Keep full `byte_pump.cpp` and `ao_telemetry.cpp` monolith breakups scoped cleanly to Item 4 (tracked in `docs/CCSDS_REWORK_REGISTER.md`).
5. **OEM errata discipline:** Track peripheral silicon errata and mitigations (SX1276 `§2.1`/`§2.2`/`§2.3`, ICM-20948, DPS310, MT3333) in `docs/hardware/PERIPHERAL_ERRATA.md` (created in **Step 0c**, then proposed for `Hard-Protected` status in `docs/agents/PROTECTED_FILES.md` alongside `standards/RP2350_ERRATA.md`).
6. **IVP-style checkpoint and push discipline:** Keep every step small, self-contained, and independently verifiable. Push safety-critical commits alone (`SESSION_CHECKLIST.md` 6b). Bench every radio commit on both boards with a forced TX timeout and recorded positive-control signals (`HW_GATE_DISCIPLINE.md` Rules 1 and 3), and push immediately after each verified gate.
7. **PR hygiene:** Keep `docs/PROBLEM_REPORTS.md` for persistent or external issues only. Close or prune mid-work bugs that are resolved immediately.
8. **Coding standards compliance:** Ensure every new or modified C/C++ file complies with `standards/CODING_STANDARDS.md` (Power of Ten, JSF AV C++, MISRA C++:2023, NASA NPR 7150.2D, `-Wall -Wextra -Werror`, `full_tree_clang_tidy.sh`, and Starcom `--wrap=malloc`). Run a targeted mini standards audit across Item 3 files in **Step 5**, leaving the full repo-wide standards audit for after the FSK pivot.

---

## 3. Baseline rework targets uncovered by the audit

| Module | Issue to rework (instead of patching around it) | Step |
|---|---|---|
| `src/starcom_adapt/prox/prox_comm.cpp` & `starcom/src/ccsds/mac.cpp` | `macChartDispatch` discards `r.effects[]`, causing `R-56` and duplicating chart actions in `mac.cpp`. | **Step 1a / 1b / 3a / 3b** |
| `src/active_objects/ao_radio.cpp` | Shadow QEP states (`radio_ao_follow()` + empty `idle`/`tx` shells), legacy `g_pendingRadioConfig` + 200 ms backstop + `AO_Radio_apply_config_now`, raw Space Packet CRC-16 parse on relay/RX, single static `g_rxEvt` buffer (R-70 sibling), missing full-MODE gates (`R-45`). | **Step 2a / 2b / 2c** |
| `src/active_objects/ao_rf_manager.cpp` & `handle_link_quality` | Pre-Starcom RX-age link-loss timers overlap Prox-1 `CARRIER_LOSS_TIMER` / `Maximum_Failed_Token_Passes`; mixed with pure UX telemetry metrics (`lq_pct`, last-packet RSSI/SNR). | **Step 4** |
| `src/starcom_adapt/byte_pump.cpp` & `src/active_objects/ao_telemetry.cpp` | Kitchen-sink monoliths (1,266 L and 1,866 L) plus house-made 40-bit T-minus field packing (`cfg_bw_khz`/`nav_hz`/`sf`/`cr`). | Tracked in `docs/CCSDS_REWORK_REGISTER.md` for **Item 4** |

---

## 4. Ordered IVP-style close-out plan (`Step 0` to `Step 5`)

### Step 0 — Foundation, CCSDS library, plan hygiene, graphify cleanup, and bench scripts

**Push shape:** Non-firmware doc and script commits (`0 firmware`, no hardware bench required).

- **0a. Plan folders and STARS spec relocation:**
  - Organize `docs/plans/` into `active/`, `historical/`, and `deferred/` (historical and deferred plans are frozen by policy, with no extra frozen folder or banner; add `docs/plans/README.md` stating that code, CMake, and scripts must never read from `docs/plans/`).
  - Move live STARS oracle inputs out of `docs/plans/prox_half_duplex/` into `tools/stars_prox/spec/`, so code and scripts never depend on `docs/plans/`.
  - Update `CMakeLists.txt` (`PROX_PLAN`), `tools/stars_prox/book_model.py`, `check_committed.py`, `prox_check.py`, `regenerate.py`, and `docs/plans/prox_half_duplex/gen_book_tables.py`, and refresh `GENERATION_RECORD.json`.
  - Verify `ctest -R stars_prox` and `scripts_verify_citations` pass cleanly.
- **0b. Local multi-color CCSDS library, query CLI, and review skill:**
  - Store local CCSDS PDFs under color-marked locations in `starcom/standards/ccsds/` (if any download hits an anti-bot or CAPTCHA gate, stop and ask the user):
    - **Blue:** add `301.0-B-4` (Time Code Formats), `876.0-B-1` (SOIS EDS), and `231.0-B-4` (TC Sync and Coding) alongside existing 8 Blue Books.
    - **Green:** add `210.0-G-2` (Prox-1 Rationale, Architecture, and Scenarios), `130.0-G-4` (Overview of Space Comms Protocols), and `870.0-G-1` (SOIS EDS Green Book).
    - **Drafts (`[draft]` Red / Pink):** add `211.0-P-6.2`, `211.1-P-4.2`, `211.2-P-3.2`, and `235.1-R-1`.
  - Document the Spring/Fall CCSDS technical meeting refresh trigger and `CCSDS-All` (`mailman.ccsds.org`) tracking in `starcom/standards/ccsds/README.md`.
  - Add normative vs. non-normative definitions to `starcom/docs/GLOSSARY.md` and `starcom/standards/ccsds/README.md`.
  - Extend `starcom/standards/ccsds/navigator/build_navigator.py` with `color` and `normative` fields across all indexed books, add `query_ccsds.py` CLI and a cross-book topic map (`topics.json`), and add a verification script for book URLs/inventory.
  - Add **`test_navigator.py`** (registered in root `ctest`) to test `build_navigator.py` and `query_ccsds.py` rigorously: (i) verbatim clause fidelity and `shall`/`should`/`may` counts against raw PyMuPDF text on golden clauses, (ii) accurate `color` and `normative`/`draft` tags (zero active Silver books), (iii) deterministic JSON generation (`sha256` stability), and (iv) positive and negative `query_ccsds.py` lookups.
  - Create a fresh workspace CCSDS 4-part review skill in ASD-STE100 (no copy-paste from `duke-instructions.md`) for pre-step planning/coding checks and wrap-up reviews.
- **0c. Graphify health, rework registers, and bench script fixes:**
  - Move the rule against ingesting CCSDS PDFs into graphify out of `starcom/docs/WORKING_HERE.md` into `.graphifyignore` and `.agents/skills/graphify/SKILL.md`.
  - Investigate `graphify_curate.py` failing with `exit 2` (`semantic cache empty or unreadable`) and the `> 5000` node overflow in `graph.html`; fix cleanly if straightforward, otherwise add explicit stale-graph handling now and schedule the full AI semantic rebuild right after Item 4 before FSK proper.
  - Create `docs/hardware/PERIPHERAL_ERRATA.md` auditing SX1276 (`§2.1` implemented, `§2.2` hardware limit, `§2.3` spurious-reception check for Step 2a), ICM-20948, DPS310, and MT3333.
  - Create `docs/CCSDS_REWORK_REGISTER.md` listing unrelated CCSDS rework/replace candidates (`301.0-B-4` T-minus time coding, `station_arm_sparse_plcw` audit) and the expanded Item 4 kitchen-sink breakup scope (`byte_pump.cpp`, `ao_telemetry.cpp`, `starcom/docs/WORKING_HERE.md`).
  - Fix `R-72` (`scripts/_rc_test_common.py` `peek_banner` empty read) and `R-46` (`scripts/radio_link_bench.py` vehicle freshness window `> 1` station E49 cycle).

**Step 0 checkpoint:** Full host `ctest` pass, `python scripts/radio_link_bench.py --self-check` pass, `query_ccsds.py` verified, push (`0 firmware`).

---

### Step 1 — Chart-to-MAC interface, book `COMM_CHANGE` (no echo), and `No_Frames_Pending`

**Replaces:** W7 (`J1`–`J3`, `C1`). **Fixes:** `R-55`, `R-56`, `R-57`, `R-71`, `R-74`a.

- **1a. Typed `MacChartEffects` interface and STARS hooks (`radio` push, non-SC):**
  - Upgrade the `mac.h` callback contract (`MacChartOutcome` in `mac.h` and `prox_comm.cpp`) with a compact `uint32_t` `effects` bitmask (`MacChartEffects`) so portable `starcom::ccsds` stays decoupled from Rocket-Chip STARS files without discarding `r.effects[]` (`R-56`) or duplicating transition logic.
  - Wire `E63`, `E64`, `E68`, and `E69` effects in `src/starcom_adapt/prox/` hooks (live caller RX retune at `E63`/`E64`; TX apply at `E68`; responder apply at `E69` per `J4`).
  - Regenerate `src/starcom_adapt/prox_gen/` via `tools/stars_prox/regenerate.py` and refresh `GENERATION_RECORD.json`.
  - Verify `prox_check.py`, the 79,488-case oracle test, and Starcom unit tests pass. Bench and push `1a`.
- **1b. Core/adapter wiring, echo removal, and `R-55` `No_Frames_Pending` (`SC` push, alone):**
  - Switch caller RX live via `rfm95w_hold_rx_settings` at `E63`/`E64` and TX at `E68`; treat **any** valid frame received on the new RX settings as `E68` confirmation (`211.0-B-6 §6.2.4.8`). Keep responder apply rule at `E69` (`J4`).
  - Delete the project `COMM_CHANGE` echo, `hop_wait` echo gate, catalog compare (`R-57` disappears), `S52` project case (`mac.cpp`), and `E68` CVB clear (`J3`).
  - Replace assumed `No_Frames_Pending` (`R-55`) with real detection per `211.0-B-6 §6.3.2.3` and `§6.6.5` (TX path idle including `g_scTxRing`/`AO_Radio_tx_active()` and `macFifoSource(m)` selectable == none/`idle`), fixing `E65`/`E66` gaps `X104` and `X105`.
  - **Pre/post CCSDS check:** `211.0-B-6` Table `6-11`, `§6.2.4.8`, `§6.3.2.3`, `§6.6.5`.
  - **Checkpoint / Gate:** Host `ctest`, Starcom MinGW `--wrap=malloc`, `radio_link_bench.py --self-check`, two-board bench with 20-hop `--checks sweep` (confirm zero `COMM_CHANGE` echo frames, V(S)/V(R) carry-over across hops, and forced TX timeout), push `1b` alone.

---

### Step 2 — `ao_radio.cpp` QEP rework, `SET_RADIO_CONFIG` via `COMM_CHANGE`, and full-MODE gates

**Replaces:** W10, W11 (`R-45`, `J27`). **Closes:** `R-68`, `R-45`.

- **2a. Real `AO_Radio` QEP HSM, legacy removal, `g_rxEvt` aliasing, and PLTU relay (`SC` push, alone):**
  - Evaluate generating the 4-state `AO_Radio` QEP HSM (`idle`, `tx`, `rx`, `retune`) from PlantUML via STARS (adopt codegen if clean without patching QF templates; otherwise implement genuine QEP state handlers with real entry/exit/transition behavior). Remove the shadow `radio_ao_follow()` poll pattern and empty `idle`/`tx` shells.
  - Delete legacy Stage T `g_pendingRadioConfig`, the 200 ms `tick_apply_backstop`, and `AO_Radio_apply_config_now`.
  - Fix single static `g_rxEvt` event-buffer aliasing in `ao_radio.cpp` (R-70 sibling).
  - Switch `handle_relay_forward` to validate and forward `211.2-B-3` PLTUs (`repeatPltu`), and remove legacy raw Space Packet CRC-16 parsing from `ao_radio.cpp`.
  - Apply or document SX1276 Errata `§2.3` (`0x31`/`0x2F`/`0x30`) decision from `PERIPHERAL_ERRATA.md`.
  - **Checkpoint / Gate:** Host `test_ao_radio_states` + `ctest`, two-board bench + forced TX timeout, push `2a` alone.
- **2b. Route `SET_RADIO_CONFIG` through `COMM_CHANGE` + close `R-68` (`SC` push, alone):**
  - Route `SET_RADIO_CONFIG` link-layer PHY changes (`BW`/`SF`/`CR`/rate) through local `COMM_CHANGE` (`211.0-B-6 §6.3.3.1.3` and `§6.3.3.1.4` `LOAD COMMUNICATIONS VALUE BUFFER`, closing `J27` DLL-89), keeping session alive per `§6.2.4.15` / `HC1`.
  - Keep `QUERY_RADIO_CONFIG`, `T-minus`, and TX power on `ExecAckLatch` ACK SDU (`cmd_latch.h`).
  - **Checkpoint / Gate:** End-to-end bench verification of `SET_RADIO_CONFIG`, `QUERY_RADIO_CONFIG`, and `T-minus` (`kAccepted` and `kDenied`) plus `radio-link` 12/12 PASS; close `R-68`; push `2b` alone.
- **2c. Enforce `211.1-B-4` Tables 3-2 and 3-3 gates in every `MODE` (`R-45` / W11):**
  - Add a 2-board relay-forward bench check in `scripts/radio_link_bench.py` (non-firmware commit first).
  - Enforce `ao_radio_rx_allowed` and `ao_radio_tx_allowed` across `inactive`, `connecting_l`, `connecting_t`, and `active` (`211.0-B-6 §6.2.2.1(b)`, Table `6-4`; `211.1-B-4` Tables `3-2` and `3-3`), with explicit relay forwarding policy.
  - **Checkpoint / Gate:** Host gate tests + two-board bench including relay-forward step + forced TX timeout; close `R-45`; push script commit then `2c` alone.

---

### Step 3 — Reconnect, `CARRIER_LOSS_TIMER`, single `PA1` abort, and time-first LOS sizing

**Replaces:** W8 and W9 (`G2`, `G8`, `J5`, `J10`, `J12`, `J13`, `J26`). **Fixes:** `R-58`.

- **3a. Chart + hooks for reconnect and `PA1_S80` (`radio` push, non-SC):**
  - Add `prox_run` events and hook effect bits (`MacChartEffects`) for `TOKEN_PASS_ATTEMPTS_EXCEEDED`, `CARRIER_LOSS_TIMER`, `WT_TIMEOUT_RECONNECT_WAIT`, and `COMM_CHANGE_LIFETIME_EXPIRES` (`PA1_S80`).
  - Keep `PA4` live (`J10`); drop `PA1_S2` and drop `PA1` CVB clear (`J5`).
  - Verify `prox_check.py`, 79,488-case oracle, regenerate `prox_gen/`. Bench and push `3a`.
- **3b. Core wiring, `R-58`, and `J10` Dev 3 cleanup (`SC` push, alone):**
  - Delete hand-written `onTokenPassLimit`, `abortCommChange`, and `macOnHailReceived` pre-step (`J26`) from `mac.cpp`; execute `E83`, `E84`, `E85`, `PA4`, `S80`, and `PA1_S80` through the `mac.h` chart-to-MAC interface.
  - Fix `R-58`: load and reset `CARRIER_LOSS_TIMER` per `211.0-B-6 §6.3.1.3.2` state conditions and `§6.3.1.3.3` instead of falling-edge-only.
  - Audit W4 `false-lock` bench logs; if post-TX false carrier locks are gone, drop `S61` miss counting (`J10` Deviation 3) so only the Annex C `S62 -> E50` cycle counts.
  - **Checkpoint / Gate:** Host tests for `E83`/`E84`/`E85`/`PA4`/`PA1_S80` and `R-58` (`§6.3.1.3.2`), Starcom MinGW `--wrap=malloc`, two-board bench, push `3b` alone.
- **3c. Time-first LOS profile sizing, `PA6` removal, and sparse PLCW audit (`SC` push, alone):**
  - Add **`los_timeout_s`** (user-facing time in **seconds**, for example `7.0` in `profiles/rocket.cfg` and `passive.cfg`) as the mission-profile source of truth generated into `mission_profile_data.h` and converted to milliseconds in firmware.
  - Derive `Maximum_Failed_Token_Passes = ceil(los_timeout_ms / token_cycle_ms)` from the active timing (`3` turns at the current `2331 ms` LoRa cycle, and scaling cleanly when FSK changes cycle duration).
  - Size `Comm_Change_Lifetime = 1` (`2` sends) when `Maximum_Failed_Token_Passes = 3` so `comm_change_lifetime + 1 < maximum_failed_token_passes` (abort + Annex D `#1` notice finishes strictly before token-pass disconnect). **Explicitly document in code comments and `CONFORMANCE.md` that both defaults and this invariant are a Rocket Chip project decision, not a CCSDS 211.0-B-6 mandate.**
  - Separate `Drop_Carrier_Duration` (Annex C, `DLL-172`) and `Reconnect_Wait_Duration` (`E83`/`E84`), start boot caller via `S80`, remove separate `PA6` wait (`J12`, `J13`), and fix wrong Annex C / Table 6-3 citations in `byte_pump.h` and `byte_pump.cpp`.
  - Bench-verify whether `station_arm_sparse_plcw` (`ao_telemetry.cpp:271-319`) is still needed alongside the working `PLCW TIMER` (`§6.2.4.19`); remove or document cleanly.
  - **Checkpoint / Gate:** Two-board bench with `--checks carrier-drop`, `--checks reboot-one-end`, `--checks sweep`, and forced TX timeout; push `3c` alone.

---

### Step 4 — Link-loss UX boundary (`W13` / `J23`)

**Replaces:** W13 (`J23`, Addendum A7).

- Drive `AO_RfManager` (`src/active_objects/ao_rf_manager.cpp`) `vehicle_lost` / `vehicle_found` verdicts from Prox-1 MAC session state and Annex D notifications that fire on both roles (`token_pass_limit` `E83`/`PA4`, `carrier_loss_timer` `DLL-194`, MAC entering/leaving `active`), instead of overlapping RX-age timers.
- Keep pure UX telemetry metrics (`lq_pct`, last-packet RSSI/SNR, last-RX age) strictly display/telemetry-only, clearly separated from future FSK live-RSSI `CARRIER_ACQUIRED` (`FSK_PIVOT_PLAN §9.5`).
- Retarget `fault_inject.cpp` (`R-9b`) from raw `last_rx_ms` to the MAC/PHY link-loss interface, and fix any static event post in `handle_link_quality` (`g_statusEvt`).
- **Pre/post CCSDS check:** `211.0-B-6 §6.3.1.3.1`, Annex D (`#1`, `#5`, `#6`, `#7`, `#9`), `210.0-G-2` reconnect rationale.
- **Checkpoint / Gate:** Host `ctest`, two-board bench verifying `vehicle_lost` / `vehicle_found` UX transitions on link loss and recovery + forced TX timeout; push `Step 4` (`SC` alone).

---

### Step 5 — Close-out, PR cleanup, and handoff to expanded Item 4 (`W12`)

**Push shape:** Doc-only commit (`0 firmware`).

- Complete the wrap-up CCSDS 4-part review across all changed code, and run a targeted **mini coding-standards audit** across all C/C++ files added or edited in Item 3 (`full_tree_clang_tidy.sh`, function sizes, bounds, static events, deviations), keeping the full repo-wide standards audit scheduled for after the FSK pivot.
- Finalize `starcom/docs/CONFORMANCE.md` (token-pass row restored with `J10` updated, `COMM_CHANGE echo` replaced, `C2`–`C4`/`C6`, `J4`, `X104`–`X105`, `R-45`, `R-68`, and project LOS/`Comm_Change_Lifetime` documentation), `starcom/docs/COVERAGE.md`, and `starcom/docs/SHALL_MATRIX.md`.
- Run the `HW_GATE_DISCIPLINE.md` Rule 6 audit-suite regression so all remaining `verified` Item 3 PRs (`R-35`, `R-37`, `R-38`, `R-40`, `R-44`) advance to `closed`.
- Review `docs/PROBLEM_REPORTS.md` and prune or close mid-work PRs resolved on the spot during Steps 1–4.
- Finalize the **Item 4** handoff in `docs/CCSDS_REWORK_REGISTER.md` (splitting monoliths `src/starcom_adapt/byte_pump.cpp`, `src/active_objects/ao_telemetry.cpp`, and `starcom/docs/WORKING_HERE.md`, plus Data Services EDS/`876.0-B-1` and `301.0-B-4` time-code cleanup), noting that a full **AI semantic graphify rebuild** runs right after Item 4 before FSK proper begins.
- **Checkpoint / Gate:** Host `ctest` + Starcom MinGW + `--self-check`, push `Step 5` to `origin/main` with `CHANGELOG` entry if requested.
