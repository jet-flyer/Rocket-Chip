# Pre-FSK Item 4 Plan: CCSDS Sublayers, Monolith Splits, and Yamcs SDU Prep (2026-12-10)

- **Status:** Active (approved 2026-12-10; Step 4.0 completed 2026-12-11 — next: Step 4.1).
- **Baseline:** `main` = `origin/main` = `b47bacf8`.
- **Supersedes:** Item 4 portion (`4.0`–`4.6`) of `docs/plans/historical/ITEMS_3_4_RADIO_STATES_AND_BYTE_PUMP_PLAN_2026-11-28.md` (frozen historical record).
- **Follows:** `docs/plans/historical/ITEM3_CLOSEOUT_PLAN_2026-12-09.md` (`d5366356`).

---

## 1. Goals and Two-Phase Structure

Item 4 is the final pre-FSK milestone before FSK bring-up (`T1-0` / `T1-B` in `docs/plans/active/FSK_PIVOT_PLAN_2026-10-08.md`). Work runs in two phases so the scheduled `/graphify .` semantic rebuild indexes the final module layout across the repository in one pass.

### Phase A (`Steps 4.0`–`4.4`) — Radio, CCSDS Sublayers, and Yamcs SDU Prep

1. Align link modules to CCSDS `211.0-B-6 §2.1.4` sublayers (Physical `211.1-B-4 §3.2`, Coding and Synchronization `211.2-B-3`, Frame `211.0-B-6 §4.1`, MAC `§4.2`/`§6`, Data Services / COP-P `§4.3`/`§7`, I/O `§4.4`, and Space Packet `133.0-B-2`) and `232.1-B-2 §5`–`§6` (`FOP-1` and `FARM-1`).
2. Split `starcom/src/ccsds/mac.cpp` (`2,013` L), `starcom/src/ccsds/cop1.cpp` (`1,134` L), and `src/active_objects/ao_telemetry.cpp` (`1,873` L).
3. Drain and delete `src/starcom_adapt/byte_pump.{h,cpp}` (`1,682` L combined), dead `CcsdsEncoder` in `include/rocketchip/telemetry_encoder.h` and `src/telemetry/telemetry_encoder.cpp` (`824` L combined, `T1-H`), `starcom/docs/WORKING_HERE.md` (`202` L), and little-endian `src/starcom_adapt/{nav_sdu,cmd_sdu}.{h,cpp}`.
4. Close remaining link conformance items:
   - `R-52` (`211.0-B-6 §3.2.2.11.3`, `DLL-12` / `X101`): monotonic per-PCID `EXP_FSN` across all Expedited frames.
   - `R-47` (`211.0-B-6 §7.3.3`, `DLL-140` / `X98`): `kCoppHold = 256` octets and pre-accept storage check in `farmPOnFrame`.
   - `T1-F` (`133.0-B-2 §3.4`, `§4.1.3.4.3.4`): bounded `SpacePacketEndpoint<MaxPaths>` sequence and gap tracking in `starcom::ccsds`.
   - `T1-A`: modem-neutral `BearerTimingProfile` + deciding host test on LoRa and an FSK stub.
   - `J21` / `D13` (`211.0-B-6 Annex B1`, closing `X38`): encode air rate and modulation in `Rate Table`, `Data Rate`, and `Carrier Modulation` while keeping `Scrambler` and `Mode Select` at their book meanings.
5. Replace little-endian `memcpy` SDUs and the 40-bit `T-minus` radio-config-aliasing hack with explicit big-endian C++20 SDU codecs, directional APIDs (`0x001` `Nav` TM, `0x002` reserved `Diag` TM, `0x003` `Cmd` TC, `0x004` `CmdAck` TM), `301.0-B-4 §3.3` CDS `ms_of_day` timestamps, and a `yamcs-pymdb` (`660.0-B-2` XTCE) mission database verified by `ctest`.

### Phase B (`Steps 4.5`–`4.9`) — Remaining Monolith Splits and Item 4 Close-Out

1. Perform clean structural splits of `src/cli/rc_os_commands.cpp` (`1,751` L), `src/active_objects/ao_rcos.cpp` (`1,365` L), `src/calibration/calibration_manager.cpp` (`1,226` L), `src/fusion/eskf.cpp` (`1,819` L), and `scripts/radio_link_bench.py` (`4,864` L).
2. Verify zero references and delete the 4 dead uncompiled `src/drivers/*_legacy.{h,cpp}` files (`2,263` L).
3. Keep SymPy-generated `src/fusion/eskf_codegen.cpp` (`1,130` L) untouched per `standards/AUTO_GENERATED_SOURCE.md`. Keep functional overhauls of the RCOS CLI menu system and Calibration Manager tracked separately on `AGENT_WHITEBOARD.md`.

---

## 2. Standing Execution Rules

1. **CCSDS Shelf First and Book-Guided Module Splits:**
   - Query `starcom/standards/ccsds/navigator/query_ccsds.py` across active Blue, Green (`[informative]`), and Red/Pink (`[draft]`) books before coding any link or telemetry change. Never cite Silver books.
   - Run the 4-part review (`.agents/skills/ccsds-review/SKILL.md`) before and after Phase A steps.
   - **Soft module-boundary rule:** When splitting protocol or standards code, use the governing book sublayers and section boundaries (for example `211.0-B-6 §2.1.4` or `232.1-B-2 §5`/`§6`) as the first guide for file boundaries.
2. **4-Stage Drain-and-Verify-Before-Delete (Every Retired File):**
   - *Stage A — Inventory Manifest:* List every symbol or section in the retiring file with its destination file (or `0-caller` dead-code proof).
   - *Stage B — Build and Test New Homes:* Implement and test the replacement modules first.
   - *Stage C — Zero-Loss Audit and Zero-Caller Grep:* Confirm 100% of manifest items exist in the new modules and verify zero remaining `#include` or live callers across `src/`, `include/`, `starcom/`, `scripts/`, and `test/`.
   - *Stage D — Delete Last:* Delete the retired file only after Stages A–C pass. Confirm any path removal from `scripts/ci/firmware_paths.txt` with the user at that step's checkpoint.
3. **Radio Rework vs. Non-Radio Structural Split + Surfaced Issues:**
   - *Phase A radio/link code:* Prefer clean outcome-driven C++20 rewrites from the CCSDS book clause or contract (`<= 60` lines/function) over copy-pasting tangled legacy patch layers.
   - *Phase B non-radio monoliths:* Perform structural splits that preserve verified behavior and math.
   - *Surfaced issues:* Small bugs, stale prints, dead helpers, or coding-standards violations uncovered while splitting a file are in scope to fix cleanly in that step and report at the checkpoint. Pause and re-plan only if a surfaced issue changes architecture or wire behavior unexpectedly.
4. **External Tool Policy:** Follow `docs/decisions/EXTERNAL_TOOL_AND_FRAMEWORK_POLICY_2026-12-10.md` (offline zero-runtime generators only on MCU flight paths; `cFS` tools serve as references).
5. **Push Isolation and Verification Gates:**
   - Ship **1 firmware commit per push** (satisfying `[isolate:safety-critical]`, `[isolate:radio-adapter]`, and `[isolate:turnaround]` in `scripts/ci/firmware_paths.txt`).
   - Keep `scripts/ci/firmware_paths.txt` and `standards/SAFETY_CRITICAL_FILES.md` synchronized (`scripts/ci/check_elf_paths.py`).
   - Pass Starcom MinGW `ctest` (`--wrap=malloc`), Rocket-Chip host `ctest`, all 4 Pico builds (`build_flight`, `build_station_flight`, `build`, `build_station`), `scripts/ci/check_elf_paths.py`, `scripts/audit/full_tree_clang_tidy.sh`, and `scripts/ci/pre_push_gate.py --bench` on hardware (`HW_GATE_DISCIPLINE.md`).
6. **Protected Files and Mandatory Per-Step Checkpoints:**
   - Confirm any protected-file edit (`docs/agents/PROTECTED_FILES.md`, `SESSION_CHECKLIST.md` item 5) with the user at the exact time of editing, after code and bench checks pass.
   - At the end of every step (`4.0`, `4.1`, `4.2`, `4.3`, `4.4a`, `4.4b`, `4.5a`, `4.5b`, `4.6`, `4.7`, `4.8`, `4.9`), push only after gates pass, post a concise **Step Checkpoint Report**, and **wait for user go-ahead** before starting the next step.

---

## 3. Ordered Steps and Checkpoints

### Phase A — Radio, CCSDS Sublayers, and Yamcs SDU Prep

#### Step 4.0 — Active Plan, External Tool Policy Doc, `COSMOS` Note, and `WORKING_HERE.md` Retirement
- **Push class:** Docs-only (`0` firmware).
- **Deliverables:**
  1. Commit this plan at `docs/plans/active/ITEM4_BOOK_SUBLAYERS_AND_SPLIT_PLAN_2026-12-10.md`.
  2. Create `docs/decisions/EXTERNAL_TOOL_AND_FRAMEWORK_POLICY_2026-12-10.md`.
  3. Add `OpenC3 COSMOS` vs. `Yamcs` (`660.0-B-2` XTCE) reference notes to `docs/gcs/README.md`.
  4. Drain `starcom/docs/WORKING_HERE.md` into `starcom/CONTRIBUTING.md` and `starcom/docs/GLOSSARY.md`, update live links, rewrite stale `src/starcom_adapt/README.md`, add `AGENT_WHITEBOARD.md` rows for deferred RCOS CLI menu and Calibration Manager functional reworks, confirm protected pointer edits (`AGENTS.md`, `standards/CODING_STANDARDS.md`, `docs/SCAFFOLDING.md`), and delete `starcom/docs/WORKING_HERE.md`.
- **Checkpoint 4.0:** Host `ctest`, `verify_shelf.py`, `pre_push_gate.py --plan`, push, report, and pause.

#### Step 4.1 — Starcom Core Book-Section Splits (`spdu`, `frame_sublayer`, `fop1`/`farm1`, `SpacePacketEndpoint`) + `R-47` & `R-52`
- **Push class:** `1` isolated `SC` / `[radio]` commit + 2-board radio bench (flash both boards together for `EXP_FSN`).
- **Deliverables:**
  1. Extract `starcom/{include/starcom,src}/ccsds/spdu.{h,cpp}` (`211.0-B-6 §3.2.4` and `Annex B1` directive codecs) from `mac.{h,cpp}`.
  2. Create `starcom/{include/starcom,src}/ccsds/frame_sublayer.{h,cpp}` (`211.0-B-6 §4.1` TX selection `§4.1.3.3`, P-frame wrapping, RX PLTU/V-3/SPDU demux, `§6.3.2.3` `No_Frames_Pending`).
  3. Split `starcom/{include/starcom,src}/ccsds/cop1.{h,cpp}` (`1,134` L) by `232.1-B-2` section into `fop1.{h,cpp}` (`§5` FOP-1), `farm1.{h,cpp}` (`§6` FARM-1), and thin `cop1.{h,cpp}` (`Cop1Endpoint`).
  4. Fix `R-52` (`211.0-B-6 §3.2.2.11.3`, `DLL-12`) and `R-47` (`211.0-B-6 §7.3.3`, `DLL-140`, `kCoppHold = 256` octets + pre-accept storage check).
  5. Add bounded `SpacePacketEndpoint<MaxPaths>` (`133.0-B-2 §3.4`, `§4.1.3.4.3.4`, `T1-F`) in `space_packet_service.{h,cpp}`.
- **Checkpoint 4.1:** Starcom MinGW `ctest`, RC host `ctest`, 4 Pico builds, `check_elf_paths.py`, `full_tree_clang_tidy.sh`, 2-board `pre_push_gate.py --bench` (`12/12 PASS`), confirm any `docs/SCAFFOLDING.md` diff, push, report, and pause.

#### Step 4.2 — Drain and Delete `byte_pump.{h,cpp}`, `T1-A` Bearer Timing, and `J21`/`D13` Book Directive Mapping
- **Push class:** `1` isolated `SC` / `[radio]` commit + 2-board radio bench (flash both boards together for `Annex B1` directive fields).
- **Deliverables:**
  1. Build clean modules under `src/starcom_adapt/`:
     - `bearer_timing.{h,cpp}` (`BearerTimingProfile`, `lora_bearer_timing()` `static_assert`ed to `918 ms` hail wait and `2614 ms` token cycle, `build_prox_mib()`).
     - `phy_signal_bridge.{h,cpp}` (`211.1-B-4 §3.2` `SignalTracker` and `Controls`).
     - `comm_catalog_map.{h,cpp}` (`J21`/`D13`, closing `X38`: `Rate Table = 1`, `Data Rate`, `Carrier Modulation`, keeping `Scrambler = 00` and `Mode Select = 01`).
     - `starcom_diag_events.{h,cpp}` (`[SC]` diagnostic event ring).
     - `prox_link_session.{h,cpp}` (thin RC session binding `MacSession`, `CoppEndpoint`, `SpacePacketEndpoint<4>`, `frame_sublayer`, and STARS `prox_comm`).
  2. Add `test/test_bearer_timing_t1a.cpp` (`T1-A` deciding test on `lora_bearer_timing()` and `fsk_stub_bearer_timing()`), re-point callers and tests, pass Stage C zero-loss audit, confirm `firmware_paths.txt` update, and delete `byte_pump.{h,cpp}`.
- **Checkpoint 4.2:** Host + MinGW gates, 4 Pico builds, 2-board `pre_push_gate.py --bench` (`12/12 PASS`) + `radio_link_bench.py --checks sweep` (20 hops), confirm any protected-doc diff, push, report, and pause.

#### Step 4.3 — Split `ao_telemetry.cpp` and Retire `telemetry_encoder.{h,cpp}` (`T1-H`)
- **Push class:** `1` isolated `SC` / `[radio]` commit + 2-board radio bench.
- **Deliverables:**
  1. Split `src/active_objects/ao_telemetry.cpp` (`1,873` L) into `src/telemetry/starcom_log_printer.{h,cpp}`, `src/telemetry/vehicle_cmd_dispatch.{h,cpp}` (+ `test_vehicle_cmd_dispatch.cpp`), `src/station/station_cmd_coordinator.{h,cpp}` (+ `test_station_cmd_coordinator.cpp`), `src/station/usb_gcs_bridge.{h,cpp}`, and slim `ao_telemetry.cpp`.
  2. Extract USB `MavlinkEncoder` to `include/rocketchip/mavlink_encoder.h` + `src/telemetry/mavlink_encoder.cpp` (+ `test_mavlink_encoder.cpp`) and `CommandAckPayload` to `include/rocketchip/command_ack.h`. Confirm zero callers of `CcsdsEncoder`, confirm `firmware_paths.txt` update, and delete `telemetry_encoder.{h,cpp}` and `test/test_telemetry_encoder.cpp`.
- **Checkpoint 4.3:** Host gates, 4 Pico builds, 2-board `pre_push_gate.py --bench` (`12/12 PASS`), confirm any `docs/SCAFFOLDING.md` / `docs/SAD.md` diff, push, report, and pause.

#### Step 4.4 — Big-Endian SDUs, Directional APIDs, `301.0-B-4` CDS Time, and `yamcs-pymdb` XTCE
- **Push 4.4a (`1` isolated `SC` / `[radio]` firmware commit + 2-board radio bench; flash both boards together):**
  - Implement explicit big-endian C++20 `src/starcom_adapt/rc_sdu_codecs.{h,cpp}` with directional APIDs (`0x001` `Nav` TM, `0x002` reserved `Diag` TM, `0x003` `Cmd` TC, `0x004` `CmdAck` TM) and `301.0-B-4 §3.3` CDS `uint32_t ms_of_day` timestamps.
  - Re-point callers + `test/test_rc_sdu_codecs.cpp`, pass Stage C zero-loss audit, confirm `firmware_paths.txt` update, and delete `nav_sdu.{h,cpp}` and `cmd_sdu.{h,cpp}`.
  - **Checkpoint 4.4a:** 2-board `pre_push_gate.py --bench` (`12/12 PASS`) + `SET`/`QUERY`/`T-minus` verification, push, report, and pause.
- **Push 4.4b (`0` firmware — GCS XTCE + CCSDS traceability refresh):**
  - Add `docs/gcs/yamcs/mdb/generate_mdb.py` (`yamcs-pymdb`), generated `docs/gcs/yamcs/mdb/rocketchip.xml` (`660.0-B-2` XTCE), and `ctest` C++-vs-XTCE byte-parity test.
  - Run `build_navigator.py`, `test_navigator.py`, and `verify_shelf.py`; close `X38`, `X98`/`DLL-140`, `X101`/`DLL-12`, `R-47`, `R-52`, `T1-A`, `T1-F`, and `T1-H` across `starcom/docs/CONFORMANCE.md`, `docs/CCSDS_REWORK_REGISTER.md`, and `docs/PROBLEM_REPORTS.md`.
  - **Checkpoint 4.4b:** `ctest` + shelf checks pass, push, report Phase A complete, and pause.

---

### Phase B — Remaining Monolith Splits and Item 4 Close-Out

#### Step 4.5 — CLI Screen Split (`rc_os_commands.cpp`) and Calibration Wizard Extraction (`ao_rcos.cpp`)
- **Push 4.5a (`1` isolated `SC` commit + vehicle+station bench):**
  - Structural split of `src/cli/rc_os_commands.cpp` (`1,751` L) into `cli_hw_status.{h,cpp}` (fixing any surfaced stale `20dBm` print), `cli_sensor_eskf.{h,cpp}`, `cli_flight_log.{h,cpp}`, `cli_radio_gps.{h,cpp}`, and thin `rc_os_commands.cpp`.
  - **Checkpoint 4.5a:** Host gates, 4 Pico builds, `pre_push_gate.py --bench`, push, report, and pause.
- **Push 4.5b (`1` isolated `SC` commit + vehicle+station bench):**
  - Extract the 20 Hz Calibration UI state machine out of `src/active_objects/ao_rcos.cpp` (`1,365` L) into `src/cli/cal_ui_wizard.{h,cpp}`, leaving slim `ao_rcos.cpp`, and erase the completed `"RCOS / calibration wizard split"` deferral row on `AGENT_WHITEBOARD.md`.
  - **Checkpoint 4.5b:** Host gates, 4 Pico builds, `pre_push_gate.py --bench`, confirm any `docs/SCAFFOLDING.md` diff, push, report, and pause.

#### Step 4.6 — Structural Split of `calibration_manager.cpp`
- **Push class:** `1` isolated `SC` commit + vehicle+station bench.
- **Deliverables:** Drain `src/calibration/calibration_manager.cpp` (`1,226` L) into `cal_solvers_imu_baro.cpp`, `cal_solver_mag.cpp`, `cal_apply.cpp` (Tier 1 flight apply), and `cal_storage.cpp` (Tier 4 flash persistence), keeping `calibration_manager.h` intact. Pass Stage C zero-loss audit, confirm `firmware_paths.txt` update, and delete `calibration_manager.cpp`.
- **Checkpoint 4.6:** Calibration host tests + 4 Pico builds + `pre_push_gate.py --bench`, confirm any protected-doc diff, push, report, and pause.

#### Step 4.7 — Structural Split of `eskf.cpp`
- **Push class:** `1` isolated `SC` commit + vehicle+station bench.
- **Deliverables:** Keep `eskf.h`, `eskf_codegen.cpp`, math, and Core 0 scheduling unchanged. Drain `src/fusion/eskf.cpp` (`1,819` L) into `eskf_core.cpp`, `eskf_meas.cpp`, and `eskf_health.cpp`. Pass `banked_turn_10s` golden tests and Stage C zero-loss audit, confirm `firmware_paths.txt` update, and delete `eskf.cpp`.
- **Checkpoint 4.7:** ESKF/fusion golden host tests + 4 Pico builds + `pre_push_gate.py --bench`, confirm any protected-doc diff, push, report, and pause.

#### Step 4.8 — Retire Dead `*_legacy` Drivers and Split `radio_link_bench.py`
- **Push 4.8a (`0` compiled ELF change):** Verify zero references and delete `src/drivers/{icm20948,i2c_bus,gps_pa1010d,baro_dps310}_legacy.{h,cpp}` (`2,263` L); update `AGENT_WHITEBOARD.md`.
- **Push 4.8b (`1` `[gate]` commit + 2-board radio bench self-rot check):** Split `scripts/radio_link_bench.py` (`4,864` L) into `scripts/radio_link_bench/` submodules while keeping `scripts/radio_link_bench.py` as the CLI entry point and adding `scripts/radio_link_bench/` to `[gate]` in `scripts/ci/firmware_paths.txt`.
- **Checkpoint 4.8:** `radio_link_bench.py --self-check` + 2-board `pre_push_gate.py --bench` (`12/12 PASS`), push, report, and pause.

#### Step 4.9 — Final Item 4 Close-Out and Graphify Milestone
- **Push class:** Docs/graph close-out (`0` firmware).
- **Deliverables:**
  - Archive this plan to `docs/plans/historical/` and update `docs/plans/README.md` and `docs/CCSDS_REWORK_REGISTER.md`.
  - Confirm milestone update to `docs/PROJECT_STATUS.md` (`SESSION_CHECKLIST.md` item 13).
  - Run deterministic `graphify update .` and `scripts/graphify_curate.py`, report `.curate_flag.json`, push, and ask user approval for the scheduled `/graphify .` full AI semantic rebuild before FSK (`T1-0` / `T1-B`).
