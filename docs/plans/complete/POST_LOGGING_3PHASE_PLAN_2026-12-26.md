# Post-Logging 3-Phase Engineering Plan

**Date:** 2026-12-26 (revised 2026-12-27 after Review 1 in `docs/reports/2026-12-27_post-logging-3phase-plan-review.md`)  
**Status:** COMPLETE & ARCHIVED (`2026-12-28`): **Phase 1 COMPLETE** (`ba3c14d1`), **Phase 2 COMPLETE** (`23d21b4e`, benched on Feather `COM5`, Fruit Jam `COM7`, and Tiny 2350 `COM6`), **Phase 3 COMPLETE** (`72f4316c` + `0ae8b8c9`, benched `vehicle 4/4`, `station 4/4`, `radio-link 14/14`, live RF CFDP Class 2 forced-drop + USB SHA-256 parity + auto-erase verified)  
**Baseline:** Post-Logging Rework `0.20.0-dev` / `Starcom 0.3.0` (`bf1ac855` + `5a317fcf`)  
**Sequence:** Executes the post-logging whiteboard queue in reverse order: **Phase 1** (Retire live stand-in pyro firmware, run A5 PIO backup timer eval, & default to passive Estes) -> **Phase 2** (RP2350 Partitioning Stage 2B) -> **Phase 3** (CFDP Class 2 over Proximity-1 RF).

---

## 1. Why This Phase Order

```mermaid
flowchart LR
    P1["Phase 1\nRetire Live Stand-In Pyro,\nA5 Timer Eval & Passive Estes"] --> P2["Phase 2\nRP2350 Partitioning Stage 2B\n(Core 1 SRAM + ACCESSCTRL)"]
    P2 --> P3["Phase 3\nCFDP Class 2 (727.0-B-5)\nover Proximity-1 RF"]
```

1. **Phase 1 before Phase 2:** Live stand-in pyro actuation (`kPyroAvailable` in `DEV_MODE=ON`, Flight Director pyro actions/signals, and unconditionally compiled `pyro_edge_logger.{h,cpp}`) currently drives Catastrophic H1/H2/H3 rigor in `standards/SAFETY_CRITICAL_FILES.md` and leaves `R-39` / A5 open. Removing live stand-in pyro actuation, settling the A5 PIO backup timer disposition, and defaulting to passive Estes first gives Phase 2 a clean, accurate safety-critical file set and PIO2 ownership baseline.
2. **Phase 2 before Phase 3:** Stage 2B settles Core 1 SRAM placement, the `ACCESSCTRL.xip_main.CORE1 = 0` flash-isolation lock, and Core 0 WCET (`R-33`) headroom first. Phase 3 then builds CFDP Class 2 RF offload directly on the final core and timing layout.
3. **Zero rot while Phase 3 waits:** The `LogStore::read_session(id, offset, span)` seam stays exercised by `starcom::cfdp` Class 1 USB offload and host tests across Phases 1 and 2.

---

## 2. Locked-In Decisions & Scope Boundaries

| # | Topic | Decision |
|---|---|---|
| 1 | **Phase 1 pyro & timer boundary** | Remove live stand-in pyro actuation paths from default passive builds (`kPyroAvailable`, live pyro actions/signals) while **keeping passive config fields** in the profile schema (`profiles/*.cfg`, `mission_profile.h`, `generate_profile.py`, `config_wizard`, validated as disabled on passive builds) for future HPR. **PIO backup timers (`pio_backup_timer.{h,cpp}`, `pio/backup_timer.pio`) and `pyro_edge_logger.{h,cpp}` undergo a deeper evaluation in Step 1A (A5 / `R-39`) first**, with owner disposition at Decision Gate 1A before any timer code is kept, fixed, or retired. |
| 2 | **Default vehicle profile** | Switch the default generated vehicle profile from `profiles/rocket.cfg` to passive Estes (`profiles/passive.cfg`). |
| 3 | **Flight Director STARS migration** | Excluded from Phase 1. Keep as a separate later session on `AGENT_WHITEBOARD.md`. |
| 4 | **Phase 2 RP2350 boundary** | Target **Stage 2B** (Core 1 SRAM execution + fail-closed link-time zero-XIP gate + `ACCESSCTRL.xip_main.CORE1 = 0` + `PICO_FLASH_ASSUME_CORE1_SAFE = 1` + `R-33` profiling). TrustZone-M / `FORCE_CORE_NS` is ruled out on RP2350 A2 (`E3` breaks Non-Secure `PADS`/`GPIO_NSMASK` on A2 QFN-60; `FORCE_CORE_NS` is Core-1-only while Pico SDK pins USB to Core 0). `E27` rules out `BUSCTRL_BUS_PRIORITY` temporal bus arbitration across A2/A3/A4. Full Secure-mode Asymmetric Safety-Core / I/O-Core split (`2026-12-18` eval §8.3) is out of scope on this single IC; true physical separation stays on the future Gemini dual-MCU tier. |
| 5 | **Phase 3 RF offload safety gate** | CFDP Class 2 over Proximity-1 RF (`APID 0x01F`) uses two explicit state inputs matching `cfdp_usb_offload.cpp`: **(a) `FlightPhase`** in `{kIdle, kLanded}`, or **quiescent ground `kAbort`** (`markers.landing_ms != 0` after `abort_timeout_ms`, read-only — airborne `kAbort` and `kFault` refused; default behavior, future mission-profile configurable), **AND (b) `LoggerHsmState`** not actively recording (`IDLE` / `STOPPED` / `FULL`, never `ARMED` / `LOGGING` / `POST_LANDING`). Filestore Delete auto-erase stays gated strictly on CRC-valid `Finished OK` + `ACK(Finished)` + `FlightPhase::kIdle` + `LOGGER_HSM_IDLE` (never during `kAbort` or `kLanded`). |

---

## 3. MCU Resource Budget Check (`docs/HARDWARE_BUDGETS.md`)

Current post-logging baseline (`2026-12-24`): Vehicle Desk `366.6 KiB` Flash / `130.3 KiB` SRAM (`25.1%` of `520 KiB`); Vehicle Tiny `362.5 KiB` Flash / `129.6 KiB` SRAM (`24.9%`).

| Phase | Expected Flash Delta | Expected SRAM Delta | PIO / Bus Impact |
|---|---|---|---|
| **Phase 1 (Pyro Retire & Timer Eval)** | Small decrease (`-1` to `-5 KiB`, depending on 1A timer disposition) | Small decrease | `ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER` is already `OFF` by default (`CMakeLists.txt:31-35`); final `PIO_BUDGET.md` state follows Decision Gate 1A |
| **Phase 2 (Stage 2B)** | Neutral | `+20` to `+45 KiB` SRAM for Core 1 full call graph (drivers, SDK/libc callees, vector table, fault handlers; measured via `check_elf_budget.py`, well under `75%` warn ceiling) | Eliminates SDK multicore lockout pauses during NOR page programs (`<= 3 ms`) and sector erases (`30–400 ms`) |
| **Phase 3 (CFDP Class 2)** | `+8` to `+15 KiB` (`starcom::cfdp` Class 2 + RF bridge) | `+2` to `+4 KiB` fixed NAK/segment tables (zero heap, `--wrap=malloc`) | Post-flight RF traffic only; respects FSK (`2048 B`) and LoRa (`128 B` `kLoRaMaxPayload` or reconciled FIFO cap) and `Core0WcetTracker <= 9 ms` |

---

## 4. Phase 1 — Retire Live Stand-In Pyro, Evaluate PIO Backup Timers (A5), & Default to Passive Estes

### Step 1A: Deeper Evaluation & Decision Gate (Before Editing Firmware)
- **Stand-in pyro symbol & dependency walk (`SESSION_CHECKLIST` Item 5a):** Audit all ~63 files referencing `pyro`, `kPyroAvailable`, `HAS_PYRO`, `SIG_PYRO_FIRED`, `SIG_PYRO_INTENT`, `pio_backup_timer`, and `pyro_edge_logger`, classifying live actuation paths vs. passive future-HPR profile schema fields.
- **PIO backup timer deep-dive (A5 / `R-39`):** Inspect `src/safety/pio_backup_timer.{h,cpp}`, `pio/backup_timer.pio`, `src/safety/pyro_edge_logger.{h,cpp}`, `src/active_objects/ao_flight_director.cpp`, `docs/audits/EARLY_IMPL_REWORK_2026-08-31.md`, and `docs/hardware/PIO_BUDGET.md`:
  - Evaluate the countdown trigger design (launch-detected vs. ARM-started), hardware pin/PIO2 sharing with `pio_watchdog` and `rf_tx_kill`, and whether the PIO timer architecture is worth keeping for future HPR.
  - Review the open `R-39` defects: non-CLI ARM/DISARM hook parity, auto-DISARM/timeout cancel parity, `gpio_set_dir` after PIO disarm (`CW-X5-06`), fire-latch clear (`CW-X5-07`), and `pyro_edge_logger.{h,cpp}` unconditional compilation in field ELFs.
- **Decision Gate 1A (Owner Checkpoint):** Present findings and get owner disposition on:
  1. `pio_backup_timer.{h,cpp}` + `pio/backup_timer.pio` (**keep behind default-OFF WIP flag as-is**, **fix `R-39` defects and keep gated OFF**, or **retire**).
  2. `pyro_edge_logger.{h,cpp}` (**gate behind `ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER` + `DEV_MODE=ON`** or **delete**).

### Step 1B: Execute Approved Pyro & Timer Dispositions + Tests
- **Pre-edit flight-path canary (`SESSION_CHECKLIST.md`):** Run `python scripts/bench_sim.py` on unchanged `main` before editing `src/flight_director/`, `src/active_objects/ao_flight_director.cpp`, or `src/active_objects/ao_logger.cpp`.
- Execute the owner-approved Decision Gate 1A disposition for `pio_backup_timer` and `pyro_edge_logger` (ensuring `pyro_edge_logger` is never compiled into `DEV_MODE=OFF` field ELFs).
- Remove live stand-in pyro actions, callbacks, and signals from default passive vehicle builds (`flight_director`, `ao_flight_director`, `action_executor`, `go_nogo_checks`, `health_monitor`, `ao_logger`, `main.cpp`, and `board_*.h`), while keeping passive config fields in `mission_profile.h` / `profiles/*.cfg` validated as disabled (`0`) for future HPR.
- **Format 3 SEDS stability (`APID 0x015 LogEventTm`):** Keep enum numeric values `PYRO_FIRED_DROGUE = 1` and `PYRO_FIRED_MAIN = 2` stable so existing Format 3 logs remain decodable. If `tools/eds_codegen/rocketchip_packets.eds.xml` is edited (for example, marking them reserved), re-run `tools/eds_codegen/gen_eds.py` to regenerate `src/logging/log_ccsds_codecs_gen.{h,cpp}`, `docs/gcs/yamcs/mdb/rocketchip.xml`, and `scripts/log_format3_spec_gen.py`, and verify `eds_codegen_check` + `scripts_decode_flight_log_v3`.
- Update host tests (`test_action_executor`, `test_flight_director`, `test_flight_director_replay`, `test_eskf_fd_replay`, `test_go_nogo`, `test_guard_combinator`, `test_health_monitor`, `test_mission_profile`, `test_template_safety`).
- **Push-isolation hygiene (`SESSION_CHECKLIST.md` item 6b):** Because Step 1B touches `[isolate:safety-critical]` paths, push the safety-critical commit in its own isolated push.

### Step 1C: Default to Passive Estes Profile & Sync Bench Tooling
- Switch the default generated `src/flight_director/mission_profile_data.h` to passive Estes (`profiles/passive.cfg`), keeping `profiles/rocket.cfg` and `profiles/hab.cfg` valid as non-default templates with `HAS_PYRO 0` (or passive-validated schema).
- Update `scripts/bench_sim.py` and `scripts/audit/list_bench_sim_pass_tokens.py` to match the passive Estes flight sequence (no stand-in pyro fire assertions).
- Update `scripts/config_wizard/` validation and `scripts/config_wizard/tests/test_taxonomy.py` so passive profiles validate cleanly and no active pyro pin assignment is emitted.
- Update `scripts/audit/check_field_elf_symbols.py` and `scripts/ci/firmware_paths.txt` to match the approved file list.

### Step 1D: Safety Re-Scope, Docs, & Bench Gate
- Update `standards/SAFETY_CRITICAL_FILES.md` (re-scope H1/H2/H3 for passive vehicle default with zero live pyro actuation; sync Tier 2 rows with Decision Gate 1A).
- Update `R-39` (including its stale "on by default" title) in `docs/PROBLEM_REPORTS.md` and sync `docs/hardware/PIO_BUDGET.md` per Decision Gate 1A.
- Present exact verbatim diffs for any Hard-Protected docs needing sync (`docs/SAD.md`, `docs/SCAFFOLDING.md`, `docs/AO_ARCHITECTURE.md`) for owner approval.
- **Phase 1 Exit Gate:**
  - Zero live stand-in pyro actuation or `pyro_edge_logger` symbols in `build_flight_field` and `build_station_flight_field` (and `pio_backup_timer` verified absent from default/field builds or removed per Decision Gate 1A).
  - Pre-commit Gate 4 builds (`build_flight`, `build_flight_field`, `build_station_flight`, `build_station_flight_field`) **plus explicit manual `build_tiny` build** (`cmake --preset vehicle-tiny` + `check_elf_budget.py`) PASS.
  - Host `ctest -LE audit-cycle` PASS, `scripts/config_wizard/tests/test_taxonomy.py` PASS, `full_tree_clang_tidy.sh` clean, `lizard` `0/0`, `find_dead_code.py` clean, `check_elf_paths.py` / `check_field_elf_symbols.py` / `check_elf_budget.py` PASS.
  - Two-board push-gate bench PASS (`vehicle 4/4`, `station 4/4`, `radio-link 14/14`).

---

## 5. Phase 2 — RP2350 Partitioning Stage 2B (Core 1 SRAM + `ACCESSCTRL`)

Builds on the Stage 2A guardrails already on `main` (`54214706`: MPU `XN`, FSK `DMA_MPU`, Core 0 WCET tracker; `5936c04f`: 225 Hz ICM-20948 FIFO + `Core0WcetTracker`).

### Step 2A: Baseline Profiling (`R-33`, `BUSCTRL`) & Role/Call-Graph Design
- Measure current post-logging `eskf_runner_tick()` (`R-33`), `Core0WcetTracker`, `BUSCTRL_PERFCTR0..3` contention, and both `program_page()` and `erase_sector()` flash durations on Feather (`COM5`) and Tiny 2350 (`COM6`).
- If `R-33` still shows slow `eskf_runner_tick()` tails on Core 0, profile and bound the cause before Stage 2B cutover.
- **Decide Station/Relay Core 1 strategy (C-M4):**
  - *Recommended:* Scope `PICO_FLASH_ASSUME_CORE1_SAFE = 1` and `ACCESSCTRL.xip_main.CORE1 = 0` strictly to `ROCKETCHIP_JOB_VEHICLE` in `CMakeLists.txt` (zero risk to Station/Relay Core 1 idle loop, zero wasted SRAM on Station), **or** place Station/Relay's 4-line `wfe` wait in SRAM too so all 5 builds share one rule.
- **Decide Core 1 legacy WS2812 calls (C-M3):** Evaluate removing `status_led_set_mode()` / `status_led_update()` inside `core1_check_pause_and_reload()` (`src/core1/sensor_core1.cpp:643-650`), since `AO_LedEngine` on Core 0 already owns the WS2812 chain (`docs/AO_ARCHITECTURE.md`), avoiding pulling WS2812/PIO0 into Core 1 SRAM.

### Step 2B: Core 1 Flash-Read Removal, Full SRAM Placement, & Link-Time Zero-XIP Gate
- **Remove runtime flash reads from Core 1 (C-M2):** Move `calibration_load_into()` out of `core1_load_cal_or_defaults()` and `core1_check_pause_and_reload()` (`src/core1/sensor_core1.cpp:635-658`). Core 0 reads calibration from flash at boot and on save, stages it in an SRAM buffer, and signals Core 1 to copy from SRAM.
- **Authoritative link-time zero-XIP & zero-PSRAM checker (`scripts/audit/check_core1_no_xip.py`) (C-M3, C-M5):**
  - Build `check_core1_no_xip.py` as the **authority** for Core 1's complete call graph starting from `core1_entry` and the relocated Core 1 SRAM vector table.
  - Fail closed if **any** Core 1-reachable function, `.rodata` constant, `.data`/`.bss` symbol, or PSRAM symbol (`0x11000000`, which shares `XIP_MAIN`) resides in the XIP address window (`0x10000000..0x1FFFFFFF`).
  - Cover the full Core 1 transitive closure: `sensor_core1.cpp`, `i2c_master`, `icm20948`, `baro_dps310`, `gps_pa1010d`, `gps_uart`, `lwgps`, `cal_apply` (`calibration_apply_*_with`, `calibration_feed_*`), `eskf_runner_probably_flying()`, `mcu_temp_read_c()`, `imu_recover_policy`, Pico SDK callees (`hardware_i2c`, `hardware_uart`, `hardware_timer`, `pico_sync`, `pico_multicore`), libc helpers (`memcpy`, `memset`, float helpers), **and the SRAM vector table's exception / HardFault / `fault_protection` / `crash_record` handlers** so a Core 1 fault traps cleanly instead of locking up in flash.
- Wire `check_core1_no_xip.py` into pre-commit Gate 4 (for vehicle builds, or all builds per Step 2A choice) and verify `check_elf_budget.py` SRAM utilization across all 5 RP2350 builds (including explicit `build_tiny` check).

### Step 2C: Hardware XIP Lockout, SDK `flash_safe_execute()` Impact, & Concurrent I2C Proof
- After Core 1 starts, loads initial calibration from SRAM, and relocates its vector table to SRAM, clear `ACCESSCTRL.xip_main.CORE1 = 0` and set `ACCESSCTRL.lock.CORE1 = 1`.
- **Positive-control hardware proof (C-D2):** Prove on A2 silicon (Feather and Tiny 2350) that a `DEV_MODE` fault-injection probe attempting a Core 1 XIP read traps cleanly into the SRAM HardFault handler and records a fault, verifying `ACCESSCTRL.xip_main.CORE1 = 0` directly.
- **Enable `PICO_FLASH_ASSUME_CORE1_SAFE = 1` (C-M5):** This removes the SDK multicore lockout inside `flash_safe_execute()` across **all 6 callers**:
  1. `src/logging/sensor_page_store.h` (`TargetNorFlashBackend::program_page()` AND `erase_sector()`)
  2. `src/calibration/calibration_storage.cpp`
  3. `src/logging/radio_config_storage.cpp`
  4. `src/logging/flash_scratch.cpp`
  5. `src/logging/psram_init.cpp`
  6. `src/logging/flash_gate.cpp`
  Audit every caller for any implicit assumption that Core 1 is paused during its flash op.
- **Empirical `core1_i2c_pause()` A/B test (`TargetNorFlashBackend`):** Test on Feather and Tiny 2350 whether removing `core1_i2c_pause()` / `i2c_master_reset()` from `program_page()` and `erase_sector()` runs with `0` `i2c_abrt` errors and `0` IMU FIFO overflows when Core 1 executes from SRAM during live QSPI flash ops (verifying whether LL Entry 31 / R-17 was strictly a flash-lockout stall artifact or also a rail/EMI effect). Keep or remove `core1_i2c_pause()` based on that empirical measurement.
- Re-verify SPIN (`tools/spin/rocketchip_flash_protocol.pml`) against the updated flash-write protocol.

### Step 2D: OEM-Grounded Documentation, `MULTICORE_RULES.md` Audit/Deprecation, & Multi-Board Silicon Gate
- **Audit and potentially deprecate `docs/MULTICORE_RULES.md` (`2026-02-03`):** Instead of patching stale platform notes, audit every section of `docs/MULTICORE_RULES.md` against 1st-party OEM sources (`docs/hardware/datasheets/rp2350-datasheet.pdf` and `pico-sdk/`). Retire OEM restatements in favor of direct datasheet/SDK references, relocate any genuinely RocketChip-specific project rules (seqlock protocol, PIO program lifecycle, Core 1 SRAM/XIP contract) to their owning code or standards docs, and either deprecate `docs/MULTICORE_RULES.md` (updating `AGENTS.md`) or trim it strictly to non-OEM project rules.
- Present verbatim diffs for Hard-Protected docs (`docs/MULTICORE_RULES.md`, `AGENTS.md`, `standards/RP2350_ERRATA.md` — keeping `E3` cited strictly for Non-Secure `PADS` and `E27` for `BUS_PRIORITY`, plus noting the empirical A2 `ACCESSCTRL.xip_main.CORE1` verification — and `standards/SAFETY_CRITICAL_FILES.md`).
- Close the HIGH PRIORITY RP2350 partitioning whiteboard row once verified (noting Gemini dual-MCU remains the path for true physical separation).
- **Phase 2 Exit Gate:**
  - `check_core1_no_xip.py` PASS on all in-scope builds (`build_flight`, `build_flight_field`, plus explicit manual `build_tiny`; plus station builds if Step 2A puts station idle wait in SRAM).
  - Positive-control `ACCESSCTRL.xip_main.CORE1 = 0` clean SRAM fault trap proven on A2 Feather and Tiny 2350 silicon.
  - Live Format 3 logging + `Idle` sector erase on Feather `COM5` and Tiny 2350 `COM6` with `0` SDK Core 1 lockout pauses, `0` IMU FIFO overflows, `0` I2C errors, `Core0WcetTracker` within budget, and `100%` XTCE 1.2 decode parity.
  - Two-board push-gate bench PASS (`vehicle 4/4`, `station 4/4`, `radio-link 14/14`).

---

## 6. Phase 3 — CFDP Class 2 (`727.0-B-5`) over Proximity-1 RF

### 6.1 Dedicated Sub-Section: CCSDS Shelf, Navigator, & SANA Tooling Upgrade (Step 3A-0, Pure-Software)

Self-contained pure-software tooling upgrade (can run independently anytime before Step 3A; closes `C-M1` and removes CCSDS PDF redistribution/repo-bloat risk):

1. **Manifest-in-Git + Local Gitignored PDF Cache (Zero PDF Redistribution in Git):**
   - Stop tracking raw CCSDS `.pdf` binaries inside the Git repository (reclaims `~20.35 MB` and avoids copyright/redistribution issues on public repos).
   - Keep `starcom/standards/ccsds/shelf.json` in Git as the authoritative manifest (book ID, issue, color, canonical `ccsds.org` URL, SHA-256).
   - Add `verify_shelf.py --fetch` to download missing PDFs directly from `ccsds.org` into a gitignored local cache (e.g., `tools_external/ccsds_pdfs/` or gitignored `starcom/standards/ccsds/cache/`) and verify every file's SHA-256.
2. **Compact Navigator Index (SQLite FTS5 / Compressed Store):**
   - Replace the duplicated plain-text `standard.json` (`6.15 MB`) + embedded `index.html` (`6.47 MB`) with a single compact SQLite FTS5 database (or gzipped JSON) queried by `query_ccsds.py`, generating `index.html` locally on demand when a human opens the viewer.
   - Cuts Navigator size by ~6–8× while keeping `ctest` (`test_navigator.py`) and agent clause lookups fast.
3. **Two-Tier Shelf (Active Normative Tier + Optional Full Non-Silver Local Omnibus):**
   - **Tier 1 (Active `shelf.json`, ~21–25 books):** Add the missing active books (`727.0-B-5` CFDP Blue, `720.1-G-4` CFDP Green, `660.0-B-2` XTCE 1.2, plus `355.0-B-2` SDLS and `121.0-B-3` Compression as needed) so `verify_shelf.py`, `PICS.md`, `CONFORMANCE.md`, and `SHALL_MATRIX.md` stay focused and verified.
   - **Tier 2 (Optional Local Omnibus in `tools_external/ccsds_omnibus/`):** Support indexing all non-Silver, non-Yellow CCSDS books locally into SQLite FTS5 outside Git so agents can search the entire active CCSDS library with zero repo bloat.
4. **Lightweight SANA Collision Check & Official CCSDS XSDs (`sanaregistry.org`):**
   - Only if negligible (`< 1 MB` total, fetched via the same manifest/cache with zero network-registration overhead): pull official `.xsd` schemas (`876.0-B-1` SEDS, `660.0-B-2` XTCE) and the SANA CFDP checksum-type / SCID registries solely so codegen validates against official schemas and our local test IDs do not collide with officially allocated SANA numbers. Skip any SANA registry that adds maintenance weight without immediate local value.
5. **Phase 3 Pre-Coding Audit:**
   - Verify every CFDP clause and table citation (`§4.6.4`, ACK Table, NAK Table, Finished Table, Metadata Table) in this plan and `starcom/docs/CFDP_PICS.md` against the fetched `727.0-B-5` Blue Book before writing Class 2 code.
   - Update `starcom/docs/COVERAGE.md` (line 332 currently marks CFDP out of scope).

### 6.2 Step 3A: CCSDS `727.0-B-5` Class 2 Core in `starcom::cfdp`
- Trace the verified Blue Book state tables and PDU layouts (no invented retry layer).
- Extend `starcom/include/starcom/cfdp/pdu.h` and `starcom/src/cfdp/pdu.cpp` with `ACK` (EOF / Finished directive code + transaction status) and `NAK` (start/end scope + fixed-capacity segment request list) codecs.
- Implement `Class2Sender` and `Class2Receiver` in `starcom/include/starcom/cfdp/entity.h` and `entity.cpp`:
  - Zero heap (`STARCOM_HEAP_WRAP` / `--wrap=malloc`), zero vtables, `-Wstack-usage=1024`, sans-I/O.
  - Fixed-capacity missing-segment tracker + NAK coalescing.
  - Positive ACK timer & limit (for EOF and Finished), NAK timer & limit, and Transaction Inactivity timer.
  - Out-of-order segment retransmission via caller-supplied random-access chunks + existing out-of-order `ModularChecksum::update(offset, span)`.
- Add comprehensive unit tests in `starcom/tests/unit/test_cfdp.cpp` (dropped Metadata, dropped FileData ranges, dropped EOF, dropped Finished, duplicate/reordered PDUs, timer limit expiry, and `cfdp-py` wire-format interop).

### 6.3 Step 3B: Proximity-1 RF Binding (`APID 0x01F`) & Station Transparent Bridge
- Bind `Class2Sender` on Vehicle (`src/logging/cfdp_rf_offload.{h,cpp}` + `AO_Telemetry` / `AO_Logger` hooks):
  - **Two-input state gate (C-D1):** Permit read-only RF offload only when (`FlightPhase ∈ {kIdle, kLanded}` OR quiescent ground `kAbort` with `markers.landing_ms != 0`; airborne `kAbort` and `kFault` refused; default policy, configurable per mission profile later) **AND** `LoggerHsmState` is not recording (`IDLE` / `STOPPED` / `FULL`). Abort offload immediately if Vehicle arms or starts recording.
  - **Modem MTU reconciliation (C-m2):** Size outbound FileData PDUs dynamically to the active modem ceiling: FSK up to `kFskMaxFrameLength = 2048 B`, and for LoRa explicitly resolve the current mismatch between `prox_link_session.h` (`kLoRaMaxFrameLength = 248 B`) and `sx1276_lora.cpp` (`kLoRaMaxPayload = 128 B`) — either honor the `128 B` driver cap for LoRa PDUs or reconcile `kLoRaMaxPayload` and `ao_radio` buffers cleanly in one step.
  - Read payload slices via `AO_Logger_read_session(session_id, offset, buf, len)` (`O(1)` NOR access) with bounded per-tick work under `Core0WcetTracker`.
  - Enforce Filestore Delete auto-erase **only** after CRC-valid `Finished (NoError, DataComplete, RetainedSuccessfully)` **and** `ACK(Finished)` when `FlightPhase == kIdle` and `LoggerHsmState == LOGGER_HSM_IDLE`.
- Station transparent `APID 0x01F` relay: forward Vehicle <-> Host USB Space Packets for `APID 0x01F` cleanly without MAVLink re-encoding.
- Extend `scripts/cfdp_offload.py` with `--rf` Class 2 Receiver mode (driving NAK/ACK over Station USB, verifying modular checksum, and decoding output directly to SI CSV + `.ccsds` via `decode_flight_log.py`).

### 6.4 Step 3C: PICS, Navigator, & Live Two-Board RF Offload Bench
- Populate verified `CFDP-2S-*` Annex A rows in `starcom/docs/CFDP_PICS.md` and sync `starcom/docs/PICS.md`, `starcom/docs/CONFORMANCE.md`, and CCSDS Navigator (`evidence.json` -> `SHALL_MATRIX.md`).
- Run live Feather (`COM5`) <-> Fruit Jam (`COM7`) RF offload tests over FSK (`64k`, `128k`, `256k`) and LoRa fallback, including forced packet-drop NAK recovery, and verify byte-exact SHA-256 parity against direct USB offload.
- **Phase 3 Exit Gate:**
  - Starcom standalone `3/3 PASS` (`--wrap=malloc`, `-Wstack-usage=1024`), host `ctest` PASS (including `cfdp_rf_offload` and `ccsds_navigator_tests`), `verify_shelf.py` PASS (with `727.0-B-5` verified).
  - Live 2-board RF download with forced-drop NAK recovery + byte-exact SHA-256 match against USB offload + XTCE 1.2 decode parity.
  - Two-board push-gate bench PASS (`vehicle 4/4`, `station 4/4`, `radio-link 14/14`).
