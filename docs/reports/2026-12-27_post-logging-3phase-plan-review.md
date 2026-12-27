# Post-logging 3-phase plan review

- **Date:** 2026-12-27
- **Scope:** `docs/plans/active/POST_LOGGING_3PHASE_PLAN_2026-12-26.md` (uncommitted on disk, SHA-256 prefix `65f0a8645758`), checked against the code at `main` `bf1ac855`, `CMakeLists.txt`, `docs/HARDWARE_BUDGETS.md`, `docs/PROBLEM_REPORTS.md`, `standards/RP2350_ERRATA.md`, `docs/reports/2026-12-18_antigravity_rp2350-partitioning-eval.md`, and the CCSDS shelf (`query_ccsds.py --books`).
- **File status:** open for more reviews. This review uses the same form as `docs/reports/2026-12-21_ccsds-led-notify-bridge-plan-review.md`. Other reviewers add their reports to this file, so that the findings can be compared and the fixes applied in one place. This is an exception to the "frozen once written" rule in `docs/reports/README.md`. For the same reason the file name has no author (an exception to the `YYYY-MM-DD_<author>_<topic>.md` rule). Each reviewer adds a dated section with their name. Do not edit the section of another reviewer. Record decisions in the Disposition table at the end.

Labels: **[F]** fact (code, register, datasheet or book read). **[I]** inference (not measured or not verified).

---

## Review 1: Claude (Opus 5.5, Antigravity), 2026-12-27

### Major: decide before implementation

**C-M1. Phase 3: the CFDP book is not on the shelf.**
- [F] `727.0-B-5` is not in `starcom/standards/ccsds/`. `query_ccsds.py --books` does not list it. No PDF with `727` or `cfdp` in its name is in `starcom/` or `docs/`.
- [F] Step 3A starts with "Open `starcom/standards/ccsds/` `727.0-B-5` first". That step cannot start. The Phase 3 exit gate needs `verify_shelf.py` and the Navigator (`evidence.json` -> `SHALL_MATRIX.md`), and these cannot cover CFDP rows without the book.
- [F] The cite "Tables 5-6 (`ACK`), 5-8 (`NAK`)" comes from `starcom/docs/CFDP_PICS.md:37`. The same PICS gives EOF = Table 5-5 (line 30), Finished = Table 5-7 (line 31) and Metadata = Table 5-9 (line 27).
- [I] The §5.2 order is EOF, Finished, ACK, Metadata, NAK. With that numbering, ACK is probably Table 5-8 and NAK is probably Table 5-10. The §4.6.4 cite is also not verified.
- [F] `starcom/docs/COVERAGE.md:332` still says CFDP is "out of scope for IVP 0–25".
- **Fix:** add a Step 3A-0: put `727.0-B-5` on the shelf and index it in the Navigator. Then check the table and clause cites in the plan and in `CFDP_PICS.md` against the book. Update `COVERAGE.md`.

**C-M2. Phase 2: Core 1 reads calibration from flash at run time.**
- [F] `core1_check_pause_and_reload()` calls `calibration_load_into(local_cal)` when Core 0 asks for a reload (`src/core1/sensor_core1.cpp:635-637`). `core1_load_cal_or_defaults()` also loads from flash (line 657-658).
- [I] With `ACCESSCTRL.xip_main.CORE1 = 0`, the reload read traps.
- **Fix:** Core 0 reads the calibration from flash and gives it to Core 1 through SRAM. Add this to Step 2B.

**C-M3. Phase 2: the Step 2B SRAM placement list is not complete.**
- [F] Core 1 also calls `calibration_feed_*` and `calibration_apply_*_with` (`sensor_core1.cpp:224-242`, `:335-373`), `eskf_runner_probably_flying()` (line 470), `status_led_set_mode()` / `status_led_update()` (WS2812, line 643-650), `rc::mcu_temp_read_c()` (line 713) and `imu_recover_policy`. It includes `safety/fault_protection.h` and `safety/crash_record.h`.
- [I] The Core 1 call graph also reaches Pico SDK code (`hardware_i2c`, `hardware_uart`, `hardware_timer`, `pico_sync`, `pico_multicore`) and libc (`memcpy` and others). Step 2B names none of these.
- [I] Moving the vector table is not enough. The handlers that the table points to (HardFault and the fault-protection path) must also be in SRAM. If they stay in flash, the Step 2C trap test locks up Core 1 and does not give a clean fault record.
- **Fix:** list the full call graph, including SDK, libc and the fault handlers. Make `check_core1_no_xip.py` the authority for the list.

**C-M4. Phase 2: the station role is not covered.**
- [F] On the station and relay roles, Core 1 runs a non-terminating idle wait (`sensor_core1.cpp:776-780`). Core 1 registers as a lockout victim in every role (line 760-761).
- [F] Both roles build from one source list (`CMakeLists.txt`).
- [I] If `PICO_FLASH_ASSUME_CORE1_SAFE = 1` goes into station builds while the idle loop runs from flash, a station flash write can crash Core 1.
- [F] Step 2B checks SRAM use on "all 5 RP2350 builds". The Phase 2 exit gate runs `check_core1_no_xip.py` only on the 3 vehicle builds.
- **Fix:** scope the flag and the `ACCESSCTRL` lock to the vehicle role, or put the station idle path in SRAM too. Make the exit gate match the choice.

**C-M5. Phase 2: Step 2C points at the wrong place for the lockout.**
- [F] `src/logging/target_nor_backend.h` holds only `core1_i2c_pause()` / `core1_i2c_resume()` (lines 79, 89, 107, 116). It has no multicore lockout. The lockout is inside the SDK `flash_safe_execute()`.
- [F] The flag also changes every other `flash_safe_execute()` caller: `calibration_storage.cpp`, `radio_config_storage.cpp`, `flash_scratch.cpp`, `psram_init.cpp`, `flash_gate.cpp`, and the store write path (`sensor_page_store.h`).
- [F] The plan speaks of "`<= 3 ms` NOR page programs" only. `TargetNorFlashBackend::erase_sector()` (line 100-119) uses the same path.
- [I] PSRAM is mapped at `0x11000000`, inside the XIP_MAIN window. With the lock, Core 1 cannot touch PSRAM. Step 2B checks only functions and `.rodata`.
- **Fix:** name the SDK lockout as the item to remove. List all `flash_safe_execute()` callers in the change impact. Cover sector erase in the measurements. Make `check_core1_no_xip.py` also check Core 1 data symbols (`.data`, `.bss`, PSRAM sections).

### Medium

**C-D1. Phase 3: the ground-state gate mixes two state machines.**
- [F] `STOPPED` is `LOGGER_HSM_STOPPED` (`src/active_objects/ao_logger.cpp:534`, `:860`). It is not a `FlightPhase`.
- [F] `FlightPhase` has `kIdle`, `kArmed`, `kBoost`, `kCoast`, `kDrogueDescent`, `kMainDescent`, `kLanded`, `kAbort`, `kFault` (`src/flight_director/flight_state.h:39-51`).
- [F] The USB offload already gates on two inputs: `logger_is_idle && ground_state` (`src/logging/cfdp_usb_offload.cpp:161-165`).
- **Fix:** write the gate as `FlightPhase ∈ {kIdle, kLanded}` AND logger not recording. Decide what to do in `kAbort` and `kFault`.

**C-D2. Phase 2: two erratum cites need new wording.**
- [F] E3 is about Non-secure PADS / `GPIO_NSMASK` on A2 QFN-60 (`standards/RP2350_ERRATA.md:359`). E27 is the `BUS_PRIORITY` wrong-wire (line 380). The 2026-12-18 evaluation uses E27 only against bus-priority isolation (line 103).
- [F] Decision 4 lists E27 as a reason against TrustZone-M / `FORCE_CORE_NS`. Step 2A says "confirming Erratum E3 does not break Secure-mode `xip_main.CORE1` gating". E3 does not cover `xip_main`.
- **Fix:** cite E3 for Non-secure PADS only and E27 for bus priority only. Make the Step 2C positive-control trap the proof for `xip_main.CORE1`.

**C-D3. The title does not match the order.**
- [F] The title and §1 say "`3 -> 2 -> 1`". The plan runs Phase 1 -> Phase 2 -> Phase 3.
- **Fix:** change the title, or say what the old numbers mean.

**C-D4. Phase 1: process steps are missing.**
- [F] Step 1B edits `src/flight_director/`, `ao_flight_director.cpp` and `ao_logger.cpp`. `docs/agents/SESSION_CHECKLIST.md` (flight-path canary) needs `python scripts/bench_sim.py` before these edits.
- [F] Many Step 1B files are in `[isolate:safety-critical]`. Checklist item 6b needs a push of their own.
- [F] `LogEventId` has `PYRO_FIRED_DROGUE` = 1 and `PYRO_FIRED_MAIN` = 2 (`tools/eds_codegen/rocketchip_packets.eds.xml:98-99`). After an EDS edit, `src/logging/log_ccsds_codecs_gen.h` and the decoder (`scripts/decode_flight_log.py`) must be generated again.
- [F] The backup timer is already compiled out by default (`CMakeLists.txt:31-35`, `:810-812`). "Frees PIO2 state machines" in §1 gives little.
- **Fix:** add the canary, the push split and the code generation to Step 1B. Change the §1 reason.

### Minor

- **C-m1. `build_tiny` is not built at commit.** Pre-commit Gate 4 builds `build_flight` and `build_station_flight` (and the field images). The Phase 2 exit gate check on `build_tiny` must run from a different place.
- **C-m2. Two LoRa sizes.** The 248 B in Step 3B is `kLoRaMaxV3FrameLen` (`src/drivers/sx1276_regs.h:200`). The current LoRa path uses `kLoRaMaxPayload` = 128 B (`sx1276_regs.h:198`; `src/active_objects/ao_radio.cpp:486-501`). Choose one.
- **C-m3. Checklist drift (out of plan scope).** `docs/agents/SESSION_CHECKLIST.md` item 6 says the radio bench writes a note "after a full 12/12 run". `docs/PROJECT_STATUS.md:13` records `radio-link 14/14`.
- **C-m4. R-39 title drift (out of plan scope).** The R-39 title in `docs/PROBLEM_REPORTS.md:113` still says "on by default". The same row records the default-OFF gate (`d28bc09f`).

### Correct in the plan

[F] All named files exist. `check_core1_no_xip.py` and `cfdp_rf_offload.{h,cpp}` are new files that the plan creates. The budget values match `docs/HARDWARE_BUDGETS.md:76-78`. Commits `54214706` and `5936c04f` exist. `ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER` defaults to `OFF` and needs `ROCKETCHIP_DEV_MODE` (`CMakeLists.txt:31-35`, `:806-812`). `pyro_edge_logger.cpp` compiles in every build (`CMakeLists.txt:548`, `:758`). `mission_profile_data.h` is generated from `profiles/rocket.cfg` today. All 9 named host tests exist. 63 files refer to pyro or the timer (the plan says about 65). The open R-39 items match the plan. The bench counts match `docs/PROJECT_STATUS.md` (`vehicle 4/4`, `station 4/4`, `radio-link 14/14`). `kApidCfdp = 0x01F` (`src/logging/log_ccsds_codecs_gen.h:30`). `LogStore::read_session()` and `AO_Logger_read_session()` exist. The Proximity-1 `Maximum_Frame_Length` limit of 2048 octets matches `starcom/include/starcom/ccsds/mac.h:149`.

---

## Disposition

One row per finding. Add the IDs from other reviews. Fill "Decision" and "Fixed in" as items close.

| ID | Raised by | Same as | Decision | Fixed in |
|---|---|---|---|---|
| C-M1 | Claude | | Accepted — expanded into dedicated §6.1 (Step 3A-0: manifest-in-Git + gitignored PDF cache, SQLite FTS5 Navigator, two-tier shelf adding `727.0-B-5`/`720.1-G-4`/`660.0-B-2`, lightweight SANA/XSD check, pre-coding CFDP audit, `COVERAGE.md`) | `POST_LOGGING_3PHASE_PLAN_2026-12-26.md` §6.1 |
| C-M2 | Claude | | Accepted — Core 0 reads calibration from flash and stages `calibration_store_t` in SRAM for Core 1 | `POST_LOGGING_3PHASE_PLAN_2026-12-26.md` Step 2B |
| C-M3 | Claude | | Accepted + refined — `check_core1_no_xip.py` is authoritative over full transitive closure (incl. SDK, libc, SRAM vector table + fault handlers); evaluate removing legacy Core 1 `status_led_*` calls in Step 2A | `POST_LOGGING_3PHASE_PLAN_2026-12-26.md` Steps 2A–2B |
| C-M4 | Claude | | Accepted — explicit Step 2A Station/Relay role scope choice (recommended: Vehicle-only `PICO_FLASH_ASSUME_CORE1_SAFE` + `ACCESSCTRL`) and aligned exit gate | `POST_LOGGING_3PHASE_PLAN_2026-12-26.md` Steps 2A, 2D |
| C-M5 | Claude | | Accepted + refined — named SDK `flash_safe_execute()` lockout, listed all 6 callers + `erase_sector()`, added PSRAM/data checks to `check_core1_no_xip.py`, added empirical `core1_i2c_pause()` A/B test | `POST_LOGGING_3PHASE_PLAN_2026-12-26.md` Steps 2B–2C |
| C-D1 | Claude | | Accepted — two-input RF gate (`FlightPhase ∈ {kIdle, kLanded}` AND `LoggerHsmState` not recording; explicit `kAbort`/`kFault` rule) | `POST_LOGGING_3PHASE_PLAN_2026-12-26.md` §2, Step 3B |
| C-D2 | Claude | | Accepted — `E3` cited for Non-Secure `PADS` only, `E27` for `BUS_PRIORITY` only, Step 2C trap test as direct proof for `xip_main.CORE1` | `POST_LOGGING_3PHASE_PLAN_2026-12-26.md` §2, Steps 2C–2D |
| C-D3 | Claude | | Accepted — removed `3 -> 2 -> 1` from title, explained reverse whiteboard order in header | `POST_LOGGING_3PHASE_PLAN_2026-12-26.md` title, §1 |
| C-D4 | Claude | | Accepted — added `bench_sim.py` pre-edit canary, `[isolate:safety-critical]` push split, EDS regen note, updated §1 PIO2 wording | `POST_LOGGING_3PHASE_PLAN_2026-12-26.md` §1, Step 1B |
| C-m1 to C-m4 | Claude | | `C-m1` accepted (explicit manual `build_tiny` gate in Phase 1 & 2); `C-m2` promoted to Step 3B LoRa `128 B` vs `248 B` reconciliation; `C-m4` folded into Step 1D (`R-39` title); `C-m3` noted out of plan scope (`SESSION_CHECKLIST.md` `12/12 -> 14/14`) | `POST_LOGGING_3PHASE_PLAN_2026-12-26.md` Steps 1D, 2D, 3B |
