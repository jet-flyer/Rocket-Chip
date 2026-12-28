# RocketChip Project Status

**Last Updated:** 2026-12-28 (Post-Logging 3-Phase Plan CLOSED and archived: Passive Estes default, RP2350 Stage 2B Core 1 SRAM + `ACCESSCTRL`, CCSDS 23-book SQLite FTS5 shelf, CFDP Class 2 over Proximity-1 RF, 2-step erase + storage readout, and Antigravity safety hooks). Earlier 11-25 through 11-27 range: see CHANGELOG 2026-11-27-002.

## Post-Logging 3-Phase Plan CLOSED (2026-12-28)

Completed Phases 1–3 (`d725233b..5f0ea9d8`, archived at `docs/plans/complete/POST_LOGGING_3PHASE_PLAN_2026-12-26.md`; full summary in `CHANGELOG.md` `2026-12-28-001` and `starcom/CHANGELOG.md` `2026-12-28-001`):

- **Phase 1 — Passive Estes default & stand-in pyro retirement (`ba3c14d1`, `7aa43ed6`):** Retired live stand-in pyro actuation from default builds; evaluated PIO backup timers (`R-39` kept opt-in `OFF`; `pyro_edge_logger` gated behind `DEV_MODE AND ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER`); defaulted vehicle profile to passive Estes (`profiles/passive.cfg`); re-scoped `standards/SAFETY_CRITICAL_FILES.md` H1–H3.
- **Phase 2 — RP2350 Partitioning Stage 2B (`23d21b4e`, `19beef1b`):** Placed full Core 1 call graph, vector table, and fault handlers into SRAM across all roles (`cmake/memmap_core1_sram.ld`), enforced fail-closed by `scripts/audit/check_core1_no_xip.py` (Gate 4 + `ctest`); locked `ACCESSCTRL.xip_main/xip_qmi` against Core 1 with `PICO_FLASH_ASSUME_CORE1_SAFE=1` (verified live on Feather A2, Fruit Jam A4, and Tiny 2350 A2 including `q -> x` XIP trap, bench key `6b7e770ddb36`); removed `core1_i2c_pause()` from `TargetNorFlashBackend`; seqlocked `g_bestGpsFix`; archived `docs/deprecated/MULTICORE_RULES.md`.
- **Phase 3 — CCSDS shelf/Navigator/SANA, CFDP Class 2 over Proximity-1 RF, 2-step erase, & hooks (`72f4316c..a0c54eaa`):** Converted `starcom/standards/ccsds/` to manifest + gitignored PDF cache (`~30.5 MiB` Git reduction, 23 Tier 1 books, `2.47 MiB` SQLite FTS5 `standard.sqlite`, SANA snapshot + `SpaceSystem.xsd`, `build_omnibus.py`); shipped zero-heap `starcom::cfdp` Class 2 (`727.0-B-5 §4.6.4` ACK/NAK/timers) and Proximity-1 `APID 0x01F` RF offload (`src/logging/cfdp_rf_offload.{h,cpp}`, `ao_telemetry.cpp`, Station transparent USB relay, `scripts/cfdp_offload.py`) with two-input ground gate (quiescent ground `kAbort` read-only), live forced-drop NAK recovery matching USB SHA-256 byte-for-byte, read-only download + storage usage readout / almost-full advisory + explicit two-step TTY erase, and `.agents/hooks.json` (`AGENTS.md` auto-include + `PreToolUse` Class A/B/C & Hard-Protected guard).

**Stage close (2026-12-28):** Full-tree `clang-tidy` clean (`120/120` authored `src/` files warning-gated, `lizard 130 files: fail=0 review=0 exempt=2`). Arch-doc drift fixed (`docs/SAD.md:925`, `docs/SCAFFOLDING.md:229`). Dead-code inventory: `docs/audits/DEAD_CODE_INVENTORY_2026-12-28.md` (`No findings`, `116/116/116`; `survey_test_subjects.py`: `0` true orphan tests). Scratch review (`tools/scratch/`): `i2c_bare_test` (`2026-05-22`) and `protected_hook` (`2026-06-28`) carry `_PURPOSE` (flagged >4 months for owner keep/delete). Dual-toolchain: native Windows ran `1,501/1,501` `ctest` + 2-board push-gate benches (`flight-a0c54eaa`: `vehicle 4/4`, `station 4/4`, `radio-link 14/14`; firmware tree `b50f5d4ba788`, bench key `c98af48a8a49`); WSL not exercised this milestone. Graphify `.curate_flag.json`: `flag: "ATTENTION"` (`drift_extra: 50`, `drift_missing: 50` — owner decides if `/graphify .` runs next).

**Next:** RocketChip "Under the Hood" architecture & CCSDS-to-code guide/wiki (`AGENT_WHITEBOARD.md` Next Up), plus open backlog tracks (Flight Director STARS migration, ESKF/IMU fusion modernization `R-59`, outdoor `915 MHz` RHCP range/roll walk `T1`/`T9`, full post-FSK standards audit).

## Phase 2 Flight Logging Rework CLOSED (2026-12-25)

Completed Phases 0–7 of the clean-slate Format 3 flight logging rework (`0b92453a..e534c14e`, archived at `docs/plans/complete/LOGGING_REWORK_PLAN_2026-12-24.md`; subsystem guide in `src/logging/README.md`), replacing Stage 6 LittleFS/PCM/PSRAM logging with append-only 256 B CRC-32 `SPG1` v3 NOR pages carrying CCSDS Space Packets:

- **SEDS `876.0-B-1` codegen, XTCE `660.0-B-2` parity, STARS HSM, & SPIN proof (`0b92453a`, `bafd21bb`, `8cca01d3`):** Added fail-closed `check_elf_budget.py` (`__flash_binary_end < kFlashLogStart`); built XSD-validated `tools/eds_codegen/` emitting C++20 codecs (`APID 0x010`–`0x016`), `docs/gcs/yamcs/mdb/rocketchip.xml`, and `scripts/log_format3_spec_gen.py`; generated `FlightLogger` HSM via STARS (`tools/stars_logger/`), added vtable-free `NorFlashLogStore<Backend>` (`O(1)` `read_session()`), `profiles/validation.cfg`, and SPIN `5/5` LTL (`errors: 0`).
- **225 Hz ICM-20948 FIFO, clean `AO_Logger`, legacy retirement, & CFDP Class 1 (`5936c04f..25fd702e`):** Added hardware-agnostic lock-free SPSC `RawSampleRing` (~4.6 KiB SRAM), 225 Hz ICM-20948 hardware FIFO (`17 B` I2C invariant preserved), and Stage 2A `Core0WcetTracker` (`<= 9 ms`); moved all NOR page programs/erases out of `AO_Logger` into `qv_idle_bridge()` (`target_nor_backend.h` + watchdog scratch mid-flight reset recovery); decoupled `AO_Telemetry`; deleted 15 legacy Stage 6 files and 6 superseded tests (`-5,485` LOC, reclaiming **~198.5 KiB SRAM**); shipped zero-heap `starcom::cfdp` (`727.0-B-5` Class 1 + Closure, `CFDP_PICS.md`, `cfdp_usb_offload.{h,cpp}`, `scripts/cfdp_offload.py`).
- **Wrap, policy, & architecture-doc sync (`3a44d332`, `e534c14e`, 2026-12-26):** Published `src/logging/README.md` (Mermaid pilot), added `docs/agents/IRREVERSIBLE_ACTIONS.md` (Class A/B/C policy), retired `tools/scratch/tiny2350_bringup/`, and synced `docs/SAD.md`, `docs/SCAFFOLDING.md`, `docs/AO_ARCHITECTURE.md`, and `docs/PROJECT_STATUS.md`.

**Stage close (2026-12-25):** Full-tree `clang-tidy` clean, `check_function_size_lizard.py` (`0 fail / 0 review`), `find_dead_code.py` `No findings` (`115/115/115`), Starcom standalone `3/3 PASS`, host `ctest -LE audit-cycle` `1,506/1,506 PASS`, 5/5 RP2350 builds + ELF gates PASS (`build_flight`, `build_flight_field`, `build_tiny`, `build_station_flight`, `build_station_flight_field`). Push-gate bench PASS (`vehicle 4/4`, `station 4/4`, `radio-link 14/14`; firmware tree `7b859b71db56`; bench key `539702534604`). Live Format 3 silicon verified on Feather `COM5` (1.44 MiB mid-flight reset recovery, `14,384/14,384` XTCE 1.2 packets, `226.92 Hz` / `0` gaps) and Tiny 2350 `COM6` (no PSRAM, `Hardware: 9/9 OK`, `226.91 Hz` / `0` gaps / `858/858` XTCE 1.2 packets).

**Next:** Post-logging queue on `AGENT_WHITEBOARD.md` (retire stand-in pyro & default to passive Estes profile, RP2350 Partitioning Stage 2B, CFDP Class 2 over RF).

## FSK Continuous Bitstream & Proximity-1 PICS Overhaul CLOSED (2026-12-17)

Completed Stages 0–5 and Track P (`P1`+`P2`) of the FSK overhaul (`774666ad..47011a8a`, archived at `docs/plans/historical/FSK_BITSTREAM_PICS_OVERHAUL_PLAN_2026-12-16.md`), promoting continuous `211.2-B-3` FSK (`sx1276_fsk` + `PIO1` DMA + `PIO2 SM3` HW kill) to primary RF bearer with runtime `OD-3` LoRa fallback:

- **Stage 3 (`44f5b80f..6bd9395e`):** Generated `8`-rate `2..256 ksym/s` FSK catalog with `DS Table 7` guards (`tools/fsk_catalog/gen_fsk_catalog.py`), `211.0-B-6 §B1.2.6` rate codes + `OD-3` FSK/LoRa switch (`comm_catalog_map.{h,cpp}`), `<= 2 dBm` hard Part 15 lock (`kErrRegulatoryLocked`), and SRAM-batched SIMD `K=7` Viterbi (`scripts/stage3_fsk_bench.py`: `36/36` PASS, `300 s` `64k/32k` soak `0` CRC errors; `docs/reports/2026-12-17_fsk-stage3-acceptance.md`).
- **Stage 4a & 4b (`da86975a..0a729a26`):** Wired `211.0-B-6 §5` TAI/CUC time correlation + `APID 0x002 DiagTm` + Yamcs XTCE parity (`scripts/stage4a_time_bench.py`: `11/11` `< 1 ms`, `-154..+163 us`), and zero-heap `LDPC(2048,1024)` + 64-bit CSM decoder (`scripts/stage4b_fec_bench.py`: `18/18` PASS across `G1..G6`, selecting default `K=7, r=1/2`; `docs/reports/2026-12-17_fsk-stage4b-fec-bench.md`).
- **Track P & Stage 5 (`dfadc678`, `2daebbb0`, `47011a8a`):** Closed `211.0-B-6 §5`, I/O notices/queues, source SCID/PCID validation, and multi-SPDU P-frames (`182/196` Supported, `11/11` `211.2-B-3` Supported), published Master PICS (`starcom/docs/PICS.md`), rebuilt CCSDS Navigator (`evidence.json` -> `SHALL_MATRIX.md`), and closed `2026-11-29` SX1276 audit items (`D-1..D-9`, `B-U1..B-U14`).
- **Bumped Off-Plan To-Dos (`AGENT_WHITEBOARD.md`):** Outdoor `T1` range walk + `T9` RHCP roll check (`211.1-B-4 4` / `OD-2`) and optional Teensy 4 wire `DCLK` capture (`211.1-B-4 6.3–6.4`) remain tracked as open follow-ups.

**Stage close (2026-12-17):** Full-tree `clang-tidy` clean (`115/115` authored `src/` files warning-gated, `lizard fail=0 review=0`). Arch-doc drift clean (`SAD.md`, `SCAFFOLDING.md`, `AO_ARCHITECTURE.md`). Dead-code inventory: `docs/audits/DEAD_CODE_INVENTORY_2026-12-17.md` (`0` true dead code; `3` Class 1 `DEV_MODE`/`R-39`-held files; `3` stale local `build_flight/` `.obj` files). Scratch review (`tools/scratch/`): `i2c_bare_test` (`2026-05-22`), `protected_hook` (`2026-06-28`), and `tiny2350_bringup` (`2026-11-21`) all carry `_PURPOSE` (recommend keep). Dual-toolchain: native Windows ran `1,584/1,584` + `pre_push_gate.py --bench` PASS (`vehicle 4/4`, `station 4/4`, `radio-link 14/14`; firmware tree `0635f2053b85`, bench key `09f8b0abf746`); WSL not exercised this milestone. Graphify `.curate_flag.json`: `flag: "ATTENTION"` (`50` `drift_extra`, `36` `drift_missing`, `stale_docs: None`, `promote_sources: None` — owner decides if `/graphify .` runs next).

**Next:** Post-FSK follow-ups on `AGENT_WHITEBOARD.md` (Stage 12B Linux GCS / Part 97 unlock / ESKF mag Jacobian / bumped outdoor `T1`+`T9` walk).

## Post-Item-4 Safety PRs CLOSED (2026-12-14)

Closed out `C-M4`, whole-menu `[debug]` (`q`) field gating, and the post-Item-4 full AI `/graphify .` semantic rebuild ahead of FSK bring-up (`T1-0`/`T1-B`; `R-39` PIO backup timer remains `HELD`). Full 30-commit work record: `docs/reports/2026-12-14_gemini_item4-phase-b-wrapup-record.md`.

- **PR 1 (`53fff8be`, `C-M4` — ARM-bypass & `cmd_seq` duplicate guard):** Routed radio `ARM`/`DISARM`/`ABORT` (`vehicle_cmd_dispatch.{h,cpp}`, `ao_telemetry.cpp`) and vehicle USB MAVLink `ARM_DISARM`/`FLIGHTTERMINATION` (`usb_gcs_bridge.{h,cpp}`, `gcs_mavlink.{h,cpp}`, `ao_telemetry.cpp`) through `AO_FlightDirector_process_command()` (`command_handler_validate()`, `eskf_runner_end_mahony_startup()`, `kAbortTriggered`, `AO_Notify_post_prearm_fail()`), enforced `!ROCKETCHIP_DEV_MODE` `usb_arm_inhibit` on USB MAVLink ARM, replaced the `MAV_RESULT_UNSUPPORTED` mismatch with `MAV_RESULT_ACCEPTED`/`DENIED`, added exact-SDU duplicate suppression in `vehicle_handle_cmd_sdu()`, and aligned `scripts/radio_link_bench` (`ACK_CMD_RE`) to accept sequenced `[CMD] DENIED (seq=N)` when Vehicle is `IDLE`. Verified: `1,508/1,508` host `ctest`, `231/231` `--self-check`, 4 Pico builds + `check_elf_paths.py OK`, `full_tree_clang_tidy.sh` clean, and 2-board gate bench `PASS` on `flight-53fff8be` (`4/4` Vehicle, `4/4` Station, `12/12` Radio Link, key `c5b3b190f4db`).
- **PR 2 (`c8d60583` — whole `[debug]` menu gating & Vehicle `debug o` runtime gate):** Wrapped `[main] -> q`, `MenuId::kDebug`, and all `kDebug*` handlers behind `#if defined(ROCKETCHIP_DEV_MODE)` (`test_cli_engine_field`: `38` items, `0` debug entries), required runtime `v` (`inject_allowed()`) on Vehicle `debug o` (`kForceTxTimeout`), updated `radio_link_bench` (`_set_vehicle_dev_mode`) to toggle `v` around `step_forced_tx_timeout()`, and logged an Advanced Settings follow-up row on `AGENT_WHITEBOARD.md`. Verified: `1,508/1,508` host `ctest`, `231/231` `--self-check`, 4 Pico builds + `check_elf_paths.py OK`, `full_tree_clang_tidy.sh` clean, 2-board gate bench `PASS` on `flight-c8d60583` (`4/4` Vehicle, `4/4` Station, key `818dd968a2b3`), and standalone `radio_link_bench.py --mcu-reset 12/12 PASS`.
- **Graphify semantic rebuild & consolidated work record (`6f76ea5d`, `400de9eb`):** Built the post-Item-4 knowledge graph on `c8b1f07b` (`503` files, `3,818` nodes, `7,678` undirected edges, `331` communities), tracked verification baseline `graphify-out/gemini-build-2026-12-14/`, hardened `scripts/graphify_curate.py` (`0` drops/restores/drift), and consolidated `CHANGELOG.md` `2026-12-14-001` with `docs/reports/2026-12-14_gemini_item4-phase-b-wrapup-record.md`.

**Stage close (2026-12-14):** Full-tree `clang-tidy` clean (`115/115` authored `src/` files warning-gated via `check_warning_gate_coverage.py`). Build-system audit `P1-A..P6` clean. Architecture-doc drift check fixed (`docs/AO_ARCHITECTURE.md` stale `byte_pump` reference replaced; `docs/SAD.md` and `docs/SCAFFOLDING.md` clean). Dead-code inventory: `docs/audits/DEAD_CODE_INVENTORY_2026-12-14.md` (`0` true dead code; `6` stale local `.obj` files removed from `build_flight/`). Scratch review (`tools/scratch/`): `i2c_bare_test` (`2026-05-22`) and `protected_hook` (`2026-06-28`) flagged >4 months with `_PURPOSE` present — recommended keep (`tiny2350_bringup` active `2026-11-21`). Dual-toolchain: native Windows ran `ctest 1,508/1,508` + 2-board gate benches; WSL Linux-FS path not exercised this milestone and not forced. Graphify `.curate_flag.json` clean (`0` stale docs, `0` promote sources, `0` drift).

**Next:** Optional review of Graphify Surprising Connections / Suggested Questions, then FSK pivot (`T1-0` / `T1-B`).

## Pre-FSK Item 4 CLOSED (2026-12-14)

Pre-FSK Item 4 close-out plan (`docs/plans/historical/ITEM4_BOOK_SUBLAYERS_AND_SPLIT_PLAN_2026-12-10.md`, Phase A `a7eaeb20..bde78698`, Phase B + Wrap-Up `1f5ce082..bcbd3476`, plus Step `4.9` close-out) is complete and verified on hardware (`flight-f25eaafe`; optional Step `4.4c` live Yamcs bridge deferred to the upcoming GCS refresh pass):

- **Phase A — CCSDS sublayers, telemetry split, & Yamcs XTCE prep (Steps 4.0–4.4b):** Aligned `starcom::ccsds` to book sublayers (`fop1`/`farm1`, `SpacePacketEndpoint<MaxPaths>`, `spdu`, `frame_sublayer`, closing `R-52`/`R-47`/`DLL-168`), retired `byte_pump.{h,cpp}` into 5 focused `src/starcom_adapt/` modules with `T1-A` `BearerTimingProfile`, split `ao_telemetry.cpp` (`1,883 -> 1,008` LOC) and retired `telemetry_encoder.{h,cpp}` (`T1-H`), replaced little-endian SDUs with big-endian `rc_sdu_codecs.{h,cpp}` (`0x001` `NavTm`, `0x003` `CmdTc`, `0x006` typed `CmdAck`) using `301.0-B-4 §3.2` CUC L2+L1 timestamps (`standards/TIME_STANDARD.md`), and verified XTCE `660.0-B-2` (`rocketchip.xml`) against live Yamcs `5.14.0`.
- **Phase B — Non-RF monolith splits & legacy cleanup (Steps 4.5a–4.8b):** Split `rc_os_commands.cpp` (`cli_hw_status`, `cli_sensor_eskf`, `cli_flight_log`, `cli_radio_gps`), extracted 20 Hz `cal_ui_wizard.{h,cpp}` from `ao_rcos.cpp`, drained `calibration_manager.cpp` (`cal_apply`, `cal_storage`, `cal_solvers_imu_baro`, `cal_solver_mag`), drained `eskf.cpp` (`eskf_core`, `eskf_meas`, `eskf_health`) with expanded multi-sensor 24-state golden replay tests (`643e5f29`), removed 4 dead `*_legacy` driver pairs (`2,263` LOC), and split `scripts/radio_link_bench.py` into the `scripts/radio_link_bench/` package.
- **Wrap-Up Items 1–6 (`e1779aa6..bcbd3476`):** Updated bench profiles/expectations (`board_profiles.json`, `HARDWARE.md`), fixed cal wizard/mag coverage/baro cancel/clang-tidy findings (`6d12857f`, `83a47b35`, `facabce3`, `9c5296aa`), added DW_apb_i2c `bitbang_stop()`/`STOP_DET`/wake-gap fixes (`320b75dd`; `R-75` PA1010D warm-reset/mid-session dropout kept `open`), defaulted noisy radio/`[SC]` debug prints OFF behind `SC trace` (`550712ce`, `0588efef`, `f25eaafe`), verified physical calibration (`Passed: 4`, `0x3E`) + live Part B/C CLI menus, filed `R-76`/`R-77`, and logged deferred passes (GCS refresh, RCOS/CLI polish pass, CCSDS native diagnostics, ESKF 3-axis mag Jacobian evaluation).
- **Final Item 4 Verification:** Host `ctest 1,506/1,506 PASS`, `radio_link_bench.py --self-check 231/231 PASS`, `full_tree_clang_tidy.sh` clean, 4 Pico role/field builds + `check_elf_paths.py OK`, and 2-board gate bench `PASS` on `flight-f25eaafe` (Vehicle `4/4`, Station `4/4`, Radio Link `12/12`, bench key `7f5b14856a6f`).

**Next:** Optional review of Graphify Surprising Connections / Suggested Questions, then FSK pivot (`T1-0` / `T1-B`).

## Pre-FSK Item 3 CLOSED (2026-12-09)

Pre-FSK Item 3 close-out plan (`docs/plans/historical/ITEM3_CLOSEOUT_PLAN_2026-12-09.md`, commits `88aec133`..`d5366356`) is complete and verified on hardware:

- **CCSDS tooling & process (Step 0):** Local 18-PDF CCSDS shelf (`verified 18/18, 0 silver`), `query_ccsds.py` / `build_navigator.py` (`test_navigator.py 6/6`), `ccsds-review` skill, `docs/plans/{active,deferred,historical}/`, `tools/stars_prox/spec/`, and `R-46`/`R-72` bench script fixes.
- **Prox-1 chart & split RX/TX `COMM_CHANGE` (Step 1):** Typed `MacChartEffects` (`9d8db0f0`), real `No_Frames_Pending`, and split RX/TX `COMM_CHANGE` removing `COMM_CHANGE echo` (`e7c49ed7`, closing `X30`/`R-37`/`R-55`/`R-56`/`R-57`/`R-71`/`R-74`).
- **`AO_Radio` HSM & full-MODE gates (Step 2):** 4-state `AO_Radio` QEP HSM (`8006d055`, SX1276 Errata 2.3), `SET_RADIO_CONFIG` via `COMM_CHANGE` (`b8c6eea3`, `J27`/`R-68`), and `211.1-B-4` Tables 3-2/3-3 gates across every `MODE` with Relay bench (`eb6d5b7e`, `R-45`).
- **Reconnect, `CARRIER_LOSS_TIMER`, & time-first LOS (Step 3):** Chart-wired `E83`/`PA4`/`E85`/`PA1_S80`, `updateCarrierLossTimer` 4-condition load + reset (`R-58`), `J26` and `J10 Dev 3` removed (`c8ed6437`, `2b1e8b44`), `MissionProfile::los_timeout_s = 7.0 s`, `S80` boot reconnect replacing `PA6`, and `station_arm_sparse_plcw` removed (`c7bdb8e8`).
- **Link-loss UX & close-out cleanups (Step 4–Step 5b):** MAC/Annex D driven `AO_RfManager` / `AO_Radio` UX (`4b3d964c`, `W13`/`J23`), Step 5a mini coding-standards fixes (`389dbdbc`), and post-reboot CDC reopen + `133.0-B-2 §4.1.3.4.3.4` seq resync (`d5366356`).
- **Rule 6 Level-2 Regression:** Starcom MinGW `3/3 PASS`, Host `ctest 1513/1513 PASS`, `radio_link_bench.py --self-check 231/231 PASS`, extended 2-board bench `37/37 PASS` (`flight-389dbdbc`), push-gate `12/12 PASS` (`flight-d5366356`, key `fb0d163698a2`); `26` PRs closed/archived in `docs/PROBLEM_REPORTS.md`.

**Next:** **Item 4** (`docs/CCSDS_REWORK_REGISTER.md` — `byte_pump.cpp`, `ao_telemetry.cpp`, and `WORKING_HERE.md` monolith splits plus SEDS `876.0-B-1` / `301.0-B-4` evaluation), followed by a full AI semantic `/graphify` rebuild before FSK (`T1-A` / `T1-B`) begins.

## Tiny 2350 Phase 1 CLOSED (2026-11-24)

Tiny 2350 (PIM721) bring-up on the main codebase, with logging as-is (RAM ring, CLI flush only). Merged to `main` as `b4b3b40c` (2026-11-23) from `grok/tiny2350-main`. Plan: `docs/plans/TINY2350_AND_LOGGING_PLAN_2026-11-21.md` (Phase 1 is sections 1-9). Delivered: the Tiny board pack, status-LED backend, and radio/pyro capability gates (Phase A); no radio SPI access on radio-less boards; IMU full scale and a 2 ms IMU I2C budget from the board pack; IMU re-init only on stuck lines or 50 failed reads; PSRAM boot check only where the pack fits it; baro publishes only new DPS310 conversions. Gate bench on the merge push: vehicle 2/2, station 4/4 (firmware tree `dabb68457f10`).

**Stage close (2026-11-24):** full-tree clang-tidy clean after removing dead `--wrap` reboot wrappers from the unbuilt `src/drivers/i2c_bus_legacy.cpp` (the link flags were removed 2026-09-03 in `6dcea56e`; LL Entry 50). Build-system audit P1-A..P6 clean. Dead-code inventory: `docs/audits/DEAD_CODE_INVENTORY_2026-11-24.md`. Dual-toolchain: the Windows path ran host ctest 1044/1044 and the gate benches; the WSL path has not run since the previous milestone and was not forced.

**Next: Phase 2**, the flight-logging refactor for every board, ending with a Tiny re-verification on the new logs (plan sections 10-21). Starts from `main` when scheduled. The local worktree `Rocket-Chip-tiny-main` was removed 2026-11-28 (Phase 1 content is already on main). Not yet covered: I2C quiesce on SDK-initiated reboots (picotool reset interface, 1200-baud reset), which has been off since `6dcea56e`.

## RC_OS rework sittings 0–5 MERGED (2026-09-08)

Table-driven vehicle/station consoles + catalog v0 on `main` from `grok/rcos-rework`. Plan: `docs/plans/RCOS_REWORK.md`. **Classified, not implemented** leftovers are labeled in that plan and on `AGENT_WHITEBOARD.md` § RC_OS classified leftovers (address or remove). Starcom vehicle-console over the link and radio-settings OTA are other workstreams.

## L2-P5 Cycle 4 — itinerary COMPLETE; walk WB CLOSED; overlay remediates MERGED

Owner-led file-by-file semantic walk of in-scope `src/` + `include/` firmware
(**121 / 121** itinerary leaves). Observations **WN-001–WN-327** in
`docs/audits/l2p5_manual_walk/L2P5_WALK_FINDINGS.md`. **Reviewed, not certified.**

**Walk WB closed 2026-08-17.** **Disposition Phases 3–4 closed 2026-08-24** on `main`
(CHANGELOG `2026-08-23-002` owner-chunk; `2026-08-24-002` Grok+Claude overlay;
wrap `2026-08-24-003`). Combined overlay: `L2P5_GROK_CLAUDE_OVERLAY.md`. Log:
`L2P5_DISPOSITION_LOG.md`. Rem WB deleted. Worktree `grok/l2p5-disposition` removed.

**Still open (later sittings, on `AGENT_WHITEBOARD.md`):** first-flight prod strip of
test/inject, leftover sittings (HAB `EMERG_DEPLOY`, PIO WDT,
Estes vs station ARM, Tiny 2350 pin map), codegen audit, early-impl table (RC_OS
sittings 0–5 closed; classified leftovers remain). Sitting 6 RF skipped (WN-100).
**Next:** those rows when scheduled; Stage 17 tapered buildup; L2-P10 CLA-RBM when
scheduled.

## Stage O plan — verification vs `.cursor/plans/stage_o_*` (IVP gates)

**✅ Stage O workstream (vehicle + shared OPT‑IVP‑01/02/05) closed 2026-04-29.** All in-scope gates met; evidence in [runbook](baselines/stage_o_hw_verification_2026-04-28.md) §Closure + logs below.

**Runbook (commands + checklist):** [docs/baselines/stage_o_hw_verification_2026-04-28.md](baselines/stage_o_hw_verification_2026-04-28.md)

(Standards-audit Stage-O-subset citation removed 2026-05-13. The previously cited file `standards/STANDARDS_AUDIT_2026-04-28.md` was deleted 2026-04-27 by commit `3e89e10` (revert of unauthorized Cursor edits; owner-reviewed; the deleted file was a 27-line summary that duplicated content already in the runbook linked above). Stage O standards substance is preserved in the runbook. Future Stage-O re-verification would land as a dated audit in `docs/audits/` per the file-location policy in `standards/AUDIT_GUIDANCE.md`.)

Automated checks: **788/788** `ctest --test-dir build_host` PASS; firmware `cmake --build build` rocketchip PASS; vehicle **`bench_sim` 2/2 PASS** on COM7 (re-run 2026-04-29; ~6.5 s).

| Plan [GATE] | Status | Notes |
|---------------|--------|--------|
| OPT-IVP-01: ctest; MPU stress (GDB); HW fault blink both cores; SPIN; standards docs | **CLOSED** | SPIN **11/11**. Shared fault/MPU in tree. **Row 10:** **`scripts/opt_ivp01_row10_dualcore_watch.gdb`** log `build/row10_ivp01_watch_2026-04-27.log` — both cores Thread, **CFSR/HFSR/SHCSR = 0** (see **`MULTICORE_RULES.md` §MPU**). Tier‑1 **`soak_gdb.gdb`** sensors **PASS** (earlier session). Optional stack demo: **`docs/FAULT_INJECTION.md`**. |
| OPT-IVP-02: host tests; init soak; CLI; seqlock / `station_idle_tick` | **CLOSED** | Same scope — **788/788 host** PASS; **`bench_sim` 2/2** confirms vehicle CLI path exercised. |
| OPT-IVP-05: UD doc + CLI `s` + long soak (plan) | **CLOSED** | Doc + **`s`** CLI; Tier‑1 soak **optional** post-refactor — same [runbook](baselines/stage_o_hw_verification_2026-04-28.md) rules. |
| Global (L36) project bar: both scripts + long soak | **N/A (Stage O scope)** | **Station** not required for this O workstream. **Soak** as above — **not** mandatory for every minor change. **Vehicle** `bench_sim` green. |
| `picotool` / flash | **OK** | Clean load verified (`--ser` vehicle). |

## Current Phase

**Stages 1-14 COMPLETE** — Notification Engine + Display Decoupling

8-phase migration: main.cpp 3384→706 lines (79% reduction). All subsystems extracted into own modules/AOs with explicit interfaces. Council-reviewed (5 personas). All phases HW verified on Feather RP2350.

**RC_OS consolidation complete:** Callback indirection eliminated (15→5), CLI files renamed to rc_os_* convention, calibration wizards converted to non-blocking async state machine in AO_RCOS (20Hz tick-driven). Idle bridge reduced to watchdog + ESKF + WFI.

**Done this stage:**
- sensor_seqlock.h, led_patterns.h (shared headers)
- sensor_core1.cpp (Core 1 sensor loop module)
- eskf_runner.cpp (ESKF fusion module, stays in idle bridge)
- AO_FlightDirector completed (owns FD HSM, guard eval, Go/No-Go)
- AO_Logger completed (owns ring buffer, flight table, FusedState)
- AO_LedEngine priority compositor (6 layers, Core 1 vitality check)
- health_monitor.cpp (centralized health state, called from FD at 10Hz)
- cli_commands.cpp (display/command handlers extracted from main.cpp)
- cal_hooks.cpp (calibration cross-core protocol)
- docs/AO_ARCHITECTURE.md (inventory, event flow, signal catalog)

**Post-Stage 13 side items (2026-04-06):**
- AO signal audit: wired SIG_PHASE_CHANGE, SIG_RADIO_STATUS, SIG_PYRO_FIRED. Removed 3 dead signals.
- Flash layout portability (flash_layout.h, PICO_FLASH_SIZE_BYTES)
- Flight log metadata header (64B FlightLogHeader)
- Passive ejection mission profile (profiles/passive.cfg)
- Code comments audit: 76 files, 213 lines net reduction, 6 buried action items surfaced
- PIO timer values wired from MissionProfile, Mahony ARM termination, radio ownership to AO_Radio

**WMM2025 update (2026-04-07):**
- Replaced expired IGRF13 table with WMM2025 (valid 2025-2030)
- Three-component tables: declination + inclination + intensity
- Default location in Mission Profile for no-GPS mag heading
- Stage 3D (3-axis mag model) defined in IVP.md

**Stage 3D: 3-Axis Magnetometer (2026-04-07):**
- IVP-99 through IVP-102 complete. IVP-103 (station GPS push) deferred.
- update_mag_3axis(): 6 sequential scalar updates, magnitude gating
- Auto-enable on mag cal + WMM field (GPS/stored/default position)
- WMM position persisted in cal storage v4
- 610/610 host tests. HW verified.

**Stage 7 Take 2 (2026-04-07):**
- IVP-62a–d, 64, 65 complete. Station→vehicle ARM over LoRa verified.
- QGC direct USB: connected, HSI responsive, recovers from stutters.
  Remaining instability needs USB protocol analysis (Stage 13 polish).
- Root cause found: QGC MAVLink bytes triggered CLI commands (flash erase crash).
  Fixed with 0xFD lockout + CDC buffer 1024B + CRLF disable + 10ms timeout.

**Stage 14 (2026-04-10):**
- IVP-113–118 complete. AO_Notify intent layer with 5 per-category typed enums, priority resolver, direct-call output backends (no vtable per P10 Rule 9; originally cited as JSF Rule 170 which was a misreading — corrected 2026-05-07 to the actual governing standard).
- All 5 direct LED callers (FD, CLI, Radio, Health, LedEngine seqlock) rewired through the intent API. LedEngine slimmed to 3-layer pure display driver.
- Core 1 vitality check moved to AO_HealthMonitor primary + LedEngine fallback (Council A1 defense-in-depth). Fixes Stage 13 gap.
- Latent QP use-after-free bug fixed (LL Entry 35) — `AO_LedEngine_post_pattern()` had stack-local events passed to `QACTIVE_POST` since Stage 7, worked by luck until IVP-117 stack usage exposed it.
- 669/669 host tests. Council-reviewed. HW verified via GDB memory inspection. SPIN 11/11 unchanged. NOTIFY_CONTRACT.md with IVP-118 verification amendment.

**Stage 16B bench validation COMPLETE (2026-04-17):** Vehicle + station both passed 30-min flight-binary integration soaks on hardware with council-required T=0 preconditions (RegVersion readback, identity strings, SPI error counter, per-AO ring-index activity proxy). All bench IVPs closed except IVP-132a.5 which produced a characterization result (not gate) confirming the RadioScheduler-sync issue, deferred to Stage 16C.

**Stage 16C COMPLETE (2026-04-18):** Station runtime decoupling (IVP-140/141 station_idle_tick for GPS + MCU temp), MCU die-temp pipeline (142a driver, 142b-1 hysteresis FSM, 142b-2 HealthCritical byte, 142b-3 persistence + phase-gated critical_fault), **station HealthMonitor parity** (142c — capability-masking lets station run the same health pipeline as vehicle; `[FAIL]` vs `[N/A]` distinction for uninstalled sensors; evaluate_gps startup-race fix), Tiny 2350+/Pico 2 board scaffolding (143 with `#error` bring-up guards), `cmd_station_*` decoupling audit (144, clean), exit gate (145). 724/724 host tests, bench_sim 2/2 PASS, vehicle + station 5-min soaks PASS.

**Station verification symmetry follow-ups (IVP-146/147, landed same session 2026-04-18):** `scripts/station_bench_sim.py` ships a 3-test regression detector parallel to vehicle `bench_sim.py` (boot/main-menu, Hardware Status [N/A] presentation, Health pipeline populated) plus QP assertion scan; self-test 3/3 PASS. `tools/spin/rocketchip_station.pml` covers the station tracked-command RX/ACK/retry protocol with 2 properties (P_TERMINATION liveness + P_NO_DOUBLE_CLEAR safety); both PASS. Combined SPIN count is now 10/10 (8 vehicle + 2 station). Vehicle SPIN re-verified unchanged.

**Stage L COMPLETE (2026-04-18):** LED/notification polish — AP-parity color swaps (ARMED red, cal gyro/level yellow-blink, pre-arm fail yellow double-flash, boot rainbow), beacon-overlay composition layer with two orthogonal flags (beacon_auto preserves state color +white, beacon_manual forces pure white). Vehicle CLI `b` key + GCS `MAV_CMD_USER_1` both publish `SIG_BEACON_MANUAL`. Pre-arm-fail pure-helper auto-clear (`include/rocketchip/prearm_fail_ticks.h`, host-testable). Boot-init rainbow with min-visibility gate (essential on warm resets where ESKF+IMU are ready before Notify ticks). Two new driver modes (MODE_ALTERNATE for beacon overlays, MODE_DOUBLE_FLASH for pre-arm fail). Full-tree JSF-AV rule-1 sweep decomposed 5 latent over-threshold functions that had accumulated silently since they were written (pre-commit hook only gates staged files; `src/dev/**` whitelisted alongside `src/cli/**`). SESSION_CHECKLIST item 17 added to catch future accumulation at milestone close. 755/755 host tests (up from 724), 4 builds clean, SPIN 7/7, bench_sim 2/2+3/3. Station→vehicle end-to-end roundtrip for manual beacon not verified: vehicle-side resolver chain proven via GDB `set var beacon_manual=true`, but live radio test showed vehicle `rx_count=0` due to the pre-existing RadioScheduler TX-window sync issue.

**Stage T COMPLETE (2026-04-22):** RF link manager architecture. Three batches landed:

- **Batch A** (`acd399d`): IVP-T11 SX1276 register hygiene (RegLna, RegModemConfig3) + IVP-T12 manual sweep.
- **Batch B** (2026-04-21/22 chain ending `5adb878`): IVP-T14 `AO_RfManager` — ACQ→Tentative→Track→TrackDegraded state machine, anchored station TX to vehicle RxDone, α-filtered anchor estimate, forced-ACQ on prolonged silence. Pure state-machine helpers in `src/safety/rf_link_health.h` (32 host tests). SPIN model with 5 LTL properties (all pass). IVP-T14a MAV_CMD newest-wins dedupe (ARM safety-class excluded). IVP-T14b retry instrumentation with per-command-class counters. IVP-T14d wrap: aggressive retry 8×250 ms, ARM/DISARM from dashboard (no key overlap), vehicle-lost notify wiring, FD pre-arm aggregator reads AO_RfManager state.
- **Batch C** (`9f0e04a`): IVP-T14c live retry indicator on dashboard CMD row (Try N/9, ACK Nms, FAILED). IVP-T13 (LQ-adaptive retry) deferred to post-CCSDS-rework at `8fdf951` — parametric tuning on top of a command-layer we've already marked as STOP-GAP.

Stage T surfaced and fixed RP2350-E2 silicon erratum boot deadlock via `PICO_SW_SPIN_LOCKS_NO_EXTEXCLALL=1` (commits `e5fd105`, `45ab8a7`). Also marked LL Entry 25 SUPERSEDED and corrected 791 host-test rot from long-stale flash-layout constants.

All Stage T code done. Three scope-bench rigor items (ACK-path timing + α PDF, station LDO rail under retry-storm, station RX-window baseline vs Batch A) dropped from plan — council-approved beyond what's practical for our bench setup. N=100 Wilson 95% CI was an instrumentation-bound non-result; formally deferred to re-measure under the eventual CCSDS command-layer rework.

**Post-Stage-T whiteboard triage (2026-04-22 evening):** Closed 4 of 6 High-priority items in one session. CMake now auto-picks `adafruit_fruit_jam` when `ROCKETCHIP_JOB_STATION=1` (prevents Frankenstein builds). New `docs/FLASHING.md` centralizes flash method + multi-board chip-serial targeting + Board/Firmware Verification Checklist — obsoletes six scattered memory files that had a swapped chip-serial ↔ board mapping causing repeated wrong-board flash incidents. New `standards/RP2350_ERRATA.md` compliance matrix (28 errata: 1 active-attention E2, 2 SDK-handled E11/E12, 1 audited-clean E9, 24 not-applicable) with E2 incident log for R-1/R-2 trigger path tracking. Watchdog recovery machinery fully removed — SDK watchdog was gone at IVP-90 but the dead recovery module was still producing false-positive `[WARN] WATCHDOG REBOOT` banners on warm reboots; live behaviors (launch_abort safety flag, ESKF runaway-restart brake) migrated to flight_director.cpp and new src/fusion/eskf_brake.cpp. User Guide gained a Safety State Model section (flight hold / safe mode / launch abort). A4-silicon procurement note captured for future Feather HSTX orders (fixes E9).

**Build-system audit (2026-04-23):** Six-phase structured cleanup of `CMakeLists.txt` + `test/CMakeLists.txt` after a broken `ud_benchmark` target went undetected for 2+ weeks. Code delta: `src/` shrunk by ~1,161 lines (dead watchdog machinery + `ud_benchmark.cpp` deletion), tests by ~97 lines, firmware `.text` ~740 bytes smaller across all 4 configs (GCC optimization side-effect from SYSTEM-classifying vendored include paths). `ROCKETCHIP_BUILD_DEV_TOOLS` hierarchy introduced to gate stage-bounded diagnostics behind explicit opt-in. 14 source files reconnected to `-Wpedantic` coverage after drifting outside `ROCKETCHIP_SOURCES` for months. CMake minimum bumped 3.13 → 3.25. New `docs/BUILD_SYSTEM_AUDIT.md` (296 lines) with 7 check categories, guardrails list, and append-only incident log. `docs/agents/SESSION_CHECKLIST.md` item 16 added. Baseline artifacts captured under `docs/baselines/build_audit_2026-04-23/` for future audit diff-reference.

**Startup init follow-up (2026-04-26):** Removed redundant second `i2c_bus_init()` call on healthy boots. `init_hardware()` now retries I2C init only if early bring-up failed. Hardware-verified on vehicle bench path; startup calibration behavior preserved.

**R-5 stdio removal CLOSED at Level-3 (2026-05-17):** Full `<stdio.h>` retirement from `src/*.cpp`. Cycle 2 of the four-cycle plan ([`parsed-soaring-popcorn.md`](../../.claude/plans/parsed-soaring-popcorn.md)). Project-side log infrastructure (`include/rocketchip/rc_log.h`) provides `rc::rc_log` (CDC log channel), `rc::rc_snprintf` (buffer-bound formatter), `rc::strbuf` (append-format helper) — one shared printf-style parser, three sinks. Council 2026-05-17 (NASA/JPL + ArduPilot + Professor + Cubesat, unanimous): parser-extract framing chosen over std::format-style alternative. Pre-commit Gate 1 upgraded to unconditional rejection of `<stdio.h>` in `src/*.cpp`; allowlist file deleted. Standards updates: `CODING_STANDARDS.md` Ground-tier stdio relaxation retired; `DEBUG_OUTPUT.md` examples switched to `rc::rc_log`. Audit-suite Level-3 regression evidence: 6/6 cold-restart bench_sim, 863/863 host ctest (+36 since pre-R-5 covering rc_snprintf + strbuf), SPIN_OK_31, station dashboard live + RF Link TRACK 100%, vehicle preflight 9/9 GO. PROBLEM_REPORTS R-5 + R-2 (absorbed) both moved to `closed`. Side-fixups landed alongside: GPS UART sticky-baud handler (CR1220 backup battery), HW_GATE_DISCIPLINE Rule 2 cable-reseat retired, ROCKETCHIP_OS doc drift fixes, dashboard hint string corrected.

**Next:** Cycle 3 (station GPS cold-boot fix) — R-5 prereq cleared; ready when a session picks it up. Cycle 4 (L2-P5 JSF AV walk + L2-P10 CLA-RBM re-collection) waits for Cycle 3. Stage 17 (Field Testing — DEFERRED, awaits airframe + launch window), Stage 18 (Field Tuning — awaits flight data). Remaining High priority: IVP-T13 LQ-adaptive retry + Stage T 95% first-try re-baseline — both explicitly deferred pending CCSDS command-layer rework. Station/vehicle pre-commit discipline items (classification-awareness, role-awareness, hook-portability into tracked scripts/hooks/) tracked in AGENT_WHITEBOARD.md. Build-system audit follow-ups: tier consolidation 4→2 COMPLETE 2026-05-13 via R-25-exec (single flight binary per role with runtime test-mode gating per `docs/decisions/BENCH_TIER_DEPRECATION_2026-05-13.md`); first toolchain-version audit run completed.

## Completed

*Per-IVP detail in [IVP.md](IVP.md).*

| Stage | IVPs | Verified | Summary |
|-------|------|----------|---------|
| 1: Foundation | 01-08 | 2026-02-04 | Build, LED, NeoPixel, USB CDC, debug macros, I2C bus, heartbeat |
| 2: Single-Core Sensors | 09-18 | 2026-02-06 | IMU, baro, multi-sensor polling, calibration (gyro/level/6-pos), CLI |
| 3: Dual-Core | 19-30 | 2026-02-07 | Core 1 launch, atomics, spinlock, FIFO, doorbell, seqlock, sensor migration, USB/flash stress, MPU stack guard, watchdog |
| 4: GPS Integration | 31-33 | 2026-02-08 | PA1010D on Core 1, outdoor fix validated, CLI integration |
| Standards Audit | — | 2026-02-08 | 249 rules, 90% compliant, 25 accepted deviations. See `standards/STANDARDS_AUDIT_2026-02-07.md` |
| D3 Refactoring | — | 2026-02-09 | main() 992→65 lines, core1_entry() 367→15 lines. Tick-function dispatcher pattern. Binary unchanged |
| Automated Audit | — | 2026-02-09 | clang-tidy 127 checks, 1,251 findings across 10 files. See `docs/audits/CLANG_TIDY_AUDIT_2026-02-09.md` |
| IVP Code Strip | — | 2026-02-09 | main.cpp 3,623→1,073 lines (70% reduction). Binary 198,144→155,648 bytes (-21.4%). 2 deviations resolved |
| I2C Recovery Fix | — | 2026-02-10 | Fixed peripheral corruption in bus recovery (LL Entry 28). Probe-first detection, SCL/SDA improvements. 386K reads, 0 errors |
| Non-blocking USB | — | 2026-02-10 | Firmware runs without terminal. Boot banner deferred to first connect. Soak verified: 536K reads, 0 errors |
| Phase M: Mag Cal | IVP-34–38 | 2026-02-10 | Full magnetometer calibration: data structures, LM ellipsoid solver, CLI wizard, Core 1 live apply + heading. 4 commits, all HW verified |
| Phase M.5: Wizard | — | 2026-02-10 | Unified 5-step calibration wizard with NeoPixel feedback. Core 1 cal feeds (no I2C contention). Raw mag data in seqlock for recalibration. All 5 steps HW verified including full mag cal (300 samples, 81% coverage, RMS 2.499 uT) |
| I2C Bypass Mode | — | 2026-02-10 | ICM-20948 mag access migrated from I2C master to bypass mode (ArduPilot approach). Eliminates bank-switching race, master stall, disable/enable corruption. HW verified with GPS on bus: mag cal 300 samples, RMS 0.878 uT |
| 5: ESKF (partial) | IVP-39–44b | 2026-02-13 | Vec3/Quat/Mat math libs, ESKF propagation, replay harness, baro/mag/ZUPT measurement updates, WMM declination table (wired into mag update). 155/155 host tests pass. HW verified: stationary |
| 5: ESKF GPS | IVP-46 | 2026-02-18 | GPS position/velocity measurement updates. UART-first transport detection, P covariance reset fix, interrupt-driven ring buffer, ESKF init NeoPixel. Outdoor validated: Fix=3 Sats=12 HDOP=0.90. 60s soak: bNIS 0.00–2.13. 173/173 host tests |
| 5: Mahony AHRS | IVP-45 | 2026-02-19 | Independent attitude estimator integrated in main.cpp. Running at 200Hz alongside ESKF. Mdiv cross-check in CLI `s`/`e` output. 187/187 host tests pass. HW verified |
| ESKF divergence fix | — | 2026-02-19 | Silent ICM-20948 zero-output detection: accel magnitude guard in core1_read_imu() + velocity sentinel in healthy(). 60s soak: max bNIS=3.81, max vel=0.077 m/s, 0 errors |
| GPS 10Hz / 57600 baud | — | 2026-02-20 | GPS negotiated to 57600 baud + 10Hz in gps_uart_init(). Cold-start safe (always inits at 9600 then negotiates). HW verified: ~127 GPS reads/10s, rxOvf=0 |
| 5: Health Tuning | IVP-48 | 2026-02-20 | Fixed mNIS=124.99 death spiral: tilt R inflation (30-60°), hard reject >60°, 300σ gate (ArduPilot match), public reset_mag_heading() API. Per-sensor diagnostic counters + CLI health dashboard. 192/192 host tests. HW verified: mNIS 0.00–0.52 |
| 5: FPFT experiment | IVP-47 | 2026-02-21 | Block-sparse tried first (31% slower, reverted). Codegen FPFT via SymPy CSE: 199 intermediates, SRAM execution. 9.1× speedup: 538µs → 59µs avg. 194/194 host tests. Binary +21KB text, +10KB .data |
| Dense+SRAM benchmark | — | 2026-02-23 | Dense O(N³) at 24 states NOT VIABLE from SRAM: 1,747µs avg vs codegen 111µs (15.7×). Codegen mandatory. All other hot-path functions <640B, no further SRAM placements needed |
| UD factorization benchmark | — | 2026-02-24 | Phase 1 gate PASS: P stable at 100K steps, UD not needed. DCP f64 7.8× slower than f32. Thornton f32 29.6× slower than codegen. Bierman 2× faster than Joseph. Fixed D-array corruption + NaN bug in Thornton |
| Bierman measurement update | — | 2026-02-24 | Replaced Joseph with Bierman behind `ESKF_USE_BIERMAN=1`. PRepr state machine (lazy factorize/reconstruct). 43% faster per epoch (486µs vs 851µs). Alpha canary: relErr=1.37e-08, DCP Phase 2 deferred. 207/207 host tests. HW soak: 88K reads, 0 errors, ESKF HEALTHY, predict 561µs avg |
| 6: Data Logging | IVP-49–54b | 2026-03-04 | FusedState/TelemetryState data model, PCM frames, CRC-16/CRC-32, PSRAM ring buffer (8MB, 50Hz), box-car decimation (200→50Hz), flash flight table (dual-sector), flash flush engine, CLI flight list/download/erase, Python decoder script. End-to-end: 3733 frames, 0 corrupt, CRC-32 OK |
| 7: Radio Driver | IVP-57 | 2026-02-25 | RFM95W LoRa driver (SPI bus, GPIO-controlled CS, TX/RX polling). Ground station RX bridge on Fruit Jam (#6200) + RFM95W breakout (#3072) via SPI1. All 8 verification gates passed: init, absent HW, TX, RX, RSSI, loopback (100%, 0 gaps), range (through walls at 5 dBm), integration soak (120K IMU reads, 0 errors at 10Hz TX) |
| J: Fruit Jam HAL | J.1-J.3 | 2026-03-07 | Compile-time board abstraction (BSP). board.h selector, board_feather_rp2350.h, board_fruit_jam.h. All drivers use board:: constants. 15/15 parity gate items passed on Fruit Jam HW. Core 1 absent-sensor guards added |
| 7: Telemetry Pipeline | IVP-57–65 | 2026-04-08 | CCSDS encoder, telemetry service, station RX+decode, Mission Profile infra, MAVLink v2 encoder (c_library_v2). QGC connected via FJ bridge + direct USB. IVP-62a–d complete (MAVLink RX, station→vehicle ARM, QGC USB fix). IVP-64/65 complete. IVP-63 deferred (Titan) |

| 8: Flight Director | IVP-66–75 | 2026-03-26 | QEP HSM (9 states, descent superstate), guard functions + combinators + three-layer safety, Go/No-Go pre-arm, action executor (NeoPixel + pyro intent), bench flight sim (9/9 PASS), mission profile .cfg + generator, QF+QV compile gate. Council-reviewed (IVP-71, IVP-73, IVP-74). 552 host tests |
| Standards Audit | — | 2026-03-26 | Tiered audit (clang-tidy + lizard + RP2350 guards + Prior Art). ~60 magic numbers remediated, 8 Prior Art blocks added, ring_buffer init fixed. See `standards/STANDARDS_AUDIT_2026-03-26.md` |
| 9: Active Objects | IVP-76–82b | 2026-03-27 | QF+QV BSP, 6 AOs, superloop removal, SPIN formal verification. Council-reviewed (3 reviews, 18 amendments total). Queue depth 32 for LoRa blocking (LL Entry 32). 8 SPIN properties verified (107K states, 0 errors). 552/552 host tests, bench sim 9/9, 10-min soak clean. Verification overview doc added |
| 10: Adaptive Estimation | IVP-83–85 | 2026-03-29 | Phase-scheduled Q/R (Mission Profile `.cfg`), sliding-window NIS innovation monitor, confidence gate (500ms loss / 2s recovery hysteresis), confidence-gated pyro lockout. SPIN model updated. IVP-86 retired. Council-reviewed (7 amendments). 598/598 host tests, 65s HW soak clean |
| 11: PIO Safety Architecture | IVP-87–91 | 2026-03-29 | Baseline benchmark, PIO2 heartbeat watchdog (IRQ-based), PIO backup deployment timers (drogue + main, HW verified), SDK watchdog removed, post-change benchmark (no regression). SPIN updated (6/6 safety). Persistent pyro-fired flags. 2 council reviews. LL 33 + LL 34 |
| 12A: Radio Module + FJ GCS | IVP-92–98 | 2026-03-31 | Non-blocking TX, AO_Radio + AO_Telemetry split, RadioScheduler, 3-Job system (Vehicle/Station/Relay), RadioConfig in .cfg, RSSI bar (5 NeoPixels), relay forwarding. RP2350B I2C pad isolation fix. 3 council reviews. HW verified: TX→RX 296+ pkts 0 CRC, relay confirmed, GPS on FJ |

| 13: Health Monitor | IVP-104–112 | 2026-04-09 | AO_HealthMonitor (standalone), 2-bit encoding (absent/fault/degraded/healthy), sliding window degraded, fault latch (pre-launch + mid-flight), auto-DISARM on critical fault, LED fault patterns (6), preflight Go/No-Go CLI, debug sub-menu. SPIN 11/11. 647 host tests. v0.3.0 |
| 14: Notification Engine | IVP-113–118 | 2026-04-10 | AO_Notify intent layer (per-category typed enums, priority resolver, direct-call backends — no vtable). Rewires 5 direct LED callers through intent API. LedEngine → pure 3-layer display driver. Core 1 vitality moved to HealthMonitor primary + LedEngine fallback (A1). Latent QP stack-local event bug fixed (LL Entry 35). Council-reviewed. 669 host tests. SPIN 11/11 unchanged. Audio backend stubbed for future I2S DAC. NOTIFY_CONTRACT.md with IVP-118 amendment |
| P7: MAIN_DESCENT Liveness | IVP-119–121 | 2026-04-12 | Multi-channel landing detection (ESKF + raw baro + conjunction + backstop with beacon). DT-Promela bounded counters for all flight phases. All 8 SPIN properties pass (0 errors). 699 host tests. Bench sim 2/2 PASS. LL Entry 36 (bench sim rot). Pre-commit hook gates ctest + needs-based HW bench sim |
| 15: Radio + Station | IVP-122–124 | 2026-04-12 | Half-duplex ACK (CCSDS APID 0x003), ARM confirm UX, X-DISARM, distance-to-rocket (haversine+bearing), station help refresh. Command delivery partial — RadioScheduler sync IVP needed. 709 host tests |
| 16A: Docs (pre-bench) | IVP-127–130 | 2026-04-12 | AO audit (removed dead Notify Core1 fields, 2-layer model). TBD purge (memory/power from build + datasheets). RBM complete rewrite for QV. Graphviz diagrams regenerated. User Guide quick-reference card. IVP-125/126 deferred to post-bench. 709 host tests |
| 16B: Bench Validation | IVP-124a, 125, 126, 127a, 127b, 129–132, 132a, 134 | 2026-04-17 | SAD/SCAFFOLDING AO-first rewrites. Dev code audit + build-tier split (bench vs flight). Version string single source of truth. GDB fault injection harness (7 hooks, 5 scripts). PIO backup timer shakedown (5/5 scenarios). Sensor replay harness (5/5 F15-6 profiles → kLanded). **Vehicle 30-min flight-binary battery soak GATE PASS** (2.25M IMU reads, 0 errors). Station bench tests: fault hooks, diag_stats, replay harness, **idle + integration soaks GATE PASS** on flight binary (9023 packets / 0 CRC errors / MSP 0 drift). Pre-flight checklist document. Council-required T=0 preconditions block (RegVersion readback, identity strings, SPI error counter). IVP-132a.5 ACK stress characterized RadioScheduler-sync gap (6.7% first-try ACK) — fix deferred to Stage 16C |
| 16C: Station Decoupling + MCU Temp + Board Scaffolding | IVP-139, 140, 141, 142a, 142b-1, 142b-2, 142b-3, 142c, 143, 144, 145 | 2026-04-18 | Station runtime decoupling: station_idle_tick drives GPS poll + MCU temp capture on Core 0 idle bridge (was vehicle-Core-1-only). MCU die-temp driver with package-aware AINSEL (4 for RP2350A, 8 for RP2350B). MCU HealthLevel hysteresis FSM + HealthCritical byte (visibility-only, no dead safe-mode path per council) + persistence + phase-gated critical_fault (5-tick × 100 ms hysteresis to suppress transient-noise false auto-DISARM). **Station HealthMonitor parity** (142c) — capability-masking (kRoleSamplesCore1, kRoleRunsLogger) + `[FAIL]` vs `[N/A]` for uninstalled sensors + evaluate_gps startup-race fix. Tiny 2350+/Pico 2 scaffolding with #error bring-up guards. CMakePresets.json. 724/724 host tests, bench_sim 2/2, vehicle 5-min soak (IMU 1153/s, 0 errors, health READY) + station 5-min soak PASS |

## In Progress

None. Stage 16C + Stage L + Stage T all complete.

**Next:** Stage 17 (Field Testing & Avionics Airworthiness) — **restructured 2026-04-22 from 5 IVPs to 13 IVPs as a tapered buildup** per three council rounds. First motor flight is now step 13 of 14, not step 3 of 5. Plan: `docs/plans/STAGE17_TAPERED_BUILDUP.md`. Execution awaits future session + airframe + launch window. Starts with IVP-135a (log schema extension) — pure-software IVP that builds the diagnostic instrument the later field tests depend on.

CCSDS TC-Layer + COP-1 rework deferred to post-Stage-17 (unanimous council) — field data will inform scoping; STOP-GAP retry layer is characterized and field-usable.

## Blockers

None currently.

## Future Features (Tracked)

- **MATLAB .mat v5 export for flight logs** — Target research/educational users who standardize on MATLAB. Compatible with GNU Octave. Post-flight analysis workflow: convert downloaded PCM log to MATLAB via Python script.
- **GPS-free 3D flight path reconstruction (RC GCS)** — Forward-backward RTS smoother using IMU+baro+mag logs with known boundary conditions (zero velocity at launch/landing, launch site position). Enables full 3D trajectory for Core tier without GPS.
- **Mission Profile OTA/runtime loading** — GCS-pushed profile updates with proper lockouts. Compile-time `.cfg` → Python generator → C++ header is the intentional safety path. Runtime loading requires binary serializer, CRC32, fallback profile, and validated GCS upload infrastructure.
- **F' Evaluation (Titan tier)** — Three paths: STM32H7+F'/Zephyr, Pi Zero 2W+F'/Linux, Hybrid. Research in `docs/decisions/TITAN_BOARD_ANALYSIS.md`. Deferred until Titan development begins.
- **u-blox GPS (Matek M8Q-5883)** — UART + QMC5883L compass. UBX binary protocol. Production/flight hardware upgrade.
- **Dynamic Peripheral Detection + OTA Drivers** — Runtime hot-plug, driver registry, OTA firmware downloads. Crowdfunding stretch goal. Boot-time probe-first already implemented.
- **FSK Continuous Bitstream (IVP-63)** — SX1276 FSK mode for IRIG-heritage PCM telemetry. Titan tier only. Requires separate driver from LoRa.
- **GPS 10Hz experimental mode (MT3339/Adafruit Ultimate GPS UART)** — Production default is 5Hz/RMC+GGA+GSA/57600, matching what other open-source FC software (ArduPilot, PX4, INAV) settles on for the MT3339 family. Bandwidth math says 10Hz with all 3 sentences at 57600 has 2.45× headroom and should work. Worth a soak test as an experimental-mode toggle (CLI command or build flag, not the default). Out of scope until field testing surfaces a 10Hz need. If 10Hz proves stable, gate behind an experimental flag and keep 5Hz as production default. Driver: `src/drivers/gps_uart.cpp` (MT3339-specific; other UART GPS modules would need their own driver).
- **eyalroz/printf as rc_log/rc_snprintf exit-ramp candidate** — Current implementation is project-owned (`src/log/rc_log.cpp`, ~760 LOC) sharing parser between `rc_log()`, `rc_snprintf()`, and `strbuf_printf()`. Per 2026-05-17 stdio-replacement research, [eyalroz/printf](https://github.com/eyalroz/printf) is the closest IRL-vetted drop-in for our constraints (zero `<stdio.h>`, no libc `vsnprintf`, MIT licensed, 400+ tests, lint-clean, re-entrant). Adopting it would retire ~760 LOC of bespoke code in exchange for a tracked external dependency. Pre-adoption gate: float-rounding parity audit — eyalroz/printf uses simpler rounding than our libc-matching round-half-to-even, so an audit needs to confirm IMU/ESKF/baro flight-logging precision is unaffected. Worth revisiting if rc_log's drift surface becomes a maintenance burden, or if the float-rounding work informs upstreaming a fix to eyalroz/printf.

## Side Projects & Future Product Lines

Re-added 2026-05-13 from the `AP_ChibiOS` / `AP_FreeRTOS` branches' historical Side Projects section (dropped during a prior PROJECT_STATUS restructure). Items here are project-adjacent or future-facing — not part of any current Stage's scope.

- **Pegasus FC** — Full flight controller for drones and glide-back boosters. Separate project line from the rocketry-focused Rocket Chip board family; chooses its own architecture independent of the Rocket Chip safety design.
- **Fruit Jam as ground station platform** — Already partially realized via the Stage 16C station decoupling work (see `docs/plans/STAGE16C_STATION_DECOUPLING_STATUS.md`). Fruit Jam runs the station-tier firmware as the GCS host.
- **OpenMCT integration exploration** — Web-based mission control dashboard (NASA-developed). Earlier scope work in Stage 12B; see `AGENT_WHITEBOARD.md` station SPIN model extensions + station→vehicle radio health channel for the prerequisites.
- **Gemini tier (dual-MCU carrier board)** — Two independent flight computers cross-checking each other. The architecturally-clean answer to IEC 61508 HFT≥1 fault tolerance for the Rocket Chip line. Tracked on `AGENT_WHITEBOARD.md` for the Rocket Chip board family.
- **Titan tier multi-MCU evaluation** — Could adopt the dual-MCU pattern if wired in; not Gemini-exclusive. See `docs/decisions/TITAN_BOARD_ANALYSIS.md` for the broader Titan research.
- **Formally-certified-code variant — MISRA-C full inclusion candidate.** Added 2026-05-13 per audit-coverage gap-fill cycle. If/when a Rocket Chip tier moves toward formal airworthiness / DO-178C-equivalent certification (most likely the Gemini multi-MCU tier above as the natural HFT≥1 platform), the project's current MISRA-C deferral (JPL C LOC-5 / LOC-6, deferred-with-rationale per `standards/CODING_STANDARDS.md` Foundation section "MISRA-C chain-of-custody") would be re-opened and included as part of formal verification work. Today's deferral rationale (paywalled rule source, ~90% overlap with JSF AV C++, hobbyist-tier project scope) does not apply at certification scope. Re-evaluation cadence: each milestone audit's Tier 2.5a row walk, 3-cycle stale-rationale threshold.

## Reference

- `docs/IVP.md` — Full integration plan with verification gates (includes Phase M mag cal)
- `docs/SAD.md` — Software Architecture Document
- `docs/SCAFFOLDING.md` — Directory structure and file listing
- `standards/CODING_STANDARDS.md` — Platform constraints
- `docs/agents/LESSONS_LEARNED.md` — Debugging journal
