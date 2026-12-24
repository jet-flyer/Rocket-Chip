# Stand-In Flight Code & Starcom Dead-Code Trim Plan

**Date:** 2026-12-23
**Status:** Complete (`2026-12-23`, archived to `docs/plans/historical/`)
**Scope:** Trim and close out the two deferred audit workstreams (`AGENT_WHITEBOARD.md` Stand-in code audit + `ROCKETCHIP_DEV_MODE` WIP rule, and `starcom/AGENT_WHITEBOARD.md` Dead code vs unused Starcom features) based on the 2026-12-23 focused sweep.
**Guiding rule:** Simple, low-risk trims and honesty fixes only. Anything larger is parked in §3 for a dedicated session. Owner makes each disposition call at the checkpoint for that stage.

---

## Section 1: Stand-In Code Trim, Version Sync & WIP Rule *(COMPLETE 2026-12-23)*

Closes root `AGENT_WHITEBOARD.md` rows:
- `Audit stand-in code that became live code (Nathan, 2026-12-01)`
- `Note to finalize: lock unvetted / WIP features behind ROCKETCHIP_DEV_MODE (Nathan, 2026-12-05)`

### Stage 1.1 — Version bump & SSOT sync *(owner approved 2026-12-23)*
- Update `RC_VERSION` from `0.16.3-dev` → `0.20.0-dev` (reflecting the 4 post-Stage-16 architectural milestones culminating in the FSK bitstream + FEC + MPU + CCSDS LED architecture; `MAJOR` stays `0` until first flight `1.0.0`).
- Update `starcom/STARCOM_VERSION` from `0.2.25` → `0.3.0` (`EXTRAVERSION` empty per `starcom/tests/unit/test_version.cpp`).
- Update `standards/VERSIONING.md` and `starcom/VERSIONING.md` to record that `MINOR` now advances on major milestone/plan closes rather than retired `docs/IVP.md` stage numbers.
- Wire `emit_autopilot_version()` in `src/station/gcs_mavlink.cpp` to derive `flight_sw_version` from `kVersionMajor`/`kVersionMinor`/`kVersionPatch` in generated `rocketchip/version.h` (no hardcoded tuple), with host test coverage in `test/test_gcs_mavlink.cpp` and `test/test_mavlink_encoder.cpp`.

### Stage 1.2 — Trim fake/dead `mavlink_rx` code *(checkpoint before edit)*
- Inspect `src/telemetry/mavlink_rx.cpp` (`g_paramTable[]`, all 15 static hardcoded rows including `RC_FW_VER=0.2F`, `RC_ESKF_OK=1.0F`, `RC_RADIO_PWR=20.0F`, `RC_RADIO_RATE=2.0F`) and `src/station/usb_gcs_bridge.{h,cpp}` (dead `MavlinkRxState mavlink_rx` + `mavlink_rx_init()`).
- Owner decision: shrink `g_paramTable[]` to truthful identity-only params (e.g., `RC_FW_VER` derived from `version.h` + `RC_BOARD_ID` = `2350`) or drop unbacked rows entirely until the GCS refresh pass; remove dead `usb_gcs_bridge` member/init; decide fate of uncalled `mavlink_rx_feed_byte()` parser + `test/test_mavlink_rx.cpp`.

### Stage 1.3 — Bench pyro stand-in flags *(checkpoint before edit)*
- Inspect `include/rocketchip/board_feather_rp2350.h` (`kPyroAvailable = true`, GPIO 12/13 HSTX back-connector pads) and `profiles/rocket.cfg` (`HAS_PYRO 1`).
- Owner decision: gate OFF on bare bench Feather (and regenerate `mission_profile_data.h` if `rocket.cfg` changes) or keep ON with explicit stand-in tag + removal condition.

### Stage 1.4 — ESKF nominal-rate labels & unwired IMU temp *(checkpoint before edit)*
- Clarify `kEskfRateHzLocal = 200` comments in `src/fusion/eskf_runner.cpp` and `src/fusion/eskf_core.cpp` (nominal `1000 Hz / 5` divider vs ~116 Hz measured per `R-33`).
- Update `src/diag/diag_stats.cpp` to print `IMU temp=---` instead of `0.00C` (zero writers to `imu_temperature_c`).

### Stage 1.5 — Codify `ROCKETCHIP_DEV_MODE` WIP House Rule *(checkpoint + explicit Hard-Protected file permission)*
- Add the drafted House Rule (`docs/reports/2026-12-21_antigravity_standin-code-audit.md` §3) under `### House Rules` in `standards/CODING_STANDARDS.md` once Nathan explicitly names `standards/CODING_STANDARDS.md` for edit.

### Stage 1.6 — Section 1 close-out & verification
- Update `docs/reports/2026-12-21_antigravity_standin-code-audit.md` with final dispositions and newly swept findings.
- Erase the two closed rows from `AGENT_WHITEBOARD.md`.
- Verify: host `ctest`, Starcom unit tests, 4-target RP2350 cross-compile (`build_flight`, `build_station_flight`, `build_flight_field`, `build_station_flight_field`), `check_field_elf_symbols.py`, `check_elf_budget.py`.

---

## Section 2: Starcom & Adapter Dead-Code Trim *(COMPLETE 2026-12-23)*

Closes `starcom/AGENT_WHITEBOARD.md` row:
- `Dead code vs unused Starcom features (OPEN) (2026-10-04)`

### Stage 2.1 — Enable Starcom section GC *(checkpoint before edit)*
- Add `-ffunction-sections -fdata-sections` under GCC/Clang in `starcom/cmake/CompilerWarnings.cmake` (`starcom_set_core_flags`).
- Existing `--gc-sections` on `rocketchip` automatically strips `huntPltu` (236 B) and 41 other uncalled external `starcom::` functions (~3.9 KB+ `.text`) from all RP2350 ELFs with zero Starcom library API removal.

### Stage 2.2 — Record unused Starcom library module dispositions *(checkpoint)*
- Confirm keeping `cop1`/`clcw` (0 B in RC ELFs), `ldpc` (0 B in field ELFs, live in dev FEC bench), `starcom/adapters/rp2350` (0 B in RC ELFs, tested in Starcom IVP 16–18), and `uslp` (~2.7 KB linked, left intact until `Prox-1 vs USLP` is decided) as library modules.

### Stage 2.3 — Retire dead archived Stage T CMake flags *(checkpoint before edit)*
- Delete dead `ROCKETCHIP_STAGE_T3_MAVLINK` (`CMakeLists.txt:1100-1103`, 0 source readers).
- Owner decision: delete `T3_MAVLINK` only, or retire the entire pre-FSK `ROCKETCHIP_STAGE_ARCHIVE` block (`T_LOGGING`, `T2_CHEAT`, `T3_MAVLINK`) and update `docs/BUILD_SYSTEM_AUDIT.md`.

### Stage 2.4 — Prune post-FSK zero-caller `src/starcom_adapt/` code *(checkpoint before edit)*
- Delete 6 functions with zero callers in firmware or tests: `fsk_catalog_idx_valid`, `pl_ext_from_catalog_idx`, `first_catalog_idx_in_directives`, `proxLeafFromState`, `pump_begin_modem_comm_change`, `ack_sdu_encoded_size`.
- Move `fsk_stub_bearer_timing()` from `src/starcom_adapt/bearer_timing.h` into `test/test_bearer_timing_t1a.cpp`.

### Stage 2.5 — Superseded headers & `find_dead_code.py` fix *(checkpoint before edit)*
- Confirm & retire/relocate superseded `src/cli/cli_keymap.h` (check `test/test_cli_keymap.cpp`) and move test-only legacy `include/rocketchip/radio_config_airtime.h` into `test/`.
- Update `scripts/audit/find_dead_code.py` to also parse conditional `target_sources(rocketchip ...)` blocks so `fsk_fec_bench.cpp`, `station_dio_bench.cpp`, and `pio_backup_timer.cpp` stop flagging as false-positive Class 1 orphans.

### Stage 2.6 — Section 2 close-out & verification *(COMPLETE 2026-12-23)*
- **Flash savings from Starcom `-ffunction-sections -fdata-sections` + trims (`check_elf_budget.py`):**
  - `build_flight`: `370,972 B` → `360,160 B` (**`-10,812 B` / `-10.6 KiB`**)
  - `build_station_flight`: `387,172 B` → `378,548 B` (**`-8,624 B` / `-8.4 KiB`**)
  - `build_flight_field`: `343,016 B` → `336,576 B` (**`-6,440 B` / `-6.3 KiB`**)
  - `build_station_flight_field`: `348,128 B` → `341,688 B` (**`-6,440 B` / `-6.3 KiB`**)
- Verified: Starcom standalone `3/3 PASS`, RC host `ctest -LE audit-cycle` `1,587/1,587 PASS`, 4× RP2350 cross-compiles PASS, `check_field_elf_symbols.py` PASS, `find_dead_code.py` `No findings` (`117/117/117`), `huntPltu`/`enqueuePltu`/`dequeuePltu`/`coppInitUslp`/`first_catalog_idx_in_directives` stripped from ELF.
- Erased `Dead code vs unused Starcom features` from `starcom/AGENT_WHITEBOARD.md`.
- Hardware bench on both boards at push (`pre_push_gate.py`).

---

## Parked for Dedicated Sessions (Out of Scope Here)

- **Live dynamic GCS/MAVLink parameter service** → `Upcoming GCS refresh pass` / `RC side of Space Packet as the core unit`.
- **Compile-time `STARCOM_ENABLE_USLP` split (~2.7 KB flash)** → `Re-evaluate Prox-1 vs USLP for Starcom`.
- **ICM-20948 die temperature driver reads** → `ESKF and IMU fusion evaluation` / `RCOS polish pass`.
- **Tiny 2350 / Phase 2 logging headers (`baro_dps310_limits.h`, `launch_trigger.h`, `record_ring.h`, `sensor_page_store.h`)** → `Phase 2 internal logging rework`.
- **`station_phy_scan.h`** → `FPV-style scan / find` whiteboard row.
- **`fault_emit_visible_signal()` raw-GPIO blink** → expiring watch row (`2027-02-21`); `anomalous_boot.cpp` AON / `notify_backend_audio.cpp` stubs stay on their hardware tracks.
- **Full-tree intra-TU dead-symbol sweep & standards audit** → `Full standards audit (post-FSK)`.
