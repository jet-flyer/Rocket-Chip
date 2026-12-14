# Dead-Code Inventory (2026-12-14)

**Tool:** `scripts/audit/find_dead_code.py`  **Build dir analyzed:** `build_flight`
**add_executable count:** 111  **ROCKETCHIP_SOURCES count:** 111  **src/**/*.cpp count:** 113

## Methodology

Per `standards/CODING_STANDARDS.md` "Scratch Tools and Dead-Code Discipline" (2026-05-22, four-persona council unanimous):

- **Class 1 (unbuilt orphans):** `src/**/*.cpp` files not in EITHER source list. Never compiled.
- **Class 2 (DCE candidates):** Files in `add_executable` whose per-TU object emits zero externally-visible symbols. R-5 Unit D failure mode.
- **Class 3 (stale build cache):** `.cpp.obj` files in build dir whose source no longer exists.
- **Class 4 (CMake source-list drift):** Files in `ROCKETCHIP_SOURCES` (pedantic-gated) but NOT in `add_executable` (compiled) — silent missing-build. Or vice versa: in `add_executable` but escaping the pedantic gate. The CMakeLists.txt block at the ROCKETCHIP_SOURCES definition warns about this drift explicitly.

**Caveats:**

- Class 2 false-positive: a TU consisting entirely of `static` definitions referenced internally emits zero external symbols by design. Verify by hand-reading before deleting.
- Class 2 false-negative: link-time dead-stripping is not modeled (build has no LTO; cross-TU DCE is limited to per-TU static extraction).
- Out of scope: AST dead-branch, dead CLI command, dead global variable detection.

## Findings

### Class 1: Unbuilt orphans (2)

These `.cpp` files exist in `src/` but are not in either source list. They are never compiled into either firmware binary.

- `src/diag/station_dio_bench.cpp`
  - Doc-walk: `grep -n "station_dio_bench" docs/SAD.md docs/SCAFFOLDING.md docs/AO_ARCHITECTURE.md docs/MULTICORE_RULES.md standards/CODING_STANDARDS.md README.md docs/PROJECT_STATUS.md`
- `src/safety/pio_backup_timer.cpp`
  - Doc-walk: `grep -n "pio_backup_timer" docs/SAD.md docs/SCAFFOLDING.md docs/AO_ARCHITECTURE.md docs/MULTICORE_RULES.md standards/CODING_STANDARDS.md README.md docs/PROJECT_STATUS.md`

## Operator next steps

For each Class 1 / 2 / 4 finding:

1. **Trace history before acting** (policy rule, added 2026-05-22 after the `BaroKF` case). For each finding, run `git log --all --oneline -- <file>` and `grep -ni <symbol> CHANGELOG.md`. If history shows a deliberate intermediate state (e.g., kept for host tests after firmware removal), the right action is usually to restore the intended state by fixing the drifted metadata, NOT to delete.
2. Run the doc-walk grep above for the finding. If matches are found, the deletion commit MUST update those docs in the same commit (per `SESSION_CHECKLIST.md` trigger-driven edit rule).
3. Read the file. Confirm the apparent deadness — look for `static` machinery referenced from paired headers, ODR-shared template instantiations, friend-class arrangements, anything that could be load-bearing without an external symbol.
4. If confirmed dead: delete + update docs + update `CMakeLists.txt`.
5. If confirmed alive but flagged (e.g., paired-header `static` arrangement, deliberately-kept host-test target): document in the commit closing the finding.

Per the policy: this report is advisory. No auto-deletion.

---

## Hand-Walk Disposition (2026-12-14)

- **Class 1 (`2` files flagged, `0` true dead code):** Both flagged files are intentionally excluded from default `add_executable(rocketchip ...)` and conditionally compiled via `target_sources(rocketchip PRIVATE ...)` + `list(APPEND ROCKETCHIP_SOURCES ...)`:
  - `src/diag/station_dio_bench.cpp`: compiled when `ROCKETCHIP_DEV_MODE=ON` (`CMakeLists.txt:746-749`), omitted from field builds (`ROCKETCHIP_DEV_MODE=OFF`). **Keep.**
  - `src/safety/pio_backup_timer.cpp`: compiled when `ROCKETCHIP_DEV_MODE=ON` and `ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER=ON` (`CMakeLists.txt:754-757`; WIP `R-39` `HELD`), omitted from default flight and field builds. **Keep.**
- **Class 2 (DCE candidates):** `0` findings.
- **Class 3 (`0` remaining after local cleanup):** Initial pass on `build_flight` surfaced `6` stale `.obj` files left from Item 4 Phase A/B monolith splits (`calibration_manager.cpp.obj`, `eskf.cpp.obj`, `byte_pump.cpp.obj`, `cmd_sdu.cpp.obj`, `nav_sdu.cpp.obj`, `telemetry_encoder.cpp.obj`); all `6` were removed from local `build_flight/` before regenerating this clean Class 3 output.
- **Class 4 (CMake source-list drift):** `0` findings (`add_executable` `111` == `ROCKETCHIP_SOURCES` `111`).
- **Companion `scripts/audit/survey_test_subjects.py` (`36` tests, `0` orphan-subject tests):** All `36` hits map to header-only headers (`cli_*.h`, `eskf_state.h`, `sensor_page_log.h`, `starcom/ccsds/*`, `rocketchip/*`) or multi-TU split modules (`eskf.h` -> `eskf_{core,meas,health}.cpp`). **Keep all `36`.**
