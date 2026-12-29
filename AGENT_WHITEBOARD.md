# Agent Whiteboard

**Purpose:** Cross-context / cross-agent communication channel for **active work only**.

> **Treat this like an IRL whiteboard - not a record of completed things.**
> When an item is done, **erase the row**. Don't add a "Resolved" section,
> don't strike it through, don't leave a "closed" marker. The CHANGELOG is
> the project's permanent record of what was done; this whiteboard's only
> job is to surface what's *still active*. A row's continued presence is
> the signal that it still needs attention. Stale "done" notes dilute that
> signal and bury the rows that actually matter.
>
> Before adding a row: check whether the work is already done elsewhere
> (CHANGELOG, git log, the relevant doc). Before acting on a row: spot-
> check it's still real - agent memory of "this needs doing" is exactly
> the failure mode that drives stale-row accumulation. If you reject an
> item after consideration, log the rejection rationale in CHANGELOG and
> erase the row, don't move it to a "rejected" section.

**Use cases:**

1. **Cross-agent review** - Flag concerns about other agents' work (see `CROSS_AGENT_REVIEW.md`)
2. **Cross-context handoff** - Notes for future sessions when context is lost
3. **Work-in-progress tracking** - Track incomplete tasks spanning multiple sessions
4. **Hardware decisions pending** - Flag items needing user input before code changes
5. **Deferred items** - Active intent kept visible until acted on (and then erased - see header rule)

## Active Workstreams

Short index of live parallel work that `git worktree list` alone may not explain (unpushed work, cross-host work, or claimed `R-NN` fixes).

> **Owner-only delete rule:** Only the owning agent or Nathan may remove a row from this table. Do **not** erase another agent's row during a cleanup or wrap pass.

| Owner | Branch / Worktree | Scope / PRs | Status | Updated |
|---|---|---|---|---|

## Next Up (2026-12-28 active)

1. **RocketChip "Under the Hood" architecture & CCSDS-to-code guide/wiki (TODO, 2026-12-24)** — Owner wants a broader, human-readable "under the hood" guide/wiki walking through each major subsystem of the codebase (logging, Starcom RF/Proximity-1/CFDP, Flight Director, ESKF/Core 1, CLI/telemetry), its intended function, and how it ties back to CCSDS standards & codegen. [`src/logging/README.md`](src/logging/README.md) (now using Mermaid diagrams as the README conversion pilot) is the stand-in logging section to fold into this larger guide once created.
2. **Full standards audit (post-FSK) — audit tools first, then full tree (TODO, 2026-12-18; expanded 2026-12-29):**
   - **Step 0 — Audit-tooling verification & fixes (before running the audit):** Analyze and verify every audit tool first so no check gives a false PASS on Windows or skips files silently (`full_tree_clang_tidy.sh`, `.clang-tidy`, `check_function_size_lizard.py`, `check_warning_gate_coverage.py`, `find_dead_code.py`, `scf_graph.py`, `analyze_stack_usage.sh`). Known tool fix: root `.clang-tidy:246` `HeaderFilterRegex` still uses `/` only (unlike `starcom/.clang-tidy`, which already uses `[/\\]`), silently skipping headers on Windows; enabling `[/\\]` currently surfaces only 2 gated header files — `include/rocketchip/linker_symbols.h:16-19` (`TP-2` `// NOLINT(bugprone-reserved-identifier)`) and `src/calibration/lm_solver.h:62,98` (`ParameterThreshold=6` on `lm_accumulate_jtj` / `lm_solve`).
   - **Step 1 — Full master standards audit:** Cover RocketChip (`src/`, `include/`, `pio/`, generated `STARS` radio/prox/logger statecharts) and `starcom/` templates (owner sign-off still pending on `docs/audits/TEMPLATE_AUDIT_JSF_101_106_2026-12-18.md`, `8/8 PASS`).
   - **Step 2 — Open full-config & JSF findings:** Resolve the restored full-config `.clang-tidy` warnings (778 warnings across 68 files measured on `f53e391c`; log on PC: `Documents\rc-audit-logs\RC_FULLTREE_rootcfg_f53e391c_v21.1.8.txt`), settle the JSF 60/61 brace mismatch (`starcom/src/` Allman vs `src/` + `src/starcom_adapt/` K&R; `STANDARDS_AUDIT_2026-02-07.md:271-272` was a false PASS), and record a written rationale for the `standards/CODING_STANDARDS.md:63` camelBack override of JSF 45/51/52.

## Open — Hardware, Bench & Field

> **Consolidated first-flight gates:** One-time engineering gates before first flight are tracked in [`docs/FLIGHT_READINESS_CHECKLIST.md`](docs/FLIGHT_READINESS_CHECKLIST.md); repeatable launch-day pad procedures live in [`docs/PRE_FLIGHT_CHECKLIST.md`](docs/PRE_FLIGHT_CHECKLIST.md).

### Post-FSK Field & Bench Follow-Ups (2026-12-17, bumped off archived FSK overhaul plan)

Bumped off `docs/plans/historical/FSK_BITSTREAM_PICS_OVERHAUL_PLAN_2026-12-16.md` by owner decision (`2026-12-17`); all non-field software, hardware bench, PICS, and documentation items on that plan are closed. Remaining items to be done:

- **Outdoor `T1` range walk & `T9` RHCP polarization roll check (`211.1-B-4 4` / `X78`):** Fit on-hand `915 MHz` RHCP antennas and run unlicensed field range/roll measurements (`§15.249` `2–4 ksym/s` + `§15.247(a)(2)` `LoRa BW500` `+17 dBm` per `OD-2`) toward `5.0 km` L3; record real attenuation/fading margins against `standards/RF_COMPLIANCE.md` estimates (`B-U11`). (`+17 dBm` fast FSK `16..256 ksym/s` field tests await amateur license + Part 97 inter-turn/session-end callsign ID + `660 s` soak per `K4`, and Central TX sits clear of `§97.303(n)(2)`.)
- **Optional Teensy 4 wire `DCLK` rate-stability/offset capture (`211.1-B-4 6.3–6.4` / `X82–X83`):** Pending jumper wires to `tools/teensy_fsk_capture/` (`§3.4.1` XTAL drift `< 13 ppm` is already verified in `docs/reports/2026-12-16_fsk-stage0-b3-fei-soak.md`, and live RF closes `2..256 ksym/s`, so this is strictly PICS paperwork).

### Power SET reject codes on hardware (2026-10-21)

Two-board soak of `7abfea14` done (baseline report, "Push-gate soaks (2026-10-21)"). Host dispatch coverage is now in `test/test_vehicle_cmd_dispatch.cpp` (`SetRadioConfigPowerRejectCodesAndSingleStepJump`: single-step `2 -> 17 dBm`, `18/19`, out-of-range, `+20` opt-in, and FSK `kRegulatoryLocked`). The over-air SET replies still cannot be benched on this firmware: the station only steps `2 dBm` presets, and MAVLink returns UNSUPPORTED. Needs Nathan's pick: a station power SET command, or a test build with a non-2 dBm preset. The test script for the SET command (`scripts/power_set_check.py`) was never committed and was deleted 2026-10-31; rewrite it if the SET command is picked.

### Bench items waiting on Nathan

Detail: `docs/plans/FSK_PIVOT_PLAN_2026-10-08.md`.

- H6 part 1 (never ran): plan §9.4 check 2 — boards at a fixed distance at desk power (§5, 2 dBm), log RSSI with the antenna outside and inside the airframe. This cannot tell detuning from blockage and does not measure VSWR. §9.4 check 1 (NanoVNA sweep with the antenna in the airframe) waits for a VNA and the airframe. Needs Nathan's go.

### Golden known-good image pair (Nathan, 2026-12-01)

Buzz keeps one known-good vehicle and station image pair on the PC, to compare against when a bench result is in doubt. Related: `SESSION_CHECKLIST.md` item 6a and `standards/HW_GATE_DISCIPLINE.md` Recovery name a known-good image but no saved pair exists.

### Skip NOR log writes on `test_mode` injected flights & show exact `T1` NO-GO line in `bench_sim.py` (2026-12-29)

Routine push-gate `bench_sim.py` flights (`ARM -> BOOST -> LANDED/ABORT`) trigger `AO_Logger` to append real Format 3 sessions to NOR flash, which persists across `picotool` flashes and eventually trips `T1 Flash: NO-GO FULL` at push/wrap time (requiring a Class B manual erase). Update `AO_Logger` so `test_mode` injected flights skip NOR flash writes unless explicitly testing logging (or opt-in flag), and update `scripts/bench_sim.py` to print the actual failing `T1` preflight line instead of always blaming a warm-reboot sensor latch.

### Flight release gate (Nathan, 2026-12-01)

A flight build is a tagged `flight-YYYY-MM-DD` build, frozen ahead of time and reproducible, with DEV_MODE off and `usb_arm_inhibit` on. It gets a real cold-boot bench (vehicle LiPo off), a 1 hour soak, cold boots, a brownout ramp, a range test, a dress rehearsal and a flight card. The production image itself is the "First-flight prod strip" row.

### Opening-shock detector parked on `wip/opening-shock-rebased` (2026-10-19; rebased 2026-11-28)

Parked local branch `wip/opening-shock-rebased` (`5e8f6e86`, host ctest `1252/1252` on 2026-11-28; original `3cd5dbd3` archived in `Documents\Rocket_Chip\_workspace\archive\rc-stash-archive\wip-opening-shock.bundle`). Not flashed, benched, or pushed. Thresholds are a first cut (specific force `>= 19.62 m/s²` + `2 m/s` descent-speed drop held `20 ms`, coast through main; pyro stamps moved to `kTransitionFireDrogue`/`kTransitionFireMain`). Predates Format 3 logging and Phase 1 passive default (`ba3c14d1`), so before benching it needs a rebase onto `main` and wiring to emit the existing Format 3 `LogEventId::kOpeningShock = 12U` (`APID 0x015`, `src/logging/log_ccsds_codecs_gen.h:45`) instead of USB-only `FlightMarkers` (`drogue_open_ms`/`main_open_ms`; oMCT `chute_detected` is still synthetic).

- **Room-test procedure (not yet run):** Untethered vehicle on battery (no USB tether; close QGC if using station COM); watch live phase on Station pad, then offload Format 3 log via `scripts/cfdp_offload.py`. Arm on station pad (`a` -> `ARM`; disarm `D`; note Phase 1 `main` uses passive Estes default with `ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER=OFF`, whereas un-rebased `5e8f6e86` still started 15 s / 45 s backup timers). IMU +Z out of chip top: (1) Launch: snap `|accel_z| > 20 m/s²` for `50 ms`; (2) Burnout: freefall `|a| < 5 m/s²` for `100 ms`; (3) Apogee: locked out `3 s` post-launch — catch and hold still after lockout to enter drogue; (4) Landing: hold still `~2 s` (`< 0.5 m/s`; baro path `5 s` `< 0.3 m/s`).

### Per-board folder in the hardware section (TODO) (Nathan, 2026-11-21)

Board-specific files are spread out today: board packs in `include/rocketchip/` (`board.h` selects `board_feather_rp2350.h`, `board_fruit_jam.h`, `board_pico2.h`, and `board_tiny_2350.h` (on main since the Phase 1 merge)), `PICO_BOARD` defaults in `CMakeLists.txt` (~227-239), presets in `CMakePresets.json` (`vehicle-tiny`), board docs in `docs/hardware/` (`HARDWARE.md` sections, `BOARD_COMPARISON.md`, carrier and booster-pack files), and CI board setup in `scripts/ci/board_config.py` + `boards.example.json`. To do: one hardware folder with a sub-folder per board, holding that board's config header, pinout and notes, plus anything else that applies only to that board. Open: exact path and how CMake finds the header (include path per `PICO_BOARD`). Shared code stays out of these folders.

### Field build hardware bench & safety-critical push rule (LATER) (Nathan, 2026-11-27)

Gate 4 now cross-compiles `build_flight_field/` and `build_station_flight_field/` (`-DROCKETCHIP_DEV_MODE=OFF`) and verifies dev-only symbol absence via `scripts/audit/check_field_elf_symbols.py`. Still open:

- **One-off hardware bench of a field ELF (`-DROCKETCHIP_DEV_MODE=OFF`):** Field images have never been flashed to boards (the gate vehicle flight-sim needs `DEV_MODE` inject). Buzz runs a one-off bench checking boot, preflight (`USB_ARM_INH ON (USB ARM refused)`), radio link, and USB ARM refusal (`kDefaultRocketProfile.usb_arm_inhibit` path), plus verifying compiled-out dev paths (`v` toggle, cal `r`, flight injects, `[debug]` `q` / forced TX timeout). Note: `AO_RCOS_start_cal_reset` stays compiled (only its menu key is removed); in field builds every TX timeout counts toward the consecutive-failure limit.
- **Proposed `SESSION_CHECKLIST` milestone check:** "Field-image check" (Session End: Milestone) — build both roles with `-DROCKETCHIP_DEV_MODE=OFF`, flash, verify boot/preflight/radio/USB-ARM-refusal, flash dev images back, record in `CHANGELOG.md`. Deferred to the `SESSION_CHECKLIST.md` audit (patch kept at `rc-stash-archive/session_checklist_6a.patch`).
- **Make the safety-critical push rule practical (Nathan, 2026-12-04):** The gate shape check (`[isolate:safety-critical]` in `scripts/ci/firmware_paths.txt`) puts each safety-critical commit in its own push. On 2026-12-04 the hail-default commit failed `transit-250/10` on the bench, and its fix was the next commit; we had to squash (`a17f61de`) so main would not hold broken code between pushes. Update the rule so a commit and its fixup commit can go in one push. Draft the wording for Nathan's OK before changing the gate script or workflow doc.

### Roles vs. bench targets split (deferred, Nathan 2026-10-08)

**Roles vs. bench targets split. Deferred until the Forgix or the pico-ice gets an RC role (Nathan, 2026-10-08).** A role is a firmware config (vehicle or station). A role is not a board. One board (for example the Feather) can run both roles. Today the gate benches the vehicle and the station separately only because the current boards have different hardware quirks. Idea: a table that maps each bench target to the role that it runs. Each bench target row gives the physical board, the USB serial, the flash path and the board quirks (chip package and pin count, RP2350 stepping and E9). The table stores the stepping per board serial, from a picotool read of that board, not from the board type. Today the `ROLES` table in `scripts/ci/pre_push_gate.py` maps each role to one setup. Nothing is decided.

## Open — Flight SW, Architecture & Safety

### Needs rework: legacy modules to rewrite (Nathan, 2026-10-21)

Modules to rewrite from scratch rather than patch. Add rows as they turn up.

- **+20 dBm output-power & duty-limit check:** `RegOcp = 0x31` (140 mA), opt-in `+20 dBm` (`18-19 dBm` rejected), and the `99x` cooldown are now implemented in `sx1276_core.cpp`. Still open: bench-check actual `+20 dBm` RF output power (not measured), and confirm from a Semtech primary source whether the 1% duty limit is thermal-only or can damage the chip another way. Bench power stays `2 dBm` until a field test.
- **RCOS CLI menu system** (`src/cli/cli_menus.h`, `src/cli/rc_os*`, `src/active_objects/ao_rcos.cpp`): full menu UX and dispatch overhaul deferred until after the FSK pivot (Nathan, 2026-12-10). Pre-FSK Item 4 Step 4.5 performs structural file splits (`rc_os_commands.cpp` screens + `cal_ui_wizard` extraction from `ao_rcos.cpp`) and surfaced code cleanups only.
- **Calibration Manager** (`src/calibration/*`): overall functional calibration rework deferred until after the FSK pivot (Nathan, 2026-12-10). Pre-FSK Item 4 Step 4.6 performs structural file splits separating Tier 1 apply, Tier 4 flash storage, and solvers only.
- **ESKF and IMU fusion evaluation & modernization (`src/fusion/*`, `src/drivers/icm20948*`; see `docs/PROBLEM_REPORTS.md` `R-33`, `R-59`):** Active reminder (Nathan, 2026-12-13; expanded 2026-12-29) to evaluate the older ESKF and IMU fusion code in a dedicated post-FSK PR: (1) add multi-column vector-`H` Bierman support (`ud_factor.cpp` / `eskf_meas.cpp`) with full `3×3` attitude Jacobian `H_att = [R(q)^T * B_earth]_x` for tilt-free 3-axis mag fusion (removing the `60°` Euler tilt reject and resolving `R-59` + regenerating `banked_turn_10s` glibc refs); (2) complete `R-33` Phase B (re-evaluate the ESKF rate target against the `225 Hz` IMU FIFO — currently `128.4 Hz` avg / `3.58 ms` full-tick in `cla_2026-12-29.md` — and remove the one-shot `72 ms` `service_wmm_persist()` NOR-erase stall from `qv_idle_bridge`).

### First-flight prod strip of test/inject (2026-08-23)

Current `build_flight` ELF **is still development firmware.** Approach A (inject/debug linked, `test_mode_active()` no-op) is acceptable until first flight.

**Before first flight:** a dedicated production image that **omits** test/inject TUs from the link - not “compiled in and gated,” not “ifdef in the tree but we pinky-swear DEBUG is off.” `fault_force_*`, debug mutators, station inject, and the arm gate must not be in that ELF (`nm` / `strings` check). Mechanism (prod CMake preset vs stripped tree) is picked in that sitting, not now.

**Link-time ELF check (done in Gate 4):** `scripts/audit/check_field_elf_symbols.py` verifies `ROCKETCHIP_DEV_MODE`-only symbols are absent from both vehicle and station field ELFs (with desk ELF positive control), and supports `--strict-prod` for the First-flight prod strip sitting above. Approach A `fault_force_*` remains listed on `standards/SAFETY_CRITICAL_FILES.md` until that sitting.

Does not reopen sitting 11. Does not strip on `main` until that sitting.

**Concerns:** Probe residual power (E2) if the board looks dead after SWD.

### Flight Director STARS migration & QM (QP Modeler) evaluation (2026-12-26)

**Flight Director (`src/flight_director/flight_director.cpp`) -> STARS:**
The March 2026 IVP-67 reasons for skipping STARS (`docs/flight_director/TOOLCHAIN_EVALUATION.md`) no longer apply. STARS is open-source Apache-2.0 (`fprime-community/STARS`), already pinned and patched in `tools/stars_prox/`, and already in use on two smaller HSMs (`RadioTransceiver` and `FlightLogger`, 5 leaf states each vs. Flight Director's 8 leaf states plus the `Descent` superstate).

- **Note (2026-12-27):** Phase 1 (`ba3c14d1`) removed the `state_abort` stand-in pyro branch (`Q_ENTRY_SIG` pyro drift is gone on passive builds); keep transition-gated rule when HPR pyro returns.
- **Migration scope (when scheduled):** Replace the 310-line hand-written handler skeleton (`flight_director.cpp:365-675`) with a `tools/stars_fd/FlightDirector.plantuml` chart, `src/flight_director/fd_gen/` generated C, a thin `fd_hsm_run.c` signal shim (same pattern as `tools/stars_logger/` and `src/logging/logger_hsm/logger_hsm_run.c`), an exhaustive `(state x signal x guard)` oracle test, and `check_committed.py`. Keep the public `flight_director.h` API, `guard_evaluator`, `combinator_set`, `action_executor`, and `ao_flight_director.cpp` intact. Check two subtleties during migration: `BOOST/COAST -> ABORT` transition-action order vs. `enter_phase(kAbort)` in existing unit tests, and static `FlightDirector` struct size when embedding STARS's `QActive` instead of `QHsm`.

**QM (QP Modeler, `https://www.state-machine.com/products/qm/`) evaluation:**
QM is compatible with RocketChip's `GPL-3.0-or-later` license. It can act as a front-end before STARS (`.qm` is one of STARS's three inputs alongside PlantUML and MagicDraw/Cameo) or replace STARS as Quantum Leaps' native QP/C 8.x autocoder via the headless `qmc` CLI.

- **Keep PlantUML -> STARS for agent-maintained flight HSMs** (`Prox`, `RadioTransceiver`, `FlightLogger`, and likely `FlightDirector`). `.qm` XML embeds 2D diagram geometry and cross-references that break easily under direct text/agent edits. Standard QM workflows also store C/C++ hook bodies inside XML rather than normal `.cpp` files, and QM is a closed-source binary rather than auditable, patchable Python.
- **Where QM still has potential value:**
  1. Human-authored visual flows for interactive/operator UI state machines during future reworks (such as `src/cli/cal_ui_wizard.cpp`, the RCOS CLI menu rework, or ground-station control modes).
  2. Future complex HSMs that need UML features STARS's `qf` backend does not emit: `QMsm` reusable submachines, explicit choice segments, shallow/deep history states, or native QP/C 8.x code without the QP 4.x `compat/` shim.
  3. Offline human visual scratchpad/review before freezing a finalized topology into `.plantuml` and SPIN (`.pml`).
- **Not a fit for:** `starcom/` core (sans-I/O, no QP/RC types) or single-state active objects (`ao_health_monitor`, `ao_led_engine`, `ao_notify`, `ao_rcos`, `ao_telemetry`, `ao_rf_manager`).

### SITL and HITL: build the host flight replay first (Nathan, 2026-11-30)

ESKF-into-FD host flight replay (`test/test_eskf_fd_replay.cpp`, 6 scenarios: OpenRocket nominal, high-altitude dual deploy, ballistic crash, mid-flight brownout reentry, baro freeze during ascent, pad abort) is now implemented and passing in host `ctest`, alongside `test_replay_regression` and `test_flight_director_replay`, plus `bench_sim.py` event inject on the real board. `scripts/fault_injection/replay_nominal.gdb` calls the deleted `replay_inject_start()` and is stale. Closed-loop SITL and HITL come later; decide scope first.

### Early-boot fault visibility watch (expiring note, 2026-12-21)

**Expire / drop on `2027-02-21`** if no early-boot fault recurs and no raw-GPIO fault blink is needed. On `309df63f`, an early-boot `MemManage` fault before `AO_FlightDirector_start()` read uninitialized `g_phaseObservablePair = 0xFFFFFFFFU` → `kFault` → silent `fault_degrade_in_place()` (`wfe`), while `fault_emit_visible_signal()` (`src/safety/fault_protection.cpp:39-43`) is a no-op `TODO`. Fail-safe `kFault` default is intentional; this row only watches whether a visible fault LED blink becomes worth doing.

### Radio config two-phase persist and QP/C 8.1.5 (LATER) (from Council 2026-10-21)

- **Two-phase confirmed radio config persist:** apply, revert unless ground confirms within `T`, persist after confirm; keep last confirmed across an in-flight reboot (our own rule; Prox-1 has no reboot clause); fall back to the link-safe hailing config only when waking in a ground state, never in flight (`ROCKETCHIP_RADIO_PERSIST` dead block was removed in `dfc6b995`).
- **QP/C `8.1.3` -> `8.1.5`:** update re-vendored files in `lib/qep/` anytime (not during a bench run).

### Fault beacon last-gasp (HELD)

Held until FPGA PHY work is done. Then **PIO beacon + SPI fallback in one session** — do not SPI-from-fault-handler alone. PIO2 = safety; PIO0 = WS2812; PIO1 now runs the SX1276 continuous FSK bitstream (`pio/sx1276_fsk_bitstream.pio`), so reclamation alternatives in `docs/hardware/PIO_BUDGET.md` apply when this beacon session runs. Council B.5 / round 3: `docs/decisions/FAULT_RECOVERY_2026-05-14.md`.

### Pre-flight hardening, session-scale (4-12 hours)

Pre-dates the FSK pivot; pre-flight hardening items, not scheduled.

- **Station SPIN model extensions.** Scaffolding landed (IVP-147: P_TERMINATION + P_NO_DOUBLE_CLEAR, both PASS). RadioScheduler is gone (always-on COP-P). Extend when firmware lands: multi-pending-in-flight, MAVLink parser state, `station_idle_tick` GPS poll interleave.

### Multi-session, architectural

Pre-dates the FSK pivot; each needs a Council review or plan doc first.

- **Real-World Accuracy Tests plan.** Bench-side ground-truth validation - IMU known-angle tilts, baro altitude vs reference, GPS stationary/moving baseline characterization, ESKF replay vs synthetic truth, Allan variance for gyro/accel. Doesn't need launch window or airframe. Needs dedicated plan doc with prior-art research (ArduPilot EKF tuning, PX4 calibration) and equipment assessment.
- **Speaker shake sweep.** General IMU verification (frequency/response check), not board-specific; pinned by Nathan 2026-11-21.
- **Launch procedure audit items.** Six future safety items from NASA/SpaceX/NAR procedure comparison, all requiring Mission Profile or hardware support:
  1. Angle-rate abort guard (BOOST bank threshold -> ABORT; needs IMU attitude in BOOST)
  2. No-pyro-after-impact guard (landing guard before apogee guard -> suppress pyro)
  3. Hung-fire / ignition timeout (track time since ARM, station-side exclusion timer)
  4. Igniter continuity check (station-side pre-arm check)
  5. Air-dropped vehicle profile (altitude-aware abort, no "stay on ground")
  6. Multi-engine / staging support (partial engine light, inter-stage hold, TRA 13-9)

## Open — Tooling, Audits & Standards

### Starcom coding tests and citations: notes from the sign-conversion fix (2026-10-30, Duke)

- `starcom/src/ccsds/conv.cpp` already cites `131.0-B-6 §4.3`. `starcom/tests/unit/test_coding.cpp` cites `131.0-B-6` section 4.3 / section 8.4 (B-5 3.3→B-6 4.3 convolutional; B-5 7.4→B-6 8.4 LDPC family, checked in 131.0-B-6 EC1). B-5 is superseded. 211.2-B-3 refers to 131.0-B-3. The values are the same in all three, so nothing on air changes.
- `test_conv_single_one` checks only the first output pair. The full 7-pair response would check both connection vectors (G1, inverted G2).
- No test checks that the PN sequence starts again after 255 bits (211.2-B-3 clause 3.4.5.2.9).
- Not a FAIL. Noted, not changed.

### Full-tree audit for remaining in-band sentinel APIs (LATER) (Nathan, 2026-12-18)

The 5 known `0 = disabled` targets (`descent_max_duration_ms`, `guard_combinator` `backup_timeout_ms`, `DEFAULT_LOCATION_EN`, `MET_START`, `expected_mag`) are swept under `OptionalParam<T>` / `MetStartMode`. Run a dedicated whole-tree pass later to find any other uncatalogued `0 = disabled`, `0 = skip`, or in-band magic-value sentinels on config and physical-quantity APIs under the `standards/CODING_STANDARDS.md` House Rule (keeping external wire formats and internal runtime counters/timestamps exempt).

### Review of safety-critical commits (Nathan, 2026-12-01)

A safety-critical commit gets a review by someone other than its author.

### Pre-commit hook positive controls + gaps (TODO) (2026-10-21)

Hook works; Gate 2 (`clang-tidy` / `build/compile_commands.json`) and Gates 3/4 now fail closed, and Gate 3 splits online `audit-cycle` tests (`ctest -LE audit-cycle` on normal commits, `-L audit-cycle` when standards/problem-report/profile files are staged). Remaining gaps:
1. G1 matches only the literal `<stdio.h>` in `src/*.cpp`; G2 skips `src/cli/**` and all `.h` files.
2. G3 and G4 build the working tree, not the staged snapshot.
3. No LF/BOM or CHANGELOG checks exist.
4. Stack-usage check (`scripts/analyze_stack_usage.sh`) still requires a `-fstack-usage` build and is not wired into the hook (the RP2350 Flash/SRAM ELF size check now runs in Gate 4 via `scripts/audit/check_elf_budget.py`).

Plan: scratch `git worktree add` at HEAD in a temp folder, configure the build dirs there, then one known-bad change per check (host-only; no boards).

### Deep-dive review of scripts/, scripts/ci, and tools/ (Nathan, 2026-11-28)

Review every script the project uses: everything under `scripts/` (including `scripts/ci/`, the push gate `scripts/ci/pre_push_gate.py`, and `scripts/hooks/`, such as pre-commit and the other hooks) and `tools/`. For each one, check that it is still needed, not outdated or superseded, and not outright wrong against the current `docs/FLASHING.md` and the push gate. Triggered by the 2026-11-28 sc-dev triage, which found three superseded Fruit Jam flash scripts (see CHANGELOG `2026-11-27-008`). Do this review before the FSK pivot proper, by an agent that did not write the scripts. Use the same bar for each script: find any pass that a broken input could still produce, and prove that each check can fail on a known-bad input (Nathan, 2026-12-05).

**`scripts/radio_link_bench.py` first (Nathan, 2026-12-05). Do before the FSK pivot proper.** The push gate runs this script on every radio push and records its "radio-link 14/14 PASS" result. A `D1–D7` bench tooling audit landed in `7b5cc678`, and its `self_check` suite (231 tests) runs in host CTest (`scripts_radio_link_bench_self_check`), but a cross-agent audit and known-bad hardware proof remain open: an agent that did not write it must review what the script sends, parses, and passes, find any pass a broken link could still produce, and prove each step can fail on a known-bad image (needs the boards and the user's go). Also in scope: `scripts/warm_reboot_audit.py` and `bench_record.py`. Starting prompt: `Documents\rc-wrap-2026-12-05\antigravity-radio-bench-review-prompt.md` (off-repo). Plan step W2b extends it.

**Legacy bench script notes:** `baseline_lora.py` / `soak_two_board.py` open follow-ups live in `docs/reports/2026-10-20_buzz_lora_baseline.md`; off-repo bench archive lives under `rc-bench-archive\` (`baseline_lora_2026-10-20\`, `plan_reorg_draft\CHANGES.md`, `pushgate_8a80734d_2026-10-21\`, `pushgate_41a304f5_2026-10-21\`).

**Remaining gate / worktree items:** `board_config.py` worktree fallback to primary `boards.local.json`, `pre_push_gate.py --target <branch>`, and `--bench --fresh` on an already-pushed tip are now implemented. (`--help`, detached-HEAD `--plan`, banner-verified flash checks, and naming the expected `.flashed.json` directory in the block message are also fixed.)

**Full workflow & token efficiency sweep (planned, Nathan, 2026-12-21; expanded 2026-12-25 & 2026-12-28):** Measure and streamline end-to-end developer/agent workflow timing, context/token overhead, and harness compliance across `pre-commit`, cross-compiles, flashing, the setup-specific canary pause (~5 s), `pre_push_gate.py`, and agent instruction loading (bundle with the `Session-checklist skill` and `.agents/skills/` progressive-disclosure migration below so Antigravity and other harnesses reliably enforce rules at lower per-turn token cost).
- **Measured harness limits & `AGENTS.md` size audit (2026-12-28):** Antigravity's built-in rule loader (`agy-customizations/docs/rules.md`) enforces a **`24,000`-byte per-file cap** (measured *after* `@[label](path)` expansion; silently truncated at line boundaries if exceeded) and a **`20,000`-token aggregate rules budget** (`defaultRulesBudget`; over-budget rules demote to path pointers), and does not expand bare `@path` lines. Today `AGENTS.md`'s 9 bare `@`-includes total **`~283 KB` (~70k tokens)** (`LESSONS_LEARNED.md` `136.5 KB`, `AGENT_WHITEBOARD.md` `73.7 KB`, `SESSION_CHECKLIST.md` `47.5 KB`, plus 6 compact policy files `2.7–5.4 KB` each = `25.3 KB`). Interim hook `.agents/hooks.json` (`scripts/hooks/antigravity_agents_include_hook.py`) inlines only files `<= 12 KiB` per file (`MAX_INLINE_BYTES`), deferring the 3 large docs (note: `SESSION_CHECKLIST.md`'s `"wrap up"` trigger preamble is also deferred until trimmed or converted to a skill). **When running this pass:** audit and document the exact rule/instruction size caps, include-expansion syntax, and compaction behavior for **all agents we use** (Antigravity, Claude Code, Grok Build, Cursor, Codex), then split `AGENTS.md` so tiny always-on guardrails fit under every harness's cap and large reference docs load on demand.
- **Validation model (`scf_graph.py` bar, Nathan 2026-12-02):** Use `scripts/audit/scf_graph.py` as the validation model for other scripts: written requirements list (`R1`–`R14` in docstring), bad/good twin fixtures as permanent tests (`scripts/audit/scf_fixture/`, `scripts/test_scf_graph.py`), planted faults on the real tree, and cross-checks against an independent source (compiler deps and linker map). Parked `scf_graph.py` suggestions for that dive: `standards/SCF_GRAPH_SCRIPT_EVAL.md` 2026-12-02 entries (Claude D and F, Gemini A and C).

### Evaluate scripts/config_wizard/ end-to-end (Nathan, 2026-12-08)

**Quick drift/bug fixes landed (`2026-12-21`):** fixed split-peripheral pyro check in `validation.py`, added 10 missing current profile keys in `cfg_emitter.py`, aligned `derivation.py` (`:.4f` lat/lon, `RadioPreset.DEFAULT` `10 Hz / 2 dBm`, `PROFILE_NAME` spaces→`_`), and added end-to-end `generate_profile.py` tests in `test_taxonomy.py`. **Still open (deeper rework, separate pass):** full UX/architecture rework of `scripts/config_wizard/` against current `docs/ADVANCED_SETTINGS.md` and interactive terminal workflows before recommending it for field profiles.

### Verification pipeline IRL refresh & `standards/` consolidation (LATER) (2026-12-15)

Follow-ups surfaced while adopting the Rule-of-Three `probation` procedure (`docs/PROBLEM_REPORTS.md`, `docs/debugging/BENCH_SYMPTOM_TRIAGE.md`):

1. **Consolidate `standards/` (`20` files -> focused normative shelf):** `standards/` has accumulated one-off evals, checklists, and narrow procedures (`SAFETY_CRITICAL_FILES_EVAL.md`, `SCF_GRAPH_SCRIPT_EVAL.md`, `JSF_101_106_TEMPLATE_REVIEW_CHECKLIST.md`, `AUDIT_REMEDIATION.md`, etc.) alongside core standards. Group or merge supporting evals/checklists into `docs/` or appendices so `standards/` stays navigable (Hard-Protected files require explicit per-file owner permission per `docs/agents/PROTECTED_FILES.md`).
2. **Pre-flight soak (`HW_GATE_DISCIPLINE.md` Rule 8) vs `ROCKETCHIP_DEV_MODE=OFF` field ELF:** Rule 8 requires running `scripts/soak_test.py` on the exact field binary that flies, but `c8d60583` compiled `[main] -> q` (`[debug]`) out of `DEV_MODE=OFF` builds while `soak_test.py` still sends `q -> d`. Update `soak_test.py` to read field-available health/telemetry counters, size soak duration from mission pad-hold (`T >= 3 * T_pad_hold`), and record a qualification note tied to the field ELF `sha256`.
3. **3-boot rule framing & push-gate warm restart (`HW_GATE_DISCIPLINE.md` Rules 2 & 5; also tie to `SESSION_CHECKLIST.md` audit):** Drop/narrow the superseded April 2026 3-boot requirement in `HW_GATE_DISCIPLINE.md` Rule 2 (normal pushes are now governed by Rule 5 `pre_push_gate.py`), clarify that 3 boots only rules out gross `p >= 63%` failures at 95% confidence (use `n = 30` `probation` for intermittent faults), and evaluate adding 1 fast `q -> k` warm restart (~4 s) into `bench_sim.py` / `station_bench_sim.py`.
4. **Flaky-test escalation by trial rate (`SESSION_CHECKLIST.md` Item 6c):** Replace the "2 different calendar days" trigger with a trial-window rate (e.g., `>= 2` flakes of the same check within the last `20` bench runs; Hard-Protected file, requires owner permission).
5. **Validation script tiering (`standards/AUDIT_GUIDANCE.md` §Hardware Validation Scripts):** Rank deterministic fault-window host unit tests + short active contention/warm-reset checks ahead of long passive bench soaks for dev/PR verification, reserving passive soaks for pre-flight pad-hold qualification.
6. **Automated `.git/rc-probation.jsonl` exposure tracker (`pre_push_gate.py` / role bench scripts):** Mechanize `probation` cycle and runtime counting locally in `.git/rc-probation.jsonl` (same local pattern as `.git/rc-bench-flaky.log`, zero `.md` commit churn) by sampling pre-flash / bench `Up s` and sticky diagnostic counters, with three anti-false-count guards: (a) **image provenance:** banner `flight-<sha>` must be clean (not `-dirty`) and satisfy `git merge-base --is-ancestor <probation_since_sha> <running_sha>` on `main` so scratch/worktree/old images score zero; (b) **active positive-control proof (`HW_GATE_DISCIPLINE.md` Rule 1):** runtime counts only when the subsystem's activity counter moved commensurately with `Up s` (e.g., `G` advancing for `R-75`, never parked/disabled idle time); (c) **boot deduplication:** count `+1` boot only on a verified `Up s` reset and track `delta_Up` within a single boot so repeated reads without a reset never double-count.

### Build-matrix tiering & HW-agnostic cross-compile workflow (LATER) (2026-12-17)

Current `scripts/hooks/pre-commit` Gate 4 runs a sequential loop over 4 hard-coded RP2350 builds (`vehicle`/`station` × `DEV_MODE=ON`/`OFF`) on every `[elf]` commit, then runs `check_elf_paths.py`, `check_field_elf_symbols.py`, and `check_elf_budget.py`. This already omits `vehicle-tiny` (`CMakePresets.json`), `board_pico2.h`, and `job_relay.h`, and scales poorly (`boards × roles × flavors`) as more boards and MCUs are added.

**When scheduled, align with standard embedded / flight-SW practice (ArduPilot / PX4 / Betaflight model):**
1. **Tier the build matrix by stage (matching the bench split in `scripts/ci/pre_commit_matrix.py`):**
   - `pre-commit`: keep fast (`<stdio.h>` ban, `clang-tidy`, host `ctest`, plus at most 1 fast canary cross-compile — e.g. `vehicle-flight` desk, or `station-flight` for `[station-only]` changes).
   - `pre-push` / CI: run the representative `MCU family × active role × desk/field` matrix and field audits (`check_elf_paths.py`, `check_field_elf_symbols.py`, `check_elf_budget.py`) once per push.
   - Nightly / release: compile the full board list (`vehicle-tiny`, `pico2`, etc.); run hardware bench tests only on reference boards.
2. **Drive the matrix from one manifest + speed up builds:** generate targets from `CMakePresets.json` (or a single build-matrix manifest) instead of hard-coding paths in `scripts/hooks/pre-commit`; parallelize builds and evaluate `ccache`/`sccache`.
3. **Eliminate redundant same-MCU recompiles (HW-agnostic architecture):**
   - Compile board-independent core libraries (`esekf`, `flight_director`, `starcom`, telemetry, fusion) once per target CPU/ABI instead of once per board; keep board differences in thin link-time descriptors or runtime board config (Unified Target model for boards sharing an MCU).
   - Replace scattered `ROCKETCHIP_DEV_MODE` `#ifdef` guards with a narrow link-time seam (`dev_hooks_desk.cpp` vs `dev_hooks_field_stub.cpp`) so desk and field builds share compiled object files and only re-link twice while keeping `check_field_elf_symbols.py` and `check_elf_budget.py` intact.
4. **Related rows:** `Pre-commit hook positive controls + gaps`. Note: changing `scripts/hooks/pre-commit` or `scripts/ci/pre_commit_matrix.py` is a `[gate]` change requiring a 2-board push bench.

### Add a distinct house-rules section to standards/ (Nathan, 2026-11-22)

Split house rules (ours, more flexible, changeable by Nathan's call) from external standards (more rigid, cite the clause) so each rule is clearly labeled. Example: the 2026-10-21 flash rule ("writes only while disarmed") is a house rule, not from a standard. Tie in with plan §19.6 (the lighter references tier, decided 2026-11-21; do not edit `standards/` yet). **Duke's suggested structure (2026-11-22), a proposal, not decided:** three tiers in `standards/` sharing one layout with plan §19.6: (1) Binding standards we claim conformance to (e.g. 133.0-B-2, 131.0-B-5), changed only by a deliberate decision with deviations recorded; (2) Reference guidance followed unless something better turns up (PUS, GSFC, FAA, Magenta/Historical books); (3) House rules (the flash rule, AO Commandments), each tagged with origin and date so it is clearly changeable. Every rule carries its source so a house rule cannot pass as a standard (as the old flash rule did). **2026-12-08 seed note:** `standards/CODING_STANDARDS.md` now has a sparse `### House Rules` subsection for the `no 0 = disabled` rule; the full 3-tier sweep remains open here for later.

### Re-evaluate the comment density rule (LATER) (Nathan, 2026-10-31)

The 15-25% band in `standards/CODING_STANDARDS.md` was meant as an upper cap, to stop long-winded agent comments. The Oct 29 audit read 15% as a floor, and agents wrote comments to reach it. Nathan had those additions reverted. When this row is scheduled: reword the rule as a cap for all code, flight code included, and say how to measure it. Consider a pre-commit check for long comment blocks, repeated comments, and book cites that are not the current issue. Until then, low density is not a FAIL. Do not add comments to reach a number.

### IEEE 1028 review-level -> decision-table mapping (PROPOSED / DEFERRED) (2026-07-04, Claude/Opus)

IEEE Std 1028-2008 recorded as a **review/audit-process** reference in `standards/AUDIT_GUIDANCE.md` Appendix B.5, kept deliberately distinct from the JSF/P10/JPL **coding** standards (how we review ≠ how we write). **Provisional, not a sole standard:** useful but broad, lightly vetted so far - complementary review standards may join it later; this is a starting point, not a settled adoption. **Open rework:** the "When to Do What" decision table in AUDIT_GUIDANCE.md sets review *scope* per trigger but leaves review *depth* implicit. IEEE 1028 names five review levels - management review, technical review, **inspection**, walk-through, audit. Map those onto the 7-tier procedure so each trigger states which depth applies (e.g. the L2-P5 manual walk = an **inspection** per Appendix B.4 "Phase 9"; a small change = a walk-through). Deferred - do when the audit procedure is next reworked. Owner decision on priority.

### Safety/ops criticality inventory (OPEN) (landed from walk WB W-15)

Optional project-wide map of **things the system does** (Go/No-Go, launch abort, pyro intent, confidence gate, ESKF healthy, FD HSM, …) -> owning files/APIs. Review priority / gate scope / doc SSOT. Not a C++ or build tier.

**WN tie is weak.** **WN-182**’s real claim is Go/No-Go SSOT; the inventory is an explicit owner tangent. **WN-184** is a load-bearing comment-vs-type contract and only points at W-15 as safety-adjacent. **Do not block** disposing those WNs on creating this list. Seeds if/when built: WN-182, WN-142, WN-172, WN-176, ESKF brake, fault recovery.

### Audit gate/debug outputs for native CCSDS health feedback (LATER) (Nathan, 2026-12-13)

Audit all bench-gate and debug console prints we added across firmware and replace TUI log scraping with native CCSDS / protocol health and functionality feedback (permanent register entry in `docs/CCSDS_REWORK_REGISTER.md`):

- **Example:** `R-63` per-turnaround `[SC]` `MAC enter` / `plcw tx` / `s50 dwell` trace lines (temporarily defaulted OFF behind `ROCKETCHIP_DEV_MODE` debug key `t` for `radio_link_bench`, with dead `RADIO: rx-entry 0x14-0x17` removed) can be replaced by on-board counters exposed via Prox-1 Type 3 Status Reports (`211.0-B-6 §3.2.4.4.4` `DLL-24`, `§6.2.3.6` `DLL-74`, `§B1.6` `DLL-147`) and/or a dedicated `133.0-B-2` Housekeeping/Link-Diag Space Packet APID in `rocketchip.xml` XTCE (`660.0-B-2`).
- Check other `[SC]` / `[RF]` / `RADIO:` / CLI debug outputs scraped by bench scripts for similar native protocol or structured diag replacements.

### ASD-STE100 for documents (LATER) (2026-10-04)

`AGENTS.md` already enforces ASD-STE100 for chat replies, new commit messages, and new `CHANGELOG.md` entries, and `starcom/docs/USER_GUIDE.md` is already written in ASD-STE100 (do not rewrite). Do not start a wide rewrite from this row. When scheduled, apply ASD-STE100 to the remaining Rocket-Chip and Starcom documents, keeping technical names, book cites, and operational numbers intact. Erase this row when that pass is complete.

### Owner-name audit in instruction docs (LATER)

**Audit: owner-name references (later).** Find every place the repo uses the owner's name. Instruction docs come first: `AGENTS.md`, `docs/agents/`, `standards/`, `.cursor/rules/`, and the hook and gate messages. Where a line states a rule or an approval step, change the name to "a user" or "the repo owner". Keep the name in history and dated records (CHANGELOG, decisions, reports, audits). Also clean up `AGENTS.md`: move the guidance that its bullets still hold into the guidance files, so that `AGENTS.md` only points to them. Do not lose any information or instruction in the move. Added 2026-12-03.

### Mermaid diagrams across architecture, project, and CCSDS docs (LATER) (2026-12-15)

Antigravity and GitHub render fenced ```` ```mermaid ```` blocks natively, and AI agents can edit and diff them as plain Markdown text (install `bierner.markdown-mermaid` for local VS Code / Antigravity `Ctrl+Shift+V` preview). Already in use: `docs/plans/historical/R75_I2C_ASYNC_AND_PA1010D_REWRITE_PLAN_2026-12-15.md`, `src/logging/README.md` (README pilot), and `README.md` (2 diagrams).

**When scheduled:**
1. Add portable Mermaid conventions (`flowchart`, `sequenceDiagram`, `stateDiagram-v2`, `classDiagram`) to `docs/plans/README.md` and `AGENTS.md` (requires owner approval per `docs/agents/PROTECTED_FILES.md`).
2. Replace or supplement ASCII flow/architecture diagrams in `docs/SAD.md`, `docs/AO_ARCHITECTURE.md`, and `docs/RBM/RUNTIME_BEHAVIOR_MAP.md` (each Hard-Protected file requires explicit owner permission).
3. Evaluate Mermaid `sequenceDiagram` / `flowchart` for human-facing CCSDS / Starcom protocol walkthroughs (hailing, `COMM_CHANGE`, COP-P frame flow in `starcom/docs/`), while keeping `.plantuml` as the executable single source of truth for `STARS` code-generated state machines (`tools/stars_prox/ProxHalfDuplex.plantuml`, `docs/tools/STARS_CODEGEN_APPROACH.md`).

### Agent tool output folder outside the repo: `C:\Users\pow-w\agent-tools` (Nathan, 2026-12-06)

Some agent tools write their output to `C:\Users\pow-w\agent-tools`. This folder is outside the Rocket Chip repo, so git status, the wrap-up check, and worktree cleanup do not see it. On 2026-12-06 it held 469 files (about 408 MB) and 3 folders, dated 2026-08-21 to 2026-12-06. Most of the files are probably tool output from bot reads; this is not yet checked. Do not clear the folder now (Nathan, 2026-12-06). If a tool you ran writes a file there by accident, delete that file yourself and tell Nathan. Do not delete files that other bots made. Later: decide how to clean this folder, and add it to the wrap-up check.

### Skills to add (OPEN)

Wanted skills - not written yet.

- **Session-checklist skill (bundle with token/workflow efficiency pass, Nathan 2026-12-25)** — create a VCS-tracked `.agents/skills/session-checklist/SKILL.md` (plus slim `always_on` `.agents/rules/` for non-negotiable `PROTECTED_FILES.md` / `IRREVERSIBLE_ACTIONS.md` guardrails) at the same time as the token/workflow efficiency pass. Solves two problems at once: (1) Antigravity and other harnesses do not expand `@file` includes from `AGENTS.md` (especially after compaction), so progressive-disclosure `.agents/skills/` ensures `"wrap up"` / `"session end"` / `"commit"` / `"push"` always loads and runs `docs/agents/SESSION_CHECKLIST.md` from line 1 with per-item verification; (2) grants add-only cadence writes (`CHANGELOG.md`, `PROJECT_STATUS.md`) only when that checklist scope is active, cutting baseline per-turn token bloat. (If the protected-file hook is revived on Claude Code, this skill drives that gating.)
- **Council skill** - when the user says “council review” / “panel check,” load `COUNCIL_PROCESS.md` (panel, stop conditions, incomplete-review offer) instead of relying on the agent to remember the file.

### Re-check paywall / commercial-tool decisions (LATER) (2026-10-11)

- STARS was rejected as a commercial autocoder, but it is open source (Apache-2.0, docs/flight_director/TOOLCHAIN_EVALUATION.md). Re-check every other tool or standard that the docs rejected as paid, commercial or paywalled; confirm the licence and price from the source before the decision stands (Nathan, 2026-10-11).

## Later — Radio, Protocols, GCS, UX & Research

### Possible nasa/CF closure-flag bug (look into later) (Nathan, 2026-11-21)

`fsw/src/cf_codec.c:108-109` in CF v7.0.2 `dev` defines the Metadata closure-requested field at shift 7 (0x80), but 727.0-B-5 Table 5-9 puts it at 0x40. The same field is used on encode (`CF_CFDP_EncodeMd`, `:582`) and decode (`CF_CFDP_DecodeMd`, `:909`), so CF can't interoperate in either direction, while two CF nodes cancel each other out. F´ fixed the same bug (fprime#6136). Found by Goddard, book-checked by Duke, lines verified. **Nathan (2026-11-22):** no upstream report of the CF bug until we look into it more. Still open: confirm with a cfdp-py round trip. See plan §21 and `docs/reports/2026-11-21_goddard_cfdp-reuse-study.md`.

### Full-duplex by split band (LATER) (Nathan, 2026-11-27)

**Full-duplex by split band (LATER, not scheduled; Nathan 2026-11-27).** Consider a second SX127x-family radio on a different band, one band per direction, each with its own filter. A same-band pair in 902-928 MHz is not a route: SX1276 blocking immunity is 76 dB at +/-2 MHz (Goddard, datasheet BI_HF; self-deafening is an estimate, not a measured number). Prox-1 full duplex is separate forward and return frequencies at the same time (Duke; 211.1-B-4 DUPLEX control). HopeRF sells band-specific modules (RFM95W-868S2 and RFM95W-915S2, datasheet ordering info; same SX1276, module built for one band). Adafruit sells one "900 MHz" version (Goddard). An 868 MHz module still does not give useful duplex: about 34 MHz below our band, same high-band front end, and not legal for unlicensed use in the US. 868 MHz is dropped as a candidate. The split-band candidate is a 433 MHz part (RFM96W or RFM98W). The Adafruit RFM96W (product 3073) is listed as the same SX1276, so the current driver is likely to carry over with band settings only, not a new driver (unverified on a board). Adafruit lists 433 MHz in the US as "ITU American amateur with limitations", so ongoing telemetry on 433 MHz needs an amateur radio license. Open: (a) confirm driver carry-over on a board; (b) 433 MHz needs an amateur license in the US; 868 MHz is dropped; (c) antenna and filter isolation on one board. Owner: research (Goddard) when scheduled.

### FPV-style scan / find (WANTED) (2026-09-02, restated 2026-09-03)

**Coupled with LoRa Hail** (Prox-1 §6 / Best-effort hail - `starcom/AGENT_WHITEBOARD.md`). Same first-impl slot: station has to acquire a vehicle that is already on some PHY. **Either/or for first implementation; FPV scan won.** Hail is not cancelled - it stays the book/MAC path after find, or if scan is not enough.

Stashed as `wip phy-scan leds docs` with both in one Starcom row - split: **scan/find is RC (this board)**; hail write-up is Starcom.

**Find axis = SF×BW at 915.0 / sync `0x12`.** Firmware-legal **6 SF × 3 BW = 18** cells (not hundreds; do not add US915 64-freq hop). CR/power/nav are not find axes. 18 is FPV-goggle sized (Fatshark ~40 ch). Lock/apply uses `radio_config_nav_fits_hz` (125/10 SF7 refused) — same gate as COMM_CHANGE / NAV_PRESET.

**Dual-use (list stays small):** station tool = (1) find *our* vehicle (valid PLTU) (2) show which cells are occupied (RSSI/CAD) like goggles. Prior art: Hertz-Hunter, MikyM0use OLED-scanner / JAFaR (RX5808 RSSI sweep + autoscan), PortaPack FPV Detect (40-ch AutoScan). Pattern: finite table, RSSI bar per cell, lock strongest / first match. Extra vs analog FPV: CRC’d PLTU vs raw energy. **RX-only while sweeping.**

A host-testable unique-PHY stepper is on main: `src/safety/station_phy_scan.h` and `test/test_station_phy_scan.cpp`. It is not wired into firmware. It walks unique SF/BW/CR keys from the current `kRadioConfigTable` (today three PHY cells, all SF7 CR5). The wanted find axis is still firmware-legal 6 SF × 3 BW = 18 cells; that expansion is not in this helper yet. The 2026-09-02 untracked copies were archived in `rc-stash-archive/sc-dev-untracked` (CHANGELOG 2026-10-13-001 for the stash triage).

### Class D outdoor BW rank (WANTED) (2026-09-03)

125 vs 250 vs 500 at +20 dBm, then step down. Only BW-for-range rank. Desk stays 2 dBm. Procedure: `starcom/docs/integration/TWO_BOARD_SOAK.md`. Report: `docs/RADIO_SOAK_PASS_AB_2026-09-03.md`.

### Adaptive TX power (WANTED) (2026-09-03)

Owner-wanted after LoRa Pass A. Not hail. Boot is 2 dBm on both boards now; waits on a SET sender (Power SET row) and the driver rewrite (AO / QEP row).

### Transport-agnostic pad-position push (`IVP-103`) (LATER) (2026-12-29)

Deferred from Stage 3D (`docs/IVP.md`). Push launch-site coordinates (lat/lon/alt) to a vehicle that has no onboard GPS (or no pre-launch lock) so it can run WMM2025 lookup, persist the site to calibration storage, and set the ESKF origin without recompiling firmware. Keep the message decoupled from the delivery medium: define one transport-agnostic CCSDS Space Packet / `CmdTc` command in SEDS (`tools/eds_codegen/rocketchip_packets.eds.xml`) so the same packet works over Starcom Proximity-1 RF, USB, or any future pad umbilical.

### Hobby secondary link (BT / Wi‑Fi) (WANTED) (2026-09-18)

CCSDS-style split: high-rate TM stays on the Prox-1 LoRa air; a **second physical path** for low-latency ground commands (pad ARM/DISARM, settings) and other short important traffic. Hobby-grade Bluetooth or Wi‑Fi, not a second Starcom MAC. FTS/abort stays onboard. LoRa remains the book range link. PHY/chip TBD.

### HD token N: user-facing preset (WANTED) (2026-09-18)

Table and default N=11 live in `src/starcom_adapt/README.md` (RC product). Book MIB/token is `starcom/docs/USER_GUIDE.md` + GLOSSARY. Later configurator or radio preset; do not silent-retune `flight_mac_mib()`. Other latency cut: hobby secondary link row.

### Upcoming GCS refresh pass (LATER) (Nathan, 2026-12-13)

Dedicated refresh pass covering all host GCS stacks (permanent scope note in `docs/gcs/README.md`):

- **Yamcs TM/TC live station bridge** (moved from Pre-FSK Item 4 optional Step `4.4c`; XTCE `660.0-B-2` MDB + Docker oracle remain active from Step `4.4b` in `docs/gcs/yamcs/`).
- **Open MCT (`oMCT`)** — wire `akhenry/openmct-yamcs` alongside the CSV fallback and resolve the open `docs/gcs/openmct/` ingest/layout items below.
- **ArduPilot-based GCS** — Mission Planner and QGroundControl MAVLink USB bridge (`docs/gcs/qgcs/`, `src/station/gcs_mavlink.{h,cpp}`, toggle-only MAVLink CDC lock item below, coordinated with `R-69` and `R-76`).
- **Space Packet as the core unit (RC side; design/SLE options in `starcom/AGENT_WHITEBOARD.md`):** air is Starcom CCSDS Space Packets only (`sc_air.h`), while the station still translates to MAVLink for USB (`gcs_mavlink.cpp`, `kMavlink`, `stream_mavlink_station.py`). Remaining USB-GCS MAVLink paths to sort (over-air MAVLink, `ao_radio` pass-through, `ROCKETCHIP_STAGE_T3_MAVLINK`, `EncoderType::kMavlink`, and `mavlink_rx.*` are already retired): `src/station/gcs_mavlink.{h,cpp}`, `src/station/usb_gcs_bridge.{h,cpp}`, `MavlinkEncoder` (`include/rocketchip/mavlink_encoder.h`, `src/telemetry/mavlink_encoder.cpp`), `StationOutputMode::kMavlink` (`station_output_mode.h`, `rc_os.cpp`, `ao_telemetry.cpp`), `lib/mavlink`, `test/test_gcs_mavlink.cpp`, `test/test_mavlink_encoder.cpp`, and related GCS docs.

### GCS standalone app (2026-10-01)

**Open bug:** pinning the running app window to the taskbar saves plain Chrome, not the app. The old tk launcher pinned fine. Planned fix: give the Chrome window its own AppUserModelID matching the shortcut and relaunch details, or go back to a native pywebview window (pywebview 6.2.1 is installed and worked earlier), which pins like the old launcher. Not started. It needs launch/close tests on the PC, so wait until Nathan says he is done testing.

**Unverified by Hamilton:** live station mode in the standalone app; plots with the facsimile feed after the Real-Time default; Real-Time showing on screen; taskbar icon and title.

**CONFORMANCE / seq-count:** `starcom/docs/CONFORMANCE.md` already records per-APID counts (corrected 2026-10-29) and adapter-side gap detection. The seq count is board-verified (2026-10-20, baseline report). Prompt files in `docs/decisions/prompts/`.

**Parked:** grey no-data look for gauges/LAD; RF page; FDAI 8-ball; GPS-present flag; MAVLink toggle-only; custom Leaflet map spike; phone/responsive support; Yamcs (judged overkill for now).

### GCS glass: live oMCT PoC (NEXT) (2026-09-20)

**PoC proven (desk):** Master Dashboard QGC-style ring + facsimile OK; live Fruit Jam COM7 into Open MCT works via `stream_mavlink_station.py` (MAVLink USB) when station is in kMavlink. Facsimile: `feed_facsimile.py` + Play http://127.0.0.1:8092/. Serve from `docs/gcs/openmct/` (not hello-world alone) so `../plugins` resolve — URL http://localhost:5000/hello-world/.

**Still to work out (not done):** field mapping / which gauges light from station vs vehicle; RSSI/LQ/SNR on glass when only MAVLink USB (no RADIO_STATUS yet); ANSI `stream_station.py` path vs MAVLink path; layout tweaks Nathan noted.

**Parked firmware:** auto first-STX (0xFD/0xFE) lock into exclusive MAVLink CDC fights ANSI dash / oMCT scrape — make MAVLink toggle-only, off by default (boot stays ANSI). See `src/cli/rc_os.cpp` sniff + `StationOutputMode`.

### GCS glass: LCARS skin (WANTED) (2026-09-05)

Desk Open MCT hello-world is on Espresso with stacked RSSI/SNR/Baro + radio overlay. **LCARS skin** (louh/lcars or frame-wrapper) is the next aesthetic pass after more field testing / layout tweaks. Do not start unprompted; themes after ingest was the prior lock and ingest is now desk-proven. Background research: `docs/reports/2026-09-04_chat_gcs-ui-aesthetic-research.md` (added 2026-12-11 from a loose file).

### RCOS / CLI polish pass (LATER) (Nathan, 2026-12-14)

Non-blocking UX and CLI items surfaced during Pre-FSK Item 4 physical walkthrough (Item 6) to address in a dedicated RCOS polish pass:

- **Mainstream terminal compatibility (VS Code Serial Monitor, PuTTY, TeraTerm, screen/minicom):** VS Code Serial Monitor is line-buffered / intercepts `ESC` by default. Add explicit printable cancel keys (e.g. `n`/`x`/`q`) alongside `ESC` on all prompts and menus, and test across mainstream terminal programs.
- **Go/No-Go preflight TUI (`cli_hw_status.cpp`, `go_nogo_checks.cpp`):** Separate `Mandatory (T1)` vs `Advisory (T2)` sections clearly, label `T2` rows `WARN` instead of `NO-GO`, and show `VERDICT: GO (N T2 warnings)` when `T1` passes with `T2` warnings.
- **Health / ESKF brake UX (`health_monitor.h/.cpp`, `cal_hooks.cpp`):** Rename misleading `Watchdog` ESKF-brake label (`kHealthWatchdogOk` -> `ESKF Brake`, distinct from `PIO`), and have `cal_post_hook()` clear/re-enable the ESKF brake after saving calibration.
- **Menu & prompt consistency (`cli_menus.h`, `cal_ui_wizard.cpp`):** Standardize submenu back key (`z` everywhere instead of `x` in `[cal]`), fix prompt order on `d`/`x`/`c -> r` (currently prints `[main]`/`[cal]` before user input and omits prompt on cancel), and add beacon (`b`) toggle-off.
- **Advanced Settings submenu (field images):** Entire `[debug]` (`q`) submenu is now `ROCKETCHIP_DEV_MODE`-only; expose regular-use readouts (e.g., `boot/HW`, `sensors` / `RX status`) under an Advanced Settings menu inside `[settings]` for field builds.
- **Calibration wizard (`cal_ui_wizard.cpp`, `cal_solvers_imu_baro.cpp`):** Drop redundant Level step before 6-pos Accel (or separate ArduPilot-style attitude trim) and fix `Level: --` appearing after `Passed: 4`.
- **`q -> e` ESKF live dashboard:** Upgrade raw text stream to a live ANSI dashboard inspired by the Station pad.
- **Station bugs & command queueing (`R-69`, `R-76`, `R-77`):** Fix `m` output-mode cycle (`R-76`, coordinated with GCS refresh pass MAVLink toggle-only), send vehicle clear on `c -> c` `clear T-` (`R-77`), and evaluate replacing the single-slot tracked-command latch in `src/station/cmd_latch.cpp` with a bounded pending list (`R-69`, coordinated with GCS refresh pass).
- **Sensor temperature check:** Follow up on RP2350 MCU die temp (`~34 °C` Feather vs `21.5 °C` Fruit Jam) and open DPS310 temperature-bias errata (`docs/hardware/PERIPHERAL_ERRATA.md` §3 `0x0E`/`0x0F`/`0x62`).

### RC_OS / station pad UX (WANTED) (2026-09-18)

Station pad is the Fruit Jam ANSI dashboard (`src/cli/rc_os_dashboard.cpp`); console after `x` is `cli_menus.h`. Not Open MCT.

**Dashboard configurator.** Host tool so the user can lay out the pad (which rows, order) without a firmware sitting each time. **Drag-and-drop belongs on the configurator**, not the USB ANSI pad; the pad just consumes a saved layout. Default **operator pad stays one layout.**

**Named views** (configurator presets, not extra firmware products): flight-only, RF-only, IMU, and a **raw-data / workbench lab** dash (full counters, unscaled fields, RATE-class dumps). Lab view is for the bench, not the range pad.

**ASCII attitude indicator.** Wanted if USB CDC + redraw latency stay acceptable (pad is 1 Hz idle / per-RX). 80-col / ~18-row glass may be the limiter, not the quaternion. Gate on a desk latency/readability check before keeping it.

### OLED live telemetry activity-log overlay (WANTED) (Nathan, 2026-12-09)

Add a CLI-style live status and activity-log readout for the OLED (similar to a video game's advanced activity-log overlay) showing what the telemetry engine is doing in real time (MAC state, TX/RX turns, active hops, pending commands, link events).

### Analog FPV OSD for the Telestar expansion (Nathan, 2026-11-23)

**Reference for when the Telestar expansion includes analog video feeds (Nathan, 2026-11-23).** PIO can overlay a live analog (NTSC/PAL) FPV OSD on the RP2350. HSTX does not help with analog overlay. Pointer only; nothing is scheduled.

**Code and hardware to pull from (fact).** Betaflight FB_OSD / Pixel OSD (PR #14882, merged, in 2026.6): `osd_tx.pio` and `osd_pico.c`; three pins (white, black, sync-detect); PAL/NTSC character grid plus pixel-drawn horizon, sidebars, and sticks. Notes: https://betaflight.com/docs/wiki/release/Betaflight-2026-6-Release-Notes and https://github.com/betaflight/betaflight/pull/14882. Betaflight is GPLv3, so reuse has to stay license-compatible; do not copy that code straight into this tree. OpenFC Lite Mini analog front end: the MCU is an RP2354A (QFN-60; verified from that repo's `AGENTS.md`), with a TLV7031 sync comparator, SN74LVC1G3157 SPDT switch, and op-amp on GPIO14-16 (`OSD_W`, `OSD_EN`, `OSD_SYNC`) — https://github.com/OpenDrone-hw/OpenFC-Lite-Mini/blob/main/AGENTS.md. ArduPilot RP2350 PR #32995 is still open (checked 2026-11-23); it claims PIO scan-out analog OSD and also lists MSP DisplayPort: https://github.com/ArduPilot/ardupilot/pull/32995.

**RP2350 facts** (datasheet Release 9, https://pip.raspberrypi.com/documents/RP-008373-DS-rp2350-datasheet.pdf): three PIO blocks / 12 state machines (section 11.1); the Betaflight OSD program is 31/32 instructions and needs a whole block to itself; no user analog comparator (OpenFC adds the TLV7031); HSTX is output-only (section 12.11, GPIOs 12-19); ADC is 12-bit 500 kS/s (section 12.4). **Inference:** 500 kS/s is too slow to digitize NTSC/PAL, so overlay is timed analog switching, not frame capture; HSTX is for digital video output (DVI-style), not analog overlay or video ingest.

**Digital FPV (fact).** DJI / Walksnail / HDZero OSD is MSP DisplayPort over a UART; no video hardware on the flight controller. Betaflight: https://betaflight.com/docs/development/API/DisplayPort. ArduPilot: https://ardupilot.org/plane/docs/common-displayport.html.

**MAX7456 (fact, not re-verified live).** Classic analog OSD chip. An Analog Devices / Maxim FAQ reports it obsolete with no replacement planned; that page was not re-fetched on 2026-11-23. AT7456E-class clones are still common.

### `rp400` git remote = Pi 400 keyboard clone (DEFER) (2026-08-20)

Not a radio chip and not WSL. Git remote `rp400` (`npow@192.168.1.233:~/Rocket-Chip.git`) is an early clone onto the **Raspberry Pi 400** keyboard computer (CYBERDECK HAT/Bonnet on hand - `docs/hardware/HARDWARE.md` Ground Station). Host was off/unreachable 2026-08-20. Local tracking of `claude/tender-banach` was dropped; that branch may still exist on the Pi (Feb 2026 SAD/ESKF, already an ancestor of `main`). **Do not chase it now.** Next time that machine is used - likely Stage 12B Yamcs / OpenMCT / advanced GCS - if the clone has not been fully redone, delete leftover branches there (at least `claude/tender-banach`). CHANGELOG `2026-08-20-004` is the land-time note.

### Check Hackaday for posts that are relevant to Rocket Chip (LATER) (Nathan, 2026-12-08)

(https://hackaday.com) can have more posts that are useful to the project. Example: "Making Sense Of RP2350 DMA Data Requests" (2026-12-08) covers bench tests by Linus Akesson of RP2350 DMA data requests (DREQ). These tests show that two DMA channels can share one DREQ in a ping-pong configuration. The tests used only one A2-stepping chip, and the results are not in the published errata. Rocket Chip now uses DMA for the SX1276 continuous FSK PIO1 bitstream (`src/drivers/sx1276_pio_dma.cpp`); this post is relevant to that path and any future SPI/logging DMA. Look through Hackaday for other posts about the RP2350, LoRa and SX127x radios, flight computers, I2C sensor faults, and related subjects. Make a list of the posts that are relevant, with a short note about each.

### Evaluate: open-source repos from NASA and similar groups (the user, 2026-12-13)

Evaluate the entries marked `evaluate` in `docs/EXTERNAL_RESOURCES.md` (added 2026-12-13).

### Local-LLM try-later shortlist (OPEN)

Not adopted. Detail: `docs/tools/LOCAL_LLM_COMPANION_RESEARCH.md` §5. WSL `.wslconfig` is **48GB** (Cookbook ~47 GB after refresh).

Cookbook scan-row Download for Devstral hits **official** `mistralai/Devstral-Small-2-24B-Instruct-2512` (no GGUF). Use Direct Download: `unsloth/Devstral-Small-2-24B-Instruct-2512-GGUF`.

- **Devstral Small 2 24B** - owner trying **Q8_0** first (`…-Q8_0.gguf`, ~23 GB). Q4 later for A/B. Do not pull the whole Unsloth repo.
- Qwen3.6-35B-A3B
- Gemma 4 31B QAT-Q4_0 (`google/gemma-4-31B-it-qat-q4_0-gguf`, not Cookbook’s Q4_K_M row)
- Nemotron 3.5 Lightning 30B

### Research / deferred

Unique leftovers only — last-gasp is **Fault beacon last-gasp (HELD)**; FSK/SDLS/SET OTA are the Starcom board.

- **Datasheet RAG.** Index the remaining hardware PDFs we use (RP2350, SX1276, Pico SDK; the multi-color CCSDS shelf is now indexed in `starcom/standards/ccsds/navigator/query_ccsds.py`) so register lookups are a query. Pointer not authority (LL 37/38). Independent of local vs cloud LLM (see Local-LLM shortlist). Starcom wire codecs already landed; remaining is datasheet/register RAG, not framing.
- **ELRS on RP2350.** Native ExpressLRS / PIO hop vs Telstar CRSF module. Future radio protocol, not this PHY.
- **PIO SM halt is undetectable** (IVP-130 Scenario 5). Accepted Core/Titan gap; mitigation is a second MCU. Gemini-tier.
- **AON-timer prior-uptime** — stubbed to 0 in the anomalous-boot confidence gate. POWMAN already covers brownout; wire `pico_aon_timer` only if auto-zero-baro false-positives need a second corroborator. `docs/decisions/FAULT_RECOVERY_2026-05-14.md`.
- **Battery ADC.** Hardware not wired. ADC pin + driver + telemetry field.
- **General `ROCKETCHIP_DEV_MODE` I2C fault-trace ring (considered & deferred, 2026-12-15).** During `R-75` investigation, a general `DEV_MODE`-only I2C abort/event ring buffer inside `src/drivers/i2c_master.cpp` was prototyped on bench branch `grok/r75-diag` (`3ea74b85`) and evaluated by Council (2026-12-15). Deferred so Tier 1 `i2c_master.cpp` keeps identical `dev` and `field` object code with zero `#ifdef ROCKETCHIP_DEV_MODE` divergence; permanent probe-filtered `i2c_abrt=<src>@<addr>` + PA1010D `rst:N` counters landed instead. Revisit only if a future multi-device bus issue needs chronological trace history.

### Far-future

Mission Profile OTA, F' evaluation (branch `fprime`, CHANGELOG 2026-10-14-001), u-blox GPS, OTA drivers, GPS-free 3D reconstruction, MATLAB export - all tracked in `docs/PROJECT_STATUS.md` future features.
