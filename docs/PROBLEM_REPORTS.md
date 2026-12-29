# Problem Reports (Project-Wide Finding Tracker)

**Status:** State-of-system. Living document.
**Established:** 2026-05-12 (as part of the 2026-05-07 master standards audit cycle).
**Purpose:** Single project-wide log of open Problem Reports (PRs) — audit findings, bench-debug findings, agent-flagged code defects, and any other discovered issue that warrants tracking through to closure.

---

## Why this file exists

Adapted from the DO-178C "problem report" concept: every discovered issue is recorded, analyzed for impact, tracked through fix and verification, and explicitly closed. Without a single living log, the project's open findings end up scattered across audit reports, whiteboard rows, LL entries, commit messages, and agent memory — making it impossible to answer "what's open" at a glance and easy to forget items that aren't actively in front of someone.

**This file is NOT:**

- `AGENT_WHITEBOARD.md` — that's for short-lived irregular flags between sessions. PRs are tracked items with a defined lifecycle, not whiteboard notes.
- Per-audit `## Remediation` sections — those are audit-scoped and frozen on commit. This file is the project-wide superset that audit cycles draw from and contribute back to.
- `LESSONS_LEARNED.md` — that's the historical record of *how problems were debugged*. This file is the *current open queue* of problems being worked on.
- `standards/ACCEPTED_STANDARDS_DEVIATIONS.md` — that's the log of *user-accepted permanent deviations*. PRs in this file are open work; once accepted as a permanent deviation, a PR row migrates out of this file and into ACCEPTED_STANDARDS_DEVIATIONS.md.

**This file IS:** the central state-of-system list of every open Problem Report the project knows about, regardless of where the PR originated.

---

## PR lifecycle (states)

Every row carries one of the following states. The state column is the most important column — it's how a reader knows whether the row is waiting for analysis, waiting for code work, waiting for verification, or waiting for the close gate.

| State | What it means | What's needed to advance |
|---|---|---|
| `open` | Discovered and recorded. No analysis yet. | Run impact analysis (what files / mechanisms does the fix touch? what other PRs share those? what audit gates does it interact with?). Record edges in the dependency-graph column. |
| `analyzed` | Impact analysis complete. Disposition recorded (REMEDIATE / ACCEPT / DEFER). Ready for sequencing. | Schedule into a remediation cycle per `standards/AUDIT_GUIDANCE.md` Appendix C category ordering. |
| `in-progress` | Used only when a fix is paused or handed off before verification. Normal fixes skip `in-progress` doc edits and advance straight to `verified` after verification passes (`SESSION_CHECKLIST.md` item 5). | Finish and verify the fix, then advance to `verified` (or `probation` if the hardware symptom was intermittent and not reproducible on demand). |
| `probation` | Code fix landed and passed host tests + push-gate bench, and diagnostic/gate tripwires are armed, **but** the pre-fix hardware or timing symptom was intermittent and could not be forced on demand in a bench A/B test. | Complete the row's zero-failure operational exposure bar (Rule-of-Three cycle or runtime count during normal dev — never a calendar date; see `## Intermittent-fault probation` below). Advance to `verified` (or `closed` at audit regression) when met; revert immediately to `open` if any failure or tripwire fires ($f \ge 1$). |
| `verified` | Local commit verification passed and the defect's reproduction path (or its `probation` exposure bar) proved the fix. | Run the audit-suite regression (or, for non-audit PRs, the project's normal scripted-check suite) at the next category transition. Independent verification (a re-audit or a next-cycle review) is the strongest form. |
| `closed` | Audit-suite regression passed end-to-end. The row signed and locked. | Nothing — row stays in this file for historical reference, or is archived per `## Archived (Closed) Problem Reports` below. |
| `accepted` | Migrated to `standards/ACCEPTED_STANDARDS_DEVIATIONS.md` as a permanent user-signed deviation. | Nothing — row stays here as a stub pointer to the deviation entry. |
| `deferred` | Scheduled for a future cycle. Requires a one-line safety-impact rationale (per `standards/AUDIT_GUIDANCE.md` Step 8). | Re-evaluate on each milestone close; promote to `open` / `analyzed` / `in-progress` when scheduled. |

A PR can move backward on a halted remediation cycle (per `AUDIT_GUIDANCE.md` Appendix C.7) or when a PR in `probation` or `verified` recurs on hardware (`probation` / `verified` -> `open`). The recorded state always reflects the current truth.

---

## How a PR is born

Three intake paths:

1. **Audit finding** — a dated audit report's `## Remediation` section names a finding. The audit's Phase 8 wrap copies each non-closed finding into this file as an `open` (or `analyzed`, if the audit already did impact analysis) PR row with a back-reference to the dated audit report.
2. **Bench-debug finding** — a debug session surfaces an issue that isn't fixed in-session. The session-end note adds an `open` PR row here rather than (or in addition to) writing to the whiteboard.
3. **Agent-flagged defect** — an agent reading code notices something. If the issue is non-trivial and the agent isn't fixing it in the current task, it gets logged here as `open`.

The whiteboard rule still applies: if it's a short-lived irregular flag (a one-paragraph note about a specific recent observation), `AGENT_WHITEBOARD.md` is correct. If it's a tracked defect that will work through the lifecycle, this file is correct.

---

## How a PR is closed

A PR is `closed` when:

1. The fix landed and passed verification (advanced from `open`, `analyzed`, or paused `in-progress` to `verified`, with any new `R-NN` ID checked against `origin/main` right before merge).
2. The audit-suite regression (or equivalent scripted-check pass) ran cleanly post-fix (state was `verified`, advanced to `closed`).
3. The row is signed in the dated audit report's `## Remediation` section if the PR was audit-originated, OR in a focused commit if the PR was non-audit-originated.

For audit-originated PRs, "closed" maps onto the dated audit report's row also being signed. For non-audit PRs, "closed" is recorded here directly with the commit SHA that completed the verification gate.

---

## Intermittent-fault probation (zero-failure Rule of Three)

Use `probation` instead of `verified` whenever a hardware-coupled or timing-coupled defect cannot be reproduced on command in a pre-fix bench A/B test. Unit tests and a green push gate prove that the identified code fixes work. They do not prove that an intermittent hardware or environmental cause is gone.

1. **Count operational exposure, never calendar days.** Do not set a calendar expiration date ("close in 2 weeks"). A board sitting powered off accumulates zero trials. Count only real operational cycles or powered runtime accumulated during normal development (no dedicated passive soak is required unless the owner asks for one).
2. **Mathematical basis & quick-reference table.** From non-parametric binomial reliability demonstration (`1 - C = R^n = (1 - p)^n => n = ceil(ln(1 - C) / ln(1 - p))`, approximated at 95% confidence by `-ln(0.05) = 2.9957 ≈ 3`, the **Rule of Three** `n ≈ ceil(3 / p)`):

   | Target fault ceiling (`p_target`) | Min reliability (`R`) | `n` trials @ `C = 90%` | `n` trials @ `C = 95%` (Project default) |
   |---|---|---|---|
   | `<= 10%` per cycle (default floor) | `>= 90%` | `22` | **`29` (`30` Rule-of-Three floor)** |
   | `<= 5%` per cycle | `>= 95%` | `45` | **`59` (`60` Rule-of-Three)** |
   | `<= 1%` per cycle | `>= 99%` | `230` | `299` (`300` Rule-of-Three) |

   - **Discrete-cycle faults** (boot, warm reset, flash, command hop): require **`n = ceil(ln(0.05) / ln(1 - p_target))` consecutive zero-failure cycles (`f = 0`)**, with a **project default floor of `30` cycles** (`p <= 10%` at 95% confidence).
   - **Continuous-runtime faults** (mid-session dropout or brownout with observed pre-fix mean interval `T_0`): by the Poisson / exponential zero-failure bound (`P(0 events) = e^(-lambda * T) <= 0.05 => T >= -ln(0.05) * T_0 ≈ 3 * T_0`), require **`T >= 3 * T_0` cumulative powered operational runtime** with zero unrecovered faults (**default floor: `90 minutes`** when `T_0` is ~20–30 min).
3. **Armed tripwire prerequisite.** A PR may enter `probation` only when an automatic gate (such as `pre_push_gate.py`) or an in-band sticky diagnostic counter will surface any recurrence (`standards/HW_GATE_DISCIPLINE.md` Rule 1 & Rule 4). Silent recovery without a counter does not qualify.
4. **Exit rules (strict zero-failure condition).** Zero-failure plans achieve minimum sample size only when `f = 0`. When the exposure bar completes with `f = 0`, advance `probation` -> `verified` (or `closed` if the Level-2 regression also ran). If even one recurrence fires (`f >= 1`), the demonstration fails outright: move the row back to `open` immediately and record the tripwire readout.
5. **Standards & primary references** *(adapted engineering practice; not a formal certification claim)*:
   - **NASA-STD-8729.1 (Rev A)** (*NASA Reliability and Maintainability Standard for Spaceflight and Support Systems*): Closed-loop PRACA / FRACAS objective requiring root-cause corrective action, positive verification, and operational recurrence control before anomaly closure.
   - **DO-178C (§7.2.4 / §9):** Problem Report lifecycle separating local fix verification from integrated closure.
   - **IEC 61123** (*Reliability testing — Compliance test plans for success ratio*): Fixed-trial binomial pass/fail compliance test plans and trial-independence requirements.
   - **MIL-HDBK-781A / MIL-STD-781D** (*Reliability Test Methods, Plans, and Environments*): Fixed-duration Poisson / exponential zero-failure MTBF demonstration (`T >= -ln(1 - C) * MTBF`).
   - **NIST/SEMATECH e-Handbook of Statistical Methods (§8.2.1.5):** Zero-failure ("success-run") binomial sample-size formula `n = ceil(ln(1 - C) / ln(R))` and single-failure invalidation rule.
   - **Hanley, J. A. & Lippman-Hand, A. (1983)**, *"If Nothing Goes Wrong, Is Everything All Right? Interpreting Zero Numerators"*, *JAMA* 249(13):1743–1745: Primary derivation of the 95%-confidence **Rule of Three** (`p_max ≈ 3 / n`).

---

## How a PR is accepted (becomes a permanent deviation)

When the user explicitly signs off on accepting a PR as a permanent deviation rather than fixing it, the row moves out of this file and into `standards/ACCEPTED_STANDARDS_DEVIATIONS.md` Active section. A stub row stays here pointing at the deviation entry, with state `accepted`.

This is the only path by which a PR leaves this file other than `closed`.

---

## Active PRs

Each row: `ID`, `Title`, `Origin`, `State`, `Disposition`, `Files / mechanism`, `Depends on`, `Owner / next action`, `Safety-impact note (required for DEFER)`.

Inline notes after each table entry are fine when the row needs more context than the columns can hold; large discussions belong in the dated audit report or a focused decision doc instead.

| ID | Title | Origin | State | Disposition | Files / mechanism | Depends on | Owner / next action | Safety-impact (if DEFER) |
|----|-------|--------|-------|-------------|-------------------|------------|---------------------|--------------------------|
| R-33 | ESKF fusion follows the core 0 idle wake (~116–128 Hz), not the 200 Hz / 225 Hz IMU step | Bench 2026-10-14, vehicle `02FBDDB8E1CA1281`, image `flight-be417ef7`. Cable-in windows 111–113 Hz. Span 211.65 s including 56.78 s with USB gone: fusion 116.4 Hz, IMU 989.1 Hz, counters continued. Full-tick body ~4.6 ms. | analyzed | REMEDIATE (phased) | `qv_idle_bridge` (`src/main.cpp`) runs `eskf_runner_tick()` then `__wfi()`. Logging Phase 2 switched ICM-20948 to `225 Hz` hardware FIFO (`kEskfImuDivider = 1` in `src/fusion/eskf_runner.cpp:43-45`; comments at `:70` and `:623` still say `1000 Hz / 5`). `eskf_run_predict()` integrates the newest sample across the real timestamp gap (1–100 ms). The QP tick is one 10 ms timer (`lib/qep/bsp_qv.c`, `QF_MAX_TICK_RATE` 1). | none | Council 2026-10-14 (NASA/JPL, Professor, ArduPilot, Cubesat), unanimous on timing. Phase A (pre-FSK) complete. **2026-12-27 & 2026-12-29 CLA updates (`docs/audits/cla_rbm/cla_2026-12-29.md`, `flight-73096c6a`, 107 min uptime):** `predict 188 µs avg (125..301 µs)`, `full-tick 3,582 µs avg (2,875..72,272 µs)`, `qv_idle_bridge max_us=72,340 µs` (one-shot 72 ms spike is `service_wmm_persist()` -> `calibration_save()` NOR erase on first GPS 3D fix), `IMU 226.9 Hz`, `827,252` ESKF calls / `6,441.9 s` = **`128.4 Hz`** effective average. Stage 2B Arm B empirically proved `core1_i2c_pause()` and `i2c_master_reset()` are unnecessary during NOR writes (`0` sensor errors). **Phase B (now post-FSK, bundled with `R-59` in `AGENT_WHITEBOARD.md` "ESKF and IMU fusion evaluation & modernization"):** re-evaluate the ESKF rate target against `225 Hz` FIFO and remove the 72 ms `service_wmm_persist()` idle-bridge stall. | Until Phase B the flight step is ~7.8–9 ms hold-last (~128 Hz). Steady rates integrate cleanly and the filter reports healthy, but ramp error scales with step size and the first-fix WMM erase stalls Core 0 for ~72 ms while in `kIdle`. |
| R-39 | PIO backup deploy timer WIP evaluation code (gated OFF by default; `3a`–`3c` fixed, `3d` awaits real HPR pyro pins) | Safety-critical list evaluation (`standards/SAFETY_CRITICAL_FILES_EVAL.md` F1), 2026-12-01. Code read on `e8214dff`; Phase 1A deeper eval 2026-12-27 (`376356ce`). L2P5 IDs CW-B37-01 / CW-X5-01 (fixed 2026-12-29), CW-X5-06 (fixed), CW-X5-07 (fixed 2026-12-29). | open | REMEDIATE (`3a`–`3c` fixed in source 2026-12-29; `3d` awaits real HPR pyro hardware for live bench sign-off) | (1) Default-off WIP gating (`ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER=OFF`, passive Estes default, blocked by `check_field_elf_symbols.py`), `OptionalParam<float>` (`9026e75a`), and `CW-X5-06` (`src/safety/pio_backup_timer.cpp`). (2) **Fixed 2026-12-29 (`3a`–`3c`):** `(a)` `ao_flight_director.cpp` (`fd_sync_pio_backup_on_phase`) now arms backup timers only on launch (`FlightPhase::kBoost`, never `SIG_ARM` on pad) and disarms on every transition into `kIdle` or `kLanded` (covering auto-DISARM and timeouts); `(b)` `pio/backup_timer.pio` pulls 2 TX FIFO words (`countdown` + `kPioBackupPulseTicks = 199999U` for exact `200 ms` pulse at `1 MHz`), deleting dead `mov x, osr` and shrinking to `10` instructions; `(c)` `pio/backup_timer.pio` latches completion via per-SM RX FIFO (`push noblock`) read by `!pio_sm_is_rx_fifo_empty()` in `pio_backup_timer_fired()` (zero shared PIO2 IRQ flags, cleared on arm/cancel/disarm). Verified by `test/test_pio_backup_timer.cpp` (`4/4` PASS) and opt-in `-DROCKETCHIP_ENABLE_PIO_BACKUP_TIMER=ON` RP2350 build (`0` warnings). (3) **Remaining (`3d`):** No real pyro pins on Feather RP2350 (GPIO 12/13 are HSTX pads); keep WIP flag `OFF` until real HPR pyro hardware exists and live bench tests pass. Standards: NPR 7150.2D SWE-134 items a, c, i; MIL-STD-882E Table IV cat 1 / Table V SwCI 1. | Real HPR pyro hardware for `(3d)` live bench verification. | **OPEN (2026-12-29, `3d` hardware-blocked only):** All source logic defects (`3a`–`3c`) are fixed and verified (`test_pio_backup_timer 4/4` + opt-in RP2350 build clean). Keep `open` and WIP-gated `OFF` until real HPR pyro hardware exists for live bench verification (`3d`). | — |
| R-59 | banked_turn_10s replay reference for glibc 2.39 does not agree with MSVC or glibc 2.41; `update_mag_3axis()` lacks `3×3` attitude Jacobian `H_att` | Found 2026-12-07: host test `ReplayRegressionTest.MatchesReference/banked_turn_10s` on a Debian glibc 2.41 Linux host. Root cause analyzed 2026-12-13 (`643e5f29`) and reproduced live 2026-12-29 (`docs/audits/cla_rbm/cla_2026-12-29.md`). | analyzed | REMEDIATE | `src/fusion/eskf_meas.cpp` (`update_mag_heading()`, `update_mag_3axis()`), `src/fusion/ud_factor.cpp`, `test/data/reference/banked_turn_10s_ref.glibc-2.39.csv`, `test/data/reference/banked_turn_10s_ref.msvc-1929.csv`. **2026-12-13 Root-cause (`643e5f29`):** `update_mag_heading()` uses a 2D Euler compass with single-column body-Z Jacobian `H = [0, 0, 1]` and `kMagTiltThresholdRad = 0.524` rad (`30.02°`), so at `30.0°` bank without roll/GPS aiding, `F[att,att]` couples `P[0,0]` into `P[0,2]` and vertical magnetic dip (`45 uT`) drives positive roll feedback (`roll -> 121.45°`, `p -> 520 m`), amplifying 1-ULP libm trig differences across CRTs into metres. Meanwhile `update_mag_3axis()` updates `earth_mag[15..17]` and `body_mag_bias[18..20]` via single-entry Bierman only and lacks `H_att = [R(q)^T * B_earth]_x` (confirmed live in `cla_2026-12-29.md`: inverted board with `Mag3D: ON` drifted yaw `41.8° -> 99.4°` over 60 s with `mNIS=0.00`). | none | **ANALYZED (2026-12-29, bundled with `R-33` in `AGENT_WHITEBOARD.md` "ESKF and IMU fusion evaluation & modernization"):** add multi-column vector-`H` Bierman support and full `3×3` `H_att` for tilt-free 3-axis mag fusion, then regenerate and verify the `banked_turn_10s` glibc reference CSVs. | — |
| R-64 | Vehicle booted with Hardware 11/11 (IMU and baro not detected) after a warm reset or picotool flash, so it sent no nav packets | Hamilton, diagnosis of the 444dda3a bench failure, 2026-12-08 (earlier sighting: 2026-12-05 on `flight-121ba5b2`, seen twice after `picotool` warm reset with IMU/baro/ESKF NO-GO and cleared by a second warm reset; condensed from `AGENT_WHITEBOARD.md`). Logs `rc-wrap-2026-12-05\reboot-444dda3a\`. | probation | REMEDIATE (Rule-of-Three `probation` after `e393be2f` I2C async rewrite) | `src/drivers/i2c_master.{h,cpp}` (`e393be2f` single-owner ISR async engine + removal of unframed 9-clock regression), `src/cli/cli_hw_status.cpp` (required-HW check), `scripts/bench_sim.py` (tripwire). Prior to `e393be2f`, warm MCU reset / `picotool` flash could leave I2C slaves latched until a real `3V3` drop (`docs/FLASHING.md` hard rule 2; `docs/hardware/BENCH_SETUP.md`). | R-65 | **PROBATION started 2026-12-29 (fix landed 2026-12-15 in `e393be2f`, last recurrence 2026-12-08):** Zero vehicle warm-reset IMU/baro loss recorded since `e393be2f`. Exposure bar: `30` consecutive zero-failure vehicle warm-reset / `picotool` flash boots (`f = 0`) armed by `bench_sim` expected-HW check; revert immediately to `open` if `Hardware: 11/11` recurs. | — |
| R-69 | The station allows only one tracked command at a time; a command that never gets through blocks all new tracked commands until an operator Initialize | Hamilton, found during R-61 review (Duke), 2026-12-08. Code and book read, no boards. | open | REMEDIATE (scheduled with RCOS / GCS rework; tracked on `AGENT_WHITEBOARD.md`) | `src/station/cmd_latch.cpp`: while one tracked command is pending, the station refuses any new tracked command. `211.0-B-6 §7.2.3.3` note 4 allows up to `Transmission_Window` (<= 127) Sequence Controlled frames outstanding, but does not require multi-pending. Operator Initialize (`SE7`) always clears a wedged command and reports "not confirmed". | R-61 | Open (linked to `AGENT_WHITEBOARD.md` "RCOS / CLI polish pass" and "Upcoming GCS refresh pass"). Replace the single latch with a bounded pending list (up to window) with host tests and a bench check. | — |
| R-75 | Station Fruit Jam PA1010D I2C GPS drops to `[N/A]` after warm `picotool` reboot or flash | Bench 2026-12-13, Fruit Jam `BEC71B8EDC6AEBD1`: (1) 16:24 CST on `flight-abb18b5e` after `radio_link_bench.py --mcu-reset` (`picotool reboot -f`) -> `Stn GPS: no I2C`, `Hardware: 10/10 OK`; (2) 17:25 CST on `flight-83a47b35` after `picotool load -f` -> `station_bench_sim [FAIL] 2. Hardware Status -- GPS expected but shown [N/A]`. | open | REMEDIATE (active hardware/I2C investigation; `R-75 TEMP` passive capture active) | `src/drivers/i2c_master.{h,cpp}`, `src/drivers/gps_pa1010d.{h,cpp}`, `src/main.cpp`, `src/cli/cli_hw_status.cpp`, `src/cli/cli_radio_gps.cpp`, `test/test_i2c_master_async.cpp`, `test/test_gps_pa1010d_init_service.cpp` (`e393be2f`). Four root causes fixed in `e393be2f`: (1) DW_apb_i2c double-abort (`0x07800001 -> 0x00010000`); (2) single-owner ISR async engine (`(queued - got) < 16` FIFO cap + post-`STOP_DET` tail drain); (3) deleted `i2c_master_recover_bus()` unframed 9-clock regression, filtered probe `ADDR_NOACK` from `i2c_abrt`; (4) unified `gps_pa1010d.cpp` `GpsState` with `$PMTK010` self-heal (`rst:N`). Prior diag reports: `docs/reports/2026-12-14_goddard_r75-research-findings.md`, `docs/reports/2026-12-15_hamilton_r75-diag-bench-findings.md`. | `R-36`, `R-64` | **REOPENED 2026-12-16 (`flight-d6a59e4f`) and still recurring:** `R-75 TEMP` bench tooling (`scripts/station_bench_sim.py`, `scripts/ci/pre_push_gate.py`, `scripts/test_pre_push_gate.py` — remove all `R-75 TEMP` code once fixed; logged in `.git/rc-bench-known-issue.log`) captured two more real latches: (1) `logs/bench_fail/2026-12-21_121928_stn_22aa49b08163.txt` (`stop=1`, `attempted=0`, `i2c_abrt=0x00000001@0x10`); (2) `logs/bench_fail/2026-12-22_100616_stn_56784e006d8a.txt` (`stop=1`, `attempted=0`, `i2c_abrt=0x00000001@0x10`). Next: root-cause hardware/power-rail/I2C latch on Fruit Jam PA1010D (or verify cold-power recovery once switchable USB hub lands per `docs/hardware/BENCH_SETUP.md`). | — |
| R-76 | Station `[main] -> m` output-mode cycle resets `kMenu -> kAnsi` and cannot reach CSV or MAVLink | Item 6 walkthrough 2026-12-14, Station Fruit Jam `flight-0588efef`. | open | REMEDIATE (bundled in `AGENT_WHITEBOARD.md` "RCOS / CLI polish pass" & "Upcoming GCS refresh pass") | `src/active_objects/ao_rcos.cpp:60-69` (`AO_RCOS_cycle_output_mode`): entering `[main]` sets `g_outputMode = kMenu`, and `case StationOutputMode::kMenu:` unconditionally transitions to `kAnsi` (Pad Dashboard), so pressing `m` from `[main]` can never reach `kCsv` or `kMavlink`. | none | Open (linked to `AGENT_WHITEBOARD.md` "RCOS / CLI polish pass", coordinated with MAVLink toggle-only CDC lock decision in "Upcoming GCS refresh pass"). | — |
| R-77 | Station `[clock] -> c` (`clear T-`) only clears local pad display and does not clear Vehicle `T-` | Item 6 walkthrough 2026-12-14, Station Fruit Jam `flight-0588efef`. | open | REMEDIATE (bundled in `AGENT_WHITEBOARD.md` "RCOS / CLI polish pass") | `src/cli/cli_actions.cpp:319-322` (`ActionId::kTMinusClear`): calls `ansi_dashboard_clear_tminus()` locally without sending a clear command to Vehicle, so Vehicle continues broadcasting `kFlagsMetMission` / negative MET and the Pad continues showing `MET -HH:MM:SS`. | none | Open (linked to `AGENT_WHITEBOARD.md` "RCOS / CLI polish pass"). | — |

---

## Archived (Closed) Problem Reports

Closed PRs are archived to keep the Active table readable. Archive entry retains: ID, title, origin, file:line of fix, verification gate observed, closure commit SHA, and date.

**Phase 8 Category 1 — Gate Integrity (closed 2026-05-12):**

| ID | Title | Fix location | Verification | Commit | Date |
|----|-------|--------------|--------------|--------|------|
| P8-SPIN-B | Delete `rocketchip_fd_pp.pml` zero-byte stub | `tools/spin/rocketchip_fd_pp.pml` (was untracked) | `ls tools/spin/*.pml` shows only the 4 active models | (no commit — file was untracked; documented in P8-SPIN-A commit) | 2026-05-12 |
| P8-SPIN-A | Extend SPIN gate to all 4 active models | `tools/spin/run_stage_o_ao_spin.sh` | `SPIN_OK_26` across 4 models (26 LTL properties total); log: `logs/audit-2026-05-07/08_spin_all_4_models.log` | `86b07ca` | 2026-05-12 |
| R-10a | Fix `analyze_stack_usage.sh` parser bug | `scripts/analyze_stack_usage.sh` | Self-test PASS; real `build_stack/` reports `5 KiB` (was `0 KiB`); log: `logs/audit-2026-05-07/09_stack_usage_post_R10a.log` | `3551231` | 2026-05-12 |
| R-9a | Add `fault_force_launch_abort()` | `src/dev/fault_inject.cpp`, `CMakeLists.txt` | `enhanced_fault_injection.py --scenario launch-abort`: `SCENARIO_LAUNCH-ABORT_COMPLETE`, observed `[FD] ABORT*` | `678f82f` | 2026-05-12 |
| R-9b | Add `fault_force_radio_dropout()` + test-only RfManager setter | `src/dev/fault_inject.cpp`, `src/active_objects/ao_rf_manager.{h,cpp}`, `CMakeLists.txt` | `enhanced_fault_injection.py --scenario radio-dropout`: `SCENARIO_RADIO-DROPOUT_COMPLETE`, observed `link lost` | `1fab314` | 2026-05-12 |

**Category 1 → 2 transition gate signed 2026-05-12:** SPIN `SPIN_OK_26`, stack analyzer reports honest `5 KiB`, host ctest 788/788 PASS (gated by pre-commit hook on `1fab314`), launch-abort + radio-dropout HW scenarios observe firmware-side positive-control signals. Category 2 (R-3) ready to begin.

**Phase 8 Categories 2 + 3 + Cycle Cleanup — closed via Grok independent verification (2026-05-13):**

The 16 rows below all advanced from `verified` to `closed` via the same audit-suite-regression event: Grok's Tier 5/6/7 independent walk of the 2026-05-13 master audit cycle (merge commit `1a32103` — fresh-session, structurally-different LLM, DO-178C level-3 independence credit per `HW_GATE_DISCIPLINE.md` Rule 6). Grok's Tier 7 disposition section explicitly re-verified the 4 cycle-originated findings and confirmed the prior 2026-05-07 cycle's REMEDIATE rows by transitivity through Tier 5.6 regression-on-closed-findings.

These rows formally close in this cleanup-cycle commit (DC-2026-05-13 C4-1), per Appendix C.5 — the chronology is "Grok regression THEN bookkeeping" rather than the strict-letter "cleanup-cycle commits THEN regression" because all 16 rows were code-clean before the audit cycle started; the cleanup commit is pure bookkeeping (PROBLEM_REPORTS.md row-state advance) with zero risk of invalidating Grok's verification.

| ID | Title | Fix location | Verification | Commit | Date |
|----|-------|--------------|--------------|--------|------|
| R-1 | Bound Core 1 boot-wait loop on vehicle | `src/core1/sensor_core1.cpp` vehicle-path boot-wait | L1 commit + Grok Tier 5/6/7 PASS (1a32103); related to R-3 Category 2 root | `273a2f9` | 2026-05-13 |
| R-3 | Capture-state-then-reset hardfault handler | `src/safety/fault_protection.cpp`, `src/safety/crash_record.{h,cpp}`, `src/safety/health_monitor.cpp` | Category 2 root. Surfaced + folded in R-4 (MPU AP=0b10 + MEMFAULTENA). Grok Tier 5/6/7 PASS (1a32103) | `e4d222a` | 2026-05-13 |
| R-4 | MPU-config failure handling (AP=0b10 + MEMFAULTENA) | `src/safety/fault_protection.cpp` `mpu_setup_stack_guard()` | Folded into R-3 per surfaced-bug rule. Grok Tier 5/6/7 PASS (1a32103) | `e4d222a` (with R-3) | 2026-05-13 |
| R-6c | FP-1 template-dispatch (function-pointer deviation retired) | `src/calibration/calibration_manager.cpp`, new module `src/calibration/lm_solver.{h,cpp}`, host coverage `test/test_calibration_lm.cpp` | bench_sim 2/2 PASS, host coverage 788 → 794. FP-1 moved Active → Resolved in `ACCEPTED_STANDARDS_DEVIATIONS.md`. Grok Tier 5/6/7 PASS (1a32103) | (commits in 2026-05-13 cycle; see audit report § R-6c) | 2026-05-13 |
| R-7 | Holzmann inverted-rule exemption doc cross-reference | `standards/CODING_STANDARDS.md` ↔ `ACCEPTED_STANDARDS_DEVIATIONS.md` | Doc-only edit verified. Grok Tier 5/6/7 PASS (1a32103) | (commit in 2026-05-13 cycle) | 2026-05-13 |
| R-9c | Log-on-change emit in health_monitor.cpp | `src/safety/health_monitor.cpp` `log_secondary_transitions()` | L1 verified + Grok Tier 5.4 PASS (1a32103) | `9a47ba6` | 2026-05-13 |
| R-11 | SPIN model: flash_safe_execute protocol | new `tools/spin/rocketchip_flash_protocol.pml` | 3 LTL properties PASS (61-66 states each, 0 errors). Master gate `SPIN_OK_31`. Grok Tier 5/6/7 PASS (1a32103) | (commit in 2026-05-13 cycle) | 2026-05-13 |
| R-12 | SPIN model: cross-core boot handshake | new `tools/spin/rocketchip_boot.pml` | 2 LTL properties PASS (safety + liveness with weak fairness, errors: 0). Master gate `SPIN_OK_28` → `SPIN_OK_31`. Grok Tier 5/6/7 PASS (1a32103) | (commit in 2026-05-13 cycle) | 2026-05-13 |
| R-13 | SESSION_CHECKLIST trigger-map row for SPIN ride-along | `docs/agents/SESSION_CHECKLIST.md` | Doc-only edit verified. Master gate auto-discovers LTL properties for new claims. Grok Tier 6 PASS (1a32103) | (commit in 2026-05-13 cycle) | 2026-05-13 |
| R-15 | `i2c_bus_reset()` after CLI log-flush + erase (LL Entry 31 application) | `src/cli/rc_os_commands.cpp` `cmd_flush_log()` + `cli_do_erase_flights()` | Code edit verified; matches the ao_rcos.cpp:338 proven pattern. R-11 SPIN model verifies the corrected protocol. Grok Tier 5/6/7 PASS (1a32103) | (commit in 2026-05-13 cycle) | 2026-05-13 |
| R-16 | Systematic LL-entry freshness audit (Critical/High entries) | `docs/agents/LESSONS_LEARNED.md` Critical/High entries | 23 entries audited 2026-05-13; zero stale entries detected. Recommendation captured: milestone-close discipline. Grok Tier 4.6 PASS (1a32103) | (commit in 2026-05-13 cycle) | 2026-05-13 |
| R-17 | Cooperative pause around runtime `flash_safe_execute()` (closes LL-31 race) | new `src/safety/core1_i2c_pause.{h,cpp}`; wraps at `ao_rcos.cpp` `cal_save_to_flash()`, `rc_os_commands.cpp` `cmd_flush_log()` + `cli_do_erase_flights()` | All 4 target tiers compile clean; host ctest 794/794; SPIN_OK_31; bench_sim 2/2 PASS vehicle flight + dev tiers. R-11 SPIN model surfaced the race-class; R-17 prevents it. Grok Tier 5/6/7 PASS (1a32103) | (commit in 2026-05-13 cycle) | 2026-05-13 |
| R-18 | Clean up dead `cal_pre_hook` + function-pointer table | `src/calibration/cal_hooks.{h,cpp}`, `src/cli/rc_os.{h,cpp}`, `src/main.cpp` | All 4 target tiers compile clean; host ctest 794/794. Net delta: −31 lines. Grok Tier 5/6/7 PASS (1a32103) | (commit in 2026-05-13 cycle) | 2026-05-13 |
| R-19 | Unconditional `multicore_reset_core1()` before `multicore_launch_core1()` (post-AIRCR SIO_FIFO_IRQ wedge fix) | `src/main.cpp` `init_hardware()` (4-line addition); `docs/decisions/CORE1_PSM_RESET_BEFORE_LAUNCH.md` (new) | L1 verified: 4-tier build clean, AIRCR-driven probe test PASS, 3-power-cycle baseline + 5x rapid picotool warm-reboot all PASS. Diagnosis: AIRCR per-processor on RP2350; PSM toggles the NVIC pending. Grok Tier 5/6/7 PASS (1a32103) | (commit in 2026-05-13 cycle) | 2026-05-13 |
| R-26 (datasheet cite) | Fix RP2350 datasheet citation §1.4.3 → §14.9.1 in `health_monitor.{h,cpp}` | `src/safety/health_monitor.h:183`, `src/safety/health_monitor.cpp:463-464` (2-line comment edit) | Comment-only edit, no rebuild required. Surfaced by L2 Phase 7 exhaustive citation walk (motivated the L2-P2 exhaustive-coverage rule). Grok Tier 5/6/7 PASS (1a32103) | (commit in 2026-05-13 cycle) | 2026-05-13 |
| P8-FMEA-Pyro | Pyro intent/arm/disarm FMEA sub-check (no code fix needed) | review + log | F1–F9 multi-transition failure-mode review 2026-05-13: all mitigated by HSM run-to-completion + state ownership. HSM-level coverage already provided by `tools/spin/rocketchip_fd.pml` (8 LTL properties). R-14 SPIN unified-pyro model NOT queued — not justified given existing coverage + single-actor pyro hardware. Grok Tier 5/6/7 PASS (1a32103) | (review-only; see audit report § 8.P8-FMEA-Pyro) | 2026-05-13 |
| R-27 (ROCKETCHIP_OS) | `docs/ROCKETCHIP_OS.md` main-menu key table stale (claimed `s`/`e`/`b` as Status keys + `i` as Radio key; Stage L 2026-04-18 reassigned `b` to Beacon and moved `s`/`e`/`b`/`i` to the `q`-Debug submenu; doc never updated) | `docs/ROCKETCHIP_OS.md` Main Menu table + new Debug Sub-Menu section | Doc edit verified against firmware `print_help_menu()` at `src/cli/rc_os.cpp:94-98` (the live runtime-emitted help text is the source of truth) + `handle_main_menu()` at `src/cli/rc_os.cpp:143-191` + `dev_debug_menu_dispatch()` at `src/dev/dev_cli.cpp:92-178`. Surfaced 2026-05-13 during R-22 (warm-reboot audit) implementation when my script tried to send `b` from main menu expecting Hardware Status and got Beacon activation instead. Same drift class as R-26 (datasheet citation rot). | (this commit, DC-2026-05-13 Session 2) | 2026-05-13 |

**DC-2026-05-13 Session 1 C4-1 archive sign-off (this commit):** 16 rows advanced from `verified` to `closed`. Verification basis: Grok Tier 5/6/7 independent walk (merge `1a32103`) ran the audit-suite regression — host ctest, SPIN, bench_sim 2/2 — and confirmed every Tier 1-4 finding by transitivity (Tier 5.6 regression-on-closed-findings). End-of-session sanity check (host ctest 794/794 + bench_sim 2/2 PASS + SPIN_OK_31) on the cleanup-cycle commits confirms no bookkeeping-side regression.

**Archive sweep (closed 2026-05-15 through 2026-09-17, archived 2026-12-05):**

| ID | Title | Fix location | Verification | Commit | Date |
|----|-------|--------------|--------------|--------|------|
| R-5 | Full `<stdio.h>` removal from `src/` (replaces R-5a/b/c/d) | `src/*.cpp` → `rc_log` + `rc_snprintf` + `strbuf` + ETL; `scripts/hooks/stdio_allowlist.txt` deleted, Gate 1 unconditional | Level-3 regression: 6/6 cold-restart `bench_sim`, 863/863 host `ctest`, `SPIN_OK_31`, station RF Link TRACK 100%, vehicle preflight 9/9 GO | `e0be2e8`..`7094c5c` | 2026-05-17 |
| R-2 | GPS PMTK `snprintf` → const arrays (absorbed into R-5) | `src/drivers/gps_pa1010d.cpp`, `src/drivers/gps_uart.cpp` | Inherited from R-5 Level-3 closure | `c71090e`, `89c1571` | 2026-05-17 |
| R-10b | Stack-usage SDK coverage gap (ACCEPT) | `scripts/analyze_stack_usage.sh`; Starcom `-Wstack-usage=1024` | Self-test PASS; 22 `.su` files ≤ 1024 B (sum 5 KiB / 520 KiB SRAM); L2-P5 zero overflow evidence | (accepted) | 2026-09-17 |
| R-20 | `kCrashReasonCore1BootWait` AIRCR asymmetry on RP2350 | `src/core1/sensor_core1.cpp:520-524` → `src/safety/crash_record.cpp:46` | Level-2 T2b positive path via probe-only runbook (`kFault` instead of AIRCR). Stage 2B (2026-12-27): `core1_fault_handler()` now triggers a chip-wide reset on ground (`kIdle`) via SRAM `PSM_WDSEL + WATCHDOG_CTRL_TRIGGER` (`fault_trigger_chip_reset()`, verified on Feather A2 and Fruit Jam A4) rather than per-core `AIRCR.SYSRESETREQ`. | `ed7c569`, `8baa18a` | 2026-05-15 |
| R-21 | No automatic chip-reset on PIO watchdog timeout | `src/main.cpp:391-393`; `src/safety/fault_protection.cpp` `Q_onError()` | Level-2 fault-recovery rework confirms degrade-in-place (`kFault`), SDK WDT stays off | `ed7c569`, `8baa18a` | 2026-05-15 |
| R-22 | Add warm-reboot audit script (`G-W1`..`G-W4`) | `scripts/warm_reboot_audit.py` | T1b + T1c chip-wide warm reboot at Level-2 (2026-05-14); merged into R-25-exec | `4425f40` | 2026-05-15 |
| R-23 | Vehicle bench tier (`build/rocketchip-dev.elf`) cold-boot `INVPC` HardFault | `(bench tier retired)` | Level-2 regression after tier collapse 4→2 removed bench tier | `8859605` | 2026-05-15 |
| R-24 | Extend build parity gate to flash + verify-banner per tier | `scripts/verify_boot_parity.sh`, `scripts/_boot_parity_check.py` | Level-2 T0a boot-parity verified both roles (2026-05-14) | `b43f86a` | 2026-05-15 |
| R-25 | Evaluate deprecating bench tier | `docs/decisions/BENCH_TIER_DEPRECATION_2026-05-13.md` | Council-approved Approach A; execution row R-25-exec closed | (DC-cycle Session 3) | 2026-05-13 |
| R-25-exec | Migrate `src/dev/*` behind `g_test_mode_enabled`, delete replay, collapse 4→2 tiers | `src/cli/rc_os_debug`, `src/safety/{fault_inject,station_fault_inject}.cpp`, `src/diag/` | Level-2 T0+T1+T2a (2026-05-14), T2b positive path (`g_eskfInitialized: true→false`), grep 8/8 + 3/3 gates | `d103f09`..`b43f86a` | 2026-05-15 |
| L2-P5 | Coding standards deep walk (221 JSF AV + JPL C + project rules) | `docs/audits/l2p5_manual_walk/` (`L2P5_WALK_FINDINGS.md`, `L2P5_DISPOSITION_LOG.md`, `L2P5_GROK_CLAUDE_OVERLAY.md`) | Itinerary 121/121 complete; host `ctest` 859/859; vehicle `bench_sim` 2/2 PASS | CHANGELOG `2026-08-23-002`, `2026-08-24-002`/`003` | 2026-08-24 |
| L2-P6 | `DEV_CODE` re-audit (`src/dev/` + `ROCKETCHIP_INCLUDES_DEV_DIAGNOSTICS`) | `src/dev/` removed; zero `#ifdef ROCKETCHIP_INCLUDES_DEV_DIAGNOSTICS` in `src/` | Drift-check in `docs/audits/AUDIT_COVERAGE_QUICK_CLOSURES_2026-05-15.md` | `d103f09`..`b43f86a` | 2026-05-15 |
| L2-P7 | `VERSION_STRING` single-source-of-truth re-audit | Zero hardcoded version literals outside `include/rocketchip/version.h` | Drift-check in `docs/audits/AUDIT_COVERAGE_QUICK_CLOSURES_2026-05-15.md` | Cycle 1 (`parsed-soaring-popcorn.md`) | 2026-05-15 |
| L2-P8 | `AO_COMMANDMENTS` 9-AO × 12-commandment re-audit | `src/active_objects/*` (all 9 AOs evidenced in `AUDIT_COVERAGE_QUICK_CLOSURES_2026-05-15.md`) | Manual walk of all 9 AOs × 12 commandments | Cycle 1 (`parsed-soaring-popcorn.md`) | 2026-05-15 |
| L2-P9 | `TOOLCHAIN_VERSION` drift audit | `scripts/audit/check_toolchain_drift.py` | Scripted check clean vs pinned SDK/picotool/GCC ARM | Cycle 1 (`parsed-soaring-popcorn.md`) | 2026-05-15 |
| L2-P10 | CLA-RBM snapshot and living RBM update | `docs/audits/cla_rbm/cla_2026-08-24.md`, `docs/RBM/RUNTIME_BEHAVIOR_MAP.md`, `scripts/cla_collect.py` | Master SPIN `SPIN_OK_31` | `9d83e90`, `c599a8c` | 2026-08-24 |
| L2-P11 | Audit inventory-completeness check | `docs/audits/AUDIT_COVERAGE_INVENTORY_2026-05-13.md` | Drift-check in `AUDIT_COVERAGE_QUICK_CLOSURES_2026-05-15.md`; no new gap | Cycle 1 (`parsed-soaring-popcorn.md`) | 2026-05-15 |
| R-26 (version.h) | Stale `#ifdef ROCKETCHIP_INCLUDES_DEV_DIAGNOSTICS` in `include/rocketchip/version.h:23-29` | `include/rocketchip/version.h:23-29` | Both roles rebuild clean; host `ctest` 800/800 PASS; banner `flight-78d49ae`, `Hardware: 14/14 OK` | Cycle 1 (`78d49ae`) | 2026-05-15 |
| R-27 (RfManager) | RfManager Commandment XII inline-logging observation (ACCEPT) | `src/active_objects/ao_rf_manager.cpp` (accessor + `SIG_RADIO_STATUS`) | Citation audit closed row with no inline-log change | CHANGELOG `2026-09-07-001` | 2026-09-07 |
| R-28 | Host-side IVP-131 verification — phase-window FD replay test | `test/test_flight_director_replay.cpp` (~570 LOC, 7 profiles/invariants) | 7/7 IVP-131 tests + 879/879 host `ctest` PASS | (2026-05-21/22 replay commit) | 2026-05-22 |
| R-29 | `rc_log` idle-drain limitation under sustained CLI output (ACCEPT / NO REPRO) | `src/log/rc_log.cpp` `rc_log_drain_to_cdc()`, `Testing/rc_log_drain_measure.py` | Phase A vs B 60 s stress: `imu_reads/sec` 1024.8→1051.5, `errs=0` | (2026-05-22 bench commit) | 2026-05-22 |
| R-30 | `USER_GUIDE.md` CLI key table stale vs live help | `docs/USER_GUIDE.md`, SSOT `src/cli/cli_menus.h` | Tables synced with `cli_menus.h`; `scripts/cli_test.py` clean | (2026-09-17 sweep) | 2026-09-17 |
| R-31 | Fruit Jam station GPS not connected (`g`/`d`) vs dashboard vehicle telemetry | Station `cmd_station_gps`, Fruit Jam PA1010D | Hardware GPS landed; 3D/6 sats verified on Fruit Jam (`2026-08-31`) | CHANGELOG 2026-08-31 | 2026-09-17 |
| R-32 | 10 Hz nav delivers ~5 Hz GCS RX despite low airtime | `ao_telemetry` nav seed + sparse station PLCW (every 4th CRC-ok RX) | Product boot 250/10 expedited + sparse PLCW; ~9.8 Hz desk RX | CHANGELOG `2026-09-04-002` | 2026-09-04 |

---


**Pre-FSK Item 3 Close-Out — closed via Rule 6 Level-2 audit-suite regression (2026-12-09):**

26 PRs below (`R-35`..`R-74`) closed after the Step 5b Rule 6 Level-2 regression (`Starcom 3/3`, host `ctest 1513/1513`, `radio_link_bench.py --self-check 231/231`, extended 2-board `radio_link_bench 37/37 PASS` on `flight-389dbdbc` + push-gate `12/12 PASS` on `flight-d5366356`).

| ID | Title | Fix location | Verification | Commit | Date |
|----|-------|--------------|--------------|--------|------|
| R-35 | RFM95 driver writes LoRa config registers while in RX | `src/drivers/rfm95w.cpp`, `src/active_objects/ao_radio.cpp` | Verified at audit regression: `test_rfm95w_config_standby`, host `1513/1513`, `radio_link_bench 37/37` (`flight-389dbdbc`) + `12/12` (`flight-d5366356`) | `4780ecbb`, `8006d055` | 2026-12-09 |
| R-37 | COMM_CHANGE preset hop does not complete on the desk | `src/active_objects/{ao_radio,ao_telemetry}.cpp`, `src/starcom_adapt/byte_pump.cpp`, `starcom/src/ccsds/mac.cpp` | Verified at audit regression: `test_starcom_comm_change`, host `1513/1513`, `radio_link_bench 37/37` (`flight-389dbdbc`, 20/20 sweep) + `12/12` (`flight-d5366356`) | `4780ecbb`, `e7c49ed7` | 2026-12-09 |
| R-38 | Proximity-1 directives go on air without variable-length SPDU header | `starcom/src/ccsds/mac.cpp`, `src/starcom_adapt/byte_pump.cpp` | Verified at audit regression: Starcom `3/3`, `SequencedCommandsFourAndLaterDelivered`, sequenced DISARMs `[1,2,3]->4` in `37/37` (`flight-389dbdbc`) | `86ab084c` | 2026-12-09 |
| R-40 | MAC lead-in sizing for peer TX-to-RX turnaround | `src/starcom_adapt/byte_pump.{h,cpp}` | Verified at audit regression: `test_starcom_hop_turnaround`, host `1513/1513`, `37/37` (`flight-389dbdbc`) + `12/12` (`flight-d5366356`) | `a27273fd` | 2026-12-09 |
| R-44 | ValidHeader write to `RegIrqFlags` clears `RxDone` on short 500 kHz frames | `src/drivers/rfm95w.cpp` `rfm95w_read_modem_sample`, `test/test_rfm95w_top_edge.cpp` | Verified at audit regression: `ValidHeaderWithRxDoneNotCleared`, `1513/1513`, 500 kHz hops in `37/37` (`flight-389dbdbc`) + `12/12` (`flight-d5366356`) | `96ea9a1e` | 2026-12-09 |
| R-45 | Radio AO gates apply 211.1-B-4 Table 3-2/3-3 only in MODE active | `src/active_objects/ao_radio_qstate.h`, `ao_radio.cpp`, `ao_telemetry.cpp` | Verified at audit regression: `test_ao_radio_states`, `1513/1513`, `--relay-bench`, `37/37` (`flight-389dbdbc`) + `12/12` (`flight-d5366356`) | `eb6d5b7e` | 2026-12-09 |
| R-46 | Vehicle freshness check in `radio_link_bench.py` fails on flat pair | `scripts/radio_link_bench.py` `_vehicle_rx_age` | Verified at audit regression: `--self-check 231/231 PASS`, `37/37` (`flight-389dbdbc`) + `12/12` (`flight-d5366356`) | `fad49305`, `d5366356` | 2026-12-09 |
| R-48 | Hail_Lifetime keeps running after a hail succeeds | `starcom/src/ccsds/mac.cpp` `c9(i)` (`E3`/`E9`/`E30`/`E37`) | Verified at audit regression: `test_hail_ok_stops_hail_lifetime`, Starcom `3/3`, `37/37` (`flight-389dbdbc`) | `747db984` | 2026-12-09 |
| R-50 | `NEED_STATUS_REPORT` never cleared so MAC prefers PLCW over data | `starcom/src/ccsds/copp.cpp`, `starcom/src/ccsds/mac.cpp` | Verified at audit regression: `test_copp_plcw_clears_both_flags`, `plcw floor` + `pad rate 9.860/s` in `37/37` (`flight-389dbdbc`) | `0b75324d`, `8621c4bb` | 2026-12-09 |
| R-54 | E36 never sends `CARRIER ONLY RECEIVED` Annex D #11 notification | `starcom/src/ccsds/mac.cpp:563`, `starcom/tests/unit/test_mac.cpp:2827` | Verified at audit regression: Starcom `3/3 PASS` (`carrier_only_heard` on `E36`) | `747db984` | 2026-12-09 |
| R-55 | `No_Frames_Pending` is assumed, not detected (`E65 A` and `E66`) | `starcom/src/ccsds/mac.cpp`, `src/starcom_adapt/byte_pump.cpp` `pump_check_no_frames_pending` | Verified at audit regression: `StarcomBytePump.R55NoFramesPendingWaitsForTxBusyAndOwedPlcw`, `1513/1513`, `37/37` (`flight-389dbdbc`) | `e7c49ed7` | 2026-12-09 |
| R-56 | `E65 B`: chart takes `E53`/`E55`, core still queues `COMM_CHANGE` | `starcom/src/ccsds/mac.cpp`, `src/starcom_adapt/prox/prox_comm.cpp` (`MacChartEffects`) | Verified at audit regression: `StarcomProxRows.Pc1S50GuardOrder`, `1513/1513` | `9d8db0f0`, `e7c49ed7` | 2026-12-09 |
| R-57 | `E69` own-press drop when remote `COMM_CHANGE` arrives with local press | `src/starcom_adapt/byte_pump.cpp` | Verified at audit regression: `StarcomBytePump.R57RemoteCommChangeRunsE69EvenWithLocalPress`, `1513/1513`, `37/37` (`flight-389dbdbc`) | `e7c49ed7` | 2026-12-09 |
| R-58 | `CARRIER_LOSS_TIMER` arms only on falling edge, not state conditions | `starcom/src/ccsds/mac.cpp` `updateCarrierLossTimer` (`§6.3.1.3.2-3`) | Verified at audit regression: Starcom `3/3`, `test_half_e85_*`, `37/37` (`flight-389dbdbc`) + `12/12` (`flight-d5366356`) | `2b1e8b44` | 2026-12-09 |
| R-60 | Sweep check skipped post-hop DISARM and raced on stale ACK row | `scripts/radio_link_bench.py` (`wait_relink`, `disarm_ack_seq`) | Verified at audit regression: `--self-check 231/231 PASS`, `20/20` sweep in `37/37` (`flight-389dbdbc`) | `(R-60)` | 2026-12-09 |
| R-61 | Station drops pending command before vehicle ACK; Try counter static | `src/station/cmd_latch.{h,cpp}`, `src/active_objects/ao_telemetry.cpp`, `copp.cpp` | Verified at audit regression: `test_cmd_latch` + `1513/1513`, DISARM `[1,2,3]->4` in `37/37` (`flight-389dbdbc`) | `5f063d8f`..`82589db8` | 2026-12-09 |
| R-62 | `coppReset` wipes `CoppEndpoint` MIB (`synch_timeout`, `window`) | `starcom/src/ccsds/copp.cpp` `coppInitialize` | Verified at audit regression: Starcom `3/3`, `reboot-one-end-station` in `37/37` (`flight-389dbdbc`) | `90d227ff`, `0b75324d` | 2026-12-09 |
| R-63 | USLP mode also lost on COP-P reset | `starcom/src/ccsds/copp.cpp` | Verified at audit regression: `test_copp_reset_uslp_session_startup`, Starcom `3/3 PASS` | `0b75324d` | 2026-12-09 |
| R-65 | Radio bench read stale station `Pkts` count and ignored short `Hardware` | `scripts/radio_link_bench.py` (`last_pkts`, banner hardware check) | Verified at audit regression: `--self-check 231/231 PASS`, `37/37` (`flight-389dbdbc`) | `fcf9cf88` | 2026-12-09 |
| R-67 | `--reboot-ends both` rejected by `scripts/radio_link_bench.py` | `scripts/radio_link_bench.py` `parse_reboot_ends` | Verified at audit regression: `--checks ... --reboot-ends both` `37/37 PASS` (`flight-389dbdbc`) | `90d227ff` | 2026-12-09 |
| R-68 | Station side effects run on PLCW instead of vehicle ACK SDU | `src/active_objects/ao_telemetry.cpp`, `src/station/cmd_latch.h` (`ExecAckLatch`, `J27`) | Verified at audit regression: `1513/1513`, `20/20` sweep + DISARM in `37/37` (`flight-389dbdbc`) | `b8c6eea3` | 2026-12-09 |
| R-70 | `AO_Telemetry` shares one static `RadioTxEvt` across all posted frames | `src/active_objects/ao_telemetry_tx.h`, `ao_radio_tx_hold.h` | Verified at audit regression: `test_ao_telemetry_tx`, `1513/1513`, zero drops in `37/37` (`flight-389dbdbc`) + `12/12` (`flight-d5366356`) | `08ff2f45`, `2fb29f15` | 2026-12-09 |
| R-71 | `transit-250/10` fails when one lost `COMM_CHANGE` echo ends the hop | Removed `COMM_CHANGE echo` via split RX/TX (`Step 1b` + `Step 2a`) | Verified at audit regression: all hops in `37/37` (`flight-389dbdbc`) + `12/12` (`flight-d5366356`) | `e7c49ed7`, `8006d055` | 2026-12-09 |
| R-72 | Push-gate `peek_banner` intermittently returns empty banner | `scripts/_rc_test_common.py` `peek_banner` (`test__rc_test_common.py`) | Verified at audit regression: `scripts_rc_test_common` + zero empty-banner blocks across Steps 1-5b | `fad49305` | 2026-12-09 |
| R-73 | `R-44` follow-ups (post-E48 poll, 10 ms hold `C4`, self-TX flag discard) | `src/active_objects/ao_radio.cpp`, `src/starcom_adapt/byte_pump.cpp` (`C4`/`J17` accepted) | Verified at audit regression: `test_starcom_top_edge_signals`, `test_ao_radio_states`, `37/37` (`flight-389dbdbc`) | `bf1be5b2`, `eb6d5b7e` | 2026-12-09 |
| R-74 | `R-37` follow-ups (caller-RX-first retune / `W7`, lost echo, initial CRC spike) | `src/active_objects/ao_telemetry.cpp`, `src/starcom_adapt/byte_pump.cpp`, `mac.cpp` | Verified at audit regression: `test_starcom_comm_change`, `37/37` (`flight-389dbdbc`, CRC <= 3 on sweep) + `12/12` (`flight-d5366356`) | `e7c49ed7`, `8006d055` | 2026-12-09 |

---

**2026-12-29 PR Triage & Post-Logging Archive (closed 2026-12-13 through 2026-12-29):**

| ID | Title | Fix location | Verification | Commit | Date |
|----|-------|--------------|--------------|--------|------|
| R-34 | Fruit Jam station freezes ~10 min after power-up with live RF (closed: superseded / non-reproducible) | `sx1276` + `STARS` `AO_Radio` + `e393be2f` async `i2c_master` rewrites replaced the legacy 2026-10-19 radio/I2C stack | Zero recurrences in >2 months across B3 10-min FEI soak, 3x300 s LoRa, 300 s FSK, 60-min R-75 diag, and 107-min live `COM5`+`COM7` desk run (`cla_2026-12-29.md`); reopen with SWD halt before power cycle if a freeze recurs | (superseded) | 2026-12-29 |
| R-36 | Boot banner prints `Hardware: 11/11 OK` while Feather IMU/baro are absent | `scripts/generate_board_expected_hw.py`, `include/rocketchip/board_expected_hw_gen.h`, `sensor_check_policy.h` | `test_sensor_check_policy 3/3`, `scripts_board_expected_hw`, host `1514/1514`, 2-board gate (`flight-d580f6b2`, key `8e32398c9042`); underlying warm-reset latch stays in `R-64`/`R-75` | `31e0d4c1` | 2026-12-14 |
| R-47 | COP-P receiver acknowledges frames it then drops (`DLL-140`/`X98`, `DLL-168`/`X56`) | `starcom/src/ccsds/copp.cpp` (`CoppRxSink`, `CoppMib::max_packet_size`) | `test_r47_direct_rx_sink_no_drops_and_full_v3_max`, host `ctest`, 2-board bench (`6a670582`, `72ee022e`) | `63d19714` | 2026-12-13 |
| R-49 | Full duplex never builds `COMM_CHANGE` or `RNMD` directives (`DLL-100`/`X40`) | `starcom/src/ccsds/mac.cpp` (`E14`/`E15`/`E17`/`E21`/`E24`/`S40`) | `test_r49_*`, Starcom MinGW `3/3`, host `1508/1508`, 2-board gate (`flight-ae5edb7f`, key `fa3c4804ae3d`) | `a88db8f1` | 2026-12-14 |
| R-51 | FOP-P `SE2` in `S2` also runs `S1` Store actions (`DLL-133`/`X47`, `DLL-125`/`X45`) | `starcom/src/ccsds/copp.cpp` (`fopPOnPlcw`) | `test_r51_fop_p_s2_se2_no_s1_store_and_resync_response`, host `1508/1508`, 2-board gate (`flight-92edbd35`) | `2900fafa` | 2026-12-14 |
| R-52 | Expedited PLCWs and MAC P-frames sent with FSN 0 (`DLL-12`/`X101`) | `starcom/src/ccsds/copp.cpp`, `frame_sublayer.cpp` (shared monotonic `VE(S)`) | `test_r52_*`, host `ctest`, 2-board bench (`6a670582`, `72ee022e`) | `63d19714` | 2026-12-13 |
| R-53 | FOP-P missing `SE5`, `SE6`, `SE8` requests (`DLL-133`/`X47`) | `starcom/include/starcom/ccsds/copp.h`, `starcom/src/ccsds/copp.cpp` | `test_r53_fop_p_se5_se6_se7_se8_requests`, host `1508/1508`, 2-board gate (`flight-92edbd35`) | `2900fafa` | 2026-12-14 |
| R-66 | `flash_elf_halt_write.py` flashed wrong board (`probe` config field mismatch) | Removed `probe` field; USB `picotool` per serial in `scripts/ci/board_config.py` | 2-board USB `picotool` push-gate runs (`flight-92edbd35` onward) | `e95a86b2` | 2026-12-14 |
| R-78 | Fruit Jam `ESP_CS` (`GPIO 46`) reset pull-down contends on `SPI1 MISO` (`GPIO 28`) | `include/rocketchip/board_fruit_jam.h` (`board_release_peripheral_reset()`), `test/test_board_fruit_jam_esp_cs.cpp` | `test_board_fruit_jam_esp_cs`, station gate `4/4` (`flight-b0d3d26a`, key `b47c4288cb0e`), plus FSK (`2026-12-17`), Logging (`2026-12-25`), Post-Logging (`2026-12-28`), and `73096c6a` `14/14` regressions | `0cef2b33` | 2026-12-29 |

---

## Relationship to other docs

- `standards/AUDIT_GUIDANCE.md` Appendix C — defines the order in which PRs are processed during an audit-driven remediation cycle.
- `standards/HW_GATE_DISCIPLINE.md` — defines what a PR's "verified" state requires (positive-control signal, regression-suite credit).
- `docs/agents/SESSION_CHECKLIST.md` Per-Commit — change impact analysis runs against this file's `Files / mechanism` and `Depends on` columns when a change is in flight.
- `standards/ACCEPTED_STANDARDS_DEVIATIONS.md` — receives PRs that the user explicitly accepts as permanent deviations.
- `AGENT_WHITEBOARD.md` — receives short-lived irregular flags; if a flag becomes a tracked defect, migrate it to this file.

---

*Update only when a PR's state changes or a new PR is recorded. State-of-system protected per `docs/agents/SESSION_CHECKLIST.md` trigger map.*
