# Safety-Critical File List

**Status:** PRELIMINARY, to be approved by Nathan (2026-12-01). The list is under test until the pre-FSK plan item 3 pushes are done and Nathan marks it active. Until then, use it for push isolation only, not as an approved classification.
**Authored:** 2026-12-01.
**Classification test:** NASA-STD-8739.8B section 4.2 (quoted below). Software control categories: MIL-STD-882E Table IV.
**Used by:** `scripts/ci/firmware_paths.txt`, sections `[isolate:safety-critical]` and `[not-safety-critical]` (the build-failing check in `scripts/ci/check_elf_paths.py` needs every compiled file in exactly one). A commit that touches a file on this list goes in a push with no other firmware commit (`docs/agents/SESSION_CHECKLIST.md` item 6b). Keep the two lists in step.
**Related rules:** `standards/CODING_STANDARDS.md` (standards list), `standards/HW_GATE_DISCIPLINE.md`, `standards/GIT_WORKFLOW.md`.

---

## Summary

- The list is classified by what the code does, not by folder. The files are in 7 ranked tiers.
- Each row cites a line of code as the reason. Each path was checked against the repo tree on 2026-12-01. New and contested lines were read on 2026-12-01.
- 238 entries are on the list: 231 in Tiers 1-7 and 7 in the two "listed until" tables below. By tier: Tier 1 74, Tier 2 62, Tier 3 49, Tier 4 17, Tier 5 5, Tier 6 14, Tier 7 10. Also listed: 6 DEV_MODE inject files (until a link-time check exists) and `src/cli/cli_menus.h` (until the debug-menu move). `lib/lwgps`, `lib/mavlink`, `profiles/` and `EXTERNAL/etl-20.47.1/` are one entry each. `firmware_paths.txt` has 238 entries in `[isolate:safety-critical]`: the 234 exact files plus those four. 104 compiled files are in `[not-safety-critical]` (table at the end). Added 2026-12-02: 66 entries. These follow the list's own rules and need no review from Nathan.
- MIL-STD-882E control category over the 230 rows in Tiers 1-7: 154 are 1 Autonomous and 76 are 2 Semi-Autonomous. The 7 rows in the two "listed until" tables are not counted here.
- A file is out only when it fails the NASA section 4.2 test, and each out group says why. An 882E control category alone never puts a file out: Table V gives category 4 an SwCI of 3 or 4, and only category 5 gets SwCI 5. Mission-critical logging that cannot stall the tick is out.
- Push-alone scope (A12, PROPOSED, not built): narrow `[isolate:safety-critical]` push-alone to an SwCI 1 core. SwCI needs the severities above, so an interim core would be Tier 1, Tier 2 ARM and pyro files, and the DEV_MODE inject files; Tiers 3-7 would still get the bench and review. `pre_push_gate.py` today isolates every file in the class.
- Four host gate scripts are listed only as process and assurance files. They are not NASA section 4.2 flight code, and they are not in `[isolate:safety-critical]`.
- A script that reads the include and link graph (`scripts/audit/scf_graph.py`, built 2026-12-02) is meant to replace this hand list as the baseline. It is a report that no hook runs. It flags a compiled file that is in neither section or in both, and a listed entry that no build uses.

## Classification test

The test is NASA-STD-8739.8B §4.2, Software Assurance and Software Safety, approved 2022-09-08, [PDF](https://standards.nasa.gov/sites/default/files/standards/NASA/B/0/NASA-STD-87398-Revision-B.pdf). The same words also appear in §3.2 under "Safety-Critical Software" (page 16 of 70). The requirement text on page 20 of 70 is:

> 4.2 Safety-Critical Software Determination
>
> Software is classified as safety-critical if the software is determined by and traceable to a hazard analysis. Software is classified as safety-critical if it meets at least one of the following criteria:
>
> a. Causes or contributes to a system hazardous condition/event,
>
> b. Controls functions identified in a system hazard,
>
> c. Provides mitigation for a system hazardous condition/event,
>
> d. Mitigates damage if a hazardous condition/event occurs,
>
> e. Detects, reports, and takes corrective action if the system reaches a potentially hazardous state.
>
> Note: See Appendix A for guidelines associated with addressing software in hazard definitions. See Table 1, 3.7.1, SWE-205 for more details. Consideration for other independent means of protection (software, hardware, barriers, or administrative) should be a part of the system hazard definition process.

This document has only a preliminary hazard list. A formal hazard analysis does not exist yet. Every file on the safety list must point to a named hazard below.

**Mission critical** (NASA-STD-8739.8B §3.2, page 14 of 70):

> Mission Critical. [1] Item or function that must retain its operational capability to assure no mission failure (i.e., for mission success). [2] An item or function, the failure of which may result in the inability to retain operational capability for mission continuation if corrective action is not successfully performed. (Source NASA-STD-8729.1)

Mission-critical code that is not safety-critical is not on the safety list, except where its timing can stall the flight tick (H5). That exception stays in Tier 4.

**MIL-STD-882E w/CHANGE 1, Table IV, Software control categories** (printed page 16 of the 2025-07-14 ASSIST copy, [PDF](https://www.cto.mil/wp-content/uploads/2025/07/MIL-STD-882E-w_CHANGE-1.pdf)). Short names used in the tables:

1. **Autonomous (AT).** Software exercises autonomous control authority over potentially safety-significant hardware without predetermined safe detection and intervention by a control entity.
2. **Semi-Autonomous (SAT).** Software exercises control authority, but there is time for predetermined safe detection and intervention by independent safety mechanisms; or it displays safety-significant information that needs immediate operator action.
3. **Redundant Fault Tolerant (RFT).** Software issues commands over safety-significant hardware that require a control entity to complete the command, and the system has redundant, independent fault-tolerant mechanisms for each hazardous condition.
4. **Influential.** Software generates information of a safety-related nature used to make decisions by the operator, but does not require operator action to avoid a mishap.
5. **No Safety Impact (NSI).** Software does not possess command or control authority over safety-significant hardware and does not provide safety-significant information.

Each entry has a tag (`safety-critical` or `mission-critical`) and one of these five categories.

## Preliminary hazard list

PRELIMINARY. Not a formal hazard analysis. Keep this list short.

Severity (Inference, eval B1; updated 2026-12-27 Phase 1 passive Estes default): under Decision A1 ("treat safety code as written"), live stand-in pyro actuation (`kFirePyro`, `fd_effect_log_pyro`, `SIG_PYRO_FIRED`, `board_feather_rp2350.h` `kPyroAvailable=true`) was retired from compiled firmware, `pio_backup_timer` and `pyro_edge_logger` are compiled out by default (`ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER=OFF`, verified by `check_field_elf_symbols.py`), and the default profile is passive Estes (`profiles/passive.cfg`, `HAS_PYRO 0`). On passive motor-eject builds with zero compiled pyro actuation, **H1/H2 are N/A (inactive — reserved for future HPR pyro hardware)** and **H3 is re-scoped from Catastrophic pyro-ARM to Marginal/Mission-Critical (armed logging/telemetry state integrity)** pending owner formal severity sign-off. The existing Tier 1–7 isolation list stays intact to preserve uniform rigor across the single RP2350 memory domain.

| ID | Hazard | Severity (PROPOSED; Nathan approves) |
|---|---|---|
| H1 | Early deploy or pyro fire (chute or charge fires at the wrong time) | **N/A on passive Estes builds** (no live pyro code compiled; Catastrophic when HPR pyro HW is re-introduced) |
| H2 | No deploy (chute or charge does not fire when it should) | **N/A on passive Estes builds** (motor-eject only; Catastrophic when HPR pyro HW is re-introduced) |
| H3 | ARM state not guaranteed true: inadvertent ARM, or an ARM indication that does not match the real state | **Re-scoped on passive Estes builds** (no live pyro output; Catastrophic when HPR pyro HW is re-introduced) |
| H4 | Command accepted in the wrong state, or accepted twice (duplicate) | to assign |
| H5 | Flight-loop tick overrun or stall | to assign |
| H6 | Unwanted DISARM or flight termination (abort) while armed or in flight | to assign |
| H7 | Lost-link failsafe acts wrongly, or does not act (radio forced to search, or left in a bad state) | to assign |

## Decisions (Nathan and the project team, 2026-12-01)

- Calibration (`src/calibration/*` apply path) is in Tier 1. The flash writer stays in Tier 4.
- WMM tables are in Tier 1. `eskf.cpp` `update_mag_3axis` at line 951 uses the Earth field.
- GPS drivers and the nav path into the ESKF are in Tier 1. GPS is fused (`update_gps_position` at `eskf.cpp:1272`, `update_gps_velocity` at `eskf.cpp:1334`). `nav_sdu` (downlink telemetry pack) is not that path and stays out. `gps_pa1010d_legacy.*` (along with the other unused `*_legacy` drivers) were removed in Step 4.8a.
- `ao_health_monitor.*` is in Tier 2 (`test_mode_evaluate` at line 93). `health_monitor.cpp:636` sets `go_nogo_ready`.
- Lost-link failsafe is in Tier 6. See the line correction below: `rf_deadman_fired` is not the flight caller. Hail, PLCW, link quality and telemetry framing stay out because they carry or display link information and do not command, arm, deploy or abort (they are still graded, SwCI 3 or 4 under 882E Table V, and not dismissed). The uplink receive path that delivers a command to ARM (`byte_pump`, `pltu`, `crc`, `v3`, `space_packet`) moved into Tier 2 on 2026-12-02, reversing the 2026-12-01 decision that put it out. The FARM-P accept check, which is in Tier 2 (commands use Sequence Controlled service).
- Other logging is mission-critical and not on the safety list, except the flash writer and page-writer timing, which stay in Tier 4 (H5).
- All `lib/qep` QP files are in Tier 3. There is no repo linker script; that row is removed.
- `src/safety/qp_module_id.h` is in Tier 5 (runs in the fault handler).
- `src/safety/station_phy_scan.h` is out (station-only PHY scan).
- `rc_os_debug` ESKF readout is out. Entire `[debug]` (`q`) submenu moved behind `ROCKETCHIP_DEV_MODE` in `c8d60583` (`2026-12-14`, Safety PR 2).

## RESOLVED BUG: ARM bypass & missing `cmd_seq` duplicate guard (fixed 2026-12-14, `53fff8be`)

Fixed in Post-Item-4 Safety PR 1 (`C-M4`, `53fff8be`):

- **Validated radio command dispatch (`src/telemetry/vehicle_cmd_dispatch.{h,cpp}`, `src/active_objects/ao_telemetry.cpp`):** Replaced `dispatch_fd_signal` (`AO_FlightDirector_dispatch_signal`) with `process_fd_command` + `notify_prearm_fail` calling `AO_FlightDirector_process_command()`. Radio `ARM`, `DISARM`, and `ABORT` now run `command_handler_validate()`, `eskf_runner_end_mahony_startup()`, `kAbortTriggered`, and `AO_Notify_post_prearm_fail()`, returning honest `CmdAckResult::kAccepted` or `kDenied`.
- **Application-level duplicate guard (`src/telemetry/vehicle_cmd_dispatch.cpp`):** `vehicle_handle_cmd_sdu()` caches `last_cmd_raw` and its outcome (`last_ack_result`, `last_reject_reason`, `last_tminus_echo`), so a COP-P resync redelivery of the exact command SDU logs `[CMD] dup seq=... (re-ACK)` and re-stages the cached ACK without re-executing, while a changed payload at the same `seq` (such as post-station-reboot `DISARM`/`ABORT`) still executes.
- **Vehicle USB MAVLink validation & ACK (`src/station/usb_gcs_bridge.{h,cpp}`, `src/station/gcs_mavlink.{h,cpp}`, `src/active_objects/ao_telemetry.cpp`):** Exposed `gcs_mavlink_emit_command_ack()`, intercepted vehicle USB `MAV_CMD_COMPONENT_ARM_DISARM` / `MAV_CMD_DO_FLIGHTTERMINATION` before `gcs_mavlink_handle_usb_frame()`, enforced `!ROCKETCHIP_DEV_MODE` `usb_arm_inhibit`, routed commands through `AO_FlightDirector_process_command()`, and replied `MAV_RESULT_ACCEPTED` / `MAV_RESULT_DENIED` instead of `MAV_RESULT_UNSUPPORTED`.

## MITIGATED / WIP-GATED BUG: PIO backup deploy timer (`docs/PROBLEM_REPORTS.md` R-39; Phase 1A audit 2026-12-27)

Mitigated for all default and field builds (`d28bc09f`, `9026e75a`, and Phase 1B `2026-12-27`): `ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER` defaults `OFF` (requires `ROCKETCHIP_DEV_MODE=ON`), both `pio_backup_timer.cpp` and `pyro_edge_logger.cpp` are omitted from default and field ELFs (guarded by `scripts/audit/check_field_elf_symbols.py`), all boards set `kPyroAvailable = false`, and the default profile is passive Estes (`profiles/passive.cfg`, `HAS_PYRO 0`). Phase 1A deeper evaluation (`2026-12-27`) confirmed `CW-X5-06` (`gpio_set_dir(pin, GPIO_OUT)`) is already fixed in `pio_backup_timer.cpp:117-148`, and documented 4 open defects in `R-39` (ARM vs. launch trigger + auto-DISARM/timeout cancel parity; `5.2 ms` pulse math bug in `backup_timer.pio:41-50` + dead `mov x, osr`; `gpio_get(pin)` fire-detection miss + shared `irq 1` `CW-X5-07`; no physical pyro pins on current Feather) that must be fixed and bench-verified before ever re-enabling on future HPR pyro hardware.

## Known limit: one memory domain

Every compiled translation unit runs in one memory domain on the RP2350. The tiers above reduce temporal interference only through the per-handler time budgets (H5). They do not partition memory. NASA-GB-8719.13 §2.1.6 is the source of the rule that, without partitioning, all of the software must be treated as safety-critical because of contamination from non-critical code. NASA-STD-8739.8B Table 1, SWE-134 row, task 4 (partitioning) is the second free source. MIL-STD-882E w/Change 1 is support only here: Task 208.1 ("allocate and partition SCFs and SRFs in the software design architecture") and Appendix B.2.2.5a ("functional partitioning (modules), physical partitioning (processors)"). An SCF is a safety-critical function and an SRF is a safety-related function. 882E has no rule that unpartitioned software inherits the highest criticality. That rule stays sourced to NASA-GB-8719.13 §2.1.6 and FAA AC 450.141-1A §6.1.1 and footnote 2. So the `[not-safety-critical]` section is a classification, not isolation, and a pointer or buffer bug in any file can corrupt Flight Director or ESKF RAM. Keep the coding standards, `-Werror` and static analysis uniform over all compiled files. The RP2350 partitioning evaluation is a HIGH PRIORITY row in `AGENT_WHITEBOARD.md` (eval A14).

## Station-side COP-P service for command SDUs

**Answer: Sequence Controlled, not Expedited.**

The station command send path is `AO_Telemetry_send_tracked_command` in `src/active_objects/ao_telemetry.cpp:1571`. Station CLI and pad code call it (`src/cli/rc_os.cpp:340`, `src/cli/cli_actions.cpp:224`, `src/cli/rc_os_commands.cpp`, `src/active_objects/ao_rcos.cpp:291`). After packing with `pump_pack_cmd_packet`, it submits with:

`ao_telemetry.cpp:1591–1592`: `pump_submit_sdu(g_pump, span, false);`

`false` means not expedited. That function is `src/starcom_adapt/byte_pump.cpp:765–767`, which calls `coppSubmitSdu(p.copp, packet, expedited)`. The comment at `ao_telemetry.cpp:1578` is "211.0 7.2.3 SE1: resend the Sent-queue; do not mint a new N(S)," which is the Sequence Controlled / FOP-P path.

By contrast, ACK SDUs submit with `true` (expedited) at `ao_telemetry.cpp:622–623`, and nav SDUs submit with `true` at 726–727.

`byte_pump.cpp:141` (`hdr.qos_expedited = true`) is **not** the command-SDU service. It is inside `wrap_mac_p_frame` (line 136), which builds a MAC P-frame.

Because uplink commands use Sequence Controlled service, the FARM-P accept check is in Tier 2: `farmPOnFrame` in `starcom/src/ccsds/copp.cpp:99` (RE4 accept, RE5 gap discard, RE6 already-received discard). The vehicle apply sites are `copp.cpp:575–578` (V3) and `copp.cpp:545–548` (USLP).

## Line corrections (cited lines that were wrong or imprecise)

1. `flight_director.cpp:373` is a comment. The SIG_ARM transition is at 392–393.
2. `byte_pump.cpp:141` is MAC P-frame QoS, not the command SDU service. The command submit flag is `ao_telemetry.cpp:1591–1592` (`false` = Sequence Controlled).
3. `rf_deadman_fired` at `rf_link_health.h:202` has no firmware caller. The only uses are in `test/test_rf_link_health.cpp`. The lost-link action on the 10 Hz tick is `rf_next_state` plus `transition_to_acq` in `ao_rf_manager.cpp` `handle_tick` (217–251), using the forced-ACQ rules in `rf_link_health.h:148`.
4. `radio_link_bench.py:713` is a prompt-check error string ("vehicle is not at the [main] prompt; will not send q or o"), not the DEV_MODE note. The DEV_MODE sentence is at line 752. `CMakePresets.json` does not set `ROCKETCHIP_DEV_MODE`. `CMakeLists.txt:14–16` defaults the option to **ON**, so gate presets inherit DEV_MODE unless they pass OFF. Field images must pass `-DROCKETCHIP_DEV_MODE=OFF`.
5. The q-menu item labeled "flash stall" (`w`, `kDebugFlashStall`) is a read-only dump (`flash_gate_dump` in `cli_actions.cpp:378–380`). It does not stall flash. The mutator is the scratch loop (`f`, `kDebugFlashScratch`), already behind `ROCKETCHIP_FLASH_STALL_SCRATCH` (CMake default OFF, `CMakeLists.txt:20–22`).

## Tier 1. Flight estimate and flight decisions

ESKF, detectors, phase machine, Core 1 sensor loop, IMU/baro/I2C drivers, calibration apply path, WMM, and GPS fusion path. Tag: safety-critical. 882E: 1 Autonomous. Hazards: H1, H2 (the estimate and the detectors drive deploy). Timing in this path also bears on H5.

| File | Why (what it does) | Hazard | Tag | 882E | Evidence |
|---|---|---|---|---|---|
| `src/fusion/eskf_core.cpp` | ESKF init, predict, reset, UD sync, and phase Q/R (split from `eskf.cpp`, Step 4.7) | H1, H2 | safety-critical | 1 | `eskf_core.cpp` `ESKF::init`, `ESKF::predict`, `ESKF::reset` |
| `src/fusion/eskf_meas.cpp` | ESKF Bierman measurement updates: baro, mag heading/3-axis, ZUPT, GPS pos/vel, origin/reset (split from `eskf.cpp`, Step 4.7) | H1, H2 | safety-critical | 1 | `eskf_meas.cpp` `ESKF::update_baro`, `update_mag_3axis`, `update_gps_position`, `update_gps_velocity` |
| `src/fusion/eskf_health.cpp` | ESKF covariance clamping, health checks, P-growth divergence guard, and inhibit controls (split from `eskf.cpp`, Step 4.7) | H1, H2 | safety-critical | 1 | `eskf_health.cpp` `ESKF::clamp_covariance`, `ESKF::healthy`, `ESKF::check_p_growth` |
| `src/fusion/eskf.h` | ESKF interface | H1, H2 | safety-critical | 1 | `src/fusion/eskf.h:28: struct ESKF {` |
| `src/fusion/eskf_codegen.cpp` | generated ESKF math used by eskf.cpp | H1, H2 | safety-critical | 1 | `src/fusion/eskf_codegen.cpp:41: void codegen_fpft(...)` |
| `src/fusion/eskf_codegen.h` | generated ESKF math interface | H1, H2 | safety-critical | 1 | `src/fusion/eskf_codegen.h:2` |
| `src/fusion/eskf_state.h` | ESKF state layout | H1, H2 | safety-critical | 1 | `src/fusion/eskf_state.h:12` |
| `src/fusion/eskf_runner.cpp` | runs the ESKF on Core 0 from the Core 1 snapshot; calls mag and GPS updates | H1, H2 | safety-critical | 1 | `src/fusion/eskf_runner.cpp:356: g_eskf.update_mag_3axis(mag_body, g_wmmFieldNed);` ; 426 `update_gps_position`; 433 `update_gps_velocity` |
| `src/fusion/eskf_runner.h` | ESKF runner interface | H1, H2 | safety-critical | 1 | `src/fusion/eskf_runner.h:65` |
| `src/fusion/ud_factor.cpp` | UD (Bierman) covariance update used by the ESKF | H1, H2 | safety-critical | 1 | `src/fusion/ud_factor.cpp:2` |
| `src/fusion/ud_factor.h` | UD factor interface | H1, H2 | safety-critical | 1 | `src/fusion/ud_factor.h:2` |
| `src/fusion/innovation_monitor.cpp` | innovation (NIS) monitor scales filter noise | H1, H2 | safety-critical | 1 | `src/fusion/innovation_monitor.cpp:49` |
| `src/fusion/innovation_monitor.h` | interface | H1, H2 | safety-critical | 1 | `src/fusion/innovation_monitor.h:30` |
| `src/fusion/confidence_gate.cpp` | fusion confidence gate | H1, H2 | safety-critical | 1 | `src/fusion/confidence_gate.cpp:67` |
| `src/fusion/confidence_gate.h` | interface | H1, H2 | safety-critical | 1 | `src/fusion/confidence_gate.h:52` |
| `src/fusion/mahony_ahrs.cpp` | Mahony attitude used at ESKF startup (ended at ARM) | H1, H2 | safety-critical | 1 | `src/fusion/mahony_ahrs.cpp:2` |
| `src/fusion/mahony_ahrs.h` | interface | H1, H2 | safety-critical | 1 | `src/fusion/mahony_ahrs.h:2` |
| `src/fusion/phase_qr.h` | phase-dependent Q/R used by the filter | H1, H2 | safety-critical | 1 | `src/fusion/phase_qr.h:2` |
| `src/fusion/wmm_tables.cpp` | World Magnetic Model tables; supplies the Earth field for mag fusion | H1, H2 | safety-critical | 1 | `src/fusion/wmm_tables.cpp:149: Vec3 wmm_get_earth_field_ned(...)` |
| `src/fusion/wmm_tables.h` | WMM interface | H1, H2 | safety-critical | 1 | `src/fusion/wmm_tables.h:39: Vec3 wmm_get_earth_field_ned(...)` |
| `src/fusion/wmm_persist.h` | persisted WMM position used at ESKF init | H1, H2 | safety-critical | 1 | included from `eskf_runner.cpp:16`; `init_wmm_field` at 274–275 |
| `src/math/vec3.cpp` | vector math under the ESKF | H1, H2 | safety-critical | 1 | `src/math/vec3.cpp:2` |
| `src/math/vec3.h` | vector type | H1, H2 | safety-critical | 1 | `src/math/vec3.h:11` |
| `src/math/quat.cpp` | quaternion math under the ESKF | H1, H2 | safety-critical | 1 | `src/math/quat.cpp:2` |
| `src/math/quat.h` | quaternion type | H1, H2 | safety-critical | 1 | `src/math/quat.h:20` |
| `src/math/mat.h` | matrix math under the ESKF | H1, H2 | safety-critical | 1 | `src/math/mat.h:18` |
| `src/flight_director/flight_director.cpp` | flight phase state machine (detection -> phase -> actions) | H1, H2, H3, H4, H6 | safety-critical | 1 | `SIG_ARM` -> `state_armed` at 392–393 |
| `src/flight_director/flight_director.h` | interface | H1, H2, H3, H4, H6 | safety-critical | 1 | `src/flight_director/flight_director.h:72` |
| `src/flight_director/flight_state.h` | phase enum | H1, H2, H3, H4, H6 | safety-critical | 1 | `src/flight_director/flight_state.h:39` |
| `src/flight_director/guard_functions.cpp` | launch/burnout/apogee detectors | H1, H2 | safety-critical | 1 | `src/flight_director/guard_functions.cpp:10` |
| `src/flight_director/guard_functions.h` | interface | H1, H2 | safety-critical | 1 | `src/flight_director/guard_functions.h:12` |
| `src/flight_director/guard_evaluator.cpp` | detector debounce (sustain) | H1, H2 | safety-critical | 1 | `src/flight_director/guard_evaluator.cpp:86` |
| `src/flight_director/guard_evaluator.h` | interface | H1, H2 | safety-critical | 1 | `src/flight_director/guard_evaluator.h:68` |
| `src/flight_director/guard_combinator.cpp` | detector combination + safety lockouts | H1, H2 | safety-critical | 1 | `src/flight_director/guard_combinator.cpp:77` |
| `src/flight_director/guard_combinator.h` | interface | H1, H2 | safety-critical | 1 | `src/flight_director/guard_combinator.h:3` |
| `src/flight_director/action_executor.cpp` | executes phase actions (markers, deploy) | H1, H2 | safety-critical | 1 | `src/flight_director/action_executor.cpp:31` |
| `src/flight_director/action_executor.h` | interface | H1, H2 | safety-critical | 1 | `src/flight_director/action_executor.h:87` |
| `src/flight_director/flight_actions.h` | action table types | H1, H2 | safety-critical | 1 | `src/flight_director/flight_actions.h:127` |
| `src/core1/sensor_core1.cpp` | Core 1 sensor loop: applies cal, polls GPS, bus recovery | H1, H2, H5 | safety-critical | 1 | `calibration_apply_accel_with` at 148; `poll_bound_gps` at 353–361 |
| `src/core1/sensor_core1.h` | Core 1 entry | H1, H2, H5 | safety-critical | 1 | `src/core1/sensor_core1.h:21` |
| `src/core1/imu_recover_policy.h` | IMU recovery decision in the sensor loop | H1, H2 | safety-critical | 1 | `src/core1/imu_recover_policy.h:78` |
| `src/shared_state.cpp` | cross-core sensor snapshot store (incl. GPS fields the ESKF reads) | H1, H2 | safety-critical | 1 | `src/shared_state.cpp:3` |
| `include/rocketchip/shared_state.h` | cross-core snapshot type the ESKF reads | H1, H2 | safety-critical | 1 | `include/rocketchip/shared_state.h:4` |
| `include/rocketchip/sensor_seqlock.h` | seqlock between Core 1 writer and Core 0 reader | H1, H2, H5 | safety-critical | 1 | `include/rocketchip/sensor_seqlock.h:24` |
| `src/drivers/icm20948.cpp` | IMU driver (full-scale write + verify) | H1, H2 | safety-critical | 1 | `src/drivers/icm20948.cpp:131` |
| `src/drivers/icm20948.h` | IMU interface | H1, H2 | safety-critical | 1 | `src/drivers/icm20948.h:66` |
| `src/drivers/icm20948_fs.h` | IMU full-scale decode | H1, H2 | safety-critical | 1 | `src/drivers/icm20948_fs.h:6` |
| `src/drivers/icm20948_regs.h` | IMU registers | H1, H2 | safety-critical | 1 | `src/drivers/icm20948_regs.h:17` |
| `src/drivers/baro_dps310.cpp` | baro driver (raw decode) | H1, H2 | safety-critical | 1 | `src/drivers/baro_dps310.cpp:61` |
| `src/drivers/baro_dps310.h` | baro interface | H1, H2 | safety-critical | 1 | `src/drivers/baro_dps310.h:27` |
| `src/drivers/baro_sample.h` | baro sample type | H1, H2 | safety-critical | 1 | `src/drivers/baro_sample.h:6` |
| `src/drivers/dps310_poll.h` | baro poll schedule | H1, H2 | safety-critical | 1 | `src/drivers/dps310_poll.h:2` |
| `src/drivers/i2c_master.cpp` | I2C bus the IMU, baro, and I2C GPS use | H1, H2, H5 | safety-critical | 1 | `src/drivers/i2c_master.cpp:22` |
| `src/drivers/i2c_master.h` | interface | H1, H2, H5 | safety-critical | 1 | `src/drivers/i2c_master.h:43` |
| `src/drivers/i2c_timing.h` | I2C timing | H1, H2, H5 | safety-critical | 1 | `src/drivers/i2c_timing.h:4` |
| `src/calibration/cal_apply.cpp` | Tier 1 flight calibration apply paths (`apply_{gyro,accel,mag}_with`), owns `g_calibration`, barometric AGL (extracted from `calibration_manager.cpp`, Step 4.6) | H1, H2 | safety-critical | 1 | `cal_apply.cpp` `calibration_apply_{accel,gyro,mag}_with` |
| `src/calibration/cal_solvers_imu_baro.cpp` | IMU (gyro, level, 6-pos) and baro calibration workflows + 6-DOF Gauss-Newton solver (extracted from `calibration_manager.cpp`, Step 4.6) | H1, H2 | safety-critical | 1 | `cal_solvers_imu_baro.cpp` `calibration_compute_6pos`, `calibration_feed_*` |
| `src/calibration/cal_solver_mag.cpp` | Magnetometer sampling, coverage mask, and sphere + 9-param ellipsoid LM solver (extracted from `calibration_manager.cpp`, Step 4.6) | H1, H2 | safety-critical | 1 | `cal_solver_mag.cpp` `calibration_compute_mag_cal` |
| `src/calibration/cal_internal.h` | Internal cross-TU header shared by split `cal_*.cpp` modules | H1, H2 | safety-critical | 1 | `rc::cal_internal::store`, `jtj_workspace` |
| `src/calibration/calibration_manager.h` | interface | H1, H2 | safety-critical | 1 | applies through the manager |
| `src/calibration/calibration_data.cpp` | cal data types and CRC | H1, H2 | safety-critical | 1 | data the apply path reads |
| `src/calibration/calibration_data.h` | cal store layout | H1, H2 | safety-critical | 1 | layout of IMU/baro/mag/WMM fields |
| `src/calibration/cal_hooks.cpp` | hooks that feed or trigger cal | H1, H2 | safety-critical | 1 | cal hook path |
| `src/calibration/cal_hooks.h` | interface | H1, H2 | safety-critical | 1 | interface |
| `src/calibration/lm_solver.cpp` | solver that produces accel/mag cal numbers the apply path uses | H1, H2 | safety-critical | 1 | used by `calibration_compute_mag_cal` / 6-pos |
| `src/calibration/lm_solver.h` | interface | H1, H2 | safety-critical | 1 | interface |
| `src/drivers/gps.h` | GPS sample type and transport enum the snapshot uses | H1, H2 | safety-critical | 1 | type used by `commit_gps_sample` |
| `src/drivers/gps_uart.cpp` | UART GPS driver; flight transport when bound | H1, H2 | safety-critical | 1 | `sensor_core1.cpp:356: *parsed = gps_uart_update();` |
| `src/drivers/gps_uart.h` | UART GPS interface | H1, H2 | safety-critical | 1 | included from `sensor_core1.cpp:27` |
| `src/drivers/gps_pa1010d.cpp` | I2C PA1010D GPS driver; flight transport or UART sidecar | H1, H2 | safety-critical | 1 | `sensor_core1.cpp:360: *parsed = gps_pa1010d_update();` |
| `src/drivers/gps_pa1010d.h` | I2C GPS interface | H1, H2 | safety-critical | 1 | included from `sensor_core1.cpp:26` |
| `src/drivers/lwgps_opts.h` | lwGPS options for the NMEA parser | H1, H2 | safety-critical | 1 | compile options for `lwgps.c` |
| `lib/lwgps/lwgps/src/lwgps/lwgps.c` | NMEA parser that fills the GPS numbers the ESKF fuses | H1, H2 | safety-critical | 1 | compiled in `CMakeLists.txt:403` |
| `include/rocketchip/fused_state.h` | FusedState type the deploy guards read | H1, H2 | safety-critical | 1 | `guard_evaluator.h:12`, `:76` |
| `include/rocketchip/optional_param.h` | OptionalParam<T> explicit enable+value template used by MissionProfile, GuardCombinator, ESKF, and MahonyAHRS | H1, H2, H3 | safety-critical | 1 | `mission_profile.h`, `guard_combinator.h`, `eskf.h`, `mahony_ahrs.h` |
| `include/rocketchip/isa_atmosphere.h` | ISA atmosphere used to turn baro pressure into altitude | H1, H2 | safety-critical | 1 | `baro_dps310.cpp:9`, `:214` |
| `src/active_objects/ao_logger.cpp` | builds FusedState for the deploy guards (Tier 1); log writer timing (Tier 4, H5). Moved here from Tier 4 | H1, H2, H5 | safety-critical | 1 | `ao_logger.cpp:188` `AO_Logger_populate_fused_state`, called at `ao_flight_director.cpp:122`; `fused_state.h:53–56` |
| `src/active_objects/ao_logger.h` | companion header of `ao_logger.cpp` | H1, H2, H5 | safety-critical | 1 | interface of the file above |
| `profiles/` | mission profile data (`.cfg`) that generates `mission_profile_data.h`: deploy thresholds, timers, `HAS_PYRO` | H1, H2, H3 | safety-critical | 1 | `profiles/rocket.cfg:138`, `:213–214`; NASA-STD-8739.8B SWE-134 task 3 (loaded data) |
| `scripts/generate_profile.py` | generator that writes `mission_profile_data.h` from the profile data (Criteria 1 under our classification from FAA AC 20-115D (7/21/17) Table 2; see the eval doc A15) | H1, H2, H3 | safety-critical | 1 | `scripts/generate_profile.py:2` |

`lwgps.c` is inside the `lib/lwgps` git submodule. The parent repo sees a change there only as a change to the submodule path. Thus `scripts/ci/firmware_paths.txt` lists it as `lib/lwgps`.

`src/calibration/calibration_storage.cpp` / `.h` stay in Tier 4 (flash write timing, H5). `cal_persist_gate.h` is listed with them. They are not repeated here.

## Tier 2. ARM path and what ARM starts

Every way to ARM, Go/No-Go, usb_arm_inhibit, backup deploy timer, pyro, health-monitor wrapper, command SDU unpack, and the FARM-P accept check. Tag: safety-critical. 882E: 2 Semi-Autonomous for the command and Go/No-Go path (operator issues the command; software must accept or refuse). Backup pyro timer is 1 Autonomous (it can fire deploy with no operator). Hazards: H3, H4, H6, and H1/H2 for the backup timer and pyro path.

| File | Why (what it does) | Hazard | Tag | 882E | Evidence |
|---|---|---|---|---|---|
| `src/cli/cli_actions.cpp` | CLI ARM with the usb_arm_inhibit gate; also hosts q-menu actions (see pending move) | H3, H6 | safety-critical | 2 | `src/cli/cli_actions.cpp:86` |
| `src/cli/cli_actions.h` | interface | H3, H6 | safety-critical | 2 | `src/cli/cli_actions.h:2` |
| `src/flight_director/command_handler.cpp` | ARM validation (phase, Go/No-Go, test mode) — CLI path only today | H3, H4, H6 | safety-critical | 2 | `src/flight_director/command_handler.cpp:56` |
| `src/flight_director/command_handler.h` | command types | H3, H4, H6 | safety-critical | 2 | `src/flight_director/command_handler.h:21` |
| `src/flight_director/go_nogo_checks.cpp` | Go/No-Go evaluation before ARM | H3 | safety-critical | 2 | `src/flight_director/go_nogo_checks.cpp:75` |
| `src/flight_director/go_nogo_checks.h` | interface | H3 | safety-critical | 2 | `src/flight_director/go_nogo_checks.h:24` |
| `src/flight_director/mission_profile.h` | profile fields incl. usb_arm_inhibit and thresholds | H3 | safety-critical | 2 | `src/flight_director/mission_profile.h:106` |
| `src/flight_director/mission_profile_data.h` | default profile: passive Estes (`profiles/passive.cfg`, `HAS_PYRO 0`, `usb_arm_inhibit = false`) | H3 | safety-critical | 2 | `src/flight_director/mission_profile_data.h:50-52` |
| `src/active_objects/ao_flight_director.cpp` | ARM: command_handler_validate (PIO backup timer hooks compiled out unless `ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER=ON`) | H3, H4, H6 | safety-critical | 2 | `src/active_objects/ao_flight_director.cpp:270-310` |
| `src/active_objects/ao_flight_director.h` | dispatch_signal skips validate (line 25); process_command validates (line 28) | H3, H4, H6 | safety-critical | 2 | `src/active_objects/ao_flight_director.h:25` and `:28` |
| `src/active_objects/ao_telemetry.cpp` | Starcom AO orchestration, cmd SDU hand-off to `vehicle_cmd_dispatch`, vehicle USB MAVLink ARM callback | H3, H4, H6 | safety-critical | 2 | `starcom_handle_sdu`; `vehicle_on_usb_cmd` |
| `src/telemetry/vehicle_cmd_dispatch.cpp` | vehicle radio command validation, dispatch (ARM/DISARM/ABORT/SET/QUERY/T-minus), and ACK staging (extracted from `ao_telemetry.cpp`, Step 4.3) | H3, H4, H6 | safety-critical | 2 | `vehicle_dispatch_command`; `vehicle_handle_cmd_sdu` |
| `src/telemetry/vehicle_cmd_dispatch.h` | companion header of `vehicle_cmd_dispatch.cpp` | H3, H4, H6 | safety-critical | 2 | interface of `vehicle_cmd_dispatch.cpp` |
| `src/starcom_adapt/rc_sdu_codecs.cpp` | explicit big-endian uplink telecommand (`0x003` TC), command ACK (`0x006` TM), and nav (`0x001` TM, CUC L2+L1) adapter; delegates wire codecs to SEDS-generated `rf_ccsds_codecs_gen.{h,cpp}`; preserves `cmd_seq` (duplicate guard enforced in `vehicle_cmd_dispatch.cpp`, `53fff8be`) | H3, H4, H6 | safety-critical | 2 | `rc_sdu_codecs.cpp` `unpack_cmd_sdu_user`, `pack_ack_sdu_user`, `pack_nav_sdu_user` |
| `src/starcom_adapt/rc_sdu_codecs.h` | telecommand, typed command ACK, and nav SDU codec interface (replaces `cmd_sdu.{h,cpp}` and `nav_sdu.{h,cpp}`, Step 4.4a) | H3, H4, H6 | safety-critical | 2 | `rc_sdu_codecs.h` `CmdSduFields`, `CucLevel2Time`, `CucLevel1Tai` |
| `src/starcom_adapt/rf_ccsds_codecs_gen.cpp` | SEDS (`876.0-B-1`) auto-generated big-endian wire codecs for RF Space Packets (`0x001` Nav, `0x002` Diag, `0x003` Cmd TC, `0x006` CmdAck) | H3, H4, H6 | safety-critical | 2 | `rf_ccsds_codecs_gen.cpp` `unpack_cmd_tc_sdu`, `pack_cmd_ack_sdu`, `pack_nav_sdu` |
| `src/starcom_adapt/rf_ccsds_codecs_gen.h` | companion SEDS auto-generated RF Space Packet codec header | H3, H4, H6 | safety-critical | 2 | `rf_ccsds_codecs_gen.h` `CmdTcSdu`, `CmdAckSdu`, `NavSdu` |
| `src/active_objects/ao_rcos.cpp` | station pad ARM operator key | H3, H6 | safety-critical | 2 | `src/active_objects/ao_rcos.cpp:286` |
| `include/rocketchip/ao_signals.h` | signal ids incl. SIG_ARM | H3, H6 | safety-critical | 2 | `include/rocketchip/ao_signals.h:59` |
| `src/safety/health_monitor.cpp` | fills Go/No-Go inputs; sets go_nogo_ready | H3 | safety-critical | 2 | `src/safety/health_monitor.cpp:636: g_health.go_nogo_ready = go_nogo_evaluate(gng).all_go;` |
| `src/safety/health_monitor.h` | interface | H3 | safety-critical | 2 | `src/safety/health_monitor.h:153` |
| `src/active_objects/ao_health_monitor.cpp` | 10 Hz health task; calls test_mode_evaluate and health_monitor_tick | H3 | safety-critical | 2 | `src/active_objects/ao_health_monitor.cpp:93: rc::test_mode_evaluate();` |
| `src/active_objects/ao_health_monitor.h` | interface | H3 | safety-critical | 2 | AO wrapper for the health tick |
| `src/safety/pio_backup_timer.cpp` | WIP opt-in (`ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER=OFF` by default; `0 B` in default/field ELFs; `R-39`) | H1, H2 (HPR WIP) | safety-critical | 1 | `src/safety/pio_backup_timer.cpp:67` |
| `src/safety/pio_backup_timer.h` | interface (WIP opt-in) | H1, H2 (HPR WIP) | safety-critical | 1 | `src/safety/pio_backup_timer.h:34` |
| `pio/backup_timer.pio` | PIO backup deploy timer program (WIP opt-in) | H1, H2 (HPR WIP) | safety-critical | 1 | `pio/backup_timer.pio:27` |
| `src/safety/pyro_edge_logger.cpp` | WIP opt-in bench pyro edge logger (`ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER=OFF` by default; `0 B` in default/field ELFs) | H1, H2 (HPR WIP) | safety-critical | 1 | `src/safety/pyro_edge_logger.cpp:2` |
| `src/safety/pyro_edge_logger.h` | interface (WIP opt-in) | H1, H2 (HPR WIP) | safety-critical | 1 | `src/safety/pyro_edge_logger.h:2` |
| `starcom/src/ccsds/copp.cpp` | FARM-P accept/discard for Sequence Controlled uplink frames | H4 | safety-critical | 2 | `farmPOnFrame` at 99–125; apply at 516–519 (V3) and 479–482 (USLP) |
| `starcom/include/starcom/ccsds/copp.h` | FARM-P / COP-P types | H4 | safety-critical | 2 | `FarmPDisposition` and `farmPOnFrame` decls around 47–62 |
| `lib/mavlink` | MAVLink C library (submodule). Its parser is the USB MAVLink ARM parser. A submodule, listed as the gitlink path | H3, H4, H6 | safety-critical | 2 | `ao_telemetry.cpp:1669` `mavlink_parse_char` |
| `src/cli/rc_os.cpp` | CLI engine: USB lockout and the type-ARM confirm | H3 | safety-critical | 2 | `src/cli/rc_os.cpp:320–350` |
| `src/cli/rc_os.h` | companion header of `rc_os.cpp` (ARM confirm state) | H3 | safety-critical | 2 | `src/cli/rc_os.h:56` |
| `src/cli/cli_engine.h` | CLI key dispatch to the ARM action | H3 | safety-critical | 2 | `src/cli/cli_engine.h:98–101` |
| `src/cli/cli_catalog.h` | Holds the `USB_ARM_INH` setting that allows or refuses USB ARM | H3 | safety-critical | 2 | `src/cli/cli_catalog.h:50` |
| `src/active_objects/ao_rcos.h` | Companion header of `ao_rcos.cpp` | H3, H6 | safety-critical | 2 | interface of `ao_rcos.cpp` |
| `src/active_objects/ao_telemetry.h` | Companion header of `ao_telemetry.cpp` | H3, H4, H6 | safety-critical | 2 | interface of `ao_telemetry.cpp` |
| `src/starcom_adapt/prox_link_session.cpp` | uplink receive path: decodes the PLTU/V-3 frame via `frame_sublayer` and passes bytes to COP-P and `SpacePacketEndpoint<4>` (replaces drained `byte_pump.cpp`) | H3, H4 | safety-critical | 2 | `prox_link_session.cpp` `handle_air_frame`, `pump_pack_cmd_packet` |
| `src/starcom_adapt/prox_link_session.h` | Declares `ProxLinkSession` (`BytePump` alias) and `kCmdApid` | H3, H4 | safety-critical | 2 | `prox_link_session.h` `kCmdApid` |
| `starcom/src/ccsds/pltu.cpp` | PLTU decode: the CRC-32 gate on every uplink frame | H3, H4 | safety-critical | 2 | `pltu.cpp:152–155` |
| `starcom/include/starcom/ccsds/pltu.h` | Receive-path header of `pltu.cpp` | H3, H4 | safety-critical | 2 | interface of `pltu.cpp` |
| `starcom/src/ccsds/crc32.cpp` | CRC-32 used by the PLTU gate | H3, H4 | safety-critical | 2 | `starcom/src/ccsds/crc32.cpp:16` |
| `starcom/include/starcom/ccsds/crc.h` | CRC interface | H3, H4 | safety-critical | 2 | interface of `crc32.cpp` |
| `starcom/src/ccsds/v3.cpp` | V3 frame header decode before FARM-P | H3, H4 | safety-critical | 2 | `copp.cpp:555` `decodeV3` |
| `starcom/include/starcom/ccsds/v3.h` | Receive-path header of `v3.cpp` | H3, H4 | safety-critical | 2 | interface of `v3.cpp` |
| `starcom/src/ccsds/spdu.cpp` | SPDU Format ID parser (`nextSpdu`) and Annex B1 directive codecs (including `SET V(R)` and MAC directives on the uplink receive path) | H4, H7 | safety-critical | 2 | `spdu.cpp` `nextSpdu`, `decodeSetVr`, `extractType1Directives`; called by `copp.cpp` and `frame_sublayer.cpp` |
| `starcom/include/starcom/ccsds/spdu.h` | Receive-path and MAC SPDU header of `spdu.cpp` | H4, H7 | safety-critical | 2 | interface of `spdu.cpp` |
| `starcom/src/ccsds/frame_sublayer.cpp` | Proximity-1 Frame Sublayer (`211.0-B-6 §4.1`): uplink PLTU/V-3/SPDU demux, TX frame selection (`macFifoSource`), MAC P-frame wrapping, and `No_Frames_Pending` (`§6.3.2.3`) | H3, H4, H7 | safety-critical | 2 | `frame_sublayer.cpp` `decodeFrameSublayerRx`, `macFifoSource`, `frameSublayerCheckNoFramesPending`; called by `byte_pump.cpp` |
| `starcom/include/starcom/ccsds/frame_sublayer.h` | Frame Sublayer interface of `frame_sublayer.cpp` | H3, H4, H7 | safety-critical | 2 | interface of `frame_sublayer.cpp` |
| `starcom/src/ccsds/space_packet.cpp` | space packet decode: telecommand bit and APID routing of a command | H3, H4 | safety-critical | 2 | `space_packet.cpp:35–39` |
| `starcom/include/starcom/ccsds/space_packet.h` | Receive-path header of `space_packet.cpp` | H3, H4 | safety-critical | 2 | interface of `space_packet.cpp` |
| `starcom/src/ccsds/space_packet_service.cpp` | Bounded `SpacePacketEndpoint<MaxPaths>` per-APID sequence counting and packet assembly (`133.0-B-2 §3.4`, `§4.1.3.4.3.4`) linked into `prox_link_session.cpp` | H3, H4 | safety-critical | 2 | `space_packet_service.cpp` `spPathPacketAssembly`, `spPathNoteRx`; called by `prox_link_session.cpp` |
| `starcom/include/starcom/ccsds/space_packet_service.h` | Interface of `space_packet_service.cpp` | H3, H4 | safety-critical | 2 | interface of `space_packet_service.cpp` |
| `src/active_objects/ao_notify.cpp` | ARM-state display (H3 cause c, 882E Table IV category 2): the pad crew reads ARMED from it; also Core 0 timing (H5) | H3, H5 | safety-critical | 2 | eval doc section C cause c; F3 |
| `src/active_objects/ao_notify.h` | Companion header of `ao_notify.cpp` | H3, H5 | safety-critical | 2 | interface of `ao_notify.cpp` |
| `src/notify/notify_backend_led.cpp` | ARM-state display (H3 cause c, 882E Table IV category 2): LED backend | H3 | safety-critical | 2 | eval doc section C cause c |
| `include/rocketchip/led_patterns.h` | ARM-state display (H3 cause c, 882E Table IV category 2): LED patterns for ARMED and DISARMED | H3 | safety-critical | 2 | eval doc section C cause c |
| `src/drivers/ws2812_status.cpp` | ARM-state display (H3 cause c, 882E Table IV category 2): RGB LED driver | H3 | safety-critical | 2 | eval doc section C cause c |
| `src/drivers/ws2812_status.h` | Companion header of `ws2812_status.cpp` | H3 | safety-critical | 2 | interface of `ws2812_status.cpp` |
| `src/drivers/status_led.cpp` | Beyond the 2026-12-02 list (audit): LED mode dispatch for the ARM indication (H3 cause c, 882E Table IV category 2); `status_led_set_mode` sets the mode and calls `ws2812_set_mode` or `rgb_apply_now` | H3 | safety-critical | 2 | `status_led.cpp:126–134`; caller `ao_led_engine.cpp:95` |
| `src/drivers/status_led.h` | Beyond the 2026-12-02 list (audit): companion header of `status_led.cpp` | H3 | safety-critical | 2 | interface of `status_led.cpp` |
| `include/rocketchip/status_led_policy.h` | Beyond the 2026-12-02 list (audit): selects the LED backend kind; included by `status_led.cpp:8` and `status_led.h:13` | H3 | safety-critical | 2 | `status_led.cpp:8` |
| `src/notify/notify_resolver.h` | Beyond the 2026-12-02 list (audit): `decode_health_faults` turns the health bytes into the fault shown (H3 cause c, 882E category 2) | H3 | safety-critical | 2 | `notify_resolver.h:44`; caller `ao_notify.cpp:283` |
| `include/rocketchip/rgb_led_animate.h` | Beyond the 2026-12-02 list (audit): computes the output color and PWM levels of the ARM indication (H3 cause c, 882E Table IV category 2); included by `status_led.cpp:9` | H3 | safety-critical | 2 | `rgb_led_animate.h:86`, `:150–196` |
| `include/rocketchip/notify_intents.h` | Beyond the 2026-12-02 list (audit): the `FaultIntent` order decides which fault is shown (H3 cause c, 882E category 2), through `decode_health_faults` | H3 | safety-critical | 2 | `notify_intents.h:80–87`; used at `notify_resolver.h:44–70` |
| `src/cli/rc_os_dashboard.cpp` | ARM-state display (H3 cause c, 882E Table IV category 2): the phase field | H3 | safety-critical | 2 | eval doc section C cause c |
| `src/cli/rc_os_dashboard.h` | Companion header of `rc_os_dashboard.cpp` | H3 | safety-critical | 2 | interface of `rc_os_dashboard.cpp` |
| `src/cli/rc_os_dashboard_format.h` | Formats the phase field the dashboard prints | H3 | safety-critical | 2 | used by `rc_os_dashboard.cpp` |
| `src/station/gcs_mavlink.cpp` | ARM-state display (H3 cause c, 882E Table IV category 2): the ARM ACK to the GCS | H3 | safety-critical | 2 | `gcs_mavlink.cpp:241` sends UNSUPPORTED while `ao_telemetry.cpp` `vehicle_on_usb_cmd` arms |
| `src/station/gcs_mavlink.h` | Companion header of `gcs_mavlink.cpp` | H3 | safety-critical | 2 | interface of `gcs_mavlink.cpp` |
| `src/station/station_cmd_coordinator.cpp` | Station tracked command send, FOP-P delivery latch, ACK side effects, and dashboard CMD status (extracted from `ao_telemetry.cpp`, Step 4.3) | H3 | safety-critical | 2 | `station_cmd_begin_send`, `station_cmd_apply_ack`, `station_cmd_step_delivery` |
| `src/station/station_cmd_coordinator.h` | Companion header of `station_cmd_coordinator.cpp` | H3 | safety-critical | 2 | interface of `station_cmd_coordinator.cpp` |
| `src/station/usb_gcs_bridge.cpp` | USB MAVLink RX parse (`mavlink_parse_char`), GCS heartbeat/nav TX, and vehicle USB `COMMAND_LONG` hand-off (extracted from `ao_telemetry.cpp`, Step 4.3) | H3, H4, H6 | safety-critical | 2 | `usb_gcs_feed_byte` |
| `src/station/usb_gcs_bridge.h` | Companion header of `usb_gcs_bridge.cpp` | H3, H4, H6 | safety-critical | 2 | interface of `usb_gcs_bridge.cpp` |
| `src/telemetry/mavlink_encoder.cpp` | ARM-state display (H3 cause c, 882E Table IV category 2): the ARM flag and state in the MAVLink heartbeat (extracted from retired `telemetry_encoder.cpp`, Step 4.3). Its phase map is out of date (flag review 2026-12-02). The fix is a separate, later step | H3 | safety-critical | 2 | `mavlink_encoder.cpp` `flight_state_to_mav_state` against `flight_state.h:39–48` |
| `include/rocketchip/mavlink_encoder.h` | Companion header of `mavlink_encoder.cpp` | H3 | safety-critical | 2 | interface of `mavlink_encoder.cpp` |
| `include/rocketchip/command_ack.h` | Command ACK wire payload (`CommandAckPayload`, `CmdAckResult`) shared by uplink/downlink command dispatch and station ACK display (extracted from retired `telemetry_encoder.h`, Step 4.3) | H3 | safety-critical | 2 | `command_ack.h` `CommandAckPayload` |

`byte_pump.cpp` and `byte_pump.h` are listed whole (2026-12-02). They hold the receive hand-off, the PLTU decode and the command APID. The receive path from the air to FARM-P is `byte_pump.cpp` `handle_air_frame` (758–810), then `pltu.cpp` (CRC-32 at 152–155), `v3.cpp`, `copp.cpp` `coppReceiveBytes` (585–603), and `space_packet.cpp` (APID). The CRC-32 is the only software integrity check on an uplink ARM. The SX1276 hardware payload CRC-16 may be a second check, but that is not verified: the init writes the shared modem config `kModemCfg2Default` (0x74, RxPayloadCrcOn) to RegModemConfig2 at `rfm95w.cpp:334` (the comment above it is at :333), and `rfm95w_recv` drops a CRC-error packet at `rfm95w.cpp:561–572` (`rfm95w.cpp` is Tier 6). The RX-side check in explicit-header mode (the receiver may follow the CRC flag in the received header instead) is unverified against the SX1276 datasheet. It is LoRa only; the FSK packet CRC is future work. There is no command-level CRC, no authentication and no duplicate guard (`cmd_sdu.cpp:26–39` checks only the length).

`uslp.cpp` is compiled into the uplink path: `copp.cpp:597–599` runs `coppReceiveUslp` when `e.uslp` is set. It is off today only because firmware never sets `e.uslp`: it calls `coppInit` (`byte_pump.cpp:585`) and never `coppInitUslp` (`copp.cpp:325`, sets `e.uslp` at :329). Enabling it needs an edit to `byte_pump.cpp` (Tier 2), and `uslp.cpp` joins Tier 2 at that point. `space_packet_service.*` is included by no firmware file; it joins Tier 2 if that changes.

`inject_arm_gate.*` is in the inject table below, and it stays on the list after a link-time check exists: `command_handler.cpp:43` uses it to refuse ARM, and `CMakeLists.txt:478` has no guard (Tier 2, permanent). `fused_state.h`, `isa_atmosphere.h` and `ao_logger` are in Tier 1; `tick_skip.*` is in Tier 3.

## Tier 3. Timing and scheduling

Boot order, Core 1 launch, QF tick, QV scheduler, watchdog, build logic, and all vendored QP files. Tag: safety-critical. 882E: 1 Autonomous. Hazard: H5 (a bug here can stall or starve the flight loop).

| File | Why (what it does) | Hazard | Tag | 882E | Evidence |
|---|---|---|---|---|---|
| `src/main.cpp` | init order, Core 1 launch, watchdog start | H5 | safety-critical | 1 | `src/main.cpp:256: multicore_launch_core1(core1_entry);` |
| `src/diag/qf_tick.cpp` | 100 Hz QF tick alarm | H5 | safety-critical | 1 | `src/diag/qf_tick.cpp:28` |
| `src/diag/qf_tick.h` | interface | H5 | safety-critical | 1 | `src/diag/qf_tick.h:5` |
| `lib/qep/bsp_qv.c` | QV idle bridge, QF_onStartup | H5 | safety-critical | 1 | `lib/qep/bsp_qv.c:78` |
| `lib/qep/qv.c` | QV scheduler loop | H5 | safety-critical | 1 | `lib/qep/qv.c:110` |
| `lib/qep/qv.h` | QV interface | H5 | safety-critical | 1 | compiled with `qv.c` (`CMakeLists.txt:192`) |
| `lib/qep/qf_time.c` | time events | H5 | safety-critical | 1 | `lib/qep/qf_time.c:118` |
| `lib/qep/qf_actq.c` | active-object queues | H5 | safety-critical | 1 | `lib/qep/qf_actq.c:2` |
| `lib/qep/qep_hsm.c` | HSM dispatch the flight director runs on | H5 | safety-critical | 1 | `lib/qep/qep_hsm.c:2` |
| `lib/qep/qp_port.h` | QP port config | H5 | safety-critical | 1 | `lib/qep/qp_port.h:14` |
| `lib/qep/qp_config.h` | QP config | H5 | safety-critical | 1 | `lib/qep/qp_config.h:13` |
| `lib/qep/qf_act.c` | QP act | H5 | safety-critical | 1 | `CMakeLists.txt:183` |
| `lib/qep/qf_defer.c` | QP defer | H5 | safety-critical | 1 | `CMakeLists.txt:185` |
| `lib/qep/qf_dyn.c` | QP dynamic events | H5 | safety-critical | 1 | `CMakeLists.txt:186` |
| `lib/qep/qf_mem.c` | QP memory pools | H5 | safety-critical | 1 | `CMakeLists.txt:187` |
| `lib/qep/qf_ps.c` | QP publish/subscribe | H5 | safety-critical | 1 | `CMakeLists.txt:188` |
| `lib/qep/qf_qact.c` | QP active-object base | H5 | safety-critical | 1 | `CMakeLists.txt:189` |
| `lib/qep/qf_qeq.c` | QP event queues | H5 | safety-critical | 1 | `CMakeLists.txt:190` |
| `lib/qep/qp_app.c` | QP app hooks | H5 | safety-critical | 1 | `CMakeLists.txt:181` |
| `lib/qep/qp.h` | QP public API | H5 | safety-critical | 1 | included by the QP sources |
| `lib/qep/qp_pkg.h` | QP package internals | H5 | safety-critical | 1 | included by the QP sources |
| `lib/qep/qequeue.h` | event queue types | H5 | safety-critical | 1 | included by the QP sources |
| `lib/qep/qmpool.h` | memory pool types | H5 | safety-critical | 1 | included by the QP sources |
| `lib/qep/qsafe.h` | QP assertions (`Q_onError` path) | H5 | safety-critical | 1 | assert path reaches the fault handler |
| `lib/qep/qs_dummy.h` | QS stub (no software trace) | H5 | safety-critical | 1 | compiled into the QP build |
| `src/safety/pio_watchdog.cpp` | PIO heartbeat watchdog | H5 | safety-critical | 1 | `src/safety/pio_watchdog.cpp:48` |
| `src/safety/pio_watchdog.h` | interface | H5 | safety-critical | 1 | `src/safety/pio_watchdog.h:20` |
| `pio/heartbeat_watchdog.pio` | watchdog PIO program | H5 | safety-critical | 1 | `pio/heartbeat_watchdog.pio:25` |
| `CMakeLists.txt` | build logic: source list, DEV_MODE option (default ON), `PICO_FLASH_ASSUME_CORE1_SAFE=1` | H5, H3 | safety-critical | 1 | `CMakeLists.txt:14`, `CMakeLists.txt:421` |
| `cmake/memmap_core1_sram.ld` | Stage 2B RP2350 linker script placing Core 1 code and `.rodata` in SRAM (all roles; enforced by `check_core1_no_xip.py`) | H5 | safety-critical | 1 | `CMakeLists.txt` `pico_set_linker_script` |
| `CMakePresets.json` | flight presets (do not set DEV_MODE; they inherit the CMake default) | H5 | safety-critical | 1 | `CMakePresets.json:6: "name": "vehicle-flight"` |
| `src/diag/tick_skip.cpp` | tick skip counting used by the QF tick | H5 | safety-critical | 1 | included by `qf_tick.h:20` |
| `src/diag/tick_skip.h` | interface | H5 | safety-critical | 1 | `src/diag/qf_tick.h:20` |
| `src/active_objects/ao_led_engine.cpp` | H5 timing reach on Core 0 (eval F3): LED engine AO | H5 | safety-critical | 1 | eval doc F3 |
| `src/active_objects/ao_led_engine.h` | Companion header of `ao_led_engine.cpp` | H5 | safety-critical | 1 | interface of `ao_led_engine.cpp` |
| `src/log/rc_log.cpp` | H5 timing reach on Core 0 (eval F3): log output once stopped the IMU (LL 39) | H5 | safety-critical | 1 | eval doc F3; LL 39 |
| `include/rocketchip/rc_log.h` | Companion header of `rc_log.cpp` | H5 | safety-critical | 1 | interface of `rc_log.cpp` |
| `src/drivers/spi_bus.cpp` | H5 timing reach on Core 0 (eval F3): the radio SPI bus (counterpart of `i2c_master`) | H5 | safety-critical | 1 | eval doc F3 |
| `src/drivers/spi_bus.h` | Companion header of `spi_bus.cpp` | H5 | safety-critical | 1 | interface of `spi_bus.cpp` |
| `src/logging/psram_init.cpp` | H5 timing reach on Core 0 (eval F3): writes the shared QMI flash interface with interrupts off. Moved from "out" | H5 | safety-critical | 1 | eval doc F3 |
| `src/logging/psram_init.h` | Companion header of `psram_init.cpp` | H5 | safety-critical | 1 | interface of `psram_init.cpp` |
| `src/cli/rc_os_commands.cpp` | H5 timing reach on Core 0 (eval F3): umbrella CLI command dispatch (`cmd_findme_beacon` + Stage T2 helper); domain screens/jobs moved to `cli_{hw_status,sensor_eskf,flight_log,radio_gps}` (Step 4.5a) | H5 | safety-critical | 1 | `rc_os_commands.cpp` |
| `src/cli/rc_os_commands.h` | Umbrella header re-exporting split CLI display/command headers | H5 | safety-critical | 1 | interface of `rc_os_commands.cpp` and `cli_*.h` |
| `src/cli/cli_flight_log.cpp` | H5 timing reach on Core 0: log flush/erase pause Core 1 and run `flash_safe_execute` (extracted from `rc_os_commands.cpp`, Step 4.5a) | H5 | safety-critical | 1 | `cli_flight_log.cpp` `cmd_flush_log_step`, `cmd_erase_flights_step` |
| `src/cli/cli_flight_log.h` | Companion header of `cli_flight_log.cpp` | H5 | safety-critical | 1 | interface of `cli_flight_log.cpp` |
| `src/cli/cli_hw_status.cpp` | H5 timing reach on Core 0 (I2C scan/probe) and H3 preflight Go/No-Go + `USB_ARM_INH` verdict display (extracted from `rc_os_commands.cpp`, Step 4.5a) | H5, H3 | safety-critical | 1 | `cli_hw_status.cpp` `cli_print_i2c_scan`, `cli_print_preflight` |
| `src/cli/cli_hw_status.h` | Companion header of `cli_hw_status.cpp` | H5, H3 | safety-critical | 1 | interface of `cli_hw_status.cpp` |
| `src/cli/cli_radio_gps.cpp` | H3 operator display (station vehicle-state + PA/OCP readout) and H5 Core 0 GPS distance/status display (extracted from `rc_os_commands.cpp`, Step 4.5a) | H3, H5 | safety-critical | 1 | `cli_radio_gps.cpp` `cli_print_station_status`, `cmd_radio_status` |
| `src/cli/cli_radio_gps.h` | Companion header of `cli_radio_gps.cpp` | H3, H5 | safety-critical | 1 | interface of `cli_radio_gps.cpp` |
| `src/cli/cli_sensor_eskf.cpp` | H5 timing reach on Core 0: sensor/ESKF status display and pre-Core-1 direct I2C read (extracted from `rc_os_commands.cpp`, Step 4.5a) | H5 | safety-critical | 1 | `cli_sensor_eskf.cpp` `cli_print_sensor_status`, `cli_print_eskf_live` |
| `src/cli/cli_sensor_eskf.h` | Companion header of `cli_sensor_eskf.cpp` | H5 | safety-critical | 1 | interface of `cli_sensor_eskf.cpp` |
| `src/cli/cal_ui_wizard.cpp` | H5, H1, H2: drives Core 0 calibration flash save/reset and log flush/erase steps, gates USB CLI keys (extracted from `ao_rcos.cpp`, Step 4.5b) | H5, H1, H2 | safety-critical | 1 | `cal_ui_wizard.cpp` `cal_save_to_flash`, `cal_ui_wizard_tick`, `cal_ui_wizard_owns_keys` |
| `src/cli/cal_ui_wizard.h` | Companion header of `cal_ui_wizard.cpp` | H5, H1, H2 | safety-critical | 1 | interface of `cal_ui_wizard.cpp` |
| `src/drivers/mcu_temp.cpp` | Beyond the 2026-12-02 list (audit): `mcu_temp_read_c` does a blocking `adc_read` in the Core 1 loop (H5 timing reach); the result sets `kHealthCriticalMcu` | H5 | safety-critical | 1 | `mcu_temp.cpp:56`; `sensor_core1.cpp:587`; `health_monitor.cpp:242–256`, `:491–494` |
| `src/drivers/mcu_temp.h` | Beyond the 2026-12-02 list (audit): companion header of `mcu_temp.cpp` | H5 | safety-critical | 1 | interface of `mcu_temp.cpp` |
| `EXTERNAL/etl-20.47.1/` | Vendored ETL headers are compiled into `rc_log.cpp` and most flight files, so a change reaches the flight tick and shared RAM (same reason as the QP files in this tier). | H5 | safety-critical | 1 | eval doc G3 |
| `pico_sdk_import.cmake` | Build logic (same reason as `CMakeLists.txt`) | H5 | safety-critical | 1 | regen input of both builds |
| `starcom/CMakeLists.txt` | Build logic for the Starcom library | H5 | safety-critical | 1 | regen input of both builds |
| `starcom/adapters/rp2350/CMakeLists.txt` | Build logic for the RP2350 adapters | H5 | safety-critical | 1 | regen input of both builds |
| `starcom/cmake/CompilerWarnings.cmake` | Compile flags of the Starcom library | H5 | safety-critical | 1 | regen input of both builds |

`include/rocketchip/linker_symbols.h` only names toolchain symbols (not executable code); the Stage 2B Core 1 SRAM linker script `cmake/memmap_core1_sram.ld` is tracked in Tier 3 above.

`lib/qep/LICENSE.txt` is a license file, not compiled, and is not listed.

## Tier 4. Flash writers, log-writer timing, and crash record

Flash map, page writer, erase plan, cal and radio-config sector writers, log tick, and crash record. The writers are on the list because a stall can cause a tick overrun (H5), not because the log payload is safety-critical. Tag: safety-critical. 882E: 1 Autonomous (timing in the flight tick). Hazard: H5. Cal storage also feeds H1/H2 if a bad write corrupts the apply path after the next boot.

| File | Why (what it does) | Hazard | Tag | 882E | Evidence |
|---|---|---|---|---|---|
| `include/rocketchip/flash_layout.h` | flash map | H5 | safety-critical | 1 | `include/rocketchip/flash_layout.h:37` |
| `src/logging/sensor_page_store.h` | Format 3 NOR page writer and sector eraser (`TargetNorFlashBackend`, `NorFlashLogStore`) | H5 | safety-critical | 1 | `src/logging/sensor_page_store.h:52-54` |
| `src/logging/target_nor_backend.h` | target NOR backend binding for `NorFlashLogStore` | H5 | safety-critical | 1 | `src/logging/target_nor_backend.h` |
| `src/logging/log_recovery_scratch.h` | boot recovery scan buffer for Format 3 NOR log store | H5 | safety-critical | 1 | `src/logging/log_recovery_scratch.h` |
| `src/calibration/calibration_storage.cpp` | writes the cal sectors | H5, H1, H2 | safety-critical | 1 | `src/calibration/calibration_storage.cpp:18` |
| `src/calibration/calibration_storage.h` | interface | H5, H1, H2 | safety-critical | 1 | storage writer interface |
| `src/calibration/cal_storage.cpp` | Tier 4 calibration flash persistence and boot load/save/reset orchestration (extracted from `calibration_manager.cpp`, Step 4.6) | H5, H1, H2 | safety-critical | 1 | `cal_storage.cpp` `calibration_save`, `calibration_load`, `calibration_reset` |
| `src/calibration/cal_persist_gate.h` | refuses cal flash writes unless phase is kIdle | H5, H3 | safety-critical | 2 | `cal_persist_allowed` — true only in `kIdle` |
| `src/logging/radio_config_storage.cpp` | writes the radio-config sectors | H5 | safety-critical | 1 | `src/logging/radio_config_storage.cpp:70` |
| `src/logging/flash_gate.cpp` | flash_safe_execute timing | H5 | safety-critical | 1 | `src/logging/flash_gate.cpp:3` |
| `src/logging/flash_gate.h` | interface | H5 | safety-critical | 1 | `src/logging/flash_gate.h:2` |
| `src/safety/crash_record.cpp` | crash record capture + reset | H5 | safety-critical | 1 | `src/safety/crash_record.cpp:69` |
| `src/safety/crash_record.h` | crash record layout | H5 | safety-critical | 1 | `src/safety/crash_record.h:4` |
| `src/logging/crc32.h` | CRC-32 for Format 3 NOR pages, calibration, and flash scratch | H5 | safety-critical | 1 | included by `sensor_page_store.h`, `calibration_storage.cpp` |
| `src/logging/crc16_ccitt.h` | CRC-16 used by the radio-config sector and `ao_radio.cpp` | H5, H7 | safety-critical | 1 | included by `radio_config_storage.cpp:17`, `ao_radio.cpp:29` |
| `src/logging/radio_config_storage.h` | Companion header of `radio_config_storage.cpp` | H5 | safety-critical | 1 | interface of `radio_config_storage.cpp` |

Other `src/logging/*` files (ring buffer, decimator, flight table, download, PCM frame, data convert, flash scratch) are mission-critical and are in `[not-safety-critical]`: the payload cannot fire a pyro or stall the tick. `psram_init.*` moved to Tier 3 (it writes the shared QMI interface with interrupts off).

## Tier 5. Reset cause and fault handling

Brown-out, reset reasons, fault handlers, and the QP module index used in the fault handler. Tag: safety-critical. 882E: 2 Semi-Autonomous (detects, reports, and takes corrective action; PIO timers can keep running). Hazards: H5, and damage limitation for H1/H2 after a fault.

| File | Why (what it does) | Hazard | Tag | 882E | Evidence |
|---|---|---|---|---|---|
| `src/safety/anomalous_boot.cpp` | reset cause at boot | H5, H3 | safety-critical | 2 | `src/safety/anomalous_boot.cpp:9` |
| `src/safety/anomalous_boot.h` | brown-out flag | H5, H3 | safety-critical | 2 | `src/safety/anomalous_boot.h:27` |
| `src/safety/fault_protection.cpp` | fault handlers + reset; Q_onError records the QP module index | H5 | safety-critical | 2 | `fault_protection.cpp:169: rc::qp_module_index(module)` in `Q_onError` at 158 |
| `src/safety/fault_protection.h` | interface | H5 | safety-critical | 2 | `src/safety/fault_protection.h:24` |
| `src/safety/qp_module_id.h` | maps a QP assert module name to a crash-record index; runs in the fault handler | H5 | safety-critical | 2 | `qp_module_index` at 42; called from `fault_protection.cpp:169` |

## Tier 6. Radio timeouts and lost-link failsafe

TX hard timeout, token-pass failure limit, and the forced-ACQ lost-link action. Tag: safety-critical. 882E: 2 Semi-Autonomous. Hazards: H7, and H5 for a stuck TX.

| File | Why (what it does) | Hazard | Tag | 882E | Evidence |
|---|---|---|---|---|---|
| `src/safety/rf_tx_kill.cpp` | CPU-independent PIO2 SM3 TX kill watchdog and early-boot `NRESET` pulse (K1.1/K1.4) | H5, H7 | safety-critical | 1 | `src/safety/rf_tx_kill.cpp` `rf_tx_kill_init`, `rf_tx_kill_arm` |
| `src/safety/rf_tx_kill.h` | Interface and TX kill ceiling/tick math (`10 s` <= 17 dBm, `100 ms` > 17 dBm) | H5, H7 | safety-critical | 1 | `src/safety/rf_tx_kill.h` `rf_tx_kill_compute_budget_ms` |
| `pio/rf_tx_kill.pio` | PIO2 SM3 autonomous `NRESET` countdown and `IRQ 2` fault latch | H5, H7 | safety-critical | 1 | `pio/rf_tx_kill.pio` `countdown` |
| `src/drivers/sx1276_pio_dma.cpp` | PIO1 FSK continuous TX/RX DMA engine with mandatory `PIO2 SM3` kill arming and atomic RX overrun guard | H5, H7 | safety-critical | 1 | `src/drivers/sx1276_pio_dma.cpp` `sx1276_pio_tx_start`, `sx1276_pio_rx_drain` |
| `src/drivers/sx1276_pio_dma.h` | Interface, ring bounds (`2 KiB`), and word-boundary timestamp interpolation helpers | H5, H7 | safety-critical | 1 | `src/drivers/sx1276_pio_dma.h` `kSx1276MaxTxTurnWords` |
| `pio/sx1276_fsk_bitstream.pio` | PIO1 SM0 TX / SM1 RX `DIO1`/`DIO2` continuous FSK shifters (`13` insns) | H5, H7 | safety-critical | 1 | `pio/sx1276_fsk_bitstream.pio` `sx1276_fsk_tx`, `sx1276_fsk_rx` |
| `src/drivers/sx1276_regs.h` | SX1276 register map, OEM hard ceilings (`10 s`/`100 ms`), `+20 dBm` `99x` cooldown & Table 7 bounds | H5, H7 | safety-critical | 1 | `src/drivers/sx1276_regs.h` `clamp_tx_duration_us`, `fsk_table7_valid` |
| `src/drivers/sx1276_core.h` | Shared SX1276 core interface, `RegVersion`/`Frf`/`PA`/`OCP`/`ImageCal` & OEM TX safety gate | H5, H7 | safety-critical | 1 | `src/drivers/sx1276_core.h` `sx1276_core_tx_begin` |
| `src/drivers/sx1276_core.cpp` | Checked SPI writes, `915 MHz` `ImageCal`, `Sleep` modem switch & un-bypassable cooldown/kill arm | H5, H7 | safety-critical | 1 | `src/drivers/sx1276_core.cpp` `sx1276_core_tx_begin`, `sx1276_core_tx_end` |
| `src/drivers/sx1276_lora.h` | Clean-slate SX1276 LoRa packet modem interface | H5, H7 | safety-critical | 2 | `src/drivers/sx1276_lora.h` `sx1276_lora_send_start_status` |
| `src/drivers/sx1276_lora.cpp` | LoRa TX/RX state, `R-35` Standby writes, Errata `2.1`/`2.3` & hard TX timeout enforcement | H5, H7 | safety-critical | 2 | `src/drivers/sx1276_lora.cpp` `sx1276_lora_send_poll` |
| `src/drivers/sx1276_fsk.h` | Clean-slate SX1276 Continuous FSK/GFSK & `OOK` (`S51`) modem interface | H5, H7 | safety-critical | 2 | `src/drivers/sx1276_fsk.h` `sx1276_fsk_validate_config` |
| `src/drivers/sx1276_fsk.cpp` | Continuous FSK TX/RX stream, `DS Table 7` guard & `§3.6(1)` Part 15 power lock | H5, H7 | safety-critical | 2 | `src/drivers/sx1276_fsk.cpp` `sx1276_fsk_start_tx_stream` |
| `include/rocketchip/radio_top_edge.h` | Companion header of `sx1276_{lora,fsk}.h`, `phy_signal_bridge.h`, and `prox_link_session.h`: the radio top-edge types (MODE, TRANSMIT, MODULATION, carrier and lock signals) | H5, H7 | safety-critical | 2 | included by `src/drivers/sx1276_lora.h` and `src/starcom_adapt/phy_signal_bridge.h` |
| `src/starcom_adapt/bearer_timing.cpp` | Builds `MacMib` timers (`Maximum_Failed_Token_Passes`, `Drop_Carrier_Duration`, `Reconnect_Wait_Duration`, `Carrier_Loss_Timer_Duration`) from `BearerTimingProfile` | H7 | safety-critical | 2 | `bearer_timing.cpp` `build_prox_mib`, `flight_mac_mib` |
| `src/starcom_adapt/bearer_timing.h` | `BearerTimingProfile` (`lora_bearer_timing`, `fsk_stub_bearer_timing`), `compute_mac_windows`, `derive_max_failed_token_passes` | H7 | safety-critical | 2 | `bearer_timing.h` |
| `src/starcom_adapt/phy_signal_bridge.cpp` | `211.1-B-4 §3.2` `CARRIER_ACQUIRED` / `SYMBOL_INLOCK_STATUS` bridge and `Controls` translation driving MAC carrier-loss timeouts | H7 | safety-critical | 2 | `phy_signal_bridge.cpp` `phy_bridge_tick`, `phy_bridge_follow_transmit` |
| `src/starcom_adapt/phy_signal_bridge.h` | Companion header of `phy_signal_bridge.cpp` | H7 | safety-critical | 2 | interface of `phy_signal_bridge.cpp` |
| `src/starcom_adapt/comm_catalog_map.cpp` | LoRa catalog ↔ `MacCommValue` / `SET PL EXTENSIONS` codec for hail and `COMM_CHANGE` presets | H7 | safety-critical | 2 | `comm_catalog_map.cpp` `comm_value_for_catalog_idx`, `catalog_idx_from_pl_ext` |
| `src/starcom_adapt/comm_catalog_map.h` | Companion header of `comm_catalog_map.cpp` | H7 | safety-critical | 2 | interface of `comm_catalog_map.cpp` |
| `src/active_objects/ao_radio.cpp` | TX timeout handling | H5, H7 | safety-critical | 2 | `src/active_objects/ao_radio.cpp` |
| `src/active_objects/ao_radio_fsk.cpp` | Continuous FSK C&S TX/RX stream bridge, PIO2 SM3 timeout recovery & carrier hold | H5, H7 | safety-critical | 2 | `src/active_objects/ao_radio_fsk.cpp` `ao_radio_fsk_start_tx`, `ao_radio_fsk_poll_tx`, `ao_radio_fsk_poll_rx` |
| `src/active_objects/ao_radio_fsk.h` | Companion header of `ao_radio_fsk.cpp` (`RadioFskBridge` static-BSS layout) | H5, H7 | safety-critical | 2 | interface of `ao_radio_fsk.cpp` |
| `starcom/src/ccsds/mac.cpp` | token pass (turnaround) failures: `maximum_failed_token_passes` | H7 | safety-critical | 2 | `starcom/src/ccsds/mac.cpp:599` |
| `starcom/include/starcom/ccsds/mac.h` | `maximum_failed_token_passes` | H7 | safety-critical | 2 | `starcom/include/starcom/ccsds/mac.h:135` |
| `src/safety/rf_link_health.h` | forced-ACQ / `rf_next_state` (the acting lost-link failsafe). `rf_deadman_fired` at 202 is test-only and is not the flight caller | H7 | safety-critical | 2 | `rf_next_state` at 148; `handle_tick` uses it at `ao_rf_manager.cpp:249` |
| `src/active_objects/ao_rf_manager.cpp` | 10 Hz tick: `rf_charge_miss_slot`, `rf_next_state`, `transition_to_acq(..., "forced")` | H7 | safety-critical | 2 | `handle_tick` at 217–251; tick armed at 271 and dispatched at 278–279 |
| `src/active_objects/ao_rf_manager.h` | RF manager interface | H7 | safety-critical | 2 | interface for the tick and state |
| `src/active_objects/ao_radio.h` | Companion header of `ao_radio.cpp` | H5, H7 | safety-critical | 2 | interface of `ao_radio.cpp` |
| `src/active_objects/ao_radio_qstate.h` | Companion header of `ao_radio.h`: the AO_Radio QEP state enum (`RadioAoQState`) and the follow table (`radio_ao_next_qstate`) that decide idle, tx, rx or retune | H5, H7 | safety-critical | 2 | included by `src/active_objects/ao_radio.h:19` |
| `src/active_objects/radio_gen/RadioTransceiver.c` | STARS-generated QEP HSM dispatch handlers for `AO_Radio` (CCSDS 211.1-B-4 Tables 3-2 & 3-3) | H5, H7 | safety-critical | 2 | `tools/stars_radio/RadioTransceiver.plantuml` |
| `src/active_objects/radio_gen/RadioTransceiver.h` | STARS-generated `RadioTransceiver` state enum and QEP state handler declarations | H5, H7 | safety-critical | 2 | included by `src/active_objects/radio_hsm/radio_hsm_run.c` |
| `src/active_objects/radio_gen/StatechartSignals.h` | STARS-generated signal enum for `RadioTransceiver` (`EV_CONTROLS_SIG`, `EV_TX_REQ_SIG`, `EV_CONFIG_REQ_SIG`, `EV_RETUNE_DONE_SIG`, `EV_TICK_SIG`) | H5, H7 | safety-critical | 2 | included by `src/active_objects/radio_gen/RadioTransceiver.h` |
| `src/active_objects/radio_hsm/RadioTransceiverImpl.h` | Inline bridge from STARS-generated `RadioTransceiver` callbacks to `RadioHsmHooks` | H5, H7 | safety-critical | 2 | included by `src/active_objects/radio_gen/RadioTransceiver.h` |
| `src/active_objects/radio_hsm/radio_hsm_run.h` | Public opaque C facade over `RadioTransceiver` isolating signal namespaces | H5, H7 | safety-critical | 2 | included by `src/active_objects/ao_radio.h` |
| `src/active_objects/radio_hsm/radio_hsm_run.c` | QEP constructor, seed, and event dispatcher for `RadioTransceiver` | H5, H7 | safety-critical | 2 | `src/active_objects/radio_hsm/radio_hsm_run.c` |
| `include/rocketchip/radio_config.h` | Radio settings the TX path reads | H7 | safety-critical | 2 | eval doc G3 |
| `include/rocketchip/radio_config_table.h` | Rate table the TX timeouts use | H7 | safety-critical | 2 | eval doc G3 |
| `include/rocketchip/fsk_catalog_gen.h` | Generated 8-rate FSK catalog (`tools/fsk_catalog/gen_fsk_catalog.py`), DS Table 7 & `§3.6(1)` Part 15 power bounds | H7 | safety-critical | 2 | `include/rocketchip/fsk_catalog_gen.h` `kFskCatalogTable` |

The rest of link-state numbers, Prox-1, and COP-P framing carry or display information and do not command. They are in `[not-safety-critical]` because nothing in them arms, deploys or aborts (the NASA 4.2 test), not because of an 882E category. They are still graded SwCI 3 or 4 and not dismissed.

## Tier 7. Board and role selection

Pins (including pyro pins), board headers, and job (role) headers. Tag: safety-critical. 882E: 1 Autonomous. Hazards: H1, H2 (wrong pyro pin or wrong role image).

| File | Why (what it does) | Hazard | Tag | 882E | Evidence |
|---|---|---|---|---|---|
| `include/rocketchip/board.h` | board selection | H1, H2 | safety-critical | 1 | `include/rocketchip/board.h:11` |
| `include/rocketchip/board_feather_rp2350.h` | vehicle pins incl. pyro | H1, H2 | safety-critical | 1 | `include/rocketchip/board_feather_rp2350.h:52: kPyroDroguePin = 12` |
| `include/rocketchip/board_fruit_jam.h` | station pins | H1, H2 | safety-critical | 1 | `include/rocketchip/board_fruit_jam.h:25` |
| `include/rocketchip/board_pico2.h` | pins; no current image (eval F4). `ninja -t deps` of all four builds, 2026-12-02: 0 hits | H1, H2 | safety-critical | 1 | `include/rocketchip/board_pico2.h:24` |
| `include/rocketchip/board_tiny_2350.h` | pins | H1, H2 | safety-critical | 1 | `include/rocketchip/board_tiny_2350.h:22` |
| `include/rocketchip/i2c_strap.h` | I2C strap/pin config | H1, H2 | safety-critical | 1 | `include/rocketchip/i2c_strap.h:2` |
| `include/rocketchip/job.h` | role (job) selection | H1, H2, H3 | safety-critical | 1 | `include/rocketchip/job.h:44` |
| `include/rocketchip/job_vehicle.h` | vehicle role constants | H1, H2, H3 | safety-critical | 1 | `include/rocketchip/job_vehicle.h:13` |
| `include/rocketchip/job_station.h` | station role constants | H3 | safety-critical | 1 | `include/rocketchip/job_station.h:14` |
| `include/rocketchip/job_relay.h` | relay role constants; no current image (eval F4). `ninja -t deps` of all four builds, 2026-12-02: 0 hits | H3 | safety-critical | 1 | `include/rocketchip/job_relay.h:12` |

## Listed until the link-time check exists: DEV_MODE inject code (Nathan 2026-12-01)

**Decision by Nathan.** These symbols must be absent from field images. Until a link-time check proves that, they stay on the list. Tag: safety-critical. 882E: 1 Autonomous. Hazards: H3, H1, H2 (inject can dispatch SIG_ARM and flight events).

| File | Why (what it does) | Hazard | Tag | 882E | Evidence |
|---|---|---|---|---|---|
| `src/safety/fault_inject.cpp` | inject: can dispatch SIG_ARM | H3, H1, H2 | safety-critical | 1 | `src/safety/fault_inject.cpp:101` |
| `src/safety/fault_inject.h` | interface | H3, H1, H2 | safety-critical | 1 | `src/safety/fault_inject.h:2` |
| `src/safety/station_fault_inject.cpp` | station inject | H3 | safety-critical | 1 | `src/safety/station_fault_inject.cpp:2` |
| `src/safety/station_fault_inject.h` | interface | H3 | safety-critical | 1 | `src/safety/station_fault_inject.h:2` |
| `src/safety/inject_arm_gate.cpp` | runtime gate for inject | H3 | safety-critical | 1 | `src/safety/inject_arm_gate.cpp:53` |
| `src/safety/inject_arm_gate.h` | interface | H3 | safety-critical | 1 | `src/safety/inject_arm_gate.h:2` |

**Measured, for information only (2026-12-02 12:16 CST, tree `a990f562`; the firmware sources equal `e8214dff`).** Inject code is present in `ROCKETCHIP_DEV_MODE=OFF` images today. It is gated only at run time by test mode, not removed at build time. Method: `arm-none-eabi-nm` on each object file, then each defined symbol looked up in the linked ELF. Results, in the vehicle and the station OFF images (the DEV_MODE ON images are the same):

| File | Symbols the object defines | Present in the OFF ELF (vehicle / station) |
|---|---|---|
| `fault_inject.cpp` | 14 | 14 / 14 |
| `station_fault_inject.cpp` | 7 | 7 / 7 |
| `inject_arm_gate.cpp` | 12 | 11 / 9 |

`CMakeLists.txt:479–480` lists the inject sources unconditionally, and `ROCKETCHIP_DEV_MODE` guards nothing in them. This is why the six files stay on the list. No script or guard was built for it: that work resumes at `AGENT_WHITEBOARD.md` line 193, "First-flight prod strip of test/inject (2026-08-23)". Pre-commit now cross-compiles both roles with `ROCKETCHIP_DEV_MODE=OFF` (`build_flight_field/`, `build_station_flight_field/`).

## q-menu debug gating (RESOLVED 2026-12-14, `c8d60583`)

Resolved in Post-Item-4 Safety PR 2 (`c8d60583`):

- `src/cli/cli_menus.h` wraps `[main] -> q` and the entire `MenuId::kDebug` submenu (for both Vehicle and Station) inside `#if defined(ROCKETCHIP_DEV_MODE)` (verified by `test_cli_engine_field`: `kVehicleItemCount == 38u`, zero `MenuId::kDebug` entries).
- `src/cli/cli_actions.cpp` wraps all `kDebug*` action handlers and dev-only debug headers in `#if defined(ROCKETCHIP_DEV_MODE)`, and gates Vehicle `debug o` (`ActionId::kForceTxTimeout`) behind the runtime `v` toggle (`inject_allowed()`).
- `src/cli/cli_menus.h` remains in `[isolate:safety-critical]` because it still defines the live field-image `MenuId::kFlight` (`ARM`/`DISARM`/`ABORT`/`RESET`) table.

| File | Why | Hazard | Tag | 882E | Evidence |
|---|---|---|---|---|---|
| `src/cli/cli_menus.h` | vehicle and station CLI menu tables (defines live `MenuId::kFlight`; `MenuId::kDebug` gated behind `ROCKETCHIP_DEV_MODE`) | H3, H5, H7 | safety-critical | 1 | `src/cli/cli_menus.h` (`kFlight` lines 53–69; `kDebug` `#if ROCKETCHIP_DEV_MODE` lines 71–96) |

`src/cli/rc_os_debug.cpp` (ESKF live readout only) is out. (`src/cli/cli_keymap.h` retired `2026-12-23`.)

## Proof-producing scripts (process and assurance only)

**Decision by Buzz.** These are host scripts, not vehicle safety-critical software under NASA section 4.2. A bug here can make a bad image look benched. They stay in this document as process and assurance files, not as section 4.2 safety-critical flight code. They are in the `[gate]` section of `scripts/ci/firmware_paths.txt`, not in `[isolate:safety-critical]`.

| File | Why (what it does) | Evidence |
|---|---|---|
| `scripts/flash_elf_halt_write.py` | writes the flash record the gate trusts | `scripts/flash_elf_halt_write.py:153` |
| `scripts/radio_link_bench.py` | writes the 12/12 bench note | `scripts/radio_link_bench.py:1053` |
| `scripts/ci/pre_push_gate.py` | the gate | `scripts/ci/pre_push_gate.py:1274` |
| `scripts/ci/bench_record.py` | writes the bench record note | added in the same commit as this document |

## Out of the safety list (resolved borderline)

| File(s) | Decision | Why |
|---|---|---|
| `src/cli/rc_os_debug.cpp` / `.h` | out | ESKF live readout only (`cli_debug_start_eskf_live`). Read-only. Not useful to a typical user; will sit behind DEV_MODE with other debug readouts. |
| `src/starcom_adapt/nav_sdu.cpp` / `.h` | out | Downlink nav telemetry pack/unpack. Not the GPS path into the ESKF; it packs data for the downlink only. |
| Other `src/logging/*` (ring_buffer, log_decimator, flight_table, flight_download; `psram_init` is in Tier 3) | out (mission-critical) | Log payload will not fire a pyro. 882E 4 or 5. Flash writer/timing stays in Tier 4. |
| Link-state numbers, Prox-1, COP-P framing other than FARM-P accept and the receive path | out (does not command; graded SwCI 3 or 4, not dismissed) | Bookkeeping that does not command. Forced-ACQ is in Tier 6. FARM-P accept and the receive path are in Tier 2. |
| `src/safety/station_phy_scan.h` | out | Station-only late-join PHY scan (header comment lines 4–8). Not on the vehicle. |
| `include/rocketchip/linker_symbols.h` | out | No repo linker script. Header only names toolchain symbols. |
| `src/active_objects/radio_tx_force.h` | out (DEV_MODE only) | Forced TX timeout latch for the debug `o` item. Only DEV_MODE images build it (`scf_graph.py`, 2026-12-02). Same rule as the other dev-only debug items (`j`, `n`, `o`): not in field images, so not on the list. |
| `src/active_objects/radio_post_tx_lock.h` | out (DEV_MODE only) | Counters and a log line for receiver status right after our own transmit (W2b (d), bench tooling). It only reads the modem sample `ao_radio.cpp` already polls and prints a line; it commands nothing. Only DEV_MODE images build it, so it is not in field images. |

### Not safety-critical: the `[not-safety-critical]` section (104 files)

`scripts/ci/firmware_paths.txt` lists each of these as an exact path, with the reason above each group. The check in `check_elf_paths.py` requires every compiled file in exactly one of the two sections. Grouping and reasons:

| Group | Reason | Flag |
|---|---|---|
| Build identity and version stamping (`rc_version.cmake`, `RC_VERSION`, the `*.h.in` version files, `STARCOM_VERSION`, `starcom_version.cmake`) | No flight function. The build ID and bench key hash them through `[elf]`. | |
| `src/diag/*` except `tick_skip` and `qf_tick` | Read-only counters and bench probes. | |
| `src/logging/*` payload and tooling, `pcm_frame.h`, `psram_check_policy.h` | Mission-critical, cannot fire a pyro or stall the tick. `flash_scratch` is a test affordance compiled out by default. | `psram_check_policy.h` decides whether the PSRAM check counts toward Go/No-Go; review |
| `telemetry_state.h`, `time_sync.h`, `vehicle_met.h` | Carry or display information on the downlink or the display; none of them arms, deploys or aborts. | `telemetry_encoder.*` moved to Tier 2 and `rfm95w_airtime.cpp` to Tier 6 (2026-12-02) |
| `starcom_adapt` Prox-1 files, `nav_sdu.*`, `starcom_diag_events.*`, `sc_air.h` | Link state and `[SC]` diagnostic event ring; bookkeeping that does not command. | |
| Starcom COP-P/USLP framing, FEC, adapters, `expected.hpp` | Framing and coding that do not command. `uslp.cpp` is compiled into the uplink path (`copp.cpp:597–599`) but off while firmware never calls `coppInitUslp`; `space_packet_service.*` is included by no firmware file. | `uslp.cpp` joins Tier 2 if enabled (that needs an edit to `byte_pump.cpp:585`, Tier 2) |
| Display helpers (`notify_backend_audio.cpp`, `prearm_fail_ticks.h`, `starcom/include/starcom/adapters/link_notify.h`, `src/starcom_adapt/rf_signal_scale.h`) | They animate, scale signal margin, or name patterns for the ARM-display files in Tier 2 (`status_led.*`, `notify_resolver.h`, `notify_intents.h` and `rgb_led_animate.h` moved to Tier 2 on 2026-12-02). | Review: re-review `notify_backend_audio.cpp` when audio gets built (its ARMED tones are `[[maybe_unused]]` today) |
| `baro_dps310_limits.h` | Test-only, not in the flight image: no flight build includes it (`ninja -t deps` of both flight builds, 2026-12-02). Only `test/test_sensor_logger.cpp:27` and the scratch tool `tools/scratch/tiny2350_bringup/tiny2350_bringup.cpp:36` include it; `test_baro_poll.cpp:253` and `dps310_poll.h:23` are comments. | Open question: the flight baro path has no plausibility limits (eval F4, `SAFETY_CRITICAL_FILES_EVAL.md:173–175`). It was a Tier 1 row until 2026-12-02 |
| Station idle poll and output mode, `rc_os_debug.*`, `rc_debug.h`, `linker_symbols.h`, `station_phy_scan.h` | Station-only, debug, or toolchain names. | |
| `radio_tx_force.h`, `radio_post_tx_lock.h` | DEV_MODE only: not in field images. | |

## Not found / notes

- No repo linker script: the build uses the SDK default memmap.
- `starcom/` is tracked in this repo. It is not a submodule.
- Before this list, `scripts/ci/firmware_paths.txt [isolate:safety-critical]` held 6 entries (action_executor, flight_actions, ao_flight_director, pyro_edge_logger, backup_timer.pio, guard_*). On 2026-12-01 it held 171 exact paths, the same as the tables then. It now holds 227 entries (see the Summary).
- Some files are also in another isolation class: `cmd_sdu.*`, `rfm95w.*`, and `ao_radio.cpp` in `[isolate:radio-adapter]`, and `mac.cpp` / `mac.h` in `[isolate:turnaround]`. The safety-critical rule (a push of its own) applies to them.
- `ROCKETCHIP_DEV_MODE` defaults to ON in `CMakeLists.txt:14–16`. Field images must pass OFF.

## Build-failing check for an unclassified new source file (built 2026-12-02, PRELIMINARY)

Steps 1 to 4 are built: the `[not-safety-critical]` section, the check in `scripts/ci/check_elf_paths.py` (messages `NOT CLASSIFIED` and `IN BOTH SECTIONS`), pre-commit Gate 4 (it also runs when the list or the checker is staged), and the host tests in `scripts/test_check_elf_paths.py`. The pre-push gate runs the check again on the bench worktree build. Step 5 is built as `scripts/audit/scf_graph.py` (2026-12-02, host test `scripts/test_scf_graph.py`). It is not in pre-commit.

1. Add every firmware source to one of two sections of `scripts/ci/firmware_paths.txt`: `[isolate:safety-critical]` (with a `# tier N` comment per group) or a new `[not-safety-critical]` section. Same entry forms as today (exact path, dir/, prefix*).
2. Extend `scripts/ci/check_elf_paths.py` (it already fails the build when a file the flight build used is not in `[elf]`): for every repo file the flight build compiled (from the depfiles it already reads), fail if the file matches neither section, and fail if it matches both. Message names the file and says to add it to one section.
3. Run it where check_elf_paths runs today (post-build in the flight presets and in pre-commit), so a new .cpp/.h cannot reach a flight image unclassified.
4. Host test: a fake depfile with one unclassified path -> exit 1; classified -> exit 0; in both -> exit 1.
5. When the include/link-graph script exists, it reports any file that the graph says reaches a Tier 1-7 file but is in `[not-safety-critical]`; that is a review flag, not a build failure, until Nathan marks it active. The script also lists each `[isolate:safety-critical]` file that directly includes a `[not-safety-critical]` file.
