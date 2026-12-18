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
2. **Cross-context handoff** - Notes for future Claude sessions when context is lost
3. **Work-in-progress tracking** - Track incomplete tasks spanning multiple sessions
4. **Hardware decisions pending** - Flag items needing user input before code changes
5. **Deferred items** - Active intent kept visible until acted on (and then erased - see header rule)

## Active Workstreams

Short index of live parallel work that `git worktree list` alone may not explain (unpushed work, cross-host work, or claimed `R-NN` fixes).

> **Owner-only delete rule:** Only the owning agent or Nathan may remove a row from this table. Do **not** erase another agent's row during a cleanup or wrap pass.

| Owner | Branch / Worktree | Scope / PRs | Status | Updated |
|---|---|---|---|---|

## Open

### Post-FSK Field & Bench Follow-Ups (2026-12-17, bumped off archived FSK overhaul plan)

Bumped off `docs/plans/historical/FSK_BITSTREAM_PICS_OVERHAUL_PLAN_2026-12-16.md` by owner decision (`2026-12-17`); all non-field software, hardware bench, PICS, and documentation items on that plan are closed. Remaining items to be done:

- **Outdoor `T1` range walk & `T9` RHCP polarization roll check (`211.1-B-4 4` / `X78`):** Fit on-hand `915 MHz` RHCP antennas and run unlicensed field range/roll measurements (`§15.249` `2–4 ksym/s` + `§15.247(a)(2)` `LoRa BW500` `+17 dBm` per `OD-2`) toward `5.0 km` L3; record real attenuation/fading margins against `standards/RF_COMPLIANCE.md` estimates (`B-U11`). (`+17 dBm` fast FSK `16..256 ksym/s` field tests await amateur license + Part 97 inter-turn/session-end callsign ID + `660 s` soak per `K4`, and Central TX sits clear of `§97.303(n)(2)`.)
- **Optional Teensy 4 wire `DCLK` rate-stability/offset capture (`211.1-B-4 6.3–6.4` / `X82–X83`):** Pending jumper wires to `tools/teensy_fsk_capture/` (`§3.4.1` XTAL drift `< 13 ppm` is already verified in `docs/reports/2026-12-16_fsk-stage0-b3-fei-soak.md`, and live RF closes `2..256 ksym/s`, so this is strictly PICS paperwork).

Active work before first flight. The AO / QEP row sets the run order.

### AO / QEP order: settle before FSK work (2026-10-11, Council 2026-10-21)

Source: `docs/reports/2026-10-11_goddard_ao_qep_audit.md`. Suggestions only; Nathan decides the split before any FSK pivot code.

- **Before the pivot:** ESKF rate measured 2026-10-14 (R-33): about 116 Hz with USB connected and with USB gone. Council the same day: leave the filter in place through the FSK bench. The 200 Hz label is IMU-poll/5 from Stage 5, not a dynamics requirement, and the live ~4.6 ms body does not fit a 5 ms period. A still-board debug `s` measured predict at 246 µs average inside a 4685 µs full tick. New FSK FIFO service runs from the DIO interrupt.
- **Council outcome (2026-10-21, Nathan took both split picks):** order is Standby-before-write patch now -> measure flash stall -> driver rewrite + QEP states on LoRa -> byte_pump split in its own sitting -> FSK. Rewrite: read-back + error return on every register write, RegOcp OcpTrim 17 (140 mA) for +20 dBm, LowDataRateOptimize computed from SF and BW (symbol > 16 ms) on both ends, airtime formula fixed separately for CR other than 4/5. States: rx, tx, applying-with-revert-watch; COP-P stays in `copp.cpp`; persisting moves to the flash owner. Chart: PlantUML only with a test against the transition table. Flash: one owner, writes only while disarmed, nothing stalls ARMED to landing; open question is a RAM ring for the flight log. Config: two-phase commit (apply, revert unless ground confirms within T, persist after confirm). Reboot keeps the last confirmed config; the no-link-within-T fallback to a link-safe config runs only when the vehicle wakes in a ground state, never in flight; the station re-acquires by alternating between last-confirmed and link-safe. Link-safe config: a fixed pre-agreed channel/rate modeled on Prox-1 hailing (211.0-B-6 §6.2.4.15-16, Annex C), not book hailing, which needs carrier acquisition the phase 1 hardware (RFM95) cannot do; continuous FSK at zero deviation is only an approximate carrier, an FSK-pivot idea; in-session link loss re-hails without resetting FOP-P/FARM-P (E80/E82, §1.5.1.2), so COP-P counters survive a fallback. Keeping the last confirmed config across an in-flight reboot is our own rule; Prox-1 has no reboot clause (Duke, 2026-10-21). FSK: 64-byte FIFO (~10 ms at 50 kb/s) needs its RX/refill path in SRAM or a PIO/DMA ring; DIO1 ISR only reads IRQ flags, timestamps and posts. Host tests to add: COP-P PLCW repeat, nonzero sync timeout, command resend, and COP-P sequence numbers surviving apply/confirm/revert. Datasheet figures, not measured.
- **Anytime (not during a bench run):** QP 8.1.3 to 8.1.5 (re-vendored files).
- **After the pivot:** station GPS poll to core 1; paywall re-check (below).

### Refactor planning inputs (items 3+4, Nathan 2026-11-27)

**Refactor planning inputs (items 3+4, Nathan 2026-11-27).**

- **STARS.** STARS (JPL origin, now https://github.com/fprime-community/STARS, Apache-2.0) is a Python tool that takes PlantUML statecharts as input and generates C, Quantum Framework QF (C, not C++), C++, or F' code. So the planned PlantUML chart for the driver/QEP states can be the generating source, not only a diagram checked by a test. Starcom core state machines stay plain table-driven C++ with no QP dependency (`starcom/CONTRIBUTING.md`), so STARS QF output can drive only the Rocket Chip AO side; STARS C++ output is a candidate for Starcom. Current STARS has no Promela or Python-simulator output. Evaluate in the refactor planning pass (moved from after-pivot). Earlier record: `docs/decisions/QP_C_VS_QP_CPP_2026-09-07.md` (2026-10-11 re-evaluation ask).
- **EDS chosen as the path (Nathan 2026-11-27).** CCSDS Electronic Data Sheets (876.0-B-1, current) is the single source for packet and interface definitions. XTCE (660.0-B-2) for the ground (Yamcs/oMCT) is generated from it. 870.0-G-1 (Green Book, Mar 2024, current per Duke) is informational, not binding; the binding standard is 876.0-B-1. 870.0-G-1 itself describes EDS transformed into XTCE at the ground link (Duke). The planning pass confirms EDS beats the current hand-written packet definitions before adoption is final (Duke). EdsLib (nasa/EdsLib, Apache-2.0) implements a subset of 876.0, with no PICS and no XSD validation (Duke/Goddard). CCDD's EDS/XTCE import/export carries only structure and command tables and reliably reads only CCDD-exported files (CCDD issue #94), so the EDS-to-XTCE step would be our own generator, likely one more Lua script in EdsLib's generator chain (Goddard). Open: EdsLib's one malloc versus the no-heap rule, C++20 fit, and that generator.

### Needs rework: legacy modules to rewrite (Nathan, 2026-10-21)

Modules to rewrite from scratch rather than patch. Add rows as they turn up.

- **RFM95/SX1276 driver** (`src/drivers/rfm95w.*`): writes config registers while in RX (datasheet Rev 4 p.38 needs Sleep/Standby/FSTX), airtime math assumes CR 4/5 with LDRO off, setters return nothing and never read back, validation spread over 3 layers, 3 packet-done paths, `RegOcp` never set. The link-loss revert (`tick_symmetric_revert`) only compiles with `ROCKETCHIP_RADIO_PERSIST`, which is off and broken (CW-B39-01), so it is not live. The +/-6 dB per-command power rule had no datasheet or FCC basis; removed 2026-10-21 on `grok/tx-power-clamp` (`7abfea14`; no host test yet proves a single 2-to-17 dBm SET is accepted; `dispatch_set_radio_config` is not in the host build). Until the rewrite, the 2-17/20 dBm range check is the only live power guard. Overlaps AO split option A (Radio mode flags to QEP states); sizing in the room 2026-10-21 (Buzz).
- **+20 dBm (from the old "+20 dBm limit cause" row):** since `7abfea14`, 18-19 dBm are rejected and +20 dBm is opt-in. `RegOcp` is never set, so +20 dBm on PA_BOOST would hit the default current limit; set OcpTrim 17 (~140 mA) in the rewrite, then bench-check output power (not measured). Datasheet limits: `docs/hardware/HARDWARE.md`, RFM95W / SX1276 PA limits. Boot applies `kDefaultRocketRadioConfig` at 2 dBm (frozen plan rev 2 still says 20 dBm). Open: is the 1% duty limit heating only, or can +20 dBm past it damage the chip another way? Source must be Semtech. Bench power stays 2 dBm until a field test.
- **RCOS CLI menu system** (`src/cli/cli_menus.h`, `src/cli/rc_os*`, `src/active_objects/ao_rcos.cpp`): full menu UX and dispatch overhaul deferred until after the FSK pivot (Nathan, 2026-12-10). Pre-FSK Item 4 Step 4.5 performs structural file splits (`rc_os_commands.cpp` screens + `cal_ui_wizard` extraction from `ao_rcos.cpp`) and surfaced code cleanups only.
- **Calibration Manager** (`src/calibration/*`): overall functional calibration rework deferred until after the FSK pivot (Nathan, 2026-12-10). Pre-FSK Item 4 Step 4.6 performs structural file splits separating Tier 1 apply, Tier 4 flash storage, and solvers only.
- **ESKF and IMU fusion evaluation & modernization (`src/fusion/*`, `src/drivers/icm20948*`; see `docs/PROBLEM_REPORTS.md` `R-59`):** Active reminder (Nathan, 2026-12-13) to evaluate the older ESKF and IMU fusion code for newer techniques: add multi-column vector-`H` Bierman support (`ud_factor.cpp` / `eskf_meas.cpp`) with full `3×3` attitude Jacobian `H_att = [R(q)^T * B_earth]_x` for tilt-free 3-axis mag fusion (removing the `60°` Euler tilt reject and resolving `R-59`), and review older IMU/ESKF assumptions in a dedicated post-FSK PR.

### COP-P open checks from the LoRa baseline (unverified) (2026-10-21)

1. **PLCW repeat:** confirm the firmware re-sends the PLCW on a timer per PLCW_Repeat_Interval (CCSDS 211.0-B-6 Annex C). Lost ACKs depend on it.
2. **SYNCH_TIMER = 0** (`starcom/include/starcom/ccsds/copp.h:43`, never expires): `copp_sync_loss` is unmeasured, and lost Sequence Controlled frames are resent with no backoff.
3. **Command resend untested:** the baseline sent only Expedited traffic, so `copp_rtx=0` does not prove resend works. Folds in: DISARM got no ack in the push-gate soaks, plus Duke's note on it (unchecked); station stuck at ABORT (seen again after the 2026-10-21 bench).
4. **"Lock" never goes stale (code-read, 2026-10-19):** every "lock" is `fop.plcw_heard && mac_mode == active` (`ao_telemetry.cpp` `peer_plcw`); `synch_timeout = 0` in `src/starcom_adapt/byte_pump.cpp`; vehicle `t` and RC_OS text (`rc_os_commands.cpp`, `ao_rcos.cpp`) print "lock" with no freshness check (only the pad RF Link row adds `rf_live`). Seen 2026-10-19: station USB died, vehicle TX froze, vehicle still said lock. To do: rename to "COP-P sync", nonzero `synch_timeout` (a multiple of station PLCW_Repeat_Interval), start the timer on silence too, drop the indicator on expiry. Prox-1 reading (Duke): `starcom/AGENT_WHITEBOARD.md`, "COP-P sync indication".

### Power SET reject codes on hardware (2026-10-21)

Two-board soak of `7abfea14` done (baseline report, "Push-gate soaks (2026-10-21)"). The SET replies (2-17 accept, reject codes, +20 opt-in) cannot be benched on this firmware: the station only steps 2 dBm presets, and MAVLink returns UNSUPPORTED. Needs Nathan's pick: a station power SET command, or a test build with a non-2 dBm preset. The test script for the SET command (`scripts/power_set_check.py`) was never committed and was deleted 2026-10-31; rewrite it if the SET command is picked.

### Bench items waiting on Nathan

Detail: `docs/plans/FSK_PIVOT_PLAN_2026-10-08.md`.

- H6 part 1 (never ran): plan §9.4 check 2 — boards at a fixed distance at desk power (§5, 2 dBm), log RSSI with the antenna outside and inside the airframe. This cannot tell detuning from blockage and does not measure VSWR. §9.4 check 1 (NanoVNA sweep with the antenna in the airframe) waits for a VNA and the airframe. Needs Nathan's go.
- P36 part 1 (never ran): Nathan holds KB2040 BOOT while the gusmanb v6.0.0.1 UF2 enumerates (plan §6, §9.3 P36; analyzer pick is D11, Appendix B.3.1). Needed before any capture.
- H1 DIO-state test (never ran): analyzer capture of DIO1 / DIO2 / DIO5 through reset, setup and each mode (plan §7.3, §9.3 H1, Appendix B.6 S7). Tests whether the SX1276 drives DIO1 and DIO2 in every mode. Needs the DIO wires and P36 part 1. Needs Nathan's go.
- Fruit Jam full-station freeze: `docs/PROBLEM_REPORTS.md` R-34.

### clang-tidy config defects (PR-2 / PR-1b) (2026-10-29)

RC root `.clang-tidy` fixed in `f53e391c` (10 checks and `clang-analyzer-core` back on). Full config, 77 RC source files, clang-tidy 21.1.8: the restored checks show 778 warnings in 68 files (528 `misc-const-correctness`, 146 `hicpp-signed-bitwise`, 44 `modernize-deprecated-headers`, 32 `readability-avoid-const-params-in-decls`, 16 `clang-analyzer-core.FixedAddressDereference`, 9 `performance-enum-size`, 3 `cert-dcl50-cpp`). 9 of them are in pico-sdk headers (the analyzer ignores the header filter). The unused `src/drivers/*_legacy.{h,cpp}` files (`2,263` L) were retired in Step 4.8a. The commit gate (`scripts/audit/full_tree_clang_tidy.sh`) uses its own 4-check list, so these checks are not gated. Fixes go to the RC master audit. Log: `Documents\rc-audit-logs\RC_FULLTREE_rootcfg_f53e391c_v21.1.8.txt` (PC, not in the repo).

Both `.clang-tidy` files glue comments into `Checks:` (root: 10 checks off, Starcom: 13, plus 23 `clang-analyzer-core.*` silenced in both), and `HeaderFilterRegex` uses `/`, so Windows reports no header hits. Fix order: `starcom/docs/audits/STARCOM_AUDIT_2026-10-29.md`, Section 2 "Code-fix plan" (Grok Build on the PC; firmware tree, bench at push). The root fix (G2) changes only `.clang-tidy`. New RC findings go to the RC master audit. The old RC PASS lines stay as written (Nathan, 2026-10-30); the Starcom audit records which rested on checks that were off.

### Two JSF rules broken with no stated reason: braces and names (Nathan, 2026-10-30)

JSF 60/61 (braces on own lines) are mandatory "will" rules with no exception (JSF Rev C 4.2.1, AV Rule 5), but all code uses K&R, and `docs/audits/STANDARDS_AUDIT_2026-02-07.md:271-272` is a false PASS; the `standards/CODING_STANDARDS.md:63` camelBack override of JSF 45/51/52 gives no reason (`docs/audits/RULE_VERIFIABILITY_TRIAGE.md:466` says only "repo-owner authorized"); JPL C puts naming and formatting out of its scope and Power of 10 has no layout or naming rule (Goddard, checked against both texts), so JSF governs; MISRA not checked. After Starcom and `src/starcom_adapt/` change to JSF 60/61 (W2), Starcom and the rest of RC use different brace styles, and `src/starcom_adapt/` differs from the rest of `src/`, until the RC-wide change lands; this row tracks that known mismatch. `CODING_STANDARDS.md:56` ("accepted deviation FP-1"; FP-1 closed 2026-05-13) and `:97` ("`#pragma once` is a live deviation"; RC has none) are also out of date; note only for now, so `CODING_STANDARDS.md` needs a deeper review later. RC master audit item; Starcom W2 converts Starcom and `src/starcom_adapt/` now (Nathan, 2026-10-30) (`starcom/docs/audits/STARCOM_AUDIT_2026-10-29.md`, Section 2).

### Starcom coding tests and citations: notes from the sign-conversion fix (2026-10-30, Duke)

- `starcom/src/ccsds/conv.cpp` already cites `131.0-B-6 §4.3`. `starcom/tests/unit/test_coding.cpp` cites `131.0-B-6` section 4.3 / section 8.4 (B-5 3.3→B-6 4.3 convolutional; B-5 7.4→B-6 8.4 LDPC family, checked in 131.0-B-6 EC1). B-5 is superseded. 211.2-B-3 refers to 131.0-B-3. The values are the same in all three, so nothing on air changes.
- `test_conv_single_one` checks only the first output pair. The full 7-pair response would check both connection vectors (G1, inverted G2).
- No test checks that the PN sequence starts again after 255 bits (211.2-B-3 clause 3.4.5.2.9).
- Not a FAIL. Noted, not changed.

### Pre-commit hook positive controls + gaps (TODO) (2026-10-21)

Hook still works; no change now. Gaps found in a read-only inventory:
1. Silent skips: G2 (no clang-tidy or `build/compile_commands.json`), G3 (no `build_host`), G4 (python missing or classifier crash).
2. G1 matches only the literal `<stdio.h>` in `src/*.cpp`; G2 skips `src/cli/**` and all `.h` files.
3. The audit-cycle citation check (online) runs on every commit; candidate fix `ctest -LE audit-cycle`.
4. G3 and G4 build the working tree, not the staged snapshot.
5. No LF/BOM or CHANGELOG checks exist.
6. Stack-usage check (`scripts/analyze_stack_usage.sh`) still requires a `-fstack-usage` build and is not wired into the hook (the RP2350 Flash/SRAM ELF size check now runs in Gate 4 via `scripts/audit/check_elf_budget.py`).

Plan: scratch `git worktree add` at HEAD in a temp folder, configure the build dirs there, then one known-bad change per check (host-only; no boards).

### Bench script fixes

`baseline_lora.py` / `soak_two_board.py` bugs: `docs/reports/2026-10-20_buzz_lora_baseline.md`, "Open follow-ups". Scripts still usable via the raw logs. Off-repo bench files: `rc-bench-archive\baseline_lora_2026-10-20\` (bench_layout.jpg, T1-0_PROMPT.md, FLASH_PROMPT.md), `rc-bench-archive\plan_reorg_draft\CHANGES.md`, `rc-bench-archive\pushgate_8a80734d_2026-10-21\`, `rc-bench-archive\pushgate_41a304f5_2026-10-21\`.

`soak_two_board.py` run window (2026-10-30, Goddard): `delta_window_s` starts after the vehicle answers the start `t` and stops after the end key sequence, so it is about 1 s shorter than the span the counts cover. Take both marks at the same point (key sent, or answer seen).

`scripts/radio_link_bench.py` is on main (`1cca9e46`). The FSK plan cites it (GI8, FC-I5).

### Update the checklist: the push no longer needs the debug probe (Nathan, 2026-12-18)

Decision: the gate is right. The probe and OpenOCD are optional for a push (`269d192b`; `standards/HW_GATE_DISCIPLINE.md` Rule 5 already says so). `--bench` passed both roles with the probe unplugged on 2026-12-18. To do: remove or make optional `SESSION_CHECKLIST.md` item 5b, and fix the item 6 Path 1 text "OpenOCD serves only the gate's OpenOCD check". Also fix `docs/agents/DEBUG_PROBE_NOTES.md` "Pre-push `bench_sim`" ("It needs OpenOCD on `:3333`"). Both files are Hard-Protected: Nathan names each file before the edit.

### Bench issues (2026-12-05)

**Vehicle warm-reset NO-GO.** After a picotool warm reset, the vehicle IMU, baro, and ESKF can stay NO-GO for minutes. A second warm reset clears it. Seen twice on `flight-121ba5b2` on 2026-12-05. Rollback check on `24cb8890` is pending (Buzz).

### Bench power and the RSSI LED (Nathan, 2026-10-31)

At 2 dBm the station RSSI LED stays yellow, and run-to-run spread is wide on the same desk layout. Leaving out the blocked run below, the 60 s runs read -57 to -75 dBm, with up to 0.7% of packets short and 0 or 1 CRC errors. Decide whether 2 dBm is right for bench and soak runs (thin margins can catch real regressions) or should go up so normal drift does not read as a regression, as it did with the MAC split on 2026-10-30. Also check the two yellow thresholds, which disagree: the LED goes yellow below -70 dBm (`src/drivers/ws2812_status.cpp`), the dashboard below -80 dBm (`src/cli/rc_os_dashboard.cpp`). The -82 dBm run (e835d47a, 2026-10-31) had a plastic tub of PCBs and a Mylar anti-static bag on the vehicle antenna (2.8% of packets short, 5 CRC errors); with them removed the same build read -57 dBm, 409 sent, 407 heard, 0 CRC. So check the desk is clear before reading anything into a weak run. The low power is what caught it: at high power the blocked antenna would still have looked like a clean link (Nathan, 2026-10-31). Not urgent; after the audit fixes.

**Indoor weak-link test idea (Nathan, 2026-10-31).** The blocked run suggests a cheap repeatable way to test a worse link indoors: a Mylar anti-static bag (plus a tub of PCBs) near the vehicle antenna cost about 25 dB (-57 vs -82 dBm). Before using it on purpose, check it is safe: (1) a detuned or shielded antenna reflects transmit power back into the RFM95/SX1276 PA; check the Semtech datasheet for its VSWR/mismatch limit, and only do it at 2 dBm until that is settled, never at high power; (2) the bag's metal layer conducts, so it must not touch the antenna, the u.FL/SMA joint or any pins; (3) make the setup repeatable (same bag, same spot, measured RSSI drop) so runs can be compared. Not now (no new hardware at this stage, Nathan 2026-10-31), but for the list when more hardware is considered: fixed in-line SMA attenuator pads (10 or 20 dB) on either antenna would give a known, repeatable loss every time (Goddard). Both boards transmit on the antenna they receive on (vehicle telemetry, station PLCWs and commands), so the reflected-power check and the 2 dBm-only limit apply to both boards, and a pad must be rated above the radio's output power.

*The five rows below were added 2026-12-11 from unmerged branch `grok/wb-usb-hub` (commits `606e20d4`, `dda8a7de`, `ac9cba4c`; branch deleted, full text in `Documents\Rocket_Chip\_workspace\archive\rc-branch-cleanup-2026-12-11.bundle`). A whole-repo search found nothing on main that covers them.*

### Switchable USB hub for bench power cycles (Nathan, 2026-11-30)

`picotool reboot` resets only the RP2350; radio and sensors keep state. Wanted: a hub the gate can use to cut and restore USB power per port for a true cold start (at least 2 ports, Windows CLI or Python, about 500 mA each). `uhubctl` cannot switch port power on Windows. Pick (Goddard, 2026-11-30): [Capable Robot Programmable USB Hub](https://capablerobot.com/products/programmable-usb-hub/) ($225, `usbhub` CLI). Others: Acroname USBHub2x4 ($425), Yepkit YKUSH, American Embedded Isolated Hub (preorder). Check price and stock before ordering. When it is on the bench, change the gate reset step to a power cycle.

### SITL and HITL: build the host flight replay first (Nathan, 2026-11-30)

Today: open-loop host replay only (`test_replay_regression` runs the ESKF; `test_flight_director_replay` drives the FD from OpenRocket truth; the ESKF does not feed the FD), plus `bench_sim.py` event inject on the real board. `scripts/fault_injection/replay_nominal.gdb` calls the deleted `replay_inject_start()` and is stale. Council's first item to build: an ESKF-into-FD host replay over more flights (boost, apogee, deploy, landing, crash, brownout) that checks every phase change and action. Closed-loop SITL and HITL come later; decide scope first.

### Golden known-good image pair (Nathan, 2026-12-01)

Buzz keeps one known-good vehicle and station image pair on the PC, to compare against when a bench result is in doubt. Related: `SESSION_CHECKLIST.md` item 6a and `standards/HW_GATE_DISCIPLINE.md` Recovery name a known-good image but no saved pair exists.

### Review of safety-critical commits (Nathan, 2026-12-01)

A safety-critical commit gets a review by someone other than its author.

### Flight release gate (Nathan, 2026-12-01)

A flight build is a tagged `flight-YYYY-MM-DD` build, frozen ahead of time and reproducible, with DEV_MODE off and `usb_arm_inhibit` on. It gets a real cold-boot bench (vehicle LiPo off), a 1 hour soak, cold boots, a brownout ramp, a range test, a dress rehearsal and a flight card. The production image itself is the "First-flight prod strip" row.

### DIO wiring and soldering

Order (Nathan, 2026-10-26; plan decision 1): no breadboard first. Station DIO1/DIO2 soldered directly, then H2 continuity, then the `j`/`n` station tests. Vehicle flight wiring should be soldered. The Fruit Jam A1/A2 header can take push-on jumpers. Each board test after wiring still needs Nathan's go. Owner: Buzz. Pins: Buzz, 2026-10-08 (schematic-checked, not measured). Plan: `docs/plans/FSK_PIVOT_PLAN_2026-10-08.md`.

- **Vehicle RFM95 DIO to the Feather RP2350.** Solder DIO1 -> A0 (GPIO26) and DIO2 -> A1 (GPIO27). DIO5: no wire (no plan pin; Manchester is not adopted, plan §8.1). S7 only clips the analyzer on the DIO5 pad. Sources: plan §7.1 (pin row), §7.3 and §9.3 (H1), §9.3 and §7.1 (H2 continuity after the wire). E9: the internal pull-up is chosen (Nathan, 2026-10-08), so no resistor (plan §7.2).
- **Station RFM95 DIO to the Fruit Jam.** DIO1 -> A1 (GPIO41). DIO2 -> A2 (GPIO42). DIO5: no wire. Fruit Jam A0 is not on the header (plan §7.1). No E9 resistor: the Fruit Jam is A4 (plan §7.2).
- **H2:** continuity check that the §7.1 pins are free on the real boards (plan §9.3; schematic-checked, not measured). After the wires, before the `j`/`n` station tests.
- **KB2040 logic analyzer.** Solder the header pins. Add the trigger jumper TX (GPIO0) -> RX (GPIO1) and the D2 PWM self-check jumper (P36 part 2, plan §6). Channels 1-8 are D2-D9 (GPIO2-9). Sources: plan §6, §9.3 (P36). The plan does not give the other end of the D2 self-check jumper; Buzz to confirm before soldering.
- **Pico 2 W "probe" (spare board, plan §5). Job: spare (Nathan, 2026-10-11/12; plan Appendix B.3.1, D11).** Not the logic analyzer (KB2040 is) and not a second SWD probe for now.
  - Logic analyzer: Buzz chose the KB2040, because the gusmanb README says E9 locks bare Pico 2 inputs under PIO (plan §6, P32). For SWD, E9 does not matter.
  - Before soldering, Buzz reads the Pico 2 W chip revision with picotool. A4 has no E9 (plan §7.2: A2 by ship date, not measured).
  - Repo docs give no wiring for a second SWD probe. The current probe is the Adafruit #5699 (`docs/hardware/HARDWARE.md`); the Feather has SWD and the Fruit Jam has no SWD (`docs/FLASHING.md`).

- **`j`/`n` DIO debug commands:** on main at `74c8d4b3` (firmware tree `ebc76a7b`, same tree Buzz benched at `a82ee1b7` before the rebase onto `7886a279`). Commands, catalog, keymap and ActionIds are gated under `ROCKETCHIP_DEV_MODE`; `station_dio_bench.cpp` is omitted from field images. Vehicle arms a pending latch and waits up to 1 s of radio ticks for TX idle; station still refuses while TX-active. Buzz two-board bench PASS: vehicle j GPIO26@5 / GPIO27@64; n waited for TX idle then FifoFull 64 / overrun 65 / DIO2 high; station j/n PASS; COP-P locked, 6/782 missing frames during checks, no sync loss; vehicle UF2 `0054d4f82b3e2784` ELF `62d65e06bbd29f3b`, station UF2 `6269a2287c3c190b` ELF `cd3308dc718511bb`. Host ctest 1260/1260 after rebase.

Checks that do not need the DIO wires (station): SWD (OpenOCD chip ID, plus a memory read while the firmware runs); RFM95 SPI/CS (RegVersion = 0x12; Standby write and read-back of a config register); GPS I2C (`g` reads climbing, no errors). Link-quality checks (RSSI, CRC rate, soak) still need the vehicle.

## Opening-shock detector parked on `wip/opening-shock-rebased` (2026-10-19; rebased 2026-11-28)

Rebased onto current main as `wip/opening-shock-rebased` (`5e8f6e86`). Host ctest 1252/1252 PASS in the `rc-wip-os` worktree. Not flashed or benched, not on origin. Nathan on 2026-10-19 chose to keep this work local because the pre-push gate requires a bench for any firmware push (off-machine copy is a git bundle). That choice still holds until Buzz benches it. The original tip `3cd5dbd3` is in the bundle `Documents\Rocket_Chip\_workspace\archive\rc-stash-archive\wip-opening-shock.bundle`; its local branch was deleted 2026-12-11. Held up by: never flashed or benched, thresholds are a first cut (not from a flight), and open time is USB-only (needs a `LogEventId`). Room-test procedure: subsection below.

#### Room test: launch, apogee, landing (not yet run; 2026-09-24)

Untethered vehicle on battery. Live view is the station pad phase. Afterward, plug the vehicle and download the flight log (`g` list, `d` download). Do not USB-tether the toss. Do not open the station COM port if QGC has it.

**Image:** the opening-shock detector is not on `main` (rebased tip `5e8f6e86`, local `wip/opening-shock-rebased`).

**Arm:** station pad `a`, type `ARM`, Enter. Wait for ACK and `State: ARMED`. Disarm is pad `D`. ARM starts the backup timers: drogue pin can go high at 15 s if apogee has not cancelled it, main pin at 45 s. No ematch on those pins. Disarm before 15 s if the pad has not shown apogee, and disarm again at the end.

**Motions, IMU Z out of the top of the chip:**
1. Launch: snap along that axis. Needs `|accel_z| > 20 m/s²` for 50 ms.
2. Burnout: a moment of freefall (`|a| < 5 m/s²` for 100 ms). Sitting still is about 1 g and will not leave boost.
3. Apogee is locked out for 3 s after launch. The top of a room toss will not be the mark. Catch it and hold still. After the lockout, a quiet board can enter drogue.
4. Landing runs only in drogue or main. About 2 s still (speed under 0.5 m/s) after that can land. The baro path wants 5 s under 0.3 m/s.

**Log after:** phase changes and pyro-fired events are in the flight log. The opening-shock time is not. It is a USB line only (`drogue_open_ms` / `main_open_ms` in `FlightMarkers`, printed as response time). Add a `LogEventId` before any untethered pass that needs that interval on disk. oMCT `chute_detected` is still synthetic.

**Opening-shock code (not on `main`, local `wip/opening-shock-rebased` `5e8f6e86`, host-tested, not flashed):** every profile, coast through main. Specific force at or above 19.62 m/s² (2 g, above a settled canopy) and 2 m/s of descent-speed lost, held 20 ms. Does not move the phase and does not treat apogee as an opening. Pyro command stamps moved onto the fire transition (`kTransitionFireDrogue` / `kTransitionFireMain`). Response time is command timestamp to shock timestamp. Thresholds are a first cut, not from a flight.

**Verified 2026-09-24:** host `FlightDirectorTest` opening-shock / apogee-crossing / second-opening, guard tests, action-list tests, `scripts_generated_profiles`. Not on a board. Feather was not on the bus (only Bluetooth COM3). **Rebase host ctest 2026-11-28:** 1252/1252 PASS on `wip/opening-shock-rebased` (`5e8f6e86`). Still not on a board.

### GCS standalone app (2026-10-01)

**Open bug:** pinning the running app window to the taskbar saves plain Chrome, not the app. The old tk launcher pinned fine. Planned fix: give the Chrome window its own AppUserModelID matching the shortcut and relaunch details, or go back to a native pywebview window (pywebview 6.2.1 is installed and worked earlier), which pins like the old launcher. Not started. It needs launch/close tests on the PC, so wait until Nathan says he is done testing.

**Unverified by Hamilton:** live station mode in the standalone app; plots with the facsimile feed after the Real-Time default; Real-Time showing on screen; taskbar icon and title.

**CONFORMANCE / seq-count:** `starcom/docs/CONFORMANCE.md` already records per-APID counts (corrected 2026-10-29) and adapter-side gap detection. The seq count is board-verified (2026-10-20, baseline report). Prompt files in `docs/decisions/prompts/`.

**Parked:** grey no-data look for gauges/LAD; RF page; FDAI 8-ball; GPS-present flag; MAVLink toggle-only; custom Leaflet map spike; phone/responsive support; Yamcs (judged overkill for now).

### FSK constraints and byte_pump split (2026-09-29, 2026-10-01)

Pointer: `starcom/AGENT_WHITEBOARD.md`, FSK bitstream bearer (constraints, the `byte_pump` split, and the coding-option question). Hitch measurements: CHANGELOG 2026-09-29 entries.

### First-flight prod strip of test/inject (2026-08-23)

Current `build_flight` ELF **is still development firmware.** Approach A (inject/debug linked, `test_mode_active()` no-op) is acceptable until first flight.

**Before first flight:** a dedicated production image that **omits** test/inject TUs from the link - not “compiled in and gated,” not “ifdef in the tree but we pinky-swear DEBUG is off.” `fault_force_*`, debug mutators, station inject, and the arm gate must not be in that ELF (`nm` / `strings` check). Mechanism (prod CMake preset vs stripped tree) is picked in that sitting, not now.

**Link-time ELF check (done in Gate 4):** `scripts/audit/check_field_elf_symbols.py` verifies `ROCKETCHIP_DEV_MODE`-only symbols are absent from both vehicle and station field ELFs (with desk ELF positive control), and supports `--strict-prod` for the First-flight prod strip sitting above. Approach A `fault_force_*` remains listed on `standards/SAFETY_CRITICAL_FILES.md` until that sitting.

Does not reopen sitting 11. Does not strip on `main` until that sitting.

**Concerns:** Probe residual power (E2) if the board looks dead after SWD.

### Per-board folder in the hardware section (TODO) (Nathan, 2026-11-21)

Board-specific files are spread out today: board packs in `include/rocketchip/` (`board.h` selects `board_feather_rp2350.h`, `board_fruit_jam.h`, `board_pico2.h`, and `board_tiny_2350.h` (on main since the Phase 1 merge)), `PICO_BOARD` defaults in `CMakeLists.txt` (~227-239), presets in `CMakePresets.json` (`vehicle-tiny`), board docs in `docs/hardware/` (`HARDWARE.md` sections, `BOARD_COMPARISON.md`, carrier and booster-pack files), and CI board setup in `scripts/ci/board_config.py` + `boards.example.json`. To do: one hardware folder with a sub-folder per board, holding that board's config header, pinout and notes, plus anything else that applies only to that board. Open: exact path and how CMake finds the header (include path per `PICO_BOARD`). Shared code stays out of these folders.

### Possible nasa/CF closure-flag bug (look into later) (Nathan, 2026-11-21)

`fsw/src/cf_codec.c:108-109` in CF v7.0.2 `dev` defines the Metadata closure-requested field at shift 7 (0x80), but 727.0-B-5 Table 5-9 puts it at 0x40. The same field is used on encode (`CF_CFDP_EncodeMd`, `:582`) and decode (`CF_CFDP_DecodeMd`, `:909`), so CF can't interoperate in either direction, while two CF nodes cancel each other out. F´ fixed the same bug (fprime#6136). Found by Goddard, book-checked by Duke, lines verified. **Nathan (2026-11-22):** no upstream report of the CF bug until we look into it more. Still open: confirm with a cfdp-py round trip. See plan §21 and `docs/reports/2026-11-21_goddard_cfdp-reuse-study.md`.

### Add a distinct house-rules section to standards/ (Nathan, 2026-11-22)

Split house rules (ours, more flexible, changeable by Nathan's call) from external standards (more rigid, cite the clause) so each rule is clearly labeled. Example: the 2026-10-21 flash rule ("writes only while disarmed") is a house rule, not from a standard. Tie in with plan §19.6 (the lighter references tier, decided 2026-11-21; do not edit `standards/` yet). **Duke's suggested structure (2026-11-22), a proposal, not decided:** three tiers in `standards/` sharing one layout with plan §19.6: (1) Binding standards we claim conformance to (e.g. 133.0-B-2, 131.0-B-5), changed only by a deliberate decision with deviations recorded; (2) Reference guidance followed unless something better turns up (PUS, GSFC, FAA, Magenta/Historical books); (3) House rules (the flash rule, AO Commandments), each tagged with origin and date so it is clearly changeable. Every rule carries its source so a house rule cannot pass as a standard (as the old flash rule did). **2026-12-08 seed note:** `standards/CODING_STANDARDS.md` now has a sparse `### House Rules` subsection for the `no 0 = disabled` rule; the full 3-tier sweep remains open here for later.

### Evaluate the IMU FIFO for the logging refactor (LATER, Phase 2) (Nathan, 2026-11-23)

Evaluate the ICM-20948 FIFO for the logging refactor (Phase 2, both boards; plan `docs/plans/TINY2350_AND_LOGGING_PLAN_2026-11-21.md` §3.4 and §16). Main does not use the FIFO today (no FIFO register use in `src/drivers/icm20948.cpp`) and never sets an output data rate (no `GYRO_SMPLRT_DIV` write); Core 1 polls at about 1 kHz (`kCore1TargetCycleUs = 1000`, `src/core1/sensor_core1.cpp:42`). **FIFO size (Goddard, 2026-11-23):** DS-000189 v1.3 (in tree) says 512 bytes; TDK's current v1.5 §4.16 says 4 KB; both say the usable size depends on the DMP features in use. **ArduPilot (Goddard, 2026-11-23):** [`AP_InertialSensor_Invensensev2.cpp`](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_InertialSensor/AP_InertialSensor_Invensensev2.cpp) always uses the FIFO (~line 183) and caps each read (~lines 474-493): on SPI, more than 32 queued samples means the tail is corrupt, so it reads 24 and resets the FIFO; on I2C, more than 4 queued means it reads 4 and resets. **Open questions:** drain every loop or let a backlog build; a catch-up burst must fit the 2 ms IMU I2C timeout (`kImuI2cTimeoutUs`), so read in small chunks; set an explicit ODR; a per-packet sample counter / FIFO-overflow flag per the plan's Format 3 proposal (§13). The FIFO does not fix flash-write stalls (see plan §16, the Core 1 / I2C SRAM item).

### Deep-dive review of scripts/, scripts/ci, and tools/ (Nathan, 2026-11-28)

Review every script the project uses: everything under `scripts/` (including `scripts/ci/`, the push gate `scripts/ci/pre_push_gate.py`, and `scripts/hooks/`, such as pre-commit and the other hooks) and `tools/`. For each one, check that it is still needed, not outdated or superseded, and not outright wrong against the current `docs/FLASHING.md` and the push gate. Triggered by the 2026-11-28 sc-dev triage, which found three superseded Fruit Jam flash scripts (see CHANGELOG `2026-11-27-008`). Do this review before the FSK pivot proper, by an agent that did not write the scripts. Use the same bar for each script: find any pass that a broken input could still produce, and prove that each check can fail on a known-bad input (Nathan, 2026-12-05).

**`scripts/radio_link_bench.py` first (Nathan, 2026-12-05). Do before the FSK pivot proper.** The push gate runs this script on every radio push and records its "radio-link 12/12 PASS" result. Its `self_check` suite (231 tests) now runs in host CTest (`scripts_radio_link_bench_self_check`), but a cross-agent audit and known-bad hardware proof remain open: an agent that did not write it must review what the script sends, parses, and passes, find any pass a broken link could still produce, and prove each step can fail on a known-bad image (needs the boards and the user's go). Also in scope: `scripts/warm_reboot_audit.py` and `bench_record.py`. Starting prompt: `Documents\rc-wrap-2026-12-05\antigravity-radio-bench-review-prompt.md` (off-repo). Plan step W2b extends it.

**Remaining gate / worktree items:** `--plan` wrote the push target as `refs/heads/<branch>` instead of `main`; a worktree without `scripts/ci/boards.local.json` needs `RC_BOARDS_CONFIG` pointed at the real copy in `Rocket-Chip-bench\scripts\ci\boards.local.json`; the gate refuses to bench a tip already on a remote branch (zero commits to check); check whether `plcw_heard` clears on SE6 (resync) once W6b enables `Synch_Timeout` (Duke, 2026-12-05, unverified). (`--help`, detached-HEAD `--plan`, banner-verified flash checks, and naming the expected `.flashed.json` directory in the block message are fixed.)

### Re-evaluate the PIO backup timer as a whole (Nathan, 2026-12-01)

The PIO backup deploy timer (IVP-89, `e1f04386`) was a semi-redundancy evaluation that went into the vehicle image on by default. Nathan has not tested it, and the ARM timing is not right. Decide whether to keep it, what starts the count, and its default state. Findings: `standards/SAFETY_CRITICAL_FILES_EVAL.md`, 2026-12-01 entry, F1.

### Audit stand-in code that became live code (Nathan, 2026-12-01)

Find code that began as an example or stand-in and is now live in a build (pyro was a stand-in for an irreversible output). Check each item against the design and intent docs. Seed list: `standards/SAFETY_CRITICAL_FILES_EVAL.md`, 2026-12-01 entry, F5.

### References list does not show every standards source (Nathan, 2026-12-02)

The References list in `standards/CODING_STANDARDS.md` does not list every source that the `standards/` files use. NPR 7150.2D is cited in `standards/AUTO_GENERATED_SOURCE.md` (SWE-146) and in `CODING_STANDARDS.md` line 11, but not in the list. On 2026-12-02 Claude searched only three standards files, said it was missing, and added a duplicate entry (dropped). Add a pointer in the References list to the other standards files that cite their own sources.

### HIGH PRIORITY: Evaluate spatial and temporal partitioning on the RP2350 (Nathan, 2026-12-02)

Before first flight (tie into the AO/QEP refactor planning pass). RocketChip runs one flat RP2350 address space and one cooperative QV scheduler on Core 0, with MPU stack guards only. Under NASA-STD-8739.8B, NASA-GB-8719.13, DO-178C §2.4, and FAA AC 450.141-1A, all software on one processor inherits the highest safety criticality unless both spatial (memory) and temporal (CPU and bus) partitioning are proven. Evaluate realistic RP2350 options (MPU region partitioning, Core 0/Core 1 isolation, per-handler time budgets, or accepting one unpartitioned flight-critical domain with uniform rigor across all compiled translation units). Detail: `standards/SAFETY_CRITICAL_FILES_EVAL.md`, 2026-12-02 entry, G2.

### Note to finalize: lock unvetted / WIP features behind ROCKETCHIP_DEV_MODE (Nathan, 2026-12-05)

Note to finalize in a proper standards or agent guidance document later (not a finalized rule yet): gate unvetted or WIP features behind `ROCKETCHIP_DEV_MODE` (and an opt-in CMake flag where appropriate) so field builds (`ROCKETCHIP_DEV_MODE=OFF`) do not link or execute unfinished code. Tie into "Audit stand-in code that became live code", "Add a distinct house-rules section to standards/", and "First-flight prod strip of test/inject". Prototype pattern applied to the PIO backup deploy timer (`R-39`: `ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER` + `ROCKETCHIP_DEV_MODE` + `OptionalParam<float>` `DROGUE_TIMER_EN DISABLED` / `MAIN_TIMER_EN DISABLED`).

### Agent tool output folder outside the repo: `C:\Users\pow-w\agent-tools` (Nathan, 2026-12-06)

Some agent tools write their output to `C:\Users\pow-w\agent-tools`. This folder is outside the Rocket Chip repo, so git status, the wrap-up check, and worktree cleanup do not see it. On 2026-12-06 it held 469 files (about 408 MB) and 3 folders, dated 2026-08-21 to 2026-12-06. Most of the files are probably tool output from bot reads; this is not yet checked. Do not clear the folder now (Nathan, 2026-12-06). If a tool you ran writes a file there by accident, delete that file yourself and tell Nathan. Do not delete files that other bots made. Later: decide how to clean this folder, and add it to the wrap-up check.

### Sweep remaining 0 = disabled sentinels (Nathan, 2026-12-08)

Move remaining `0 = disabled` and `0 = skip` sites under the new House Rule in `standards/CODING_STANDARDS.md`. Known targets: `descent_max_duration_ms` (`mission_profile.h:72`, `flight_director.cpp:316`), `guard_combinator` `backup_timeout_ms` (`guard_combinator.cpp:145` vs immediate fire on `0` in `flight_director.cpp:496`), `DEFAULT_LOCATION` / `has_default_location` (`generate_profile.py:428`), `MET_START 0`, and `expected_mag` in `eskf.h:333` and `mahony_ahrs.h:75`. Keep external protocol zeroes (`hail_lifetime = 0`, NMEA/MAVLink enums) exempt.

### Evaluate scripts/config_wizard/ end-to-end (Nathan, 2026-12-08)

Audit `scripts/config_wizard/` against current `profiles/*.cfg`, `scripts/generate_profile.py`, `docs/ADVANCED_SETTINGS.md`, and terminal UX. The wizard has not had a full pass in a while and needs end-to-end verification before recommending it for field profiles.

### Full standards audit (post-FSK) (2026-12-18)

Now that the FSK continuous-bitstream overhaul is closed (`2026-12-17`), run a full master standards audit across RocketChip (`src/`, `include/`, `pio/`, generated `STARS` radio/prox statecharts, and `starcom/` templates). `docs/audits/TEMPLATE_AUDIT_JSF_101_106_2026-12-18.md` closed RocketChip `src/`/`include/` template items `T-1`..`T-7` cleanly (`PASS`, `1,589/1,589` host tests, pending owner sign-off and push-gate bench). Still in scope: `starcom/` templates, `clang-tidy config defects (PR-2 / PR-1b)`, and `Two JSF rules broken with no stated reason: braces and names`.

## Later

### Check Hackaday for posts that are relevant to Rocket Chip (LATER) (Nathan, 2026-12-08)
 (https://hackaday.com) can have more posts that are useful to the project. Example: "Making Sense Of RP2350 DMA Data Requests" (2026-12-08) covers bench tests by Linus Akesson of RP2350 DMA data requests (DREQ). These tests show that two DMA channels can share one DREQ in a ping-pong configuration. The tests used only one A2-stepping chip, and the results are not in the published errata. Rocket Chip does not use DMA now. Thus this post is input only if DMA is added later (for example SX1276 SPI, logging, or PIO). Look through Hackaday for other posts about the RP2350, LoRa and SX127x radios, flight computers, I2C sensor faults, and related subjects. Make a list of the posts that are relevant, with a short note about each.

### Evaluate: open-source repos from NASA and similar groups (the user, 2026-12-13)

Evaluate the entries marked evaluate in `docs/EXTERNAL_RESOURCES.md` (added 2026-12-13). The EDS to SpaceCreator to asn1scc chain is an Item 4 option for the EDS decision.

### Test our other scripts the way scf_graph.py was validated (LATER) (Nathan, 2026-12-02)

Use the `scripts/audit/scf_graph.py` validation as the model for testing our other scripts: a written requirements list (R1–R14 in its docstring), bad and good twin fixtures as permanent tests (`scripts/audit/scf_fixture/`, `scripts/test_scf_graph.py`), planted faults on the real tree, and a check against an independent source (compiler deps and the linker map). Claude's and Gemini's `scf_graph.py` suggestions are parked for that deeper dive: `standards/SCF_GRAPH_SCRIPT_EVAL.md`, 2026-12-02 entries (Claude D and F, Gemini A and C). Ties in with "Deep-dive review of scripts/, scripts/ci, and tools/" above.

### RC side of Space Packet as the core unit (2026-10-19)

Design and ground-path options (Yamcs, network forwarding, SLE, XTCE): `starcom/AGENT_WHITEBOARD.md`, "Space Packet as the core unit". RC files to sort in that job:

- Now: air is Starcom only (`sc_air.h`), but the station decodes and re-encodes to MAVLink for USB (`src/station/gcs_mavlink.cpp`, `kMavlink` in `station_output_mode.h`, CHANGELOG `2026-09-19-001`). Open MCT reads that MAVLink (`docs/gcs/openmct/realtime/stream_mavlink_station.py`).
- Sort in the same job: over-air MAVLink `COMMAND_LONG` path in `ao_telemetry.cpp`, MAVLink pass-through in `ao_radio.cpp`, `ROCKETCHIP_STAGE_T3_MAVLINK`, `EncoderType::kMavlink` / `MavlinkEncoder`, `mavlink_rx.*`, `lib/mavlink`, their tests, about 30 docs.

### Roles vs. bench targets split (deferred, Nathan 2026-10-08)

**Roles vs. bench targets split. Deferred until the Forgix or the pico-ice gets an RC role (Nathan, 2026-10-08).** A role is a firmware config (vehicle or station). A role is not a board. One board (for example the Feather) can run both roles. Today the gate benches the vehicle and the station separately only because the current boards have different hardware quirks. Idea: a table that maps each bench target to the role that it runs. Each bench target row gives the physical board, the USB serial, the flash path and the board quirks (chip package and pin count, RP2350 stepping and E9). The table stores the stepping per board serial, from a picotool read of that board, not from the board type. Today the `ROLES` table in `scripts/ci/pre_push_gate.py` maps each role to one setup. Nothing is decided.

### Station radio as required equipment (LATER) (Nathan, 2026-11-23)

**Should the station role require a radio? (LATER, Nathan 2026-11-23).** The gate's board profiles (`scripts/ci/board_profiles.json`) make the radio optional on every board for now: it's checked when detected, N/A when not, and required only when the push changes radio code. The station build may need the radio as required equipment. Settle it later, allowing for special station setups other than the main board (Fruit Jam). Nothing is decided.

### Full-duplex by split band (LATER) (Nathan, 2026-11-27)

**Full-duplex by split band (LATER, not scheduled; Nathan 2026-11-27).** Consider a second SX127x-family radio on a different band, one band per direction, each with its own filter. A same-band pair in 902-928 MHz is not a route: SX1276 blocking immunity is 76 dB at +/-2 MHz (Goddard, datasheet BI_HF; self-deafening is an estimate, not a measured number). Prox-1 full duplex is separate forward and return frequencies at the same time (Duke; 211.1-B-4 DUPLEX control). HopeRF sells band-specific modules (RFM95W-868S2 and RFM95W-915S2, datasheet ordering info; same SX1276, module built for one band). Adafruit sells one "900 MHz" version (Goddard). An 868 MHz module still does not give useful duplex: about 34 MHz below our band, same high-band front end, and not legal for unlicensed use in the US. 868 MHz is dropped as a candidate. The split-band candidate is a 433 MHz part (RFM96W or RFM98W). The Adafruit RFM96W (product 3073) is listed as the same SX1276, so the current driver is likely to carry over with band settings only, not a new driver (unverified on a board). Adafruit lists 433 MHz in the US as "ITU American amateur with limitations", so ongoing telemetry on 433 MHz needs an amateur radio license. Open: (a) confirm driver carry-over on a board; (b) 433 MHz needs an amateur license in the US; 868 MHz is dropped; (c) antenna and filter isolation on one board. Owner: research (Goddard) when scheduled.

### Field build never built for boards or benched (LATER) (Nathan, 2026-11-27)

**Field build never built for boards or benched (LATER, Nathan 2026-11-27).** `ROCKETCHIP_DEV_MODE` defaults to ON (`CMakeLists.txt:14`), and no preset sets it to OFF. Since the Aug 27 split, the hook cross-compile, every gate bench and every board image are dev builds. The host test `test_cli_engine_field` (`test/CMakeLists.txt:534-539`) covers the field console logic only.

**Make the safety-critical push rule practical (LATER, Nathan 2026-12-04).** The gate shape check (`[isolate:safety-critical]` in `scripts/ci/firmware_paths.txt`) puts each safety-critical commit in its own push. On 2026-12-04 the hail-default commit failed `transit-250/10` on the bench, and its fix was the next commit. The rule made the two go out in two pushes, so main would hold broken code between them. We squashed the two commits (`a17f61de`) to get past this. The rule must never block a fix. Update it, for example so that a commit and the commit that fixes it can go in one push. Draft the wording for Nathan's OK before changing the gate script or the workflow doc.

- A field build removes: the main-menu `v` DEV MODE toggle, the cal menu `r` (reset cal), the five flight-menu injects (LAUNCH, BURNOUT, APOGEE, MAIN, LANDING), and the debug `o` forced TX timeout. The `radio_tx_force` latch in `ao_radio.cpp` and the driver forced-timeout flag in `rfm95w.cpp` (`force_tx_timeout`) are also compiled out.
- In a field build, every TX timeout counts toward the consecutive-failure limit (`ao_radio.cpp:289-291`). In a dev build, a forced timeout does not count.
- A field build adds: the USB ARM refusal when `kDefaultRocketProfile.usb_arm_inhibit` is set (`cli_actions.cpp:77-85`), and the preflight line `USB_ARM_INH ON (USB ARM refused)` (`rc_os_commands.cpp:1742`). This code has never run on hardware.
- A dev build does not refuse USB ARM. It only logs `USB_ARM_INH ON (field image only; DEV_MODE desk allows USB ARM)` (`rc_os_commands.cpp:1745`).
- Not gated by `ROCKETCHIP_DEV_MODE`: sensors, flight logic, telemetry and Starcom.
- Compile risk: none known. The dev-only symbols are used only inside matching `#if` blocks, and the action IDs stay in the enum with empty cases (`cli_actions.cpp:260-263`). But a field image was never built for a board.
- Menu size (host test, `test/test_cli_engine.cpp:166,181`): the vehicle menu has 61 items in a dev build and 53 in a field build. The station menu has no dev-only keys.
- The cal-reset function body (`AO_RCOS_start_cal_reset`, `ao_rcos.cpp:1339`) is not inside `#if`. A field build removes only its key.
- Station: a dev image compiles the driver forced-timeout path but has no key to start it. A station field image omits that path.
- The gate vehicle flight-sim needs the DEV_MODE inject, so it cannot bench a field image.
- `o` does not use the runtime `v` toggle (it has no `inject_allowed()` check), unlike inject and cal reset.
- Remaining: Buzz does a one-off hardware bench of a field image (`-DROCKETCHIP_DEV_MODE=OFF`): boot, preflight, radio link, and USB ARM refused (`build_flight_field/` and `build_station_flight_field/` are already cross-compiled & symbol-checked in Gate 4).
- Proposed milestone check, "Field-image check" (Session End: Milestone), deferred to the SESSION_CHECKLIST audit (patch kept at `rc-stash-archive/session_checklist_6a.patch`). Build both roles with `-DROCKETCHIP_DEV_MODE=OFF`, flash, Buzz checks boot, preflight, radio link and the USB ARM refusal, flash the dev images back, record it in the CHANGELOG. It is not in the checklist yet.

### Analog FPV OSD for the Telestar expansion (Nathan, 2026-11-23)

**Reference for when the Telestar expansion includes analog video feeds (Nathan, 2026-11-23).** PIO can overlay a live analog (NTSC/PAL) FPV OSD on the RP2350. HSTX does not help with analog overlay. Pointer only; nothing is scheduled.

**Code and hardware to pull from (fact).** Betaflight FB_OSD / Pixel OSD (PR #14882, merged, in 2026.6): `osd_tx.pio` and `osd_pico.c`; three pins (white, black, sync-detect); PAL/NTSC character grid plus pixel-drawn horizon, sidebars, and sticks. Notes: https://betaflight.com/docs/wiki/release/Betaflight-2026-6-Release-Notes and https://github.com/betaflight/betaflight/pull/14882. Betaflight is GPLv3, so reuse has to stay license-compatible; do not copy that code straight into this tree. OpenFC Lite Mini analog front end: the MCU is an RP2354A (QFN-60; verified from that repo's `AGENTS.md`), with a TLV7031 sync comparator, SN74LVC1G3157 SPDT switch, and op-amp on GPIO14-16 (`OSD_W`, `OSD_EN`, `OSD_SYNC`) — https://github.com/OpenDrone-hw/OpenFC-Lite-Mini/blob/main/AGENTS.md. ArduPilot RP2350 PR #32995 is still open (checked 2026-11-23); it claims PIO scan-out analog OSD and also lists MSP DisplayPort: https://github.com/ArduPilot/ardupilot/pull/32995.

**RP2350 facts** (datasheet Release 9, https://pip.raspberrypi.com/documents/RP-008373-DS-rp2350-datasheet.pdf): three PIO blocks / 12 state machines (section 11.1); the Betaflight OSD program is 31/32 instructions and needs a whole block to itself; no user analog comparator (OpenFC adds the TLV7031); HSTX is output-only (section 12.11, GPIOs 12-19); ADC is 12-bit 500 kS/s (section 12.4). **Inference:** 500 kS/s is too slow to digitize NTSC/PAL, so overlay is timed analog switching, not frame capture; HSTX is for digital video output (DVI-style), not analog overlay or video ingest.

**Digital FPV (fact).** DJI / Walksnail / HDZero OSD is MSP DisplayPort over a UART; no video hardware on the flight controller. Betaflight: https://betaflight.com/docs/development/API/DisplayPort. ArduPilot: https://ardupilot.org/plane/docs/common-displayport.html.

**MAX7456 (fact, not re-verified live).** Classic analog OSD chip. An Analog Devices / Maxim FAQ reports it obsolete with no replacement planned; that page was not re-fetched on 2026-11-23. AT7456E-class clones are still common.

### Tiny 2350 as a core RC analogue (Nathan 2026-10-08)

**Tiny 2350 as a core RC analogue (Nathan, 2026-10-08).** Use the Tiny 2350 as a smaller, lighter core RC analogue when work on internal logging and operation without telemetry starts. Board facts and pin-map conflicts: `docs/hardware/HARDWARE.md`, "Tiny 2350 (PIM721)".

### Re-check paywall / commercial-tool decisions (LATER) (2026-10-11)

- STARS was rejected as a commercial autocoder, but it is open source (Apache-2.0, docs/flight_director/TOOLCHAIN_EVALUATION.md). Re-check every other tool or standard that the docs rejected as paid, commercial or paywalled; confirm the licence and price from the source before the decision stands (Nathan, 2026-10-11).

### Upcoming GCS refresh pass (LATER) (Nathan, 2026-12-13)

Dedicated refresh pass covering all host GCS stacks (permanent scope note in `docs/gcs/README.md`):

- **Yamcs TM/TC live station bridge** (moved from Pre-FSK Item 4 optional Step `4.4c`; XTCE `660.0-B-2` MDB + Docker oracle remain active from Step `4.4b` in `docs/gcs/yamcs/`).
- **Open MCT (`oMCT`)** — wire `akhenry/openmct-yamcs` alongside the CSV fallback and resolve the open `docs/gcs/openmct/` ingest/layout items below.
- **ArduPilot-based GCS** — Mission Planner and QGroundControl MAVLink USB bridge (`docs/gcs/qgcs/`, `src/station/gcs_mavlink.{h,cpp}`, toggle-only MAVLink CDC lock item below).

### Audit gate/debug outputs for native CCSDS health feedback (LATER) (Nathan, 2026-12-13)

Audit all bench-gate and debug console prints we added across firmware and replace TUI log scraping with native CCSDS / protocol health and functionality feedback (permanent register entry in `docs/CCSDS_REWORK_REGISTER.md`):

- **Example:** `R-63` per-turnaround `[SC]` `MAC enter` / `plcw tx` / `s50 dwell` trace lines (temporarily defaulted OFF behind `ROCKETCHIP_DEV_MODE` debug key `t` for `radio_link_bench`, with dead `RADIO: rx-entry 0x14-0x17` removed) can be replaced by on-board counters exposed via Prox-1 Type 3 Status Reports (`211.0-B-6 §3.2.4.4.4` `DLL-24`, `§6.2.3.6` `DLL-74`, `§B1.6` `DLL-147`) and/or a dedicated `133.0-B-2` Housekeeping/Link-Diag Space Packet APID in `rocketchip.xml` XTCE (`660.0-B-2`).
- Check other `[SC]` / `[RF]` / `RADIO:` / CLI debug outputs scraped by bench scripts for similar native protocol or structured diag replacements.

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
- **Menu & prompt consistency (`cli_menus.h`, `cal_ui_wizard.cpp`):** Standardize submenu back key (`z` everywhere instead of `x` in `[cal]`), fix prompt order on `d`/`x`/`c -> r` (currently prints `[main]`/`[cal]` before user input and omits prompt on cancel), add beacon (`b`) toggle-off, and populate or remove `IMU temp=0.00C` in `q -> d`.
- **Advanced Settings submenu (field images):** Entire `[debug]` (`q`) submenu is now `ROCKETCHIP_DEV_MODE`-only; expose regular-use readouts (e.g., `boot/HW`, `sensors` / `RX status`) under an Advanced Settings menu inside `[settings]` for field builds.
- **Calibration wizard (`cal_ui_wizard.cpp`, `cal_solvers_imu_baro.cpp`):** Drop redundant Level step before 6-pos Accel (or separate ArduPilot-style attitude trim) and fix `Level: --` appearing after `Passed: 4`.
- **`q -> e` ESKF live dashboard:** Upgrade raw text stream to a live ANSI dashboard inspired by the Station pad.
- **Station bugs (`R-76`, `R-77`):** Fix `m` output-mode cycle (`R-76`, coordinated with GCS refresh pass MAVLink toggle-only) and send vehicle clear on `c -> c` `clear T-` (`R-77`).
- **Sensor temperature check:** Follow up on RP2350 MCU die temp (`~34 °C` Feather vs `21.5 °C` Fruit Jam) and open DPS310 temperature-bias errata (`docs/hardware/PERIPHERAL_ERRATA.md` §3 `0x0E`/`0x0F`/`0x62`).

### RC_OS / station pad UX (WANTED) (2026-09-18)

Station pad is the Fruit Jam ANSI dashboard (`src/cli/rc_os_dashboard.cpp`); console after `x` is `cli_menus.h`. Not Open MCT.

**Dashboard configurator.** Host tool so the user can lay out the pad (which rows, order) without a firmware sitting each time. **Drag-and-drop belongs on the configurator**, not the USB ANSI pad; the pad just consumes a saved layout. Default **operator pad stays one layout.**

**Named views** (configurator presets, not extra firmware products): flight-only, RF-only, IMU, and a **raw-data / workbench lab** dash (full counters, unscaled fields, RATE-class dumps). Lab view is for the bench, not the range pad.

**ASCII attitude indicator.** Wanted if USB CDC + redraw latency stay acceptable (pad is 1 Hz idle / per-RX). 80-col / ~18-row glass may be the limiter, not the quaternion. Gate on a desk latency/readability check before keeping it.

### OLED live telemetry activity-log overlay (WANTED) (Nathan, 2026-12-09)

Add a CLI-style live status and activity-log readout for the OLED (similar to a video game's advanced activity-log overlay) showing what the telemetry engine is doing in real time (MAC state, TX/RX turns, active hops, pending commands, link events).

### Hobby secondary link (BT / Wi‑Fi) (WANTED) (2026-09-18)

CCSDS-style split: high-rate TM stays on the Prox-1 LoRa air; a **second physical path** for low-latency ground commands (pad ARM/DISARM, settings) and other short important traffic. Hobby-grade Bluetooth or Wi‑Fi, not a second Starcom MAC. FTS/abort stays onboard. LoRa remains the book range link. PHY/chip TBD.

### HD token N: user-facing preset (WANTED) (2026-09-18)

Table and default N=11 live in `src/starcom_adapt/README.md` (RC product). Book MIB/token is `starcom/docs/USER_GUIDE.md` + GLOSSARY. Later configurator or radio preset; do not silent-retune `flight_mac_mib()`. Other latency cut: hobby secondary link row.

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

### Fault beacon last-gasp (HELD)

Held until FPGA PHY work is done. Then **PIO beacon + SPI fallback in one session** — do not SPI-from-fault-handler alone. PIO2 = safety; PIO0 = WS2812; **PIO1 empty on purpose** until that beacon session (or a later FSK timing need). `docs/hardware/PIO_BUDGET.md`. Council B.5 / round 3: `docs/decisions/FAULT_RECOVERY_2026-05-14.md`.

### Skills to add (OPEN)

Wanted skills - not written yet.

- **Session-checklist skill** - grant add-only cadence writes (`CHANGELOG.md`, `PROJECT_STATUS.md`) only when that checklist scope is actually running (commit / push / wrap). Stops jumping the gun on a changelog because the list was *read*. If the protected-file hook is revived on Claude Code, this skill drives that gating. (Moved here from the graphify/hook note.)
- **Council skill** - when the user says “council review” / “panel check,” load `COUNCIL_PROCESS.md` (panel, stop conditions, incomplete-review offer) instead of relying on the agent to remember the file.

### `rp400` git remote = Pi 400 keyboard clone (DEFER) (2026-08-20)

Not a radio chip and not WSL. Git remote `rp400` (`npow@192.168.1.233:~/Rocket-Chip.git`) is an early clone onto the **Raspberry Pi 400** keyboard computer (CYBERDECK HAT/Bonnet on hand - `docs/hardware/HARDWARE.md` Ground Station). Host was off/unreachable 2026-08-20. Local tracking of `claude/tender-banach` was dropped; that branch may still exist on the Pi (Feb 2026 SAD/ESKF, already an ancestor of `main`). **Do not chase it now.** Next time that machine is used - likely Stage 12B Yamcs / OpenMCT / advanced GCS - if the clone has not been fully redone, delete leftover branches there (at least `claude/tender-banach`). CHANGELOG `2026-08-20-004` is the land-time note.

### Safety/ops criticality inventory (OPEN) (landed from walk WB W-15)

Optional project-wide map of **things the system does** (Go/No-Go, launch abort, pyro intent, confidence gate, ESKF healthy, FD HSM, …) -> owning files/APIs. Review priority / gate scope / doc SSOT. Not a C++ or build tier.

**WN tie is weak.** **WN-182**’s real claim is Go/No-Go SSOT; the inventory is an explicit owner tangent. **WN-184** is a load-bearing comment-vs-type contract and only points at W-15 as safety-adjacent. **Do not block** disposing those WNs on creating this list. Seeds if/when built: WN-182, WN-142, WN-172, WN-176, ESKF brake, fault recovery.

### Local-LLM try-later shortlist (OPEN)

Not adopted. Detail: `docs/tools/LOCAL_LLM_COMPANION_RESEARCH.md` §5. WSL `.wslconfig` is **48GB** (Cookbook ~47 GB after refresh).

Cookbook scan-row Download for Devstral hits **official** `mistralai/Devstral-Small-2-24B-Instruct-2512` (no GGUF). Use Direct Download: `unsloth/Devstral-Small-2-24B-Instruct-2512-GGUF`.

- **Devstral Small 2 24B** - owner trying **Q8_0** first (`…-Q8_0.gguf`, ~23 GB). Q4 later for A/B. Do not pull the whole Unsloth repo.
- Qwen3.6-35B-A3B
- Gemma 4 31B QAT-Q4_0 (`google/gemma-4-31B-it-qat-q4_0-gguf`, not Cookbook’s Q4_K_M row)
- Nemotron 3.5 Lightning 30B

### IEEE 1028 review-level -> decision-table mapping (PROPOSED / DEFERRED) (2026-07-04, Claude/Opus)

IEEE Std 1028-2008 recorded as a **review/audit-process** reference in `standards/AUDIT_GUIDANCE.md` Appendix B.5, kept deliberately distinct from the JSF/P10/JPL **coding** standards (how we review ≠ how we write). **Provisional, not a sole standard:** useful but broad, lightly vetted so far - complementary review standards may join it later; this is a starting point, not a settled adoption. **Open rework:** the "When to Do What" decision table in AUDIT_GUIDANCE.md sets review *scope* per trigger but leaves review *depth* implicit. IEEE 1028 names five review levels - management review, technical review, **inspection**, walk-through, audit. Map those onto the 7-tier procedure so each trigger states which depth applies (e.g. the L2-P5 manual walk = an **inspection** per Appendix B.4 "Phase 9"; a small change = a walk-through). Deferred - do when the audit procedure is next reworked. Owner decision on priority.

### Re-evaluate the comment density rule (LATER) (Nathan, 2026-10-31)

The 15-25% band in `standards/CODING_STANDARDS.md` was meant as an upper cap, to stop long-winded agent comments. The Oct 29 audit read 15% as a floor, and agents wrote comments to reach it. Nathan had those additions reverted. When this row is scheduled: reword the rule as a cap for all code, flight code included, and say how to measure it. Consider a pre-commit check for long comment blocks, repeated comments, and book cites that are not the current issue. Until then, low density is not a FAIL. Do not add comments to reach a number.

### Verification pipeline IRL refresh & `standards/` consolidation (LATER) (2026-12-15)

Follow-ups surfaced while adopting the Rule-of-Three `probation` procedure (`docs/PROBLEM_REPORTS.md`, `docs/debugging/BENCH_SYMPTOM_TRIAGE.md`):

1. **Consolidate `standards/` (`20` files -> focused normative shelf):** `standards/` has accumulated one-off evals, checklists, and narrow procedures (`SAFETY_CRITICAL_FILES_EVAL.md`, `SCF_GRAPH_SCRIPT_EVAL.md`, `JSF_101_106_TEMPLATE_REVIEW_CHECKLIST.md`, `AUDIT_REMEDIATION.md`, etc.) alongside core standards. Group or merge supporting evals/checklists into `docs/` or appendices so `standards/` stays navigable (Hard-Protected files require explicit per-file owner permission per `docs/agents/PROTECTED_FILES.md`).
2. **Pre-flight soak (`HW_GATE_DISCIPLINE.md` Rule 8) vs `ROCKETCHIP_DEV_MODE=OFF` field ELF:** Rule 8 requires running `scripts/soak_test.py` on the exact field binary that flies, but `c8d60583` compiled `[main] -> q` (`[debug]`) out of `DEV_MODE=OFF` builds while `soak_test.py` still sends `q -> d`. Update `soak_test.py` to read field-available health/telemetry counters, size soak duration from mission pad-hold (`T >= 3 * T_pad_hold`), and record a qualification note tied to the field ELF `sha256`.
3. **3-boot rule framing & push-gate warm restart (`HW_GATE_DISCIPLINE.md` Rules 2 & 5):** Clarify that 3 boots only rules out gross `p >= 63%` failures at 95% confidence (use `n = 30` `probation` for intermittent faults), and evaluate adding 1 fast `q -> k` warm restart (~4 s) into `bench_sim.py` / `station_bench_sim.py`.
4. **Flaky-test escalation by trial rate (`SESSION_CHECKLIST.md` Item 6c):** Replace the "2 different calendar days" trigger with a trial-window rate (e.g., `>= 2` flakes of the same check within the last `20` bench runs; Hard-Protected file, requires owner permission).
5. **Pre-commit online citation check speed (`scripts/hooks/pre-commit`, overlaps "Pre-commit hook positive controls + gaps" item 3 above):** Run `ctest -LE audit-cycle` on normal commits and run `-L audit-cycle` (`scripts_verify_citations` live HTTPS requests) only when `standards/*.md` or `docs/PROBLEM_REPORTS.md` is staged (gate change -> requires 2-board push bench).
6. **Validation script tiering (`standards/AUDIT_GUIDANCE.md` §Hardware Validation Scripts):** Rank deterministic fault-window host unit tests + short active contention/warm-reset checks ahead of long passive bench soaks for dev/PR verification, reserving passive soaks for pre-flight pad-hold qualification.
7. **Automated `.git/rc-probation.jsonl` exposure tracker (`pre_push_gate.py` / role bench scripts):** Mechanize `probation` cycle and runtime counting locally in `.git/rc-probation.jsonl` (same local pattern as `.git/rc-bench-flaky.log`, zero `.md` commit churn) by sampling pre-flash / bench `Up s` and sticky diagnostic counters, with three anti-false-count guards: (a) **image provenance:** banner `flight-<sha>` must be clean (not `-dirty`) and satisfy `git merge-base --is-ancestor <probation_since_sha> <running_sha>` on `main` so scratch/worktree/old images score zero; (b) **active positive-control proof (`HW_GATE_DISCIPLINE.md` Rule 1):** runtime counts only when the subsystem's activity counter moved commensurately with `Up s` (e.g., `G` advancing for `R-75`, never parked/disabled idle time); (c) **boot deduplication:** count `+1` boot only on a verified `Up s` reset and track `delta_Up` within a single boot so repeated reads without a reset never double-count.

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
4. **Related rows:** `Verification pipeline IRL refresh & standards/ consolidation` (item 5) and `Pre-commit hook positive controls + gaps`. Note: changing `scripts/hooks/pre-commit` or `scripts/ci/pre_commit_matrix.py` is a `[gate]` change requiring a 2-board push bench.

### Mermaid diagrams across architecture, project, and CCSDS docs (LATER) (2026-12-15)

Antigravity and GitHub render fenced ```` ```mermaid ```` blocks natively, and AI agents can edit and diff them as plain Markdown text (install `bierner.markdown-mermaid` for local VS Code / Antigravity `Ctrl+Shift+V` preview). First used in `docs/plans/historical/R75_I2C_ASYNC_AND_PA1010D_REWRITE_PLAN_2026-12-15.md`.

**When scheduled:**
1. Add portable Mermaid conventions (`flowchart`, `sequenceDiagram`, `stateDiagram-v2`, `classDiagram`) to `docs/plans/README.md` and `AGENTS.md` (requires owner approval per `docs/agents/PROTECTED_FILES.md`).
2. Replace or supplement ASCII flow/architecture diagrams in `docs/SAD.md`, `README.md`, `docs/AO_ARCHITECTURE.md`, and `docs/RBM/RUNTIME_BEHAVIOR_MAP.md` (each Hard-Protected file requires explicit owner permission).
3. Evaluate Mermaid `sequenceDiagram` / `flowchart` for human-facing CCSDS / Starcom protocol walkthroughs (hailing, `COMM_CHANGE`, COP-P frame flow in `starcom/docs/`), while keeping `.plantuml` as the executable single source of truth for `STARS` code-generated state machines (`tools/stars_prox/ProxHalfDuplex.plantuml`, `docs/tools/STARS_CODEGEN_APPROACH.md`).

### ASD-STE100 for documents (LATER) (2026-10-04)

Owner will make ASD-STE100 the wording standard for Rocket-Chip documents and Starcom documents. Do not start a wide rewrite from this row.

**Already written, do not rewrite:** `starcom/docs/USER_GUIDE.md`. That guide helps a reader who does not know CCSDS. The Version-3 / Version-4 frame choice is one example, not the only added help. That file uses ASD-STE100. The other documents do not.

**When this row is scheduled:** apply the same wording to the remaining Rocket-Chip docs and Starcom docs. Keep technical names and book cites. Do not drop operational numbers to make a sentence shorter. Erase this row when that standard is in force. Starcom pointer: `starcom/AGENT_WHITEBOARD.md`, same title.

### Owner-name audit in instruction docs (LATER)

**Audit: owner-name references (later).** Find every place the repo uses the owner's name. Instruction docs come first: `AGENTS.md`, `docs/agents/`, `standards/`, `.cursor/rules/`, and the hook and gate messages. Where a line states a rule or an approval step, change the name to "a user" or "the repo owner". Keep the name in history and dated records (CHANGELOG, decisions, reports, audits). Also clean up `AGENTS.md`: move the guidance that its bullets still hold into the guidance files, so that `AGENTS.md` only points to them. Do not lose any information or instruction in the move. Added 2026-12-03.

### Pre-flight hardening, session-scale (4-12 hours)

Pre-dates the FSK pivot; pre-flight hardening items, not scheduled.

- **QP/C naming-convention divergence - TRACKED (2026-06-24, Claude).** QP/C-vs-QP/C++ eval closed: stay on QP/C (`docs/decisions/QP_C_VS_QP_CPP_2026-09-07.md`). The L2-P5 naming pass renamed the project's AO/QP code from Samek/QP house conventions to the project's JSF house standard: QP **`l_`** module-static prefix -> `g_` (JSF-209/CODING_STANDARDS:469 static convention); QP state-handler **`Xxx_initial`/`Xxx_running`** CamelCase -> `lower_case` (JSF AV Rule 51); QP **`s_evt`/`tx_evt`** event statics -> `g_`-prefixed. **Why this is safe (researched 2026-06-24, primary sources):** (1) QP/C consumes these as *function pointers* (`Q_STATE_CAST(&FdAo_initial)`) and *variable identifiers* (`&l_fdAo.super`) - names are arbitrary to the framework, only signatures + registration matter; (2) the AO code is **hand-written** (no `.qm` model, no QM-generated banners) so nothing regenerates QP names back; (3) Quantum Leaps publishes their own coding style (QL-C/C++:2022) as **editable markdown explicitly meant to be forked/customized** to a project's house standard. So QP naming is *guidance, not a hard line*, and JSF governs (no accepted-deviation needed). **Watch-items down the line (the reason this is tracked):** (a) QP forum/book examples + `standards/AO_COMMANDMENTS.md` use Samek naming - a QP-veteran reading our AO code sees house naming instead; (b) **if QM (the QP modeling tool) is ever adopted**, its generated code reimposes QP conventions -> the divergence would resurface as a generated-vs-house conflict (revisit then); (c) stay-on-QP/C is recorded in `docs/decisions/QP_C_VS_QP_CPP_2026-09-07.md`. **Formalization TODO:** record this as an "Identifier naming (QP/Samek vs JSF)" bullet in `CODING_STANDARDS.md` -> "Worked consolidation decisions" (alongside the function-pointer P10-vs-JSF and nullptr-vs-JSF-175 resolutions) - that file is PROTECTED, so needs repo-owner to name it for editing.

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

### Research / deferred

Unique leftovers only — last-gasp is **Fault beacon last-gasp (HELD)**; FSK/SDLS/SET OTA are the Starcom board.

- **Datasheet RAG.** Index the PDFs we already use (RP2350, SX1276, Pico SDK, CCSDS books) so register lookups are a query. Pointer not authority (LL 37/38). Independent of local vs cloud LLM (see Local-LLM shortlist). Starcom wire codecs already landed; remaining is datasheet/register RAG, not framing.
- **ELRS on RP2350.** Native ExpressLRS / PIO hop vs Telstar CRSF module. Future radio protocol, not this PHY.
- **PIO SM halt is undetectable** (IVP-130 Scenario 5). Accepted Core/Titan gap; mitigation is a second MCU. Gemini-tier.
- **AON-timer prior-uptime** — stubbed to 0 in the anomalous-boot confidence gate. POWMAN already covers brownout; wire `pico_aon_timer` only if auto-zero-baro false-positives need a second corroborator. `docs/decisions/FAULT_RECOVERY_2026-05-14.md`.
- **Battery ADC.** Hardware not wired. ADC pin + driver + telemetry field.
- **General `ROCKETCHIP_DEV_MODE` I2C fault-trace ring (considered & deferred, 2026-12-15).** During `R-75` investigation, a general `DEV_MODE`-only I2C abort/event ring buffer inside `src/drivers/i2c_master.cpp` was prototyped on bench branch `grok/r75-diag` (`3ea74b85`) and evaluated by Council (2026-12-15). Deferred so Tier 1 `i2c_master.cpp` keeps identical `dev` and `field` object code with zero `#ifdef ROCKETCHIP_DEV_MODE` divergence; permanent probe-filtered `i2c_abrt=<src>@<addr>` + PA1010D `rst:N` counters landed instead. Revisit only if a future multi-device bus issue needs chronological trace history.

### Far-future

Mission Profile OTA, F' evaluation (branch `fprime`, CHANGELOG 2026-10-14-001), u-blox GPS, OTA drivers, GPS-free 3D reconstruction, MATLAB export - all tracked in `docs/PROJECT_STATUS.md` future features. FSK bitstream is on the Starcom board.
