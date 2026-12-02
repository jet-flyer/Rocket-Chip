# Safety-Critical File List and Push Gate: Evaluation Log

**File started:** 2026-12-01 by Claude Opus 5.5 (Code).
**Subject:** `standards/SAFETY_CRITICAL_FILES.md` (PRELIMINARY, to be approved by Nathan) and the push-gate class `[isolate:safety-critical]` in `scripts/ci/firmware_paths.txt`, as committed in `e8214dff` on branch `grok/gate-irl-workflow`.
**Reader:** Grok Bot, for the next plan that updates the push gate and the safety file. Nathan approves that plan.
**Status:** Input only. Nothing here is an approved classification. Nathan's decisions carry his name and date.

## How to add to this file

- Add a new entry at the end. Heading: `## YYYY-MM-DD | Brand Model (Harness) | short topic`. This is the `CHANGELOG.md` author format.
- Do not edit another agent's entry. To correct or answer an entry, add a new entry that names it and the item (for example "2026-12-01 Claude, F1").
- Label each finding **Fact** (read from code, a measurement, or a cited source text) or **Inference** (not measured, not verified, or a proposal).
- Name the standard with every safety term (see "Terms").
- When a plan takes up an item, say so in a new entry. Do not delete items.

## Terms

The two standards use the same words with different meanings. Always write the standard next to the term, for example "safety-critical (NASA §4.2)" or "safety-critical (882E §3.2.32)".

| Term | NASA-STD-8739.8B | MIL-STD-882E w/Change 1 |
|---|---|---|
| safety-critical | §4.2: software that meets one of criteria a–e, traced to a hazard | §3.2.32: severity Catastrophic or Critical |
| safety-related | not used this way | §3.2.35: severity Marginal or Negligible |
| safety-significant | not used this way | §3.2.36: safety-critical or safety-related |

Until each hazard has a severity, the list can say "safety-critical (NASA §4.2)". It cannot say "safety-critical (882E §3.2.32)".

---

## 2026-12-01 | Claude Opus 5.5 (Code) | first review: method, H3, missing files, PIO backup timer; push gate rev 3 (section E, added 2026-12-02)

**Scope.** I read every repo file that `build_flight` and `build_station_flight` use (ninja dependency data). I compared that set with the 171 paths in the list. I checked the standards against their PDF text, not memory:

- NASA-STD-8739.8B §4.2, Table 1 (SWE-134 row), Appendix A Table 2.
- NPR 7150.2D §3.7.3 SWE-134 items a–l, and §4.4.8 SWE-136. For section E also SWE-068, -080, -087, -191, -201, -219 and -220.
- MIL-STD-882E w/Change 1, Tables I, IV, V and VI.

The Tripoli and NFPA range codes were not checked word for word. Nothing here depends on them. All code findings come from reading tree `e8214dff`. No board was used. Line numbers are for that tree.

**Overall.** The list holds for the core flight path. My own classification of the ESKF, detectors, flight director, sensor drivers, calibration, PIO timers, watchdog and QP agreed with it. The tier counts add up to 171.

### A. Nathan's decisions (2026-12-01)

- **A1. Treat safety code as written.** Code that is labelled pyro and is enabled in a build is graded as pyro, even when nothing is wired to the pins. Safety must not depend on a person reading the docs and not connecting a device. MIL-STD-882E §4.3.4 puts signage, procedures and training last, as the least effective mitigation.
- **A2. Use both standards, and always name the standard.** NASA-STD-8739.8B decides whether software is safety software. MIL-STD-882E grades how much rigor that software needs. The two are complementary.
- **A3. Use the four-step method in section B.**
- **A4. Reword H3 as "ARM state not guaranteed true".** The wrong-indication hazard (my first draft called it H8) goes under H3. See section C.
- **A5. The PIO backup timer was evaluation code.** It came from a semi-redundancy idea that used a separate PIO. It should not be on by default. Nathan has not tested it. The ARM timing is not right. Re-evaluate the PIO timer as a whole (whiteboard row). See F1.
- **A6. Audit code that started as an example or stand-in and became live code.** Cross-check each item with the design and intent documents (whiteboard row). See F5.
- **A7 (2026-12-02). Push shape stays a warning.** The list only decides which commits push alone. The bench blocks: the tip of every firmware push is benched, and a FAIL blocks it.
- **A8 (2026-12-02). The pre-FSK item 3 pushes are the validation of rev 3.** The PRELIMINARY wording comes off when Nathan says it worked.
- **A9 (2026-12-02). The MCU reset stays the bench reset** until the switchable USB hub is bought (whiteboard row on `grok/wb-usb-hub`).
- **A10 (2026-12-02). Raw flaky output stays out of the repo** (`docs/reports/README.md`). It goes to the off-repo bench archive.
- **A11 (2026-12-02). NPR 7150.2D is not added to the References list** in `standards/CODING_STANDARDS.md`. It is already cited in `standards/AUTO_GENERATED_SOURCE.md` (SWE-146) and in `CODING_STANDARDS.md` line 11 (SWE-061). NASA-STD-8739.8B Table 1 carries its SWE-134, SWE-219 and SWE-220 rows. Whiteboard row: point the References list to the sources cited in other standards files.

### B. Method (adopted, A3)

1. Apply NASA-STD-8739.8B §4.2, criteria a–e, against a named hazard. This puts a file on the list or keeps it off.
2. Give each hazard a severity from 882E Table I.
3. Give each file a software control category from 882E Table IV.
4. Read the software criticality index (SwCI) and its level-of-rigor (LOR) tasks from 882E Table V. If an LOR task is not done, record the risk from 882E Table VI.

What this changes in the list:

- **B1. Add a severity for each hazard (Inference).** The list has no severity column, so 882E cannot give an SwCI yet. Proposal under A1: H1, H2 and H3 are Catastrophic (882E Table I), because the code names and enables a pyro output. The other hazards: to assign. Nathan approves.
- **B2. Remove the rule "882E Influential means out of the list".**
  - Fact (882E Table V): Influential (category 4) with Catastrophic gives SwCI 3: analysis of requirements and architecture, and in-depth safety-specific testing. Influential with any other severity gives SwCI 4: safety-specific testing. Only category 5, No Safety Impact, gives SwCI 5, which needs no safety-specific work.
  - Fact: the list uses the rule at lines 17, 79, 239, 304, 334 and 403–406.
  - Line 79 records a decision of 2026-12-01: link state, Prox-1 and COP-P framing stay out as Influential. Nathan to confirm the change to that decision. F2 gives the uplink rows that it affects.
- **B3. Table VI (Fact).** An SwCI 1 item whose LOR tasks are not done is recorded as High risk. Read Table VI for the other levels.
- **B4. Optional (Inference).** Reword all seven hazards as conditions, not causes. 882E §3.2.15 defines a hazard as "a real or potential condition that could lead to" a mishap. The old H3, H4 and H5 are causes.

### C. H3 reworded (A4)

> **H3: ARM state not guaranteed true.** The ARM/SAFE state that the vehicle shows, reports or acts on does not match what its outputs can do.

Causes (Fact, code reading):

- **a. ARM with no valid, checked command.** Station pad, radio and vehicle USB MAVLink ARM call `AO_FlightDirector_dispatch_signal` (`src/active_objects/ao_flight_director.cpp:263`). That call skips `command_handler_validate` (phase, Go/No-Go, test mode). The list's "OPEN BUG: ARM bypass" section already records this.
- **b. An output still pending after the vehicle leaves ARMED.** See F1.
- **c. Wrong ARMED/SAFE indication.**
  - Vehicle USB MAVLink ARM: `gcs_mavlink_handle_usb_frame` replies `MAV_RESULT_UNSUPPORTED` (`src/station/gcs_mavlink.cpp:241`). Then `src/active_objects/ao_telemetry.cpp:1642–1646` arms the vehicle.
  - The vehicle shows IDLE while the backup timers still count (F1).
  - The ARMED and DISARMED tones are `[[maybe_unused]]` (`src/notify/notify_backend_audio.cpp:25–26`), so ARM makes no sound.
  - The station "lock" indication never goes stale (whiteboard, "COP-P open checks", item 4).
- **d. ARM does different things by command path.** Only the CLI path (`AO_FlightDirector_process_command`, `ao_flight_director.cpp:272`, timer hooks at `:291–312`) starts and stops the backup timers.

Classification of cause c (Inference). The pad crew decides whether to approach the vehicle from these indications. That is 882E Table IV category 2, the bullet for software that displays safety-significant information that needs immediate operator action. It meets NASA §4.2 criterion a. A display alone does not meet criterion e ("detects, reports, and takes corrective action"). Files to add under cause c:

- `src/active_objects/ao_notify.cpp`
- `src/notify/notify_backend_led.cpp`
- `include/rocketchip/led_patterns.h`
- `src/drivers/ws2812_status.cpp`
- `src/cli/rc_os_dashboard.cpp` (the phase field)
- `src/station/gcs_mavlink.cpp` (the ACK)

### D. Findings

#### F1. PIO backup deploy timer: evaluation code, on by default (high severity)

History (Fact, git log):

- Added on 2026-03-29 in `e1f04386` ("IVP-89: PIO backup deployment timers — HW verified"), Stage 11 "PIO Safety Architecture", after a council review the same day.
- Design: `docs/decisions/WATCHDOG_SAFETY_ARCHITECTURE.md`, "Layer 3: PIO Dead Man's Switch (Primary Safety Mechanism)". It says the PIO timer is "the on-chip version of the discrete hardware fallback watchdog considered for the Gemini (dual-board redundancy) tier". Its status line still says "Council-reviewed, pending implementation".
- The first commit armed the timers on every CLI ARM with fixed values (15 s and 45 s, "VALIDATE defaults"). It had no off switch and no evaluation marking.
- Later commits: `5ed1cc92` (2026-04-06) took the values from the mission profile. `2469fc3e` (2026-04-15) was the IVP-130 shakedown. `860c3c93` (2026-05-21) fixed the PIO program lifecycle (LL 42). `cf9b0777` and `c3078f01` (2026-11-23) added the board gate `kPyroAvailable`.
- Agents made all of these commits. "HW verified" meant that an agent read GPIO 12 with GDB. Nathan did not test the feature.

Current state (Fact, `e8214dff`):

- `include/rocketchip/board_feather_rp2350.h:87` sets `kPyroAvailable = true` ("bench channels on GPIO 12/13"). `profiles/rocket.cfg:138` sets `HAS_PYRO 1`. `profiles/rocket.cfg:213–214` set the drogue timer to 15 s and the main timer to 45 s "from ARM", both tagged `VALIDATE`. So a CLI ARM on the vehicle image arms both timers.
- Only the CLI path starts or stops the timers (`ao_flight_director.cpp:272`, timer hooks at `:291–312`). The pad, radio and USB MAVLink paths use `dispatch_signal` (`:263`), which has no timer hooks.
- After a CLI ARM, these routes put the phase at IDLE while the timers still count:
  - auto-DISARM on a critical fault (`ao_flight_director.cpp:131–141`);
  - the ARMED timeout (`src/flight_director/flight_director.cpp:426–430`);
  - a pad, radio or USB DISARM.
- The count starts at ARM, not at launch. With no launch, the drogue pin goes high on the pad 15 s after a CLI ARM, and the main pin goes high at 45 s. The design doc says the timers load "at ARM time", so the design itself is part of the problem.
- A pad ARM does not start the timers. So there is no backup deploy after a pad ARM.
- After a cancel or disarm, the code hands the pins to SIO and writes 0 but never sets the SIO direction to output (`src/safety/pio_backup_timer.cpp:112–113`, `:136–141`: `gpio_set_function(SIO)` + `gpio_put(0)`, no `gpio_set_dir`; the output enable was set only through PIO at `pio/backup_timer.pio:67`). Inferred from code, not bench-verified: the pin is then probably undriven (floating, or held by a pad pull-down). (L2P5 finding CW-X5-06.)
- The backup-fire report latches are never cleared on disarm or re-arm (CW-X5-07).
- No code drives a pyro pin for the primary deploy. `fd_effect_log_pyro` (`ao_flight_director.cpp:189–204`) logs, latches a flag and cancels the backup timer.
- The whiteboard room-test row ("Opening-shock detector", "Arm:") says a pad ARM starts the backup timers. The code disagrees. I did not change that row.

Standards (Fact for the quoted text. The grading is Inference):

- NPR 7150.2D SWE-134 item i: "No single software event or action is allowed to initiate an identified hazard." A pad hold of more than 15 s after a CLI ARM breaks it.
- Pins that may float after disarm (inferred from code, not bench-verified): SWE-134 items a and c (known safe state).
- 882E Table IV category 1 (Autonomous): the timer fires with no operator. Table V: category 1 with Catastrophic or Critical gives SwCI 1, the highest rigor.
- Tracking: not in `docs/PROBLEM_REPORTS.md`. The list's OPEN BUG section covers only the validation bypass. L2P5 IDs: CW-B37-01 / CW-X5-01 (CONFIRMED), CW-X5-06, CW-X5-07, in `docs/audits/l2p5_manual_walk/L2P5_CLAUDE_WALK_FINDINGS_ALIGNED.md`.

For the plan (Inference):

- The timer re-evaluation (A5) comes first. Do not add a gate test or a bench check that locks in today's timer behaviour before that decision.
- Until the re-evaluation, the plan should say how the vehicle image stops arming the timers by default (Nathan: not on by default). How to do it (compile it out, a profile default, a dev-only gate) is Nathan's choice.
- If a primary pyro driver is added later, it goes in Tier 1. Any backup cancel must then wait for a confirmed primary fire.

#### F2. Uplink receive path and ARM-path files not on the list

Use the list's own test. Fact for the cited lines. The tier is a proposal.

| Add | Why | Tier |
|---|---|---|
| `starcom/src/ccsds/pltu.cpp`, `starcom/src/ccsds/crc32.cpp`, `starcom/include/starcom/ccsds/crc.h` | The CRC-32 check at `pltu.cpp:152–155` is the only software integrity check on an uplink ARM. The SX1276 hardware payload CRC-16 may be a second check; that is not verified (the shared modem config `kModemCfg2Default` sets RxPayloadCrcOn at `rfm95w.cpp:127`; the RX-side check in explicit-header mode is unverified against the SX1276 datasheet; a CRC-error packet is dropped at `rfm95w.cpp:314–325`; LoRa only). | 2 |
| `starcom/src/ccsds/space_packet.cpp`, `starcom/include/starcom/ccsds/space_packet.h`, `starcom/src/ccsds/v3.cpp`, `starcom/src/ccsds/uslp.cpp` | They decode the telecommand bit and the APID that route a frame to `starcom_handle_cmd_sdu` (`space_packet.cpp:35–39`, `ao_telemetry.cpp:1150–1167`). | 2 |
| `src/starcom_adapt/byte_pump.cpp` (`handle_air_frame`), `src/starcom_adapt/byte_pump.h` (`kCmdApid`) | This is the receive dispatch, not only the submit wrapper. The list keeps only lines 630–632. | 2 |
| `src/cli/rc_os.cpp` | It holds the station two-step "type ARM" confirm (`rc_os.cpp:320–350`), NPR 7150.2D SWE-134 item d. It also passes USB MAVLink bytes to the ARM path on both roles. | 2 |
| `src/cli/cli_menus.h` (permanent), `src/cli/cli_engine.h` | The ARM, DISARM, ABORT and RESET keys are at `cli_menus.h:52–55`. `Gate::kDevRuntime` is at `cli_engine.h:96–99`. The list plans to drop `cli_menus.h` after the debug-menu move. That would take the ARM keys off the list. | 2 |
| `lib/mavlink` parser (`mavlink_helpers.h`, `checksum.h`, `mavlink_msg_command_long.h`) | It parses the vehicle USB ARM. Same rule as `lib/lwgps`. | 2 |
| `src/safety/inject_arm_gate.cpp` / `.h` | Move from the temporary DEV_MODE table to permanent Tier 2. It has no DEV_MODE guard (`CMakeLists.txt:478`), and `command_handler.cpp:43` uses it to refuse ARM. | 2 |
| `include/rocketchip/fused_state.h` | The detectors read this type (`guard_evaluator.h:12` and `:76`). | 1 |
| `include/rocketchip/isa_atmosphere.h` | It converts pressure to altitude, which sets the main deploy height (`baro_dps310.cpp:214`). | 1 |
| `profiles/rocket.cfg`, `scripts/generate_profile.py`, `scripts/generate_fpft.py` | NASA-STD-8739.8B Table 1, SWE-134 row, task 3 covers "safety-critical loaded data". NPR 7150.2D SWE-136 needs validated tools. The generator puts no bounds on the timer values (L2P5 finding). | data / tool |

Basis for the uplink rows:

- Fact (882E Table IV): "No Safety Impact" excludes software that does "transport or resolve communication of safety-significant ... data". Framing that carries ARM is therefore not No Safety Impact.
- Inference: it is not Influential either. It carries the command itself, not information for an operator decision.
- Fact (NASA-STD-8739.8B Appendix A Table 2): "Data from an antenna gets corrupted" and "Missing or failed integrity checks on inputs" are listed as software hazard causes.
- This conflicts with the line 79 decision (B2). Nathan to rule.

#### F3. H5 (tick overrun or stall) coverage is uneven

Fact: everything on Core 0 runs on one cooperative QV scheduler and shares the buses. The list has `ao_logger` for H5 but not other code with the same timing reach:

- `src/active_objects/ao_led_engine.cpp` and `src/active_objects/ao_notify.cpp`.
- `src/log/rc_log.cpp`. LL 39 shows that it once stopped the IMU.
- `src/drivers/spi_bus.cpp`, the radio's bus (the counterpart of `i2c_master`).
- `src/logging/psram_init.cpp`. It writes the shared QMI flash interface with interrupts off. The list puts it in the "out" table (line 405) as mission-critical logging. This finding is about timing (H5), not the log payload.
- `src/cli/rc_os_commands.cpp`. Its log flush pauses Core 1 and runs `flash_safe_execute` with no phase check (`rc_os_commands.cpp:1207–1262`). The erase start has no phase check either (`src/active_objects/ao_rcos.cpp:1290`).

Two consistent fixes (Inference): list every Core 0 active object, or show isolation with a time budget for each handler (NASA-STD-8739.8B Table 1, SWE-134 row, task 4: partitioning).

#### F4. Smaller structure fixes

- `src/drivers/baro_dps310_limits.h`: neither flight build uses it (Fact). Only a host test and the Tiny 2350 scratch tool include it. So the flight baro path has no plausibility limits. Remove the row, or add a note.
- `include/rocketchip/job_relay.h` and `include/rocketchip/board_pico2.h`: no current flight image uses them (Fact). Mark them "no current image".
- H3 has no uplink-authentication item, and SDLS is not built (Fact). Add it as an open item.

#### F5. Stand-ins that became live code (seed list for the A6 audit)

Fact, code reading:

- `kPyroAvailable = true` and `HAS_PYRO 1` (F1) carry no stand-in tag, so they read as facts.
- There are 33 `VALIDATE` tags in `profiles/rocket.cfg`, `profiles/hab.cfg`, `src/fusion/confidence_gate.h`, `src/fusion/innovation_monitor.h` and `src/fusion/phase_qr.h`. The tag marks a stand-in, which is good.
- `src/telemetry/mavlink_rx.cpp:37–53` sends fixed parameters to a GCS that do not match the board: `RC_RADIO_PWR 20` (the board boots at 2 dBm), `RC_ESKF_RATE 200` (measured about 116 Hz, R-33), `RC_FW_VER 0.2`.
- The 200 Hz ESKF label began as the IMU poll rate divided by 5 in Stage 5 (whiteboard, AO / QEP row). It is not a requirement.
- The PIO backup timer itself (F1).

### E. Push gate rev 3 (added 2026-12-02)

Holds up (Fact): only the bench scripts write a PASS record (SWE-068); unmeasured values say "not measured"; a radio record needs a full 12/12; one re-run, and FLAKY is never a pass; setup faults are not re-run; `fixup!` commits are refused; the gate states what a tip PASS does not show.

Suggestions:

- **E1. Confirm the culprit.** Fact: `bisect_next` re-benches a PASS next to a FAIL, but never a FAIL, so one false FAIL can name a good commit. Bench a named commit again when it has only one FAIL (the tip rule). Cost: one run; the budget wording goes from 4 to 5.
- **E2. Check the base.** Fact: the push base counts as good with no bench. With MCU resets only (A9), a stuck board (`docs/FLASHING.md:367-368`) fails every step, and the gate names the first commit. Bench the base before it names the first commit.
- **E3. Unlisted files.** Fact: the class is 171 exact paths, and new files are not covered. Item 3 added 17 compiled files (`src/starcom_adapt/prox/`, `prox_gen/`) that are not in the list. `byte_pump.cpp` is listed only in part (`SAFETY_CRITICAL_FILES.md:239`). Build the planned check (`SAFETY_CRITICAL_FILES.md:418`, LL 40) after these commits land and before the list goes active. List a partly safety-critical file whole, or split it.
- **E4. Keep the failed output.** Fact: the flaky log keeps only the date, commit, runs and check name. Save the failed run's output in the off-repo archive, and put its path in the log line and the issue text (SWE-201). No root cause is asked.
- **E5. Test the fail paths.** If every validation push passes, bisect, FLAKY and INCONCLUSIVE stay untested (HW_GATE_DISCIPLINE Rule 4; LL 43, LL 49). Plant one failing commit in the set, or label those paths soft.
- **E6. Image check.** Fact: `record_lines` writes "DIFFERS" into a PASS note; the radio bench refuses to write a record. Fail the gate there too.
- **E7 (later). Same bench for every commit.** NPR 7150.2D asks more for safety-critical components: SWE-219 (MC/DC), SWE-220 (cyclomatic complexity 15 or lower, or a waiver), SWE-087 (code review). Consider checks by SwCI after B1.
- `bench_sim.py` drives the vehicle through the CLI ARM path only (H3 cause d). Add no backup-timer bench check until F1 is settled.

Withdrawn (2026-12-02): a blocking shape rule, a PRELIMINARY switch, a cold start before each bench, a repo copy of flaky logs, and `RC_RIG_VERSION` in the bench key.

### F. Open questions for Nathan

1. The severity for each hazard (B1).
2. The change to the line 79 decision for link state and COP-P framing (B2, F2).
3. How to turn the backup timer off by default before the re-evaluation (F1).
4. Whether `src/cli/rc_os.cpp`, `src/cli/cli_menus.h` and `src/cli/cli_engine.h` stay on the list permanently (F2).

### Sources

- NASA-STD-8739.8B: https://standards.nasa.gov/sites/default/files/standards/NASA/B/0/NASA-STD-87398-Revision-B.pdf
- NPR 7150.2D: https://nodis3.gsfc.nasa.gov/npg_img/N_PR_7150_002D_/N_PR_7150_002D_.pdf
- MIL-STD-882E w/Change 1: https://www.cto.mil/wp-content/uploads/2025/07/MIL-STD-882E-w_CHANGE-1.pdf
- NASA-GB-8719.13: https://s3vi.ndc.nasa.gov/ssri-kb/static/resources/nasa-gb-8719.13.pdf
- Repo: `docs/decisions/WATCHDOG_SAFETY_ARCHITECTURE.md`; `docs/audits/l2p5_manual_walk/L2P5_CLAUDE_WALK_FINDINGS_ALIGNED.md`; commits `e1f04386`, `5ed1cc92`, `2469fc3e`, `860c3c93`, `cf9b0777`, `c3078f01`.

---

## 2026-12-02 | Gemini 4 Neon (Antigravity) | independent review: push-isolation collision, partitioning, missing files, pre-commit and bench resets

**Scope.** I read tree `e8214dff`, recent `main` git history (last 50 and 200 commits), `scripts/hooks/pre-commit`, `scripts/ci/pre_push_gate.py`, `scripts/ci/bench_record.py`, `scripts/radio_link_bench.py`, `cmake/rc_version.cmake`, and `scripts/firmware_tree.py`. I checked them against NASA-STD-8739.8B, NPR 7150.2D, MIL-STD-882E w/Change 1, FAA AC 450.141-1A §6.1.1 and footnote 2, NASA-GB-8719.13 §2.1.6, and FAA AC 20-115D (7/21/17) §10.c(1) and Table 2. DO-330 is cited only as quoted in AC 20-115D §10. No board was used. Line numbers are for tree `e8214dff`.

**Prior entry.** I reviewed the 2026-12-01/02 Claude entry above and agree with its findings (including F1–F5 and E1–E7). Shared findings are not repeated below.

### A. Nathan's decisions from this review (2026-12-02)

- **A12. Align push-shape tooling and docs (complementary changes, keeping A7 non-blocking).** Keep the full safety-critical (NASA §4.2) and SwCI (882E Table V) list for classification, audits, and second-person review. Decouple push-alone isolation (`[isolate:safety-critical]`) to a narrower SwCI 1 (882E Table V) core so multi-commit chunks stay practical. Treat push-shape output as a planning aid (`pre_push_gate.py --plan`, `scripts/ci/split_push.py`, advisory info text) instead of a safety-deviation `WARNING`. Update `docs/agents/SESSION_CHECKLIST.md` item 6b to match.
- **A13. Require at least an MCU reset before non-radio bench re-runs.** Use `picotool reboot -f` (fits A9) until the switchable USB hub is integrated.
- **A14. Evaluate spatial and temporal partitioning on the RP2350.** Track this evaluation as a HIGH PRIORITY Open row in `AGENT_WHITEBOARD.md`.
- **A15. Unify tool assurance under one section.** Group code and data generators (`scripts/generate_profile.py`, `scripts/generate_fpft.py`, `tools/stars_prox/regenerate.py`) and proof-producing bench and gate scripts (`scripts/ci/pre_push_gate.py`, `scripts/radio_link_bench.py`, `scripts/ci/bench_record.py`, `scripts/flash_elf_halt_write.py`) under NPR 7150.2D SWE-136 (tools must be validated and accredited; it gives no TQL levels) and the TQL mapping in FAA AC 20-115D (7/21/17) §10.c(1) and Table 2, pp. 11-12 (reproduces the DO-178C Table 12-1 criteria-to-TQL mapping), in two tiers. Criteria 1 gives TQL-1/2/3/4 at software levels A/B/C/D, Criteria 2 gives TQL-4 at A/B and TQL-5 at C/D, and Criteria 3 gives TQL-5 at all levels. The AC labels Criteria 1 as Development and Criteria 2/3 as Verification but does not define the criteria, so calling the generators Criteria 1 and the gate and bench scripts Criteria 3 is our own classification. Generators whose output is flight code or data therefore need a stricter TQL than the gate and bench scripts (Criteria 3, TQL-5). DO-330 is background only, as quoted in AC 20-115D §10: it "contains its own complete set of objectives, activities, and life cycle data for tool qualification."
- **A16. Separate flight-build freeze and validation pipeline.** Flight releases need a dedicated freeze and validation pipeline that is stricter than daily iteration. Archive flight-release bench records outside local-only git notes.
- **A17. Exercise `ROCKETCHIP_DEV_MODE=OFF` ("test what you fly") more often than milestones.** Add a `ROCKETCHIP_DEV_MODE=OFF` cross-compile to `pre-commit`. Run a periodic field-image bench more often than milestone checkpoints.

### B. Findings

#### G1. Push-isolation collision rate and docs-vs-hook disconnect

- **Fact (git log on `main`).** 10 of the last 12 firmware commits (83%) and 48 of the last 62 firmware commits (77%) touch the 171-file `[isolate:safety-critical]` list. Adding the remaining safety-critical (NASA §4.2) files raises that hit rate to roughly 90%+.
- **Fact (`docs/agents/SESSION_CHECKLIST.md` 6b vs. `scripts/ci/pre_push_gate.py:362–386`).** Item 6b instructs agents to split every push that triggers a shape warning. `check_shape()` prints `WARNING [shape-isolate]` during `git push` and lets the push proceed.
- **Inference (A12).** Using one list forces either constant 1-commit pushes (which defeats 5-commit `tip-bisect`) or warning fatigue that looks like accepting a workflow deviation. Decouple full classification and SwCI (882E Table V) from push-alone isolation. Narrow `[isolate:safety-critical]` to a tight SwCI 1 (882E Table V) core (exclude `CMakeLists.txt` and broad glue). Present shape output as a planning hint (`--plan`, `split_push.py`) instead of a deviation `WARNING`.

#### G2. Spatial and temporal partitioning on the flat RP2350

- **Fact (NASA-GB-8719.13 §2.1.6; FAA AC 450.141-1A §6.1.1 and footnote 2).** NASA-GB-8719.13 §2.1.6 is the source of the rule that, without partitioning, all of the software is treated as safety-critical. FAA AC 450.141-1A §6.1.1 and footnote 2 say you may partition a safety item from non-safety code on the same processor, but the isolation then becomes a safety requirement that must be verified by testing appropriate for the highest-criticality function on that hardware.
  - **Support (added 2026-12-02, Fact; the line above is Gemini's text and is left as written).** MIL-STD-882E w/Change 1 Task 208.1 ("allocate and partition SCFs and SRFs in the software design architecture") and Appendix B.2.2.5a ("functional partitioning (modules), physical partitioning (processors)") are support only. An SCF is a safety-critical function and an SRF is a safety-related function. 882E has no rule that unpartitioned software inherits the highest criticality. That rule stays sourced to NASA-GB-8719.13 §2.1.6 and FAA AC 450.141-1A §6.1.1 and footnote 2.
- **Fact (repo architecture).** RocketChip runs one flat RP2350 address space and one cooperative QV scheduler on Core 0. The MPU enforces stack guards only (`PICO_USE_STACK_GUARDS=1`), not memory boundaries between Active Objects.
- **Inference (A14).** Per-handler time budgets mitigate H5 (temporal interference) only. Any compiled translation unit in the flight ELF can corrupt Flight Director or ESKF RAM via a pointer or buffer bug. State this single memory-domain limit explicitly in `standards/SAFETY_CRITICAL_FILES.md`. Keep coding standards, `-Werror`, and static analysis uniform across all compiled translation units. Evaluate RP2350 partitioning options (tracked in `AGENT_WHITEBOARD.md`).

#### G3. Additional files to classify and tier update

Fact for cited lines; tier assignment is Inference.

- `src/diag/tick_skip.cpp` and `src/diag/tick_skip.h` — included directly by `src/diag/qf_tick.h:20` (Tier 3, H5, safety-critical (NASA §4.2)).
- `src/telemetry/mavlink_rx.cpp` and `include/rocketchip/mavlink_rx.h` — parses USB MAVLink commands dispatched to ARM, DISARM, and abort at `src/active_objects/ao_telemetry.cpp:1638–1650` (Tier 2, H3/H4/H6, safety-critical (NASA §4.2)).
  - **Correction (audit 2026-12-02, Fact; the line above is Gemini's text and is left as written).** The USB MAVLink ARM, DISARM and abort parse is `mavlink_parse_char` at `src/active_objects/ao_telemetry.cpp:1626` in `AO_Telemetry_feed_usb_byte`; the dispatch at `:1638–1650` is in the same function. `mavlink_rx_feed_byte` (`mavlink_rx.cpp:293`) has no caller in `src/` or `include/` (only `test/test_mavlink_rx.cpp`), and `ao_telemetry.cpp:1292` calls `mavlink_rx_init` only. So ARM, DISARM and abort do not reach `mavlink_rx.*`, and the Tier 2 assignment in this line is not adopted: both files stay in `[not-safety-critical]` (`SAFETY_CRITICAL_FILES.md`, row for `mavlink_rx.cpp`).
- `src/active_objects/ao_logger.cpp` — add to **Tier 1 (H1, H2)** in addition to Tier 4 (H5). `AO_Logger_populate_fused_state()` (`src/active_objects/ao_flight_director.cpp:122`, `include/rocketchip/fused_state.h:53–56`) computes `baro_alt_rate_mps` and builds `FusedState` for the deploy guards.
- Missing companion headers for listed `.cpp` files or Tier 1/2/4/6 callers: `src/active_objects/ao_radio.h`, `src/active_objects/ao_telemetry.h`, `src/active_objects/ao_logger.h`, `src/active_objects/ao_rcos.h`, `src/logging/radio_config_storage.h`, `include/rocketchip/radio_config.h`, `include/rocketchip/radio_config_table.h`, `src/logging/crc32.h`, `src/logging/crc16_ccitt.h`, and `starcom/src/ccsds/space_packet_service.cpp` / `.h`.
- `EXTERNAL/etl-20.47.1` — compiled into `src/log/rc_log.cpp` and 33 flight files (H5 and shared memory domain).

#### G4. Unify verification and generation tool assurance (A15)

- **Fact (`standards/SAFETY_CRITICAL_FILES.md:387–397`).** The four proof-producing scripts (`scripts/flash_elf_halt_write.py`, `scripts/radio_link_bench.py`, `scripts/ci/pre_push_gate.py`, `scripts/ci/bench_record.py`) are labeled "process and assurance only."
- **Fact (NPR 7150.2D §4.4.8 SWE-136; FAA AC 20-115D (7/21/17) §10.c(1) and Table 2, pp. 11-12).** SWE-136 requires that tools be validated and accredited; it gives no TQL levels. The AC reproduces the DO-178C Table 12-1 criteria-to-TQL mapping: Criteria 1 gives TQL-1/2/3/4 at software levels A/B/C/D, Criteria 2 gives TQL-4 at A/B and TQL-5 at C/D, Criteria 3 gives TQL-5 at all levels. The AC labels Criteria 1 as Development and Criteria 2/3 as Verification but does not define the criteria, so calling the generators Criteria 1 and the gate and bench scripts Criteria 3 is our own classification. Verification tools that can fail to detect an error and code or data generators (`scripts/generate_profile.py`, `scripts/generate_fpft.py`, `tools/stars_prox/regenerate.py`) both require tool validation. DO-330 is background only, as quoted in AC 20-115D §10: it "contains its own complete set of objectives, activities, and life cycle data for tool qualification."
- **Inference.** Combine both groups in one Verification and Generation Tools section, with two TQL tiers inside it (FAA AC 20-115D Table 2; our classification): generators (Criteria 1, stricter) and the gate and bench scripts (Criteria 3, TQL-5). Add positive-control fault-injection tests proving each gate fails when a check breaks.

#### G5. `scripts/hooks/pre-commit` fail-open and stale-binary bugs

- **Fact (`scripts/hooks/pre-commit:82–93`).** Line 84 runs `cmake --build "${HOST_BUILD}"` without checking its exit code. `ctest` can run and pass on stale binaries after a compile error. Gate 2 (`clang-tidy`, line 69), Gate 3 (`build_host/`, line 82), and Gate 4 (`python pre_commit_matrix.py`, line 106) also skip silently if a tool or directory is missing.
- **Inference.** `tip-bisect` relies on `pre-commit` to cover every intermediate commit. Fix these fail-open paths before rev 3 moves from PRELIMINARY to active.

#### G6. Non-radio bench re-runs do not reset the board (A13)

- **Fact (`scripts/ci/bench_record.py:47–48`, `scripts/ci/pre_push_gate.py` `bench_twice_on_fail`).** `radio_link_bench.py` runs `--mcu-reset` (`picotool reboot -f`). `bench_sim.py` and `station_bench_sim.py` perform no board reset. When a role bench fails, `bench_twice_on_fail` re-runs immediately on dirty post-failure RAM and peripheral state.
- **Inference.** Require at least a verified `picotool reboot -f` MCU reset before non-radio bench re-runs (or before every role bench). This fits A9 until the switchable USB hub is integrated.

#### G7. "Test what you fly" (`ROCKETCHIP_DEV_MODE=ON`) and release-record durability (A16, A17)

- **Fact (`CMakeLists.txt:14–16`).** `ROCKETCHIP_DEV_MODE` defaults to `ON`. Every pre-push gate run benches a dev image (`bench_sim.py` and `radio_link_bench.py` need dev keys). `pre-commit` never builds `ROCKETCHIP_DEV_MODE=OFF`.
- **Fact (`scripts/ci/bench_record.py`, `standards/HW_GATE_DISCIPLINE.md` Rule 5).** `refs/notes/rc-bench` is local-only on the bench PC and is never pushed to `origin`.
- **Inference.** Add a `ROCKETCHIP_DEV_MODE=OFF` cross-compile to `pre-commit`. Run field-image benches more often than milestone checkpoints. Build a separate flight-release freeze and validation pipeline that archives bench records as immutable files in the release bundle or off-repo archive.
- **Fact (measured 2026-12-02, `a990f562`).** Inject symbols are present in the `ROCKETCHIP_DEV_MODE=OFF` images (`fault_inject.cpp` 14 of 14, `station_fault_inject.cpp` 7 of 7). No field-image symbol check is built. That work resumes at `AGENT_WHITEBOARD.md` line 193, "First-flight prod strip of test/inject (2026-08-23)". See `standards/SAFETY_CRITICAL_FILES.md`, the inject note.

#### G8. Split working-tree build identity

- **Fact (`cmake/rc_version.cmake:470–507`).** `kFirmwareTreeId` hashes the staged index. `kGitHash` reads `HEAD`, and `kBuildIdentity` runs `git describe --dirty` against `HEAD`.
- **Inference.** Clean bench-worktree builds match, so `pre-push` is unaffected. Local builds with staged edits report a clean `kFirmwareTreeId` next to an old `kGitHash` and a `-dirty` `kBuildIdentity`. Document this split or align local build output.

#### G9. `cmake/rc_version.cmake` runs a generated `.ps1` file without `-ExecutionPolicy Bypass`

- **Fact (`cmake/rc_version.cmake:199` on `grok/gate-irl-workflow`, `:198` on `main`).** `rc_write_lf` writes a temporary unsigned script (`rc_firmware_tree.txt.lf.ps1`) and runs `powershell -NoProfile -File "${_ps1}"` with no `-ExecutionPolicy Bypass` flag. On stock Windows where all PowerShell execution policy scopes are `Undefined` (default `Restricted`), PowerShell blocks the script. That breaks CMake reconfigure during `pre-commit` and fails `ctest` test `scripts_firmware_tree`. Shells that inherit `PSExecutionPolicyPreference=Bypass` from a parent harness mask the bug, which is why some agent shells do not hit it. The repo's own `docs/agents/SESSION_CHECKLIST.md:90` and `docs/agents/DEBUG_PROBE_NOTES.md:34` already pass `-ExecutionPolicy Bypass` for `.ps1` scripts.
- **Inference.** Fix `rc_write_lf` in `cmake/rc_version.cmake` by adding `-ExecutionPolicy Bypass` to the `powershell` command, or replace the PowerShell subprocess with `configure_file(... NEWLINE_STYLE LF)` so Windows execution policy cannot break CMake or `scripts_firmware_tree`.

### Sources

- NASA-STD-8739.8B, NPR 7150.2D, MIL-STD-882E w/Change 1, and NASA-GB-8719.13 (URLs in the 2026-12-01 entry above).
- FAA AC 450.141-1A §6.1.1 and footnote 2: https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_450.141-1A_Computing_System_Safety_20210816_v1_(002).pdf
- NASA-GB-8719.13 §2.1.6 (caveats with software hazard controls).
- FAA AC 20-115D (7/21/17) §10.c(1) and Table 2, pp. 11-12 (reproduces the DO-178C Table 12-1 criteria-to-TQL mapping): https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_20-115D.pdf. Criteria 1 gives TQL-1/2/3/4 at software levels A/B/C/D, Criteria 2 gives TQL-4 at A/B and TQL-5 at C/D, Criteria 3 gives TQL-5 at all levels. The AC labels Criteria 1 as Development and Criteria 2/3 as Verification but does not define the criteria, so calling the generators Criteria 1 and the gate and bench scripts Criteria 3 is our own classification. DO-330 is cited only as quoted in AC 20-115D §10: it "contains its own complete set of objectives, activities, and life cycle data for tool qualification."
- Repo: `e8214dff` (`scripts/hooks/pre-commit`, `scripts/ci/pre_push_gate.py`, `scripts/ci/bench_record.py`, `scripts/radio_link_bench.py`, `cmake/rc_version.cmake`, `scripts/ci/firmware_paths.txt`, `standards/SAFETY_CRITICAL_FILES.md`, `src/active_objects/ao_flight_director.cpp`, `include/rocketchip/fused_state.h`, `src/diag/qf_tick.h`, `src/diag/tick_skip.cpp`, `src/telemetry/mavlink_rx.cpp`).
