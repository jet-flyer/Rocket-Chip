# Cross-section flag review — scf_graph.py, 2026-12-02

**Source:** `scripts/audit/scf_graph.py` (staged in `Rocket-Chip-gate-irl`, MD5 2da0a86d…), run on the four flight builds at tree 96a29c78. JSON SHA-256 90bb8c38…7944. It reports 46 `[not-safety-critical]` files that reach a safety-critical file, and 114 safety-critical-to-NSC include pairs across 41 SC files. Evidence line numbers are firmware sources at 96a29c78. This is a working file. It does not edit `standards/SAFETY_CRITICAL_FILES.md` or `firmware_paths.txt`, and it makes no commit.

*Provenance (2026-12-11): this working file existed only as a loose file, `Documents\rc-flag-review-2026-12-02.md`, written during the `scf_graph.py` work in the `Rocket-Chip-gate-irl` worktree, and was never committed. The 2026-12-11 workspace cleanup found it and copied it here unchanged, apart from this note, so its 160 verdicts (8 RECLASSIFY, 14 UNSURE) are tracked. The author agent is not named in the file. Check it against `standards/SAFETY_CRITICAL_FILES.md` before acting on any RECLASSIFY or UNSURE row, because the list has been reworked since tree `96a29c78`.*

**Verdicts:** CLEAR: the dependency is acceptable as classified. RECLASSIFY: the NSC file should move into a tier. UNSURE: no source settles it, and a named ruling is needed.

## Totals

| | Rows | CLEAR | RECLASSIFY | UNSURE |
|---|---|---|---|---|
| NSC file reaches SC | 46 | 40 | 2 | 4 |
| SC includes NSC (pairs) | 114 | 98 | 6 | 10 |
| All flags | 160 | 138 | 8 | 14 |

A pair row's verdict follows the NSC header it pulls in. The distinct files behind the RECLASSIFY and UNSURE rows are `telemetry_encoder.cpp`/`.h`, `rfm95w_airtime.cpp`, `flight_download.cpp`/`.h` and `flight_table.cpp`/`.h`.

## RECLASSIFY

### R1. `src/telemetry/telemetry_encoder.cpp` and `include/rocketchip/telemetry_encoder.h`: Tier 2, H3 cause c (wrong ARM indication)

Fix item (not fixed here):

- `telemetry_encoder.cpp:171-172` define `kFlightStateLanded = 5` and `kFlightStateError = 6`. The comment at `:168` gives the old state set: IDLE, ARMED, BOOST, COAST, DESCENT, LANDED, ERROR.
- The current enum (`src/flight_director/flight_state.h:39-48`) is: 0 kIdle, 1 kArmed, 2 kBoost, 3 kCoast, 4 kDrogueDescent, 5 kMainDescent, 6 kLanded, 7 kAbort, 8 kFault.
- `flight_state_to_mav_state` (`:174-185`) therefore reports MainDescent (5) as STANDBY ("LANDED"), Landed (6) as CRITICAL ("ERROR"), and Abort (7) and Fault (8) as BOOT (default).
- `mav_base_mode` (`:205-211`) sets `MAV_MODE_FLAG_SAFETY_ARMED` only for states 1-4, so MainDescent reports disarmed. Whether Abort and Fault should report armed needs the Flight Director's own definition.
- `encode_heartbeat` uses both (`:245-247`). The station's QGC output reaches the encoder through `gcs_mavlink.h:11`.
- History: `kMainDescent` came in `7a8b613b` (2026-03-25). The encoder constants were last touched in `6f7efbfc` (2026-03-26) with the old numbering.
- The host test asserts the stale mapping: `test/test_telemetry_encoder.cpp:289` (5 -> STANDBY) and `:291` (6 -> CRITICAL). It must change with the fix.
- Why Tier 2: EVAL section C, H3 cause c (operator ARM indication, 882E Table IV category 2).

### R2. `src/drivers/rfm95w_airtime.cpp`: Tier 6, H5 and H7

- `ao_radio.cpp:379-382` sets the live radio TX timeout: `rfm95w_set_tx_timeout_us(&s.radio, rfm95w_airtime_us(sf, bw, kMaxPayload) * 2U)`. That value replaces the listed Tier 6 constant `kTxTimeoutUs` (`rfm95w.h:80`) as the threshold in `rfm95w.cpp:266-268`.
- The same function sets the ACK-retry timeout (`ao_radio.cpp:388-395`).
- `{S}:509` groups this file with "Carry or display information on the downlink or the display". That reason does not hold for this file. `radio_config_airtime.h` (MAC windows only) stays CLEAR.

## UNSURE

### U1. `src/logging/flight_download.cpp` / `.h` (H5)

- **Facts:**
  - `kStepBudgetUs = 2000` (`flight_download.cpp:26`). `step_payload` loops until that budget runs out or 4096 bytes are sent (`:92-93`), once on each RCOS tick (`ao_rcos.cpp:1031`).
  - The `d` key has no gate (`cli_menus.h:29`), and `AO_RCOS_start_download_flight` (`ao_rcos.cpp:1317`) checks only busy, table loaded and count. There is no flight-phase check.
- **Sources tried:**
  - `{S}:113` refers to "the per-handler time budgets (H5)", but none is defined.
  - EVAL:171 only proposes "a time budget for each handler".
  - `docs/audits/cla_rbm/COMPUTATIONAL_LOAD_ANALYSIS.md` section 3 is Stage 7 (2026-03-08) and predates the active-object design.
  - Commit `3fee886d` ("Non-blocking flight download job") states no budget.
  - `{S}:495`/`:508` assert that the log payload "cannot ... stall the tick", but give no number.
- **Ruling needed:** Nathan sets the Core 0 time budget per dispatch (us). Either a 2 ms RCOS step fits inside it, or `AO_RCOS_start_download_flight` gets a flight-phase gate (Idle/Landed only).

### U2. `src/logging/flight_table.cpp` / `.h` (H3 via Go/No-Go; H5/flash integrity)

- **Facts:**
  - `flight_table_count` feeds `kHealthFlashOk` (`health_monitor.cpp:401-403`), then `gng->flash_available` (`:759`), then the Go/No-Go "Flash" station (`go_nogo_checks.cpp:85-86`), which must be GO before ARM.
  - `flight_table_add_entry` sets `next_free_sector` from the entry with no range check (`flight_table.cpp:54`).
  - The loaded table is checked only by CRC (`flash_flush.cpp:156-193`).
  - The flush start sector has only an upper-bound check (`flash_flush.cpp:352-353`). Nothing ensures `start_sector >= kFlightLogStart / kFlashSectorSize`. The download path checks both bounds (`rc_os_commands.cpp:1399-1400`).
- **Sources tried:**
  - `{S}:495` puts flight_table out as "mission-critical".
  - `{S}:508` leaves a similar Go/No-Go input (`psram_check_policy.h`) as "review".
  - No line rules on the Flash station.
- **Ruling needed:**
  - (a) Is the Go/No-Go "Flash" station a safety interlock or a mission-readiness check? If it is a safety interlock, flight_table moves to Tier 2 (H3).
  - (b) Should a lower-bound check on the flush start sector be added in `flash_flush.cpp` (Tier 4)?

## Settled from the sources (were UNSURE)

- **Link-state files** (`station_bar_mode.h`, Prox-1 `prox_*`, `radio_config_airtime.h`): CLEAR.
  - `{S}:414`: "The rest of link-state numbers, Prox-1, and COP-P framing carry or display information and do not command. They are in `[not-safety-critical]` because nothing in them arms, deploys or aborts (the NASA 4.2 test), not because of an 882E category. They are still graded SwCI 3 or 4 and not dismissed."
  - Also `:511` (Prox-1, "Link state; bookkeeping that does not command") and `:513` (display helpers, `station_bar_mode.h`).
  - B2 (EVAL:66-69, open question F.2 at EVAL:209) changes only the 882E grading. The in/out test is now NASA 4.2 (`{S}:19`, "A file is out only when it fails the NASA section 4.2 test").
  - Caveat: the list is "PRELIMINARY, to be approved by Nathan" (`{S}:3`).
  - Note: the MAC windows sized through `radio_config_airtime.h` (`byte_pump.cpp:72-88`) set the token turnaround that Tier 6 H7 (`mac.cpp:516`) counts.
- **`station_dio_bench.*`:** CLEAR.
  - `{S}:467`: "DIO1/DIO2 jumper (`j`), Q31 FIFO (`n`), and force TX timeout (`o`) are already under `ROCKETCHIP_DEV_MODE`."
  - `{S}:470`: "After the move, the debug menu drops off the safety list, because its action items will not be in field images."
  - The script confirms these files are built only in `build_flight` and `build_station_flight`, not in either field build.
  - Inconsistency for Nathan: `src/active_objects/radio_tx_force.h` is also dev-only but is listed in Tier 6.

## Spot-check of 10 CLEAR rows (seeded random sample)

| Row | Evidence | Line at that place | Result |
|---|---|---|---|
| P4 | src/active_objects/ao_logger.cpp:15 | `#include "rocketchip/pcm_frame.h"` | OK |
| P45 | src/cli/rc_os_commands.cpp:122 | `#include "rocketchip/psram_check_policy.h"` | OK |
| N3 | include/rocketchip/vehicle_met.h:9 | `#include "flight_director/flight_state.h"` | OK |
| N40 | starcom/include/starcom/adapters/phy.h:9 | `#include "starcom/ccsds/pltu.h"` | OK |
| P106 | starcom/include/starcom/ccsds/pltu.h:10 | `#include "starcom/ccsds/types.h"` | OK |
| P25 | src/active_objects/ao_rf_manager.cpp:21 | `#include "diag/radio_rate_counters.h"` | OK |
| P43 | src/cli/rc_os.cpp:16 | `#include "cli/rc_os_debug.h"` | OK |
| P97 | src/station/gcs_mavlink.h:10 | `#include "rocketchip/station_output_mode.h"` | OK |
| N11 | src/logging/data_convert.cpp:5 | `#include "data_convert.h"` | OK |
| P54 | src/cli/rc_os_commands.cpp:133 | `#include "logging/ring_buffer.h"` | OK |

Reasons rechecked for the same rows:
- P25: `ao_rf_manager.cpp:343`/`:345` only reset a counter window.
- P43: `rc_os.cpp` includes `rc_os_debug.h` but calls nothing from it.
- P97: `gcs_mavlink.h:112-113` uses the output mode only to choose ANSI output.
- N3: `vehicle_met.h:33-44` only reads the phase.
- P4: `ao_logger.cpp:243-253` encodes log events.
- P45: `rc_os_commands.cpp:708` is the readout's only `psram_check` call.

All 10 hold.

## NSC file reaches a safety-critical file (46)

| # | File | Include | Verdict | Reason | Evidence |
|---|---|---|---|---|---|
| N1 | `include/rocketchip/radio_config_airtime.h` | include/rocketchip/radio_config_table.h | **CLEAR** | MAC window airtime query, link state; settled by SAFETY_CRITICAL_FILES.md:414, :509 (H7 coupling noted, see UNSURE notes) | include/rocketchip/radio_config_airtime.h:14 |
| N2 | `include/rocketchip/rc_debug.h` | include/rocketchip/rc_log.h | **CLEAR** | debug print macros over rc_log; no state | include/rocketchip/rc_debug.h:11 |
| N3 | `include/rocketchip/vehicle_met.h` | src/flight_director/flight_state.h | **CLEAR** | mission clock for display; vehicle_met.h:3-5 "station displays the result", does not choose T0 | include/rocketchip/vehicle_met.h:9 |
| N4 | `src/cli/rc_os_debug.cpp` | include/rocketchip/rc_log.h; src/cli/rc_os_commands.h | **CLEAR** | ESKF live readout, read-only; SAFETY_CRITICAL_FILES.md:492 | src/cli/rc_os_debug.cpp:10; src/cli/rc_os_debug.cpp:7 |
| N5 | `src/diag/diag_radio_precondition.cpp` | include/rocketchip/board.h; include/rocketchip/rc_log.h; src/drivers/rfm95w.h | **CLEAR** | boot log of radio RegVersion readback (diag_radio_precondition.cpp:5-15); called only from diag_stats | src/diag/diag_radio_precondition.cpp:8; src/diag/diag_radio_precondition.cpp:9; src/diag/diag_radio_precondition.cpp:7 |
| N6 | `src/diag/diag_stats.cpp` | include/rocketchip/board.h; include/rocketchip/job.h; include/rocketchip/rc_log.h; include/rocketchip/sensor_seqlock.h; lib/qep/qp_port.h; src/active_objects/ao_flight_director.h; src/active_objects/ao_health_monitor.h; src/active_objects/ao_led_engine.h; src/active_objects/ao_logger.h; src/active_objects/ao_notify.h; src/active_objects/ao_radio.h; src/active_objects/ao_rcos.h; src/active_objects/ao_telemetry.h; src/core1/sensor_core1.h; src/drivers/mcu_temp.h; src/drivers/spi_bus.h; src/safety/health_monitor.h | **CLEAR** | read-only stats dump of AO/queue/health state for the CLI | src/diag/diag_stats.cpp:16; src/diag/diag_stats.cpp:13,70; src/diag/diag_stats.cpp:17; src/diag/diag_stats.cpp:68; src/diag/diag_stats.cpp:79; src/diag/diag_stats.cpp:60; src/diag/diag_stats.cpp:61; src/diag/diag_stats.cpp:62; src/diag/diag_stats.cpp:63; src/diag/diag_stats.cpp:64; src/diag/diag_stats.cpp:59; src/diag/diag_stats.cpp:65; src/diag/diag_stats.cpp:66; src/diag/diag_stats.cpp:69,75; src/diag/diag_stats.cpp:58; src/diag/diag_stats.cpp:14; src/diag/diag_stats.cpp:67 |
| N7 | `src/diag/link_baseline.cpp` | include/rocketchip/rc_log.h; src/starcom_adapt/byte_pump.h; starcom/include/starcom/ccsds/copp.h | **CLEAR** | link airtime/byte counters (ao_radio.cpp:190 link_baseline_note_air); link state, SAFETY_CRITICAL_FILES.md:414 | src/diag/link_baseline.cpp:9; src/diag/link_baseline.cpp:11; src/diag/link_baseline.cpp:10 |
| N8 | `src/diag/radio_rate_counters.cpp` | include/rocketchip/rc_log.h | **CLEAR** | rate counters only; rc_log for dump | src/diag/radio_rate_counters.cpp:8 |
| N9 | `src/diag/station_dio_bench.cpp` | include/rocketchip/board.h; include/rocketchip/job.h; include/rocketchip/rc_log.h; src/active_objects/ao_flight_director.h; src/active_objects/ao_radio.h; src/active_objects/ao_telemetry.h; src/drivers/spi_bus.h; src/flight_director/flight_state.h | **CLEAR** | DEV_MODE-only (built only in dev builds per scf_graph some_builds_only); settled by SAFETY_CRITICAL_FILES.md:467, :470 | src/diag/station_dio_bench.cpp:20; src/diag/station_dio_bench.cpp:10; src/diag/station_dio_bench.cpp:12; src/diag/station_dio_bench.cpp:17; src/diag/station_dio_bench.cpp:15; src/diag/station_dio_bench.cpp:16; src/diag/station_dio_bench.cpp:19; src/diag/station_dio_bench.cpp:18 |
| N10 | `src/drivers/rfm95w_airtime.cpp` | src/drivers/rfm95w.h | **RECLASSIFY** | Tier 6 H5/H7: rfm95w_airtime_us sets the live TX timeout (ao_radio.cpp:379-382) and ACK retry (:388-395); the SCF:509 reason "carry or display" is wrong | src/drivers/rfm95w_airtime.cpp:9 |
| N11 | `src/logging/data_convert.cpp` | via src/logging/data_convert.h > include/rocketchip/fused_state.h | **CLEAR** | FusedState->TelemetryState copy, const input (data_convert.cpp:55); flight_state copied verbatim (:91) and overwritten from FD for radio (ao_telemetry.cpp:681-683); SAFETY_CRITICAL_FILES.md:495 | src/logging/data_convert.cpp:5 -> src/logging/data_convert.h:10 |
| N12 | `src/logging/data_convert.h` | include/rocketchip/fused_state.h | **CLEAR** | declarations only (data_convert.h:16,20); see data_convert.cpp | src/logging/data_convert.h:10 |
| N13 | `src/logging/flash_scratch.cpp` | include/rocketchip/rc_log.h | **CLEAR** | test affordance, loop behind ROCKETCHIP_FLASH_STALL_SCRATCH default OFF; SAFETY_CRITICAL_FILES.md:137, :508 | src/logging/flash_scratch.cpp:6 |
| N14 | `src/logging/flight_download.cpp` | include/rocketchip/rc_log.h; src/logging/flash_flush.h | **UNSURE** | busy loop up to kStepBudgetUs=2000 (flight_download.cpp:26, :92-93) each RCOS tick, no phase gate (ao_rcos.cpp:1317); no H5 budget defined anywhere | src/logging/flight_download.cpp:13; src/logging/flight_download.cpp:12 |
| N15 | `src/logging/flight_download.h` | src/logging/flash_job_plan.h | **UNSURE** | interface of flight_download.cpp; same ruling | src/logging/flight_download.h:15 |
| N16 | `src/logging/flight_table.cpp` | src/logging/crc32.h | **UNSURE** | count feeds Go/No-Go Flash station (health_monitor.cpp:401-403, :759; go_nogo_checks.cpp:85); next_free_sector set with no range check (flight_table.cpp:54) | src/logging/flight_table.cpp:8 |
| N17 | `src/logging/flight_table.h` | include/rocketchip/flash_layout.h | **UNSURE** | interface of flight_table.cpp; same ruling | src/logging/flight_table.h:11 |
| N18 | `src/logging/log_decimator.cpp` | via src/logging/log_decimator.h > include/rocketchip/fused_state.h | **CLEAR** | box-car average of a local FusedState copy (ao_logger.cpp:346-351); flight_state copied, not averaged (log_decimator.cpp:85); SAFETY_CRITICAL_FILES.md:495 | src/logging/log_decimator.cpp:6 -> src/logging/log_decimator.h:10 |
| N19 | `src/logging/log_decimator.h` | include/rocketchip/fused_state.h | **CLEAR** | declarations (log_decimator.h:22,25) | src/logging/log_decimator.h:10 |
| N20 | `src/logging/pcm_frame.cpp` | include/rocketchip/board.h; src/logging/crc16_ccitt.h | **CLEAR** | log frame encode/CRC; board.h used for board name only (pcm_frame.cpp:8, :170); decode has no firmware caller | src/logging/pcm_frame.cpp:8; src/logging/pcm_frame.cpp:10 |
| N21 | `src/notify/notify_backend_audio.cpp` | src/notify/notify_resolver.h | **CLEAR** | no-op stub (notify_backend_audio.cpp:33-35), tones [[maybe_unused]] (:24-28); re-review when audio is built (SAFETY_CRITICAL_FILES.md:513) | src/notify/notify_backend_audio.cpp:14 |
| N22 | `src/starcom_adapt/prox/compat/qassert.h` | lib/qep/qp_port.h | **CLEAR** | shim: only #include "qp_port.h" (qassert.h:9); no code | src/starcom_adapt/prox/compat/qassert.h:9 |
| N23 | `src/starcom_adapt/prox/compat/qf_port.h` | lib/qep/qp_port.h | **CLEAR** | shim: #include "qp_port.h" and typedef QEvt QEvent (qf_port.h:10,12) | src/starcom_adapt/prox/compat/qf_port.h:10 |
| N24 | `src/starcom_adapt/prox/prox_comm.cpp` | via src/starcom_adapt/prox/prox_comm.h > starcom/include/starcom/ccsds/mac.h | **CLEAR** | Prox-1 link state, does not command; settled by SAFETY_CRITICAL_FILES.md:414, :511 | src/starcom_adapt/prox/prox_comm.cpp:4 -> src/starcom_adapt/prox/prox_comm.h:13 |
| N25 | `src/starcom_adapt/prox/prox_comm.h` | starcom/include/starcom/ccsds/mac.h | **CLEAR** | Prox-1 link state, does not command; settled by SAFETY_CRITICAL_FILES.md:414, :511 | src/starcom_adapt/prox/prox_comm.h:13 |
| N26 | `src/starcom_adapt/prox/prox_comm_change_impl.cpp` | starcom/include/starcom/ccsds/mac.h | **CLEAR** | Prox-1 link state, does not command; settled by SAFETY_CRITICAL_FILES.md:414, :511 | src/starcom_adapt/prox/prox_comm_change_impl.cpp:17 |
| N27 | `src/starcom_adapt/prox/prox_config.h` | include/rocketchip/radio_config_table.h; src/flight_director/mission_profile_data.h | **CLEAR** | Prox-1 link state, does not command; settled by SAFETY_CRITICAL_FILES.md:414, :511 | src/starcom_adapt/prox/prox_config.h:13; src/starcom_adapt/prox/prox_config.h:12 |
| N28 | `src/starcom_adapt/prox/prox_guards_impl.cpp` | starcom/include/starcom/ccsds/mac.h | **CLEAR** | Prox-1 link state, does not command; settled by SAFETY_CRITICAL_FILES.md:414, :511 | src/starcom_adapt/prox/prox_guards_impl.cpp:10 |
| N29 | `src/starcom_adapt/prox/prox_other_rows_impl.cpp` | starcom/include/starcom/ccsds/mac.h | **CLEAR** | Prox-1 link state, does not command; settled by SAFETY_CRITICAL_FILES.md:414, :511 | src/starcom_adapt/prox/prox_other_rows_impl.cpp:10 |
| N30 | `src/starcom_adapt/prox/prox_run.c` | via src/starcom_adapt/prox/proximpl.h > src/starcom_adapt/prox/compat/qf_port.h > lib/qep/qp_port.h | **CLEAR** | Prox-1 link state, does not command; settled by SAFETY_CRITICAL_FILES.md:414, :511 | src/starcom_adapt/prox/prox_run.c:macro/unattributed -> src/starcom_adapt/prox/proximpl.h:19 -> src/starcom_adapt/prox/compat/qf_port.h:10 |
| N31 | `src/starcom_adapt/prox/proximpl.h` | via src/starcom_adapt/prox/compat/qf_port.h > lib/qep/qp_port.h | **CLEAR** | Prox-1 link state, does not command; settled by SAFETY_CRITICAL_FILES.md:414, :511 | src/starcom_adapt/prox/proximpl.h:19 -> src/starcom_adapt/prox/compat/qf_port.h:10 |
| N32 | `src/starcom_adapt/prox_gen/prox.c` | via src/starcom_adapt/prox/proximpl.h > src/starcom_adapt/prox/compat/qf_port.h > lib/qep/qp_port.h | **CLEAR** | generated Prox-1 machine; SAFETY_CRITICAL_FILES.md:511 | src/starcom_adapt/prox_gen/prox.c:macro/unattributed -> src/starcom_adapt/prox/proximpl.h:19 -> src/starcom_adapt/prox/compat/qf_port.h:10 |
| N33 | `src/starcom_adapt/prox_gen/prox.h` | via src/starcom_adapt/prox/compat/qassert.h > lib/qep/qp_port.h | **CLEAR** | generated Prox-1 header; SAFETY_CRITICAL_FILES.md:511 | src/starcom_adapt/prox_gen/prox.h:12 -> src/starcom_adapt/prox/compat/qassert.h:9 |
| N34 | `src/station/station_idle_tick.cpp` | include/rocketchip/sensor_seqlock.h; include/rocketchip/shared_state.h; src/core1/sensor_core1.h; src/drivers/gps_pa1010d.h; src/drivers/i2c_master.h; src/drivers/mcu_temp.h | **CLEAR** | station-only GPS poll; I2C read runs from the I2C IRQ (station_idle_tick.cpp:5); probe bounded by kI2cMasterDefaultTimeoutUs (:61) | src/station/station_idle_tick.cpp:10; src/station/station_idle_tick.cpp:11; src/station/station_idle_tick.cpp:12; src/station/station_idle_tick.cpp:13; src/station/station_idle_tick.cpp:14; src/station/station_idle_tick.cpp:15 |
| N35 | `src/telemetry/mavlink_rx.cpp` | lib/mavlink/common/mavlink.h; src/flight_director/flight_state.h | **CLEAR** | ACK factory and param table only; mavlink_rx_feed_byte (:293) has no firmware caller; SAFETY_CRITICAL_FILES.md:510 | src/telemetry/mavlink_rx.cpp:17; src/telemetry/mavlink_rx.cpp:8 |
| N36 | `src/telemetry/telemetry_encoder.cpp` | include/rocketchip/radio_config.h; lib/mavlink/common/mavlink.h; src/logging/crc16_ccitt.h; src/safety/health_monitor.h | **RECLASSIFY** | Tier 2 H3 cause c: stale FlightPhase mapping (telemetry_encoder.cpp:171-172, :174-185, :205-211) misreports ARM state to the GCS | src/telemetry/telemetry_encoder.cpp:12; src/telemetry/telemetry_encoder.cpp:25; src/telemetry/telemetry_encoder.cpp:15; src/telemetry/telemetry_encoder.cpp:13 |
| N37 | `starcom/adapters/rp2350/phy.cpp` | via starcom/include/starcom/adapters/phy.h > starcom/include/starcom/ccsds/pltu.h | **CLEAR** | phyUncodedEncode/Decode (phy.cpp:11,21) have no caller in src/ or starcom/src | starcom/adapters/rp2350/phy.cpp:6 -> starcom/include/starcom/adapters/phy.h:9 |
| N38 | `starcom/adapters/rp2350/radio_bus.cpp` | via starcom/include/starcom/adapters/radio_bus.h > starcom/include/starcom/adapters/radio_port.h > starcom/include/starcom/adapters/loopback.h > starcom/include/starcom/ccsds/pltu.h | **CLEAR** | empty TU (radio_bus.cpp:1-6); templates only in radio_bus.h | starcom/adapters/rp2350/radio_bus.cpp:6 -> starcom/include/starcom/adapters/radio_bus.h:9 -> starcom/include/starcom/adapters/radio_port.h:9 -> starcom/include/starcom/adapters/loopback.h:9 |
| N39 | `starcom/include/starcom/adapters/loopback.h` | starcom/include/starcom/ccsds/pltu.h | **CLEAR** | test loopback adapter; adapters out per SAFETY_CRITICAL_FILES.md:512 | starcom/include/starcom/adapters/loopback.h:9 |
| N40 | `starcom/include/starcom/adapters/phy.h` | starcom/include/starcom/ccsds/pltu.h | **CLEAR** | declarations for phy.cpp; no firmware caller | starcom/include/starcom/adapters/phy.h:9 |
| N41 | `starcom/include/starcom/adapters/radio_bus.h` | via starcom/include/starcom/adapters/radio_port.h > starcom/include/starcom/adapters/loopback.h > starcom/include/starcom/ccsds/pltu.h | **CLEAR** | SPI/GPIO templates (radio_bus.h:24-45); no firmware instantiation found | starcom/include/starcom/adapters/radio_bus.h:9 -> starcom/include/starcom/adapters/radio_port.h:9 -> starcom/include/starcom/adapters/loopback.h:9 |
| N42 | `starcom/include/starcom/adapters/radio_port.h` | via starcom/include/starcom/adapters/loopback.h > starcom/include/starcom/ccsds/pltu.h | **CLEAR** | adapter port type; SAFETY_CRITICAL_FILES.md:512 | starcom/include/starcom/adapters/radio_port.h:9 -> starcom/include/starcom/adapters/loopback.h:9 |
| N43 | `starcom/include/starcom/ccsds/space_packet_service.h` | starcom/include/starcom/ccsds/space_packet.h | **CLEAR** | included by no firmware file; SAFETY_CRITICAL_FILES.md:512 | starcom/include/starcom/ccsds/space_packet_service.h:9 |
| N44 | `starcom/src/ccsds/cop1.cpp` | starcom/include/starcom/ccsds/pltu.h | **CLEAR** | COP-1 not referenced anywhere in src/ | starcom/src/ccsds/cop1.cpp:7 |
| N45 | `starcom/src/ccsds/space_packet_service.cpp` | via starcom/include/starcom/ccsds/space_packet_service.h > starcom/include/starcom/ccsds/space_packet.h | **CLEAR** | no firmware caller; SAFETY_CRITICAL_FILES.md:512 | starcom/src/ccsds/space_packet_service.cpp:6 -> starcom/include/starcom/ccsds/space_packet_service.h:9 |
| N46 | `starcom/src/ccsds/uslp.cpp` | starcom/include/starcom/ccsds/crc.h | **CLEAR** | live only when coppInitUslp sets e.uslp (copp.cpp:302-306, :538-540); firmware calls coppInit (byte_pump.cpp:453); joins Tier 2 if enabled (SAFETY_CRITICAL_FILES.md:293, :512) | starcom/src/ccsds/uslp.cpp:9 |

## Safety-critical file includes an NSC file (114 pairs)

| # | File | Include | Verdict | Reason | Evidence |
|---|---|---|---|---|---|
| P1 | `include/rocketchip/radio_config.h` | `include/rocketchip/telemetry_encoder.h` | **RECLASSIFY** | pulls in the encoder whose ARM mapping is stale (Tier 2 H3c) | include/rocketchip/radio_config.h:16 |
| P2 | `include/rocketchip/radio_config_table.h` | `include/rocketchip/telemetry_state.h` | **CLEAR** | POD wire struct (telemetry_state.h:40 flight_state byte); no logic | include/rocketchip/radio_config_table.h:13 |
| P3 | `src/active_objects/ao_flight_director.cpp` | `include/rocketchip/pcm_frame.h` | **CLEAR** | LogEventId / frame type constants (ao_flight_director.cpp:14 comment "LogEventId") | src/active_objects/ao_flight_director.cpp:14 |
| P4 | `src/active_objects/ao_logger.cpp` | `include/rocketchip/pcm_frame.h` | **CLEAR** | LogEventId / frame type constants (ao_flight_director.cpp:14 comment "LogEventId") | src/active_objects/ao_logger.cpp:15 |
| P5 | `src/active_objects/ao_logger.cpp` | `include/rocketchip/telemetry_state.h` | **CLEAR** | POD wire struct (telemetry_state.h:40 flight_state byte); no logic | src/active_objects/ao_logger.cpp:16 |
| P6 | `src/active_objects/ao_logger.cpp` | `include/rocketchip/vehicle_met.h` | **CLEAR** | mission clock for display | src/active_objects/ao_logger.cpp:29 |
| P7 | `src/active_objects/ao_logger.cpp` | `src/logging/data_convert.h` | **CLEAR** | log/telemetry conversion, const input | src/active_objects/ao_logger.cpp:20 |
| P8 | `src/active_objects/ao_logger.cpp` | `src/logging/flight_table.h` | **UNSURE** | Flash Go/No-Go station and sector bound; needs ruling | src/active_objects/ao_logger.cpp:21 |
| P9 | `src/active_objects/ao_logger.cpp` | `src/logging/log_decimator.h` | **CLEAR** | log decimator on a local copy | src/active_objects/ao_logger.cpp:18 |
| P10 | `src/active_objects/ao_logger.cpp` | `src/logging/ring_buffer.h` | **CLEAR** | log ring; SAFETY_CRITICAL_FILES.md:495 | src/active_objects/ao_logger.cpp:19 |
| P11 | `src/active_objects/ao_logger.h` | `include/rocketchip/pcm_frame.h` | **CLEAR** | LogEventId / frame type constants (ao_flight_director.cpp:14 comment "LogEventId") | src/active_objects/ao_logger.h:17 |
| P12 | `src/active_objects/ao_notify.cpp` | `include/rocketchip/prearm_fail_ticks.h` | **CLEAR** | pre-arm fail LED hold counter; display helper SAFETY_CRITICAL_FILES.md:513 | src/active_objects/ao_notify.cpp:14 |
| P13 | `src/active_objects/ao_notify.cpp` | `src/active_objects/station_bar_mode.h` | **CLEAR** | link bar mode (station_bar_mode.h:22-33), not ARM state; SAFETY_CRITICAL_FILES.md:513 | src/active_objects/ao_notify.cpp:21 |
| P14 | `src/active_objects/ao_radio.cpp` | `include/rocketchip/rc_debug.h` | **CLEAR** | debug print macros | src/active_objects/ao_radio.cpp:20 |
| P15 | `src/active_objects/ao_radio.cpp` | `src/active_objects/station_bar_mode.h` | **CLEAR** | link bar mode (station_bar_mode.h:22-33), not ARM state; SAFETY_CRITICAL_FILES.md:513 | src/active_objects/ao_radio.cpp:28 |
| P16 | `src/active_objects/ao_radio.cpp` | `src/diag/link_baseline.h` | **CLEAR** | link counters | src/active_objects/ao_radio.cpp:31 |
| P17 | `src/active_objects/ao_radio.cpp` | `src/diag/radio_rate_counters.h` | **CLEAR** | rate counters | src/active_objects/ao_radio.cpp:30 |
| P18 | `src/active_objects/ao_radio.cpp` | `src/diag/rx_quality_stats.h` | **CLEAR** | RX quality counters | src/active_objects/ao_radio.cpp:33 |
| P19 | `src/active_objects/ao_radio.cpp` | `src/diag/station_dio_bench.h` | **CLEAR** | DEV_MODE-only; SAFETY_CRITICAL_FILES.md:467, :470 | src/active_objects/ao_radio.cpp:36 |
| P20 | `src/active_objects/ao_rcos.cpp` | `include/rocketchip/rc_debug.h` | **CLEAR** | debug print macros | src/active_objects/ao_rcos.cpp:19 |
| P21 | `src/active_objects/ao_rcos.cpp` | `src/logging/flight_download.h` | **UNSURE** | H5 budget not defined; needs ruling | src/active_objects/ao_rcos.cpp:36 |
| P22 | `src/active_objects/ao_rcos.cpp` | `src/logging/flight_table.h` | **UNSURE** | Flash Go/No-Go station and sector bound; needs ruling | src/active_objects/ao_rcos.cpp:33 |
| P23 | `src/active_objects/ao_rcos.cpp` | `src/starcom_adapt/sc_air.h` | **CLEAR** | link state; SAFETY_CRITICAL_FILES.md:511 | src/active_objects/ao_rcos.cpp:23 |
| P24 | `src/active_objects/ao_rcos.h` | `include/rocketchip/station_output_mode.h` | **CLEAR** | CSV/MAVLink output mode enum | src/active_objects/ao_rcos.h:23 |
| P25 | `src/active_objects/ao_rf_manager.cpp` | `src/diag/radio_rate_counters.h` | **CLEAR** | rate counters | src/active_objects/ao_rf_manager.cpp:21 |
| P26 | `src/active_objects/ao_telemetry.cpp` | `include/rocketchip/mavlink_rx.h` | **CLEAR** | init/param table only; SAFETY_CRITICAL_FILES.md:510 | src/active_objects/ao_telemetry.cpp:18 |
| P27 | `src/active_objects/ao_telemetry.cpp` | `include/rocketchip/station_output_mode.h` | **CLEAR** | CSV/MAVLink output mode enum | src/active_objects/ao_telemetry.cpp:15 |
| P28 | `src/active_objects/ao_telemetry.cpp` | `include/rocketchip/telemetry_encoder.h` | **RECLASSIFY** | pulls in the encoder whose ARM mapping is stale (Tier 2 H3c) | src/active_objects/ao_telemetry.cpp:17 |
| P29 | `src/active_objects/ao_telemetry.cpp` | `include/rocketchip/time_sync.h` | **CLEAR** | T-minus time sync; does not change flight phase | src/active_objects/ao_telemetry.cpp:36 |
| P30 | `src/active_objects/ao_telemetry.cpp` | `src/diag/link_baseline.h` | **CLEAR** | link counters | src/active_objects/ao_telemetry.cpp:52 |
| P31 | `src/active_objects/ao_telemetry.cpp` | `src/diag/radio_rate_counters.h` | **CLEAR** | rate counters | src/active_objects/ao_telemetry.cpp:51 |
| P32 | `src/active_objects/ao_telemetry.cpp` | `src/starcom_adapt/nav_sdu.h` | **CLEAR** | nav SDU packing (downlink); SAFETY_CRITICAL_FILES.md:511 | src/active_objects/ao_telemetry.cpp:32 |
| P33 | `src/active_objects/ao_telemetry.cpp` | `src/starcom_adapt/sc_air.h` | **CLEAR** | link state; SAFETY_CRITICAL_FILES.md:511 | src/active_objects/ao_telemetry.cpp:30 |
| P34 | `src/active_objects/ao_telemetry.h` | `include/rocketchip/telemetry_state.h` | **CLEAR** | POD wire struct (telemetry_state.h:40 flight_state byte); no logic | src/active_objects/ao_telemetry.h:17 |
| P35 | `src/cli/cli_actions.cpp` | `include/rocketchip/station_output_mode.h` | **CLEAR** | CSV/MAVLink output mode enum | src/cli/cli_actions.cpp:40 |
| P36 | `src/cli/cli_actions.cpp` | `src/cli/rc_os_debug.h` | **CLEAR** | ESKF readout; SAFETY_CRITICAL_FILES.md:492 | src/cli/cli_actions.cpp:10 |
| P37 | `src/cli/cli_actions.cpp` | `src/diag/diag_stats.h` | **CLEAR** | read-only stats dump | src/cli/cli_actions.cpp:28 |
| P38 | `src/cli/cli_actions.cpp` | `src/diag/radio_rate_counters.h` | **CLEAR** | rate counters | src/cli/cli_actions.cpp:29 |
| P39 | `src/cli/cli_actions.cpp` | `src/diag/station_dio_bench.h` | **CLEAR** | DEV_MODE-only; SAFETY_CRITICAL_FILES.md:467, :470 | src/cli/cli_actions.cpp:33 |
| P40 | `src/cli/cli_actions.cpp` | `src/logging/flash_scratch.h` | **CLEAR** | scratch loop behind ROCKETCHIP_FLASH_STALL_SCRATCH OFF; SAFETY_CRITICAL_FILES.md:137 | src/cli/cli_actions.cpp:31 |
| P41 | `src/cli/rc_os.cpp` | `include/rocketchip/station_output_mode.h` | **CLEAR** | CSV/MAVLink output mode enum | src/cli/rc_os.cpp:20 |
| P42 | `src/cli/rc_os.cpp` | `include/rocketchip/time_sync.h` | **CLEAR** | T-minus time sync; does not change flight phase | src/cli/rc_os.cpp:12 |
| P43 | `src/cli/rc_os.cpp` | `src/cli/rc_os_debug.h` | **CLEAR** | ESKF readout; SAFETY_CRITICAL_FILES.md:492 | src/cli/rc_os.cpp:16 |
| P44 | `src/cli/rc_os_commands.cpp` | `include/rocketchip/pcm_frame.h` | **CLEAR** | LogEventId / frame type constants (ao_flight_director.cpp:14 comment "LogEventId") | src/cli/rc_os_commands.cpp:22 |
| P45 | `src/cli/rc_os_commands.cpp` | `include/rocketchip/psram_check_policy.h` | **CLEAR** | constexpr PSRAM boot check; only includer is rc_os_commands.cpp:122 (readout), not go_nogo | src/cli/rc_os_commands.cpp:122 |
| P46 | `src/cli/rc_os_commands.cpp` | `include/rocketchip/rc_debug.h` | **CLEAR** | debug print macros | src/cli/rc_os_commands.cpp:12 |
| P47 | `src/cli/rc_os_commands.cpp` | `include/rocketchip/station_output_mode.h` | **CLEAR** | CSV/MAVLink output mode enum | src/cli/rc_os_commands.cpp:24 |
| P48 | `src/cli/rc_os_commands.cpp` | `include/rocketchip/telemetry_encoder.h` | **RECLASSIFY** | pulls in the encoder whose ARM mapping is stale (Tier 2 H3c) | src/cli/rc_os_commands.cpp:25 |
| P49 | `src/cli/rc_os_commands.cpp` | `include/rocketchip/telemetry_state.h` | **CLEAR** | POD wire struct (telemetry_state.h:40 flight_state byte); no logic | src/cli/rc_os_commands.cpp:23 |
| P50 | `src/cli/rc_os_commands.cpp` | `src/diag/link_baseline.h` | **CLEAR** | link counters | src/cli/rc_os_commands.cpp:42 |
| P51 | `src/cli/rc_os_commands.cpp` | `src/diag/radio_rate_counters.h` | **CLEAR** | rate counters | src/cli/rc_os_commands.cpp:41 |
| P52 | `src/cli/rc_os_commands.cpp` | `src/logging/flight_download.h` | **UNSURE** | H5 budget not defined; needs ruling | src/cli/rc_os_commands.cpp:137 |
| P53 | `src/cli/rc_os_commands.cpp` | `src/logging/flight_table.h` | **UNSURE** | Flash Go/No-Go station and sector bound; needs ruling | src/cli/rc_os_commands.cpp:135 |
| P54 | `src/cli/rc_os_commands.cpp` | `src/logging/ring_buffer.h` | **CLEAR** | log ring; SAFETY_CRITICAL_FILES.md:495 | src/cli/rc_os_commands.cpp:133 |
| P55 | `src/cli/rc_os_commands.cpp` | `src/starcom_adapt/sc_air.h` | **CLEAR** | link state; SAFETY_CRITICAL_FILES.md:511 | src/cli/rc_os_commands.cpp:15 |
| P56 | `src/cli/rc_os_dashboard.cpp` | `include/rocketchip/rc_debug.h` | **CLEAR** | debug print macros | src/cli/rc_os_dashboard.cpp:13 |
| P57 | `src/cli/rc_os_dashboard.cpp` | `include/rocketchip/time_sync.h` | **CLEAR** | T-minus time sync; does not change flight phase | src/cli/rc_os_dashboard.cpp:16 |
| P58 | `src/cli/rc_os_dashboard.cpp` | `src/active_objects/station_bar_mode.h` | **CLEAR** | link bar mode (station_bar_mode.h:22-33), not ARM state; SAFETY_CRITICAL_FILES.md:513 | src/cli/rc_os_dashboard.cpp:21 |
| P59 | `src/cli/rc_os_dashboard.cpp` | `src/diag/radio_rate_counters.h` | **CLEAR** | rate counters | src/cli/rc_os_dashboard.cpp:17 |
| P60 | `src/cli/rc_os_dashboard.cpp` | `src/starcom_adapt/sc_air.h` | **CLEAR** | link state; SAFETY_CRITICAL_FILES.md:511 | src/cli/rc_os_dashboard.cpp:22 |
| P61 | `src/cli/rc_os_dashboard.h` | `include/rocketchip/telemetry_state.h` | **CLEAR** | POD wire struct (telemetry_state.h:40 flight_state byte); no logic | src/cli/rc_os_dashboard.h:10 |
| P62 | `src/drivers/rfm95w.cpp` | `include/rocketchip/rc_debug.h` | **CLEAR** | debug print macros | src/drivers/rfm95w.cpp:13 |
| P63 | `src/logging/flash_flush.cpp` | `include/rocketchip/pcm_frame.h` | **CLEAR** | LogEventId / frame type constants (ao_flight_director.cpp:14 comment "LogEventId") | src/logging/flash_flush.cpp:8 |
| P64 | `src/logging/flash_flush.cpp` | `src/logging/flight_download.h` | **UNSURE** | H5 budget not defined; needs ruling | src/logging/flash_flush.cpp:18 |
| P65 | `src/logging/flash_flush.h` | `include/rocketchip/telemetry_state.h` | **CLEAR** | POD wire struct (telemetry_state.h:40 flight_state byte); no logic | src/logging/flash_flush.h:17 |
| P66 | `src/logging/flash_flush.h` | `src/logging/flight_table.h` | **UNSURE** | Flash Go/No-Go station and sector bound; needs ruling | src/logging/flash_flush.h:15 |
| P67 | `src/logging/flash_flush.h` | `src/logging/ring_buffer.h` | **CLEAR** | log ring; SAFETY_CRITICAL_FILES.md:495 | src/logging/flash_flush.h:16 |
| P68 | `src/logging/flash_gate.cpp` | `src/logging/flash_scratch.h` | **CLEAR** | scratch loop behind ROCKETCHIP_FLASH_STALL_SCRATCH OFF; SAFETY_CRITICAL_FILES.md:137 | src/logging/flash_gate.cpp:7 |
| P69 | `src/logging/flash_gate.h` | `src/diag/flash_stall_stats.h` | **CLEAR** | flash stall counters (read-only dump, SCF:467) | src/logging/flash_gate.h:22 |
| P70 | `src/logging/flight_log_layout.h` | `include/rocketchip/pcm_frame.h` | **CLEAR** | LogEventId / frame type constants (ao_flight_director.cpp:14 comment "LogEventId") | src/logging/flight_log_layout.h:17 |
| P71 | `src/logging/flight_log_layout.h` | `src/logging/flight_table.h` | **UNSURE** | Flash Go/No-Go station and sector bound; needs ruling | src/logging/flight_log_layout.h:16 |
| P72 | `src/main.cpp` | `include/rocketchip/linker_symbols.h` | **CLEAR** | extern linker symbol declarations; no code | src/main.cpp:77 |
| P73 | `src/main.cpp` | `include/rocketchip/pcm_frame.h` | **CLEAR** | LogEventId / frame type constants (ao_flight_director.cpp:14 comment "LogEventId") | src/main.cpp:49 |
| P74 | `src/main.cpp` | `include/rocketchip/rc_debug.h` | **CLEAR** | debug print macros | src/main.cpp:5 |
| P75 | `src/main.cpp` | `src/diag/diag_stats.h` | **CLEAR** | read-only stats dump | src/main.cpp:38 |
| P76 | `src/main.cpp` | `src/logging/flight_table.h` | **UNSURE** | Flash Go/No-Go station and sector bound; needs ruling | src/main.cpp:47 |
| P77 | `src/main.cpp` | `src/logging/ring_buffer.h` | **CLEAR** | log ring; SAFETY_CRITICAL_FILES.md:495 | src/main.cpp:45 |
| P78 | `src/main.cpp` | `src/station/station_idle_tick.h` | **CLEAR** | station GPS poll decl | src/main.cpp:11 |
| P79 | `src/notify/notify_backend_led.cpp` | `src/active_objects/station_bar_mode.h` | **CLEAR** | link bar mode (station_bar_mode.h:22-33), not ARM state; SAFETY_CRITICAL_FILES.md:513 | src/notify/notify_backend_led.cpp:10 |
| P80 | `src/safety/fault_inject.cpp` | `include/rocketchip/linker_symbols.h` | **CLEAR** | extern linker symbol declarations; no code | src/safety/fault_inject.cpp:9 |
| P81 | `src/safety/fault_inject.cpp` | `include/rocketchip/rc_debug.h` | **CLEAR** | debug print macros | src/safety/fault_inject.cpp:10 |
| P82 | `src/safety/fault_protection.h` | `include/rocketchip/linker_symbols.h` | **CLEAR** | extern linker symbol declarations; no code | src/safety/fault_protection.h:16 |
| P83 | `src/safety/health_monitor.cpp` | `include/rocketchip/rc_debug.h` | **CLEAR** | debug print macros | src/safety/health_monitor.cpp:28 |
| P84 | `src/safety/health_monitor.cpp` | `src/logging/flight_table.h` | **UNSURE** | Flash Go/No-Go station and sector bound; needs ruling | src/safety/health_monitor.cpp:23 |
| P85 | `src/starcom_adapt/byte_pump.cpp` | `include/rocketchip/radio_config_airtime.h` | **CLEAR** | MAC windows airtime query; SAFETY_CRITICAL_FILES.md:414, :509 | src/starcom_adapt/byte_pump.cpp:10 |
| P86 | `src/starcom_adapt/byte_pump.cpp` | `src/starcom_adapt/nav_sdu.h` | **CLEAR** | nav SDU packing (downlink); SAFETY_CRITICAL_FILES.md:511 | src/starcom_adapt/byte_pump.cpp:6 |
| P87 | `src/starcom_adapt/byte_pump.cpp` | `src/starcom_adapt/prox/prox_comm.h` | **CLEAR** | Prox-1; SAFETY_CRITICAL_FILES.md:511 | src/starcom_adapt/byte_pump.cpp:18 |
| P88 | `src/starcom_adapt/byte_pump.cpp` | `starcom/include/starcom/error.h` | **CLEAR** | error enum | src/starcom_adapt/byte_pump.cpp:13 |
| P89 | `src/starcom_adapt/byte_pump.cpp` | `starcom/third_party/tl/expected.hpp` | **CLEAR** | tl::expected template; SAFETY_CRITICAL_FILES.md:512 | src/starcom_adapt/byte_pump.cpp:15 |
| P90 | `src/starcom_adapt/byte_pump.h` | `include/rocketchip/telemetry_encoder.h` | **RECLASSIFY** | pulls in the encoder whose ARM mapping is stale (Tier 2 H3c) | src/starcom_adapt/byte_pump.h:21 |
| P91 | `src/starcom_adapt/byte_pump.h` | `include/rocketchip/telemetry_state.h` | **CLEAR** | POD wire struct (telemetry_state.h:40 flight_state byte); no logic | src/starcom_adapt/byte_pump.h:20 |
| P92 | `src/starcom_adapt/byte_pump.h` | `src/starcom_adapt/prox/prox_config.h` | **CLEAR** | Prox-1 config; SAFETY_CRITICAL_FILES.md:511 | src/starcom_adapt/byte_pump.h:28 |
| P93 | `src/starcom_adapt/byte_pump.h` | `starcom/include/starcom/ccsds/types.h` | **CLEAR** | CCSDS POD types | src/starcom_adapt/byte_pump.h:17 |
| P94 | `src/starcom_adapt/byte_pump.h` | `starcom/include/starcom/result.h` | **CLEAR** | Result<T> alias | src/starcom_adapt/byte_pump.h:19 |
| P95 | `src/starcom_adapt/cmd_sdu.h` | `include/rocketchip/telemetry_encoder.h` | **RECLASSIFY** | pulls in the encoder whose ARM mapping is stale (Tier 2 H3c) | src/starcom_adapt/cmd_sdu.h:11 |
| P96 | `src/station/gcs_mavlink.cpp` | `include/rocketchip/mavlink_rx.h` | **CLEAR** | init/param table only; SAFETY_CRITICAL_FILES.md:510 | src/station/gcs_mavlink.cpp:6 |
| P97 | `src/station/gcs_mavlink.h` | `include/rocketchip/station_output_mode.h` | **CLEAR** | CSV/MAVLink output mode enum | src/station/gcs_mavlink.h:10 |
| P98 | `src/station/gcs_mavlink.h` | `include/rocketchip/telemetry_encoder.h` | **RECLASSIFY** | pulls in the encoder whose ARM mapping is stale (Tier 2 H3c) | src/station/gcs_mavlink.h:11 |
| P99 | `src/station/gcs_mavlink.h` | `include/rocketchip/telemetry_state.h` | **CLEAR** | POD wire struct (telemetry_state.h:40 flight_state byte); no logic | src/station/gcs_mavlink.h:12 |
| P100 | `starcom/include/starcom/ccsds/copp.h` | `starcom/include/starcom/ccsds/plcw.h` | **CLEAR** | PLCW report types (link state) | starcom/include/starcom/ccsds/copp.h:9 |
| P101 | `starcom/include/starcom/ccsds/copp.h` | `starcom/include/starcom/ccsds/types.h` | **CLEAR** | CCSDS POD types | starcom/include/starcom/ccsds/copp.h:10 |
| P102 | `starcom/include/starcom/ccsds/copp.h` | `starcom/include/starcom/ccsds/uslp.h` | **CLEAR** | USLP off in firmware (coppInit at byte_pump.cpp:453); SAFETY_CRITICAL_FILES.md:293 | starcom/include/starcom/ccsds/copp.h:11 |
| P103 | `starcom/include/starcom/ccsds/copp.h` | `starcom/include/starcom/result.h` | **CLEAR** | Result<T> alias | starcom/include/starcom/ccsds/copp.h:12 |
| P104 | `starcom/include/starcom/ccsds/mac.h` | `starcom/include/starcom/ccsds/types.h` | **CLEAR** | CCSDS POD types | starcom/include/starcom/ccsds/mac.h:10 |
| P105 | `starcom/include/starcom/ccsds/mac.h` | `starcom/include/starcom/result.h` | **CLEAR** | Result<T> alias | starcom/include/starcom/ccsds/mac.h:11 |
| P106 | `starcom/include/starcom/ccsds/pltu.h` | `starcom/include/starcom/ccsds/types.h` | **CLEAR** | CCSDS POD types | starcom/include/starcom/ccsds/pltu.h:10 |
| P107 | `starcom/include/starcom/ccsds/pltu.h` | `starcom/include/starcom/result.h` | **CLEAR** | Result<T> alias | starcom/include/starcom/ccsds/pltu.h:11 |
| P108 | `starcom/include/starcom/ccsds/space_packet.h` | `starcom/include/starcom/ccsds/types.h` | **CLEAR** | CCSDS POD types | starcom/include/starcom/ccsds/space_packet.h:9 |
| P109 | `starcom/include/starcom/ccsds/space_packet.h` | `starcom/include/starcom/result.h` | **CLEAR** | Result<T> alias | starcom/include/starcom/ccsds/space_packet.h:10 |
| P110 | `starcom/include/starcom/ccsds/v3.h` | `starcom/include/starcom/ccsds/types.h` | **CLEAR** | CCSDS POD types | starcom/include/starcom/ccsds/v3.h:9 |
| P111 | `starcom/include/starcom/ccsds/v3.h` | `starcom/include/starcom/result.h` | **CLEAR** | Result<T> alias | starcom/include/starcom/ccsds/v3.h:10 |
| P112 | `starcom/src/ccsds/copp.cpp` | `starcom/include/starcom/ccsds/uslp.h` | **CLEAR** | USLP off in firmware (coppInit at byte_pump.cpp:453); SAFETY_CRITICAL_FILES.md:293 | starcom/src/ccsds/copp.cpp:8 |
| P113 | `starcom/src/ccsds/crc32.cpp` | `starcom/include/starcom/ccsds/types.h` | **CLEAR** | CCSDS POD types | starcom/src/ccsds/crc32.cpp:8 |
| P114 | `starcom/src/ccsds/pltu.cpp` | `starcom/include/starcom/ccsds/uslp.h` | **CLEAR** | USLP off in firmware (coppInit at byte_pump.cpp:453); SAFETY_CRITICAL_FILES.md:293 | starcom/src/ccsds/pltu.cpp:8 |
