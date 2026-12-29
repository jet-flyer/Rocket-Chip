# RocketChip Host Tests
# Registered via add_subdirectory() from top-level CMakeLists.txt
# Test files are added here as each IVP step is implemented.

include(GoogleTest)

# IVP-39: Vec3 math library
add_executable(test_vec3 test_vec3.cpp)
target_link_libraries(test_vec3 PRIVATE rc_math GTest::gtest_main)
gtest_discover_tests(test_vec3)

# IVP-39: Quaternion math library
add_executable(test_quat test_quat.cpp)
target_link_libraries(test_quat PRIVATE rc_math GTest::gtest_main)
gtest_discover_tests(test_quat)

# IVP-40: Matrix operations + named state indices
add_executable(test_mat test_mat.cpp)
target_link_libraries(test_mat PRIVATE rc_math GTest::gtest_main)
gtest_discover_tests(test_mat)

# IVP-41: 1D barometric altitude Kalman filter

# IVP-42a: ESKF core propagation + IVP-42b: CSV trajectory tests
add_executable(test_eskf_propagation test_eskf_propagation.cpp)
target_link_libraries(test_eskf_propagation PRIVATE rc_fusion GTest::gtest_main)
gtest_discover_tests(test_eskf_propagation
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

# IVP-42c: Replay harness (standalone tool, not a test)
add_executable(replay_harness replay/replay_harness.cpp)
target_link_libraries(replay_harness PRIVATE rc_fusion)
target_include_directories(replay_harness PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_definitions(replay_harness PRIVATE _CRT_SECURE_NO_WARNINGS)

# IVP-42c: Replay regression test
add_executable(test_replay_regression test_replay_regression.cpp)
target_link_libraries(test_replay_regression PRIVATE rc_fusion GTest::gtest_main)
target_include_directories(test_replay_regression PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
gtest_discover_tests(test_replay_regression
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

# IVP-43: ESKF barometric altitude measurement update
add_executable(test_eskf_update test_eskf_update.cpp)
target_link_libraries(test_eskf_update PRIVATE rc_fusion GTest::gtest_main)
gtest_discover_tests(test_eskf_update)

# IVP-44: ESKF magnetometer heading measurement update
add_executable(test_eskf_mag_update test_eskf_mag_update.cpp)
target_link_libraries(test_eskf_mag_update PRIVATE rc_fusion GTest::gtest_main)
gtest_discover_tests(test_eskf_mag_update)

# IVP-44b: ESKF zero-velocity pseudo-measurement (ZUPT)
add_executable(test_eskf_zupt test_eskf_zupt.cpp)
target_link_libraries(test_eskf_zupt PRIVATE rc_fusion GTest::gtest_main)
gtest_discover_tests(test_eskf_zupt)

# WMM geomagnetic field lookup tables (declination + inclination + intensity)
add_executable(test_wmm_declination test_wmm_declination.cpp)
target_link_libraries(test_wmm_declination PRIVATE rc_fusion GTest::gtest_main)
gtest_discover_tests(test_wmm_declination)

# IVP-101: 3-axis magnetometer fusion
add_executable(test_eskf_mag_3axis test_eskf_mag_3axis.cpp)
target_link_libraries(test_eskf_mag_3axis PRIVATE rc_fusion GTest::gtest_main)
gtest_discover_tests(test_eskf_mag_3axis)

# ESKF GPS position & velocity measurement update
add_executable(test_eskf_gps_update test_eskf_gps_update.cpp)
target_link_libraries(test_eskf_gps_update PRIVATE rc_fusion GTest::gtest_main)
gtest_discover_tests(test_eskf_gps_update)

# IVP-45: Mahony AHRS cross-check
add_executable(test_mahony test_mahony.cpp)
target_link_libraries(test_mahony PRIVATE rc_fusion GTest::gtest_main)
gtest_discover_tests(test_mahony)

# Bierman measurement update property tests (rc_fusion is Bierman-only)
add_executable(test_eskf_bierman test_eskf_bierman.cpp)
target_link_libraries(test_eskf_bierman PRIVATE rc_fusion GTest::gtest_main)
gtest_discover_tests(test_eskf_bierman)

# IVP-49/50: Data model and timestamp tests
add_executable(test_data_model test_data_model.cpp)
target_link_libraries(test_data_model PRIVATE rc_logging GTest::gtest_main)
gtest_discover_tests(test_data_model)

# DPS310 new-sample gate + baro new-sample watch (header-only, pure)
add_executable(test_baro_poll test_baro_poll.cpp)
target_include_directories(test_baro_poll PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(test_baro_poll PRIVATE GTest::gtest_main)
gtest_discover_tests(test_baro_poll)

# Raw sensor page log format (SPG1 pages)
add_executable(test_sensor_page_log test_sensor_page_log.cpp)
target_link_libraries(test_sensor_page_log PRIVATE rc_logging GTest::gtest_main)
gtest_discover_tests(test_sensor_page_log)

# Tiny 2350 logger: write gate, append scan, ring, trigger, baro limits
add_executable(test_sensor_logger test_sensor_logger.cpp)
target_link_libraries(test_sensor_logger PRIVATE rc_logging GTest::gtest_main)
gtest_discover_tests(test_sensor_logger)

# ICM-20948 rate/filter/range register math (drivers/icm20948_regs.h)
add_executable(test_icm20948_regs test_icm20948_regs.cpp)
target_link_libraries(test_icm20948_regs PRIVATE rc_logging GTest::gtest_main)
gtest_discover_tests(test_icm20948_regs)

# Pre-Stage 8: ESKF reset API tests (Flight Director)
add_executable(test_eskf_reset test_eskf_reset.cpp)
target_link_libraries(test_eskf_reset PRIVATE rc_fusion GTest::gtest_main)
gtest_discover_tests(test_eskf_reset)

# IVP-58 / Step 4.3: USB GCS MAVLink encoder + CommandAckPayload + Starcom host link
add_executable(test_mavlink_encoder test_mavlink_encoder.cpp)
target_link_libraries(test_mavlink_encoder PRIVATE rc_telemetry Starcom::starcom GTest::gtest_main)
gtest_discover_tests(test_mavlink_encoder)

# Step 4.3: Vehicle command dispatch and station command coordinator
add_executable(test_vehicle_cmd_dispatch test_vehicle_cmd_dispatch.cpp)
target_link_libraries(test_vehicle_cmd_dispatch PRIVATE rc_telemetry GTest::gtest_main)
gtest_discover_tests(test_vehicle_cmd_dispatch)

add_executable(test_station_cmd_coordinator test_station_cmd_coordinator.cpp)
target_link_libraries(test_station_cmd_coordinator PRIVATE rc_telemetry GTest::gtest_main)
gtest_discover_tests(test_station_cmd_coordinator)

# Step 4.4a: Big-endian Starcom SDU codecs (Nav TM 0x001, Cmd TC 0x003, CmdAck TM 0x006)
add_executable(test_rc_sdu_codecs
    test_rc_sdu_codecs.cpp
    ${CMAKE_SOURCE_DIR}/src/starcom_adapt/rc_sdu_codecs.cpp
    ${CMAKE_SOURCE_DIR}/src/starcom_adapt/rf_ccsds_codecs_gen.cpp
)
target_link_libraries(test_rc_sdu_codecs PRIVATE GTest::gtest_main)
target_include_directories(test_rc_sdu_codecs PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src
)
gtest_discover_tests(test_rc_sdu_codecs)

add_executable(test_link_notify_bridge
    test_link_notify_bridge.cpp
)
target_link_libraries(test_link_notify_bridge PRIVATE Starcom::starcom GTest::gtest_main)
target_include_directories(test_link_notify_bridge PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src
)
gtest_discover_tests(test_link_notify_bridge)

add_executable(test_rc_os_dashboard_format
    test_rc_os_dashboard_format.cpp
)
target_link_libraries(test_rc_os_dashboard_format PRIVATE rc_log GTest::gtest_main)
target_include_directories(test_rc_os_dashboard_format PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src
)
gtest_discover_tests(test_rc_os_dashboard_format)

set(RC_STARCOM_ADAPT_SESSION_SOURCES
    ${CMAKE_SOURCE_DIR}/src/starcom_adapt/rc_sdu_codecs.cpp
    ${CMAKE_SOURCE_DIR}/src/starcom_adapt/rf_ccsds_codecs_gen.cpp
    ${CMAKE_SOURCE_DIR}/src/starcom_adapt/bearer_timing.cpp
    ${CMAKE_SOURCE_DIR}/src/starcom_adapt/phy_signal_bridge.cpp
    ${CMAKE_SOURCE_DIR}/src/starcom_adapt/comm_catalog_map.cpp
    ${CMAKE_SOURCE_DIR}/src/starcom_adapt/starcom_diag_events.cpp
    ${CMAKE_SOURCE_DIR}/src/starcom_adapt/prox_link_session.cpp
)

add_executable(test_bearer_timing_t1a
    test_bearer_timing_t1a.cpp
    ${CMAKE_SOURCE_DIR}/src/starcom_adapt/bearer_timing.cpp
)
target_link_libraries(test_bearer_timing_t1a PRIVATE Starcom::starcom GTest::gtest_main)
target_include_directories(test_bearer_timing_t1a PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src
)
gtest_discover_tests(test_bearer_timing_t1a)

add_executable(test_starcom_byte_pump
    test_starcom_byte_pump.cpp
    ${RC_STARCOM_ADAPT_SESSION_SOURCES}
    ${RC_PROX_C_SOURCES}
    ${RC_PROX_CXX_SOURCES}
)
target_link_libraries(test_starcom_byte_pump PRIVATE Starcom::starcom qep GTest::gtest_main)
target_include_directories(test_starcom_byte_pump PRIVATE
    ${RC_PROX_INCLUDE_DIRS}
    ${RC_VERSION_GENERATED_DIR}
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src
)
gtest_discover_tests(test_starcom_byte_pump)

add_executable(test_starcom_comm_change
    test_starcom_comm_change.cpp
    ${RC_STARCOM_ADAPT_SESSION_SOURCES}
    ${RC_PROX_C_SOURCES}
    ${RC_PROX_CXX_SOURCES}
)
target_link_libraries(test_starcom_comm_change PRIVATE Starcom::starcom qep GTest::gtest_main)
target_include_directories(test_starcom_comm_change PRIVATE
    ${RC_PROX_INCLUDE_DIRS}
    ${RC_VERSION_GENERATED_DIR}
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src
)
gtest_discover_tests(test_starcom_comm_change)

add_executable(test_ao_telemetry_tx
    test_ao_telemetry_tx.cpp
    ${RC_STARCOM_ADAPT_SESSION_SOURCES}
    ${RC_PROX_C_SOURCES}
    ${RC_PROX_CXX_SOURCES}
)
target_link_libraries(test_ao_telemetry_tx PRIVATE Starcom::starcom qep GTest::gtest_main)
target_include_directories(test_ao_telemetry_tx PRIVATE
    ${RC_PROX_INCLUDE_DIRS}
    ${RC_VERSION_GENERATED_DIR}
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src
)
gtest_discover_tests(test_ao_telemetry_tx)

add_executable(test_starcom_hop_turnaround
    test_starcom_hop_turnaround.cpp
    ${RC_STARCOM_ADAPT_SESSION_SOURCES}
    ${RC_PROX_C_SOURCES}
    ${RC_PROX_CXX_SOURCES}
)
target_link_libraries(test_starcom_hop_turnaround PRIVATE Starcom::starcom qep GTest::gtest_main)
target_include_directories(test_starcom_hop_turnaround PRIVATE
    ${RC_PROX_INCLUDE_DIRS}
    ${RC_VERSION_GENERATED_DIR}
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src
)
gtest_discover_tests(test_starcom_hop_turnaround)

add_executable(test_starcom_hail_reply
    test_starcom_hail_reply.cpp
    ${RC_STARCOM_ADAPT_SESSION_SOURCES}
    ${RC_PROX_C_SOURCES}
    ${RC_PROX_CXX_SOURCES}
)
target_link_libraries(test_starcom_hail_reply PRIVATE Starcom::starcom qep GTest::gtest_main)
target_include_directories(test_starcom_hail_reply PRIVATE
    ${RC_PROX_INCLUDE_DIRS}
    ${RC_VERSION_GENERATED_DIR}
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src
)
gtest_discover_tests(test_starcom_hail_reply)

add_executable(test_space_packet_service
    test_space_packet_service.cpp
)
target_link_libraries(test_space_packet_service PRIVATE Starcom::starcom GTest::gtest_main)
gtest_discover_tests(test_space_packet_service)

# Station USB GCS MAVLink (QGC / Mission Planner)
add_executable(test_gcs_mavlink test_gcs_mavlink.cpp)
target_link_libraries(test_gcs_mavlink PRIVATE rc_telemetry GTest::gtest_main)
gtest_discover_tests(test_gcs_mavlink)

# R-61: station command latch (FOP-P completion, 211.0-B-6 7.2.3)
add_executable(test_cmd_latch test_cmd_latch.cpp)
target_link_libraries(test_cmd_latch PRIVATE rc_telemetry Starcom::starcom GTest::gtest_main)
gtest_discover_tests(test_cmd_latch)

# IVP-62b: MAVLink RX parser
# Launch abort — flight_director safety posture flag (2026-04-22)
add_executable(test_flight_director_launch_abort test_flight_director_launch_abort.cpp)
target_link_libraries(test_flight_director_launch_abort PRIVATE rc_flight_director GTest::gtest_main)
gtest_discover_tests(test_flight_director_launch_abort)

# ESKF runaway-restart brake — inline in eskf_runner.h
add_executable(test_eskf_disable_brake test_eskf_disable_brake.cpp)
target_link_libraries(test_eskf_disable_brake PRIVATE rc_fusion GTest::gtest_main)
gtest_discover_tests(test_eskf_disable_brake)

# IVP-68: Flight Director HSM tests
add_executable(test_flight_director test_flight_director.cpp)
target_link_libraries(test_flight_director PRIVATE rc_flight_director GTest::gtest_main)
gtest_discover_tests(test_flight_director)

# IVP-131: Flight Director Replay — phase-window test against OpenRocket
# trajectory (council 2026-05-21, pivot from per-row state tolerance).
add_executable(test_flight_director_replay test_flight_director_replay.cpp)
target_link_libraries(test_flight_director_replay PRIVATE rc_flight_director GTest::gtest_main)
gtest_discover_tests(test_flight_director_replay
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

# SITL/HITL step 1: ESKF-into-FlightDirector host flight replay (6 scenarios).
add_executable(test_eskf_fd_replay test_eskf_fd_replay.cpp)
target_link_libraries(test_eskf_fd_replay PRIVATE rc_fusion rc_flight_director GTest::gtest_main)
gtest_discover_tests(test_eskf_fd_replay
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

# IVP-69: Go/No-Go checks + command handler tests
add_executable(test_go_nogo test_go_nogo.cpp)
target_link_libraries(test_go_nogo PRIVATE rc_flight_director GTest::gtest_main)
gtest_discover_tests(test_go_nogo)

# Bench sim retirement (2026-04-11): command handler accept/reject matrix
add_executable(test_command_handler test_command_handler.cpp)
target_link_libraries(test_command_handler PRIVATE rc_flight_director GTest::gtest_main)
gtest_discover_tests(test_command_handler)

# R-25-exec gate scaffold (2026-05-13): test_mode three-condition gate +
# clearing semantics. Verifies the council-required runtime gate that
# replaces the parallel bench tier (Approach A).
add_executable(test_test_mode test_test_mode.cpp)
target_link_libraries(test_test_mode PRIVATE rc_flight_director GTest::gtest_main)
gtest_discover_tests(test_test_mode)

# IVP-123: haversine distance + bearing math
add_executable(test_haversine test_haversine.cpp)
target_link_libraries(test_haversine PRIVATE GTest::gtest_main)
gtest_discover_tests(test_haversine)

# IVP-70: Guard functions + evaluator tests
add_executable(test_guards test_guards.cpp)
target_link_libraries(test_guards PRIVATE rc_flight_director GTest::gtest_main)
gtest_discover_tests(test_guards)

# IVP-71: Guard combinator + safety lockout tests
add_executable(test_guard_combinator test_guard_combinator.cpp)
target_link_libraries(test_guard_combinator PRIVATE rc_flight_director GTest::gtest_main)
gtest_discover_tests(test_guard_combinator)

# IVP-72: Action executor + flight actions tests
add_executable(test_action_executor test_action_executor.cpp)
target_link_libraries(test_action_executor PRIVATE rc_flight_director GTest::gtest_main)
gtest_discover_tests(test_action_executor)

# IVP-83: Phase-scheduled Q/R tests
add_executable(test_phase_qr test_phase_qr.cpp)
target_link_libraries(test_phase_qr PRIVATE rc_fusion GTest::gtest_main)
gtest_discover_tests(test_phase_qr)

# IVP-84: Confidence gate tests
add_executable(test_confidence_gate test_confidence_gate.cpp)
target_link_libraries(test_confidence_gate PRIVATE rc_fusion GTest::gtest_main)
gtest_discover_tests(test_confidence_gate)

# IVP-83: Innovation monitor tests
add_executable(test_innovation_monitor test_innovation_monitor.cpp)
target_link_libraries(test_innovation_monitor PRIVATE rc_fusion GTest::gtest_main)
gtest_discover_tests(test_innovation_monitor)

# IVP-74: Mission profile configuration tests
add_executable(test_mission_profile test_mission_profile.cpp)
target_link_libraries(test_mission_profile PRIVATE rc_flight_director GTest::gtest_main)
target_include_directories(test_mission_profile PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
gtest_discover_tests(test_mission_profile)

# IVP-111: Health monitor encoding + contract tests
add_executable(test_health_monitor test_health_monitor.cpp)
target_link_libraries(test_health_monitor PRIVATE GTest::gtest_main)
target_include_directories(test_health_monitor PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
gtest_discover_tests(test_health_monitor)

# Stage T Batch B IVP-T14: RF link-health state machine (pure helpers)
add_executable(test_rf_link_health test_rf_link_health.cpp)
target_link_libraries(test_rf_link_health PRIVATE GTest::gtest_main)
target_include_directories(test_rf_link_health PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
gtest_discover_tests(test_rf_link_health)

# Stage 0.5A: PIO2 SM3 autonomous RF TX kill watchdog (host test)
add_executable(test_rf_tx_kill
    test_rf_tx_kill.cpp
    ${CMAKE_SOURCE_DIR}/src/safety/rf_tx_kill.cpp)
target_link_libraries(test_rf_tx_kill PRIVATE GTest::gtest_main)
target_include_directories(test_rf_tx_kill PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_rf_tx_kill PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_rf_tx_kill)

# R-39: PIO2 backup deployment timer policy, pulse ticks, and RX latch (host test)
add_executable(test_pio_backup_timer
    test_pio_backup_timer.cpp
    ${CMAKE_SOURCE_DIR}/src/safety/pio_backup_timer.cpp)
target_link_libraries(test_pio_backup_timer PRIVATE GTest::gtest_main)
target_include_directories(test_pio_backup_timer PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_pio_backup_timer PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_pio_backup_timer)

# PMSAv8 MPU XN region calculation (host test)
add_executable(test_mpu_guard test_mpu_guard.cpp)
target_link_libraries(test_mpu_guard PRIVATE GTest::gtest_main)
target_include_directories(test_mpu_guard PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_mpu_guard PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_mpu_guard)

# Stage 2a: SX1276 PIO1 + DMA continuous FSK bitstream engine (host test)
add_executable(test_sx1276_pio_dma
    test_sx1276_pio_dma.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/sx1276_pio_dma.cpp
    ${CMAKE_SOURCE_DIR}/src/safety/rf_tx_kill.cpp)
target_link_libraries(test_sx1276_pio_dma PRIVATE Starcom::starcom GTest::gtest_main)
target_include_directories(test_sx1276_pio_dma PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_sx1276_pio_dma PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_sx1276_pio_dma)

# Stage 2b: SX1276 OEM hardware safety bounds, 915 MHz ImageCal, DS Table 7 & FSK continuous driver
add_executable(test_sx1276_oem_and_fsk
    test_sx1276_oem_and_fsk.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/sx1276_core.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/sx1276_lora.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/sx1276_fsk.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/sx1276_pio_dma.cpp
    ${CMAKE_SOURCE_DIR}/src/safety/rf_tx_kill.cpp)
target_link_libraries(test_sx1276_oem_and_fsk PRIVATE rc_log GTest::gtest_main)
target_include_directories(test_sx1276_oem_and_fsk PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/host_stubs
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_sx1276_oem_and_fsk PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_sx1276_oem_and_fsk)

# IVP-115: Notification engine resolver tests
add_executable(test_notify
    test_notify.cpp
    ${CMAKE_SOURCE_DIR}/src/notify/notify_backend_led.cpp
)
target_link_libraries(test_notify PRIVATE Starcom::starcom GTest::gtest_main)
target_include_directories(test_notify PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/notify
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_notify PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_notify)

# Firmware identity: generated rocketchip/version.h vs repo-root VERSION
add_executable(test_version test_version.cpp)
target_link_libraries(test_version PRIVATE GTest::gtest_main)
target_include_directories(test_version PRIVATE
    ${CMAKE_BINARY_DIR}/generated)
file(TO_CMAKE_PATH "${CMAKE_SOURCE_DIR}" _rc_repo_root)
target_compile_definitions(test_version PRIVATE
    RC_REPO_ROOT="${_rc_repo_root}")
gtest_discover_tests(test_version)

# Radio HW PaConfig / PaDac decode. Header-only. No SPI.
add_executable(test_radio_pa_decode test_radio_pa_decode.cpp)
target_link_libraries(test_radio_pa_decode PRIVATE GTest::gtest_main)
target_include_directories(test_radio_pa_decode PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)  # sx1276_regs.h includes rocketchip/radio_config_table.h
gtest_discover_tests(test_radio_pa_decode)

# Radio HW TX power clamp. Header-only plan. No SPI.
add_executable(test_radio_tx_power_clamp test_radio_tx_power_clamp.cpp)
target_link_libraries(test_radio_tx_power_clamp PRIVATE GTest::gtest_main)
target_include_directories(test_radio_tx_power_clamp PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
gtest_discover_tests(test_radio_tx_power_clamp)

# Same header with the +20 dBm compile-time opt-in defined.
add_executable(test_radio_tx_power_allow20 test_radio_tx_power_allow20.cpp)
target_link_libraries(test_radio_tx_power_allow20 PRIVATE GTest::gtest_main)
target_include_directories(test_radio_tx_power_allow20 PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)  # sx1276_regs.h includes rocketchip/radio_config_table.h
target_compile_definitions(test_radio_tx_power_allow20 PRIVATE
    RC_RFM95_ALLOW_20DBM=1)
gtest_discover_tests(test_radio_tx_power_allow20)

# Pad RX Hz: 2 s sliding window over CRC-ok counts. No Pico time.
add_executable(test_radio_rx_window
    test_radio_rx_window.cpp
    ${CMAKE_SOURCE_DIR}/src/diag/radio_rate_counters.cpp)
target_link_libraries(test_radio_rx_window PRIVATE rc_log GTest::gtest_main)
target_include_directories(test_radio_rx_window PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_radio_rx_window PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_radio_rx_window)

# LINK baseline counters. Sequence gap, airtime remainder, COP-P resend.
add_executable(test_link_baseline
    test_link_baseline.cpp
    ${CMAKE_SOURCE_DIR}/src/diag/link_baseline.cpp)
target_link_libraries(test_link_baseline PRIVATE rc_log Starcom::starcom GTest::gtest_main)
target_include_directories(test_link_baseline PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_link_baseline PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_link_baseline)

# FSK item 2: flash stall histogram, poll-gap counters, JEDEC decode.
add_executable(test_flash_stall_stats
    test_flash_stall_stats.cpp
    ${CMAKE_SOURCE_DIR}/src/diag/flash_stall_stats.cpp)
target_link_libraries(test_flash_stall_stats PRIVATE GTest::gtest_main)
target_include_directories(test_flash_stall_stats PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_flash_stall_stats PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_flash_stall_stats)

# QF tick skip after a stall: one tick, skip count, same phase grid.
add_executable(test_tick_skip
    test_tick_skip.cpp
    ${CMAKE_SOURCE_DIR}/src/diag/tick_skip.cpp)
target_link_libraries(test_tick_skip PRIVATE GTest::gtest_main)
target_include_directories(test_tick_skip PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_tick_skip PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_tick_skip)

# FSK open item C: CRC-fail vs good packet RSSI/SNR stats.
add_executable(test_rx_quality_stats
    test_rx_quality_stats.cpp
    ${CMAKE_SOURCE_DIR}/src/diag/rx_quality_stats.cpp)
target_link_libraries(test_rx_quality_stats PRIVATE GTest::gtest_main)
target_include_directories(test_rx_quality_stats PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_rx_quality_stats PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_rx_quality_stats)

# QP assert module name to crash-record index. Header-only.
add_executable(test_qp_module_id test_qp_module_id.cpp)
target_link_libraries(test_qp_module_id PRIVATE GTest::gtest_main)
target_include_directories(test_qp_module_id PRIVATE
    ${CMAKE_SOURCE_DIR}/src)
gtest_discover_tests(test_qp_module_id)

# Forced radio HW TX timeout latch. Header-only. No SPI.
add_executable(test_radio_tx_force test_radio_tx_force.cpp)
target_link_libraries(test_radio_tx_force PRIVATE GTest::gtest_main)
target_include_directories(test_radio_tx_force PRIVATE
    ${CMAKE_SOURCE_DIR}/src)
gtest_discover_tests(test_radio_tx_force)

# False receiver evidence right after our own transmit (W2b (d)). Header-only. No SPI.
add_executable(test_radio_post_tx_lock test_radio_post_tx_lock.cpp)
target_link_libraries(test_radio_post_tx_lock PRIVATE GTest::gtest_main)
target_include_directories(test_radio_post_tx_lock PRIVATE
    ${CMAKE_SOURCE_DIR}/src)
gtest_discover_tests(test_radio_post_tx_lock)

# SPI helper refuses register access before spi_bus_init() (Tiny: no radio,
# SPI never set up). Real spi_bus.cpp against counting SDK stubs.
add_executable(test_spi_bus_guard
    test_spi_bus_guard.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/spi_bus.cpp)
target_link_libraries(test_spi_bus_guard PRIVATE GTest::gtest_main)
target_include_directories(test_spi_bus_guard PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/host_stubs
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_spi_bus_guard PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_spi_bus_guard)

# R-35: config apply goes RX -> Standby -> writes -> RX. Real sx1276_lora.cpp
# against a register-recording fake of spi_bus (SX1276 Rev. 4 p.38).
add_executable(test_sx1276_config_standby
    test_sx1276_config_standby.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/sx1276_core.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/sx1276_lora.cpp
    ${CMAKE_SOURCE_DIR}/src/safety/rf_tx_kill.cpp)
target_link_libraries(test_sx1276_config_standby PRIVATE rc_log GTest::gtest_main)
target_include_directories(test_sx1276_config_standby PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/host_stubs
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_sx1276_config_standby PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_sx1276_config_standby)

# Register read-back, LDRO, airtime (CR and LDRO), RegOcp.
add_executable(test_sx1276_register_layer
    test_sx1276_register_layer.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/sx1276_core.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/sx1276_lora.cpp
    ${CMAKE_SOURCE_DIR}/src/safety/rf_tx_kill.cpp)
target_link_libraries(test_sx1276_register_layer PRIVATE rc_log GTest::gtest_main)
target_include_directories(test_sx1276_register_layer PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/host_stubs
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_sx1276_register_layer PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_sx1276_register_layer)

# Item 3 phase 3.3 step 1: AO_Radio QEP states and split RX/TX settings.
add_executable(test_ao_radio_states
    test_ao_radio_states.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/sx1276_core.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/sx1276_lora.cpp
    ${CMAKE_SOURCE_DIR}/src/safety/rf_tx_kill.cpp)
target_link_libraries(test_ao_radio_states PRIVATE rc_log GTest::gtest_main)
target_include_directories(test_ao_radio_states PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/host_stubs
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_ao_radio_states PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_ao_radio_states)


# Item 3 phase 3.1: radio top edge, CCSDS 211.1-B-4 §3.2 (Tables 3-2 / 3-3,
# CARRIER_ACQUIRED / SYMBOL_INLOCK_STATUS stand-ins, plan rows C2-C4, C6).
add_executable(test_radio_top_edge test_radio_top_edge.cpp)
target_link_libraries(test_radio_top_edge PRIVATE GTest::gtest_main)
target_include_directories(test_radio_top_edge PRIVATE ${CMAKE_SOURCE_DIR}/include)
gtest_discover_tests(test_radio_top_edge)

# 3.1 driver half: RegModemStat bits 0 and 1, ValidHeader fallback, controls.
add_executable(test_sx1276_top_edge
    test_sx1276_top_edge.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/sx1276_core.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/sx1276_lora.cpp
    ${CMAKE_SOURCE_DIR}/src/safety/rf_tx_kill.cpp)
target_link_libraries(test_sx1276_top_edge PRIVATE rc_log GTest::gtest_main)
target_include_directories(test_sx1276_top_edge PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/host_stubs
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_sx1276_top_edge PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_sx1276_top_edge)

# 3.1 MAC half: the byte pump consumes the two signals (E47, E45, E50; X31).
add_executable(test_starcom_top_edge_signals
    test_starcom_top_edge_signals.cpp
    ${RC_STARCOM_ADAPT_SESSION_SOURCES}
    ${RC_PROX_C_SOURCES}
    ${RC_PROX_CXX_SOURCES}
)
target_link_libraries(test_starcom_top_edge_signals PRIVATE Starcom::starcom qep GTest::gtest_main)
target_include_directories(test_starcom_top_edge_signals PRIVATE
    ${RC_PROX_INCLUDE_DIRS}
    ${RC_VERSION_GENERATED_DIR}
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src
)
gtest_discover_tests(test_starcom_top_edge_signals)

# Diag T=0 [Radio] lines: "fitted=NO" and no read when no radio is fitted.
add_executable(test_diag_radio_precondition
    test_diag_radio_precondition.cpp
    ${CMAKE_SOURCE_DIR}/src/diag/diag_radio_precondition.cpp)
target_link_libraries(test_diag_radio_precondition PRIVATE rc_log GTest::gtest_main)
target_include_directories(test_diag_radio_precondition PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/host_stubs
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_diag_radio_precondition PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_diag_radio_precondition)

# ICM-20948 full-scale codes / scale factors and the pack range (±16 g /
# ±2000 dps, Council 2026-11-21). Header-only; board.h via host stubs.
add_executable(test_icm20948_fs test_icm20948_fs.cpp)
target_link_libraries(test_icm20948_fs PRIVATE GTest::gtest_main)
target_include_directories(test_icm20948_fs PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/host_stubs
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_icm20948_fs PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_icm20948_fs)

# IMU I2C transfer budget (~2 ms pack value vs the burst's bus time).
add_executable(test_imu_i2c_budget test_imu_i2c_budget.cpp)
target_link_libraries(test_imu_i2c_budget PRIVATE GTest::gtest_main)
target_include_directories(test_imu_i2c_budget PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/host_stubs
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_imu_i2c_budget PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_imu_i2c_budget)

# Core 1 IMU recover policy (plan section 4 gap 1): pure decision logic.
add_executable(test_imu_recover_policy test_imu_recover_policy.cpp)
target_link_libraries(test_imu_recover_policy PRIVATE GTest::gtest_main)
target_include_directories(test_imu_recover_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/host_stubs
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_imu_recover_policy PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_imu_recover_policy)

# icm20948_reinit against a register-level fake of the i2c_master calls.
add_executable(test_icm20948_reinit
    test_icm20948_reinit.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/icm20948.cpp)
target_link_libraries(test_icm20948_reinit PRIVATE GTest::gtest_main)
target_include_directories(test_icm20948_reinit PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/host_stubs
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_icm20948_reinit PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_icm20948_reinit)

# Logging Rework Phase 3: ICM-20948 OEM DS-000189 FIFO driver tests
add_executable(test_icm20948_fifo
    test_icm20948_fifo.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/icm20948.cpp)
target_link_libraries(test_icm20948_fifo PRIVATE GTest::gtest_main)
target_include_directories(test_icm20948_fifo PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/host_stubs
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_icm20948_fifo PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_icm20948_fifo)

# Logging Rework Phase 3: hardware-agnostic RawSampleRing SPSC & Core0 WCET budget
add_executable(test_raw_sample_ring test_raw_sample_ring.cpp)
target_link_libraries(test_raw_sample_ring PRIVATE GTest::gtest_main)
target_include_directories(test_raw_sample_ring PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
gtest_discover_tests(test_raw_sample_ring)

# Logging Rework Phase 4: watchdog scratch recovery & top-down NOR erase
add_executable(test_log_recovery_scratch test_log_recovery_scratch.cpp)
target_link_libraries(test_log_recovery_scratch PRIVATE GTest::gtest_main)
target_include_directories(test_log_recovery_scratch PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
gtest_discover_tests(test_log_recovery_scratch)

# Logging Rework Phase 6: CFDP 727.0-B-5 Class 1 + Closure USB offload adapter
add_executable(test_cfdp_usb_offload
    test_cfdp_usb_offload.cpp
    ${CMAKE_SOURCE_DIR}/src/logging/cfdp_usb_offload.cpp)
target_link_libraries(test_cfdp_usb_offload PRIVATE Starcom::starcom GTest::gtest_main)
target_include_directories(test_cfdp_usb_offload PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
gtest_discover_tests(test_cfdp_usb_offload)

# Phase 3: CFDP 727.0-B-5 Class 2 Proximity-1 RF offload adapter
add_executable(test_cfdp_rf_offload
    test_cfdp_rf_offload.cpp
    ${CMAKE_SOURCE_DIR}/src/logging/cfdp_rf_offload.cpp)
target_link_libraries(test_cfdp_rf_offload PRIVATE Starcom::starcom GTest::gtest_main)
target_include_directories(test_cfdp_rf_offload PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
gtest_discover_tests(test_cfdp_rf_offload)

# Non-blocking PA1010D GPS init state machine (against i2c_master link seam)
add_executable(test_gps_pa1010d_init_service
    test_gps_pa1010d_init_service.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/gps_pa1010d.cpp
    ${CMAKE_SOURCE_DIR}/lib/lwgps/lwgps/src/lwgps/lwgps.c)
target_link_libraries(test_gps_pa1010d_init_service PRIVATE GTest::gtest_main)
target_include_directories(test_gps_pa1010d_init_service PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/host_stubs
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/drivers
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/lib/lwgps/lwgps/src/include)
target_include_directories(test_gps_pa1010d_init_service SYSTEM PRIVATE
    ${CMAKE_SOURCE_DIR}/EXTERNAL/etl-20.47.1)
target_compile_definitions(test_gps_pa1010d_init_service PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_gps_pa1010d_init_service)

# R-75: Real src/drivers/i2c_master.cpp against register-level DW_apb_i2c stubs
add_executable(test_i2c_master_async
    test_i2c_master_async.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/i2c_master.cpp)
target_link_libraries(test_i2c_master_async PRIVATE rc_log GTest::gtest_main)
target_include_directories(test_i2c_master_async PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/i2c_master_stubs
    ${CMAKE_CURRENT_SOURCE_DIR}/host_stubs
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/drivers
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_i2c_master_async PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_i2c_master_async)

# R-78: Fruit Jam ESP_CS (GPIO 46) driven HIGH before releasing GPIO 22 RESET
add_executable(test_board_fruit_jam_esp_cs
    test_board_fruit_jam_esp_cs.cpp)
target_link_libraries(test_board_fruit_jam_esp_cs PRIVATE GTest::gtest_main)
target_include_directories(test_board_fruit_jam_esp_cs PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/i2c_master_stubs
    ${CMAKE_CURRENT_SOURCE_DIR}/host_stubs
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_board_fruit_jam_esp_cs PRIVATE ROCKETCHIP_HOST_TEST=1)
gtest_discover_tests(test_board_fruit_jam_esp_cs)

add_executable(test_station_dio_eval test_station_dio_eval.cpp)
target_link_libraries(test_station_dio_eval PRIVATE GTest::gtest_main)
target_include_directories(test_station_dio_eval PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
gtest_discover_tests(test_station_dio_eval)

# Station late-join PHY scan. Header-only. Not wired into firmware.
add_executable(test_station_phy_scan test_station_phy_scan.cpp)
target_link_libraries(test_station_phy_scan PRIVATE GTest::gtest_main)
target_include_directories(test_station_phy_scan PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
gtest_discover_tests(test_station_phy_scan)

# Vehicle DIO bench wait-for-TX-idle latch. Header-only. No SPI.
add_executable(test_station_dio_pending test_station_dio_pending.cpp)
target_link_libraries(test_station_dio_pending PRIVATE GTest::gtest_main)
target_include_directories(test_station_dio_pending PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_station_dio_pending PRIVATE ROCKETCHIP_DEV_MODE=1)
gtest_discover_tests(test_station_dio_pending)

add_executable(test_station_dio_pending_field test_station_dio_pending.cpp)
target_link_libraries(test_station_dio_pending_field PRIVATE GTest::gtest_main)
target_include_directories(test_station_dio_pending_field PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
gtest_discover_tests(test_station_dio_pending_field)

add_executable(test_cli_engine test_cli_engine.cpp)
target_link_libraries(test_cli_engine PRIVATE GTest::gtest_main)
target_include_directories(test_cli_engine PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_cli_engine PRIVATE ROCKETCHIP_DEV_MODE=1)
gtest_discover_tests(test_cli_engine)

add_executable(test_cli_engine_field test_cli_engine.cpp)
target_link_libraries(test_cli_engine_field PRIVATE GTest::gtest_main)
target_include_directories(test_cli_engine_field PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
gtest_discover_tests(test_cli_engine_field)

add_executable(test_cli_catalog test_cli_catalog.cpp)
target_link_libraries(test_cli_catalog PRIVATE GTest::gtest_main)
target_include_directories(test_cli_catalog PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_cli_catalog PRIVATE ROCKETCHIP_DEV_MODE=1)
gtest_discover_tests(test_cli_catalog)

# Stage L IVP-L3: pre-arm fail auto-clear helper (pure, header-only)
add_executable(test_prearm_fail_ticks test_prearm_fail_ticks.cpp)
target_link_libraries(test_prearm_fail_ticks PRIVATE GTest::gtest_main)
target_include_directories(test_prearm_fail_ticks PRIVATE
    ${CMAKE_SOURCE_DIR}/include)
gtest_discover_tests(test_prearm_fail_ticks)

# WMM GPS-fix persist gate (pure, header-only): a fix after ARM is applied
# in RAM but its cal-storage flash write waits for kIdle.
add_executable(test_wmm_persist test_wmm_persist.cpp)
target_link_libraries(test_wmm_persist PRIVATE GTest::gtest_main)
target_include_directories(test_wmm_persist PRIVATE
    ${CMAKE_SOURCE_DIR}/src)
gtest_discover_tests(test_wmm_persist)

# R-6c (2026-05-07 audit): Levenberg-Marquardt solver host coverage.
# Pure-function module extracted from calibration_manager.cpp; tests pin
# bytes-on-wire identity of the LM math under template dispatch.
add_executable(test_calibration_lm
    test_calibration_lm.cpp
    ${CMAKE_SOURCE_DIR}/src/calibration/lm_solver.cpp)
target_link_libraries(test_calibration_lm PRIVATE GTest::gtest_main)
target_include_directories(test_calibration_lm PRIVATE
    ${CMAKE_SOURCE_DIR})
gtest_discover_tests(test_calibration_lm)

# Item 4 Step 4.6: host coverage for split calibration apply + IMU/baro/6-pos solvers.
add_executable(test_calibration_manager
    test_calibration_manager.cpp
    ${CMAKE_SOURCE_DIR}/src/calibration/cal_apply.cpp
    ${CMAKE_SOURCE_DIR}/src/calibration/cal_solvers_imu_baro.cpp
    ${CMAKE_SOURCE_DIR}/src/calibration/calibration_data.cpp
    ${CMAKE_SOURCE_DIR}/src/calibration/lm_solver.cpp)
target_link_libraries(test_calibration_manager PRIVATE GTest::gtest_main)
target_include_directories(test_calibration_manager PRIVATE
    ${CMAKE_SOURCE_DIR}
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/calibration)
gtest_discover_tests(test_calibration_manager)

# R-5 Unit B (2026-05-16): rc_log host tests — printf-subset formatter byte-on-wire
# parity against libc snprintf for the 13 format-spec patterns from
# docs/audits/STDIO_FORMAT_SPEC_INVENTORY_2026-05-15.md plus truncation
# and bench_sim-monitored log-line tests. Council 3-persona acceptance
# criterion #1 (float-rounding parity).
add_executable(test_rc_log test_rc_log.cpp)
target_link_libraries(test_rc_log PRIVATE rc_log GTest::gtest_main)
gtest_discover_tests(test_rc_log)

# rc_snprintf — buffer-bound sibling of rc_log (R-5 Unit G.1).
add_executable(test_rc_snprintf test_rc_snprintf.cpp)
target_link_libraries(test_rc_snprintf PRIVATE rc_log GTest::gtest_main)
gtest_discover_tests(test_rc_snprintf)

# Status LED backend selection + RGB animation (Tiny discrete LED path).
add_executable(test_status_led_policy test_status_led_policy.cpp)
target_link_libraries(test_status_led_policy PRIVATE GTest::gtest_main)
target_include_directories(test_status_led_policy PRIVATE ${CMAKE_SOURCE_DIR}/include)
gtest_discover_tests(test_status_led_policy)

# Boot hardware check: PSRAM counted only when the pack fits it.
add_executable(test_psram_check_policy test_psram_check_policy.cpp)
target_link_libraries(test_psram_check_policy PRIVATE GTest::gtest_main)
target_include_directories(test_psram_check_policy PRIVATE ${CMAKE_SOURCE_DIR}/include)
gtest_discover_tests(test_psram_check_policy)

# Boot hardware check: sensors derived from scripts/ci/board_profiles.json (R-36).
add_executable(test_sensor_check_policy test_sensor_check_policy.cpp)
target_link_libraries(test_sensor_check_policy PRIVATE GTest::gtest_main)
target_include_directories(test_sensor_check_policy PRIVATE ${CMAKE_SOURCE_DIR}/include)
gtest_discover_tests(test_sensor_check_policy)

add_executable(test_rgb_led_animate test_rgb_led_animate.cpp)
target_link_libraries(test_rgb_led_animate PRIVATE GTest::gtest_main)
target_include_directories(test_rgb_led_animate PRIVATE ${CMAKE_SOURCE_DIR}/include)
gtest_discover_tests(test_rgb_led_animate)

# -----------------------------------------------------------------------------
# Host Python: Tier 4 `_rc_test_common` harness + scripts/*.py syntax check.
#
# Requires Python 3 with `pip install pyserial` (imports `_rc_test_common`).
#
# Run with normal host build (`cmake .. -DBUILD_TESTS=ON`):
#   ctest -R scripts_
# or:
#   ctest -L python
# -----------------------------------------------------------------------------
find_package(Python3 COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
    add_test(
        NAME scripts_generated_profiles
        COMMAND ${Python3_EXECUTABLE} scripts/audit/check_generated_profiles.py
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    set_tests_properties(scripts_generated_profiles PROPERTIES LABELS "python;audit-cycle")
    add_test(
        NAME scripts_generate_profile
        COMMAND ${Python3_EXECUTABLE} scripts/test_generate_profile.py
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    add_test(
        NAME scripts_rc_test_common
        COMMAND ${Python3_EXECUTABLE} scripts/test__rc_test_common.py
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    add_test(
        NAME scripts_python_compileall
        COMMAND ${Python3_EXECUTABLE} -m compileall -q scripts
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    # R-25-exec audit invariant — every fault_force_* entry checks
    # rc::test_mode_active() at line 1 of body. Mechanizes the previously-
    # manual grep + walk-through per
    # standards/CODING_STANDARDS.md "R-25-exec test-mode audit invariant".
    add_test(
        NAME scripts_fault_force_gate_audit
        COMMAND ${Python3_EXECUTABLE} scripts/audit/check_fault_force_gates.py
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    add_test(
        NAME scripts_pre_commit_fixture
        COMMAND ${Python3_EXECUTABLE} scripts/audit/pre_commit_fixture_test.py
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    add_test(
        NAME scripts_firmware_tree
        COMMAND ${Python3_EXECUTABLE} scripts/test_firmware_tree.py
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    add_test(
        NAME scripts_warm_reboot_audit
        COMMAND ${Python3_EXECUTABLE} scripts/test_warm_reboot_audit.py
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    # Starcom core does not include Pico SDK or RP2350 hardware headers
    # (PR-9). The nested Starcom build has its tests off, so the RC host
    # ctest (pre-commit hook) runs the same check here.
    add_test(
        NAME scripts_starcom_core_includes
        COMMAND ${Python3_EXECUTABLE} starcom/tests/check_core_includes.py starcom
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    # L2-P3 citation inventory — informational. Produces a deduplicated
    # population of citations across standards/*.md for audit cycles per
    # standards/AUDIT_GUIDANCE.md Tier 3.8 (L2-P2 exhaustive + L2-P4 scope).
    # Wired as a ctest so the script's own self-consistency is gated
    # (parses every standards/*.md without exception); the inventory output
    # itself is not checked against a baseline (it WILL change as standards
    # evolve — by design).
    add_test(
        NAME scripts_list_citations
        COMMAND ${Python3_EXECUTABLE} scripts/audit/list_citations.py
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    # L2-P3 citation verification — walks the inventory and checks each
    # citation against its source. Phase 1 URL liveness via curl,
    # Phase 2 file-path liveness, Phase 3 LL/IVP/R-finding cross-refs,
    # Phase 4 emits a manual PDF checklist.
    #
    # NOT wired into the pre-commit gate: Phase 1 does ~18 HTTPS
    # requests (~30-60s wall time, transient 5xx common). That belongs
    # in audit-cycle runs, not per-commit. Invoke manually:
    #   python scripts/audit/verify_citations.py
    # OR via the audit-cycle label:
    #   ctest -L audit-cycle
    add_test(
        NAME scripts_verify_citations
        COMMAND ${Python3_EXECUTABLE} scripts/audit/verify_citations.py
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    set_tests_properties(scripts_verify_citations PROPERTIES
        TIMEOUT 300
        LABELS "audit-cycle"
    )
    # C6.a Mission Profile threshold cross-check vs OpenRocket predictions
    # (council-approved 2026-05-22, see docs/decisions/
    # OPENROCKET_INTEGRATION_EVALUATION_2026-05-22.md). Advisory only —
    # surfaces threshold-vs-prediction conflicts; humans disposition.
    # Audit-cycle label (not per-commit) because changing motor or .rkt
    # could produce CONFLICT exit-1 without flight-critical implication.
    add_test(
        NAME scripts_check_mission_profile_vs_or
        COMMAND ${Python3_EXECUTABLE} scripts/audit/check_mission_profile_vs_or.py
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    set_tests_properties(scripts_check_mission_profile_vs_or PROPERTIES
        LABELS "audit-cycle"
    )
    add_test(
        NAME scripts_check_function_size_lizard
        COMMAND ${Python3_EXECUTABLE} scripts/audit/test_check_function_size_lizard.py
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    add_test(
        NAME scripts_board_expected_hw
        COMMAND ${Python3_EXECUTABLE} scripts/audit/check_board_expected_hw.py
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    add_test(
        NAME scripts_check_field_elf_symbols
        COMMAND ${Python3_EXECUTABLE} scripts/audit/test_check_field_elf_symbols.py
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    add_test(
        NAME scripts_check_elf_budget
        COMMAND ${Python3_EXECUTABLE} scripts/audit/test_check_elf_budget.py
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    add_test(
        NAME scripts_check_core1_no_xip
        COMMAND ${Python3_EXECUTABLE} scripts/audit/test_check_core1_no_xip.py
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    add_test(
        NAME scripts_radio_link_bench_self_check
        COMMAND ${Python3_EXECUTABLE} scripts/radio_link_bench.py --self-check
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    add_test(
        NAME ccsds_navigator_tests
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/starcom/standards/ccsds/navigator/test_navigator.py
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    set_tests_properties(
        scripts_generate_profile
        scripts_rc_test_common
        scripts_python_compileall
        scripts_fault_force_gate_audit
        scripts_pre_commit_fixture
        scripts_firmware_tree
        scripts_warm_reboot_audit
        scripts_list_citations
        scripts_check_function_size_lizard
        scripts_board_expected_hw
        scripts_check_field_elf_symbols
        scripts_check_core1_no_xip
        scripts_check_elf_budget
        scripts_radio_link_bench_self_check
        ccsds_navigator_tests
        PROPERTIES LABELS "python"
    )
else()
    message(WARNING "Python 3 interpreter not found — skipping scripts/ CMake tests")
endif()

# ---------------------------------------------------------------------------
# Prox half-duplex machine generated by STARS (tools/stars_prox, docs/tools/STARS_CODEGEN_APPROACH.md)
# ---------------------------------------------------------------------------
find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
    set(PROX_TOOLS ${CMAKE_SOURCE_DIR}/tools/stars_prox)
    set(PROX_TGEN ${CMAKE_CURRENT_BINARY_DIR}/prox_table_gen)

    # The case table and the test-double hooks are made at build time. The expected results come from the independent oracle
    # (book_model.py: book_tables.md + project_rulings.md only). The chart and the hook tags only name the hooks.
    set(PROX_PLAN ${CMAKE_SOURCE_DIR}/tools/stars_prox/spec)
    file(GLOB PROX_HOOK_SOURCES ${CMAKE_SOURCE_DIR}/src/starcom_adapt/prox/*.cpp)
    add_custom_command(
        OUTPUT ${PROX_TGEN}/cases.inc ${PROX_TGEN}/ProxImpl.h ${PROX_TGEN}/prox_impl.c ${PROX_TGEN}/rulings_exercised.json
        COMMAND ${Python3_EXECUTABLE} ${PROX_TOOLS}/harness/gen_harness.py ${PROX_TGEN}
        DEPENDS ${PROX_TOOLS}/harness/gen_harness.py ${PROX_TOOLS}/book_model.py ${PROX_TOOLS}/prox_check.py
                ${PROX_TOOLS}/ProxHalfDuplex.plantuml ${PROX_PLAN}/book_tables.md ${PROX_PLAN}/project_rulings.md
                ${PROX_PLAN}/project_rulings_2026-11-28_duke_addendum.md ${PROX_PLAN}/project_rulings_2026-11-28_hailing_default.md
                ${PROX_PLAN}/project_rulings_2026-11-28_token_pass_limit.md
                ${PROX_PLAN}/project_rulings_2026-12-09_step3_reconnect.md
                ${PROX_HOOK_SOURCES}
        COMMENT "Prox table test: generating the hook doubles and the case table from the book oracle")
    # The mutant: the generated Prox.c with one transition target changed. The table test must fail on it.
    add_custom_command(
        OUTPUT ${PROX_TGEN}/mutant/Prox.c
        COMMAND ${Python3_EXECUTABLE} ${PROX_TOOLS}/harness/mutate_prox.py
                ${CMAKE_SOURCE_DIR}/src/starcom_adapt/prox_gen/Prox.c ${PROX_TGEN}/mutant/Prox.c
        DEPENDS ${PROX_TOOLS}/harness/mutate_prox.py ${CMAKE_SOURCE_DIR}/src/starcom_adapt/prox_gen/Prox.c
        COMMENT "Prox table test: making the mutant Prox.c")
    set(PROX_TABLE_INC ${CMAKE_SOURCE_DIR}/src/starcom_adapt/prox/compat ${CMAKE_SOURCE_DIR}/src/starcom_adapt/prox_gen)

    add_executable(test_prox_table
        stars_prox/test_prox_table.c ${PROX_TGEN}/prox_impl.c ${CMAKE_SOURCE_DIR}/src/starcom_adapt/prox_gen/Prox.c)
    target_include_directories(test_prox_table PRIVATE ${PROX_TGEN} ${PROX_TABLE_INC})
    target_link_libraries(test_prox_table PRIVATE qep)
    add_test(NAME stars_prox_table COMMAND test_prox_table)

    add_executable(test_prox_table_mutant
        stars_prox/test_prox_table.c ${PROX_TGEN}/prox_impl.c ${PROX_TGEN}/mutant/Prox.c)
    target_include_directories(test_prox_table_mutant PRIVATE ${PROX_TGEN} ${PROX_TABLE_INC})
    target_link_libraries(test_prox_table_mutant PRIVATE qep)
    add_test(NAME stars_prox_table_mutant_is_caught COMMAND test_prox_table_mutant)
    set_tests_properties(stars_prox_table_mutant_is_caught PROPERTIES WILL_FAIL TRUE)

    # Rule 3.D: the order in which QEP runs transition action, exit and entry actions.
    add_executable(test_prox_order_probe stars_prox/probe_order.c stars_prox/gen/Mach.c)
    target_include_directories(test_prox_order_probe PRIVATE
        ${CMAKE_SOURCE_DIR}/src/starcom_adapt/prox/compat ${CMAKE_CURRENT_SOURCE_DIR}/stars_prox
        ${CMAKE_CURRENT_SOURCE_DIR}/stars_prox/gen)
    target_link_libraries(test_prox_order_probe PRIVATE qep)
    add_test(NAME stars_prox_order_probe COMMAND test_prox_order_probe)

    # The real hooks on a real MacSession, compared with the same case table.
    add_executable(test_starcom_prox test_starcom_prox.cpp)
    target_sources(test_starcom_prox PRIVATE ${RC_PROX_C_SOURCES} ${RC_PROX_CXX_SOURCES}
        ${RC_STARCOM_ADAPT_SESSION_SOURCES}
        ${PROX_TGEN}/cases.inc)
    target_compile_definitions(test_starcom_prox PRIVATE PROX_CASES_INC="${PROX_TGEN}/cases.inc")
    target_include_directories(test_starcom_prox PRIVATE ${RC_PROX_INCLUDE_DIRS}
        ${RC_VERSION_GENERATED_DIR} ${CMAKE_SOURCE_DIR}/include ${CMAKE_SOURCE_DIR}/src)
    target_link_libraries(test_starcom_prox PRIVATE Starcom::starcom qep GTest::gtest_main)
    gtest_discover_tests(test_starcom_prox)

    # The committed generated files are the ones the committed chart and tools make. The chart and the hook tags are held to the
    # book (prox_check.py), with negative tests. Every behavior ruling of project_rulings.md is exercised by a case of the table.
    add_test(NAME stars_prox_generated_files COMMAND ${Python3_EXECUTABLE} ${PROX_TOOLS}/check_committed.py
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
    add_test(NAME stars_prox_book_check COMMAND ${Python3_EXECUTABLE} ${PROX_TOOLS}/prox_check.py)
    add_test(NAME stars_prox_book_check_negative COMMAND ${Python3_EXECUTABLE} ${PROX_TOOLS}/test_prox_check.py)
    add_test(NAME stars_prox_rulings_exercised COMMAND ${Python3_EXECUTABLE} ${PROX_TOOLS}/prox_check.py
        --rulings-report ${PROX_TGEN}/rulings_exercised.json)
    set_tests_properties(stars_prox_generated_files stars_prox_book_check stars_prox_book_check_negative
        stars_prox_rulings_exercised PROPERTIES LABELS "python")

    # Stage 2c: STARS RadioTransceiver HSM exhaustive tests + per-modem MTU + generated-file check.
    add_executable(test_radio_transceiver_hsm test_radio_transceiver_hsm.cpp)
    target_link_libraries(test_radio_transceiver_hsm PRIVATE
        rc_radio_hsm rc_telemetry Starcom::starcom qep rc_log GTest::gtest_main)
    gtest_discover_tests(test_radio_transceiver_hsm)

    add_test(NAME stars_radio_generated_files
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/stars_radio/check_committed.py
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
    set_tests_properties(stars_radio_generated_files PROPERTIES LABELS "python")

    # Step 4.4b + Phase 1 Logging SEDS: C++ codecs -> Yamcs 660.0-B-2 XTCE parity + live Yamcs oracle
    add_executable(test_log_ccsds_codecs test_log_ccsds_codecs.cpp)
    target_link_libraries(test_log_ccsds_codecs PRIVATE rc_log_ccsds GTest::gtest_main)
    gtest_discover_tests(test_log_ccsds_codecs)

    add_executable(test_flight_logger test_flight_logger.cpp)
    target_link_libraries(test_flight_logger PRIVATE rc_flight_logger GTest::gtest_main)
    gtest_discover_tests(test_flight_logger)

    add_test(NAME stars_logger_generated_files
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/stars_logger/check_committed.py
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
    add_test(NAME stars_logger_hsm_oracle
        COMMAND ${Python3_EXECUTABLE} -m unittest discover -s ${CMAKE_SOURCE_DIR}/tools/stars_logger -p "test_*.py" -v
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
    set_tests_properties(stars_logger_generated_files stars_logger_hsm_oracle
        PROPERTIES LABELS "python")

    add_executable(emit_sdu_vectors emit_sdu_vectors.cpp)
    target_link_libraries(emit_sdu_vectors PRIVATE rc_log_ccsds rc_telemetry Starcom::starcom)
    target_compile_definitions(emit_sdu_vectors PRIVATE _CRT_SECURE_NO_WARNINGS)

    add_test(NAME eds_codegen_check
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/eds_codegen/gen_eds.py --check
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
    add_test(NAME eds_codegen_tests
        COMMAND ${Python3_EXECUTABLE} -m unittest discover -s ${CMAKE_SOURCE_DIR}/tools/eds_codegen -p "test_*.py" -v
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
    add_test(NAME scripts_decode_flight_log_v3
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/scripts/test_decode_flight_log_v3.py
            --emitter $<TARGET_FILE:emit_sdu_vectors>
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
    add_test(NAME scripts_cfdp_offload
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/scripts/test_cfdp_offload.py
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
    set_tests_properties(scripts_cfdp_offload PROPERTIES LABELS "python")
    set_tests_properties(eds_codegen_check eds_codegen_tests scripts_decode_flight_log_v3
        PROPERTIES LABELS "python")

    add_executable(test_cs_stream_replay test_cs_stream_replay.cpp)
    target_link_libraries(test_cs_stream_replay PRIVATE Starcom::starcom GTest::gtest_main)
    gtest_discover_tests(test_cs_stream_replay
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

    # Stage 3a: FSK catalog codegen, §B1.2.6 / OD-3 comm map, FSK bearer timing, §9.5 LBH, §3.6(1) guard
    add_executable(test_stage3a_fsk_catalog_and_guard test_stage3a_fsk_catalog_and_guard.cpp)
    target_include_directories(test_stage3a_fsk_catalog_and_guard PRIVATE
        ${RC_PROX_INCLUDE_DIRS}
        ${RC_VERSION_GENERATED_DIR}
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src)
    target_link_libraries(test_stage3a_fsk_catalog_and_guard PRIVATE
        rc_telemetry Starcom::starcom qep rc_log GTest::gtest_main)
    gtest_discover_tests(test_stage3a_fsk_catalog_and_guard)

    # Stage 3b: AO_Radio FSK stream bridge, 16-phase loopback, asym, PIO2 SM3 recovery
    add_executable(test_stage3b_fsk_radio_bridge
        test_stage3b_fsk_radio_bridge.cpp
        ${CMAKE_SOURCE_DIR}/src/active_objects/ao_radio_fsk.cpp
        ${CMAKE_SOURCE_DIR}/src/drivers/sx1276_core.cpp
        ${CMAKE_SOURCE_DIR}/src/drivers/sx1276_fsk.cpp
        ${CMAKE_SOURCE_DIR}/src/drivers/sx1276_pio_dma.cpp
        ${CMAKE_SOURCE_DIR}/src/safety/rf_tx_kill.cpp
        ${CMAKE_SOURCE_DIR}/src/starcom_adapt/comm_catalog_map.cpp)
    target_include_directories(test_stage3b_fsk_radio_bridge PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/host_stubs
        ${RC_PROX_INCLUDE_DIRS}
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src)
    target_compile_definitions(test_stage3b_fsk_radio_bridge PRIVATE ROCKETCHIP_HOST_TEST=1)
    target_link_libraries(test_stage3b_fsk_radio_bridge PRIVATE
        Starcom::starcom rc_log GTest::gtest_main)
    gtest_discover_tests(test_stage3b_fsk_radio_bridge)

    # Stage 4b: S6 Book FEC BSC & equal-Eb/N0 host comparison (Uncoded vs K=7 r=1/2 vs LDPC(2048,1024))
    add_executable(test_stage4b_fec_bench test_stage4b_fec_bench.cpp)
    target_link_libraries(test_stage4b_fec_bench PRIVATE
        Starcom::starcom GTest::gtest_main)
    gtest_discover_tests(test_stage4b_fec_bench)

    add_test(NAME fsk_catalog_generated_files
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/fsk_catalog/gen_fsk_catalog.py --check
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
    add_test(NAME fsk_catalog_validation
        COMMAND ${Python3_EXECUTABLE} -m unittest discover -s ${CMAKE_SOURCE_DIR}/tools/fsk_catalog -p "test_*.py" -v
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
    add_test(NAME scripts_antigravity_irreversible_guard
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/scripts/hooks/test_antigravity_irreversible_guard.py -v
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
    set_tests_properties(fsk_catalog_generated_files fsk_catalog_validation scripts_antigravity_irreversible_guard PROPERTIES LABELS "python")

    add_test(NAME yamcs_mdb_parity
        COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_SOURCE_DIR}/docs/gcs/yamcs/tests/verify_xtce_parity.py
            --emitter $<TARGET_FILE:emit_sdu_vectors>
            --offline
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
    add_test(NAME yamcs_live_xtce_oracle
        COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_SOURCE_DIR}/docs/gcs/yamcs/tests/verify_xtce_parity.py
            --emitter $<TARGET_FILE:emit_sdu_vectors>
            --live-yamcs
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
    set_tests_properties(yamcs_mdb_parity PROPERTIES LABELS "python;yamcs")
    set_tests_properties(yamcs_live_xtce_oracle PROPERTIES LABELS "python;yamcs")
else()
    message(WARNING "Python 3 interpreter not found - skipping the Prox (STARS) tests")
endif()

# JSF AV 101-106 remediation (T-4, T-7): evt_cast<E> and DEBUG-enabled rc_debug.h
add_executable(test_template_safety test_template_safety.cpp)
target_include_directories(test_template_safety PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/host_stubs
    ${CMAKE_SOURCE_DIR}/lib/qep)
target_compile_definitions(test_template_safety PRIVATE DEBUG)
target_link_libraries(test_template_safety PRIVATE qep rc_log GTest::gtest_main)
gtest_discover_tests(test_template_safety)
