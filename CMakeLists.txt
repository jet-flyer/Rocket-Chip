# RocketChip CMake Build System
#
# Two build modes:
#   Target build (default Feather): cmake -B build -G Ninja
#   Tiny 2350 vehicle:              cmake -B build_tiny -G Ninja -DPICO_BOARD=pimoroni_tiny2350
#   Host tests:                     cmake -B build_host -G Ninja -DBUILD_TESTS=ON
#
# The BUILD_TESTS gate selects between Pico SDK target build and
# host-side test build. They are mutually exclusive.

cmake_minimum_required(VERSION 3.25)

option(BUILD_TESTS "Build host-side tests (no Pico SDK)" OFF)
option(ROCKETCHIP_DEV_MODE
    "Compile inject, cal-reset, and runtime DEV_MODE toggle into the ELF (OFF for field images)"
    ON)
# FSK pre-plan item 2. TEST BUILD ONLY: scratch-page flash loop (Debug 'j')
# in a 1.5 MB area below the flash-safe test sector (logging/flash_scratch.h).
# The flight-log region gets smaller by that area. Keep OFF for flight images.
option(ROCKETCHIP_FLASH_STALL_SCRATCH
    "Compile the flash stall scratch-page loop into the ELF (test build only)"
    OFF)
# Bench isolation build: radio and Starcom MAC pump fully off. TEST/BENCH
# ONLY. OFF adds no define, so normal images do not change. Never for flight.
option(ROCKETCHIP_RADIO_OFF
    "Bench build: radio and Starcom MAC pump disabled"
    OFF)
# WIP (R-39, SAFETY_CRITICAL_FILES_EVAL F1/A5): PIO backup deploy timer is
# unvetted evaluation code. Off by default and locked behind ROCKETCHIP_DEV_MODE
# so field images (ROCKETCHIP_DEV_MODE=OFF) never link or init it.
option(ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER
    "WIP: compile PIO backup deploy timers into DEV_MODE ELF (requires ROCKETCHIP_DEV_MODE=ON)"
    OFF)

# Starcom is core RC air (COP-P + nav/cmd/ACK SDUs). Always nested.
# Nested ctest stays in the library tree. Host adapters (UDP/file) are
# not required for the consumer link (MSVC CRT fopen is -Werror there).
set(STARCOM_BUILD_TESTS OFF CACHE BOOL "Nested Starcom: RC owns ctest" FORCE)
set(STARCOM_BUILD_HOST_ADAPTERS OFF CACHE BOOL "RC consumer does not need UDP/file" FORCE)

# Prox half-duplex machine: STARS-generated handlers (prox_gen, never hand-edited) plus the hand-written hooks and the
# seeded-dispatch glue (prox). See docs/tools/STARS_CODEGEN_APPROACH.md. The flight target lists the same files by hand
# below, as it does for every source (docs/BUILD_SYSTEM_AUDIT.md).
set(RC_PROX_C_SOURCES
    ${CMAKE_CURRENT_LIST_DIR}/src/starcom_adapt/prox_gen/Prox.c
    ${CMAKE_CURRENT_LIST_DIR}/src/starcom_adapt/prox_gen/prox_trace.c
    ${CMAKE_CURRENT_LIST_DIR}/src/starcom_adapt/prox/prox_run.c)
set(RC_PROX_CXX_SOURCES
    ${CMAKE_CURRENT_LIST_DIR}/src/starcom_adapt/prox/prox_comm.cpp
    ${CMAKE_CURRENT_LIST_DIR}/src/starcom_adapt/prox/prox_guards_impl.cpp
    ${CMAKE_CURRENT_LIST_DIR}/src/starcom_adapt/prox/prox_comm_change_impl.cpp
    ${CMAKE_CURRENT_LIST_DIR}/src/starcom_adapt/prox/prox_other_rows_impl.cpp)
set(RC_PROX_INCLUDE_DIRS
    ${CMAKE_CURRENT_LIST_DIR}/src/starcom_adapt/prox
    ${CMAKE_CURRENT_LIST_DIR}/src/starcom_adapt/prox/compat
    ${CMAKE_CURRENT_LIST_DIR}/src/starcom_adapt/prox_gen)

# RadioTransceiver HSM (Stage 2c): STARS-generated radio_gen/ (never hand-edited) + opaque radio_hsm/ C facade.
# Kept in a separate static library so radio_gen/StatechartSignals.h never collides with prox_gen/StatechartSignals.h.
set(RC_RADIO_HSM_C_SOURCES
    ${CMAKE_CURRENT_LIST_DIR}/src/active_objects/radio_gen/RadioTransceiver.c
    ${CMAKE_CURRENT_LIST_DIR}/src/active_objects/radio_hsm/radio_hsm_run.c)
set(RC_RADIO_HSM_INCLUDE_DIRS
    ${CMAKE_CURRENT_LIST_DIR}/src/active_objects/radio_hsm
    ${CMAKE_CURRENT_LIST_DIR}/src/active_objects/radio_gen
    ${CMAKE_CURRENT_LIST_DIR}/src/starcom_adapt/prox/compat)

if(BUILD_TESTS)
    # ========================================================================
    # Host Build: Pure C++ libraries + Google Test (no Pico SDK)
    # ========================================================================

    project(rocketchip_tests CXX C)

    set(CMAKE_CXX_STANDARD 20)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

    # Product + git identity -> generated/rocketchip/version.h (standards/VERSIONING.md)
    include(${CMAKE_CURRENT_LIST_DIR}/cmake/rc_version.cmake)

    add_subdirectory(starcom)
    message(STATUS "Starcom consumer: host linking Starcom::starcom")

    # Google Test (pinned v1.14.0)
    include(FetchContent)
    FetchContent_Declare(googletest
        URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.tar.gz
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    )
    # Prevent gtest from overriding our compiler/linker settings on Windows
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(googletest)

    # ------------------------------------------------------------------
    # Math library (no SDK dependencies)
    # ------------------------------------------------------------------
    add_library(rc_math STATIC
        src/math/vec3.cpp
        src/math/quat.cpp
    )
    target_include_directories(rc_math PUBLIC
        ${CMAKE_CURRENT_LIST_DIR}/include
        ${CMAKE_CURRENT_LIST_DIR}/src
    )

    # ------------------------------------------------------------------
    # Fusion library (no SDK dependencies)
    # ------------------------------------------------------------------
    add_library(rc_fusion STATIC
        src/fusion/eskf_core.cpp
        src/fusion/eskf_meas.cpp
        src/fusion/eskf_health.cpp
        src/fusion/eskf_codegen.cpp
        src/fusion/ud_factor.cpp
        src/fusion/wmm_tables.cpp
        src/fusion/mahony_ahrs.cpp
        src/fusion/innovation_monitor.cpp
        src/fusion/confidence_gate.cpp
    )
    target_link_libraries(rc_fusion PUBLIC rc_math)

    # ------------------------------------------------------------------
    # Logging library (no SDK dependencies)
    # IVP-49/50/51: Data model, timestamps, PCM frame format
    # IVP-52b: Ring buffer
    # IVP-52c: Log decimator
    # IVP-53a: CRC-32 + Flight log table
    # ------------------------------------------------------------------
    add_library(rc_logging STATIC
        src/logging/data_convert.cpp
        src/logging/pcm_frame.cpp
        src/logging/ring_buffer.cpp
        src/logging/flight_table.cpp
        src/logging/log_decimator.cpp
    )
    target_include_directories(rc_logging PUBLIC
        ${CMAKE_CURRENT_LIST_DIR}/include
        ${CMAKE_CURRENT_LIST_DIR}/src
    )

    # ------------------------------------------------------------------
    # rc_log library — bounded log channel replacing <stdio.h>
    # R-5 Unit B (2026-05-16). See:
    #   docs/decisions/STDIO_REPLACEMENT_PLAN.md (why)
    #   C:\Users\pow-w\.claude\plans\parsed-soaring-popcorn.md (how)
    #   docs/audits/STDIO_FORMAT_SPEC_INVENTORY_2026-05-15.md (spec list)
    # Council-approved 3-persona Approach A (2026-05-15): hand-rolled
    # printf-subset formatter dispatching to etl::to_string. ETL 20.47.1
    # vendored at EXTERNAL/etl-20.47.1/ — acceptance-criterion verified
    # (no vsnprintf/snprintf/<stdio.h> in format+to_string subtree).
    # ------------------------------------------------------------------
    add_library(rc_log STATIC
        src/log/rc_log.cpp
    )
    target_include_directories(rc_log PUBLIC
        ${CMAKE_CURRENT_LIST_DIR}/include
        ${CMAKE_CURRENT_LIST_DIR}/EXTERNAL/etl-20.47.1
    )
    target_compile_definitions(rc_log PUBLIC ROCKETCHIP_HOST_TEST)
    # Treat the vendored ETL as SYSTEM headers so its warnings (mostly
    # in third-party-style code paths) don't fail our pedantic gates.
    target_include_directories(rc_log SYSTEM PUBLIC
        ${CMAKE_CURRENT_LIST_DIR}/EXTERNAL/etl-20.47.1
    )

    # ------------------------------------------------------------------
    # Telemetry library (no SDK dependencies)
    # IVP-58 / Step 4.3: MAVLink USB encoder, Starcom adapt, cmd dispatch & coordinator
    # ------------------------------------------------------------------
    add_library(rc_telemetry STATIC
        src/telemetry/mavlink_encoder.cpp
        src/telemetry/mavlink_rx.cpp
        src/telemetry/starcom_log_printer.cpp
        src/telemetry/vehicle_cmd_dispatch.cpp
        src/station/gcs_mavlink.cpp
        src/station/cmd_latch.cpp
        src/station/station_cmd_coordinator.cpp
        src/starcom_adapt/rc_sdu_codecs.cpp
        src/starcom_adapt/bearer_timing.cpp
        src/starcom_adapt/phy_signal_bridge.cpp
        src/starcom_adapt/comm_catalog_map.cpp
        src/starcom_adapt/starcom_diag_events.cpp
        src/starcom_adapt/prox_link_session.cpp
        ${RC_PROX_C_SOURCES}
        ${RC_PROX_CXX_SOURCES}
    )
    target_include_directories(rc_telemetry PRIVATE ${RC_PROX_INCLUDE_DIRS})
    target_include_directories(rc_telemetry PUBLIC
        ${RC_VERSION_GENERATED_DIR}
        ${CMAKE_CURRENT_LIST_DIR}/include
        ${CMAKE_CURRENT_LIST_DIR}/src
        ${CMAKE_CURRENT_LIST_DIR}/src/logging
        ${CMAKE_CURRENT_LIST_DIR}/lib/mavlink
    )
    target_link_libraries(rc_telemetry PUBLIC Starcom::starcom qep rc_log)  # qep: the generated Prox machine runs on QP/C QEP

    # ------------------------------------------------------------------
    # QEP library (IVP-67, vendored QP/C 8.1.3 HSM dispatch engine)
    # Portable C99 — compiles on host and target.
    # ROCKETCHIP_HOST_TEST selects no-op critical sections for testing.
    # ------------------------------------------------------------------
    add_library(qep STATIC
        lib/qep/qep_hsm.c
        lib/qep/qp_app.c
        # IVP-75: QF Active Object framework + QV cooperative scheduler
        lib/qep/qf_act.c
        lib/qep/qf_actq.c
        lib/qep/qf_defer.c
        lib/qep/qf_dyn.c
        lib/qep/qf_mem.c
        lib/qep/qf_ps.c
        lib/qep/qf_qact.c
        lib/qep/qf_qeq.c
        lib/qep/qf_time.c
        lib/qep/qv.c
        lib/qep/bsp_qv.c
    )
    target_include_directories(qep PUBLIC
        ${CMAKE_CURRENT_LIST_DIR}/lib/qep
    )
    target_compile_definitions(qep PUBLIC ROCKETCHIP_HOST_TEST=1)

    add_library(rc_radio_hsm STATIC ${RC_RADIO_HSM_C_SOURCES})
    target_include_directories(rc_radio_hsm PRIVATE
        ${RC_RADIO_HSM_INCLUDE_DIRS}
        ${CMAKE_CURRENT_LIST_DIR}/include
        ${CMAKE_CURRENT_LIST_DIR}/src
    )
    if(NOT MSVC)
        target_compile_options(rc_radio_hsm PRIVATE
            -Wall -Wextra -Werror -Wno-unused-parameter -Wpedantic -Wshadow -Wfloat-equal)
    endif()
    target_link_libraries(rc_radio_hsm PRIVATE qep)

    # ------------------------------------------------------------------
    # Flight Director library (IVP-68, QEP-based HSM + flight state)
    # Pure C++ — no Pico SDK. Links QEP for host-side HSM dispatch tests.
    #
    # NOT DUPLICATION — the same flight_director sources also appear in
    # the target build's add_executable(rocketchip ...) source list below
    # (around line 420 onward). Host and target builds are in different
    # if(BUILD_TESTS) branches and compile these files in different
    # contexts: host defines ROCKETCHIP_HOST_TEST=1 and links pure C++
    # only; target compiles against the full Pico SDK. DO NOT collapse
    # into a shared source-list variable without preserving that split.
    # See docs/BUILD_SYSTEM_AUDIT.md "Host/target CMake split" entry.
    # ------------------------------------------------------------------
    add_library(rc_flight_director STATIC
        src/flight_director/flight_director.cpp
        src/flight_director/go_nogo_checks.cpp
        src/flight_director/command_handler.cpp
        src/flight_director/guard_functions.cpp
        src/flight_director/guard_evaluator.cpp
        src/flight_director/guard_combinator.cpp
        src/flight_director/action_executor.cpp
        src/safety/inject_arm_gate.cpp           # R-25-exec: runtime gate (host-test build uses ROCKETCHIP_HOST_TEST shim)
        src/safety/crash_record.cpp        # Sentinel + crash record; HOST_TEST stubs AIRCR capture
    )
    target_include_directories(rc_flight_director PUBLIC
        ${CMAKE_CURRENT_LIST_DIR}/include
        ${CMAKE_CURRENT_LIST_DIR}/src
        ${CMAKE_CURRENT_LIST_DIR}/src/flight_director
        ${CMAKE_CURRENT_LIST_DIR}/lib/qep
    )
    target_link_libraries(rc_flight_director PUBLIC qep rc_log)
    target_compile_definitions(rc_flight_director PUBLIC ROCKETCHIP_HOST_TEST=1)

    # ------------------------------------------------------------------
    # Tests
    # ------------------------------------------------------------------
    enable_testing()
    add_subdirectory(test)

else()
    # ========================================================================
    # Target Build: Pico SDK for RP2350 (existing build — unchanged)
    # ========================================================================

    # Pico VS Code Extension Integration (handles toolchain and picotool)
    if(WIN32)
        set(USERHOME $ENV{USERPROFILE})
    else()
        set(USERHOME $ENV{HOME})
    endif()
    set(sdkVersion 2.2.0)
    set(toolchainVersion 14_2_Rel1)
    set(picotoolVersion 2.2.0-a4)
    set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
    if (EXISTS ${picoVscode})
        include(${picoVscode})
    endif()

    # Board and Platform Configuration (MUST be before pico_sdk_import)
    # Default PICO_BOARD depends on job role:
    #   - Station role (ROCKETCHIP_JOB_STATION=1) → Fruit Jam
    #   - Vehicle role (default)                  → Feather RP2350
    # Users can still override explicitly with -DPICO_BOARD=...
    # Rationale: prevents Frankenstein builds where station role runs with
    # Feather pin config. See AGENT_WHITEBOARD 2026-04-22, LL Entry 36.
    if(ROCKETCHIP_JOB_STATION AND NOT DEFINED PICO_BOARD AND NOT DEFINED ENV{PICO_BOARD})
        set(PICO_BOARD "adafruit_fruit_jam" CACHE STRING "Board type")
        message(STATUS "ROCKETCHIP_JOB_STATION=1 detected, defaulting PICO_BOARD=adafruit_fruit_jam")
    else()
        set(PICO_BOARD "adafruit_feather_rp2350" CACHE STRING "Board type")
    endif()
    # Tiny 2350 (PIM721) is opt-in only: -DPICO_BOARD=pimoroni_tiny2350
    # (or the vehicle-tiny preset). Default vehicle board stays Feather.
    # set(... CACHE) does not overwrite a -D or existing cache value.

    # Pull in SDK (must be before project())
    include(pico_sdk_import.cmake)

    # Project definition
    project(rocketchip C CXX ASM)

    set(CMAKE_C_STANDARD 11)
    set(CMAKE_CXX_STANDARD 20)
    set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

    # Initialize the SDK
    pico_sdk_init()

    # Product + git identity -> generated/rocketchip/version.h (standards/VERSIONING.md)
    include(${CMAKE_CURRENT_LIST_DIR}/cmake/rc_version.cmake)

    add_subdirectory(starcom)
    message(STATUS "Starcom nested for Pico (Starcom::starcom)")

    # ============================================================================
    # Build Configuration
    # ============================================================================

    # Force Debug build for development (enables DBG_* macros)
    # Pico SDK defaults to Release, but we want debug output during development
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)

    # Add DEBUG define for debug builds
    if(CMAKE_BUILD_TYPE MATCHES Debug)
        add_compile_definitions(DEBUG=1)
    endif()

    # IVP-29: SDK-level stack limit registers (belt-and-suspenders with MPU guard)
    add_compile_definitions(PICO_USE_STACK_GUARDS=1)

    # Increase USB CDC TX buffer from 64 to 1024 bytes.
    # Default 64B overflows with MAVLink telemetry (~150B per 10Hz tick).
    add_compile_definitions(CFG_TUD_CDC_TX_BUFSIZE=1024)
    add_compile_definitions(CFG_TUD_CDC_RX_BUFSIZE=256)

    # Reduce stdio USB stdout timeout from 500ms to 10ms.
    # Default 500ms blocks the QF scheduler when QGC pauses reading,
    # causing missed heartbeats and QGC "Communication Lost" after ~10s.
    add_compile_definitions(PICO_STDIO_USB_STDOUT_TIMEOUT_US=10000)

    # Core 0 stack: 4KB (SDK default is 2KB = 0x800, insufficient for ESKF call chain).
    # SCRATCH_Y is 4KB total with 0 bytes of .scratch_y data — full 4KB available.
    add_compile_definitions(PICO_STACK_SIZE=0x1000)

    # ============================================================
    # RP2350-ONLY — silicon erratum E2 workaround (SDK 2.2.0 issue).
    # ============================================================
    # Do NOT apply on RP2040 or other non-RP2350 chips — the
    # PICO_SW_SPIN_LOCKS_NO_EXTEXCLALL flag affects per-core
    # M33_ACTLR setup during runtime_init, which is specific to
    # Cortex-M33 / RP2350. On RP2040 (Cortex-M0+) the flag has no
    # effect but is meaningless.
    #
    # RP2350-E2 (datasheet Appendix E, p.1373): SIO spinlock mirror
    # writes. SDK 2.2.0 uses SW spinlocks by default on RP2350 which
    # avoids the primary path. This additional flag closes a secondary
    # boot-deadlock path in the SW-spinlock impl where the SDK's
    # default `M33_ACTLR.EXTEXCLALL` setup interacts with LDAEXB/STREXB
    # in a way that deadlocks Core 0 in `spin_lock_blocking` before
    # main() (symptom: PC=0xeffffffe, LR=0xffffffe9, USB CDC never
    # enumerates, Core 1 stuck at bootrom 0x000000da). Workaround
    # disables EXTEXCLALL in sync_spin_lock.c:28-42.
    #
    # Affects steppings A2/A3/A4 on both RP2350A (Feather HSTX) and
    # RP2350B (Fruit Jam). Reporter-confirmed per pico-sdk #2495, #2706.
    # Known in-tree gaps R-1 (warm reboot from `picotool -f`) and R-2
    # (SWD halt during spinlock wait) are tracked in the Incident log
    # of standards/RP2350_ERRATA.md — not addressed by this flag.
    #
    # Full erratum tracking: standards/RP2350_ERRATA.md (E2 row).
    # Any new RP2350-specific compile definition added here MUST be
    # cross-referenced against that document — if it's not in the
    # matrix, verify it has no errata implications and add a row if
    # it does.
    if(PICO_PLATFORM STREQUAL "rp2350" OR PICO_PLATFORM STREQUAL "rp2350-arm-s"
       OR PICO_PLATFORM STREQUAL "rp2350-riscv")
        add_compile_definitions(PICO_SW_SPIN_LOCKS_NO_EXTEXCLALL=1)
        message(STATUS "RP2350-E2 workaround enabled: PICO_SW_SPIN_LOCKS_NO_EXTEXCLALL=1")
    endif()

    # Compiler warnings — applied globally (includes SDK sources)
    add_compile_options(
        -Wall
        -Wextra
        -Werror
        -Wno-unused-parameter
    )
    # -Wpedantic applied only to our source files (SDK triggers
    # -Wpedantic violations we can't fix, e.g. void* to fn-ptr casts)
    # Added via set_source_files_properties below.

    # ============================================================================
    # External Libraries
    # ============================================================================

    # lwGPS - NMEA parser
    set(LWGPS_DIR ${CMAKE_CURRENT_LIST_DIR}/lib/lwgps/lwgps/src)

    # ============================================================================
    # Main Executable
    # ============================================================================

    add_executable(rocketchip
        # -------------------------------------------------------------------------
        # Stage 1: Foundation (IVP-01 through IVP-08)
        # -------------------------------------------------------------------------
        src/main.cpp
        src/shared_state.cpp
        src/core1/sensor_core1.cpp
        src/drivers/ws2812_status.cpp
        src/drivers/status_led.cpp
        src/drivers/i2c_master.cpp

        # -------------------------------------------------------------------------
        # Stage 2: Single-Core Sensors (IVP-09 through IVP-18)
        # Re-enable one at a time with verification at each IVP gate
        # -------------------------------------------------------------------------
        # IVP-09: IMU driver
        src/drivers/icm20948.cpp

        src/drivers/baro_dps310.cpp

        # IVP-31: GPS (requires lwGPS library)
        ${LWGPS_DIR}/lwgps/lwgps.c
        src/drivers/gps_pa1010d.cpp
        src/drivers/gps_uart.cpp

        # Stage 16C IVP-142a: MCU die-temperature sensor
        src/drivers/mcu_temp.cpp

        # IVP-14: Calibration system
        src/calibration/calibration_data.cpp
        src/calibration/cal_apply.cpp
        src/calibration/cal_storage.cpp
        src/calibration/cal_solvers_imu_baro.cpp
        src/calibration/cal_solver_mag.cpp
        src/calibration/calibration_storage.cpp
        src/calibration/cal_hooks.cpp
        src/calibration/lm_solver.cpp     # R-6c (2026-05-07 audit): extracted from calibration_manager.cpp

        # Stage T IVP-T5.5: radio config persistence
        src/logging/radio_config_storage.cpp

        # IVP-18: RC_OS CLI
        src/cli/rc_os.cpp
        src/cli/cli_actions.cpp
        src/cli/rc_os_dashboard.cpp
        src/cli/rc_os_commands.cpp
        src/cli/cli_hw_status.cpp
        src/cli/cli_sensor_eskf.cpp
        src/cli/cli_flight_log.cpp
        src/cli/cli_radio_gps.cpp
        src/cli/cal_ui_wizard.cpp
        src/cli/rc_os_debug.cpp                 # R-25-exec step 2: migrated from src/dev/dev_cli.cpp; test-mode-gated

        # R-25-exec step 8 (2026-05-13, council Approach A): the parallel
        # dev/bench tier was retired. Migrated modules now live in the
        # single flight binary:
        #   src/safety/fault_inject.cpp        (step 3, test-mode-gated)
        #   src/diag/diag_stats.cpp            (step 4, always-on reads)
        #   src/safety/station_fault_inject.cpp (step 6, test-mode-gated)
        # DELETED in steps 5 + 6 (council amendment #4, replay went host-side):
        #   src/dev/replay_inject.{cpp,h}
        #   src/dev/station_replay.{cpp,h}
        src/diag/diag_stats.cpp
        src/diag/diag_radio_precondition.cpp  # [Radio] T=0 lines (host-tested)
        src/diag/radio_rate_counters.cpp  # R-32 R0: increment-only rate counters
        src/diag/link_baseline.cpp        # baseline LINK line (CLI t)
        src/diag/flash_stall_stats.cpp    # FSK item 2: flash stall histogram (host-tested)
        src/diag/tick_skip.cpp            # QF tick skip after a stall (host-tested)
        src/diag/rx_quality_stats.cpp     # CRC-fail vs good packet RSSI/SNR (host-tested)
        src/diag/qf_tick.cpp              # 100 Hz QF tick alarm (bsp_qv.c QF_onStartup)

        # -------------------------------------------------------------------------
        # Stage 5: Sensor Fusion Math (IVP-39+)
        # Pure C++ — no SDK dependencies. Compiles on host and target.
        # -------------------------------------------------------------------------
        # IVP-39: Vec3 + Quaternion
        src/math/vec3.cpp
        src/math/quat.cpp

        # IVP-42a: ESKF core propagation
        src/fusion/eskf_core.cpp
        src/fusion/eskf_meas.cpp
        src/fusion/eskf_health.cpp
        src/fusion/eskf_codegen.cpp
        src/fusion/eskf_runner.cpp

        # IVP-44: WMM declination lookup table
        src/fusion/wmm_tables.cpp

        # IVP-45: Mahony AHRS cross-check
        src/fusion/mahony_ahrs.cpp

        # UD factorization (Bierman measurement update path)
        src/fusion/ud_factor.cpp

        # IVP-83: Innovation monitor + IVP-84: Confidence gate
        src/fusion/innovation_monitor.cpp
        src/fusion/confidence_gate.cpp

        # IVP-88: PIO heartbeat watchdog (IVP-89 backup timer is WIP opt-in below)
        src/safety/pio_watchdog.cpp
        src/safety/rf_tx_kill.cpp
        src/drivers/sx1276_pio_dma.cpp
        src/safety/pyro_edge_logger.cpp
        src/safety/fault_protection.cpp  # OPT-IVP-01: shared MPU + fault handlers
        src/safety/crash_record.cpp      # R-3 audit 2026-05-07: capture-state-then-reset + flight-in-progress sentinel
        src/safety/anomalous_boot.cpp    # Fault-recovery 2026-05-14: confidence gate at boot
        src/safety/inject_arm_gate.cpp         # R-25-exec: runtime gate for test/fault-injection affordances (Approach A 2026-05-13)
        src/safety/fault_inject.cpp      # R-25-exec step 3: migrated from src/dev/, gated by test_mode
        src/safety/station_fault_inject.cpp  # R-25-exec step 6: migrated from src/dev/, gated by test_mode (no-op on vehicle role)

        # Phase 6: Health Monitor (called from AO_FlightDirector at 10Hz)
        src/safety/health_monitor.cpp

        # -------------------------------------------------------------------------
        # Stage 6: Data Logging (IVP-49/50/51, IVP-52a/b/c, IVP-53a/b)
        # -------------------------------------------------------------------------
        src/logging/data_convert.cpp
        src/logging/pcm_frame.cpp
        src/logging/ring_buffer.cpp
        src/logging/flight_table.cpp
        src/logging/log_decimator.cpp
        src/logging/flash_flush.cpp
        src/logging/flash_job_plan.cpp
        src/logging/flight_download.cpp   # 'd' download job, one USB step each tick
        src/logging/psram_init.cpp
        src/logging/flash_gate.cpp        # FSK item 2: flash_safe_execute timing + poll gaps
        src/logging/flash_scratch.cpp     # FSK item 2: scratch loop (empty unless option ON)

        # -------------------------------------------------------------------------
        # Stage 7: Radio & Telemetry (IVP-57, IVP-58, IVP-59)
        # -------------------------------------------------------------------------
        src/drivers/spi_bus.cpp
        src/drivers/sx1276_core.cpp
        src/drivers/sx1276_lora.cpp
        src/drivers/sx1276_fsk.cpp
        src/telemetry/mavlink_encoder.cpp
        src/telemetry/mavlink_rx.cpp
        src/telemetry/starcom_log_printer.cpp
        src/telemetry/vehicle_cmd_dispatch.cpp
        src/station/gcs_mavlink.cpp
        src/station/cmd_latch.cpp
        src/station/station_cmd_coordinator.cpp
        src/station/usb_gcs_bridge.cpp
        src/starcom_adapt/rc_sdu_codecs.cpp
        src/starcom_adapt/bearer_timing.cpp
        src/starcom_adapt/phy_signal_bridge.cpp
        src/starcom_adapt/comm_catalog_map.cpp
        src/starcom_adapt/starcom_diag_events.cpp
        src/starcom_adapt/prox_link_session.cpp
        # Prox half-duplex machine (STARS-generated prox_gen/, hand-written prox/ hooks)
        src/starcom_adapt/prox_gen/Prox.c
        src/starcom_adapt/prox_gen/prox_trace.c
        src/starcom_adapt/prox/prox_run.c
        src/starcom_adapt/prox/prox_comm.cpp
        src/starcom_adapt/prox/prox_guards_impl.cpp
        src/starcom_adapt/prox/prox_comm_change_impl.cpp
        src/starcom_adapt/prox/prox_other_rows_impl.cpp

        # -------------------------------------------------------------------------
        # Stage 8: Flight Director (IVP-66+)
        # -------------------------------------------------------------------------

        # IVP-67: QEP hierarchical state machine dispatch (vendored QP/C 8.1.3)
        lib/qep/qep_hsm.c
        lib/qep/qp_app.c
        # IVP-75: QF Active Object framework + QV cooperative scheduler
        lib/qep/qf_act.c
        lib/qep/qf_actq.c
        lib/qep/qf_defer.c
        lib/qep/qf_dyn.c
        lib/qep/qf_mem.c
        lib/qep/qf_ps.c
        lib/qep/qf_qact.c
        lib/qep/qf_qeq.c
        lib/qep/qf_time.c
        lib/qep/qv.c
        lib/qep/bsp_qv.c

        # IVP-68: Flight Director HSM + phase tracking
        src/flight_director/flight_director.cpp

        # IVP-69: Go/No-Go checks + command handler
        src/flight_director/go_nogo_checks.cpp
        src/flight_director/command_handler.cpp

        # IVP-70: Guard functions + evaluator
        src/flight_director/guard_functions.cpp
        src/flight_director/guard_evaluator.cpp

        # IVP-71: Guard combinator + safety lockouts
        src/flight_director/guard_combinator.cpp

        # IVP-72: Action executor
        src/flight_director/action_executor.cpp

        # -------------------------------------------------------------------------
        # Stage 9: Active Object Architecture (IVP-76+)
        # -------------------------------------------------------------------------
        src/active_objects/ao_led_engine.cpp
        src/active_objects/ao_flight_director.cpp
        src/active_objects/ao_health_monitor.cpp
        src/active_objects/ao_rf_manager.cpp
        src/active_objects/ao_notify.cpp
        src/notify/notify_backend_led.cpp
        src/notify/notify_backend_audio.cpp
        src/active_objects/ao_logger.cpp
        src/active_objects/ao_telemetry.cpp
        src/active_objects/ao_radio.cpp
        src/active_objects/ao_radio_fsk.cpp
        src/active_objects/ao_rcos.cpp  # target-only; not in host CMake (WN-290)

        # -------------------------------------------------------------------------
        # Stage 16C: Station Runtime Decoupling (IVP-140+)
        # -------------------------------------------------------------------------
        src/station/station_idle_tick.cpp

        # -------------------------------------------------------------------------
        # R-5 Unit B (2026-05-16): bounded log channel replacing <stdio.h>
        # See docs/decisions/STDIO_REPLACEMENT_PLAN.md + parsed-soaring-popcorn.md
        # -------------------------------------------------------------------------
        src/log/rc_log.cpp
    )

    # -Wpedantic applied per-source-file to our code only. Pico SDK .c
    # sources (hardware_irq, TinyUSB) get pulled in as INTERFACE sources
    # of the linked SDK libraries and compile under the rocketchip target
    # options — target-level -Wpedantic would incorrectly pedantic-check
    # those too. Per-file scoping via set_source_files_properties is the
    # only pattern that works here.
    #
    # Vendor headers our files pull in directly (mavlink, qep,
    # lwgps) are classified as SYSTEM below — GCC suppresses pedantic in
    # system headers, so including them in pedantic-checked files is fine.
    #
    # ANY new .cpp added under src/ MUST be added to this list. The
    # audit in docs/BUILD_SYSTEM_AUDIT.md catches drift.
    set(ROCKETCHIP_SOURCES
        src/main.cpp
        src/shared_state.cpp
        src/core1/sensor_core1.cpp
        src/drivers/ws2812_status.cpp
        src/drivers/status_led.cpp
        src/drivers/i2c_master.cpp
        src/drivers/icm20948.cpp
        src/drivers/baro_dps310.cpp
        src/drivers/gps_pa1010d.cpp
        src/drivers/gps_uart.cpp
        src/drivers/mcu_temp.cpp
        src/drivers/spi_bus.cpp
        src/drivers/sx1276_core.cpp
        src/drivers/sx1276_lora.cpp
        src/drivers/sx1276_fsk.cpp
        src/calibration/calibration_data.cpp
        src/calibration/cal_apply.cpp
        src/calibration/cal_storage.cpp
        src/calibration/cal_solvers_imu_baro.cpp
        src/calibration/cal_solver_mag.cpp
        src/calibration/calibration_storage.cpp
        src/calibration/cal_hooks.cpp
        src/calibration/lm_solver.cpp     # R-6c (2026-05-07 audit): extracted from calibration_manager.cpp
        src/logging/radio_config_storage.cpp
        src/logging/data_convert.cpp
        src/logging/pcm_frame.cpp
        src/logging/ring_buffer.cpp
        src/logging/flight_table.cpp
        src/logging/log_decimator.cpp
        src/logging/flash_flush.cpp
        src/logging/flash_job_plan.cpp
        src/logging/flight_download.cpp   # 'd' download job, one USB step each tick
        src/logging/psram_init.cpp
        src/logging/flash_gate.cpp                  # FSK item 2
        src/logging/flash_scratch.cpp               # FSK item 2 (test build only)
        src/cli/rc_os.cpp
        src/cli/cli_actions.cpp
        src/cli/rc_os_dashboard.cpp
        src/cli/rc_os_commands.cpp
        src/cli/cli_hw_status.cpp
        src/cli/cli_sensor_eskf.cpp
        src/cli/cli_flight_log.cpp
        src/cli/cli_radio_gps.cpp
        src/cli/cal_ui_wizard.cpp
        src/cli/rc_os_debug.cpp                 # R-25-exec step 2: migrated from src/dev/dev_cli.cpp; test-mode-gated
        src/active_objects/ao_rcos.cpp          # target-only; not in host rc_flight_director (WN-290)
        src/active_objects/ao_flight_director.cpp
        src/active_objects/ao_health_monitor.cpp
        src/active_objects/ao_led_engine.cpp        # F-2026-05-13-004: pedantic-gate restoration (Tier 2.4 P2)
        src/active_objects/ao_logger.cpp
        src/active_objects/ao_notify.cpp            # F-2026-05-13-004: pedantic-gate restoration (Tier 2.4 P2)
        src/active_objects/ao_radio.cpp
        src/active_objects/ao_radio_fsk.cpp
        src/active_objects/ao_rf_manager.cpp
        src/active_objects/ao_telemetry.cpp
        src/diag/diag_stats.cpp                     # R-25-exec step 4
        src/diag/diag_radio_precondition.cpp        # [Radio] T=0 lines (host-tested)
        src/diag/radio_rate_counters.cpp            # R-32 R0: increment-only rate counters
        src/diag/link_baseline.cpp                  # baseline LINK line (CLI t)
        src/diag/flash_stall_stats.cpp              # FSK item 2: flash stall histogram
        src/diag/tick_skip.cpp                      # QF tick skip after a stall
        src/diag/rx_quality_stats.cpp               # CRC-fail vs good packet RSSI/SNR
        src/diag/qf_tick.cpp                        # 100 Hz QF tick alarm
        src/math/vec3.cpp
        src/math/quat.cpp
        src/fusion/eskf_core.cpp
        src/fusion/eskf_meas.cpp
        src/fusion/eskf_health.cpp
        src/fusion/eskf_codegen.cpp
        src/fusion/eskf_runner.cpp
        src/fusion/wmm_tables.cpp
        src/fusion/mahony_ahrs.cpp
        src/fusion/ud_factor.cpp
        src/fusion/confidence_gate.cpp
        src/fusion/innovation_monitor.cpp
        src/notify/notify_backend_led.cpp
        src/notify/notify_backend_audio.cpp
        src/safety/pio_watchdog.cpp
        src/safety/rf_tx_kill.cpp
        src/drivers/sx1276_pio_dma.cpp
        src/safety/pyro_edge_logger.cpp
        src/safety/fault_protection.cpp  # OPT-IVP-01: shared MPU + fault handlers
        src/safety/crash_record.cpp      # R-3 audit 2026-05-07: capture-state-then-reset + flight-in-progress sentinel
        src/safety/anomalous_boot.cpp    # Fault-recovery 2026-05-14: confidence gate at boot
        src/safety/inject_arm_gate.cpp         # R-25-exec: runtime gate for test/fault-injection affordances (Approach A 2026-05-13)
        src/safety/fault_inject.cpp      # R-25-exec step 3: migrated from src/dev/, gated by test_mode
        src/safety/station_fault_inject.cpp  # R-25-exec step 6: migrated from src/dev/, gated by test_mode
        src/safety/health_monitor.cpp
        src/telemetry/mavlink_encoder.cpp
        src/telemetry/mavlink_rx.cpp
        src/telemetry/starcom_log_printer.cpp
        src/telemetry/vehicle_cmd_dispatch.cpp
        src/station/gcs_mavlink.cpp
        src/station/cmd_latch.cpp
        src/station/station_cmd_coordinator.cpp
        src/station/usb_gcs_bridge.cpp
        src/starcom_adapt/rc_sdu_codecs.cpp
        src/starcom_adapt/bearer_timing.cpp
        src/starcom_adapt/phy_signal_bridge.cpp
        src/starcom_adapt/comm_catalog_map.cpp
        src/starcom_adapt/starcom_diag_events.cpp
        src/starcom_adapt/prox_link_session.cpp
        src/starcom_adapt/prox/prox_comm.cpp
        src/starcom_adapt/prox/prox_guards_impl.cpp
        src/starcom_adapt/prox/prox_comm_change_impl.cpp
        src/starcom_adapt/prox/prox_other_rows_impl.cpp
        src/flight_director/flight_director.cpp
        src/flight_director/go_nogo_checks.cpp
        src/flight_director/command_handler.cpp
        src/flight_director/guard_functions.cpp
        src/flight_director/guard_evaluator.cpp
        src/flight_director/guard_combinator.cpp
        src/flight_director/action_executor.cpp
        src/station/station_idle_tick.cpp
        src/log/rc_log.cpp                      # R-5 Unit B (2026-05-16): bounded log channel replacing stdio
    )
    # Dev-only DIO jumper / FIFO debug (j/n). Omitted from field images so
    # the object and symbols are not in the ELF. Appended before the
    # pedantic set_source_files_properties so a dev build still gates it.
    if(ROCKETCHIP_DEV_MODE)
        target_sources(rocketchip PRIVATE
            src/diag/station_dio_bench.cpp
            src/diag/fsk_fec_bench.cpp
        )
        list(APPEND ROCKETCHIP_SOURCES
            src/diag/station_dio_bench.cpp
            src/diag/fsk_fec_bench.cpp
        )
    endif()
    if(ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER AND NOT ROCKETCHIP_DEV_MODE)
        message(FATAL_ERROR
            "ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER is WIP and requires ROCKETCHIP_DEV_MODE=ON")
    endif()
    if(ROCKETCHIP_DEV_MODE AND ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER)
        target_sources(rocketchip PRIVATE src/safety/pio_backup_timer.cpp)
        list(APPEND ROCKETCHIP_SOURCES src/safety/pio_backup_timer.cpp)
    endif()
    # L2-P5 (2026-06-24): -Wshadow / -Wfloat-equal finalized as hard errors (via the
    # global -Werror) after remediation cleared all sites — was warning-only (-Wno-error)
    # during the measurement phase. See docs/plans/L2P5_WALK_PLAN.md Phase B.
    # L2-P5 (2026-06-25): +-Wnon-virtual-dtor — C.35 / CERT OOP52 regression guard (a
    # polymorphic base with a non-virtual destructor → delete-through-base UB). 0 current
    # violations: authored code has no virtual functions (QP/C, not OO), and vendored C++
    # headers are -isystem (suppressed). The actual delete-site UB is already caught by
    # -Wall's -Wdelete-non-virtual-dtor; this adds the proactive definition-time guard so a
    # future polymorphic class can't ship without a virtual dtor. Authored C++ only.
    set_source_files_properties(${ROCKETCHIP_SOURCES} PROPERTIES COMPILE_OPTIONS "-Wpedantic;-Wshadow;-Wfloat-equal;-Wnon-virtual-dtor")
    # 3.1 (2026-11-29): the authored C sources of the Prox machine (STARS-generated
    # prox_gen/ and hand-written prox/prox_run.c) were never in ROCKETCHIP_SOURCES, so
    # they compiled without -Wpedantic/-Wshadow/-Wfloat-equal (Entry 43 gate hole).
    # -Wnon-virtual-dtor is C++-only (GCC rejects it for C), so C files carry the rest.
    set_source_files_properties(
        src/starcom_adapt/prox_gen/Prox.c
        src/starcom_adapt/prox_gen/prox_trace.c
        src/starcom_adapt/prox/prox_run.c
        PROPERTIES COMPILE_OPTIONS "-Wpedantic;-Wshadow;-Wfloat-equal")

    # IVP-42d / IVP-47: Per-file -O2 for ESKF propagation and codegen.
    # eskf_{core,meas,health}.cpp: -O2 for stack optimization (LL Entry 1 / council R-4).
    # eskf_codegen.cpp: -O2 critical for codegen performance (199 CSE intermediates).
    # COMPILE_OPTIONS *replaces* the property set at :598 (it does not append), so
    # these lines MUST re-carry -Wshadow/-Wfloat-equal/-Wnon-virtual-dtor or these
    # flight-critical fusion files silently fall out of the warning gate. (Caught 2026-06-24
    # by the L2-P5 positive-control sweep — ungated since this -O2 override was added.)
    set_source_files_properties(
        src/fusion/eskf_core.cpp
        src/fusion/eskf_meas.cpp
        src/fusion/eskf_health.cpp
        PROPERTIES COMPILE_OPTIONS "-O2;-Wpedantic;-Wshadow;-Wfloat-equal;-Wnon-virtual-dtor")
    set_source_files_properties(src/fusion/eskf_codegen.cpp PROPERTIES COMPILE_OPTIONS "-O2;-Wpedantic;-Wshadow;-Wfloat-equal;-Wnon-virtual-dtor")

    # Include directories — split into our code (-I, pedantic-checked) and
    # vendored third-party code (-isystem, pedantic-suppressed).
    target_include_directories(rocketchip PRIVATE
        ${RC_VERSION_GENERATED_DIR}
        ${CMAKE_CURRENT_LIST_DIR}/include
        ${CMAKE_CURRENT_LIST_DIR}/src
        ${CMAKE_CURRENT_LIST_DIR}/src/drivers
        ${CMAKE_CURRENT_LIST_DIR}
        ${CMAKE_CURRENT_LIST_DIR}/src/calibration    # IVP-14
        ${CMAKE_CURRENT_LIST_DIR}/src/core1           # Stage 13: Core 1 sensor loop
        ${CMAKE_CURRENT_LIST_DIR}/src/cli            # IVP-18
        ${CMAKE_CURRENT_LIST_DIR}/src/logging          # IVP-49
        ${CMAKE_CURRENT_LIST_DIR}/src/telemetry        # IVP-58
        ${CMAKE_CURRENT_LIST_DIR}/src/flight_director  # IVP-68
        ${CMAKE_CURRENT_LIST_DIR}/src/active_objects   # IVP-76
        ${CMAKE_CURRENT_LIST_DIR}/src/starcom_adapt/prox        # Prox hooks (ProxImpl.h)
        ${CMAKE_CURRENT_LIST_DIR}/src/starcom_adapt/prox/compat # QP 4.x names for the generated code
        ${CMAKE_CURRENT_LIST_DIR}/src/starcom_adapt/prox_gen    # STARS output
    )
    # Vendored third-party — SYSTEM suppresses -Wpedantic from their headers.
    target_include_directories(rocketchip SYSTEM PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}/lib/mavlink          # IVP-61 — third-party telemetry lib
        ${CMAKE_CURRENT_LIST_DIR}/lib/qep              # IVP-67 — vendored QP/C 8.1.3
        ${LWGPS_DIR}/include                           # IVP-31 — lwgps NMEA parser
        ${CMAKE_CURRENT_LIST_DIR}/EXTERNAL/etl-20.47.1 # R-5 Unit B: ETL for rc_log formatter
    )

    # Generate WS2812 PIO header from SDK's pio file
    pico_generate_pio_header(rocketchip
        ${PICO_SDK_PATH}/src/rp2_common/pico_status_led/ws2812.pio
    )

    # IVP-88: PIO heartbeat watchdog
    pico_generate_pio_header(rocketchip
        ${CMAKE_CURRENT_LIST_DIR}/pio/heartbeat_watchdog.pio
    )

    # K1.1 (Stage 0.5A): Autonomous RF TX kill watchdog on PIO2 SM3
    pico_generate_pio_header(rocketchip
        ${CMAKE_CURRENT_LIST_DIR}/pio/rf_tx_kill.pio
    )

    # Stage 2a: Production SX1276 Continuous FSK Bitstream PIO1 TX/RX
    pico_generate_pio_header(rocketchip
        ${CMAKE_CURRENT_LIST_DIR}/pio/sx1276_fsk_bitstream.pio
    )

    # IVP-89: PIO backup deployment timer (WIP opt-in, DEV_MODE only)
    if(ROCKETCHIP_DEV_MODE AND ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER)
        pico_generate_pio_header(rocketchip
            ${CMAKE_CURRENT_LIST_DIR}/pio/backup_timer.pio
        )
    endif()

    # RadioTransceiver HSM (Stage 2c): dedicated static target isolates radio_gen/StatechartSignals.h
    # from rocketchip's prox_gen/StatechartSignals.h while carrying full C warning gates.
    add_library(rc_radio_hsm STATIC ${RC_RADIO_HSM_C_SOURCES})
    target_include_directories(rc_radio_hsm PRIVATE
        ${RC_RADIO_HSM_INCLUDE_DIRS}
        ${CMAKE_CURRENT_LIST_DIR}/include
        ${CMAKE_CURRENT_LIST_DIR}/src
    )
    target_include_directories(rc_radio_hsm SYSTEM PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}/lib/qep
    )
    set_source_files_properties(
        ${RC_RADIO_HSM_C_SOURCES}
        PROPERTIES COMPILE_OPTIONS "-Wpedantic;-Wshadow;-Wfloat-equal"
    )
    target_link_libraries(rc_radio_hsm PRIVATE
        pico_stdlib
    )

    # Link libraries
    target_link_libraries(rocketchip
        rc_radio_hsm
        pico_stdlib
        hardware_gpio
        hardware_pio         # For NeoPixel/WS2812 & SX1276 FSK PIO1
        hardware_dma         # For SX1276 FSK PIO1 TX/RX DMA rings
        hardware_irq         # For PIO1 word-boundary timestamp ISR
        hardware_pwm         # For discrete RGB status LED
        hardware_clocks      # For clock_get_hz()
        hardware_i2c         # For I2C/QWIIC sensors
        hardware_uart        # For UART GPS (IVP-46)
        # IVP-14: Calibration storage
        hardware_flash       # For flash_range_erase/program
        pico_flash           # For flash_safe_execute
        # IVP-19: Dual-core support
        pico_multicore       # For multicore_launch_core1, inter-core primitives
        # IVP-29: MPU stack guard (exception handling)
        hardware_exception
        # IVP-30: Hardware watchdog
        hardware_watchdog
        # IVP-35: Mag calibration (Fisher-Yates shuffle with hardware TRNG)
        pico_rand
        # IVP-57: SPI bus for LoRa radio
        hardware_spi
        # IVP-53b: XIP cache clean for PSRAM flush (council req. #1)
        hardware_xip_cache
        # Stage 16C IVP-142a: MCU die-temperature sensor on ADC ch 4
        hardware_adc
    )

    # Pico SDK + vendored-in-SDK library INTERFACE_INCLUDE_DIRECTORIES get
    # marked SYSTEM so downstream consumers (rocketchip) see them as
    # -isystem. GCC suppresses -Wpedantic in SYSTEM headers, so vendor code
    # (TinyUSB packed descriptors with flexible array members) doesn't
    # surface as errors when our pedantic-checked sources include them.
    # Requires CMake >= 3.25 (enforced at cmake_minimum_required).
    # See docs/BUILD_SYSTEM_AUDIT.md for the pattern.
    #
    # Hit list was discovered empirically — the most common SDK lib API
    # faces (pico_stdlib, hardware_*) plus the deep vendor targets that
    # supply tinyusb's includes via INTERFACE chains that bypass SDK-
    # public lib properties. `tinyusb_common_base` is inside the SDK's
    # vendored lib/tinyusb tree; `tinyusb_device_unmarked` and
    # `tinyusb_common` are the SDK-public wrappers. Marking them all
    # belt-and-suspenders ensures tinyusb never leaks -I into user code.
    set(PICO_SDK_INTERFACE_LIBS
        pico_stdlib hardware_gpio hardware_pio hardware_dma hardware_irq hardware_pwm hardware_clocks hardware_i2c
        hardware_uart hardware_flash pico_flash pico_multicore
        hardware_exception hardware_watchdog pico_rand hardware_spi
        hardware_xip_cache hardware_adc
        # TinyUSB chain — marks the deep INTERFACE targets so transitive
        # includes don't leak through without SYSTEM classification.
        tinyusb_common_base tinyusb_common tinyusb_device_unmarked
        tinyusb_device tinyusb_device_base
    )
    foreach(lib ${PICO_SDK_INTERFACE_LIBS})
        if(TARGET ${lib})
            set_target_properties(${lib} PROPERTIES SYSTEM TRUE)
        endif()
    endforeach()

    # R-25-exec (2026-05-13, Approach A): always-on symbols in the single
    # flight binary. T=0 preconditions + diag_stats_dump (read-only,
    # always available) + fault_force_* (test-mode-gated at entry).
    target_link_options(rocketchip PRIVATE
        -Wl,--undefined=diag_stats_t0_preconditions
        -Wl,--undefined=diag_stats_dump
        -Wl,--undefined=sx1276_read_version
        -Wl,--undefined=fault_force_eskf_unhealthy
        -Wl,--undefined=fault_force_core0_stall
        -Wl,--undefined=fault_force_core0_stall_clear
        -Wl,--undefined=fault_force_watchdog_stall
        -Wl,--undefined=fault_force_health_fail
        -Wl,--undefined=fault_force_launch_abort
        -Wl,--undefined=fault_force_radio_dropout
        -Wl,--undefined=fault_force_ao_queue_flood
        -Wl,--undefined=fault_force_pio_sm_halt
        -Wl,--undefined=fault_force_hardfault
        # R-25-exec step 6 (2026-05-13): station fault-injection symbols
        # joined the always-on block; test-mode-gated at entry (Approach A).
        -Wl,--undefined=fault_force_station_rx_drop
        -Wl,--undefined=fault_force_station_ack_suppress
        -Wl,--undefined=fault_force_station_gps_loss
        -Wl,--undefined=fault_force_station_gps_restore
    )

    # Enable USB CDC for stdio (not UART)
    pico_enable_stdio_usb(rocketchip 1)
    pico_enable_stdio_uart(rocketchip 0)

    # Device role selection (IVP-95)
    # Pass -DROCKETCHIP_JOB_STATION=1 or -DROCKETCHIP_JOB_RELAY=1 to cmake
    if(ROCKETCHIP_JOB_STATION)
        target_compile_definitions(rocketchip PRIVATE ROCKETCHIP_JOB_STATION=1)
        message(STATUS "Job: STATION (RX mode)")
    elseif(ROCKETCHIP_JOB_RELAY)
        target_compile_definitions(rocketchip PRIVATE ROCKETCHIP_JOB_RELAY=1)
        message(STATUS "Job: RELAY")
    else()
        message(STATUS "Job: VEHICLE (default)")
    endif()

    if(ROCKETCHIP_DEV_MODE)
        target_compile_definitions(rocketchip PRIVATE ROCKETCHIP_DEV_MODE=1)
        message(STATUS "ROCKETCHIP_DEV_MODE: ON (inject/cal-reset in ELF; runtime v toggle)")
    else()
        message(STATUS "ROCKETCHIP_DEV_MODE: OFF (field: inject/cal-reset omitted)")
    endif()

    if(ROCKETCHIP_FLASH_STALL_SCRATCH)
        target_compile_definitions(rocketchip PRIVATE ROCKETCHIP_FLASH_STALL_SCRATCH=1)
        message(STATUS "ROCKETCHIP_FLASH_STALL_SCRATCH: ON (TEST BUILD: scratch flash loop, smaller log region)")
    endif()

    # Bench isolation build: radio fully off. No SPI/SX1276 init (so no
    # SX1276 IRQ or polling) and no Starcom MAC pump. OFF adds no define,
    # so normal images do not change. Never for flight.
    if(ROCKETCHIP_RADIO_OFF)
        target_compile_definitions(rocketchip PRIVATE ROCKETCHIP_RADIO_OFF=1)
        message(STATUS "ROCKETCHIP_RADIO_OFF: ON (BENCH BUILD: no radio, no Starcom MAC pump)")
    endif()

    if(ROCKETCHIP_DEV_MODE AND ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER)
        target_compile_definitions(rocketchip PRIVATE ROCKETCHIP_PIO_BACKUP_TIMER_ENABLED=1)
        message(STATUS "ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER: ON (WIP, DEV_MODE only)")
    else()
        message(STATUS "ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER: OFF (WIP, omitted from ELF)")
    endif()

    # Bench channel override (CRC-burst A/B on a second channel). Default
    # 915000000 adds no define, so normal images do not change. Set the
    # same value on the vehicle and the station. Limits: 902.3-927.7 MHz
    # (BW500 edge, standards/RF_COMPLIANCE.md); sx1276_core.cpp asserts it too.
    set(RC_RADIO_FREQ_HZ "915000000" CACHE STRING "LoRa carrier frequency in Hz (902300000-927700000)")
    if(NOT RC_RADIO_FREQ_HZ MATCHES "^[0-9]+$"
       OR RC_RADIO_FREQ_HZ LESS 902300000 OR RC_RADIO_FREQ_HZ GREATER 927700000)
        message(FATAL_ERROR "RC_RADIO_FREQ_HZ=${RC_RADIO_FREQ_HZ} is not 902300000-927700000")
    endif()
    if(NOT RC_RADIO_FREQ_HZ STREQUAL "915000000")
        target_compile_definitions(rocketchip PRIVATE ROCKETCHIP_RADIO_FREQ_HZ=${RC_RADIO_FREQ_HZ}U)
        message(STATUS "RC_RADIO_FREQ_HZ: ${RC_RADIO_FREQ_HZ} (BENCH CHANNEL, not the 915 MHz default)")
    endif()

    # Single flight binary per role. Test affordances (fault_force_*, debug
    # submenu state-mutating commands) live in the same binary, gated at entry
    # by rc::test_mode_active() — runtime-partitioning per SWE-133. See
    # docs/decisions/BENCH_TIER_DEPRECATION_2026-05-13.md.
    #
    # Build directories:
    #   build_flight/          — vehicle (no ROCKETCHIP_JOB_STATION)
    #   build_station_flight/  — station (-DROCKETCHIP_JOB_STATION=1)
    message(STATUS "Build: single flight binary (vehicle or station per role)")

    # Dev tools — hierarchical gate. Off in production builds. See
    # docs/BUILD_SYSTEM_AUDIT.md for the full model.
    #
    #   ROCKETCHIP_BUILD_DEV_TOOLS (parent)  — gate for dev-tool targets
    #     └─ ROCKETCHIP_STAGE_ARCHIVE (child) — momentary stage-bounded diagnostics
    #         └─ ROCKETCHIP_STAGE_T_LOGGING   (individual, opt-in per flag)
    #         └─ ROCKETCHIP_STAGE_T2_CHEAT    (individual, opt-in per flag)
    #         └─ ROCKETCHIP_STAGE_T3_MAVLINK  (individual, opt-in per flag)
    #
    # Parent + archive child on: stage-bounded options become *visible* but
    # still default OFF — you must name the specific flag to light it up.
    # Nested structure prevents accidental activation of archived stage flags
    # during normal dev work.
    option(ROCKETCHIP_BUILD_DEV_TOOLS "Parent gate — exposes dev-tool targets and the stage archive" OFF)
    if(ROCKETCHIP_BUILD_DEV_TOOLS)
        message(STATUS "Dev tools: ENABLED (regular dev targets available)")

        # Child gate — stage-bounded archive. Unlock the specific individual
        # stage flags below. Off even with DEV_TOOLS=ON, by design.
        option(ROCKETCHIP_STAGE_ARCHIVE "Child gate — expose archived stage-bounded diagnostic flags" OFF)
        if(ROCKETCHIP_STAGE_ARCHIVE)
            message(STATUS "Stage archive: UNLOCKED (individual stage flags available, still opt-in per flag)")

            # Stage T — radio TX/RX timing diagnostics (IVP-T1)
            # Emits [STAGE_T] state-transition and per-RX metadata lines on vehicle.
            # Usage: cmake -DROCKETCHIP_BUILD_DEV_TOOLS=ON -DROCKETCHIP_STAGE_ARCHIVE=ON -DROCKETCHIP_STAGE_T_LOGGING=ON ..
            option(ROCKETCHIP_STAGE_T_LOGGING "Enable Stage T radio TX/RX diagnostics" OFF)
            if(ROCKETCHIP_STAGE_T_LOGGING)
                target_compile_definitions(rocketchip PRIVATE ROCKETCHIP_STAGE_T_LOGGING=1)
                message(STATUS "Stage T diagnostics: ENABLED")
            endif()

            # Stage T2 — cheat-mode sync ceiling (IVP-T2)
            # Queues X presses on station and fires on next vehicle RX — measures the
            # upper bound on achievable success rate with perfect sync. Kept for
            # possible replay during post-CCSDS command-layer work.
            # Usage: add -DROCKETCHIP_STAGE_T2_CHEAT=ON -DROCKETCHIP_JOB_STATION=1 (alongside parent+archive).
            option(ROCKETCHIP_STAGE_T2_CHEAT "Enable Stage T2 station cheat-mode sync" OFF)
            if(ROCKETCHIP_STAGE_T2_CHEAT)
                target_compile_definitions(rocketchip PRIVATE ROCKETCHIP_STAGE_T2_CHEAT=1)
                message(STATUS "Stage T2 cheat-mode: ENABLED")
            endif()

            # Stage T3 — CCSDS vs MAVLink protocol A/B (IVP-T3)
            # When ON, kDefaultRocketRadioConfig.protocol = kMavlink instead of kCcsds.
            # Must rebuild AND reflash BOTH vehicle and station with the same setting.
            # Usage: add -DROCKETCHIP_STAGE_T3_MAVLINK=ON (alongside parent+archive).
            option(ROCKETCHIP_STAGE_T3_MAVLINK "Use MAVLink framing over LoRa (T3 A/B)" OFF)
            if(ROCKETCHIP_STAGE_T3_MAVLINK)
                target_compile_definitions(rocketchip PRIVATE ROCKETCHIP_STAGE_T3_MAVLINK=1)
                message(STATUS "Stage T3 protocol: MAVLink")
            endif()

            # Stage T6 is a RUNTIME sweep (SET_RADIO_CONFIG command), not a
            # compile-flag. See docs/plans/STAGE_T_FIX_PLAN.md §IVP-T6.
        endif()
    endif()

    # Firmware identity is cmake/rc_version.cmake -> generated/rocketchip/version.h.
    # Do not add a second GIT_HASH compile-definition mechanism.

    target_link_libraries(rocketchip Starcom::starcom)
    message(STATUS "Starcom consumer: Pico linking Starcom::starcom")

    # USB configuration
    # BOOTSEL LED uses PICO_DEFAULT_LED_PIN (SDK provides per board)
    # QGC 5.x CDC reopen: DTR blip + optional 1200 baud. SDK default
    # RESET_VIA_BAUD_RATE=1 enters BOOTSEL; stdio_usb_connected() is DTR.
    # pico-sdk stdio_usb.c: CONNECTION_WITHOUT_DTR → tud_ready().
    target_compile_definitions(rocketchip PRIVATE
        PICO_STDIO_USB_ENABLE_RESET_VIA_BAUD_RATE=0
        PICO_STDIO_USB_CONNECTION_WITHOUT_DTR=1
    )

    # Generate UF2 file for easy flashing
    pico_add_extra_outputs(rocketchip)

    # ============================================================================
    # Print Build Info
    # ============================================================================

    message(STATUS "")
    message(STATUS "=== RocketChip Build Configuration ===")
    message(STATUS "Board: ${PICO_BOARD}")
    message(STATUS "Platform: ${PICO_PLATFORM}")
    message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")
    message(STATUS "ROCKETCHIP_DEV_MODE: ${ROCKETCHIP_DEV_MODE}")
    message(STATUS "Platform: Bare-metal Pico SDK")
    message(STATUS "")

endif()
