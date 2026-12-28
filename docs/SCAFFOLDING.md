# RocketChip Directory Structure

**Created:** 2026-01-09
**Updated:** 2026-12-14

**Status:** Reflects actual filesystem through Pre-FSK Item 4 close-out (CCSDS sublayers, monolith splits, legacy `*_legacy` driver removal, `scripts/radio_link_bench/` package). Previous ArduPilot integration archived in `AP_FreeRTOS` and `AP_ChibiOS` branches.

## Build System

Pure CMake + Pico SDK (bare-metal, C++20). All source files are `.cpp`. Third-party libs (`ruuvi`, `lwGPS`) remain C.

## Directory Tree

```
rocketchip/
├── CMakeLists.txt                 # Primary build system (Pico SDK + Ninja)
├── CMakePresets.json              # 4 build combos (vehicle/station × bench/flight)
├── pico_sdk_import.cmake          # Pico SDK integration
├── cmake/
│   └── rc_version.cmake           # Generates rocketchip/version.h from RC_VERSION + git
├── RC_VERSION                     # Product version (IVP stage.substage; not C++ <version>)
├── README.md                      # Agent instructions
├── CHANGELOG.md                   # Development history
├── AGENT_WHITEBOARD.md            # Cross-session communication
├── COUNCIL_PROCESS.md             # Panel review protocol
├── CROSS_AGENT_REVIEW.md          # Inter-agent review protocol
├── LICENSE
│
├── starcom/                       # Standalone CCSDS library (incubating; future own repo)
│   ├── README.md                  # Library identity + pointer to CONTRIBUTING.md
│   ├── CONTRIBUTING.md            # Boundaries, book-first rules, and coding bar for starcom/
│   ├── CMakeLists.txt             # Scaffold only — not wired into root build yet
│   ├── docs/                      # Library design, research, comparison (not repo-root docs/)
│   │   ├── design_record_claude.md
│   │   ├── comparison.md
│   │   └── research/              # ccsds_domain_*.md, library_craft_*.md
│   ├── include/starcom/           # Public API (placeholder)
│   ├── src/ccsds/                 # Sans-I/O core impl (placeholder)
│   ├── adapters/                  # host/, rp2350/ — optional, outside core
│   ├── tests/                     # Host-side ctest (placeholder)
│   └── examples/                  # Loopback demos (placeholder)
│
├── docs/
│   ├── SAD.md                     # Software Architecture Document
│   ├── SCAFFOLDING.md             # This file
│   ├── IVP.md                     # Integration and Verification Plan (72 steps)
│   ├── PROJECT_STATUS.md          # Current phase and blockers
│   ├── PROJECT_OVERVIEW.md        # Vision and product tiers
│   ├── ROCKETCHIP_OS.md           # CLI design
│   ├── SENSOR_ARCHITECTURE.md     # Transport-neutral sensor backend design
│   ├── SEQLOCK_STRUCT_LAYOUT.md   # Cross-core data sharing layout
│   ├── AO_ARCHITECTURE.md         # Active Object + Core 1 SRAM/ACCESSCTRL contract
│   ├── deprecated/MULTICORE_RULES.md  # Archived legacy multicore rules (superseded)
│   ├── PHASE5_ESKF_PLAN.md        # ESKF implementation plan
│   ├── DYNAMIC_VALIDATION.md      # Physical ESKF verification test methods
│   ├── ESKF_TESTING_GUIDE.md      # ESKF test and replay harness guide
│   ├── HARDWARE_BUDGETS.md        # Power and weight budgets
│   ├── AP_CAL.md                  # ArduPilot calibration algorithm reference
│   ├── CC_HANDOFF.md              # Context handoff notes
│   ├── PIO/
│   │   └── PIO_WATCHDOG.md        # PIO-based watchdog design
│   ├── audits/
│   │   └── CLANG_TIDY_AUDIT_2026-02-09.md  # Automated audit (1,251 findings)
│   ├── decisions/
│   │   ├── README.md
│   │   ├── FPRIME_HARDWARE_EVALUATION.md
│   │   ├── SENSOR_FUSION_TIERS.md
│   │   ├── SEQLOCK_DESIGN.md
│   │   ├── TITAN_BOARD_ANALYSIS.md
│   │   └── ESKF/
│   │       ├── FUSION_ARCHITECTURE.md
│   │       ├── FUSION_ARCHITECTURE_DECISION.md
│   │       └── ESKF_RESEARCH_SUMMARY.md  # MMAE pivot research (2026-02-24)
│   ├── benchmarks/
│   │   └── UD_BENCHMARK_RESULTS.md      # UD factorization benchmark (2026-02-24)
│   ├── RBM/
│   │   ├── README.md                    # Index (current map vs CLA/SPIN/April audit)
│   │   └── RUNTIME_BEHAVIOR_MAP.md      # Living operational map (2026-08-24)
│   ├── flight_director/
│   │   ├── FLIGHT_DIRECTOR_DESIGN.md    # Flight Director design (Stage 6)
│   │   └── RESEARCH.md
│   ├── hardware/
│   │   ├── HARDWARE.md            # Hardware specs, pin assignments
│   │   ├── STATUS_INDICATORS.md   # 2026-02 bring-up sketch; live LEDs in USER_GUIDE.md
│   │   ├── GEMINI_CARRIER_BOARD.md    # Gemini redundant flight computer (future)
│   │   ├── TELSTAR_BOOSTER_PACK.md    # ELRS RC link + FPV video Booster Pack
│   │   ├── ESP32_S3_PIVOT_ANALYSIS.md
│   │   ├── FPGA.md                    # Stub; canonical hub is FPGA/
│   │   └── FPGA/
│   │       ├── README.md              # FPGA/PIO hub (form vs pin functions)
│   │       └── standards/
│   │           ├── README.md          # NASA/ESA index; PDFs stay in starcom/standards/fpga/
│   │           └── PMOD.md            # Digilent Pmod connector note
│   ├── icd/
│   │   ├── EXPANSION_CONNECTOR_ICD.md
│   │   └── GEMINI_PROTOCOL_ICD.md
│   ├── tools/                       # Tool-usage guides for external tools the project depends on
│   │   └── OPENROCKET_USAGE.md      # OpenRocket testing/validation workflow (Phase 4, 2026-05-22)
│   └── mission_profiles/
│       └── MISSION_PROFILES.md
│
├── standards/
│   ├── CODING_STANDARDS.md        # Code style and safety rules
│   ├── VERSIONING.md              # Firmware identification (RC / RCOS / Starcom CIs)
│   ├── DEBUG_OUTPUT.md            # USB CDC output conventions
│   ├── GIT_WORKFLOW.md            # Git conventions
│   ├── VENDOR_GUIDELINES.md       # Hardware vendor constraints and datasheets
│   ├── STANDARDS_AUDIT.md         # Audit template
│   ├── STANDARDS_AUDIT_2026-02-07.md  # Manual audit (249 rules, 90% compliant)
│   ├── STANDARDS_AUDIT_2026-03-26.md  # Tiered audit (Stage 8, 40 files, remediated)
│   ├── AUDIT_REMEDIATION.md       # Line-level fix tracking
│   ├── ACCEPTED_STANDARDS_DEVIATIONS.md  # User-accepted deviation log (renamed 2026-05-07)
│   ├── protocols/
│   │   └── SPACEWIRE_LITE.md      # SpaceWire-Lite (aspirational)
│   └── starcom/                  # Starcom primary-source PDFs (not the stack)
│       ├── README.md             # Index; ECSS URL-only
│       ├── fpga/                 # NASA-HDBK-4008/4011, ESA ASIC/001, GSFC 500-PG-8700.2.7
│       └── ccsds/                # 211.0-B-6, 211.1-B-4, 211.2-B-3, 131.0-B-6 (April 2026), 133.0-B-2
│
├── include/
│   └── rocketchip/
│       ├── board.h                # Compile-time board selector (Feather/FruitJam/Tiny/Pico2)
│       ├── board_feather_rp2350.h # Feather RP2350 HSTX pin config
│       ├── board_fruit_jam.h      # Fruit Jam pin config (I2C0, SPI1, 5 NeoPixels)
│       ├── board_tiny_2350.h      # Pimoroni Tiny 2350 (PIM721) pin config
│       ├── board_pico2.h          # Raspberry Pi Pico 2 pin map (gated by PICO2_BRINGUP_OK)
│       ├── job.h                  # Device role selector + capability predicates (Vehicle/Station/Relay)
│       ├── job_vehicle.h          # Vehicle role constants
│       ├── job_station.h          # Station role constants
│       ├── job_relay.h            # Relay role constants
│       ├── version.h.in           # template; CMake writes generated/rocketchip/version.h
│       ├── rc_debug.h             # DBG_* macros
│       ├── rc_log.h               # Log channel (rc_log) + buffer formatter (rc_snprintf) + strbuf (R-5, 2026-05-17)
│       ├── ao_signals.h           # System-wide AO signal catalog + event structs
│       ├── radio_config.h         # RadioConfig struct (from Mission Profile .cfg)
│       ├── telemetry_state.h      # 51-byte in-memory TelemetryState snapshot (air codec in rc_sdu_codecs)
│       ├── mavlink_encoder.h      # USB MAVLink v2 encoder API (ground GCS path)
│       ├── command_ack.h          # Typed CommandAckStatus / AckPayloadKind / CommandAckPayload
│       ├── fused_state.h          # ESKF output snapshot
│       ├── sensor_seqlock.h       # Cross-core sensor data types + seqlock protocol
│       ├── i2c_strap.h            # Pack 7-bit I2C addresses (not the master)
│       └── led_patterns.h         # LED pattern constants (single source of truth)
│
├── src/
│   ├── main.cpp                   # Entry point: boot init, QF_run (QV scheduler), Core 1 sensor loop
│   │
│   ├── drivers/                   # Hardware drivers
│   │   ├── i2c_master.cpp/.h      # DW_apb I2C master (ABORT-then-STOP, bitbang_stop, STOP_DET, 50 ms)
│   │   ├── spi_bus.cpp/.h         # SPI0 bus init, read/write, burst (GPIO-controlled CS)
│   │   ├── icm20948.cpp/.h        # ICM-20948 9-DoF IMU (I2C bypass mode)
│   │   ├── baro_dps310.cpp/.h     # DPS310 barometer
│   │   ├── sx1276_regs.h          # SX1276 register map (Rev. 4) & masks
│   │   ├── sx1276_core.cpp/.h     # SX1276 SPI core, ImageCal, RegOcp=0x31, +20 dBm 1% cooldown
│   │   ├── sx1276_lora.cpp/.h     # SX1276 LoRa fallback modem (255 B FIFO)
│   │   ├── sx1276_fsk.cpp/.h      # SX1276 FSK continuous bitstream modem (2..256 ksym/s)
│   │   ├── sx1276_pio_dma.cpp/.h  # PIO1 DCLK/DATA DMA engine + PIO2 SM3 RF kill wiring
│   │   ├── gps_pa1010d.cpp/.h     # PA1010D GPS (I2C NMEA, 255-byte GlobalTop drain)
│   │   ├── gps_uart.cpp/.h        # GPS UART backend (preferred, 57600 baud / 10Hz)
│   │   ├── gps.h                  # Transport-neutral GPS interface
│   │   ├── ws2812_status.cpp/.h   # WS2812 NeoPixel status LED
│   │   ├── mcu_temp.cpp/.h        # RP2350 on-die temperature sensor (IVP-142a)
│   │   └── lwgps_opts.h           # lwGPS config overrides
│   │
│   ├── core1/                     # Core 1 Sensor Loop (Stage 13 + Logging Rework Phase 3)
│   │   ├── sensor_core1.cpp/.h    # IMU 225 Hz FIFO / baro / GPS reads, seqlock + SPSC ring writes, cal feed
│   │   ├── raw_sample_ring.h      # Lock-free SPSC raw IMU/baro/mag sample rings (~4.6 KiB SRAM)
│   │   └── imu_recover_policy.h   # IMU recovery policy helpers
│   │
│   ├── station/                   # Station-role paths (Stage 16C + Item 4 Step 4.3)
│   │   ├── station_idle_tick.cpp/.h       # Core 0 idle-bridge GPS poll + MCU temp capture (IVP-140/141/142a)
│   │   ├── station_cmd_coordinator.cpp/.h # Station tracked command lifecycle, ACK correlation, T-minus sync
│   │   ├── usb_gcs_bridge.cpp/.h          # Station USB MAVLink/GCS bridge helpers
│   │   └── gcs_mavlink.cpp/.h             # USB MAVLink for QGC / Mission Planner (Starcom air stays COP-P)
│   │
│   ├── fusion/                    # Sensor Fusion (Stage 5 + Stage 13 + Item 4 Step 4.7)
│   │   ├── eskf.h                 # 24-state Error-State Kalman Filter interface
│   │   ├── eskf_core.cpp          # ESKF propagation and covariance core
│   │   ├── eskf_meas.cpp          # ESKF baro/mag/GPS/ZUPT measurement updates
│   │   ├── eskf_health.cpp        # ESKF NIS innovation monitoring and health checks
│   │   ├── eskf_codegen.cpp/.h    # SymPy-generated FPFT (SRAM, .time_critical)
│   │   ├── eskf_runner.cpp/.h     # ESKF fusion runner module (idle bridge, 200Hz)
│   │   ├── eskf_brake.cpp         # Runaway-restart brake (5-strikes disable, CLI-clearable)
│   │   ├── eskf_state.h           # ESKF state vector definitions
│   │   ├── mahony_ahrs.cpp/.h     # Independent Mahony AHRS cross-check
│   │   ├── confidence_gate.cpp/.h # Innovation + AHRS divergence confidence gate
│   │   ├── ud_factor.cpp/.h       # UD factorization (Bierman measurement update path used by ESKF)
│   │   └── wmm_declination.cpp/.h # World Magnetic Model declination lookup
│   │
│   ├── math/                      # Math utilities (header-heavy)
│   │   ├── mat.h                  # NxM matrix template (header-only)
│   │   ├── vec3.cpp/.h            # 3D vector operations
│   │   └── quat.cpp/.h            # Quaternion math
│   │
│   ├── calibration/               # Calibration (pre-flight only; Item 4 Step 4.6 split)
│   │   ├── calibration_data.cpp/.h      # Calibration data structures
│   │   ├── calibration_manager.h        # Public calibration manager API
│   │   ├── cal_internal.h               # Shared internal calibration state/helpers
│   │   ├── cal_apply.cpp                # Tier 1 flight calibration apply path
│   │   ├── cal_storage.cpp              # Tier 4 dual-sector flash persistence adapter
│   │   ├── cal_solvers_imu_baro.cpp     # Gyro, level, baro, and 6-pos accel solvers
│   │   ├── cal_solver_mag.cpp           # Magnetometer LM ellipsoid solver
│   │   ├── lm_solver.cpp/.h             # Levenberg-Marquardt nonlinear least-squares solver
│   │   ├── calibration_storage.cpp/.h   # Flash persistence (dual-sector)
│   │   ├── cal_persist_gate.h           # Persistence validation gate
│   │   └── cal_hooks.cpp/.h             # Cross-core I2C pause/resume + sensor read callbacks
│   │
│   ├── cli/                       # CLI / Local GCS (Item 4 Step 4.5a/4.5b splits; locked out when state != IDLE)
│   │   ├── rc_os.cpp/.h                 # Serial menu loop and USB CDC dispatch
│   │   ├── rc_os_commands.cpp/.h        # Top-level command routing and shared UI helpers
│   │   ├── cli_hw_status.cpp/.h         # Hardware status, Go/No-Go preflight, boot banner screens
│   │   ├── cli_sensor_eskf.cpp/.h       # Sensor, ESKF, calibration, and mag diagnostics screens
│   │   ├── cli_flight_log.cpp/.h        # Flight table list, download, and erase commands
│   │   ├── cli_radio_gps.cpp/.h         # Radio config, GPS status, and link summary screens
│   │   ├── cal_ui_wizard.cpp/.h         # Non-blocking 20 Hz calibration UI state machine
│   │   ├── cli_actions.cpp/.h           # Catalog-driven CLI action handlers
│   │   ├── cli_engine.h                 # Data-driven menu dispatch engine
│   │   ├── cli_menus.h                  # Role/mode menu definitions
│   │   ├── cli_catalog.h                # Action ID catalog
│   │   ├── rc_os_dashboard.cpp/.h       # Ground station ANSI telemetry dashboard
│   │   ├── rc_os_dashboard_format.h     # Station dashboard pure formatting helpers
│   │   └── rc_os_debug.cpp/.h           # Dev-only debug/inject CLI actions
│   │
│   ├── logging/                   # Format 3 CCSDS Flight Logging (Phase 2 Logging Rework, 2026-12-25)
│   │   ├── README.md                    # Subsystem guide with Mermaid pipeline & HSM diagrams
│   │   ├── flight_logger.cpp/.h         # Format 3 logger orchestrator + ~3.4 s pre-trigger SRAM ring
│   │   ├── log_ccsds_codecs.cpp/.h      # Hand-written CUC L2/L1 stamping & CCSDS packet wrappers
│   │   ├── log_ccsds_codecs_gen.cpp/.h  # SEDS 876.0-B-1 generated codecs (APID 0x010-0x016)
│   │   ├── log_store.h                  # Vtable-free NorFlashLogStore<Backend> + O(1) read_session()
│   │   ├── target_nor_backend.h         # RP2350 QSPI NOR backend (Stage 2B concurrent flash_gate, zero Core 1 pause)
│   │   ├── sensor_page_log.h            # 256 B SPG1 v3 page framing & CRC-32 validation
│   │   ├── sensor_page_store.h          # NOR region store binding [kFlashLogStart, kFlashLogEnd)
│   │   ├── log_region.h                 # Pure flash region write-gate & append-point scanner
│   │   ├── log_recovery_scratch.h       # Watchdog scratch mid-flight reset recovery token
│   │   ├── record_ring.h                # Fixed-size SRAM pre-trigger & pending-page ring buffers
│   │   ├── launch_trigger.h             # Launch/armed trigger helpers
│   │   ├── cfdp_usb_offload.cpp/.h      # starcom::cfdp 727.0-B-5 Class 1 + Closure USB offload
│   │   ├── cfdp_rf_offload.cpp/.h       # starcom::cfdp 727.0-B-5 Class 2 Proximity-1 RF offload + 2-step erase
│   │   ├── log_page_download.cpp/.h     # Non-blocking CLI binary LOGDUMP + CRC-32 downloader
│   │   ├── flash_gate.cpp/.h            # Single NOR flash write/erase safety gate
│   │   ├── flash_scratch.cpp/.h         # Flash scratch sector helpers
│   │   ├── radio_config_storage.cpp/.h  # Persistent radio config flash storage
│   │   ├── data_convert.cpp/.h          # TelemetryState <-> FusedState conversion
│   │   ├── crc16_ccitt.h / crc32.h      # CCSDS CRC-16 CCITT and IEEE 802.3 CRC-32
│   │   ├── psram_init.cpp/.h            # Optional APS6404L PSRAM detection (unused by logger)
│   │   ├── logger_hsm/                  # Thin C/C++ FlightLogger HSM signal shim
│   │   └── logger_gen/                  # STARS-generated FlightLogger HSM C code (never edit by hand)
│   │
│   ├── log/                       # Project log channel (R-5, 2026-05-17)
│   │   └── rc_log.cpp             # rc::rc_log + rc_snprintf + strbuf parser (rc_log.h)
│   │
│   ├── telemetry/                 # Telemetry & command dispatch (Stage 7 + 12A + Item 4 Step 4.3)
│   │   ├── mavlink_encoder.cpp          # USB MAVLink v2 packers (header in include/rocketchip)
│   │   ├── starcom_log_printer.cpp/.h   # Starcom session & telemetry log formatters (SC trace default OFF)
│   │   └── vehicle_cmd_dispatch.cpp/.h  # Vehicle-side CmdTc (0x003) validation & CommandAck (0x006) builder
│   │
│   ├── starcom_adapt/             # RocketChip Starcom CCSDS adapter (Item 4 Steps 4.2 & 4.4a)
│   │   ├── bearer_timing.cpp/.h         # BearerTimingProfile (LoRa validated, FSK stub) + Prox MIB builder
│   │   ├── comm_catalog_map.cpp/.h      # LoRa RF config catalog & interim rate mapping
│   │   ├── phy_signal_bridge.cpp/.h     # Prox-1 Physical signal tracker & controls (211.1-B-4 §3.2)
│   │   ├── prox_link_session.cpp/.h     # Thin RC session binding MAC, COP-P, SpacePacketEndpoint<4>, frame sublayer
│   │   ├── rc_sdu_codecs.cpp/.h         # Big-endian C++20 SDU codecs (0x001/0x003/0x006) + CUC time headers
│   │   ├── sc_air.h                     # Starcom air-link constants & type aliases
│   │   ├── starcom_diag_events.cpp/.h   # [SC] diagnostic event ring
│   │   ├── prox/                        # Hand-written C++ Prox-1 chart hooks (proxBindMacChart)
│   │   └── prox_gen/                    # STARS-generated flat C MAC state machine (never edit by hand)
│   │
│   ├── active_objects/            # QP/C Active Objects (Stage 9 + 12A + 13 + 14)
│   │   ├── ao_flight_director.cpp/.h # Flight Director AO (100Hz, prio 7)
│   │   ├── ao_health_monitor.cpp/.h  # Health Monitor AO (10Hz, prio 6) — Stage 13
│   │   ├── ao_notify.cpp/.h          # Notification hub AO (33Hz, prio 5) — Stage 14
│   │   ├── ao_logger.cpp/.h          # Format 3 Logger AO (50Hz, prio 4, zero flash calls; NOR in qv_idle_bridge)
│   │   ├── ao_telemetry.cpp/.h       # Telemetry protocol AO (10Hz, prio 3, radio-agnostic)
│   │   ├── ao_radio.cpp/.h           # Radio hardware AO (100Hz, prio 8, protocol-agnostic)
│   │   ├── ao_led_engine.cpp/.h      # NeoPixel display driver AO (33Hz, prio 2) — Stage 14: 3-layer
│   │   └── ao_rcos.cpp/.h            # CLI/dashboard AO (20Hz, prio 1)
│   │
│   ├── notify/                    # Notification Engine Backends (Stage 14)
│   │   ├── notify_resolver.h         # Internal header: resolve_led_pattern() + decode_health_faults() inline
│   │   ├── notify_backend_led.cpp    # Priority resolver + LED backend adapter
│   │   └── notify_backend_audio.cpp  # I2S DAC audio backend stub (Fruit Jam future stage)
│   │
│   ├── safety/                    # Safety Systems (Stage 11 + Stage 13 + Stage 14)
│   │   ├── pio_watchdog.cpp/.h       # PIO heartbeat watchdog (IRQ-based)
│   │   ├── pio_backup_timer.cpp/.h   # PIO backup deployment timers
│   │   └── health_monitor.cpp/.h     # Centralized health state (10Hz via AO_HealthMonitor) + Core 1 vitality (Stage 14)
│   │
│   ├── flight_director/           # Flight Director (Stage 8)
│   │   ├── flight_director.cpp/.h    # QEP HSM (9 states, descent superstate)
│   │   ├── flight_state.h            # FlightPhase enum, FlightMarkers
│   │   ├── mission_profile.h         # MissionProfile struct + ProfileId
│   │   ├── mission_profile_data.h    # Generated from profiles/*.cfg
│   │   ├── command_handler.cpp/.h    # ARM/DISARM/ABORT/RESET validation
│   │   ├── go_nogo_checks.cpp/.h     # NASA-style Go/No-Go pre-arm poll
│   │   ├── guard_functions.cpp/.h    # 6 guard functions (launch through landing)
│   │   ├── guard_evaluator.cpp/.h    # Sustain counters + phase-validity
│   │   ├── guard_combinator.cpp/.h   # AND/OR combinators + lockouts + timer backup
│   │   ├── action_executor.cpp/.h    # Phase entry/exit/transition actions
│   │   └── flight_actions.h          # Constexpr action arrays per phase
│
├── test/                          # Host-side tests (Google Test)
│   ├── CMakeLists.txt
│   ├── test_vec3.cpp
│   ├── test_quat.cpp
│   ├── test_mat.cpp
│   ├── test_eskf_propagation.cpp
│   ├── test_eskf_update.cpp
│   ├── test_eskf_gps_update.cpp
│   ├── test_eskf_mag_update.cpp
│   ├── test_eskf_zupt.cpp
│   ├── test_eskf_bierman.cpp
│   ├── test_mahony.cpp
│   ├── test_wmm_declination.cpp
│   ├── test_replay_regression.cpp
│   ├── csv_loader.h               # CSV data loader for test fixtures
│   ├── data/                      # Synthetic test trajectories
│   │   ├── *.csv                  # Input data (static, const_accel, etc.)
│   │   └── reference/             # Expected output for regression tests
│   ├── replay/                    # Replay harness for ESKF validation
│   │   ├── replay_harness.cpp
│   │   ├── sensor_log.h
│   │   └── output_log.h
│   └── scripts/
│       └── generate_synthetic.py  # Test trajectory generator
│
├── scripts/                       # Python test and utility scripts
│   ├── cli_test.py                # Automated CLI testing via serial
│   ├── accel_cal_6pos.py          # Interactive 6-position calibration
│   ├── i2c_soak_test.py           # Long-duration I2C reliability test
│   ├── eskf_gps_soak.py           # ESKF GPS soak test
│   ├── codegen_soak_test.py       # Binary change soak comparison
│   ├── generate_fpft.py           # SymPy codegen for ESKF FPFT (CSE optimization)
│   ├── generate_profile.py        # Mission profile .cfg → C++ header generator
│   ├── bench_sim.py               # Vehicle flight-path regression detector (LL Entry 36 replacement)
│   ├── station_bench_sim.py       # Station-role regression detector (IVP-146)
│   ├── radio_link_bench.py        # Two-board radio bench CLI entry point (Step 4.8b)
│   ├── radio_link_bench/          # Radio bench package (cli, constants, log_audit, parsers, self_check, steps, transport)
│   ├── flash_elf_halt_write.py    # STEMMA-safe probe flash (park + write_image)
│   ├── start_openocd_pico_sdk.ps1 # Pico SDK OpenOCD, repo halt-only cfg
│   └── run_clang_tidy.sh          # Tiered audit: clang-tidy + lizard + RP2350 guards + Prior Art
│
├── lib/                           # External libraries (vendored / git submodules)
│   ├── icm20948/                  # Vendor reference library
│   ├── lwgps/                     # Lightweight GPS NMEA parser
│   ├── ruuvi.dps310.c/            # Ruuvi DPS310 C driver
│   ├── ws2812b-animation/         # WS2812 animation library
│   └── qep/                      # QP/C 8.1.3 (vendored, GPL-3.0)
│       ├── qep_hsm.c             # QEP HSM dispatch engine (IVP-67)
│       ├── qf_*.c                # QF Active Object framework (IVP-75)
│       ├── qv.c                  # QV cooperative scheduler (IVP-75)
│       ├── bsp_qv.c              # BSP shim (WFI idle, critical sections)
│       ├── qp.h                  # QP/C public API
│       ├── qp_port.h             # RP2350 port (PRIMASK, QEQueue, QV)
│       └── qp_config.h           # QF_MAX_ACTIVE, QF_MAX_EPOOL config
│
├── profiles/                      # Mission Profile configuration (IVP-74)
│   ├── passive.cfg                # Default passive Estes profile (no pyro)
│   ├── rocket.cfg                 # Dual-deploy rocket template (HAS_PYRO 0 until HPR HW)
│   ├── hab.cfg                    # HAB example profile
│   └── README.md                  # Field guide with safe ranges + delivery roadmap
│
├── ground_station/                # Legacy ground station (pre-Stage 12A, deprecated)
│   ├── lora_rx_simple/            # LoRa receiver (Arduino, deprecated)
│   └── rfm69_rx_simple/           # RFM69 receiver (Arduino, deprecated)
│   # NOTE: Station firmware is now the main rocketchip binary built with
│   # -DROCKETCHIP_JOB_STATION=1 -DPICO_BOARD=adafruit_fruit_jam (Stage 12A)
│
├── tools/
│   ├── recency_audit.py           # Git last-touch age ranking (companion to find_dead_code; docs/tools/RECENCY_AUDIT.md)
│   ├── state_to_dot.py            # State machine DOT graph generator
│   ├── spin/                      # SPIN formal verification models
│   │   ├── rocketchip_fd.pml         # Flight Director HSM only (7 safety + 1 liveness)
│   │   ├── rocketchip_ao.pml         # Full AO topology (5 safety + 3 mission)
│   │   ├── rocketchip_station.pml    # Station RX/ACK/retry (IVP-147: 2/2)
│   │   ├── proximity1_hd.pml         # 211.0-B-6 Table 6-10 half duplex (E38–E50)
│   │   └── README.md                 # SPIN usage, model mapping, run recipes
│   └── scratch/                   # One-off debug tools (not maintained — see CODING_STANDARDS.md "Scratch Tools and Dead-Code Discipline")
│       └── i2c_bare_test/         # Fruit Jam I2C probe, 2026-04-17, LL Entry 41
│
├── pico-sdk/                      # Pico SDK (git submodule)
│
├── .claude/                       # Agent context (Claude Code compatibility)
│   └── CLAUDE.md                  # Thin shim → AGENTS.md
│
├── standards/
│   ├── AK_GUIDELINES.md           # Behavioral guidelines
│   └── starcom/                   # CCSDS + FPGA primary-source PDFs
│
└── docs/agents/                   # Agent operational discipline (universal)
    ├── SESSION_CHECKLIST.md       # Session handoff/end procedures
    ├── PROTECTED_FILES.md         # Files requiring explicit edit permission
    ├── LESSONS_LEARNED.md         # Debugging journal
    └── DEBUG_PROBE_NOTES.md       # OpenOCD/GDB setup notes
│
├── build/                         # CMake build output (gitignored)
├── build_gs/                      # Ground station build output (gitignored)
├── build_host/                    # Host test build output (gitignored)
└── logs/                          # Serial capture logs (gitignored)
```

## Module Responsibilities

See `docs/SAD.md` Section 3.2 for the planned production architecture. Below reflects the current implemented modules.

| Module | Responsibility |
|--------|----------------|
| **main.cpp** | Boot init, `QF_run` entry (QV scheduler), Core 1 sensor loop launch, QV idle callback (ESKF, health tick, CLI poll) |
| **i2c_master** | DW_apb I2C master — stretch wait, ABORT-then-STOP, SDA-stuck 9-clock only if SDA low/SCL high |
| **icm20948** | ICM-20948 IMU driver — accel/gyro/temp reads, AK09916 mag via I2C bypass mode |
| **baro_dps310** | DPS310 barometer driver — pressure/temperature reads |
| **gps_pa1010d** | PA1010D GPS driver — I2C NMEA, 255-byte packet + 2 ms refill (GlobalTop) |
| **gps_uart** | GPS UART backend — interrupt-driven ring buffer, baud negotiation, 10Hz rate |
| **ws2812_status** | NeoPixel status LED — animation engine with mode-based patterns (Stage L: MODE_ALTERNATE 2-color + MODE_DOUBLE_FLASH) |
| **eskf** | 24-state Error-State Kalman Filter — `eskf_core.cpp` (propagation), `eskf_meas.cpp` (baro/mag/GPS/ZUPT updates), `eskf_health.cpp` (NIS/health) |
| **eskf_codegen** | SymPy-generated FPFT covariance prediction — SRAM execution (.time_critical) |
| **mahony_ahrs** | Independent Mahony AHRS — 200Hz attitude cross-check for ESKF |
| **wmm_declination** | World Magnetic Model — declination lookup by lat/lon |
| **calibration** | Split modules (Step 4.6): `cal_solvers_imu_baro` + `cal_solver_mag` (solvers), `cal_apply` (Tier 1 flight apply), `cal_storage` (Tier 4 flash adapter) |
| **calibration_storage** | Dual-sector flash persistence for calibration data |
| **rc_os / cli** | CLI command handlers (Step 4.5a) — `rc_os_commands` routes `cli_hw_status`, `cli_sensor_eskf`, `cli_flight_log`, `cli_radio_gps` + `cal_ui_wizard` |
| **ao_radio** | AO priority 8 — STARS `radio_gen/` HSM + `ao_radio_fsk` + `sx1276_*` driver, Tables 3-2/3-3 gates, RX/TX dispatch, relay |
| **ao_flight_director** | AO priority 7 — HSM: IDLE→ARMED→BOOST→...→LANDED, pyro commands |
| **ao_health_monitor** | AO priority 6 — 2-bit subsystem health encoding, fault escalation, auto-DISARM |
| **ao_notify** | AO priority 5 — Notification intent → backend resolution (LED, audio, radio); Stage L adds beacon overlay, pre-arm-fail + boot-init visuals |
| **ao_logger** | AO priority 4 — PSRAM buffer → flash page flush, flight log lifecycle |
| **ao_telemetry** | AO priority 3 — Thin QP AO wrapper orchestrating `prox_link_session`, `station_cmd_coordinator`, `vehicle_cmd_dispatch`, and `usb_gcs_bridge` |
| **ao_led_engine** | AO priority 2 — NeoPixel animation rendering (Vehicle only) |
| **ao_rcos** | AO priority 1 — Slim CLI/dashboard AO (Step 4.5b extracted 20 Hz cal wizard into `cal_ui_wizard`) |
| **starcom_adapt** | RC Starcom consumer — `prox_link_session` (`SpacePacketEndpoint<4>`), `rc_sdu_codecs` (CUC/APID `0x001`/`0x002`/`0x003`/`0x006`), `bearer_timing`, `phy_signal_bridge`, `comm_catalog_map`, `starcom_diag_events`, STARS `prox`/`prox_gen` |

## Execution Architecture

Bare-metal dual-core AMP (Asymmetric Multiprocessing) on RP2350:

- **Core 0:** QP/C QV cooperative scheduler dispatches 8 Active Objects by priority (8→1). Non-AO work (ESKF 200Hz, Mahony AHRS 200Hz, health tick, CLI poll) runs in the QV idle callback. USB CDC on Core 0 (SDK-managed IRQ).
- **Core 1:** Tight sensor polling loop — IMU (~1kHz), baro (~8Hz), GPS (10Hz), mag (100Hz via ICM-20948 bypass)
- **Cross-core:** Seqlock double-buffer (Core 1 writes, Core 0 reads). See `docs/decisions/SEQLOCK_DESIGN.md`.

## CMake Build Targets

| Target | Type | Description |
|--------|------|-------------|
| `rocketchip` | Prod | Main firmware (RP2350 target, role selected by CMake defines) |
| Host test libs / `ctest` | Dev | Host-side Google Test suite via `BUILD_TESTS=ON` (`rc_math`, `rc_fusion`, …) + Python `_rc_test_common` harness (see `test/CMakeLists.txt`) |

Historical note: standalone `mat_benchmark` / `ud_benchmark` CMake targets were removed (2026-04-23 / 2026-04-30); results live under `docs/benchmarks/`.

Build commands:
```bash
# Vehicle firmware (Feather RP2350, default)
cmake -B build -G Ninja && cmake --build build

# Station firmware (Fruit Jam)
cmake -B build -G Ninja -DPICO_BOARD=adafruit_fruit_jam -DROCKETCHIP_JOB_STATION=1 && cmake --build build

# Relay firmware (Feather RP2350)
cmake -B build -G Ninja -DROCKETCHIP_JOB_RELAY=1 && cmake --build build

# Host tests
cmake -B build_host -G Ninja -DBUILD_TESTS=ON && cmake --build build_host
ctest --test-dir build_host
```

## Implementation Status

For the complete 72-step development roadmap, see **`docs/IVP.md`**.
For current focus and blockers, see **`docs/PROJECT_STATUS.md`**.

| Stage | IVPs | Status | Summary |
|-------|------|--------|---------|
| 1: Foundation | 01–08 | Complete | Build, LED, NeoPixel, USB CDC, debug macros, I2C bus, heartbeat |
| 2: Single-Core Sensors | 09–18 | Complete | IMU, baro, calibration (gyro/level/6-pos), CLI |
| 3: Dual-Core | 19–30 | Complete | Core 1, atomics, spinlock, FIFO, doorbell, seqlock, sensor migration, MPU, watchdog |
| 4: GPS Integration | 31–33 | Complete | PA1010D on Core 1, outdoor fix validated |
| Phase M: Mag Cal | 34–38 | Complete | Data structures, LM ellipsoid solver, CLI wizard, live apply |
| 5: Sensor Fusion | 39–48 | Complete | 24-state ESKF, codegen FPFT, health tuning, Mahony AHRS |
| 6: Data Logging | 49–54b | Complete | TelemetryState, PCM frames, PSRAM ring buffer, flash flight table, download/erase |
| 7: Radio & Telemetry | 57–61 | Complete | RFM95W driver, CCSDS/MAVLink encoders, TX/RX service, QGC via FJ bridge |
| J: Fruit Jam HAL | J.1–J.3 | Complete | Board abstraction, pin config, 15/15 parity gate |
| 8: Flight Director | 67–75 | Complete | HSM state machine, guards, actions, mission profiles, Go/No-Go |
| 9: Active Objects | 76–82 | Complete | QP/C QV migration, AO architecture, SPIN model |
| 10: Adaptive Estimation | 83–85 | Complete | Phase-scheduled Q/R, confidence gate, gated actions |
| 11: PIO Safety | 87–91 | Complete | PIO heartbeat watchdog, backup deployment timers |
| 12A: Radio Module + FJ GCS | 92–98 | Complete | AO_Radio/AO_Telemetry split, RadioScheduler, 3-Job, RSSI bar, relay |
| 12B: Linux GCS | — | Planned | Yamcs, OpenMCT, Pi image |
| 13: Pre-Flight Polish | — | Planned | Full system bench test, flight test |
| 14: Field Tuning | — | Planned | Q/R tuning, confidence gate tuning |

**Archived Work:**
Previous ArduPilot integration preserved in `AP_FreeRTOS` and `AP_ChibiOS` branches.

## Related Documents

- **docs/SAD.md** — Software Architecture Document (high-level design)
- **docs/IVP.md** — Integration and Verification Plan (71 steps)
- **docs/PROJECT_STATUS.md** — Current phase and blockers
- **docs/SENSOR_ARCHITECTURE.md** — Transport-neutral sensor backend design
- **docs/decisions/SEQLOCK_DESIGN.md** — Cross-core data sharing rationale
- **docs/AO_ARCHITECTURE.md** — Active Object + RP2350 Core 1 SRAM/`ACCESSCTRL` contract (supersedes `docs/deprecated/MULTICORE_RULES.md`)
- **standards/CODING_STANDARDS.md** — Code style and safety rules
- **docs/hardware/HARDWARE.md** — Hardware specifications
