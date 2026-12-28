// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// RocketChip entry: HW init, Core 1 sensors, QF/QV AOs, PIO watchdog in idle, MPU.

#include "rocketchip/rc_debug.h"
#include "rocketchip/job.h"
#include "rocketchip/rc_log.h"
#include "rocketchip/sensor_seqlock.h"
#include "rocketchip/shared_state.h"
#include "core1/sensor_core1.h"
#include "station/station_idle_tick.h"
#include "rocketchip/led_patterns.h"
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "pico/time.h"
#include "hardware/gpio.h"
#include "drivers/ws2812_status.h"
#include "drivers/status_led.h"
#include "drivers/i2c_master.h"
#include "rocketchip/i2c_strap.h"
#include "drivers/icm20948.h"
#include "drivers/baro_dps310.h"
#include "drivers/gps_pa1010d.h"
#include "drivers/mcu_temp.h"
#include "drivers/gps_uart.h"
#include "calibration/calibration_storage.h"
#include "logging/radio_config_storage.h"  // persisted radio config
#include "calibration/calibration_manager.h"
#include "fusion/eskf.h"
#include "fusion/eskf_runner.h"
#include "fusion/confidence_gate.h"
#include "safety/pio_watchdog.h"
#include "safety/rf_tx_kill.h"
#include "safety/crash_record.h"    // [RESET] boot line peeks the record
#if defined(ROCKETCHIP_PIO_BACKUP_TIMER_ENABLED)
#include "safety/pio_backup_timer.h"
#endif
#include "safety/fault_protection.h"
#include "safety/inject_arm_gate.h"    // R-25-exec inject-arm gate
#include "safety/anomalous_boot.h"     // Fault-recovery 2026-05-14: confidence gate at boot
#include "diag/diag_stats.h"
#include "fusion/mahony_ahrs.h"
#include "fusion/wmm_tables.h"
#include "drivers/spi_bus.h"
#include "drivers/sx1276_core.h"
#include "logging/psram_init.h"
#include "logging/flash_gate.h"  // FSK item 2: JEDEC ID at boot
#include "logging/crc32.h"
#include "rocketchip/fused_state.h"
#include "cli/rc_os.h"
#include "cli/rc_os_dashboard.h"
#include "cli/rc_os_commands.h"
#include "active_objects/ao_rcos.h"
#include "flight_director/flight_director.h"
#include "flight_director/command_handler.h"
#include "flight_director/mission_profile_data.h"  // kDefaultRocketRadioConfig
#include "rocketchip/ao_signals.h"
#include "ao_led_engine.h"
#include "ao_flight_director.h"
#include "ao_logger.h"
#include "ao_telemetry.h"
#include "ao_radio.h"
#include "ao_health_monitor.h"
#include "ao_rf_manager.h"
#include "ao_notify.h"
#include "qp_port.h"
#include "qsafe.h"     // QP/C FuSa assertions
#include "pico/multicore.h"
#include "hardware/sync.h"
#include "hardware/exception.h"
#include "hardware/watchdog.h"
#include <atomic>
#include <string.h>
#include <math.h>

#include "rocketchip/linker_symbols.h"  // __StackBottom (linker-defined, MPU guard)

// ============================================================================
// Constants
// ============================================================================

static constexpr uint kNeoPixelPin = board::kNeoPixelPin;

// Watchdog timeout/feed lives in pio_watchdog.

// Sensor power-up settling time (generous margin over ICM-20948 11ms + DPS310 40ms)
static constexpr uint32_t kSensorSettleMs = 200;

// All global state is declared in include/rocketchip/shared_state.h and
// defined in src/shared_state.cpp.

namespace {

void bind_gps_uart_backend() {
    g_gpsTransport = GPS_TRANSPORT_UART;
}

void bind_gps_i2c_backend() {
    g_gpsTransport = GPS_TRANSPORT_I2C;
}

}  // namespace

// ============================================================================
// Init helpers (fault handlers, MPU, GPIO, NeoPixel, Core 1, I2C, sensors).
// ============================================================================

// Initialize I2C sensors (IMU, baro, GPS). Requires I2C bus already initialized.
static void init_gps() {
    // Transport-agnostic bring-up, after IMU bypass is up (LL 20).
    // UART when the pack exposes it (no shared-bus contention, LL 24);
    // I2C init otherwise, or if UART init failed.
    // g_gpsInitAttempted is IVP-142c: set only when a device is present.
    // Absent GPS is N/A (not counted), not FAIL.
    if (board::kUartGpsAvailable) {
        if (gps_uart_init()) {
            g_gpsInitAttempted = true;
            g_gpsInitialized.store(true, std::memory_order_release);
            bind_gps_uart_backend();
            (void)gps_pa1010d_init();  // optional I2C sidecar
            return;
        }
    }
    // I2C after IMU bypass. Probe with the 50 ms transfer budget (GlobalTop
    // NMEA-over-I2C). Never 9-clock bit-bang on a simple NACK (LL 28 /
    // f17ae3da): reset only if SDA/SCL are stuck low, or wait one quiet 50 ms
    // settle gap on primary I2C-GPS packs before a second clean probe.
    constexpr uint32_t kGpsProbeRetryMs = 50U;
    if (!i2c_master_probe(kGpsPa1010dAddr, kI2cMasterDefaultTimeoutUs)) {
        if (!i2c_master_lines_idle()) {
            (void)i2c_master_reset();
        } else if (!board::kUartGpsAvailable) {
            sleep_ms(kGpsProbeRetryMs);
        } else {
            return;
        }
        if (!i2c_master_probe(kGpsPa1010dAddr, kI2cMasterDefaultTimeoutUs)) {
            return;
        }
    }
    g_gpsInitAttempted = true;
    if (gps_pa1010d_init()) {
        g_gpsInitialized.store(true, std::memory_order_release);
        bind_gps_i2c_backend();
    }
}

static bool probe_sensor_on_boot(uint8_t addr) {
    if (i2c_master_probe(addr, kI2cMasterDefaultTimeoutUs)) {
        return true;
    }
    // Warm MCU reset (picotool -f) can catch a polled slave mid-byte with SDA=1;
    // the first probe's START/STOP clears it, so retry once after a short settle.
    if (!i2c_master_lines_idle()) {
        (void)i2c_master_reset();
    } else {
        constexpr uint32_t kProbeRetrySettleMs = 5U;
        sleep_ms(kProbeRetrySettleMs);
    }
    return i2c_master_probe(addr, kI2cMasterDefaultTimeoutUs);
}

static void init_sensors() {
    // IMU + baro first, GPS last (bypass mag at 0x0C before PMTK 0x10).
    sleep_ms(kSensorSettleMs);

    // IVP-142c: InitAttempted only when the chip ACKs. ADDR_NACK is
    // not installed -> [N/A], not [FAIL]. Fruit Jam has no IMU/baro
    // (station_bench_sim test 2). Same probe rule as init_gps().
    if (probe_sensor_on_boot(kIcm20948AddrDefault)) {
        g_imuInitAttempted = true;
        g_imuInitialized = icm20948_init(&g_imu, kIcm20948AddrDefault);
    }

    if (probe_sensor_on_boot(kBaroDps310AddrDefault)) {
        g_baroInitAttempted = true;
        g_baroInitialized.store(baro_dps310_init(kBaroDps310AddrDefault),
                                std::memory_order_release);
        if (g_baroInitialized.load(std::memory_order_acquire)) {
            g_baroContinuous = baro_dps310_start_continuous();
        }
    }

    if (!g_gpsInitialized.load(std::memory_order_acquire)) {
        init_gps();
    }
}

// Initialize USB CDC without blocking. Terminal connection is handled
// by rc_os_update() which prints banner on first connect (LL Entry 15).
static void init_usb() {
    stdio_init_all();
    // Disable CR/LF translation for binary MAVLink output.
    // Without this, every 0x0A in a MAVLink frame gets expanded to 0x0D 0x0A,
    // corrupting the binary protocol and causing QGC to fail parsing.
    stdio_set_translate_crlf(&stdio_usb, false);
}

// Fault handlers + MPU + test-mode init. Called from main via init_early_hw.
static void init_fault_recovery() {
    // Confidence gate FIRST — anomalous_boot_init reads .uninitialized_data
    // sentinel + POWMAN_CHIP_RESET. Downstream baro auto-zero gate
    // (init_application) consumes anomalous_boot_verdict().
    rc::anomalous_boot_init();

    // Shared fault handlers + MPU stack guard.
    exception_set_exclusive_handler(HARDFAULT_EXCEPTION, memmanage_fault_handler);
    exception_set_exclusive_handler(MEMMANAGE_EXCEPTION, memmanage_fault_handler);
    mpu_setup_stack_guard(reinterpret_cast<uintptr_t>(&__StackBottom));

    // R-25-exec: latches probe-armed test mode + clears the SRAM magic.
    rc::test_mode_init();
}

static void init_early_hw() {
    init_fault_recovery();

    // On a discrete-RGB pack the onboard LED is one RGB channel, which
    // status_led_init() owns as PWM. Claiming it as SIO here would drive
    // an active-low channel on until PWM takes over.
    if constexpr (!kOnboardLedIsRgbChannel) {
        gpio_init(board::kLedPin);
        gpio_set_dir(board::kLedPin, true);
    }

    // Pack may release a shared peripheral RESET before I2C (no-op on Feather).
    board::board_release_peripheral_reset();

    // K1.4: Force SX1276 NRESET LOW at earliest boot so a chip left transmitting
    // across an ARM watchdog or AIRCR reset returns to Standby immediately.
    if constexpr (board::kRadioAvailable) {
        rc::rf_tx_kill_early_boot_reset(board::kRadioRstPin);
    }

    g_neopixelInitialized = status_led_init() && status_led_ws2812_ready();
    (void)rc::mcu_temp_init();  // always true; ADC enable has no fail return
}

static void init_peripherals() {
    // SPI bus + radio init (before USB per LL Entry 4/12)
    // Optional peripheral: absent FeatherWing detected at init time.
    // Skip pin mux when the pack has no radio (local-logging tracker).
#if defined(ROCKETCHIP_RADIO_OFF)
    g_spiInitialized = false;  // bench build: radio off, AO_Radio stays idle
#else
    if constexpr (board::kRadioAvailable) {
        g_spiInitialized = spi_bus_init();
    } else {
        g_spiInitialized = false;
    }
#endif
    // Radio hardware init moved to AO_Radio_start() — owns its own lifecycle.

    // Calibration storage init (before USB per LL Entry 4/12)
    g_calStorageInitialized = calibration_storage_init();
    calibration_manager_init();
    if (const calibration_store_t* cal = calibration_manager_get(); cal != nullptr) {
        rc::core1_stage_calibration(*cal);
    }

    // Radio config storage init (before USB, same flash-safety rule).
    // Sector scan here. AO_Radio boots on kDefaultRocketRadioConfig (HC1)
    // until G6; it does not read a persisted radio config.
    radio_config_storage_init();

    // USB CDC init (after I2C/flash per LL Entry 4/12). Non-blocking —
    // rc_os_update() handles terminal connect/disconnect and prints boot
    // banner on first connection.
    init_usb();
}

static void init_hardware() {
    init_early_hw();

    // PSRAM init — MUST be before Core 1 launch because psram_init()
    // manipulates QMI registers that control XIP flash execution.
    // Core 1 must not be running from flash during QMI reconfiguration.
    // flash_safe_test also uses flash_safe_execute() which needs
    // multicore_lockout — safe only after Core 1 is launched. So:
    // init + self-test before Core 1, flash-safe test deferred to after.
    if (board::kPsramAvailable) {
        g_psramSize = rc::psram_init(board::kPsramCsPin);
        if (g_psramSize > 0) {
            g_psramSelfTestPassed = rc::psram_self_test(g_psramSize);
        }
    }

    // R-19: PSM reset Core 1 before launch (post-AIRCR wedge fix).
    // See docs/decisions/CORE1_PSM_RESET_BEFORE_LAUNCH.md.
    multicore_reset_core1();
    multicore_launch_core1(core1_entry);
    // Stage 2B: wait for Core 1 to relocate VTOR to SRAM and lock
    // ACCESSCTRL.xip_main.CORE1 = 0 before any Core 0 flash operation runs.
    while (!g_core1LockoutReady.load(std::memory_order_acquire)) {
        sleep_ms(1);
    }

    // Launch abort visual — solid red NeoPixel if flag is latched
    // (e.g. previous boot within same powered session detected a critical
    // fault while ARMED). Power cycle clears the flag; see
    // docs/USER_GUIDE.md "Safety State Model".
    if (rc::flight_director_launch_abort()) {
        status_led_set_mode(WS2812_MODE_SOLID, kColorRed);
        status_led_update();
    }

    // I2C bus init (before USB per LL Entry 4/12), then IMU/baro/GPS.
    // GPS last on the bus (bypass mag at 0x0C before PMTK 0x10).
    {
        const rc::BootSignals& boot = rc::anomalous_boot_signals();
        rc::rc_log("[I2C] POR=%d nonPOR=%d reset=0x%08lx\n",
                   boot.had_por ? 1 : 0,
                   boot.had_any_non_por ? 1 : 0,
                   static_cast<unsigned long>(boot.powman_chip_reset));
        // POWMAN HAD_POR stays set over an AIRCR (fault-handler) reset, so
        // the line above does not show a crash reset. Also print the
        // watchdog reason and the crash record (consumed later by health).
        const volatile rc::CrashRecord& rec = rc::g_crash_record;
        const bool has_rec = (rec.magic == rc::kCrashRecordMagic);
        rc::rc_log("[RESET] wd_reason=0x%lx wd_caused=%d crash_rec=%d crash_reason=%lu cfsr=0x%08lx hfsr=0x%08lx pc=0x%08lx aux=0x%08lx\n",
                   static_cast<unsigned long>(watchdog_hw->reason),
                   watchdog_caused_reboot() ? 1 : 0,
                   has_rec ? 1 : 0,
                   static_cast<unsigned long>(has_rec ? rec.reason : 0U),
                   static_cast<unsigned long>(has_rec ? rec.cfsr : 0U),
                   static_cast<unsigned long>(has_rec ? rec.hfsr : 0U),
                   static_cast<unsigned long>(has_rec ? rec.stacked_pc : 0U),
                   static_cast<unsigned long>(has_rec ? rec.reserved[0] : 0U));
    }
    g_i2cInitialized = i2c_master_init();
    if (g_i2cInitialized) {
        init_sensors();
    }

    // PSRAM flash-safe test deferred to after g_startSensorPhase, where
    // Core 1 has called multicore_lockout_victim_init().

    init_peripherals();
}

// ============================================================================
// Init: RC_OS setup, Core 1 sensor phase start, watchdog enable
// ============================================================================


static void init_rc_os_hooks() {
    rc_os_init();
    rc_os_imu_available = g_imuInitialized;
    rc_os_baro_available = g_baroContinuous;
}

// Initialize PIO safety systems on PIO2
static void init_pio_safety() {
    // Heartbeat watchdog — IRQ-based, no GPIO
    if (!rc::pio_watchdog_init()) {
        DBG_ERROR("PIO watchdog init failed — PIO2 SM unavailable");
    }
    // K1.1: Autonomous RF TX kill watchdog on PIO2 SM3 (claims SM3 explicitly)
    if constexpr (board::kRadioAvailable) {
        if (!rc::rf_tx_kill_init(board::kRadioRstPin)) {
            DBG_ERROR("RF TX kill PIO2 SM3 init failed");
        }
    }
#if defined(ROCKETCHIP_PIO_BACKUP_TIMER_ENABLED)
    // WIP (R-39): unvetted backup deployment timers, opt-in DEV_MODE only.
    if constexpr (board::kPyroAvailable) {
        if (!rc::pio_backup_timer_init(board::kPyroDroguePin, board::kPyroMainPin)) {
            DBG_ERROR("PIO backup timer init failed");
        }
    }
#endif
    // pyro_edge_logger_init() is WIP (WN-274 / rem WB R-14). Do not arm the
    // GPIO IRQ from flight boot until pyro HW is on these pins and a real
    // log consumer exists.
}

// Vehicle: signal Core 1 to start sensor phase + wait for lockout.
// Station/Relay: Core 1 stays idle, init station_idle_tick if RX role.
static void init_core1_role() {
    if constexpr (job::kRole == job::DeviceRole::kVehicle) {
        g_sensorPhaseActive = true;
        g_startSensorPhase.store(true, std::memory_order_release);
        __sev();
        g_i2c_scan_allowed = false;  // LL Entry 23
    } else {
        g_i2c_scan_allowed = true;
        if constexpr (job::kRadioModeRx) {
            rc::station_idle_tick_init();
        }
    }
    // Core 1 always calls lockout_victim_init() before the sensor-phase wait.
    // Station/Relay still run psram_flash_safe_test after this, so every role waits.
    while (!g_core1LockoutReady.load(std::memory_order_acquire)) {
        sleep_ms(1);
    }
}

// Auto-zero baro ground reference, suppressed if anomalous-boot gate
// returned PROBABLY_MID_FLIGHT (re-zero at altitude during an in-flight
// reboot would cause main deploy at the wrong altitude).
static void init_baro_auto_zero() {
    if (!g_baroContinuous) { return; }
    const rc::BootVerdict boot_verdict = rc::anomalous_boot_verdict();
    if (boot_verdict == rc::BootVerdict::kProbablyOnPad) {
        // kBaroCalSamples = 50 at ~31 Hz ≈ 1.6 s (cal_solvers_imu_baro.cpp).
        static constexpr uint32_t kBaroAutoZeroMaxMs = 5000;  // ~3× that window
        calibration_start_baro();
        uint32_t waited_ms = 0;
        while (calibration_is_active() && waited_ms < kBaroAutoZeroMaxMs) {
            sleep_ms(50);
            waited_ms += 50;
        }
        if (calibration_is_active()) {
            calibration_cancel();
            DBG_PRINT("BOOT: auto-zero-baro TIMEOUT after %lu ms — skipped",
                      static_cast<unsigned long>(waited_ms));
            return;
        }
        calibration_reset_state();
        return;
    }
    // PROBABLY_MID_FLIGHT — log so the operator sees baro auto-zero was
    // skipped and the prior ground reference remains in use.
    const rc::BootSignals& sig = rc::anomalous_boot_signals();
    DBG_PRINT("BOOT: auto-zero-baro SUPPRESSED (verdict=%s sentinel=%d "
              "non_por=%d bor=%d prior_uptime_ms=%lu)",
              rc::anomalous_boot_verdict_name(),
              static_cast<int>(sig.sentinel_was_set),
              static_cast<int>(sig.had_any_non_por),
              static_cast<int>(sig.had_bor),
              static_cast<unsigned long>(sig.prior_uptime_ms));
}

static void init_application() {
    init_rc_os_hooks();
    init_core1_role();

    // PSRAM flash-safe test (deferred until Core 1 lockout is ready).
    // Pause Core 1 I2C first — lockout halt does not drain an in-flight
    // transaction (LL 31 / R-17), same wrapping as flight-log flush.
    if (g_psramSize > 0 && g_psramSelfTestPassed) {
        rc::core1_i2c_pause();
        g_psramFlashSafePassed = rc::psram_flash_safe_test();
        i2c_master_abort_and_idle();
        i2c_master_reattach();
        rc::core1_i2c_resume();
    }

    // FSK item 2: read the flash JEDEC ID one time (9Fh in
    // flash_safe_execute). Same Core 1 I2C wrap as the PSRAM test.
    rc::core1_i2c_pause();
    rc::flash_gate_read_jedec();
    i2c_master_abort_and_idle();
    i2c_master_reattach();
    rc::core1_i2c_resume();

    init_baro_auto_zero();

    eskf_runner_init(&rc::kDefaultRocketProfile);

    init_pio_safety();
}

// ============================================================================
// Main Loop Tick Functions
// ============================================================================
// Idle-path helpers. QV_onIdle does not pass a shared nowMs; each
// caller that needs time samples it (e.g. AO_Telemetry_cmd_retry_tick).

// PIO watchdog feed replaces SDK watchdog. The PIO heartbeat is
// the sole health monitor — sets an IRQ flag on timeout, never resets
// the chip. No MCU reset ever without user command.
static void watchdog_kick_tick() {
    rc::pio_watchdog_feed();
}

// ============================================================================
// QF+QV Active Object Infrastructure
//
// Pub-sub subscriber array sized to system-wide signal catalog.
// ============================================================================

static QSubscrList g_subscrList[rc::SIG_AO_MAX];

// QV_onIdle bridge — called from bsp_qv.c when all AO queues are empty.
// Runs watchdog feed and ESKF propagation (seqlock bridge).
//
// watchdog_kick_tick stays here permanently — never an AO.
extern "C" void qv_idle_bridge(void) {
    // The fault_force_* writers in src/safety/fault_inject.cpp check
    // rc::test_mode_active() at entry and no-op on production boots, so
    // g_fault_core0_stall and g_fault_watchdog_skip are always 0 unless
    // test mode is armed. The branches below are dead in production
    // (volatile-load cost is ~2 cycles per idle tick, immaterial).
    extern volatile bool g_fault_core0_stall;
    if (g_fault_core0_stall) { return; }
    extern volatile uint32_t g_fault_watchdog_skip;
    const uint32_t idle_start_us = time_us_32();
    if (g_fault_watchdog_skip > 0) {
        g_fault_watchdog_skip = g_fault_watchdog_skip - 1;
    } else {
        watchdog_kick_tick();
    }

    if (gps_uart_reinit_service() == GpsUartReinitStatus::kFailed) {
        g_gpsInitialized.store(false, std::memory_order_release);
    }

    eskf_runner_tick();

    // Vehicle: service at most ONE pending 256 B SPG1 flash page program OR
    // ONE Idle-only 4 KB sector erase per QV idle turn (AO Commandment IV).
    if constexpr (job::kRole == job::DeviceRole::kVehicle) {
        AO_Logger_service_flash_step();
    }

    // Station: command ACK retry + GPS/MCU-temp poll.
    if constexpr (job::kRadioModeRx) {
        AO_Telemetry_cmd_retry_tick(to_ms_since_boot(get_absolute_time()));
        rc::station_idle_tick();
    }

    diag_stats_msp_tick();

    // R-5 Unit B drain wiring: pump the rc_log ring buffer to USB CDC
    // from the idle path. Non-blocking; the drain has a ring-empty
    // fast-path so most idle passes return immediately without
    // touching TinyUSB (added 2026-05-16 after the empty-ring drain
    // was empirically shown to interfere with Core 1's I2C — see LL
    // Entry 39 / commit message of this fix).
    rc_log_drain_to_cdc();

    diag_stats_idle_work_us(time_us_32() - idle_start_us);

    // WFI: sleep until next interrupt (100Hz QF tick, USB CDC, etc.).
    // Correct QV idle pattern per Samek. Tick functions above run once per
    // idle call, then WFI suspends until next event source fires.
    // Power: ~45mW (WFI) vs ~140mW (busy loop). Significant for ground ops.
    // Previous sleep_ms(1) was a workaround for misdiagnosed OpenOCD
    // interference — WFI is safe with USB CDC (USB IRQs wake the core).
    __wfi();
}

// ============================================================================
// Active Object startup
//
// Start-call order is not highest-first. Priority numbers are in the start calls.
// Roles mask which AOs run — see job::DeviceRole gating.
// ============================================================================

static void start_active_objects() {
    // FD=9 (top: phase transitions feed every consumer), Radio=8 (hardware),
    // RfManager=7 (consumes SIG_RADIO_RX, gates station TX — between Radio
    // and HealthMon so it drains same cooperative pass as Radio's posts),
    // HealthMon=6, Notify=5, Logger=4, Telem=3, LED=2, RCOS=1.
    // FD=9 so RfManager can sit at 7 (between Radio and HealthMon).
    AO_Radio_start(8U, g_spiInitialized);  // 100Hz — owns radio hardware init
    if constexpr (job::kRole == job::DeviceRole::kVehicle) {
        AO_FlightDirector_start(9U); // 100Hz — top priority; station has no FD
    } else {
        // Station/Relay have no FlightDirector; mark ground kIdle once past
        // early boot so fault handlers capture CrashRecord and reset cleanly.
        rc::flight_phase_observable_set(rc::FlightPhase::kIdle);
    }
    // HealthMonitor on every role with a health pipeline. Station uses
    // job.h capability masks so unused sensors report kHealthAbsent.
    // Relay stays out — link-layer only.
    if constexpr (job::kRole != job::DeviceRole::kRelay) {
        AO_HealthMonitor_start(6U);  // 10Hz — between FD and Notify
    }
    // AO_RfManager: link health (TRACK/LQ) for dash + pre-arm. Not TX gating.
    if constexpr (job::kRole != job::DeviceRole::kRelay) {
        uint32_t nav_ms = 1000U / rc::kDefaultRocketRadioConfig.nav_rate_hz;
        if (nav_ms == 0U) {
            nav_ms = 100U;
        }
        rc::AO_RfManager_start(7U, nav_ms);
    }
    AO_Notify_start(5U);             // 33Hz — intent hub, every role
    if constexpr (job::kRole == job::DeviceRole::kVehicle) {
        // Format 3 CCSDS flight logger (zero PSRAM dependency).
        AO_Logger_start(4U);
    }
    if constexpr (job::kRole != job::DeviceRole::kRelay) {
        AO_Telemetry_start(3U);      // 100Hz MAC poll (Vehicle + Station, not Relay)
    }
    // One chain writer. Station/relay patterns arrive as notify intents.
    AO_LedEngine_start(2U);
    AO_RCOS_start(1U);              // 20Hz — CLI/dashboard, all roles
}

// ============================================================================
// Main
// ============================================================================

int main() {
    init_hardware();
    init_application();

    // --- QF+QV Active Object initialization ---
    QF_init();
    QActive_psInit(g_subscrList, Q_DIM(g_subscrList));

    start_active_objects();

    // QF_run() replaces while(true) — never returns.
    // QV cooperative scheduler dispatches AOs, calls QV_onIdle() (which runs
    // the bridge tick functions) when all queues are empty.
    return static_cast<int>(QF_run());
}
