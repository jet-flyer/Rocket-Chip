// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// CLI hardware status, boot summary, and preflight displays.

#include "cli/cli_hw_status.h"
#include "cli/rc_os_commands.h"

#include "active_objects/ao_led_engine.h"
#include "active_objects/ao_logger.h"
#include "active_objects/ao_radio.h"
#include "active_objects/ao_rcos.h"
#include "active_objects/ao_telemetry.h"
#include "core1/sensor_core1.h"
#include "drivers/gps_pa1010d.h"
#include "drivers/i2c_master.h"
#include "drivers/icm20948_fs.h"
#include "drivers/sx1276_lora.h"
#include "drivers/status_led.h"
#include "flight_director/flight_director.h"
#include "flight_director/go_nogo_checks.h"
#include "flight_director/mission_profile.h"
#include "flight_director/mission_profile_data.h"
#include "fusion/eskf_runner.h"
#include "logging/flight_log_layout.h"
#include "logging/flight_table.h"
#include "logging/psram_init.h"
#include "logging/ring_buffer.h"
#include "rocketchip/board.h"
#include "rocketchip/board_expected_hw_gen.h"
#include "rocketchip/i2c_strap.h"
#include "rocketchip/job.h"
#include "rocketchip/psram_check_policy.h"
#include "rocketchip/sensor_check_policy.h"
#include "rocketchip/rc_log.h"
#include "rocketchip/sensor_seqlock.h"
#include "rocketchip/shared_state.h"
#include "rocketchip/station_output_mode.h"
#include "rocketchip/version.h"
#include "safety/anomalous_boot.h"
#include "safety/health_monitor.h"
#include "starcom_adapt/rc_sdu_codecs.h"
#include "starcom_adapt/sc_air.h"

#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"
#include "pico/time.h"

static constexpr double kGpsCoordScale = 1e7;
static constexpr uint8_t kDlpfCfgMask = 0x07U;

// ============================================================================
// Hardware Status ('b' key and boot banner)
// ============================================================================

static const char* get_device_name(uint8_t addr) {
    switch (addr) {
        case kI2cAddrIcm20948:  return "ICM-20948";
        case kI2cAddrAk09916:   return "AK09916 (mag)";
        case kI2cAddrDps310:    return "DPS310";
        case kI2cAddrPa1010d:   return "PA1010D GPS";
        case kI2cAddrIcm20948Alt: return "ICM-20948 (AD0=LOW)";
        case kI2cAddrDps310Alt:   return "DPS310 (alt)";
        default:                 return "Unknown";
    }
}

void cli_print_i2c_scan() {
    constexpr uint8_t kScanStart = 0x08;  // I2C spec reserved 0000xxx
    constexpr uint8_t kScanEnd = 0x78;    // reserved 1111xxx
    rc::rc_log("I2C bus scan:\n");
    rc::rc_log("  Instance: I2C%d\n", I2C_MASTER_INSTANCE == i2c0 ? 0 : 1);
    rc::rc_log("  SDA=GPIO%d (state=%d), SCL=GPIO%d (state=%d)\n",
               kI2cMasterSdaPin, static_cast<int>(gpio_get(kI2cMasterSdaPin)),
               kI2cMasterSclPin, static_cast<int>(gpio_get(kI2cMasterSclPin)));
    rc::rc_log("  Configured freq: %lu Hz\n",
               static_cast<unsigned long>(kI2cMasterFreqHz));
    int found = 0;
    for (uint8_t addr = kScanStart; addr < kScanEnd; addr++) {
        if (addr != kI2cAddrPa1010d) {
            if (i2c_master_probe(addr, kI2cMasterDefaultTimeoutUs)) {
                rc::rc_log("  0x%02X (%s)\n", addr, get_device_name(addr));
                found++;
            }
        }
    }
    if (found == 0) {
        rc::rc_log("  No devices found\n");
    } else {
        rc::rc_log("  %d device(s) found\n", found);
    }
}

static void hw_validate_i2c_devices() {
    if (g_i2c_scan_allowed) {
        static constexpr uint8_t kExpected[] = {
            kI2cAddrAk09916,
            kI2cAddrIcm20948,
            kI2cAddrDps310,
        };
        int found_count = 0;
        for (const auto& addr : kExpected) {
            bool found = i2c_master_probe(addr, kI2cMasterDefaultTimeoutUs);
            rc::rc_log("[----] I2C 0x%02X (%s): %s\n",
                   addr, get_device_name(addr),
                   found ? "FOUND" : "NOT FOUND");
            if (found) {
                found_count++;
            }
        }
        rc::rc_log("[INFO] Sensors found: %d/%zu expected\n",
               found_count, sizeof(kExpected) / sizeof(kExpected[0]));
    } else {
        rc::rc_log("[INFO] I2C probe skipped (Core 1 owns bus)\n");
    }
}

static void print_imu_status() {
    if (g_imuInitialized) {
        rc::rc_log("[PASS] ICM-20948 init (WHO_AM_I=0xEA)\n");
        rc::rc_log("  IMU FS: accel=%ug gyro=%u dps\n",
               static_cast<unsigned>(icm20948_fs::accel_range_g(g_imu.accel_fs)),
               static_cast<unsigned>(icm20948_fs::gyro_range_dps(g_imu.gyro_fs)));
        rc::rc_log("[%s] AK09916 magnetometer %s\n",
               g_imu.mag_initialized ? "PASS" : "WARN",
               g_imu.mag_initialized ? "ready" : "not ready");

        uint8_t accel_cfg = 0;
        uint8_t gyro_cfg1 = 0;
        uint8_t gyro_div = 0;
        // After Core 1 launch the vehicle sets g_i2c_scan_allowed false
        // (LL 23). Do not icm20948_read* on g_imu while Core 1 owns the bus.
        if (!g_i2c_scan_allowed) {
            rc::rc_log("  IMU config: not re-read (Core 1 owns bus)\n");
        } else if (icm20948_read_config_registers(&g_imu, &accel_cfg, &gyro_cfg1, &gyro_div)) {
            uint8_t accel_dlpf = (accel_cfg >> 3) & kDlpfCfgMask;
            bool accel_dlpf_en  = (accel_cfg & 0x01U) != 0;
            uint8_t gyro_dlpf  = (gyro_cfg1 >> 3) & kDlpfCfgMask;
            bool gyro_dlpf_en   = (gyro_cfg1 & 0x01U) != 0;
            rc::rc_log("  IMU config: accelDLPF=%u(%s) gyroDLPF=%u(%s) gyroDiv=%u\n",
                   accel_dlpf, accel_dlpf_en ? "on" : "off",
                   gyro_dlpf, gyro_dlpf_en ? "on" : "off",
                   gyro_div);
        }
        return;
    }
    const rc::SensorCheck chk = rc::sensor_boot_check(
        rc::board_expected_hw().imu, g_imuInitAttempted, false);
    if (chk == rc::SensorCheck::kFail) {
        rc::rc_log(g_imuInitAttempted
                       ? "[FAIL] ICM-20948 init failed\n"
                       : "[FAIL] ICM-20948 not detected (required)\n");
    } else {
        rc::rc_log("[N/A ] ICM-20948 not installed\n");
    }
}

static void print_baro_status() {
    if (g_baroInitialized.load(std::memory_order_acquire) && g_baroContinuous) {
        rc::rc_log("[PASS] DPS310 init OK, continuous mode active\n");
        return;
    }
    if (g_baroInitialized.load(std::memory_order_acquire)) {
        rc::rc_log("[WARN] DPS310 init OK, continuous mode failed\n");
        return;
    }
    const rc::SensorCheck chk = rc::sensor_boot_check(
        rc::board_expected_hw().baro, g_baroInitAttempted, false);
    if (chk == rc::SensorCheck::kFail) {
        rc::rc_log(g_baroInitAttempted
                       ? "[FAIL] DPS310 init failed\n"
                       : "[FAIL] DPS310 not detected (required)\n");
    } else {
        rc::rc_log("[N/A ] DPS310 not installed\n");
    }
}

static void print_gps_status() {
    if (g_gpsInitialized.load(std::memory_order_acquire)) {
        rc::rc_log(g_gpsTransport == GPS_TRANSPORT_UART
                   ? "[PASS] GPS init (UART on GPIO0/1, 57600 baud)\n"
                   : "[PASS] GPS init (I2C at 0x10, 500us settling delay)\n");
        if (g_gpsTransport == GPS_TRANSPORT_UART && gps_pa1010d_ready()) {
            rc::rc_log("[PASS] GPS I2C sidecar (0x10, UART remains flight GPS)\n");
        }
    } else {
        const rc::SensorCheck chk = rc::sensor_boot_check(
            rc::board_expected_hw().gps, g_gpsInitAttempted, false);
        if (chk == rc::SensorCheck::kFail) {
            rc::rc_log(g_gpsInitAttempted
                           ? "[FAIL] GPS init failed\n"
                           : "[FAIL] GPS not detected (required)\n");
        } else {
            rc::rc_log("[N/A ] GPS not installed\n");
        }
    }

    // Early gps_pa1010d_init runs before CDC; print the captured PMTK /
    // window-hit / reboot status and last non-probe I2C abort source + target.
    char gps_dbg[96] = { 0 };
    gps_pa1010d_get_debug_status(gps_dbg, sizeof(gps_dbg));
    rc::rc_log("[DBG ] GPS early-init: %s  i2c_abrt=0x%08lx@0x%02x\n",
               gps_dbg,
               static_cast<unsigned long>(i2c_master_last_abort_source()),
               static_cast<unsigned>(i2c_master_last_abort_addr()));
}

static void hw_validate_sensors() {
    print_imu_status();
    print_baro_status();
    print_gps_status();
}

// Same predicate as the boot count (rc::psram_check).
static rc::PsramCheck psram_boot_check() {
    return rc::psram_check(board::kPsramAvailable, g_psramSize,
                           g_psramSelfTestPassed, g_psramFlashSafePassed);
}

static void print_psram_status() {
    if constexpr (!board::kPsramAvailable) {
        rc::rc_log("[----] PSRAM: not fitted on this board\n");
        return;
    }
    if (g_psramSize > 0) {
        rc::rc_log("[%s] PSRAM: %luMB at 0x%08lX",
               g_psramSelfTestPassed ? "PASS" : "FAIL",
               (unsigned long)(g_psramSize / (1024 * 1024)),
               (unsigned long)rc::kPsramCachedBase);
        if (g_psramSelfTestPassed) {
            rc::rc_log(" self-test OK");
        } else {
            rc::rc_log(" self-test FAIL");
        }
        if (g_psramFlashSafePassed) {
            rc::rc_log(", flash-safe OK\n");
        } else {
            rc::rc_log(", flash-safe %s\n",
                   g_psramSelfTestPassed ? "FAIL" : "skipped");
        }
    } else {
        rc::rc_log("[----] PSRAM: not detected (GPIO %d)\n",
               board::kPsramCsPin);
    }
}

static void print_logging_status() {
    if (AO_Logger_is_initialized()) {
        bool is_psram = (g_psramSize > 0 && g_psramSelfTestPassed &&
                         g_psramFlashSafePassed);
        // 50 Hz logger tick / boxcar ratio (4 PSRAM -> 12.5 Hz, 8 SRAM -> 6.25 Hz).
        const char* rate_str = is_psram ? "12.5Hz" : "6.25Hz";
        const rc::RingBuffer* ring = AO_Logger_get_ring();
        rc::rc_log("[PASS] Logging: %s ring, %s, %lu frames capacity, %lu stored\n",
               is_psram ? "PSRAM" : "SRAM",
               rate_str,
               (unsigned long)rc::ring_capacity_frames(ring),
               (unsigned long)rc::ring_stored_count(ring));
    } else {
        rc::rc_log("[----] Logging: not initialized\n");
    }
}

static void print_flash_status() {
    const rc::FlightTableState* ft = AO_Logger_get_flight_table();
    if (ft->loaded) {
        uint32_t n_flights = rc::flight_table_count(ft);
        float used_pct = rc::flight_table_used_pct(ft);
        uint32_t free_sectors = rc::flight_table_capacity_sectors() -
                               rc::flight_table_used_sectors(ft);
        uint32_t free_mb = (free_sectors * rc::kFlashSectorSize) / (1024U * 1024U);
        rc::rc_log("[PASS] Flash: %.1f%% used (%lu flights, %luMB free)\n",
               static_cast<double>(used_pct),
               (unsigned long)n_flights,
               (unsigned long)free_mb);
    } else {
        rc::rc_log("[INFO] Flash: flight table empty (fresh)\n");
    }
}

static void print_gps_status_boot() {
    if (g_bestGpsValid.load(std::memory_order_acquire)) {
        rc::rc_log("  Best GPS: Fix=%u Sats=%u HDOP=%.2f\n",
               g_bestGpsFix.fix_type, g_bestGpsFix.satellites,
               (double)g_bestGpsFix.hdop);
        rc::rc_log("            %.7f, %.7f, %.1f m MSL\n",
               g_bestGpsFix.lat_1e7 / kGpsCoordScale,
               g_bestGpsFix.lon_1e7 / kGpsCoordScale,
               (double)g_bestGpsFix.alt_msl_m);
    } else if (g_gpsInitialized.load(std::memory_order_acquire)) {
        rc::rc_log("  Best GPS: no fix acquired yet\n");
    }

    const gps_session_stats_t* gps_sess = eskf_runner_get_gps_session();
    if (gps_sess->gps_updates > 0) {
        rc::rc_log("  GPS session: %lu updates, max_dist=%.1fm, last_dist=%.1fm\n",
               (unsigned long)gps_sess->gps_updates,
               (double)gps_sess->max_dist_from_origin_m,
               (double)gps_sess->last_dist_from_origin_m);
        rc::rc_log("              last_pos N=%.1f E=%.1f m  gNIS=[%.2f, %.2f]\n",
               (double)gps_sess->last_pos_n_m,
               (double)gps_sess->last_pos_e_m,
               (double)gps_sess->min_gps_nis,
               (double)gps_sess->max_gps_nis);
    }
}

// Status LED line: named for what the pack fits; nothing on a pack with no
// status LED. The onboard LED line is skipped when it is an RGB channel.
static void print_led_hw_status() {
    if constexpr (!kOnboardLedIsRgbChannel) {
        rc::rc_log("[PASS] Onboard LED GPIO initialized (pin %d, %s)\n",
               board::kLedPin, board::kLedActiveHigh ? "active-high" : "active-low");
    }
    if constexpr (kStatusLedKind == rc::StatusLedKind::kWs2812) {
        rc::rc_log("[%s] NeoPixel PIO initialized (pin %d)\n",
               status_led_ready() ? "PASS" : "FAIL", board::kNeoPixelPin);
    } else if constexpr (kStatusLedKind == rc::StatusLedKind::kDiscreteRgb) {
        rc::rc_log("[%s] RGB status LED PWM initialized (R=%d G=%d B=%d, %s)\n",
               status_led_ready() ? "PASS" : "FAIL",
               board::kLedRedPin, board::kLedGreenPin, board::kLedBluePin,
               board::kLedRgbActiveLow ? "active-low" : "active-high");
    }
}

#if !defined(ROCKETCHIP_RADIO_OFF)
static void print_radio_boot_line(const RadioAoState* rs) {
    const int8_t pa_dbm = sx1276_core_read_tx_power_dbm(&rs->radio.core);
    const uint8_t ocp = sx1276_core_read_ocp_reg(&rs->radio.core);
    const unsigned long freq_khz = static_cast<unsigned long>(sx1276_default_carrier_hz() / 1000U);
    const unsigned sf = static_cast<unsigned>(rs->runtime_config.spreading_factor);
    const unsigned imax = static_cast<unsigned>(sx1276::ocp_imax_ma(ocp));
    if (pa_dbm == -1 || pa_dbm == -2) {
        rc::rc_log("[PASS] Radio: RFM95W LoRa %lu kHz SF%u PA %s OCP=0x%02x Imax=%u mA (CS=%d RST=%d IRQ=%d)\n",
                   freq_khz, sf,
                   (pa_dbm == -1) ? "unread" : "unverified",
                   static_cast<unsigned>(ocp), imax,
                   board::kRadioCsPin, board::kRadioRstPin,
                   board::kRadioIrqPin);
        return;
    }
    rc::rc_log("[PASS] Radio: RFM95W LoRa %lu kHz SF%u %d dBm (reg) OCP=0x%02x Imax=%u mA (CS=%d RST=%d IRQ=%d)\n",
               freq_khz, sf,
               static_cast<int>(pa_dbm),
               static_cast<unsigned>(ocp), imax,
               board::kRadioCsPin, board::kRadioRstPin,
               board::kRadioIrqPin);
}
#endif

void cli_print_hw_status() {
    rc::rc_log("\n=== Hardware Status ===\n");
    rc::rc_log("  Build: %s %s %s (%s %s)\n",
           kVersionString, kBuildConfig, kBuildIdentity, __DATE__, __TIME__);

    rc::rc_log("[PASS] Build + boot (you're reading this)\n");
    print_led_hw_status();
    rc::rc_log("[PASS] USB CDC connected\n");

    uint32_t ts = time_us_32();
    rc::rc_log("[%s] Debug macros functional (timestamp=%lu us)\n",
           ts > 0 ? "PASS" : "FAIL", (unsigned long)ts);

    if (g_i2cInitialized) {
        rc::rc_log("[PASS] I2C bus initialized at %lukHz (SDA=%d, SCL=%d)\n",
               (unsigned long)(kI2cMasterFreqHz / 1000), kI2cMasterSdaPin,
               kI2cMasterSclPin);
    } else {
        rc::rc_log("[FAIL] I2C bus failed to initialize\n");
    }

    hw_validate_i2c_devices();
    hw_validate_sensors();

#if defined(ROCKETCHIP_RADIO_OFF)
    cli_print_radio_disabled_by_build();
#else
    if (AO_Radio_get_state()->initialized) {
        print_radio_boot_line(AO_Radio_get_state());
        if constexpr (job::kRadioModeRx) {
            auto mode = AO_RCOS_get_output_mode();
            const char* mode_name = (mode == StationOutputMode::kAnsi) ? "ANSI dashboard" :
                                    (mode == StationOutputMode::kCsv)  ? "CSV" : "MAVLink";
            rc::rc_log("[MODE] RX — %s output ('m' to cycle)\n", mode_name);
        } else {
            rc::rc_log("[MODE] TX CCSDS %dB%s\n",
                   static_cast<int>(6U + rc::kNavSduUserBytes),
                   AO_Telemetry_get_mavlink_output() ? " + USB MAVLink" : "");
        }
    } else if (g_spiInitialized) {
        const Sx1276LoRa* radio = &AO_Radio_get_state()->radio;
        if (radio->core.chip_present && !radio->core.reg_write_ok) {
            rc::rc_log("[----] Radio: config read-back failed\n");
        } else {
            rc::rc_log("[----] Radio: not detected (module unpopulated?)\n");
        }
    }
#endif

    print_psram_status();
    print_logging_status();
    print_flash_status();
    print_gps_status_boot();

    rc::rc_log("=== Status Complete ===\n\n");
}

// ============================================================================
// Boot Banner
// ============================================================================

// Count HW init pass/fail for boot summary
static void count_hw_checks(uint8_t& pass, uint8_t& fail) {
    pass = 0;
    fail = 0;
    auto check = [&](bool ok) { if (ok) { ++pass; } else { ++fail; } };
    check(true);                                    // Build + boot
    if constexpr (!kOnboardLedIsRgbChannel) {
        check(true);                                // Onboard LED GPIO
    }
    if constexpr (rc::status_led_counted(kStatusLedKind)) {
        check(status_led_ready());                  // NeoPixel or RGB LED
    }
    check(true);                                    // USB CDC
    check(time_us_32() > 0);                        // Debug macros
    check(g_i2cInitialized);                        // I2C bus
    // Sensors: derived from scripts/ci/board_profiles.json (R-36).
    // Required parts fail when missing even if unattempted; absent/expected stay uncounted.
    constexpr rc::BoardExpectedHw exp = rc::board_expected_hw();
    auto check_sensor = [&](rc::SensorExpectation expect, bool attempted, bool initialized) {
        const rc::SensorCheck r = rc::sensor_boot_check(expect, attempted, initialized);
        if (r == rc::SensorCheck::kPass) { ++pass; }
        else if (r == rc::SensorCheck::kFail) { ++fail; }
    };
    check_sensor(exp.imu, g_imuInitAttempted, g_imuInitialized);
    check_sensor(exp.baro, g_baroInitAttempted,
                 g_baroInitialized.load(std::memory_order_acquire));
    check_sensor(exp.gps, g_gpsInitAttempted,
                 g_gpsInitialized.load(std::memory_order_acquire));
    // Same predicate as print_hw_failures: radio only if SPI came up.
    if (g_spiInitialized) {
        check(AO_Radio_get_state()->initialized);
    }
    // PSRAM: counted only when the pack fits it (rc::psram_check).
    const rc::PsramCheck psram = psram_boot_check();
    if (psram != rc::PsramCheck::kNotCounted) {
        check(psram == rc::PsramCheck::kPass);
    }
    check(true);                                    // Logging
    check(true);                                    // Flash
}

// FAIL if probed and failed, or if required by board profile and missing.
static void print_hw_failures() {
    if constexpr (rc::status_led_counted(kStatusLedKind)) {
        if (!status_led_ready()) {
            rc::rc_log("  [FAIL] %s\n", rc::status_led_label(kStatusLedKind));
        }
    }
    if (!g_i2cInitialized)      { rc::rc_log("  [FAIL] I2C bus\n"); }
    constexpr rc::BoardExpectedHw exp = rc::board_expected_hw();
    if (rc::sensor_boot_check(exp.imu, g_imuInitAttempted, g_imuInitialized) ==
        rc::SensorCheck::kFail) {
        rc::rc_log("  [FAIL] ICM-20948 IMU%s\n",
                   g_imuInitAttempted ? "" : " (missing)");
    }
    const bool baro_ok = g_baroInitialized.load(std::memory_order_acquire);
    if (rc::sensor_boot_check(exp.baro, g_baroInitAttempted, baro_ok) ==
        rc::SensorCheck::kFail) {
        rc::rc_log("  [FAIL] DPS310 barometer%s\n",
                   g_baroInitAttempted ? "" : " (missing)");
    }
    const bool gps_ok = g_gpsInitialized.load(std::memory_order_acquire);
    if (rc::sensor_boot_check(exp.gps, g_gpsInitAttempted, gps_ok) ==
        rc::SensorCheck::kFail) {
        rc::rc_log("  [FAIL] GPS%s\n", g_gpsInitAttempted ? "" : " (missing)");
    }
    if (!AO_Radio_get_state()->initialized && g_spiInitialized) {
        rc::rc_log("  [FAIL] Radio\n");
    }
    if (psram_boot_check() == rc::PsramCheck::kFail) {
        rc::rc_log("  [FAIL] PSRAM\n");
    }
}

// Compact boot summary — auto-printed on terminal connect.
void cli_print_boot_summary() {
    const rc::BootSignals& boot = rc::anomalous_boot_signals();
    rc::rc_log("[I2C] POR=%d nonPOR=%d reset=0x%08lx\n",
               boot.had_por ? 1 : 0,
               boot.had_any_non_por ? 1 : 0,
               static_cast<unsigned long>(boot.powman_chip_reset));
    const i2c_quiesce_trace_t q = i2c_master_quiesce_trace();
    if (q.magic == kI2cQuiesceMagic) {
        rc::rc_log("[I2C] last_quiesce via=%lu count=%lu\n",
                   static_cast<unsigned long>(q.via),
                   static_cast<unsigned long>(q.count));
    } else {
        rc::rc_log("[I2C] last_quiesce via=0 count=0\n");
    }
    uint8_t pass = 0;
    uint8_t fail = 0;
    count_hw_checks(pass, fail);
    uint8_t total = pass + fail;

    rc::rc_log("\n");
    rc::rc_log("==============================================\n");
    rc::rc_log("  RocketChip %s %s-%s\n",
           kVersionString, kBuildConfig, kGitHash);
    rc::rc_log("  Air: %s\n", rc::kAirDialect);
    {
        const StarcomLinkStatus sc = AO_Telemetry_get_starcom_link();
        if (sc.on) {
            static const char* kMacMode = "ILTA";
            const char mc =
                (sc.mac_mode < 4) ? kMacMode[sc.mac_mode] : '?';
            const bool copp_sync = sc.peer_plcw && (sc.mac_mode == 3U);
            rc::rc_log("  COP-P: %s  N(R)=%u V(S)=%u V(R)=%u  MAC %c/s%u%s\n",
                       copp_sync ? "sync" : "waiting peer PLCW",
                       static_cast<unsigned>(sc.nn_r),
                       static_cast<unsigned>(sc.v_s),
                       static_cast<unsigned>(sc.farm_vr),
                       mc, static_cast<unsigned>(sc.mac_state),
                       sc.nav_sdu ? "  nav" : "");
        }
    }
    rc::rc_log("  Board: %s\n", board::kBoardName);
    rc::rc_log("  Profile: %s  Uptime: %lus\n",
           rc::kDefaultRocketProfile.name,
           (unsigned long)(to_ms_since_boot(get_absolute_time()) / 1000));
    rc::rc_log("==============================================\n");
#if defined(ROCKETCHIP_RADIO_OFF)
    cli_print_radio_disabled_by_build();
#endif

    if (rc::flight_director_launch_abort()) {
        rc::rc_log("[WARN] LAUNCH ABORT — power cycle required to clear\n");
    }

    if (fail == 0) {
        rc::rc_log("Hardware: %u/%u OK\n", pass, total);
    } else {
        rc::rc_log("Hardware: %u/%u OK (%u FAIL)\n", pass, total, fail);
        print_hw_failures();
    }

    // Flash summary
    rc::FlightTableState* ft = AO_Logger_get_flight_table_mut();
    if (ft != nullptr && ft->loaded) {
        uint32_t count = rc::flight_table_count(ft);
        uint32_t used_sectors = ft->table.next_free_sector - rc::kFlightLogStart / rc::kFlashSectorSize;
        uint32_t pct = (used_sectors * 100) / rc::kFlightLogSectors;
        rc::rc_log("Flash: %lu flights, %lu%% used\n",
               (unsigned long)count, (unsigned long)pct);
    }
}

// Full boot status — 'b' key / connect banner.
void cli_print_boot_status() {
    cli_print_boot_summary();
    rc::rc_log("\n");
    cli_print_hw_status();
}

// ============================================================================
// Preflight Go/No-Go Poll
// ============================================================================
// ARM uses go_nogo_evaluate().all_go. This screen prints that poll so the
// operator sees the same stations. MCU temp / CRITICAL are extra — not ARM.

static const char* health_level_str(rc::HealthLevel level) {
    switch (level) {
        case rc::kHealthOk:       return "GO";
        case rc::kHealthDegraded: return "DEGRADED";
        case rc::kHealthFault:    return "FAULT";
        case rc::kHealthAbsent:   return "ABSENT";
        default:                  return "?";
    }
}

static void preflight_print_mcu_and_critical(const rc::HealthState* hs) {
    // MCU die temp — separate field, not in the primary health row.
    shared_sensor_data_t snap{};
    if (!seqlock_read(&g_sensorSeqlock, &snap)) {
        rc::rc_log("MCU temp: --- (seqlock)\n");
    } else if (hs->mcu == rc::kHealthAbsent ||
        snap.mcu_die_temp_c < rc::kMcuTempAbsentBelowC) {
        rc::rc_log("MCU temp: --- (sensor not ready)\n");
    } else {
        rc::rc_log("MCU temp: %s  %.1fC\n",
               health_level_str(hs->mcu),
               static_cast<double>(snap.mcu_die_temp_c));
    }

    // Critical flags: loud operator attention. Does not auto-abort.
    if (hs->critical != 0) {
        rc::rc_log("CRITICAL: ");
        if (hs->critical & rc::kHealthCriticalMcu) {
            rc::rc_log("MCU>=%.0fC ", static_cast<double>(rc::kMcuTempSafeModeC));
        }
        rc::rc_log(" (manual abort recommended)\n");
    }
}

void cli_print_preflight() {
    const rc::HealthState* hs = rc::health_monitor_get_state();

    rc::GoNoGoInput gng{};
    rc::health_monitor_fill_go_nogo(&gng);
    rc::GoNoGoResult gng_result = rc::go_nogo_evaluate(gng);

    rc::rc_log("\n=== PREFLIGHT ===\n");
    for (uint8_t i = 0; i < gng_result.num_checks; ++i) {
        const rc::GoNoGoCheck& c = gng_result.checks[i];
        rc::rc_log("T%u %-10s %s\n",
                   static_cast<unsigned>(c.tier), c.name, c.reason);
    }
    preflight_print_mcu_and_critical(hs);

    if constexpr (!job::kRadioModeRx) {
        if (rc::kDefaultRocketProfile.usb_arm_inhibit) {
#if !defined(ROCKETCHIP_DEV_MODE)
            if (stdio_usb_connected()) {
                rc::rc_log("USB_ARM_INH ON (USB ARM refused)\n");
            }
#else
            rc::rc_log("USB_ARM_INH ON (field image only; DEV_MODE desk allows USB ARM)\n");
#endif
        }
    }

    rc::rc_log("----------------\n");
    rc::rc_log("VERDICT:  %s\n", gng_result.all_go ? "GO" : "NO-GO");
}
