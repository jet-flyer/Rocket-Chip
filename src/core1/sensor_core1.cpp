// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Core 1 sensor loop — high-rate sampling + seqlock publish
// All functions are static except core1_entry() which is the public
// interface.
// Core 1 owns I2C during sensor phase. Core 0 must NOT call icm20948_*()
// or baro_dps310_*() unless g_core1I2CPaused == true.

#include "core1/sensor_core1.h"

#include "rocketchip/sensor_seqlock.h"
#include "rocketchip/job.h"
#include "safety/fault_protection.h"
#include "safety/crash_record.h"
#include "pico/stdlib.h"
#include "pico/time.h"
#include "hardware/sync.h"
#include "hardware/structs/mpu.h"
#include "drivers/i2c_master.h"
#include "drivers/icm20948.h"
#include "drivers/icm20948_fs.h"
#include "drivers/icm20948_regs.h"
#include "core1/imu_recover_policy.h"
#include "drivers/baro_dps310.h"
#include "drivers/gps_pa1010d.h"
#include "drivers/gps_uart.h"
#include "drivers/mcu_temp.h"
#include "fusion/eskf_runner.h"
#include "calibration/calibration_manager.h"
#include "rocketchip/shared_state.h"
#include "math/quat.h"

#include <math.h>
#include <string.h>

// ============================================================================
// Constants (Core 1 private)
// ============================================================================

// Core 1 sensor loop timing
static constexpr uint32_t kCore1TargetCycleUs = 1000;           // ~1kHz target
static constexpr uint32_t kCore1BaroDivider = 32;               // Baro at ~31Hz (DPS310 continuous = 32 SPS)
static constexpr uint32_t kCore1GpsDivider = 100;               // GPS poll ~10Hz; I2C backend rate-limits
static constexpr uint32_t kCore1McuTempDivider = 1000;          // MCU temp at ~1Hz (Stage 16C IVP-142a)
static constexpr uint32_t kGpsMinIntervalUs = 2000;             // Caller debounce; backend owns slave timing
static constexpr uint32_t kCore1CalFeedDivider = 10;            // Cal feed at ~100Hz
static constexpr uint32_t kCore1ConsecFailBusRecover = 10;      // I2C bus recovery threshold (baro, zero-reject)
static constexpr uint32_t kCore1ConsecFailDevReset = 50;        // Baro re-init threshold (IMU: imu_recover_policy.h)
static constexpr uint32_t kBaroMaxReinitAttempts = 3;           // Max baro re-inits before declaring dead
// Pad/1g gravity-floor heuristic (9.8 * cos(72 deg) = 3.0 m/s^2).
// Free-fall/coast can be below this; the body still treats it as IMU death.
static constexpr float kAccelMinHealthyMag = 3.0F;

// kCore1PauseAckMaxMs stays in main.cpp — used by Core 0 wait loop, not Core 1.

// GPS coordinate bounds (WGS-84)
static constexpr double kLatMaxDeg  =  90.0;
static constexpr double kLatMinDeg  = -90.0;
static constexpr double kLonMaxDeg  = 180.0;
static constexpr double kLonMinDeg  = -180.0;
static constexpr double kGpsCoordScale = 1e7;                   // Degrees to 1e-7 degree integers

// GPS staleness watchdog
static constexpr uint32_t kGpsStalenessTimeoutUs = 10000000;    // 10s

// ============================================================================
// Cross-Core Globals (written by Core 1, read by Core 0)
// ============================================================================

static best_gps_fix_t g_bestGpsFix = {};
static std::atomic<uint32_t> g_bestGpsSeq{0};
std::atomic<bool> g_bestGpsValid{false};
i2c_gps_sidecar_t g_i2cGpsSidecar = {};
static uint32_t g_imuZeroRejectCount = 0;
static uint32_t g_imuZeroConsec = 0;

uint32_t core1_imu_zero_reject_count() {
    return g_imuZeroRejectCount;
}

static uint32_t g_imuReinitCount = 0;
static uint32_t g_imuLastReinitUs = 0;
static bool g_imuReinitTried = false;

uint32_t core1_imu_reinit_count() {
    return g_imuReinitCount;
}

rc::core1::RawImuRing  g_rawImuRing{};
rc::core1::RawBaroRing g_rawBaroRing{};
rc::core1::RawMagRing  g_rawMagRing{};

static std::atomic<uint32_t> g_fifoOverflowCount{0U};
static std::atomic<uint32_t> g_accelOverrangeCount{0U};
static std::atomic<uint32_t> g_gyroOverrangeCount{0U};
static std::atomic<bool>     g_imuFifoActive{false};
static uint16_t g_rawImuSeq = 0U;
static uint8_t  g_fifoMagDiv = 0U;

bool core1_imu_fifo_active() {
    return g_imuFifoActive.load(std::memory_order_acquire);
}

uint32_t core1_fifo_overflow_count() {
    return g_fifoOverflowCount.load(std::memory_order_relaxed);
}

void core1_imu_overrange_counts(uint32_t* accel_out, uint32_t* gyro_out) {
    if (accel_out != nullptr) {
        *accel_out = g_accelOverrangeCount.load(std::memory_order_relaxed);
    }
    if (gyro_out != nullptr) {
        *gyro_out = g_gyroOverrangeCount.load(std::memory_order_relaxed);
    }
}

static void core1_enable_imu_fifo() {
    if (!g_imuInitialized) {
        return;
    }
    icm20948_config_t cfg{};
    cfg.accel_fs = icm20948_fs::accel_fs_from_range(board::kImuAccelRangeG);
    cfg.gyro_fs = icm20948_fs::gyro_fs_from_range(board::kImuGyroRangeDps);
    cfg.gyro_dlpf_enable = true;
    cfg.gyro_dlpfcfg = icm20948_regs::kFlightDlpfCfg;
    cfg.accel_dlpf_enable = true;
    cfg.accel_dlpfcfg = icm20948_regs::kFlightDlpfCfg;
    cfg.gyro_smplrt_div = icm20948_regs::kFlightSmplrtDiv;
    cfg.accel_smplrt_div = icm20948_regs::kFlightSmplrtDiv;
    if (icm20948_apply_config(&g_imu, &cfg) && icm20948_fifo_enable(&g_imu)) {
        g_imuFifoActive.store(true, std::memory_order_release);
    }
}

static void core1_push_raw_imu_frames(const icm20948_raw_t* frames, uint8_t count,
                                      uint64_t end_time_us, uint8_t extra_qual) {
    constexpr uint64_t kPeriodUs =
        icm20948_regs::sample_period_us(icm20948_regs::kFlightSmplrtDiv);
    for (uint8_t i = 0U; i < count; ++i) {
        const uint8_t back = static_cast<uint8_t>((count - 1U) - i);
        rc::core1::RawImuSample s{};
        const uint64_t offset_us = static_cast<uint64_t>(back) * kPeriodUs;
        s.timestamp_us = (end_time_us > offset_us) ? (end_time_us - offset_us) : end_time_us;
        s.sample_seq = g_rawImuSeq++;
        s.delta_ticks = 1U;
        for (size_t ax = 0U; ax < 3U; ++ax) {
            s.accel[ax] = frames[i].accel[ax];
            s.gyro[ax] = frames[i].gyro[ax];
        }
        s.temp_raw = frames[i].temp;
        const uint8_t clip = rc::core1::raw_imu_clip_flags(s.accel, s.gyro);
        if ((clip & rc::core1::kRawQualityAccelClip) != 0U) {
            g_accelOverrangeCount.fetch_add(1U, std::memory_order_relaxed);
        }
        if ((clip & rc::core1::kRawQualityGyroClip) != 0U) {
            g_gyroOverrangeCount.fetch_add(1U, std::memory_order_relaxed);
        }
        s.quality = static_cast<uint8_t>(clip | ((i == 0U) ? extra_qual : 0U));
        (void)g_rawImuRing.push(s);
    }
}

// Fault protection and MPU stack guard now provided by safety/fault_protection.h
// (OPT-IVP-01). core1_entry() calls the shared mpu_setup_stack_guard().

// ============================================================================
// Core 1: Sensor Read Helpers
// ============================================================================
// Each helper writes into localData (passed by pointer). The seqlock_write()
// call stays in the sensor loop -- NOT inside these helpers (council rule).

// IMU re-init (plan section 4 gap 1). Only into idle lines, so the
// re-init transfers do not go out on a stuck bus. Calibration is Core 1's
// local_cal and is not touched; the driver re-applies the pack's full
// scale and loads the scale from the chip.
static void core1_imu_reinit(uint32_t* imu_consec_fail) {
    if (!i2c_master_lines_idle()) {
        return;
    }
    g_imuReinitCount++;
    (void)icm20948_reinit(&g_imu);
    g_imuLastReinitUs = time_us_32();
    g_imuReinitTried = true;
    *imu_consec_fail = 0;
}

// IMU error path: count, invalidate accel/gyro, then the recover policy
// (core1/imu_recover_policy.h). NACK is a finished transfer; bus recover
// is for a stuck line (UM10204). Never DEVICE_RESET in the 1 kHz path
// (DS-000189: needs an ACK, can set I2C_IF_DIS). Stuck lines: ABORT+STOP,
// never reset_block.
static void core1_imu_error_recovery(uint32_t* imu_consec_fail,
                                      shared_sensor_data_t* local_data) {
    (*imu_consec_fail)++;
    local_data->accel_valid = false;
    local_data->gyro_valid = false;
    local_data->imu_error_count++;
    if (!imu_recover::is_check_point(*imu_consec_fail)) {
        return;
    }
    const bool due = imu_recover::reinit_due(time_us_32(), g_imuLastReinitUs,
                                             g_imuReinitTried);
    const imu_recover::Action act =
        imu_recover::decide(*imu_consec_fail, i2c_master_lines_idle(), due);
    if (act == imu_recover::Action::kBusRecover ||
        act == imu_recover::Action::kBusRecoverThenReinit) {
        i2c_master_abort_and_idle();
        i2c_master_reattach();
    }
    if (act == imu_recover::Action::kBusRecoverThenReinit ||
        act == imu_recover::Action::kReinit) {
        core1_imu_reinit(imu_consec_fail);
    }
}

// Apply calibration to raw IMU data and write calibrated values into localData.
static void core1_apply_imu_cal(const icm20948_data_t& imu_data,
                                 shared_sensor_data_t* local_data,
                                 calibration_store_t* local_cal) {
    cal_vec3_t accel_out;
    cal_vec3_t gyro_out;
    calibration_apply_accel_with(local_cal,
        {imu_data.accel.x, imu_data.accel.y, imu_data.accel.z}, accel_out);
    calibration_apply_gyro_with(local_cal,
        {imu_data.gyro.x, imu_data.gyro.y, imu_data.gyro.z}, gyro_out);

    local_data->accel_x = accel_out.x;
    local_data->accel_y = accel_out.y;
    local_data->accel_z = accel_out.z;
    local_data->gyro_x = gyro_out.x;
    local_data->gyro_y = gyro_out.y;
    local_data->gyro_z = gyro_out.z;
    local_data->imu_timestamp_us = time_us_32();
    local_data->imu_read_count++;
    local_data->accel_valid = true;
    local_data->gyro_valid = true;

    if (imu_data.mag_valid) {
        cal_vec3_t mag_out;
        calibration_apply_mag_with(local_cal,
            {imu_data.mag.x, imu_data.mag.y, imu_data.mag.z}, mag_out);
        local_data->mag_x = mag_out.x;
        local_data->mag_y = mag_out.y;
        local_data->mag_z = mag_out.z;
        local_data->mag_raw_x = imu_data.mag.x;
        local_data->mag_raw_y = imu_data.mag.y;
        local_data->mag_raw_z = imu_data.mag.z;
        local_data->mag_valid = true;
        local_data->mag_read_count++;
    }
}

static void core1_poll_bypass_mag(icm20948_data_t* imu_data, uint64_t now_us) {
    constexpr uint8_t kFifoMagDivider = 10U;
    g_fifoMagDiv++;
    if (!g_imu.mag_initialized || g_fifoMagDiv < kFifoMagDivider) {
        return;
    }
    g_fifoMagDiv = 0U;
    int16_t raw_mag[3] = {0, 0, 0};
    if (icm20948_read_mag_raw(&g_imu, raw_mag, &imu_data->mag)) {
        imu_data->mag_valid = true;
        rc::core1::RawMagSample ms{};
        ms.timestamp_us = now_us;
        ms.mag[0] = raw_mag[0];
        ms.mag[1] = raw_mag[1];
        ms.mag[2] = raw_mag[2];
        (void)g_rawMagRing.push(ms);
    }
}

static void core1_read_imu(shared_sensor_data_t* local_data,
                            calibration_store_t* local_cal,
                            uint32_t* imu_consec_fail,
                            bool feed_cal) {
    icm20948_data_t imu_data{};
    bool imu_ok = false;

    if (g_imu.fifo_enabled) {
        icm20948_raw_t frames[kIcm20948FifoMaxFramesPerDrain]{};
        uint8_t n = 0U;
        bool ovf = false;
        imu_ok = icm20948_fifo_drain(&g_imu, frames, kIcm20948FifoMaxFramesPerDrain, &n, &ovf);
        if (!imu_ok) {
            core1_imu_error_recovery(imu_consec_fail, local_data);
            return;
        }
        if (ovf) {
            g_fifoOverflowCount.fetch_add(1U, std::memory_order_relaxed);
            return;
        }
        if (n == 0U) {
            *imu_consec_fail = 0U;
            return;  // Next 225 Hz sample not ready yet; not an error
        }
        const uint64_t now_us = time_us_64();
        core1_push_raw_imu_frames(frames, n, now_us, 0U);
        icm20948_scale_raw(&g_imu, &frames[n - 1U], &imu_data);
        core1_poll_bypass_mag(&imu_data, now_us);
    } else {
        imu_ok = icm20948_read(&g_imu, &imu_data);
        if (!imu_ok) {
            core1_imu_error_recovery(imu_consec_fail, local_data);
            return;
        }
    }

    // Pad/1g gravity-floor check (kAccelMinHealthyMag). Free-fall/coast can
    // be below this; still routed as IMU death (LL Entry 29 all-zeros path).
    const float raw_accel_mag = sqrtf(
        imu_data.accel.x * imu_data.accel.x +
        imu_data.accel.y * imu_data.accel.y +
        imu_data.accel.z * imu_data.accel.z);
    if (raw_accel_mag < kAccelMinHealthyMag) {
        // Not a bus NACK — do not share the I2C recover ladder (9/1 split).
        g_imuZeroRejectCount++;
        g_imuZeroConsec++;
        local_data->accel_valid = false;
        local_data->gyro_valid = false;
        if (g_imuZeroConsec >= kCore1ConsecFailBusRecover) {
            (void)icm20948_ensure_awake(&g_imu);
            g_imuZeroConsec = 0;
        }
        return;
    }

    *imu_consec_fail = 0;
    g_imuZeroConsec = 0;

    // Feed calibration with RAW data (before cal apply) -- Core 1 owns I2C,
    // so no bus contention. Core 0 must NOT do concurrent icm20948_read().
    if (feed_cal) {
        cal_state_t cal_state = calibration_manager_get_state();
        if (cal_state == CAL_STATE_GYRO_SAMPLING) {
            calibration_feed_gyro(imu_data.gyro.x, imu_data.gyro.y,
                                  imu_data.gyro.z, imu_data.temperature_c);
        } else if (cal_state == CAL_STATE_ACCEL_LEVEL_SAMPLING ||
                   cal_state == CAL_STATE_ACCEL_6POS_SAMPLING) {
            calibration_feed_accel(imu_data.accel.x, imu_data.accel.y,
                                   imu_data.accel.z, imu_data.temperature_c);
        }
    }

    core1_apply_imu_cal(imu_data, local_data, local_cal);
}

// Baro new-sample watch (drivers/baro_sample.h). Core 1 only.
static BaroSampleWatch g_baroWatch{kBaroDps310MaxSampleGapUs};
static uint32_t g_baroConsecFail = 0;
static uint32_t g_baroReinitAttempts = 0;

static void core1_baro_publish(shared_sensor_data_t* local_data,
                               const baro_dps310_data_t& baro_data,
                               uint32_t now_us) {
    local_data->pressure_pa = baro_data.pressure_pa;
    local_data->baro_temperature_c = baro_data.temperature_c;
    local_data->baro_timestamp_us = now_us;
    local_data->baro_read_count++;
    local_data->baro_valid = true;
    g_baroConsecFail = 0;
    g_baroReinitAttempts = 0;  // A new conversion proves the sensor is alive

    rc::core1::RawBaroSample bs{};
    bs.timestamp_us = time_us_64();
    bs.pressure_pa = baro_data.pressure_pa;
    bs.temp_c = baro_data.temperature_c;
    (void)g_rawBaroRing.push(bs);

    // Feed baro calibration with raw data from Core 1
    if (calibration_manager_get_state() == CAL_STATE_BARO_SAMPLING) {
        calibration_feed_baro(baro_data.pressure_pa,
                              baro_data.temperature_c);
    }
}

// I2C failure, driver error, or conversions stopped -- escalate (mirrors IMU
// pattern).
static void core1_baro_fault(shared_sensor_data_t* local_data, uint32_t now_us) {
    g_baroConsecFail++;
    local_data->baro_error_count++;
    if (g_baroConsecFail >= kCore1ConsecFailDevReset) {
        if (g_baroReinitAttempts < kBaroMaxReinitAttempts) {
            baro_dps310_start_continuous();
            g_baroWatch.restart(now_us);
            g_baroReinitAttempts++;
        } else {
            g_baroInitialized.store(false, std::memory_order_release);  // Declare baro dead
        }
        g_baroConsecFail = 0;
    } else if (g_baroConsecFail >= kCore1ConsecFailBusRecover
               && g_baroConsecFail % kCore1ConsecFailBusRecover == 0) {
        if (!i2c_master_lines_idle()) {
            i2c_master_abort_and_idle();
            i2c_master_reattach();
        }
    }
}

static void core1_read_baro(shared_sensor_data_t* local_data) {
    // Publish only new conversions. The poll and the DPS310's conversion
    // clock are not locked together, so a poll can land before the next
    // result; re-reading the result registers then returns the previous
    // sample again (datasheet §4.7) and the ESKF, which fuses on every
    // baro_read_count change, would take a repeat as a new measurement.
    // The gate needs PRS_RDY only. The old rejected pre-check required
    // PRS_RDY and TMP_RDY together, which is rarely true because the
    // temperature converts at 2 Hz and pressure at 32 Hz; that check was
    // too strict, not the idea. A no-new poll counts nothing and is not a
    // fault; only a gap past kBaroDps310MaxSampleGapUs is.
    // Exact repeats of a new conversion still happen (quantization at
    // OS=8) and are valid samples; they are not filtered.
    const uint32_t now_us = time_us_32();
    baro_dps310_data_t baro_data = {};
    const BaroSampleStatus status = baro_dps310_poll(&baro_data);
    switch (g_baroWatch.on_poll(status, now_us)) {
        case BaroSampleAction::kPublish:
            core1_baro_publish(local_data, baro_data, now_us);
            break;
        case BaroSampleAction::kSkip:
            break;
        case BaroSampleAction::kFault:
        default:
            core1_baro_fault(local_data, now_us);
            break;
    }
}

// Update best-fix diagnostic when satellite count or HDOP improves.
// Public (sensor_core1.h) — shared with station idle-bridge tick (IVP-141).
// Protected by g_bestGpsSeq seqlock so Core 0 CLI/diag reads are tear-free.
void core1_update_best_gps_fix(const shared_sensor_data_t* local_data) {
    if (local_data->gps_valid && local_data->gps_fix_type >= 2) {
        bool better = !g_bestGpsValid.load(std::memory_order_relaxed)
                      || (local_data->gps_satellites > g_bestGpsFix.satellites)
                      || (local_data->gps_satellites == g_bestGpsFix.satellites &&
                          local_data->gps_hdop > 0.0F &&
                          local_data->gps_hdop < g_bestGpsFix.hdop);
        if (better) {
            const uint32_t seq = g_bestGpsSeq.load(std::memory_order_relaxed);
            g_bestGpsSeq.store(seq + 1U, std::memory_order_release);
            __dmb();
            g_bestGpsFix.lat_1e7     = local_data->gps_lat_1e7;
            g_bestGpsFix.lon_1e7     = local_data->gps_lon_1e7;
            g_bestGpsFix.alt_msl_m   = local_data->gps_alt_msl_m;
            g_bestGpsFix.hdop        = local_data->gps_hdop;
            g_bestGpsFix.satellites  = local_data->gps_satellites;
            g_bestGpsFix.fix_type    = local_data->gps_fix_type;
            __dmb();
            g_bestGpsSeq.store(seq + 2U, std::memory_order_release);
            g_bestGpsValid.store(true, std::memory_order_release);
        }
    }
}

bool core1_read_best_gps_fix(best_gps_fix_t* out) {
    if (out == nullptr || !g_bestGpsValid.load(std::memory_order_acquire)) {
        return false;
    }
    for (uint32_t attempt = 0U; attempt < kSeqlockMaxRetries; ++attempt) {
        const uint32_t seq1 = g_bestGpsSeq.load(std::memory_order_acquire);
        if ((seq1 & 1U) != 0U) {
            continue;
        }
        __dmb();
        const best_gps_fix_t snap = g_bestGpsFix;
        __dmb();
        const uint32_t seq2 = g_bestGpsSeq.load(std::memory_order_acquire);
        if (seq1 == seq2) {
            if (!g_bestGpsValid.load(std::memory_order_acquire)) {
                return false;
            }
            *out = snap;
            return true;
        }
    }
    return false;
}

// GPS UART staleness watchdog. After 10 s with no valid parse, request a
// Core-0 reinit (do not run gps_uart_reinit on this core — NVIC is per-core).
// Gated on flight state (don't reinit mid-flight).
static void core1_gps_staleness_check(bool parsed, uint32_t now_us) {
    static uint32_t g_lastValidGpsUs = 0;

    if (parsed) {
        g_lastValidGpsUs = now_us;
        return;
    }

    if (g_gpsTransport != GPS_TRANSPORT_UART || g_lastValidGpsUs == 0) {
        return;
    }
    if (now_us - g_lastValidGpsUs <= kGpsStalenessTimeoutUs) {
        return;
    }

    // Flight-state inhibit: Core 0 publishes this atomic (not live g_eskf).
    if (eskf_runner_probably_flying()) {
        return;
    }

    gps_uart_request_reinit();
    g_lastValidGpsUs = time_us_32();  // Reset timer after request
}

// Direct driver calls from g_gpsTransport (P10-9). false = no backend bound.
static bool poll_bound_gps(gps_data_t* d, bool* parsed) {
    switch (g_gpsTransport) {
    case GPS_TRANSPORT_UART:
        *parsed = gps_uart_update();
        (void)gps_uart_get_data(d);
        return true;
    case GPS_TRANSPORT_I2C:
        *parsed = gps_pa1010d_update();
        (void)gps_pa1010d_get_data(d);
        return true;
    case GPS_TRANSPORT_NONE:
    default:
        return false;
    }
}

static void poll_i2c_gps_sidecar() {
    if (g_gpsTransport != GPS_TRANSPORT_UART || !gps_pa1010d_ready()) {
        return;
    }
    gps_data_t i2c{};
    const bool i2c_ok = gps_pa1010d_update();
    (void)gps_pa1010d_get_data(&i2c);
    g_i2cGpsSidecar.read_count++;
    if (!i2c_ok) {
        g_i2cGpsSidecar.error_count++;
        return;
    }
    if (!i2c.valid) {
        return;
    }
    double lat = i2c.latitude;
    double lon = i2c.longitude;
    if (lat > kLatMaxDeg) { lat = kLatMaxDeg; }
    if (lat < kLatMinDeg) { lat = kLatMinDeg; }
    if (lon > kLonMaxDeg) { lon = kLonMaxDeg; }
    if (lon < kLonMinDeg) { lon = kLonMinDeg; }
    g_i2cGpsSidecar.lat_1e7 = static_cast<int32_t>(lat * kGpsCoordScale);
    g_i2cGpsSidecar.lon_1e7 = static_cast<int32_t>(lon * kGpsCoordScale);
    g_i2cGpsSidecar.alt_msl_m = i2c.altitudeM;
    g_i2cGpsSidecar.hdop = i2c.hdop;
    g_i2cGpsSidecar.fix_type = static_cast<uint8_t>(i2c.fix);
    g_i2cGpsSidecar.satellites = i2c.satellites;
    g_i2cGpsSidecar.valid = true;
}

static void apply_gps_nmea_utc(shared_sensor_data_t* local_data,
                               const gps_data_t& d) {
    if (d.timeValid) {
        local_data->gps_hour = d.hour;
        local_data->gps_minute = d.minute;
        local_data->gps_second = d.second;
        local_data->gps_time_valid = true;
    }
    if (!d.dateValid) {
        return;
    }
    local_data->gps_year = d.year;
    local_data->gps_month = d.month;
    local_data->gps_day = d.day;
    local_data->gps_date_valid = true;
}

static void copy_gps_position(shared_sensor_data_t* local_data,
                             const gps_data_t* d) {
    // Hold-on-valid (ArduPilot GPS backend new_data): keep the last fix
    // between NMEA bursts. Overwrite only when the driver says valid.
    if (!d->valid) {
        return;
    }
    double lat = d->latitude;
    double lon = d->longitude;
    if (lat > kLatMaxDeg) { lat = kLatMaxDeg; }
    if (lat < kLatMinDeg) { lat = kLatMinDeg; }
    if (lon > kLonMaxDeg) { lon = kLonMaxDeg; }
    if (lon < kLonMinDeg) { lon = kLonMinDeg; }
    local_data->gps_lat_1e7 = static_cast<int32_t>(lat * kGpsCoordScale);
    local_data->gps_lon_1e7 = static_cast<int32_t>(lon * kGpsCoordScale);
    local_data->gps_alt_msl_m = d->altitudeM;
    local_data->gps_ground_speed_mps = d->speedMps;
    local_data->gps_course_deg = d->courseDeg;
    local_data->gps_valid = true;
    local_data->gps_hdop = d->hdop;
    local_data->gps_vdop = d->vdop;
}

static void copy_gps_diag(shared_sensor_data_t* local_data, const gps_data_t* d) {
    local_data->gps_fix_type = static_cast<uint8_t>(d->fix);
    local_data->gps_satellites = d->satellites;
    local_data->gps_gga_fix = d->ggaFix;
    local_data->gps_gsa_fix_mode = d->gsaFixMode;
    local_data->gps_rmc_valid = d->rmcValid;
}

static void commit_gps_sample(shared_sensor_data_t* local_data,
                              const gps_data_t* d,
                              bool parsed,
                              uint32_t now_us,
                              bool count_read) {
    if (count_read) {
        // Counts driver polls, not valid fixes.
        local_data->gps_read_count++;
        local_data->gps_timestamp_us = now_us;
    }
    copy_gps_position(local_data, d);
    apply_gps_nmea_utc(local_data, *d);
    copy_gps_diag(local_data, d);
    if (count_read && !parsed) {
        local_data->gps_error_count++;
    }
    if (!count_read) {
        core1_update_best_gps_fix(local_data);
        return;
    }
    core1_gps_staleness_check(parsed, now_us);
    core1_update_best_gps_fix(local_data);
    poll_i2c_gps_sidecar();
}

// Public (sensor_core1.h) — shared with station idle-bridge tick (IVP-141).
void core1_read_gps(shared_sensor_data_t* local_data,
                    uint32_t* last_gps_read_us) {
    uint32_t gps_now_us = time_us_32();
    if (gps_now_us - *last_gps_read_us < kGpsMinIntervalUs) {
        return;
    }

    *last_gps_read_us = gps_now_us;

    gps_data_t d{};
    bool parsed = false;
    if (!poll_bound_gps(&d, &parsed)) {
        return;
    }
    commit_gps_sample(local_data, &d, parsed, gps_now_us, true);
}

void core1_accept_i2c_gps(shared_sensor_data_t* local_data, bool count_read) {
    gps_data_t d{};
    bool parsed = true;
    if (count_read) {
        parsed = gps_pa1010d_consume_read_ok();
    }
    (void)gps_pa1010d_get_data(&d);
    commit_gps_sample(local_data, &d, parsed, time_us_32(), count_read);
}

// ============================================================================
// Core 1: Sensor Loop
// ============================================================================
// INVARIANT: Core 0 must NOT call icm20948_*() or baro_dps310_*() unless
// g_core1I2CPaused == true. Core 1 owns I2C during this phase.
// Seqlock write stays here -- read helpers write into localData by pointer.

// Check calibration reload request and I2C pause from Core 0. Returns true
// if the caller should skip the rest of the loop iteration (continue).
static bool core1_check_pause_and_reload(calibration_store_t* local_cal) {
    if (g_calReloadPending.load(std::memory_order_acquire)) {
        if (g_core1CalStagingValid.load(std::memory_order_acquire)) {
            *local_cal = g_core1CalStaging;
        }
        g_calReloadPending.store(false, std::memory_order_release);
    }

    if (g_core1PauseI2C.load(std::memory_order_acquire)) {
        g_core1I2CPaused.store(true, std::memory_order_release);
        while (g_core1PauseI2C.load(std::memory_order_acquire)) {
            busy_wait_ms(1);
        }
        g_core1I2CPaused.store(false, std::memory_order_release);
        return true;
    }
    return false;
}

// Copy initial calibration from Core 0 SRAM staging, or set identity defaults.
static void core1_load_cal_or_defaults(calibration_store_t* local_cal) {
    if (g_core1CalStagingValid.load(std::memory_order_acquire)) {
        *local_cal = g_core1CalStaging;
        return;
    }
    memset(local_cal, 0, sizeof(*local_cal));
    local_cal->accel.scale.x = 1.0F;
    local_cal->accel.scale.y = 1.0F;
    local_cal->accel.scale.z = 1.0F;
    local_cal->board_rotation.m[0 * rc::kDcmRows + 0] = 1.0F;
    local_cal->board_rotation.m[1 * rc::kDcmRows + 1] = 1.0F;
    local_cal->board_rotation.m[2 * rc::kDcmRows + 2] = 1.0F;
}

#if defined(ROCKETCHIP_DEV_MODE)
// DEV_MODE positive-control probe: triggers an intentional XIP_BASE read from
// Core 1 to verify ACCESSCTRL.xip_main.CORE1 = 0 shoots it down in hardware.
static void core1_check_xip_trap_probe() {
    if (g_core1XipTrapProbe.load(std::memory_order_acquire)) {
        g_core1XipTrapProbe.store(false, std::memory_order_release);
        const volatile uint32_t* xip_probe =
            reinterpret_cast<const volatile uint32_t*>(XIP_BASE);
        const uint32_t val = *xip_probe;
        (void)val;
    }
}
#endif

// Per-sensor rate dividers and consecutive-failure counter shared across
// every iteration of the Core 1 sensor loop. Extracted so core1_sensor_loop
// stays under the 60-line function-size gate (P10 Rule 4).
struct Core1SensorCycle {
    uint32_t baroCycle     = 0;
    uint32_t calFeedCycle  = 0;
    uint32_t imuConsecFail = 0;
    uint32_t gpsCycle      = 0;
    uint32_t lastGpsReadUs = 0;
    uint32_t mcuTempCycle  = 0;
};

// Run one pass of each sensor (rate-divided) into localData. Mirrors the
// dispatch that used to live inline in core1_sensor_loop().
static void core1_sensor_pass(shared_sensor_data_t* local_data,
                               calibration_store_t* local_cal,
                               Core1SensorCycle* cyc) {
    cyc->calFeedCycle++;
    bool feed_cal = (cyc->calFeedCycle >= kCore1CalFeedDivider);
    if (feed_cal) {
        cyc->calFeedCycle = 0;
    }
    if (g_imuInitialized) {
        core1_read_imu(local_data, local_cal, &cyc->imuConsecFail, feed_cal);
    }

    cyc->baroCycle++;
    if (cyc->baroCycle >= kCore1BaroDivider &&
        g_baroInitialized.load(std::memory_order_acquire)) {
        cyc->baroCycle = 0;
        core1_read_baro(local_data);
    }

    cyc->gpsCycle++;
    if (cyc->gpsCycle >= kCore1GpsDivider &&
        g_gpsInitialized.load(std::memory_order_acquire)
        && !g_mag_cal_active.load(std::memory_order_acquire)) {
        cyc->gpsCycle = 0;
        core1_read_gps(local_data, &cyc->lastGpsReadUs);
    }

    cyc->mcuTempCycle++;
    if (cyc->mcuTempCycle >= kCore1McuTempDivider && rc::mcu_temp_available()) {
        cyc->mcuTempCycle = 0;
        local_data->mcu_die_temp_c = rc::mcu_temp_read_c();
        local_data->mcu_temp_read_count++;
    }
}

static void core1_sensor_loop() {
    calibration_store_t local_cal;
    core1_load_cal_or_defaults(&local_cal);
    core1_enable_imu_fifo();

    shared_sensor_data_t local_data = {};
    // Sentinel so seqlock readers don't see 0.0°C (a real pad temp)
    // before the first capture.
    local_data.mcu_die_temp_c = rc::kMcuTempSentinelC;

    Core1SensorCycle cyc{};
    uint32_t loop_count = 0;

    while (true) {
        uint32_t cycle_start_us = time_us_32();
        loop_count++;

#if defined(ROCKETCHIP_DEV_MODE)
        core1_check_xip_trap_probe();
#endif

        if (!core1_check_pause_and_reload(&local_cal)) {
            core1_sensor_pass(&local_data, &local_cal, &cyc);

            // Seqlock publish (always write, even on IMU failure — council mod #4)
            local_data.core1_loop_count = loop_count;
            seqlock_write(&g_sensorSeqlock, &local_data);

            // PIO heartbeat watchdog monitors both cores via FIFO feed from Core 0.
            // AO_LedEngine on Core 0 owns the WS2812 chain exclusively.

            uint32_t elapsed = time_us_32() - cycle_start_us;
            if (elapsed < kCore1TargetCycleUs) {
                busy_wait_us(kCore1TargetCycleUs - elapsed);
            }
        }
    }
}

// ============================================================================
// Core 1 Entry Point
// ============================================================================

void core1_entry() {
    mpu_setup_stack_guard(reinterpret_cast<uintptr_t>(&__StackOneBottom));

    // Stage 2B (all roles): relocate Core 1 VTOR to SRAM and hardware-lock
    // Core 1 out of XIP_MAIN/QMI/CTRL/AUX via ACCESSCTRL before signaling
    // readiness to Core 0 (PICO_FLASH_ASSUME_CORE1_SAFE=1).
    g_core1VtorAddr.store(core1_install_sram_vector_table(),
                          std::memory_order_release);
    core1_lock_xip_accessctrl();
    g_core1LockoutReady.store(true, std::memory_order_release);

    // Wait for Core 0 to signal sensor phase start.
    //
    // R-1 (audit 2026-05-07):
    //   - Vehicle path: bounded — Core 0's init sequence sets the flag in
    //     well under a second. A 10s timeout is far above the worst-case
    //     observed boot path. Exceeding it indicates Core 0 is wedged, so
    //     capture a CrashRecord (reason=Core1BootWait) and reset; the
    //     post-reset health_monitor_init() latches kHealthCriticalPriorHardfault
    //     and the existing safe-mode pivot owns recovery. Static analyzer
    //     can prove the loop terminates (either flag is set, or the
    //     timeout branch fires and crash_record_capture() is [[noreturn]]).
    //   - Station/Relay path: intentionally non-terminating per Holzmann
    //     P10 Rule 2 inverted-rule scheduler exemption (Core 1 has no
    //     work in these roles). if constexpr selects the unbounded wait;
    //     there is no static_assert.
    if constexpr (job::kRole == job::DeviceRole::kVehicle) {
        // Vehicle: bounded wait. Loop bound expressed as constants so the
        // compiler folds the static-bound check at -O2.
        constexpr uint32_t kCore1BootWaitTickMs = 10U;
        constexpr uint32_t kCore1BootWaitMaxIters = 1000U;  // 10 s ceiling
        for (uint32_t iter = 0U; iter < kCore1BootWaitMaxIters; ++iter) {
            if (g_startSensorPhase.load(std::memory_order_acquire)) {
                break;
            }
            busy_wait_ms(kCore1BootWaitTickMs);
        }
        if (!g_startSensorPhase.load(std::memory_order_acquire)) {
            // Timeout — Core 0 didn't signal sensor phase start in 10 s.
            // Capture state and reset; safe-mode pivot owns recovery.
            uint32_t self_pc = 0U;
            __asm volatile ("mov %0, pc" : "=r"(self_pc));
            rc::crash_record_capture(rc::kCrashReasonCore1BootWait, self_pc, 0U);
            // crash_record_capture is [[noreturn]] — fires NVIC_SystemReset().
        }
    } else {
        // Station/Relay: Holzmann scheduler exemption. Statically provable
        // non-terminating: the flag is never set on these roles, by
        // construction in their init paths. Runs in SRAM with XIP locked out.
        while (!g_startSensorPhase.load(std::memory_order_acquire)) {
#if defined(ROCKETCHIP_DEV_MODE)
            core1_check_xip_trap_probe();
#endif
            __wfe();
        }
    }

    core1_sensor_loop();
}
