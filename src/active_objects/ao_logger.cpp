// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// AO_Logger — Format 3 CCSDS Flight Data Logger Active Object
//============================================================================

#include "active_objects/ao_logger.h"

#include <cmath>
#include <cstdint>
#include <cstring>

#include "active_objects/ao_flight_director.h"
#include "active_objects/ao_radio.h"
#include "active_objects/ao_telemetry.h"
#include "calibration/calibration_manager.h"
#include "core1/raw_sample_ring.h"
#include "core1/sensor_core1.h"
#include "drivers/icm20948_regs.h"
#include "drivers/mcu_temp.h"
#include "flight_director/flight_director.h"
#include "flight_director/mission_profile_data.h"
#include "fusion/confidence_gate.h"
#include "fusion/eskf.h"
#include "fusion/eskf_runner.h"
#include "fusion/mahony_ahrs.h"
#include "logging/data_convert.h"
#include "logging/log_page_download.h"
#include "logging/log_recovery_scratch.h"
#include "logging/target_nor_backend.h"
#include "rocketchip/ao_signals.h"
#include "rocketchip/board.h"
#include "rocketchip/fused_state.h"
#include "rocketchip/job.h"
#include "rocketchip/rc_log.h"
#include "rocketchip/sensor_seqlock.h"
#include "rocketchip/telemetry_state.h"
#include "rocketchip/vehicle_met.h"
#include "rocketchip/version.h"
#include "safety/anomalous_boot.h"
#include "safety/health_monitor.h"

#ifndef ROCKETCHIP_HOST_TEST
#include "hardware/structs/watchdog.h"
#include "pico/time.h"
#endif

// ============================================================================
// Internal signal & constants
// ============================================================================
enum : uint16_t {
    SIG_LOG_TICK = rc::SIG_AO_MAX + 4U,
};

extern sensor_seqlock_t g_sensorSeqlock;

namespace {

constexpr float kRadToDeg = 180.0F / 3.14159265F;
constexpr float kQ15Scale = 32767.0F;
constexpr float kCdegScale = 100.0F;
constexpr float kRhoAir = 1.225F;
constexpr float kGravity = 9.81F;
constexpr float kMinBaroDtS = 0.05F;
constexpr float kMsToS = 0.001F;
constexpr float kTempC10Scale = 10.0F;

constexpr uint32_t kNavLogDiv = 4U;     // 50 Hz / 4 = 12.5 Hz APID 0x001
constexpr uint32_t kTier2LogDiv = 5U;   // 50 Hz / 5 = 10 Hz APID 0x016 (opt-in)
constexpr uint32_t kStatusLogDiv = 50U; // 50 Hz / 50 = 1 Hz APID 0x014
constexpr uint16_t kImuPeriodUs = 4444U;  // 225 Hz flight ODR
constexpr uint16_t kImuOdrHz = 225U;
constexpr uint16_t kBaroOdrHz = 32U;
constexpr uint16_t kFusedHzX10 = 125U;
constexpr uint8_t kTriggerSourceFd = 2U;
constexpr uint32_t kMaxImuDrainPerTick = 32U;
constexpr uint32_t kMaxAuxDrainPerTick = 8U;

// ============================================================================
// Module-scoped state (zero heap)
// ============================================================================

rc::diag::Core0WcetTracker g_wcet{};
rc::logging::TargetNorFlashBackend g_norBackend(&g_wcet);
rc::log_store::NorFlashLogStore<rc::logging::TargetNorFlashBackend> g_logStore(
    g_norBackend);
rc::logging::FlightLogger g_flightLogger{};

bool g_initialized = false;
uint32_t g_lastLogEpoch = 0U;
uint32_t g_tickCount = 0U;
int16_t g_lastImuTempRaw = 0;

// Top-down non-blocking Idle-only erase state
bool g_eraseActive = false;
uint32_t g_eraseNextSector = 0U;
uint32_t g_eraseTotalSectors = 0U;
uint32_t g_eraseDoneSectors = 0U;
uint32_t g_eraseLastDecile = 0U;

rc::VehicleMet g_vehicleMet{};
bool g_metMission = false;

struct LoggerAo {
    QActive super;
    QTimeEvt tick_timer;  // 50 Hz (every 2 ticks at 100 Hz base)
};

LoggerAo g_loggerAo{};
QEvtPtr g_loggerAoQueue[32]{};

uint64_t now_us_mono() noexcept {
#ifndef ROCKETCHIP_HOST_TEST
    return time_us_64();
#else
    return 0U;
#endif
}

uint32_t now_ms_mono() noexcept {
#ifndef ROCKETCHIP_HOST_TEST
    return to_ms_since_boot(get_absolute_time());
#else
    return 0U;
#endif
}

uint32_t parse_git_hash_u32(const char* hex) noexcept {
    if (hex == nullptr) {
        return 0U;
    }
    uint32_t val = 0U;
    for (size_t i = 0U; (i < 8U) && (hex[i] != '\0'); ++i) {
        const char c = hex[i];
        uint32_t nib = 0U;
        if ((c >= '0') && (c <= '9')) {
            nib = static_cast<uint32_t>(c - '0');
        } else if ((c >= 'a') && (c <= 'f')) {
            nib = static_cast<uint32_t>(c - 'a') + 10U;
        } else if ((c >= 'A') && (c <= 'F')) {
            nib = static_cast<uint32_t>(c - 'A') + 10U;
        } else {
            break;
        }
        val = (val << 4U) | nib;
    }
    return val;
}

uint8_t active_board_id() noexcept {
#if defined(PIMORONI_TINY2350)
    return 2U;
#elif defined(ADAFRUIT_FRUIT_JAM)
    return 3U;
#elif defined(ADAFRUIT_FEATHER_RP2350)
    return 1U;
#else
    return 0U;
#endif
}

const rc::MissionProfile* active_profile() noexcept {
    if (AO_FlightDirector_is_initialized() &&
        (AO_FlightDirector_get_director()->profile != nullptr)) {
        return AO_FlightDirector_get_director()->profile;
    }
    return &rc::kDefaultRocketProfile;
}

void update_recovery_scratch() noexcept {
#ifndef ROCKETCHIP_HOST_TEST
    const rc::logging::FlightLoggerTelemetry t = g_flightLogger.telemetry();
    if ((t.state == LOGGER_HSM_LOGGING) && (t.active_session_id != 0U)) {
        uint32_t s0 = 0U;
        uint32_t s1 = 0U;
        rc::logging::pack_recovery_scratch(t.active_session_id,
                                           t.active_page_seq, &s0, &s1);
        watchdog_hw->scratch[0] = s0;
        watchdog_hw->scratch[1] = s1;
    } else {
        uint32_t s0 = 0U;
        uint32_t s1 = 0U;
        rc::logging::clear_recovery_scratch(&s0, &s1);
        watchdog_hw->scratch[0] = s0;
        watchdog_hw->scratch[1] = s1;
    }
#endif
}

rc::log_ccsds::LogSessionSdu build_session_template() noexcept {
    rc::log_ccsds::LogSessionSdu s{};
    const rc::MissionProfile* prof = active_profile();
    const rc::BootSignals& boot = rc::anomalous_boot_signals();
    s.sess_fw_git_hash = parse_git_hash_u32(kGitHash);
    s.sess_reset_reason = boot.powman_chip_reset;
    s.sess_board_id = active_board_id();
    s.sess_profile_id = static_cast<uint8_t>(prof->id);
    s.sess_boot_flags = static_cast<uint8_t>(
        (boot.had_por ? 0x01U : 0U) |
        (boot.had_bor ? 0x02U : 0U) |
        (boot.sentinel_was_set ? 0x04U : 0U));
    s.sess_sensors_mask = static_cast<uint8_t>(
        (g_imuInitialized ? 0x01U : 0U) |
        (g_baroContinuous ? 0x02U : 0U) |
        (g_imu.mag_initialized ? 0x04U : 0U) |
        (g_gpsInitialized.load(std::memory_order_acquire) ? 0x08U : 0U));
    s.sess_accel_fs_sel = static_cast<uint8_t>(g_imu.accel_fs);
    s.sess_gyro_fs_sel = static_cast<uint8_t>(g_imu.gyro_fs);
    s.sess_gyro_smplrt_div = icm20948_regs::kFlightSmplrtDiv;
    s.sess_gyro_config1 = icm20948_regs::config_value(
        static_cast<uint8_t>(g_imu.gyro_fs), true, icm20948_regs::kFlightDlpfCfg);
    s.sess_accel_smplrt_div1 =
        icm20948_regs::accel_div_msb(icm20948_regs::kFlightSmplrtDiv);
    s.sess_accel_smplrt_div2 =
        icm20948_regs::accel_div_lsb(icm20948_regs::kFlightSmplrtDiv);
    s.sess_accel_config = icm20948_regs::config_value(
        static_cast<uint8_t>(g_imu.accel_fs), true, icm20948_regs::kFlightDlpfCfg);
    s.sess_baro_hz = kBaroOdrHz;
    s.sess_fused_hz_x10 = kFusedHzX10;
    s.sess_imu_odr_hz = kImuOdrHz;
    s.sess_log_flags = static_cast<uint16_t>(
        (prof->log_diagnostics_en ? 0x01U : 0U) |
        (core1_imu_fifo_active() ? 0x02U : 0U));
    return s;
}

// ============================================================================
// FusedState & TelemetryState builders (decoupled from log decimation)
// ============================================================================

void fused_copy_eskf_state(rc::FusedState& fused) noexcept {
    fused.q_w = g_eskf.q.w;
    fused.q_x = g_eskf.q.x;
    fused.q_y = g_eskf.q.y;
    fused.q_z = g_eskf.q.z;

    fused.pos_n = g_eskf.p.x;
    fused.pos_e = g_eskf.p.y;
    fused.pos_d = g_eskf.p.z;

    fused.vel_n = g_eskf.v.x;
    fused.vel_e = g_eskf.v.y;
    fused.vel_d = g_eskf.v.z;

    fused.accel_bias_x = g_eskf.accel_bias.x;
    fused.accel_bias_y = g_eskf.accel_bias.y;
    fused.accel_bias_z = g_eskf.accel_bias.z;

    fused.gyro_bias_x = g_eskf.gyro_bias.x;
    fused.gyro_bias_y = g_eskf.gyro_bias.y;
    fused.gyro_bias_z = g_eskf.gyro_bias.z;

    using rc::eskf::kIdxAttitude;
    using rc::eskf::kIdxPosition;
    using rc::eskf::kIdxVelocity;

    float patt = g_eskf.P(kIdxAttitude + 0, kIdxAttitude + 0);
    if (g_eskf.P(kIdxAttitude + 1, kIdxAttitude + 1) > patt) {
        patt = g_eskf.P(kIdxAttitude + 1, kIdxAttitude + 1);
    }
    if (g_eskf.P(kIdxAttitude + 2, kIdxAttitude + 2) > patt) {
        patt = g_eskf.P(kIdxAttitude + 2, kIdxAttitude + 2);
    }
    fused.sig_att = patt;

    float ppos = g_eskf.P(kIdxPosition + 0, kIdxPosition + 0);
    if (g_eskf.P(kIdxPosition + 1, kIdxPosition + 1) > ppos) {
        ppos = g_eskf.P(kIdxPosition + 1, kIdxPosition + 1);
    }
    if (g_eskf.P(kIdxPosition + 2, kIdxPosition + 2) > ppos) {
        ppos = g_eskf.P(kIdxPosition + 2, kIdxPosition + 2);
    }
    fused.sig_pos = ppos;

    float pvel = g_eskf.P(kIdxVelocity + 0, kIdxVelocity + 0);
    if (g_eskf.P(kIdxVelocity + 1, kIdxVelocity + 1) > pvel) {
        pvel = g_eskf.P(kIdxVelocity + 1, kIdxVelocity + 1);
    }
    if (g_eskf.P(kIdxVelocity + 2, kIdxVelocity + 2) > pvel) {
        pvel = g_eskf.P(kIdxVelocity + 2, kIdxVelocity + 2);
    }
    fused.sig_vel = pvel;

    fused.health_primary = rc::health_monitor_get_state()->primary;
    fused.zupt_active = g_eskf.last_zupt_active_;
}

void populate_baro_fields(rc::FusedState& fused,
                          const shared_sensor_data_t& snap) noexcept {
    fused.baro_alt_agl = calibration_get_altitude_agl(snap.pressure_pa);
    fused.vert_vel_eskf = g_eskf.v.z;
    fused.baro_pressure_pa = snap.pressure_pa;

    static float prev_pressure_pa = 0.0F;
    static uint32_t prev_sample_ms = 0U;
    const uint32_t now_ms = now_ms_mono();
    if (prev_sample_ms == 0U) {
        prev_pressure_pa = snap.pressure_pa;
        prev_sample_ms = now_ms;
        fused.baro_alt_rate_mps = 0.0F;
        return;
    }
    const float dt_s = static_cast<float>(now_ms - prev_sample_ms) * kMsToS;
    if (dt_s >= kMinBaroDtS) {
        const float dp = snap.pressure_pa - prev_pressure_pa;
        fused.baro_alt_rate_mps = -dp / (dt_s * kRhoAir * kGravity);
        prev_pressure_pa = snap.pressure_pa;
        prev_sample_ms = now_ms;
    }
}

void stamp_telem_clock(rc::TelemetryState& telem,
                       const shared_sensor_data_t& snap) noexcept {
    if (g_metMission) {
        telem.flags = static_cast<uint8_t>(telem.flags | rc::kFlagsMetMission);
    }
    const rc::MissionProfile* prof = active_profile();
    if (prof->met_show_days) {
        telem.flags = static_cast<uint8_t>(telem.flags | rc::kFlagsMetDays);
    }
    if (!snap.gps_time_valid) {
        return;
    }
    telem.utc_hour = snap.gps_hour;
    telem.utc_minute = snap.gps_minute;
    telem.utc_second = snap.gps_second;
    telem.flags = static_cast<uint8_t>(telem.flags | rc::kFlagsUtcValid);
    if (snap.gps_date_valid && (snap.gps_year >= 2000U)) {
        telem.utc_year = static_cast<uint8_t>(snap.gps_year - 2000U);
        telem.utc_month = snap.gps_month;
        telem.utc_day = snap.gps_day;
    }
}

// ============================================================================
// Raw SPSC ring drain & periodic telemetry packet emitters
// ============================================================================

void drain_raw_sensor_rings() noexcept {
    rc::core1::RawImuSample imu{};
    for (uint32_t n = 0U;
         (n < kMaxImuDrainPerTick) && g_rawImuRing.pop(&imu); ++n) {
        rc::log_ccsds::ImuRawSample s{};
        s.delta_ticks = imu.delta_ticks;
        s.ax = imu.accel[0];
        s.ay = imu.accel[1];
        s.az = imu.accel[2];
        s.gx = imu.gyro[0];
        s.gy = imu.gyro[1];
        s.gz = imu.gyro[2];
        g_lastImuTempRaw = imu.temp_raw;
        g_flightLogger.ingest_imu_sample(imu.timestamp_us, imu.sample_seq, s,
                                         imu.quality);
    }

    rc::core1::RawBaroSample baro{};
    for (uint32_t n = 0U;
         (n < kMaxAuxDrainPerTick) && g_rawBaroRing.pop(&baro); ++n) {
        rc::log_ccsds::LogBaroSdu s{};
        rc::log_ccsds::stamp_cuc_l2_us(baro.timestamp_us, &s.cuc_l2_coarse_s,
                                       &s.cuc_l2_fine);
        s.baro_pressure_pa = baro.pressure_pa;
        s.baro_temp_c = baro.temp_c;
        g_flightLogger.ingest_baro(s);
    }

    rc::core1::RawMagSample mag{};
    for (uint32_t n = 0U;
         (n < kMaxAuxDrainPerTick) && g_rawMagRing.pop(&mag); ++n) {
        rc::log_ccsds::LogMagSdu s{};
        rc::log_ccsds::stamp_cuc_l2_us(mag.timestamp_us, &s.cuc_l2_coarse_s,
                                       &s.cuc_l2_fine);
        s.mag_raw_x = mag.mag[0];
        s.mag_raw_y = mag.mag[1];
        s.mag_raw_z = mag.mag[2];
        g_flightLogger.ingest_mag(s);
    }
}

void emit_status_1hz(uint64_t now_us, const shared_sensor_data_t& snap,
                     bool have_snap) noexcept {
    rc::log_ccsds::LogStatusSdu s{};
    rc::log_ccsds::stamp_cuc_l2_us(now_us, &s.cuc_l2_coarse_s, &s.cuc_l2_fine);
    const rc::logging::FlightLoggerTelemetry lt = g_flightLogger.telemetry();
    uint32_t accel_or = 0U;
    uint32_t gyro_or = 0U;
    core1_imu_overrange_counts(&accel_or, &gyro_or);

    s.status_i2c_errors = have_snap
        ? (snap.imu_error_count + snap.baro_error_count)
        : 0U;
    s.status_dropped_records = lt.dropped_packets + lt.dropped_pages +
                               g_rawImuRing.drops() +
                               g_rawBaroRing.drops() +
                               g_rawMagRing.drops();
    s.status_imu_gaps = core1_fifo_overflow_count();
    s.status_accel_overrange = accel_or;
    s.status_gyro_overrange = gyro_or;
    s.status_i2c_recoveries = 0U;
    s.status_imu_reinits = static_cast<uint16_t>(core1_imu_reinit_count());
    s.status_imu_temp_raw = g_lastImuTempRaw;
    if (rc::mcu_temp_available()) {
        const float tc = rc::mcu_temp_read_c();
        if (tc > rc::kMcuTempAbsentBelowC) {
            s.status_mcu_temp_c10 = static_cast<int16_t>(tc * kTempC10Scale);
        }
    }
    const uint32_t fmax = g_wcet.flash_prog_max_us();
    const uint32_t cmax = g_wcet.combined_wcet_us(false);
    s.status_flash_prog_max_us =
        (fmax > 0xFFFFU) ? 0xFFFFU : static_cast<uint16_t>(fmax);
    s.status_core0_wcet_max_us =
        (cmax > 0xFFFFU) ? 0xFFFFU : static_cast<uint16_t>(cmax);
    s.status_fault_mask = rc::health_monitor_get_state()->critical;
    s.status_logger_state = static_cast<uint8_t>(lt.state);
    g_flightLogger.ingest_status(s);
}

int16_t clamp_q15(float v) noexcept {
    const float scaled = v * kQ15Scale;
    if (scaled >= kQ15Scale) {
        return 32767;
    }
    if (scaled <= -kQ15Scale) {
        return -32767;
    }
    return static_cast<int16_t>(scaled);
}

void emit_diag_tier2(uint64_t now_us, const rc::FusedState& fused,
                     const shared_sensor_data_t& snap) noexcept {
    rc::log_ccsds::LogDiagTier2Sdu s{};
    rc::log_ccsds::stamp_cuc_l2_us(now_us, &s.cuc_l2_coarse_s, &s.cuc_l2_fine);
    const rc::MahonyAHRS* mahony = eskf_runner_get_mahony();
    if (eskf_runner_is_mahony_initialized() && (mahony != nullptr)) {
        s.t2_mahony_qw = clamp_q15(mahony->q.w);
        s.t2_mahony_qx = clamp_q15(mahony->q.x);
        s.t2_mahony_qy = clamp_q15(mahony->q.y);
        s.t2_mahony_qz = clamp_q15(mahony->q.z);
    }
    s.t2_gyro_bias_x = fused.gyro_bias_x;
    s.t2_gyro_bias_y = fused.gyro_bias_y;
    s.t2_gyro_bias_z = fused.gyro_bias_z;
    s.t2_zupt_still_flags = fused.zupt_active ? 1U : 0U;
    s.t2_conf_state = fused.confident ? 1U : 0U;
    if (fused.mahony_div_deg >= 0.0F) {
        const float cdeg = fused.mahony_div_deg * kCdegScale;
        s.t2_eskf_mahony_div_cdeg =
            (cdeg >= 65535.0F) ? 65535U : static_cast<uint16_t>(cdeg);
    }
    const RadioAoState* rs = AO_Radio_get_state();
    if ((rs != nullptr) && rs->initialized) {
        s.t2_last_rssi_dbm = rs->last_rx_rssi;
        s.t2_last_snr_c4 = static_cast<int8_t>(rs->last_rx_snr * 4);
    }
    s.t2_raw_accel_x = snap.accel_x;
    s.t2_raw_accel_y = snap.accel_y;
    s.t2_raw_accel_z = snap.accel_z;
    s.t2_cal_accel_x = snap.accel_x - fused.accel_bias_x;
    s.t2_cal_accel_y = snap.accel_y - fused.accel_bias_y;
    s.t2_cal_accel_z = snap.accel_z - fused.accel_bias_z;
    g_flightLogger.ingest_diag_tier2(s);
}

void logging_tick() noexcept {
    if (!g_initialized) {
        return;
    }
    const uint64_t t0_us = now_us_mono();
    ++g_tickCount;

    // 1. Always drain Core 1 hardware-agnostic raw sensor SPSC rings.
    drain_raw_sensor_rings();

    // 2. Always publish TelemetryState to AO_Telemetry (decoupled from logging).
    shared_sensor_data_t snap{};
    const bool have_snap = seqlock_read(&g_sensorSeqlock, &snap);
    rc::FusedState fused{};
    if (g_eskfInitialized && have_snap) {
        const uint32_t epoch = eskf_runner_get_epoch();
        if (epoch != g_lastLogEpoch) {
            g_lastLogEpoch = epoch;
            AO_Logger_populate_fused_state(fused, snap);

            rc::TelemetryState telem{};
            rc::fused_to_telemetry(fused, telem);
            stamp_telem_clock(telem, snap);
            AO_Telemetry_set_telem_snapshot(telem);

            if ((g_tickCount % kNavLogDiv) == 0U) {
                g_flightLogger.ingest_nav(telem);
            }
            if (active_profile()->log_diagnostics_en &&
                ((g_tickCount % kTier2LogDiv) == 0U)) {
                emit_diag_tier2(t0_us, fused, snap);
            }
        }
    }

    // 3. Emit 1 Hz status packet & advance HSM post-landing timer.
    if ((g_tickCount % kStatusLogDiv) == 0U) {
        emit_status_1hz(t0_us, snap, have_snap);
    }
    g_flightLogger.on_tick(t0_us);
    update_recovery_scratch();

    const uint64_t t1_us = now_us_mono();
    if (t1_us >= t0_us) {
        g_wcet.note_ao_us(rc::diag::Core0AoSlot::kLogger,
                          static_cast<uint32_t>(t1_us - t0_us));
    }
}

void handle_phase_change(uint8_t phase_raw) noexcept {
    const uint64_t now_us = now_us_mono();
    const auto phase = static_cast<rc::FlightPhase>(phase_raw);

    switch (phase) {
    case rc::FlightPhase::kArmed:
        g_flightLogger.set_session_template(build_session_template());
        g_flightLogger.on_arm(now_us);
        break;
    case rc::FlightPhase::kBoost:
        g_flightLogger.on_trigger(now_us, kTriggerSourceFd);
        break;
    case rc::FlightPhase::kLanded:
    case rc::FlightPhase::kAbort:
        g_flightLogger.on_landed(now_us);
        break;
    case rc::FlightPhase::kIdle: {
        const LoggerHsmState st = g_flightLogger.state();
        if (st == LOGGER_HSM_ARMED) {
            g_flightLogger.on_disarm(now_us);
        } else if ((st == LOGGER_HSM_STOPPED) || (st == LOGGER_HSM_FULL)) {
            g_flightLogger.on_reset_idle();
        }
        break;
    }
    default:
        break;
    }

    AO_Logger_log_event(rc::log_ccsds::LogEventId::kPhaseChange,
                        phase_raw, 0U, 0U, 0U, true);
    update_recovery_scratch();
}

void step_top_down_erase() noexcept {
    // Safety guard: never erase outside Idle or non-ground flight phase.
    if (!AO_FlightDirector_is_ground_state() ||
        (g_flightLogger.state() != LOGGER_HSM_IDLE)) {
        g_eraseActive = false;
        g_logStore.scan();
        g_flightLogger.on_erase_complete(g_logStore.free_pages());
        rc::rc_log("[LOG] Erase aborted: left ground/Idle state.\n");
        return;
    }

    const uint32_t sec = g_eraseNextSector;
    const bool ok = g_logStore.erase_single_sector(sec);
    if (!ok) {
        g_eraseActive = false;
        g_logStore.scan();
        g_flightLogger.on_erase_complete(g_logStore.free_pages());
        rc::rc_log("[LOG] Erase FAILED at sector %lu.\n",
                   static_cast<unsigned long>(sec));
        return;
    }

    ++g_eraseDoneSectors;
    if (g_eraseTotalSectors > 0U) {
        const uint32_t decile = (g_eraseDoneSectors * 10U) / g_eraseTotalSectors;
        if (decile > g_eraseLastDecile) {
            g_eraseLastDecile = decile;
            rc::rc_log("Erase %lu/%lu\n",
                       static_cast<unsigned long>(g_eraseDoneSectors),
                       static_cast<unsigned long>(g_eraseTotalSectors));
        }
    }

    if (sec == 0U) {
        g_eraseActive = false;
        g_logStore.mark_erased();
        g_flightLogger.on_erase_complete(g_logStore.free_pages());
        rc::rc_log("[LOG] All flight logs erased (%lu sectors, %lu pages free).\n",
                   static_cast<unsigned long>(g_eraseTotalSectors),
                   static_cast<unsigned long>(g_logStore.free_pages()));
        return;
    }
    --g_eraseNextSector;
}

// ============================================================================
// QP/C Active Object state machine
// ============================================================================

QState logger_ao_running(LoggerAo* const me, QEvt const* const e);

QState logger_ao_initial(LoggerAo* const me, QEvt const* const e) {
    (void)e;
    QActive_subscribe(&me->super, rc::SIG_PHASE_CHANGE);
#if defined(ROCKETCHIP_PIO_BACKUP_TIMER_ENABLED)
    QActive_subscribe(&me->super, rc::SIG_PYRO_FIRED);
#endif
    QTimeEvt_armX(&me->tick_timer, 2U, 2U);
    return Q_TRAN(&logger_ao_running);
}

QState logger_ao_running(LoggerAo* const me, QEvt const* const e) {
    (void)me;
    switch (e->sig) {
    case SIG_LOG_TICK:
        logging_tick();
        return Q_HANDLED();
    case rc::SIG_PHASE_CHANGE: {
        const auto* pe = rc::evt_cast<rc::PhaseChangeEvt>(e);
        handle_phase_change(pe->phase);
        return Q_HANDLED();
    }
#if defined(ROCKETCHIP_PIO_BACKUP_TIMER_ENABLED)
    case rc::SIG_PYRO_FIRED: {
        const auto* pe = rc::evt_cast<rc::PyroFiredEvt>(e);
        const rc::log_ccsds::LogEventId id = (pe->channel == 0U)
            ? rc::log_ccsds::LogEventId::kPyroFiredDrogue
            : rc::log_ccsds::LogEventId::kPyroFiredMain;
        AO_Logger_log_event(id, pe->source, 0U, 0U, 0U, true);
        return Q_HANDLED();
    }
#endif
    default:
        break;
    }
    return Q_SUPER(&QHsm_top);
}

}  // namespace

// ============================================================================
// Public API
// ============================================================================

QActive * const AO_Logger = &g_loggerAo.super;

void AO_Logger_populate_fused_state(rc::FusedState& fused,
                                    const shared_sensor_data_t& snap) {
    fused_copy_eskf_state(fused);
    if (snap.baro_valid) {
        populate_baro_fields(fused, snap);
    }
    fused.baro_temperature_c = snap.baro_temperature_c;
    fused.imu_temperature_c = snap.imu_temperature_c;

    const rc::MahonyAHRS* mahony_fused = eskf_runner_get_mahony();
    fused.mahony_div_deg =
        (eskf_runner_is_mahony_initialized() && mahony_fused->healthy())
            ? rc::MahonyAHRS::divergence_rad(g_eskf.q, mahony_fused->q) * kRadToDeg
            : -1.0F;

    fused.gps_lat_1e7 = snap.gps_lat_1e7;
    fused.gps_lon_1e7 = snap.gps_lon_1e7;
    fused.gps_alt_msl_m = snap.gps_alt_msl_m;
    fused.gps_ground_speed_mps = snap.gps_ground_speed_mps;
    fused.gps_fix_type = snap.gps_fix_type;
    fused.gps_satellites = snap.gps_satellites;

    const rc::ConfidenceState* conf_fused = eskf_runner_get_confidence();
    fused.confident = conf_fused->confident;
    fused.confidence_div_deg = conf_fused->ahrs_divergence_deg;
    fused.uncertain_ms = conf_fused->time_since_confident_ms;

    fused.flight_state = AO_FlightDirector_is_initialized()
        ? static_cast<uint8_t>(AO_FlightDirector_get_director()->state.current_phase)
        : 0U;

    const rc::MissionProfile* prof = active_profile();
    const rc::VehicleMetSample sample = rc::vehicle_met_step(
        &g_vehicleMet, prof->met_start_mode, fused.flight_state, now_ms_mono());
    fused.met_ms = sample.met_ms;
    g_metMission = sample.mission;
}

void AO_Logger_log_event(rc::log_ccsds::LogEventId id,
                         uint8_t d0, uint8_t d1, uint8_t d2, uint8_t d3,
                         bool flush_urgent) {
    if (!g_initialized) {
        return;
    }
    rc::log_ccsds::LogEventSdu s{};
    rc::log_ccsds::stamp_cuc_l2_us(now_us_mono(), &s.cuc_l2_coarse_s,
                                   &s.cuc_l2_fine);
    s.event_id = id;
    s.event_d0 = d0;
    s.event_d1 = d1;
    s.event_d2 = d2;
    s.event_d3 = d3;
    g_flightLogger.ingest_event(s, flush_urgent);
}

void AO_Logger_start(uint8_t prio) {
    g_wcet.reset();
    g_norBackend.set_wcet_tracker(&g_wcet);
    g_logStore.scan();

    const rc::MissionProfile* prof = active_profile();
    rc::logging::FlightLoggerConfig cfg{};
    cfg.post_landing_stop_ms = prof->log_post_landing_stop_ms;
    cfg.full_policy = prof->log_full_policy;
    cfg.imu_period_us = kImuPeriodUs;
    cfg.log_diagnostics_en = prof->log_diagnostics_en;

    g_flightLogger.init(cfg, g_logStore.free_pages(),
                        g_logStore.last_session_id());
    g_flightLogger.set_session_template(build_session_template());
    g_eraseActive = false;
    g_initialized = true;

#ifndef ROCKETCHIP_HOST_TEST
    // Mid-flight reset recovery via RP2350 watchdog scratch[0..1].
    if (rc::anomalous_boot_verdict() == rc::BootVerdict::kProbablyMidFlight) {
        const rc::logging::LogRecoveryToken tok =
            rc::logging::unpack_recovery_scratch(watchdog_hw->scratch[0],
                                                 watchdog_hw->scratch[1]);
        if (tok.valid && (g_logStore.free_pages() > 0U)) {
            g_flightLogger.on_recovery_start(now_us_mono(), tok.session_id,
                                             tok.next_page_seq);
            update_recovery_scratch();
        }
    }
#endif

    QActive_ctor(&g_loggerAo.super, Q_STATE_CAST(&logger_ao_initial));
    QTimeEvt_ctorX(&g_loggerAo.tick_timer, &g_loggerAo.super, SIG_LOG_TICK, 0U);
    QActive_start(&g_loggerAo.super, Q_PRIO(prio, 0U), g_loggerAoQueue,
                  Q_DIM(g_loggerAoQueue), nullptr, 0U, nullptr);
}

void AO_Logger_service_flash_step() {
    if (!g_initialized) {
        return;
    }
    // Priority 1: program at most ONE pending 256 B SPG1 page per QV idle turn.
    if (g_flightLogger.has_pending_page()) {
        const rc::logging::PendingPage* pending =
            g_flightLogger.peek_pending_page();
        if (pending != nullptr) {
            const bool ok = g_logStore.append_page(pending->bytes.data());
            g_flightLogger.pop_pending_page(ok, g_logStore.free_pages());
            update_recovery_scratch();
        }
        return;
    }
    // Priority 2: Idle-only top-down 4 KB sector erase (at most ONE sector).
    if (g_eraseActive) {
        step_top_down_erase();
    }
}

bool AO_Logger_is_initialized() {
    return g_initialized;
}

bool AO_Logger_has_storage_space() {
    return g_initialized && (g_logStore.free_pages() > 0U) &&
           (g_flightLogger.state() != LOGGER_HSM_FULL);
}

LoggerHsmState AO_Logger_state() {
    return g_initialized ? g_flightLogger.state() : LOGGER_HSM_IDLE;
}

rc::logging::FlightLoggerTelemetry AO_Logger_get_telemetry() {
    if (!g_initialized) {
        return rc::logging::FlightLoggerTelemetry{};
    }
    return g_flightLogger.telemetry();
}

rc::log_store::LogStoreStats AO_Logger_get_store_stats() {
    if (!g_initialized) {
        return rc::log_store::LogStoreStats{};
    }
    return g_logStore.stats();
}

const rc::diag::Core0WcetTracker* AO_Logger_get_wcet() {
    return &g_wcet;
}

uint16_t AO_Logger_list_sessions(rc::log_store::SessionSpan* out,
                                 size_t max_out) {
    if (!g_initialized) {
        return 0U;
    }
    return g_logStore.list_sessions(out, max_out);
}

bool AO_Logger_find_session(uint16_t session_id,
                            rc::log_store::SessionSpan* out) {
    if (!g_initialized) {
        return false;
    }
    return g_logStore.find_session(session_id, out);
}

size_t AO_Logger_read_session(uint16_t session_id, uint32_t byte_offset,
                              uint8_t* out, size_t max_len) {
    if (!g_initialized) {
        return 0U;
    }
    return g_logStore.read_session(session_id, byte_offset, out, max_len);
}

bool AO_Logger_request_erase() {
    if (!g_initialized || g_eraseActive || rc::logging::page_download_active()) {
        return false;
    }
    if (!AO_FlightDirector_is_ground_state() ||
        (g_flightLogger.state() != LOGGER_HSM_IDLE)) {
        return false;
    }
    const uint32_t used_sec = g_logStore.used_sectors();
    if (used_sec == 0U) {
        return false;
    }
    (void)g_flightLogger.on_erase_request();
    if (!g_flightLogger.erase_pending()) {
        return false;
    }
    g_eraseTotalSectors = used_sec;
    g_eraseNextSector = used_sec - 1U;
    g_eraseDoneSectors = 0U;
    g_eraseLastDecile = 0U;
    g_eraseActive = true;
    return true;
}

bool AO_Logger_erase_active() {
    return g_eraseActive;
}

void AO_Logger_erase_progress(uint32_t* done_sectors, uint32_t* total_sectors) {
    if (done_sectors != nullptr) {
        *done_sectors = g_eraseDoneSectors;
    }
    if (total_sectors != nullptr) {
        *total_sectors = g_eraseTotalSectors;
    }
}

#if defined(ROCKETCHIP_DEV_MODE)
void AO_Logger_dev_toggle_manual() {
    if (!g_initialized) {
        rc::rc_log("[LOG] Not initialized.\n");
        return;
    }
    const LoggerHsmState st = g_flightLogger.state();
    if (st == LOGGER_HSM_LOGGING) {
        g_flightLogger.on_stop_request(now_us_mono());
        g_flightLogger.on_reset_idle();
        update_recovery_scratch();
        rc::rc_log("[LOG] Manual session stopped (now IDLE).\n");
        return;
    }
    if (st == LOGGER_HSM_STOPPED) {
        g_flightLogger.on_reset_idle();
    }
    if (g_flightLogger.state() != LOGGER_HSM_IDLE) {
        rc::rc_log("[LOG] Cannot start manual session from state %s.\n",
                   logger_hsm_state_name(g_flightLogger.state()));
        return;
    }
    g_flightLogger.set_session_template(build_session_template());
    const LoggerHsmState next = g_flightLogger.on_manual_start(now_us_mono());
    update_recovery_scratch();
    rc::rc_log("[LOG] Manual session -> %s (sid=%u).\n",
               logger_hsm_state_name(next),
               static_cast<unsigned>(g_flightLogger.telemetry().active_session_id));
}
#endif
