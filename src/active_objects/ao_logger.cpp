// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// AO_Logger — Flight Data Logger Active Object
//
// Owns ring buffer, decimator, flight table, FusedState builder, and event
// logging. 50 Hz tick pushes one FusedState into the boxcar (ratio 4/8).
//============================================================================

#include "ao_logger.h"
#include "rocketchip/ao_signals.h"
#include "safety/health_monitor.h"
#include "rocketchip/sensor_seqlock.h"
#include "rocketchip/fused_state.h"
#include "rocketchip/pcm_frame.h"
#include "rocketchip/telemetry_state.h"
#include "logging/psram_init.h"
#include "logging/log_decimator.h"
#include "logging/ring_buffer.h"
#include "logging/data_convert.h"
#include "logging/flight_table.h"
#include "logging/flash_flush.h"
#include "fusion/eskf_runner.h"
#include "fusion/eskf.h"
#include "fusion/mahony_ahrs.h"
#include "fusion/confidence_gate.h"
#include "calibration/calibration_manager.h"
#include "ao_flight_director.h"
#include "rocketchip/vehicle_met.h"
#include "flight_director/flight_director.h"
#include "ao_telemetry.h"
#include "core1/sensor_core1.h"

#ifndef ROCKETCHIP_HOST_TEST
#include "pico/time.h"
#endif

#include <math.h>

// ============================================================================
// Internal signal (private to this AO)
// ============================================================================
enum : uint16_t {
    SIG_LOG_TICK = rc::SIG_AO_MAX + 4
};

// ============================================================================
// Constants
// ============================================================================

// ESKF propagation rate (Hz)
static constexpr uint32_t kEskfRateHz = 200;

// Rad/deg conversion for Mahony divergence
static constexpr float kRadToDeg = 180.0F / 3.14159265F;

// SRAM fallback ring if PSRAM unavailable.
static constexpr uint32_t kSramRingSize = 200U * 1024U;

// Boxcar ratio on the 50 Hz tick (not a 200 Hz ingest).
static constexpr uint32_t kDecimationPsram = 4;
static constexpr uint32_t kDecimationSram = 8;

// Header sync: every 50 frames (~1 second at 50Hz)
static constexpr uint32_t kHeaderSyncDiv = 50;

// ============================================================================
// Module-scoped globals
// ============================================================================

static rc::RingBuffer g_ringBuffer;
static rc::LogDecimator g_decimator;
static bool g_loggingInitialized = false;
// True while the CLI 'l' flush copies the ring to flash over many RCOS
// ticks. New frames are not pushed, so the frame indexes do not move and
// ring_reset at the end does not drop frames that were not copied.
static bool g_ringHold = false;
static uint8_t g_sramRingBuf[kSramRingSize];

// Flight table — flash-persistent flight log index.
static rc::FlightTableState g_flightTable;

// Epoch tracking — only produce output when ESKF has advanced.
static uint32_t g_lastLogEpoch = 0;

// PSRAM parameters — received from caller at start time.
static size_t g_loggerPsramSize = 0;
static bool g_loggerPsramSelfTestPassed = false;

// ============================================================================
// Extern declarations
// ============================================================================
extern sensor_seqlock_t g_sensorSeqlock;

// ============================================================================
// FusedState builder
// ============================================================================

static void fused_copy_eskf_state(rc::FusedState& fused) {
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

    // Covariance diagnostics (max diagonal in each block)
    using rc::eskf::kIdxAttitude;
    using rc::eskf::kIdxPosition;
    using rc::eskf::kIdxVelocity;

    float patt = g_eskf.P(kIdxAttitude + 0, kIdxAttitude + 0);
    if (g_eskf.P(kIdxAttitude + 1, kIdxAttitude + 1) > patt) { patt = g_eskf.P(kIdxAttitude + 1, kIdxAttitude + 1); }
    if (g_eskf.P(kIdxAttitude + 2, kIdxAttitude + 2) > patt) { patt = g_eskf.P(kIdxAttitude + 2, kIdxAttitude + 2); }
    fused.sig_att = patt;

    float ppos = g_eskf.P(kIdxPosition + 0, kIdxPosition + 0);
    if (g_eskf.P(kIdxPosition + 1, kIdxPosition + 1) > ppos) { ppos = g_eskf.P(kIdxPosition + 1, kIdxPosition + 1); }
    if (g_eskf.P(kIdxPosition + 2, kIdxPosition + 2) > ppos) { ppos = g_eskf.P(kIdxPosition + 2, kIdxPosition + 2); }
    fused.sig_pos = ppos;

    float pvel = g_eskf.P(kIdxVelocity + 0, kIdxVelocity + 0);
    if (g_eskf.P(kIdxVelocity + 1, kIdxVelocity + 1) > pvel) { pvel = g_eskf.P(kIdxVelocity + 1, kIdxVelocity + 1); }
    if (g_eskf.P(kIdxVelocity + 2, kIdxVelocity + 2) > pvel) { pvel = g_eskf.P(kIdxVelocity + 2, kIdxVelocity + 2); }
    fused.sig_vel = pvel;

    fused.health_primary = rc::health_monitor_get_state()->primary;
    fused.zupt_active = g_eskf.last_zupt_active_;
}

// Pressure-delta cache is function-static, written by every
// AO_Logger_populate_fused_state caller (Logger ~50 Hz, FD guards ~100 Hz).
// Last sample with dt >= 50 ms wins. Populate AGL / ESKF vert_vel / rate.
static void populate_baro_fields(rc::FusedState& fused,
                                  const shared_sensor_data_t& snap) {
    fused.baro_alt_agl = calibration_get_altitude_agl(snap.pressure_pa);
    fused.vert_vel_eskf = g_eskf.v.z;  // NED down = positive descent
    fused.baro_pressure_pa = snap.pressure_pa;

    // Raw baro altitude rate (ESKF-independent, IVP-120)
    // 2-point pressure delta → altitude rate via hydrostatic approximation.
    static float g_prevPressurePa = 0.0F;
    static uint32_t g_prevSampleMs = 0;
#ifndef ROCKETCHIP_HOST_TEST
    uint32_t now_ms = to_ms_since_boot(get_absolute_time());
#else
    uint32_t now_ms = 0;
#endif
    if (g_prevSampleMs == 0) {
        // First sample — cache and return zero rate
        g_prevPressurePa = snap.pressure_pa;
        g_prevSampleMs = now_ms;
        fused.baro_alt_rate_mps = 0.0F;
        return;
    }
    float dt_s = static_cast<float>(now_ms - g_prevSampleMs) * 0.001F;
    if (dt_s >= 0.05F) {
        // Hydrostatic: dalt = -dP / (rho * g)
        // kRhoAir = 1.225 kg/m³ (sea level standard atmosphere)
        // kGravity = 9.81 m/s² (standard gravity)
        static constexpr float kRhoAir = 1.225F;
        static constexpr float kGravity = 9.81F;
        float dp = snap.pressure_pa - g_prevPressurePa;
        fused.baro_alt_rate_mps = -dp / (dt_s * kRhoAir * kGravity);
        g_prevPressurePa = snap.pressure_pa;
        g_prevSampleMs = now_ms;
    }
    // Short dt: this call does not write fused.baro_alt_rate_mps.
}

static rc::VehicleMet g_vehicleMet = {};
static bool g_metMission = false;

void AO_Logger_populate_fused_state(rc::FusedState& fused,
                                    const shared_sensor_data_t& snap) {
    fused_copy_eskf_state(fused);

    if (snap.baro_valid) {
        populate_baro_fields(fused, snap);
    }

    fused.baro_temperature_c = snap.baro_temperature_c;
    fused.imu_temperature_c = snap.imu_temperature_c;

    // Mahony divergence
    const rc::MahonyAHRS* mahony_fused = eskf_runner_get_mahony();
    fused.mahony_div_deg = (eskf_runner_is_mahony_initialized() && mahony_fused->healthy())
        ? rc::MahonyAHRS::divergence_rad(g_eskf.q, mahony_fused->q) * kRadToDeg
        : -1.0F;

    // GPS from sensor snapshot
    fused.gps_lat_1e7 = snap.gps_lat_1e7;
    fused.gps_lon_1e7 = snap.gps_lon_1e7;
    fused.gps_alt_msl_m = snap.gps_alt_msl_m;
    fused.gps_ground_speed_mps = snap.gps_ground_speed_mps;
    fused.gps_fix_type = snap.gps_fix_type;
    fused.gps_satellites = snap.gps_satellites;

    // Confidence gate
    const rc::ConfidenceState* conf_fused = eskf_runner_get_confidence();
    fused.confident = conf_fused->confident;
    fused.confidence_div_deg = conf_fused->ahrs_divergence_deg;
    fused.uncertain_ms = conf_fused->time_since_confident_ms;

    fused.flight_state = AO_FlightDirector_is_initialized()
        ? static_cast<uint8_t>(AO_FlightDirector_get_director()->state.current_phase)
        : 0;
#ifndef ROCKETCHIP_HOST_TEST
    rc::MetStartMode met_start = rc::kDefaultRocketProfile.met_start_mode;
    if (AO_FlightDirector_is_initialized() &&
        AO_FlightDirector_get_director()->profile != nullptr) {
        met_start = AO_FlightDirector_get_director()->profile->met_start_mode;
    }
    const uint32_t boot_ms = to_ms_since_boot(get_absolute_time());
    const rc::VehicleMetSample sample = rc::vehicle_met_step(
        &g_vehicleMet, met_start, fused.flight_state, boot_ms);
    fused.met_ms = sample.met_ms;
    g_metMission = sample.mission;
#else
    fused.met_ms = 0;
    g_metMission = false;
#endif
}

// ============================================================================
// Event logging
// ============================================================================

void AO_Logger_log_event(rc::LogEventId id,
                         uint8_t d0, uint8_t d1,
                         uint8_t d2, uint8_t d3) {
#ifndef ROCKETCHIP_HOST_TEST
    if (!g_loggingInitialized) {
        return;
    }
    rc::PcmFrameEvent frame{};
    uint8_t data[4] = {d0, d1, d2, d3};
    uint32_t met = to_ms_since_boot(get_absolute_time());
    rc::pcm_encode_event(static_cast<uint8_t>(id), data, met, frame);
    // ring_push copies a standard-size slot; pad so the 15-byte event is not over-read.
    uint8_t slot[rc::kPcmFrameStandardSize]{};
    rc::pcm_pack_event_slot(frame, slot);
    if (!g_ringHold) {
        (void)rc::ring_push(&g_ringBuffer, slot);
    }
#else
    (void)id; (void)d0; (void)d1; (void)d2; (void)d3;
#endif
}

// ============================================================================
// Ring buffer init
// ============================================================================

static void init_logging_ring() {
    // Initialize logging ring buffer.
    // PSRAM ring if size > 0 and psram_ok (self-test AND flash-safe).
    // Else SRAM fallback (kSramRingSize, ratio 8).
    uint8_t* ring_mem = nullptr;
    uint32_t ring_size = 0;
    uint32_t dec_ratio = kDecimationSram;

    if (g_loggerPsramSize > 0 && g_loggerPsramSelfTestPassed) {
        ring_mem = rc::psram_base_ptr();
        ring_size = static_cast<uint32_t>(g_loggerPsramSize);
        dec_ratio = kDecimationPsram;
    } else {
        ring_mem = g_sramRingBuf;
        ring_size = kSramRingSize;
        dec_ratio = kDecimationSram;
    }

    if (ring_mem != nullptr) {
        g_loggingInitialized =
            rc::ring_init(&g_ringBuffer, ring_mem, ring_size,
                          rc::kPcmFrameStandardSize, kHeaderSyncDiv);
        if (g_loggingInitialized) {
            rc::decimator_init(&g_decimator, dec_ratio);
        }
    }
}

static void stamp_telem_clock(rc::TelemetryState& telem,
                               const shared_sensor_data_t& snap) {
    if (g_metMission) {
        telem.flags = static_cast<uint8_t>(telem.flags | rc::kFlagsMetMission);
    }
    const rc::MissionProfile* met_prof = &rc::kDefaultRocketProfile;
    if (AO_FlightDirector_is_initialized() &&
        AO_FlightDirector_get_director()->profile != nullptr) {
        met_prof = AO_FlightDirector_get_director()->profile;
    }
    if (met_prof->met_show_days) {
        telem.flags = static_cast<uint8_t>(telem.flags | rc::kFlagsMetDays);
    }
    if (!snap.gps_time_valid) {
        return;
    }
    telem.utc_hour = snap.gps_hour;
    telem.utc_minute = snap.gps_minute;
    telem.utc_second = snap.gps_second;
    telem.flags = static_cast<uint8_t>(telem.flags | rc::kFlagsUtcValid);
    if (snap.gps_date_valid && snap.gps_year >= 2000U) {
        telem.utc_year = static_cast<uint8_t>(snap.gps_year - 2000U);
        telem.utc_month = snap.gps_month;
        telem.utc_day = snap.gps_day;
    }
}

// ============================================================================
// Logging tick
// ============================================================================

static void logging_tick() {
    if (!g_loggingInitialized || !g_eskfInitialized) {
        return;
    }

    // Only run when ESKF has produced a new propagation
    uint32_t current_epoch = eskf_runner_get_epoch();
    if (current_epoch == g_lastLogEpoch) {
        return;
    }
    g_lastLogEpoch = current_epoch;

    // Read sensor snapshot for GPS/baro/temp fields
    shared_sensor_data_t snap = {};
    if (!seqlock_read(&g_sensorSeqlock, &snap)) {
        return;  // Seqlock contention — skip this cycle
    }

    rc::FusedState fused = {};
    AO_Logger_populate_fused_state(fused, snap);

    // Feed to decimator
    rc::FusedState averaged = {};
    if (!rc::decimator_push(&g_decimator, fused, averaged)) {
        return;  // Not enough samples yet
    }

    // Convert to wire format and push to ring buffer
    averaged.met_ms = fused.met_ms;
    rc::TelemetryState telem = {};
    rc::fused_to_telemetry(averaged, telem);
    stamp_telem_clock(telem, snap);

    rc::PcmFrameStandard frame = {};
    rc::pcm_encode_standard(telem, averaged.met_ms, frame);

    if (!g_ringHold) {
        (void)rc::ring_push(&g_ringBuffer, &frame);
    }

    // Push to AO_Telemetry for radio TX encoding
    AO_Telemetry_set_telem_snapshot(telem);
}

// ============================================================================
// QP/C Active Object structure and state machine
// ============================================================================

struct LoggerAo {
    QActive super;
    QTimeEvt tick_timer;    // 50Hz (every 2 ticks at 100Hz base)
};

static LoggerAo g_loggerAo;

// Queue depth 32: tick events at 50Hz accumulate during LoRa TX blocking in
// idle (50-150ms). At 50Hz, 150ms = ~8 events. Depth 32 gives ample margin.
static QEvtPtr g_loggerAoQueue[32];

static QState logger_ao_initial(LoggerAo * const me, QEvt const * const e);
static QState logger_ao_running(LoggerAo * const me, QEvt const * const e);

static QState logger_ao_initial(LoggerAo * const me, QEvt const * const e) {
    (void)e;
    // Subscribe to flight events from Flight Director
    QActive_subscribe(&me->super, rc::SIG_PHASE_CHANGE);
    QActive_subscribe(&me->super, rc::SIG_PYRO_FIRED);
    QActive_subscribe(&me->super, rc::SIG_HEALTH_STATUS);  // not handled below; health sampled on tick
    // 50Hz tick (every 2 ticks at 100Hz base)
    QTimeEvt_armX(&me->tick_timer, 2U, 2U);
    return Q_TRAN(&logger_ao_running);
}

static QState logger_ao_running(LoggerAo * const me, QEvt const * const e) {
    (void)me;
    switch (e->sig) {
    case SIG_LOG_TICK:
        logging_tick();
        return Q_HANDLED();
    case rc::SIG_PHASE_CHANGE: {
        const rc::PhaseChangeEvt* pe =
            rc::evt_cast<rc::PhaseChangeEvt>(e);
        // pe->phase only; event MET is to_ms_since_boot at handle time
        AO_Logger_log_event(rc::LogEventId::kPhaseChange,
                            pe->phase, 0, 0, 0);
        return Q_HANDLED();
    }
    case rc::SIG_PYRO_FIRED: {
        const rc::PyroFiredEvt* pe =
            rc::evt_cast<rc::PyroFiredEvt>(e);
        // Log pyro firing with channel and source
        rc::LogEventId id = (pe->channel == 0)
            ? rc::LogEventId::kPyroFiredDrogue
            : rc::LogEventId::kPyroFiredMain;
        AO_Logger_log_event(id, pe->source, 0, 0, 0);
        return Q_HANDLED();
    }
    default:
        break;
    }
    return Q_SUPER(&QHsm_top);
}

// ============================================================================
// Public API
// ============================================================================

QActive * const AO_Logger = &g_loggerAo.super;

void AO_Logger_start(uint8_t prio, size_t psram_size, bool psram_ok) {
    // Store PSRAM parameters for init_logging_ring()
    g_loggerPsramSize = psram_size;
    g_loggerPsramSelfTestPassed = psram_ok;

    // Initialize ring buffer and decimator
    init_logging_ring();

    // Load flight table from flash
    rc::flight_table_load(&g_flightTable);

    QActive_ctor(&g_loggerAo.super,
                 Q_STATE_CAST(&logger_ao_initial));

    QTimeEvt_ctorX(&g_loggerAo.tick_timer, &g_loggerAo.super,
                   SIG_LOG_TICK, 0U);

    QActive_start(&g_loggerAo.super,
                  Q_PRIO(prio, 0U),
                  g_loggerAoQueue,
                  Q_DIM(g_loggerAoQueue),
                  nullptr, 0U,
                  nullptr);
}

const rc::RingBuffer* AO_Logger_get_ring() {
    return &g_ringBuffer;
}

rc::RingBuffer* AO_Logger_get_ring_mut() {
    return &g_ringBuffer;
}

const rc::FlightTableState* AO_Logger_get_flight_table() {
    return &g_flightTable;
}

rc::FlightTableState* AO_Logger_get_flight_table_mut() {
    return &g_flightTable;
}

bool AO_Logger_is_initialized() {
    return g_loggingInitialized;
}

void AO_Logger_set_ring_hold(bool hold) {
    g_ringHold = hold;
}
