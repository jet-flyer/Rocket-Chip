// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Soak dump. t0_preconditions: identity + RegVersion when a radio is fitted
// (Frankenstein catch).
// dump: read-only. msp_tick: writes MSP watermarks from QV idle.

// -------------------------------------------------------------------
// ALWAYS-ON block: T=0 preconditions for soak procedures
// -------------------------------------------------------------------

#include "hardware/structs/accessctrl.h"
#include "rocketchip/version.h"
#include "rocketchip/job.h"
#include "drivers/spi_bus.h"
#include "diag/diag_radio_precondition.h"
#include "rocketchip/board.h"
#include "rocketchip/rc_log.h"
#include <stdint.h>

extern "C" __attribute__((used))
void diag_stats_t0_preconditions() {
    rc::rc_log("\n=== T=0 Preconditions ===\n");

    // Build / role / board identity (catches Frankenstein builds)
    rc::rc_log("[Identity]\n");
    rc::rc_log("  fw_version=%s\n", kVersionString);
    rc::rc_log("  build_config=%s\n", kBuildConfig);
    rc::rc_log("  job_role=%s\n", job::kJobRoleName);
    rc::rc_log("  board=%s\n", board::kBoardName);
    rc::rc_log("  git=%s identity=%s\n", kGitHash, kBuildIdentity);

    // [Radio]: RegVersion + IRQ pin, or "not fitted" on a pack with no
    // radio (no spi_bus_init() there, so no SPI read).
#if defined(ROCKETCHIP_RADIO_OFF)
    diag_log_radio_precondition(false);  // bench build: SPI never initialized
#else
    diag_log_radio_precondition(board::kRadioAvailable);
#endif
    const volatile uint32_t* ispr =
        reinterpret_cast<const volatile uint32_t*>(0xE000E200);
    rc::rc_log("  NVIC_ISPR[0]=0x%08lx [1]=0x%08lx\n",
           (unsigned long)ispr[0], (unsigned long)ispr[1]);

    // SPI hot-path error counter (ArduPilot)
    rc::rc_log("[SPI] error_count=%lu\n",
           (unsigned long)g_spi_error_count.load());

    rc::rc_log("========================\n\n");
}

// -------------------------------------------------------------------
// Full diag_stats_dump() for soak snapshots. Not a pure snapshot:
// t0_preconditions issues a radio SPI RegVersion read when a radio is fitted.
// -------------------------------------------------------------------

#include "diag/diag_stats.h"
#include "diag/radio_rate_counters.h"
#include "drivers/mcu_temp.h"
#include "active_objects/ao_radio.h"
#include "active_objects/ao_flight_director.h"
#include "active_objects/ao_health_monitor.h"
#include "active_objects/ao_led_engine.h"
#include "active_objects/ao_logger.h"
#include "active_objects/ao_notify.h"
#include "active_objects/ao_rcos.h"
#include "active_objects/ao_telemetry.h"
#include "safety/health_monitor.h"
#include "rocketchip/sensor_seqlock.h"
#include "core1/sensor_core1.h"
#include "rocketchip/job.h"
#include "pico/time.h"
#include "hardware/structs/scb.h"

#ifdef ROCKETCHIP_JOB_STATION
#include "core1/sensor_core1.h"
#endif

extern "C" {
#include "qp_port.h"
}

// MSP via MRS, not CMSIS __get_MSP.
static inline uint32_t msp_read() {
    uint32_t result;
    asm volatile("MRS %0, msp" : "=r"(result));
    return result;
}

extern sensor_seqlock_t g_sensorSeqlock;

// MSP tracking: track minimum-seen MSP value = deepest stack usage.
// g_mspMin is 0xFFFFFFFFU at load; first tick only seeds g_mspInitial.
static uint32_t g_mspMin = 0xFFFFFFFFU;
static uint32_t g_mspInitial = 0;

// Core 0 cooperative WCET high-water marks (QF_onContextSw runs with IRQs off).
static uint32_t g_aoEnterUs = 0U;
static uint32_t g_aoMaxUs[QF_MAX_ACTIVE + 1U] = {};
static uint32_t g_aoBursts[QF_MAX_ACTIVE + 1U] = {};
static uint32_t g_idleWorkMaxUs = 0U;
static uint32_t g_idleWorkTicks = 0U;

void diag_stats_msp_tick() {
    uint32_t msp = msp_read();
    if (g_mspInitial == 0) { g_mspInitial = msp; }
    if (msp < g_mspMin) { g_mspMin = msp; }
}

void diag_stats_idle_work_us(uint32_t elapsed_us) {
    if (elapsed_us > g_idleWorkMaxUs) {
        g_idleWorkMaxUs = elapsed_us;
    }
    ++g_idleWorkTicks;
}

extern "C" void QF_onContextSw(QActive *prev, QActive *next) {
    (void)next;
    const uint32_t now_us = time_us_32();
    if (prev != nullptr && prev->prio >= 1U && prev->prio <= QF_MAX_ACTIVE) {
        const uint32_t dt = now_us - g_aoEnterUs;
        if (dt > g_aoMaxUs[prev->prio]) {
            g_aoMaxUs[prev->prio] = dt;
        }
        ++g_aoBursts[prev->prio];
    }
    g_aoEnterUs = now_us;
}

static void dump_core0_wcet() {
    static constexpr const char* kAoNames[QF_MAX_ACTIVE + 1U] = {
        "idle", "RCOS", "LedEngine", "Telemetry", "Logger",
        "Notify", "HealthMon", "RfManager", "Radio", "FlightDir"
    };
    rc::rc_log("[Core0 WCET]\n");
    for (uint32_t p = 1U; p <= QF_MAX_ACTIVE; ++p) {
        if (g_aoBursts[p] > 0U) {
            rc::rc_log("  prio=%lu %-10s max_us=%lu bursts=%lu\n",
                       (unsigned long)p, kAoNames[p],
                       (unsigned long)g_aoMaxUs[p],
                       (unsigned long)g_aoBursts[p]);
        }
    }
    rc::rc_log("  qv_idle_bridge max_us=%lu ticks=%lu\n",
               (unsigned long)g_idleWorkMaxUs,
               (unsigned long)g_idleWorkTicks);
}

static void dump_ao_queue(const char* name, QActive* ao) {
    if (ao == nullptr) {
        rc::rc_log("  %-20s (null)\n", name);
        return;
    }
    const QEQueue* q = &ao->eQueue;
    // This QP port's QF_CRIT is a no-op; these three getters can tear.
    uint16_t free_slots = QEQueue_getFree(q);
    uint16_t min_free = QEQueue_getMin(q);
    uint16_t use_now = QEQueue_getUse(q);
    uint16_t depth = free_slots + use_now;  // total slots
    uint16_t high_water = depth - min_free;  // max used ever
    rc::rc_log("  %-20s depth=%u use=%u high=%u\n",
           name, depth, use_now, high_water);
}

static void dump_msp() {
    rc::rc_log("[MSP] initial=0x%08lx min=0x%08lx depth=%lu bytes\n",
           (unsigned long)g_mspInitial,
           (unsigned long)g_mspMin,
           (unsigned long)(g_mspInitial - g_mspMin));
}

static void dump_ao_queues() {
    rc::rc_log("[AO Queues]\n");
    dump_ao_queue("AO_Radio", AO_Radio);
    dump_ao_queue("AO_FlightDirector", AO_FlightDirector);
    dump_ao_queue("AO_HealthMonitor", AO_HealthMonitor);
    dump_ao_queue("AO_Notify", AO_Notify);
    dump_ao_queue("AO_Logger", AO_Logger);
    dump_ao_queue("AO_Telemetry", AO_Telemetry);
    dump_ao_queue("AO_LedEngine", AO_LedEngine);
    dump_ao_queue("AO_RCOS", AO_RCOS);
}

static void dump_radio() {
    rc::rc_log("[Radio]\n");
    const RadioAoState* radio = AO_Radio_get_state();
    if (radio == nullptr) { return; }
    rc::rc_log("  tx=%lu rx=%lu rx_crc_err=%lu tx_consec_fail=%u relay=%lu\n",
           (unsigned long)radio->tx_count,
           (unsigned long)radio->rx_count,
           (unsigned long)radio->rx_crc_errors,
           (unsigned)radio->tx_consec_fail,
           (unsigned long)radio->relay_count);
    if constexpr (job::kRole == job::DeviceRole::kStation) {
        rc::rc_log("  last_rssi=%d dBm last_snr=%d dB\n",
               (int)radio->last_rx_rssi,
               (int)radio->last_rx_snr);
    }
}

#ifdef ROCKETCHIP_JOB_STATION
static void dump_station_section() {
    rc::rc_log("[Station]\n");
    const RxTelemSnapshot* rx = AO_Telemetry_get_rx_state();
    if (rx != nullptr) {
        rc::rc_log("  rx_valid=%s last_seq=%u met_ms=%lu\n",
               rx->valid ? "YES" : "NO",
               (unsigned)rx->seq,
               (unsigned long)rx->met_ms);
    }
    rc::rc_log("  cmd_pending=%s\n",
           AO_Telemetry_is_cmd_pending() ? "YES" : "NO");
    best_gps_fix_t best{};
    const bool best_valid = core1_read_best_gps_fix(&best);
    rc::rc_log("  station_gps: valid=%s sats=%u fix_type=%u\n",
           best_valid ? "YES" : "NO",
           (unsigned)best.satellites,
           (unsigned)best.fix_type);
}

static void dump_cmd_retry_stats() {
    rc::rc_log("[CmdRetryStats]\n");
    rc::rc_log("  %-8s %6s %6s %6s %6s %6s\n",
           "class", "sent", "1st", "retry", "fail", "retries");
    CmdRetryStatsLine stats[16];
    uint8_t n = AO_Telemetry_get_retry_stats(stats, 16);
    for (uint8_t i = 0; i < n; ++i) {
        if (stats[i].sent != 0) {
            rc::rc_log("  %-8s %6lu %6lu %6lu %6lu %6lu\n",
                   stats[i].name,
                   (unsigned long)stats[i].sent,
                   (unsigned long)stats[i].first_try,
                   (unsigned long)stats[i].retry_rescued,
                   (unsigned long)stats[i].failed,
                   (unsigned long)stats[i].total_retries_used);
        }
    }
}
#endif

static void dump_health() {
    rc::rc_log("[Health]\n");
    const rc::HealthState* h = rc::health_monitor_get_state();
    if (h == nullptr) { return; }
    static constexpr const char* kLevelStr[] = {"abs", "FLT", "deg", "OK"};
    rc::rc_log("  primary=0x%02x secondary=0x%02x critical=0x%02x mcu=%s go_nogo=%s\n",
           (unsigned)h->primary,
           (unsigned)h->secondary,
           (unsigned)h->critical,
           kLevelStr[static_cast<int>(h->mcu) & 0x03],
           h->go_nogo_ready ? "READY" : "NOT_READY");
}

static void dump_sensors() {
    rc::rc_log("[Sensors]\n");
    shared_sensor_data_t snap;
    seqlock_read(&g_sensorSeqlock, &snap);
    // IMU die temp is not yet read by sensor_core1.cpp (zero writers to
    // snap.imu_temperature_c); print "---" instead of misleading "0.00C".
    rc::rc_log("  IMU temp=--- baro temp=%.2fC\n",
           (double)snap.baro_temperature_c);
    rc::rc_log("  IMU reads=%lu errs=%lu  baro reads=%lu errs=%lu  gps reads=%lu errs=%lu\n",
           (unsigned long)snap.imu_read_count,
           (unsigned long)snap.imu_error_count,
           (unsigned long)snap.baro_read_count,
           (unsigned long)snap.baro_error_count,
           (unsigned long)snap.gps_read_count,
           (unsigned long)snap.gps_error_count);
    rc::rc_log("  IMU reinits=%lu\n", (unsigned long)core1_imu_reinit_count());
    rc::rc_log("  core1 loops=%lu\n", (unsigned long)snap.core1_loop_count);
    // MCU die temp below kMcuTempAbsentBelowC (includes sentinel) is unset.
    if (snap.mcu_die_temp_c > rc::kMcuTempAbsentBelowC) {
        const uint32_t stuck_n = rc::mcu_temp_stuck_count();
        const bool     stuck  = rc::mcu_temp_is_stuck();
        rc::rc_log("  MCU temp=%.2fC (reads=%lu, stuck=%s%lu)\n",
               (double)snap.mcu_die_temp_c,
               (unsigned long)snap.mcu_temp_read_count,
               stuck ? "YES " : "",
               (unsigned long)stuck_n);
    } else {
        rc::rc_log("  MCU temp=---\n");
    }
}

static void dump_accessctrl() {
    rc::rc_log("[ACCESSCTRL] xip_main=0x%02lx xip_qmi=0x%02lx lock=0x%02lx core1_vtor=0x%08lx\n",
               (unsigned long)accessctrl_hw->xip_main,
               (unsigned long)accessctrl_hw->xip_qmi,
               (unsigned long)accessctrl_hw->lock,
               (unsigned long)g_core1VtorAddr.load(std::memory_order_acquire));
}

extern "C" __attribute__((used))
void diag_stats_dump() {
    diag_stats_t0_preconditions();
    rc::rc_log("\n=== Diagnostic Stats ===\n");
    dump_msp();
    dump_accessctrl();
    dump_core0_wcet();
    dump_ao_queues();
    dump_radio();
    radio_rate_counters_dump();
#ifdef ROCKETCHIP_JOB_STATION
    dump_station_section();
    dump_cmd_retry_stats();
#endif
    dump_health();
    dump_sensors();
    rc::rc_log("[RcLog] dropped=%lu bytes  high_water=%lu bytes\n",
           (unsigned long)rc_log_dropped_bytes(),
           (unsigned long)rc_log_high_water());
    rc::rc_log("[Uptime] %lu ms\n",
           (unsigned long)to_ms_since_boot(get_absolute_time()));
    rc::rc_log("========================\n\n");
}

