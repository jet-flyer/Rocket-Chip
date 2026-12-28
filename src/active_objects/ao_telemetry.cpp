// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// AO_Telemetry — Telemetry Protocol Active Object
//
// Air: Starcom COP-P (nav/cmd/ACK SDUs via starcom_adapt/prox_link_session).
// USB GCS: station/usb_gcs_bridge -> station/gcs_mavlink.
// Command dispatch: telemetry/vehicle_cmd_dispatch + station/station_cmd_coordinator.
// No radio hardware references. Posts SIG_RADIO_TX to AO_Radio.
// Receives SIG_RADIO_RX for decode + station USB re-encode.
//============================================================================

#include "ao_telemetry.h"
#include "ao_telemetry_tx.h"
#include "ao_radio.h"
#include "active_objects/ao_radio_fsk.h"
#include "ao_rf_manager.h"
#include "ao_notify.h"
#include "ao_flight_director.h"
#include "ao_logger.h"
#include "flight_director/command_handler.h"
#include "flight_director/flight_director.h"
#include "logging/cfdp_rf_offload.h"
#include "rocketchip/station_output_mode.h"
#include "rocketchip/ao_signals.h"
#include "rocketchip/command_ack.h"
#include "rocketchip/radio_config.h"
#include "rocketchip/radio_config_table.h"
#include "rocketchip/fsk_catalog_gen.h"
#include "rocketchip/fsk_time_cal.h"
#include "rocketchip/job.h"
#include "starcom_adapt/sc_air.h"
#include "starcom_adapt/prox_link_session.h"
#include "starcom_adapt/rc_sdu_codecs.h"
#include "telemetry/starcom_log_printer.h"
#include "telemetry/vehicle_cmd_dispatch.h"
#include "station/station_cmd_coordinator.h"
#include "station/usb_gcs_bridge.h"
#include "rocketchip/sensor_seqlock.h"
#include "cli/rc_os_dashboard.h"
#include "flight_director/mission_profile_data.h"  // kDefaultRocketRadioConfig
#ifdef ROCKETCHIP_JOB_STATION
#include "safety/station_fault_inject.h"  // runtime-gated; flags are 0 unless armed
#endif

#ifndef ROCKETCHIP_HOST_TEST
#include "pico/stdio_usb.h"
#include "pico/time.h"
#include "tusb.h"
#endif

#include "rocketchip/rc_log.h"
#include "diag/radio_rate_counters.h"
#include "diag/link_baseline.h"
#if defined(ROCKETCHIP_DEV_MODE) && !defined(ROCKETCHIP_HOST_TEST)
#include "diag/fsk_fec_bench.h"
#endif
#include "logging/flash_gate.h"  // FSK item 2: MAC poll-gap tracker
#include <string.h>
#include <span>

using namespace job;

// Internal signal (private)
enum : uint16_t {
    SIG_TELEM_TICK = rc::SIG_AO_MAX + 5
};

// ============================================================================
// AO State
// ============================================================================

struct TelemAo {
    QActive super;
    QTimeEvt tick_timer;    // 100 Hz (QF 100 Hz / 1)

    rc::UsbGcsBridge    usb_gcs;
    rc::TelemetryState  latest_telem;
    bool                telem_valid;
    uint8_t             rate_hz;
    uint32_t            interval_ms;
    uint32_t            last_tx_ms;

    // Station RX: latest decoded telemetry for CLI/WiFi access
    RxTelemSnapshot     rx_snapshot;
    bool                starcom_nav_sdu;
    uint32_t            starcom_rx_ok_count;
    uint32_t            starcom_last_rx_ms;
    int16_t             starcom_last_rx_rssi;
    int8_t              starcom_last_rx_snr;
    int16_t             starcom_last_rx_sens_dbm;
};

static TelemAo g_telemAo;
static rc::starcom_adapt::ProxLinkSession g_pump;
static rc::VehicleCmdState g_vehicleCmd;
static rc::StationCmdCoordinator g_stationCmd;

// QF 100 Hz. Nav still 10 Hz (ticks_per_nav). HD MAC (211.0 §6) owns
// TX/RX contacts; do not skip nav to fake leftover RX.
static constexpr uint8_t kTelemTickHz = 100;
static uint8_t g_navTickAcc = 0;

// Queue depth 32: match other 100 Hz AOs (AO_Radio, AO_FlightDirector, AO_Logger)
static QEvtPtr g_telemAoQueue[32];

// One PLTU per call. 211.0 table 6-14: NEED_PLCW then SDU. Cap 2 posts the SDU
// while PLCW is on air (hold until TxDone). Status PLCWs stop after one fill.
static constexpr uint8_t kStarcomDrainCap = 2;
// One slot per posted frame; QP posts the pointer (R-70 / 6f.1).
static rc::ScTxRing g_scTxRing;

// Stage 4a: §5 Time Correlation & APID 0x002 Diagnostics state.
static constexpr uint8_t kTagHistCap = 16U;
static constexpr uint32_t kDefaultBenchEpochTaiS = 2176243237U;  // 2026-12-18T00:00:00Z + 37 s TAI
static constexpr uint32_t kStampToPioStartUs = 960U;

struct TimeTagHist {
    uint8_t  fsn[kTagHistCap] = {};
    uint64_t tai_us[kTagHistCap] = {};
    uint8_t  head = 0U;
    uint8_t  count = 0U;
};

struct StarcomTimingState {
    int64_t  tai_offset_us = 0;
    bool     tai_correlated = false;
    bool     time_dist_synced = false;
    bool     pending_td_stamp = false;
    bool     send_diag_pending = false;
    uint32_t diag_ready_ms = 0U;
    uint16_t time_dist_rx_count = 0U;
    uint64_t last_tx_asm_us = 0ULL;
    uint8_t  last_tx_fsn = 0U;
    bool     last_tx_valid = false;
    uint64_t last_rx_asm_us = 0ULL;
    uint8_t  last_rx_fsn = 0U;
    bool     last_rx_valid = false;
    bool     corr_valid = false;
    int32_t  corr_err_us = 0;
    int32_t  corr_rx_err_us = 0;
    rc::DiagTmFields last_rx_diag{};
    bool     last_rx_diag_valid = false;
    TimeTagHist tx_hist{};
    TimeTagHist rx_hist{};
};

static StarcomTimingState g_timingState;

// Forward declarations
static QState telem_ao_initial(TelemAo * const me, QEvt const * const e);
static QState telem_ao_running(TelemAo * const me, QEvt const * const e);

// ============================================================================
// Platform Helpers & Environment Callbacks
// ============================================================================

static uint32_t now_ms() {
#ifndef ROCKETCHIP_HOST_TEST
    return to_ms_since_boot(get_absolute_time());
#else
    return 0;
#endif
}

static uint64_t mono_us() {
#ifndef ROCKETCHIP_HOST_TEST
    return time_us_64();
#else
    return 0ULL;
#endif
}

// Phase 3: Proximity-1 RF CFDP Class 2 state (zero heap, static storage).
#ifndef ROCKETCHIP_JOB_STATION
static rc::logging::CfdpRfOffload g_cfdpRf{};
static std::array<uint8_t, rc::logging::kCfdpRfMaxSpacePacketBytes> g_cfdpCtrlReply{};
static size_t g_cfdpCtrlReplyLen = 0U;
static uint32_t g_cfdpLastTxMs = 0U;
static constexpr uint32_t kCfdpRfMinTxGapMs = 60U;
#else
static rc::logging::CfdpUsbFrameParser g_cfdpUsbParser{};
static std::array<uint8_t, rc::logging::kCfdpRfMaxSpacePacketBytes> g_cfdpUplinkBuf{};
static size_t g_cfdpUplinkLen = 0U;
static uint32_t g_cfdpRelayLastMs = 0U;
static constexpr uint32_t kCfdpRelayQuietWindowMs = 3000U;
#endif

static uint64_t to_tai_us(uint64_t local_us) {
    const int64_t signed_tai = static_cast<int64_t>(local_us) + g_timingState.tai_offset_us;
    return (signed_tai > 0) ? static_cast<uint64_t>(signed_tai) : 0ULL;
}

static void push_tag_hist(TimeTagHist& h, uint8_t fsn, uint64_t tai_us) {
    const uint8_t slot = static_cast<uint8_t>((h.head + h.count) % kTagHistCap);
    h.fsn[slot] = fsn;
    h.tai_us[slot] = tai_us;
    if (h.count < kTagHistCap) {
        ++h.count;
    } else {
        h.head = static_cast<uint8_t>((h.head + 1U) % kTagHistCap);
    }
}

static bool find_tag_hist(const TimeTagHist& h, uint8_t fsn, uint64_t* out_us) {
    for (uint8_t back = 1U; back <= h.count; ++back) {
        const uint8_t idx = static_cast<uint8_t>((h.head + h.count - back) % kTagHistCap);
        if (h.fsn[idx] == fsn) {
            *out_us = h.tai_us[idx];
            return true;
        }
    }
    return false;
}

static void try_sync_gps_tai_offset() {
    if (g_timingState.tai_correlated) {
        return;
    }
    shared_sensor_data_t snap = {};
    if (!seqlock_read(&g_sensorSeqlock, &snap) || !snap.gps_time_valid ||
        (snap.gps_month == 0U) || (snap.gps_day == 0U)) {
        return;
    }
    const rc::CivilUtcFields utc{
        static_cast<uint16_t>(2000U + snap.gps_year),
        snap.gps_month, snap.gps_day,
        snap.gps_hour, snap.gps_minute, snap.gps_second};
    const rc::CucLevel1Tai l1 = rc::cuc_l1_from_utc(utc);
    if (!l1.correlated) {
        return;
    }
    const uint64_t tai_us = static_cast<uint64_t>(l1.tai_seconds) * 1000000ULL;
    g_timingState.tai_offset_us = static_cast<int64_t>(tai_us) - static_cast<int64_t>(mono_us());
    g_timingState.tai_correlated = true;
}

static void stamp_pending_time_dist() {
    try_sync_gps_tai_offset();
    uint32_t send_delay_us = 0U;
    uint8_t tx_idx = rc::kFskHailingCatalogIdx;
#ifndef ROCKETCHIP_HOST_TEST
    const RadioAoState* rs = AO_Radio_get_state();
    if (rs != nullptr) {
        tx_idx = rs->fsk_tx_idx;
        if (rs->active_modem == Sx1276Modem::kFsk) {
            const uint8_t safe_idx = (tx_idx < rc::kFskCatalogSize)
                ? tx_idx : rc::kFskHailingCatalogIdx;
            const auto& e = rc::kFskCatalogTable[safe_idx];
            const uint32_t idle = rc::ao_radio_fsk_idle_info_bits(e.symbol_rate_bps);
            const bool coded = (e.phy_encoding == 0x01U);
            send_delay_us = rc::fsk_expected_pre_asm_air_us(
                safe_idx, rc::kFskDefaultPreambleOctets, idle, coded) +
                rc::fsk_tx_modem_delay_us(safe_idx) + kStampToPioStartUs;
        }
    }
#else
    (void)tx_idx;
#endif
    starcom::ccsds::TimeDistSpdu td{};
    td.type = starcom::ccsds::TimeDistType::time_transfer;
    rc::cuc53_from_tai_us(to_tai_us(mono_us()), &td.clock_coarse_s, &td.clock_fine);
    rc::cuc12_from_us(send_delay_us, &td.send_delay_coarse_s, &td.send_delay_fine);
    g_pump.mac.pending_time_dist = td;
    g_timingState.pending_td_stamp = false;
}

static void handle_time_dist_rx() {
    starcom::ccsds::TimeDistSpdu td{};
    if (!starcom::ccsds::macLastRxTimeDistribution(g_pump.mac, td) ||
        (td.type != starcom::ccsds::TimeDistType::time_transfer) ||
        !g_timingState.last_rx_valid) {
        return;
    }
    const uint64_t tx_ref_tai_us =
        rc::cuc53_to_tai_us(td.clock_coarse_s, td.clock_fine) +
        static_cast<uint64_t>(rc::cuc12_to_us(td.send_delay_coarse_s, td.send_delay_fine)) +
        static_cast<uint64_t>(rc::cuc12_to_us(td.owlt_coarse_s, td.owlt_fine));
    g_timingState.tai_offset_us =
        static_cast<int64_t>(tx_ref_tai_us) - static_cast<int64_t>(g_timingState.last_rx_asm_us);
    g_timingState.tai_correlated = true;
    g_timingState.time_dist_synced = true;
    ++g_timingState.time_dist_rx_count;
    push_tag_hist(g_timingState.rx_hist, g_timingState.last_rx_fsn, tx_ref_tai_us);
    if constexpr (!job::kRadioModeRx) {
        g_timingState.send_diag_pending = true;
        g_timingState.diag_ready_ms = now_ms() + 250U;
    }
}

static bool submit_diag_tm_packet(TelemAo* me) {
    rc::DiagTmFields d{};
    d.met_ms = me->latest_telem.met_ms;
    d.last_tx_fsn = g_timingState.last_tx_fsn;
    d.last_rx_fsn = g_timingState.last_rx_fsn;
    d.time_dist_rx_count = g_timingState.time_dist_rx_count;
    if (g_timingState.tai_correlated) {
        d.flags |= rc::kDiagFlagTaiCorrelated;
        if (g_timingState.last_tx_valid) {
            rc::cuc42_from_tai_us(to_tai_us(g_timingState.last_tx_asm_us),
                                  &d.tx_tag_coarse_s, &d.tx_tag_fine);
            d.flags |= rc::kDiagFlagTxTagValid;
        }
        if (g_timingState.last_rx_valid) {
            rc::cuc42_from_tai_us(to_tai_us(g_timingState.last_rx_asm_us),
                                  &d.rx_tag_coarse_s, &d.rx_tag_fine);
            d.flags |= rc::kDiagFlagRxTagValid;
        }
    }
    if (g_timingState.time_dist_synced) {
        d.flags |= rc::kDiagFlagTimeDistSynced;
    }
#ifndef ROCKETCHIP_HOST_TEST
    const RadioAoState* rs = AO_Radio_get_state();
    if (rs != nullptr) {
        if (rs->active_modem == Sx1276Modem::kFsk) {
            d.flags |= rc::kDiagFlagFskActive;
        }
        d.tx_rate_idx = rs->fsk_tx_idx;
        d.rx_rate_idx = rs->fsk_rx_idx;
        d.last_rssi_dbm = rs->last_rx_rssi;
        d.last_fei_hz = rs->last_rx_fei_hz;
        d.rx_crc_errors = static_cast<uint16_t>(
            (rs->rx_crc_errors <= 0xFFFFU) ? rs->rx_crc_errors : 0xFFFFU);
    }
#endif
    std::byte pkt[6U + rc::kDiagSduUserBytes];
    const auto n = rc::starcom_adapt::pump_pack_diag_packet(g_pump, pkt, d);
    if (!n.has_value() || (*n == 0U)) {
        return false;
    }
    const auto sub = rc::starcom_adapt::pump_submit_sdu(
        g_pump, std::span<const std::byte>(pkt, *n), true);
    if (sub.has_value()) {
        g_timingState.send_diag_pending = false;
        return true;
    }
    return false;
}

static void note_rx_pltu_time_tag(std::span<const std::byte> octets,
                                  uint64_t rx_asm_us) {
    if (rx_asm_us == 0ULL) {
        return;
    }
    const auto pltu = starcom::ccsds::decodePltu(octets);
    if (!pltu) {
        return;
    }
    const auto v3 = starcom::ccsds::decodeV3(pltu->frame);
    if (!v3) {
        return;
    }
    const uint8_t fsn = v3->fields.fsn;
    const bool qos_exp = v3->fields.qos_expedited;
    (void)rc::starcom_adapt::pump_record_ingress_time_tag(
        g_pump, rx_asm_us, fsn, qos_exp);
    g_timingState.last_rx_asm_us = rx_asm_us;
    g_timingState.last_rx_fsn = fsn;
    g_timingState.last_rx_valid = true;
    try_sync_gps_tai_offset();
    if (g_timingState.tai_correlated) {
        push_tag_hist(g_timingState.rx_hist, fsn, to_tai_us(rx_asm_us));
    }
}

static void handle_diag_tm_sdu(std::span<const std::byte> data) {
    if (data.size() != rc::kDiagSduUserBytes) {
        return;
    }
    uint8_t user[rc::kDiagSduUserBytes];
    for (std::size_t i = 0U; i < rc::kDiagSduUserBytes; ++i) {
        user[i] = static_cast<uint8_t>(data[i]);
    }
    rc::DiagTmFields diag{};
    if (!rc::unpack_diag_sdu_user(user, rc::kDiagSduUserBytes, &diag)) {
        return;
    }
    g_timingState.last_rx_diag = diag;
    g_timingState.last_rx_diag_valid = true;
    g_timingState.last_tx_fsn = diag.last_tx_fsn;
    g_timingState.time_dist_rx_count = diag.time_dist_rx_count;
    g_timingState.time_dist_synced =
        (diag.flags & rc::kDiagFlagTimeDistSynced) != 0U;
    uint64_t matched_rx_tai_us = 0ULL;
    if (((diag.flags & rc::kDiagFlagTxTagValid) != 0U) &&
        find_tag_hist(g_timingState.rx_hist, diag.last_tx_fsn, &matched_rx_tai_us)) {
        const uint64_t veh_tx_tai =
            rc::cuc42_to_tai_us(diag.tx_tag_coarse_s, diag.tx_tag_fine);
        g_timingState.corr_err_us = static_cast<int32_t>(
            static_cast<int64_t>(veh_tx_tai) - static_cast<int64_t>(matched_rx_tai_us));
        g_timingState.corr_valid = true;
    }
    uint64_t matched_tx_tai_us = 0ULL;
    if (((diag.flags & rc::kDiagFlagRxTagValid) != 0U) &&
        find_tag_hist(g_timingState.tx_hist, diag.last_rx_fsn, &matched_tx_tai_us)) {
        const uint64_t veh_rx_tai =
            rc::cuc42_to_tai_us(diag.rx_tag_coarse_s, diag.rx_tag_fine);
        g_timingState.corr_rx_err_us = static_cast<int32_t>(
            static_cast<int64_t>(matched_tx_tai_us) - static_cast<int64_t>(veh_rx_tai));
    }
}

static bool read_gps_sod(uint32_t* sod, void* /*ctx*/) {
    shared_sensor_data_t snap = {};
    if (!seqlock_read(&g_sensorSeqlock, &snap) || !snap.gps_time_valid) {
        return false;
    }
    *sod = (static_cast<uint32_t>(snap.gps_hour) * 3600U) +
           (static_cast<uint32_t>(snap.gps_minute) * 60U) +
           static_cast<uint32_t>(snap.gps_second);
    return true;
}

static bool env_process_fd_command(rc::VehicleFdCmd cmd, void* /*ctx*/) {
    rc::CommandType fd_cmd = rc::CommandType::kDisarm;
    switch (cmd) {
    case rc::VehicleFdCmd::kArm:    fd_cmd = rc::CommandType::kArm;    break;
    case rc::VehicleFdCmd::kDisarm: fd_cmd = rc::CommandType::kDisarm; break;
    case rc::VehicleFdCmd::kAbort:  fd_cmd = rc::CommandType::kAbort;  break;
    }
    return AO_FlightDirector_process_command(static_cast<int>(fd_cmd));
}

static void env_notify_prearm_fail(void* /*ctx*/) {
    AO_Notify_post_prearm_fail();
}

static void env_publish_beacon_manual(void* ctx) {
    auto* me = static_cast<TelemAo*>(ctx);
    // GCS-initiated manual beacon. Static const event (QP publish must outlive call).
    static QEvt const kBeaconCmdEvt = QEVT_INITIALIZER(rc::SIG_BEACON_MANUAL);
    QActive_publish_(&kBeaconCmdEvt, &me->super, me->super.prio);
}

static bool env_is_ground_state(void* /*ctx*/) {
    return AO_FlightDirector_is_ground_state();
}

static bool env_tx_high_power_enabled(void* /*ctx*/) {
    return AO_Radio_tx_high_power_enabled();
}

static bool env_is_fsk_modem(void* /*ctx*/) {
#ifndef ROCKETCHIP_HOST_TEST
    return AO_Radio_active_modem() == Sx1276Modem::kFsk;
#else
    return false;
#endif
}

static const rc::RadioConfig* env_get_runtime_config(void* /*ctx*/) {
    return AO_Radio_get_runtime_config();
}

static void env_request_radio_config(const rc::RadioConfig& cfg, void* /*ctx*/) {
    AO_Radio_request_config(cfg);
}

static rc::VehicleCmdEnv make_vehicle_cmd_env(TelemAo* me) {
    rc::VehicleCmdEnv env{};
    env.ctx                   = me;
    env.process_fd_command    = &env_process_fd_command;
    env.notify_prearm_fail    = &env_notify_prearm_fail;
    env.publish_beacon_manual = &env_publish_beacon_manual;
    env.is_ground_state       = &env_is_ground_state;
    env.tx_high_power_enabled = &env_tx_high_power_enabled;
    env.is_fsk_modem          = &env_is_fsk_modem;
    env.get_runtime_config    = &env_get_runtime_config;
    env.request_radio_config  = &env_request_radio_config;
    env.get_gps_sod           = &read_gps_sod;
    return env;
}

static bool env_request_comm_change(uint8_t idx, void* /*ctx*/) {
    return AO_Telemetry_request_comm_change(idx);
}

#ifdef ROCKETCHIP_JOB_STATION
static bool env_retarget_tminus_sod(uint32_t sod, uint32_t t_ms, void* /*ctx*/) {
    return ansi_dashboard_retarget_tminus_sod(sod, t_ms);
}

static void env_note_tminus_latency(bool valid, int32_t latency_s, void* /*ctx*/) {
    ansi_dashboard_note_latency(valid, latency_s);
}

static bool env_consume_ack_suppress(void* /*ctx*/) {
    if (g_fault_station_ack_suppress_remaining > 0) {
        g_fault_station_ack_suppress_remaining =
            g_fault_station_ack_suppress_remaining - 1;
        return true;
    }
    return false;
}
#endif

static rc::StationCmdEnv make_station_cmd_env() {
    rc::StationCmdEnv env{};
    env.get_runtime_config    = &env_get_runtime_config;
    env.tx_high_power_enabled = &env_tx_high_power_enabled;
    env.request_radio_config  = &env_request_radio_config;
    env.request_comm_change   = &env_request_comm_change;
    env.get_station_gps_sod   = &read_gps_sod;
#ifdef ROCKETCHIP_JOB_STATION
    env.retarget_tminus_sod        = &env_retarget_tminus_sod;
    env.note_tminus_latency        = &env_note_tminus_latency;
    env.consume_ack_suppress_fault = &env_consume_ack_suppress;
    env.enable_side_effects        = true;
#else
    env.enable_side_effects        = false;
#endif
    return env;
}

// FOP-P values for the command latch. NN(R) is only ever stored from a valid
// PLCW (fopPOnPlcw), so a raw or invalid PLCW cannot reach it (211.0-B-6 7.2.3.1.2).
static rc::CmdLatchFopView cmd_latch_fop_view() {
    return rc::CmdLatchFopView{
        g_pump.copp.fop.nn_r,
        g_pump.copp.fop.initialize_n,
        starcom::ccsds::coppRetransmitCount(g_pump.copp),
    };
}

// ============================================================================
// Starcom MAC / PHY Bridge
// ============================================================================

#ifndef ROCKETCHIP_HOST_TEST
static rc::RadioConfig radio_from_catalog(uint8_t idx) {
    const rc::RadioConfig* cur = AO_Radio_get_runtime_config();
    rc::RadioConfig cfg = (cur != nullptr) ? *cur : rc::kDefaultRocketRadioConfig;
    if (idx >= rc::kRadioConfigTableSize) {
        return cfg;
    }
    const auto& e = rc::kRadioConfigTable[idx];
    cfg.bandwidth_khz    = e.bw_khz;
    cfg.nav_rate_hz      = e.nav_rate_hz;
    cfg.spreading_factor = e.sf;
    cfg.coding_rate      = e.cr;
    return cfg;
}

static bool g_commChangeArmed = false;
static rc::RadioConfig g_commChangePending = rc::kDefaultRocketRadioConfig;
static rc::starcom_adapt::CommCatalogSelection g_commChangePendingSel{};
static uint32_t g_pumpEventsLostLogged = 0;

static bool starcom_tx_path_busy() {
    return AO_Radio_tx_active() || (g_scTxRing.pending() != 0U) ||
           g_pump.spdu_on_air;
}

// End a local hop that will not complete. Keep the old PHY.
static void starcom_end_hop(starcom::ccsds::MacNotify n) {
    if (n == starcom::ccsds::MacNotify::comm_change_failed) {
        const auto idx = g_pump.pending_catalog_idx;
        rc::starcom_adapt::pump_cancel_comm_change(g_pump);
        g_commChangeArmed = false;
        rc::rc_log("[SC] COMM_CHANGE cancelled idx=%u\n",
                   static_cast<unsigned>(idx));
    }
    // A new session (hail fail) ends the hop. Do not keep TX held.
    if (g_commChangeArmed && !g_pump.local_comm_change) {
        g_commChangeArmed = false;
    }
}

// comm_change_revert (limit false): no E68 inside Comm_Change_Lifetime.
// token_pass_limit (limit true): 211.0-B-6 Table 6-10 E83 (caller) or
// project addition PA4 (responder). Both reconfigure the transceiver back
// to the initial Hail settings (ruling HC1: the boot default).
static void starcom_back_to_hail(bool limit) {
    g_commChangeArmed = false;
    g_commChangePendingSel = rc::starcom_adapt::CommCatalogSelection{};
    if (limit) {
        rc::starcom_adapt::pump_cancel_comm_change(g_pump);
    } else {
        g_pump.local_comm_change = false;
    }
    if (g_pump.mac.hail_cv.has_pl_tx &&
        rc::starcom_adapt::pl_ext_is_fsk(g_pump.mac.hail_cv.pl_tx)) {
        AO_Radio_request_fsk_config(rc::kFskHailingCatalogIdx,
                                    rc::kFskHailingCatalogIdx);
    } else {
        AO_Radio_request_config(
            radio_from_catalog(
                rc::starcom_adapt::pump_hail_catalog_idx(g_pump)));
    }
    rc::rc_log(limit ? "[SC] token pass limit, back to hail\n"
                     : "[SC] COMM_CHANGE revert hail\n");
}

static void starcom_handle_mac_notify(starcom::ccsds::MacNotify n) {
    if (n == starcom::ccsds::MacNotify::comm_change_apply_rx &&
        g_pump.pending_catalog_valid) {
        g_commChangePendingSel = g_pump.pending_selection;
        g_commChangeArmed = true;
        if (g_commChangePendingSel.is_fsk) {
            AO_Radio_load_fsk_rx_config(g_commChangePendingSel.tx_idx);
            rc::rc_log("[SC] COMM_CHANGE FSK RX armed tx=%u rx=%u\n",
                       static_cast<unsigned>(g_commChangePendingSel.tx_idx),
                       static_cast<unsigned>(g_commChangePendingSel.rx_idx));
        } else {
            g_commChangePending = radio_from_catalog(g_pump.pending_catalog_idx);
            AO_Radio_load_rx_config(g_commChangePending);
            rc::rc_log("[SC] COMM_CHANGE RX armed idx=%u BW=%u nav=%u\n",
                       static_cast<unsigned>(g_pump.pending_catalog_idx),
                       static_cast<unsigned>(g_commChangePending.bandwidth_khz),
                       static_cast<unsigned>(g_commChangePending.nav_rate_hz));
        }
    } else if (n == starcom::ccsds::MacNotify::comm_change_ok) {
        g_pump.local_comm_change = false;
        g_commChangeArmed = false;
        if (g_commChangePendingSel.is_fsk) {
            AO_Radio_request_fsk_config(g_commChangePendingSel.rx_idx,
                                        g_commChangePendingSel.tx_idx);
            rc::rc_log("[SC] COMM_CHANGE ok (FSK tx=%u rx=%u)\n",
                       static_cast<unsigned>(g_commChangePendingSel.rx_idx),
                       static_cast<unsigned>(g_commChangePendingSel.tx_idx));
        } else {
            AO_Radio_request_config(g_commChangePending);
            rc::rc_log("[SC] COMM_CHANGE ok\n");
        }
    } else if (n == starcom::ccsds::MacNotify::comm_change_revert ||
               n == starcom::ccsds::MacNotify::token_pass_limit) {
        const bool limit = (n == starcom::ccsds::MacNotify::token_pass_limit);
        starcom_back_to_hail(limit);
        if (limit) {
            rc::AO_RfManager_on_mac_link_loss(
                rc::RfMacLossReason::kTokenPassLimit);
        }
    } else if (n == starcom::ccsds::MacNotify::carrier_loss_timer) {
        rc::rc_log("[SC] carrier loss timer (E85)\n");
        rc::AO_RfManager_on_mac_link_loss(
            rc::RfMacLossReason::kCarrierLossTimer);
    } else if (n == starcom::ccsds::MacNotify::end_session) {
        rc::AO_RfManager_on_mac_link_loss(
            rc::RfMacLossReason::kSessionLeft);
    } else if (n == starcom::ccsds::MacNotify::hail_ok) {
        rc::rc_log("[SC] hail ok\n");
    } else if (n == starcom::ccsds::MacNotify::hail_fail) {
        // c10: 211.0 4.2.2.5.4-5 is abort + notify only.
        rc::rc_log("[SC] hail fail\n");
    } else if (n == starcom::ccsds::MacNotify::time_distribution_rx) {
        handle_time_dist_rx();
    }
    starcom_end_hop(n);
}

static void starcom_poll_mac_radio() {
    rc::flash_gate_note_mac_poll();  // Measurement only (FSK item 2)
    rc::starcom_log_comm_change_air(g_pump, g_pumpEventsLostLogged);
    // Drain the Annex D queue and the PHY request (W5: a 4-entry ring plus
    // one extra poll, so a second notification in the same tick is not lost).
    constexpr std::size_t kMaxNotifyDrain = starcom::ccsds::kMacNotifyQueueCap + 2U;
    for (std::size_t i = 0U; i < kMaxNotifyDrain; ++i) {
        const auto n = rc::starcom_adapt::pump_poll_mac_notify(g_pump);
        if (n == starcom::ccsds::MacNotify::none) {
            break;
        }
        starcom_handle_mac_notify(n);
    }
    // E69 (ruling J4): responder applies TX and RX immediately upon COMM_CHANGE receipt.
    if (g_pump.remote_apply_now && g_pump.pending_catalog_valid) {
        const auto idx = g_pump.pending_catalog_idx;
        const auto sel = g_pump.pending_selection;
        g_pump.remote_apply_now = false;
        AO_Radio_set_controls(rc::starcom_adapt::pump_radio_controls(g_pump));
        rc::rc_log("[SC] COMM_CHANGE remote armed idx=%u\n",
                   static_cast<unsigned>(idx));
        if (sel.is_fsk) {
            AO_Radio_request_fsk_config(sel.tx_idx, sel.rx_idx);
        } else {
            g_commChangePending = radio_from_catalog(idx);
            AO_Radio_request_config(g_commChangePending);
        }
        rc::rc_log("[SC] COMM_CHANGE remote apply idx=%u\n",
                   static_cast<unsigned>(idx));
    }
    // Read the MAC again, not phy: the controls must follow the MAC as it is
    // after any apply above (AO_Telemetry_on_radio_phy_applied).
    AO_Radio_set_controls(rc::starcom_adapt::pump_radio_controls(g_pump));
    rc::AO_RfManager_sync_mac_link(
        static_cast<uint8_t>(g_pump.mac.mode),
        static_cast<uint8_t>(g_pump.mac.state),
        g_pump.copp.fop.plcw_heard);
}

// 3.1 rows C2, C3: the radio's receiver status evidence into the MAC signals.
static void starcom_take_modem_sample() {
    rc::starcom_adapt::pump_note_modem_sample(
        g_pump, AO_Radio_take_modem_sample(),
        static_cast<starcom::ccsds::Tick>(now_ms()));
}
#endif

// ============================================================================
// Starcom TX Drain & Nav/ACK Submit
// ============================================================================

static void starcom_on_frame_selected() {
#ifdef ROCKETCHIP_JOB_STATION
    // Send New SEQ Frame reports V(S) to the I/O sublayer (211.0-B-6 7.2.3.1.8 f).
    if (g_pump.copp.fop.last_send_kind == starcom::ccsds::FopPSend::new_seq) {
        rc::station_cmd_note_new_seq(g_stationCmd, g_pump.copp.fop.last_send_fsn);
    }
#endif
}

static void starcom_post_tx_evt(rc::RadioTxEvt* evt) {
    QACTIVE_POST(AO_Radio, &evt->super, AO_Telemetry);
    radio_rate_inc_pltu_post();
}

static bool starcom_drain_to_radio() {
#ifndef ROCKETCHIP_HOST_TEST
    if (AO_Radio_tx_active()) {
        return false;
    }
    {
        const auto phy = rc::starcom_adapt::pump_mac_phy(g_pump);
        if (g_pump.mac.mode == starcom::ccsds::MacMode::active &&
            !phy.transmit) {
            return false;
        }
    }
#endif
    if (g_timingState.send_diag_pending &&
        (static_cast<int32_t>(now_ms() - g_timingState.diag_ready_ms) >= 0) &&
        !g_vehicleCmd.pending_ack_valid) {
        if (g_pump.copp.exp_full) {
            g_pump.copp.exp_full = false;
            g_pump.copp.exp_len = 0;
        }
        (void)submit_diag_tm_packet(&g_telemAo);
    }
    if (g_timingState.pending_td_stamp &&
        (starcom::ccsds::macFifoSource(g_pump.mac) ==
         starcom::ccsds::MacFifoSource::spdu) &&
        g_pump.mac.time_dist_pending && (g_pump.mac.mac_queue_len == 0U)) {
        stamp_pending_time_dist();
    }
    return rc::drain_frames(g_pump, g_scTxRing, kStarcomDrainCap,
                            starcom_post_tx_evt, starcom_on_frame_selected);
}

static void send_pending_ack_if_any() {
    if (!g_vehicleCmd.pending_ack_valid) {
        return;
    }
    // TX busy: keep the latch and retry. 211.0 7.3.1 RE3: expedited ACK.
    if (AO_Radio_tx_active()) {
        return;
    }
    std::byte pkt[6u + rc::kAckSduMaxUserBytes];
    const auto n = rc::starcom_adapt::pump_pack_ack_packet(
        g_pump, pkt, g_vehicleCmd.pending_ack);
    if (!n.has_value() || *n == 0) {
        return;
    }
    // One exp slot; drop unsent nav so the ACK can submit.
    if (g_pump.copp.exp_full) {
        g_pump.copp.exp_full = false;
        g_pump.copp.exp_len = 0;
    }
    const auto sub = rc::starcom_adapt::pump_submit_sdu(
        g_pump, std::span<const std::byte>(pkt, *n), true);
    if (!sub.has_value()) {
        return;
    }
    g_vehicleCmd.pending_ack_valid = false;
    rc::rc_log("[SC] ack SDU id=%u seq=%u\n",
               static_cast<unsigned>(g_vehicleCmd.pending_ack.cmd_id),
               static_cast<unsigned>(g_vehicleCmd.pending_ack.cmd_seq));
    starcom_drain_to_radio();
}

static bool nav_submit_due(TelemAo* me) {
    uint8_t hz = me->rate_hz;
    if (hz == 0U) {
        hz = 5U;
    }
    if ((kTelemTickHz % hz) == 0U) {
        const uint8_t ticks_per_nav = static_cast<uint8_t>(kTelemTickHz / hz);
        if (g_navTickAcc < ticks_per_nav) {
            g_navTickAcc++;
        }
        return g_navTickAcc >= ticks_per_nav;
    }
    const uint32_t t = now_ms();
    return ((t - me->last_tx_ms) + 1U >= me->interval_ms);
}

static bool starcom_tx_held_to_spdu() {
#ifndef ROCKETCHIP_HOST_TEST
    if (g_commChangeArmed) {
        const auto src = rc::starcom_adapt::pump_fifo_source(g_pump);
        if (src == starcom::ccsds::MacFifoSource::spdu ||
            src == starcom::ccsds::MacFifoSource::plcw) {
            (void)starcom_drain_to_radio();
        }
        return true;
    }
    const auto phy = rc::starcom_adapt::pump_mac_phy(g_pump);
    const auto mode = g_pump.mac.mode;
    // 211.0 table 6-10 S2 / 6.5.1: connecting-L TRANSMIT off.
    if (mode == starcom::ccsds::MacMode::connecting_l ||
        mode == starcom::ccsds::MacMode::inactive ||
        (mode == starcom::ccsds::MacMode::active &&
         (!phy.transmit || g_pump.mac.persistence))) {
        const auto src = rc::starcom_adapt::pump_fifo_source(g_pump);
        // E38 blocks user data. The owed PLCW still has to leave before E39.
        if (phy.transmit &&
            (src == starcom::ccsds::MacFifoSource::spdu ||
             src == starcom::ccsds::MacFifoSource::plcw)) {
            (void)starcom_drain_to_radio();
        }
        return true;
    }
#endif
    return false;
}

static uint32_t fsk_active_s50_sym_bps() {
#ifndef ROCKETCHIP_HOST_TEST
    const RadioAoState* rs = AO_Radio_get_state();
    if ((rs == nullptr) || (rs->active_modem != Sx1276Modem::kFsk) ||
        (g_pump.mac.mode != starcom::ccsds::MacMode::active) ||
        (g_pump.mac.state != starcom::ccsds::MacState::s50) ||
        !g_pump.mac.wait_armed) {
        return 0U;
    }
    const uint8_t idx = (rs->fsk_tx_idx < rc::kFskCatalogSize)
        ? rs->fsk_tx_idx : rc::kFskHailingCatalogIdx;
    return rc::kFskCatalogTable[idx].symbol_rate_bps;
#else
    return 0U;
#endif
}

// At 2k/4k FSK, flush an imminent PLCW just before Send_Duration expires so
// plcw_repeat_interval cannot expire mid-token in S56 and collide with Station's turn.
static void fsk_s50_flush_imminent_plcw() {
#ifndef ROCKETCHIP_HOST_TEST
    const uint32_t sym_bps = fsk_active_s50_sym_bps();
    if ((sym_bps == 0U) || (sym_bps > rc::kRadioFskLowRateMaxBps) ||
        g_pump.mac.persistence || g_pump.copp.sys.need_plcw) {
        return;
    }
    const uint32_t guard_ms =
        rc::ao_radio_fsk_frame_air_ms(sym_bps, 15U) + 80U;
    if ((g_pump.mac.wait_left <= guard_ms) &&
        (g_pump.mac.plcw_left <= guard_ms)) {
        starcom::ccsds::macSetNeedPlcw(g_pump.mac, true);
    }
#endif
}

// Slow FSK (2..16 ksym/s): avoid starting a nav U-frame that would overrun
// Send_Duration (wait_left) or pipeline behind an active slow TX.
static bool fsk_s50_nav_fits_send_duration() {
#ifndef ROCKETCHIP_HOST_TEST
    const uint32_t sym_bps = fsk_active_s50_sym_bps();
    if ((sym_bps == 0U) || (sym_bps > 16000U)) {
        return true;
    }
    if (AO_Radio_tx_active() || (g_scTxRing.pending() != 0U)) {
        return false;
    }
    const uint32_t nav_air_ms = rc::ao_radio_fsk_frame_air_ms(
        sym_bps, rc::kRadioConfigNavPltuBytes);
    return g_pump.mac.wait_left >= (nav_air_ms + 80U);
#else
    return true;
#endif
}

// 211.0 table 6-14: drain NEED_PLCW / seq / exp before submitting a new nav packet.
// Returns true if nav submission should defer this tick because seq/exp is still queued.
static bool drain_priority_copp_before_nav() {
    if ((g_pump.copp.seq_n == 0) && !g_pump.copp.exp_full &&
        !g_pump.copp.sys.need_plcw) {
        return false;
    }
    (void)starcom_drain_to_radio();
#ifndef ROCKETCHIP_HOST_TEST
    if (!AO_Radio_tx_active() &&
        ((g_pump.copp.seq_n != 0) || g_pump.copp.exp_full ||
         g_pump.copp.sys.need_plcw)) {
        (void)starcom_drain_to_radio();
    }
#endif
    return (g_pump.copp.seq_n != 0) || g_pump.copp.exp_full;
}

static void encode_and_send(TelemAo* me) {
    if (starcom_tx_held_to_spdu()) {
        return;
    }

    send_pending_ack_if_any();
    fsk_s50_flush_imminent_plcw();

    if (drain_priority_copp_before_nav()) {
        return;
    }

    if (!me->telem_valid) {
        return;
    }

    if (!nav_submit_due(me)) {
        const auto src = rc::starcom_adapt::pump_fifo_source(g_pump);
        if (src == starcom::ccsds::MacFifoSource::spdu) {
            (void)starcom_drain_to_radio();
        }
        return;
    }
#ifndef ROCKETCHIP_JOB_STATION
    // While RF CFDP offload is active on the ground, keep live nav at 2 Hz so
    // bulk Class 2 PDUs get most of the half-duplex airtime.
    if (g_cfdpRf.active() && ((now_ms() - me->last_tx_ms) < 500U)) {
        return;
    }
#endif
    if (!g_scTxRing.room()) {
        // Two frames already posted this run: nav waits one tick (still due next tick).
        return;
    }
    if (!fsk_s50_nav_fits_send_duration()) {
        return;
    }
    g_navTickAcc = 0;
    me->last_tx_ms = now_ms();
    radio_rate_inc_nav_submit();

    if (AO_FlightDirector_is_initialized()) {
        me->latest_telem.flight_state = static_cast<uint8_t>(
            AO_FlightDirector_get_director()->state.current_phase);
    }

    std::byte pkt[6u + rc::kNavSduUserBytes];
    const auto n = rc::starcom_adapt::pump_pack_nav_packet(
        g_pump, pkt, me->latest_telem);
    if (!n.has_value() || *n == 0) {
        return;
    }
    (void)rc::starcom_adapt::pump_submit_sdu(
        g_pump, std::span<const std::byte>(pkt, *n), true);
    (void)starcom_drain_to_radio();
}

// ============================================================================
// Phase 3: Proximity-1 RF CFDP Class 2 Helpers (APID 0x01F)
// ============================================================================

#ifdef ROCKETCHIP_JOB_STATION
static void station_emit_cfdp_usb_frame(std::span<const std::byte> sp) {
    g_cfdpRelayLastMs = now_ms();
#ifndef ROCKETCHIP_HOST_TEST
    if (!tud_ready() || sp.empty() ||
        (sp.size() > rc::logging::kCfdpRfMaxSpacePacketBytes)) {
        return;
    }
    const size_t total = rc::logging::kCfdpUsbFrameHeaderBytes + sp.size();
    if (tud_cdc_write_available() < total) {
        return;
    }
    uint8_t hdr[rc::logging::kCfdpUsbFrameHeaderBytes] = {
        rc::logging::kCfdpUsbSync0,
        rc::logging::kCfdpUsbSync1,
        static_cast<uint8_t>((sp.size() >> 8U) & 0xFFU),
        static_cast<uint8_t>(sp.size() & 0xFFU),
    };
    tud_cdc_write(hdr, sizeof(hdr));
    tud_cdc_write(sp.data(), static_cast<uint32_t>(sp.size()));
#else
    (void)sp;
#endif
}

static void station_service_cfdp_uplink(bool tx_busy) {
    if ((g_cfdpUplinkLen == 0U) || tx_busy || starcom_tx_held_to_spdu() ||
        g_pump.copp.exp_full || !g_scTxRing.room()) {
        return;
    }
    const auto sp_bytes = std::as_bytes(
        std::span<const uint8_t>(g_cfdpUplinkBuf.data(), g_cfdpUplinkLen));
    const auto sub = rc::starcom_adapt::pump_submit_sdu(g_pump, sp_bytes, true);
    if (sub.has_value()) {
        g_cfdpUplinkLen = 0U;
        (void)starcom_drain_to_radio();
    }
}
#else
static rc::logging::CfdpRfGateInput vehicle_cfdp_gate() {
    rc::logging::CfdpRfGateInput g{};
    g.logger_state = AO_Logger_state();
    if (AO_FlightDirector_is_initialized()) {
        const rc::FlightDirector* fd = AO_FlightDirector_get_director();
        g.phase = fd->state.current_phase;
        g.abort_quiescent = (g.phase == rc::FlightPhase::kAbort) &&
                            (fd->state.markers.landing_ms != 0U);
    } else {
        g.phase = rc::FlightPhase::kIdle;
    }
    return g;
}

static void vehicle_handle_cfdp_erase(bool magic_ok) {
    rc::logging::CfdpRfEraseStatus st = rc::logging::CfdpRfEraseStatus::kStarted;
    if (!AO_Logger_is_initialized()) {
        st = rc::logging::CfdpRfEraseStatus::kLoggerNotInit;
    } else if (!magic_ok) {
        st = rc::logging::CfdpRfEraseStatus::kBadMagic;
    } else if (g_cfdpRf.active() || AO_Logger_erase_active()) {
        st = rc::logging::CfdpRfEraseStatus::kBusy;
    } else if (!rc::logging::cfdp_rf_explicit_erase_permitted(
                   vehicle_cfdp_gate(), magic_ok, g_cfdpRf.active())) {
        st = rc::logging::CfdpRfEraseStatus::kStateGateRefused;
    } else if (!AO_Logger_request_erase()) {
        st = rc::logging::CfdpRfEraseStatus::kNothingToErase;
    }
    g_cfdpCtrlReplyLen = rc::logging::cfdp_rf_encode_erase_reply_sp(
        g_cfdpCtrlReply.data(), g_cfdpCtrlReply.size(),
        g_cfdpRf.next_sp_seq(), st);
}

static void vehicle_handle_cfdp_ctrl(std::span<const std::byte> data) {
    rc::logging::CfdpRfCtrlRequest req{};
    if (!rc::logging::cfdp_rf_decode_ctrl_request(data, &req)) {
        return;
    }
    if (req.op == rc::logging::CfdpRfCtrlOp::kAbortOffload) {
        g_cfdpRf.reset();
        return;
    }
    if (req.op == rc::logging::CfdpRfCtrlOp::kEraseAll) {
        vehicle_handle_cfdp_erase(req.erase_magic_ok);
        return;
    }
    if (req.op == rc::logging::CfdpRfCtrlOp::kListSessions) {
        std::array<rc::log_store::SessionSpan, rc::log_store::kMaxSessions> spans{};
        const uint16_t cnt = AO_Logger_is_initialized()
            ? AO_Logger_list_sessions(spans.data(), spans.size())
            : 0U;
        const auto stats = AO_Logger_get_store_stats();
        g_cfdpCtrlReplyLen = rc::logging::cfdp_rf_encode_session_list_sp(
            g_cfdpCtrlReply.data(), g_cfdpCtrlReply.size(),
            g_cfdpRf.next_sp_seq(), spans.data(), cnt,
            {stats.used_pages, stats.total_pages});
        return;
    }
    if (req.op != rc::logging::CfdpRfCtrlOp::kStartSession) {
        return;
    }
    rc::logging::CfdpRfRefusalReason reason =
        rc::logging::CfdpRfRefusalReason::kNone;
    rc::log_store::SessionSpan span{};
    if (!AO_Logger_is_initialized()) {
        reason = rc::logging::CfdpRfRefusalReason::kLoggerNotInit;
    } else {
        bool found = false;
        if (req.session_id == 0U) {
            std::array<rc::log_store::SessionSpan, rc::log_store::kMaxSessions> all{};
            const uint16_t cnt = AO_Logger_list_sessions(all.data(), all.size());
            if (cnt > 0U) {
                span = all[cnt - 1U];
                found = true;
            }
        } else {
            found = AO_Logger_find_session(req.session_id, &span);
        }
        if (!found) {
            reason = rc::logging::CfdpRfRefusalReason::kSessionNotFound;
        } else {
            reason = g_cfdpRf.begin(
                vehicle_cfdp_gate(), span, req.tx_seq_num, now_ms());
        }
    }
    if (reason != rc::logging::CfdpRfRefusalReason::kNone) {
        g_cfdpCtrlReplyLen = rc::logging::cfdp_rf_encode_refusal_sp(
            g_cfdpCtrlReply.data(), g_cfdpCtrlReply.size(),
            g_cfdpRf.next_sp_seq(), reason, req.session_id);
    }
}

static void vehicle_handle_cfdp_rx(std::span<const std::byte> data) {
    if (rc::logging::cfdp_rf_is_ctrl_payload(data)) {
        vehicle_handle_cfdp_ctrl(data);
        return;
    }
    (void)g_cfdpRf.on_rx_pdu(data, now_ms());
}

static bool vehicle_is_fsk_modem() {
#ifndef ROCKETCHIP_HOST_TEST
    const RadioAoState* rs = AO_Radio_get_state();
    return (rs != nullptr) && (rs->active_modem == Sx1276Modem::kFsk);
#else
    return false;
#endif
}

static void vehicle_service_cfdp_rf(bool tx_busy) {
    const uint32_t t = now_ms();
    const auto gate = vehicle_cfdp_gate();
    g_cfdpRf.tick(gate, t);

    if (tx_busy || starcom_tx_held_to_spdu() || g_pump.copp.exp_full ||
        g_vehicleCmd.pending_ack_valid || !g_scTxRing.room()) {
        return;
    }
    if (g_cfdpCtrlReplyLen > 0U) {
        const auto sp = std::as_bytes(
            std::span<const uint8_t>(g_cfdpCtrlReply.data(), g_cfdpCtrlReplyLen));
        if (rc::starcom_adapt::pump_submit_sdu(g_pump, sp, true).has_value()) {
            g_cfdpCtrlReplyLen = 0U;
            g_cfdpLastTxMs = t;
            (void)starcom_drain_to_radio();
        }
        return;
    }
    if ((t - g_cfdpLastTxMs) < kCfdpRfMinTxGapMs) {
        return;
    }
    std::array<uint8_t, rc::logging::kCfdpRfFskChunkBytes> chunk{};
    size_t chunk_len = 0U;
    if (g_cfdpRf.needs_file_chunk()) {
        const size_t cap = rc::logging::cfdp_rf_max_chunk_bytes(vehicle_is_fsk_modem());
        const uint32_t rem = g_cfdpRf.next_chunk_max_bytes();
        const size_t want = (rem < cap) ? static_cast<size_t>(rem) : cap;
        chunk_len = AO_Logger_read_session(
            g_cfdpRf.session_id(), g_cfdpRf.next_file_offset(),
            chunk.data(), want);
    }
    std::array<uint8_t, rc::logging::kCfdpRfMaxSpacePacketBytes> sp_buf{};
    const size_t sp_len = g_cfdpRf.poll_tx_space_packet(
        gate, sp_buf.data(), sp_buf.size(), chunk.data(), chunk_len, t);
    if (sp_len > 0U) {
        const auto sp = std::as_bytes(std::span<const uint8_t>(sp_buf.data(), sp_len));
        if (rc::starcom_adapt::pump_submit_sdu(g_pump, sp, true).has_value()) {
            g_cfdpLastTxMs = t;
            (void)starcom_drain_to_radio();
        }
    }
}
#endif

// ============================================================================
// Starcom RX Path
// ============================================================================

static bool starcom_handle_nav_sdu(TelemAo* me, std::span<const std::byte> data,
                                   uint16_t seq) {
    rc::TelemetryState telem = {};
    uint8_t user[rc::kNavSduUserBytes];
    if (data.size() != rc::kNavSduUserBytes) {
        return false;
    }
    for (std::size_t i = 0; i < rc::kNavSduUserBytes; ++i) {
        user[i] = static_cast<uint8_t>(data[i]);
    }
    if (!rc::unpack_nav_sdu_user(user, rc::kNavSduUserBytes, &telem)) {
        return false;
    }
    me->rx_snapshot.telem  = telem;
    me->rx_snapshot.met_ms = telem.met_ms;
    me->rx_snapshot.seq    = seq;
    me->rx_snapshot.valid  = true;
    me->starcom_nav_sdu    = true;
    return true;
}

static bool starcom_handle_sdu(TelemAo* me, std::span<const std::byte> sdu) {
    const auto pkt = starcom::ccsds::decodeSpacePacket(sdu);
    if (!pkt) {
        return false;
    }
    // 133.0-B-2 §4.3.2: continuity is per APID on this end.
    rc::starcom_adapt::pump_note_rx_seq(
        g_pump, pkt->fields.apid, pkt->fields.seq_count);
    link_baseline_note_seq(static_cast<uint16_t>(pkt->fields.apid),
                           pkt->fields.seq_count);
    if (pkt->fields.apid == rc::starcom_adapt::kNavApid) {
        if (pkt->fields.telecommand) {
            return false;
        }
        return starcom_handle_nav_sdu(me, pkt->data, pkt->fields.seq_count);
    }
    if (pkt->fields.apid == rc::starcom_adapt::kDiagApid) {
        if (!pkt->fields.telecommand) {
            handle_diag_tm_sdu(pkt->data);
        }
        return false;
    }
    if (pkt->fields.apid == rc::starcom_adapt::kCfdpApid) {
#ifdef ROCKETCHIP_JOB_STATION
        if (!pkt->fields.telecommand) {
            station_emit_cfdp_usb_frame(sdu);
        }
#else
        if (pkt->fields.telecommand) {
            vehicle_handle_cfdp_rx(pkt->data);
        }
#endif
        return false;
    }
    if (pkt->fields.apid == rc::starcom_adapt::kCmdApid) {
        if (!pkt->fields.telecommand) {
            return false;
        }
        if (rc::vehicle_handle_cmd_sdu(g_vehicleCmd, make_vehicle_cmd_env(me),
                                       pkt->data)) {
            send_pending_ack_if_any();
        }
        return false;
    }
    if ((pkt->fields.apid != rc::starcom_adapt::kCmdAckApid) ||
        pkt->fields.telecommand) {
        return false;
    }
    rc::ccsds::CommandAckPayload ack{};
    uint8_t user[rc::kAckSduMaxUserBytes];
    if ((pkt->data.size() < rc::kAckSduBaseBytes) ||
        (pkt->data.size() > rc::kAckSduMaxUserBytes)) {
        return false;
    }
    const auto ack_len = static_cast<uint8_t>(pkt->data.size());
    for (uint8_t i = 0; i < ack_len; ++i) {
        user[i] = static_cast<uint8_t>(pkt->data[i]);
    }
    if (rc::unpack_ack_sdu_user(user, ack_len, &ack)) {
        rc::rc_log("[SC] ack SDU id=%u seq=%u\n",
                   static_cast<unsigned>(ack.cmd_id),
                   static_cast<unsigned>(ack.cmd_seq));
        (void)rc::station_cmd_apply_ack(
            g_stationCmd, make_station_cmd_env(), ack,
            cmd_latch_fop_view(), now_ms());
    }
    return false;
}

static bool note_starcom_pltu_crc(std::span<const std::byte> octets) {
    const auto pltu = starcom::ccsds::decodePltu(octets);
    if (pltu) {
        link_baseline_note_delivered();
        if constexpr (job::kRadioModeRx) {
            radio_rate_inc_rx_crc_ok();
        }
        return true;
    }
    if (pltu.error() == starcom::ccsds::Error::bad_crc) {
        link_baseline_note_crc_fail();
        if constexpr (job::kRadioModeRx) {
            radio_rate_inc_rx_crc_fail();
        }
    }
    return false;
}

struct DirectRxCapture {
    std::span<const std::byte> sdu{};
    bool received = false;
};

static void capture_rx_sdu(void* ctx, std::span<const std::byte> data,
                           bool /*expedited*/) noexcept {
    auto* cap = static_cast<DirectRxCapture*>(ctx);
    cap->sdu = data;
    cap->received = true;
}

static void starcom_handle_rx(TelemAo* me, const rc::RadioRxEvt* rx_evt) {
    std::byte in[256];
    const uint8_t n = rx_evt->len;
    if (n == 0) {
        return;
    }
    for (uint8_t i = 0; i < n; ++i) {
        in[i] = std::byte{rx_evt->buf[i]};
    }
    if (note_starcom_pltu_crc(std::span<const std::byte>(in, n))) {
        note_rx_pltu_time_tag(std::span<const std::byte>(in, n),
                              rx_evt->rx_asm_us);
        me->starcom_rx_ok_count++;
        me->starcom_last_rx_ms = now_ms();
        me->starcom_last_rx_rssi = rx_evt->rssi;
        me->starcom_last_rx_snr = rx_evt->snr;
        me->starcom_last_rx_sens_dbm = rx_evt->rx_sens_dbm;
    }
#ifndef ROCKETCHIP_HOST_TEST
    starcom_take_modem_sample();  // carrier and lock evidence come before the frame
#endif
    // 211.0-B-6 §7.3.3 (R-47 / DLL-140): receive FARM-P accepted U-frames directly
    // via zero-copy span into `in` without internal rx_q depth or 64-octet drops.
    DirectRxCapture rx_cap{};
    rc::starcom_adapt::pump_set_rx_sink(g_pump, &capture_rx_sdu, &rx_cap);
    rc::starcom_adapt::pump_handle_air(
        g_pump, std::span<const std::byte>(in, n));
    rc::starcom_adapt::pump_set_rx_sink(g_pump, nullptr, nullptr);
#ifdef ROCKETCHIP_JOB_STATION
    rc::station_cmd_step_delivery(g_stationCmd, cmd_latch_fop_view(), now_ms());
#endif
#ifndef ROCKETCHIP_HOST_TEST
    starcom_poll_mac_radio();
#endif
    starcom_drain_to_radio();
    if (rx_cap.received && !rx_cap.sdu.empty()) {
        if (starcom_handle_sdu(me, rx_cap.sdu)) {
#ifndef ROCKETCHIP_HOST_TEST
            rc::usb_gcs_dispatch_nav_mavlink(
                me->usb_gcs, me->rx_snapshot.telem, now_ms());
            rc::usb_gcs_dispatch_nav_csv(
                me->rx_snapshot.seq, rx_evt->rssi, rx_evt->snr);
#else
            (void)me;
#endif
        }
    }
}

static void handle_rx_packet(TelemAo* me, const rc::RadioRxEvt* rx_evt) {
#ifdef ROCKETCHIP_JOB_STATION
    // Inject RX drop (runtime-gated; 0 on production boots).
    if (g_fault_station_rx_drop_remaining > 0) {
        g_fault_station_rx_drop_remaining = g_fault_station_rx_drop_remaining - 1;
        return;
    }
#endif
    starcom_handle_rx(me, rx_evt);
}

static bool vehicle_on_usb_cmd(uint16_t command, float param1) {
    rc::CommandType fd_cmd = rc::CommandType::kDisarm;
    if (command == rc::kVehicleCmdArmDisarm) {
        fd_cmd = (param1 > 0.5F) ? rc::CommandType::kArm
                                 : rc::CommandType::kDisarm;
    } else if (command == rc::kVehicleCmdFlightTermination) {
        fd_cmd = rc::CommandType::kAbort;
    } else {
        return false;
    }
#if !defined(ROCKETCHIP_DEV_MODE) && !defined(ROCKETCHIP_HOST_TEST)
    if ((fd_cmd == rc::CommandType::kArm) &&
        rc::kDefaultRocketProfile.usb_arm_inhibit &&
        stdio_usb_connected()) {
        rc::rc_log("ARM refused (USB_ARM_INH)\n");
        AO_Notify_post_prearm_fail();
        return false;
    }
#endif
    const bool accepted =
        AO_FlightDirector_process_command(static_cast<int>(fd_cmd));
    if (!accepted && (fd_cmd == rc::CommandType::kArm)) {
        AO_Notify_post_prearm_fail();
    }
    return accepted;
}

// ============================================================================
// State Handlers
// ============================================================================

static QState telem_ao_initial(TelemAo * const me, QEvt const * const e) {
    (void)e;

    rc::usb_gcs_init(me->usb_gcs);
    me->telem_valid = false;
    me->rate_hz = rc::kDefaultRocketRadioConfig.nav_rate_hz;
    if (me->rate_hz == 0) {
        me->rate_hz = 5;
    }
    me->interval_ms = 1000U / me->rate_hz;
    me->last_tx_ms = 0;

    // Subscribe to SIG_RADIO_RX from AO_Radio
    QActive_subscribe(&me->super, rc::SIG_RADIO_RX);
    QActive_subscribe(&me->super, rc::SIG_HEALTH_STATUS);  // health byte

    QTimeEvt_armX(&me->tick_timer, 1U, 1U);
    return Q_TRAN(&telem_ao_running);
}

static QState telem_ao_running(TelemAo * const me, QEvt const * const e) {
    switch (e->sig) {
    case SIG_TELEM_TICK: {
#if defined(ROCKETCHIP_DEV_MODE) && !defined(ROCKETCHIP_HOST_TEST)
        if (fsk_fec_bench_active()) {
            return Q_HANDLED();
        }
#endif
#if !defined(ROCKETCHIP_RADIO_OFF)  // bench build: no Starcom MAC pump
#ifndef ROCKETCHIP_HOST_TEST
        starcom_take_modem_sample();
        const bool tx_busy = starcom_tx_path_busy();
#else
        const bool tx_busy = (g_scTxRing.pending() != 0U) || g_pump.spdu_on_air;
#endif
        rc::starcom_adapt::pump_tick(
            g_pump, static_cast<starcom::ccsds::Tick>(now_ms()), tx_busy);
#ifndef ROCKETCHIP_HOST_TEST
        starcom_poll_mac_radio();
#endif
        starcom_drain_to_radio();  // 211.0 4.1.3.2: emit while TRANSMIT is on
#ifdef ROCKETCHIP_JOB_STATION
        station_service_cfdp_uplink(tx_busy);
#else
        vehicle_service_cfdp_rf(tx_busy);
#endif
        if constexpr (!job::kRadioModeRx) {
            encode_and_send(me);
        }
#else
        (void)encode_and_send;  // kept linked; unused in the radio-off build
#endif
        rc::usb_gcs_station_tick(
            me->usb_gcs, me->rx_snapshot.valid, me->rx_snapshot.telem,
            now_ms(), &AO_Telemetry_feed_usb_byte);
        return Q_HANDLED();
    }

    case rc::SIG_RADIO_RX: {
        const auto* rx_evt = rc::evt_cast<rc::RadioRxEvt>(e);
        handle_rx_packet(me, rx_evt);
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

QActive * const AO_Telemetry = &g_telemAo.super;

void AO_Telemetry_set_telem_snapshot(const rc::TelemetryState& telem) {
    g_telemAo.latest_telem = telem;
    g_telemAo.telem_valid = true;
}

bool AO_Telemetry_get_mavlink_output() {
    return AO_RCOS_get_output_mode() == StationOutputMode::kMavlink;
}

void AO_Telemetry_toggle_mavlink() {
    if (AO_RCOS_get_output_mode() == StationOutputMode::kMavlink) {
        AO_RCOS_set_output_mode(StationOutputMode::kCsv);
    } else {
        AO_RCOS_set_output_mode(StationOutputMode::kMavlink);
    }
}

uint8_t AO_Telemetry_cycle_rate() {
    static constexpr uint8_t kRates[] = {2, 5, 10};
    for (uint8_t i = 0; i < 3; i++) {
        if (kRates[i] == g_telemAo.rate_hz) {
            uint8_t next = kRates[(i + 1) % 3];
            AO_Telemetry_set_rate(next);
            return next;
        }
    }
    AO_Telemetry_set_rate(5);
    return 5;
}

static void power_on_starcom_session() {
    g_timingState = StarcomTimingState{};
    rc::starcom_adapt::pump_init_for_this_job(g_pump);
    starcom::ccsds::macSetContinuousTimeTag(g_pump.mac, true);
    constexpr bool kCaller = job::kRadioModeRx;
    constexpr starcom::ccsds::Tick kStationListenBeforeHailMs = 100U;
    rc::starcom_adapt::pump_power_on_listen_before_hail(
        g_pump, kCaller, static_cast<starcom::ccsds::Tick>(now_ms()),
        kStationListenBeforeHailMs);
}

void AO_Telemetry_on_radio_phy_applied() {
#ifndef ROCKETCHIP_HOST_TEST
    g_commChangeArmed = false;
    (void)rc::starcom_adapt::pump_set_max_frame_length(
        g_pump, AO_Radio_max_frame_length());
    {
        const RadioAoState* rs = AO_Radio_get_state();
        const auto base_mib = rc::starcom_adapt::flight_mac_mib(g_pump.local_scid);
        starcom::ccsds::Tick recv_ms = base_mib.receive_duration;
        if ((rs != nullptr) && (rs->active_modem == Sx1276Modem::kFsk)) {
            const uint8_t slow_idx =
                (rs->fsk_tx_idx < rs->fsk_rx_idx) ? rs->fsk_tx_idx : rs->fsk_rx_idx;
            if (slow_idx == 0U) {
                recv_ms = (recv_ms < 1400U) ? 1400U : recv_ms;
            } else if (slow_idx == 1U) {
                recv_ms = (recv_ms < 900U) ? 900U : recv_ms;
            }
        }
        g_pump.mac.mib.receive_duration = recv_ms;
    }
    starcom_take_modem_sample();
#endif
    rc::starcom_adapt::pump_on_phy_applied(g_pump);
    rc::rc_log("[SC] radio PHY applied, session kept\n");
    rc::rc_log("[SC] contact rx hdr=%lu pkt=%lu\n",
               static_cast<unsigned long>(g_pump.phy.last_contact.headers),
               static_cast<unsigned long>(g_pump.phy.last_contact.packets));
}

bool AO_Telemetry_request_comm_change(uint8_t catalog_idx) {
#ifndef ROCKETCHIP_HOST_TEST
    const bool tx_busy = starcom_tx_path_busy();
#else
    const bool tx_busy = (g_scTxRing.pending() != 0U) || g_pump.spdu_on_air;
#endif
    const bool ok = rc::starcom_adapt::pump_begin_comm_change(
        g_pump, catalog_idx, static_cast<starcom::ccsds::Tick>(now_ms()), tx_busy);
    if (!ok) {
        return false;
    }
#ifndef ROCKETCHIP_HOST_TEST
    starcom_poll_mac_radio();
#endif
    (void)starcom_drain_to_radio();
    rc::rc_log("[SC] COMM_CHANGE queued idx=%u\n",
               static_cast<unsigned>(catalog_idx));
    return true;
}

bool AO_Telemetry_request_fsk_comm_change(uint8_t tx_fsk_idx, uint8_t rx_fsk_idx) {
#ifndef ROCKETCHIP_HOST_TEST
    const bool tx_busy = starcom_tx_path_busy();
#else
    const bool tx_busy = (g_scTxRing.pending() != 0U) || g_pump.spdu_on_air;
#endif
    const bool ok = rc::starcom_adapt::pump_begin_fsk_comm_change(
        g_pump, tx_fsk_idx, rx_fsk_idx,
        static_cast<starcom::ccsds::Tick>(now_ms()), tx_busy);
    if (!ok) {
        return false;
    }
#ifndef ROCKETCHIP_HOST_TEST
    starcom_poll_mac_radio();
#endif
    (void)starcom_drain_to_radio();
    rc::rc_log("[SC] COMM_CHANGE FSK queued tx=%u rx=%u\n",
               static_cast<unsigned>(tx_fsk_idx),
               static_cast<unsigned>(rx_fsk_idx));
    return true;
}

void AO_Telemetry_set_rate(uint8_t rate_hz) {
    if (rate_hz == 0) {
        rate_hz = 5;
    }
    if (rate_hz > 50) {
        rate_hz = 50;
    }
    g_telemAo.rate_hz = rate_hz;
    g_telemAo.interval_ms = 1000U / rate_hz;
    g_navTickAcc = 0;
}

void AO_Telemetry_set_ack_retry_timeout_ms(uint32_t timeout_ms) {
    rc::station_cmd_set_ack_retry_timeout_ms(g_stationCmd, timeout_ms);
}

const RxTelemSnapshot* AO_Telemetry_get_rx_state() {
    return &g_telemAo.rx_snapshot;
}

// `t` calls this. g_pump stays in this file. Counts are read from p.copp.
void link_baseline_dump(void) {
    link_baseline_dump(g_pump);
}

StarcomLinkStatus AO_Telemetry_get_starcom_link() {
    StarcomLinkStatus s{};
    s.on           = true;
    s.peer_plcw    = g_pump.copp.fop.plcw_heard &&
                     (g_pump.copp.fop.state == starcom::ccsds::FopPState::s1_active);
    s.fop_resync   = (g_pump.copp.fop.state == starcom::ccsds::FopPState::s2_resync);
    s.comm_change_active =
        g_pump.local_comm_change || g_commChangeArmed || g_pump.remote_apply_now;
    s.nav_sdu      = g_telemAo.starcom_nav_sdu;
    s.v_s          = g_pump.copp.fop.v_s;
    s.nn_r         = g_pump.copp.fop.nn_r;
    s.farm_vr      = g_pump.copp.farm.v_r;
    s.mac_mode     = static_cast<uint8_t>(g_pump.mac.mode);
    s.mac_state    = static_cast<uint8_t>(g_pump.mac.state);
    s.rx_ok_count  = g_telemAo.starcom_rx_ok_count;
    s.last_rx_ms   = g_telemAo.starcom_last_rx_ms;
    s.last_rx_rssi = g_telemAo.starcom_last_rx_rssi;
    s.last_rx_snr  = g_telemAo.starcom_last_rx_snr;
    s.last_rx_sens_dbm = g_telemAo.starcom_last_rx_sens_dbm;
    return s;
}

bool AO_Telemetry_drain_after_tx() {
    // 211.0 6.3.2.3: FIFO empty after TxDone, then table 6-14 next fill.
    const auto now = static_cast<starcom::ccsds::Tick>(now_ms());
    rc::starcom_adapt::pump_spdu_air_complete(g_pump, now);
    const bool drained = starcom_drain_to_radio();
    if (!drained) {
#ifndef ROCKETCHIP_HOST_TEST
        const bool tx_busy = starcom_tx_path_busy();
#else
        const bool tx_busy = (g_scTxRing.pending() != 0U) || g_pump.spdu_on_air;
#endif
        rc::starcom_adapt::pump_check_no_frames_pending(g_pump, now, tx_busy);
    }
#ifndef ROCKETCHIP_HOST_TEST
    starcom_poll_mac_radio();
#endif
    return drained;
}

void AO_Telemetry_tx_event_taken() {
    g_scTxRing.note_taken();
}

void AO_Telemetry_note_tx_time_tag(uint64_t egress_ref_us, uint8_t fsn,
                                    bool qos_exp) {
    if (egress_ref_us == 0ULL) {
        return;
    }
    (void)rc::starcom_adapt::pump_record_egress_time_tag(
        g_pump, egress_ref_us, fsn, qos_exp);
    g_timingState.last_tx_asm_us = egress_ref_us;
    g_timingState.last_tx_fsn = fsn;
    g_timingState.last_tx_valid = true;
    try_sync_gps_tai_offset();
    if (g_timingState.tai_correlated) {
        push_tag_hist(g_timingState.tx_hist, fsn, to_tai_us(egress_ref_us));
    }
}

StarcomTimingStatus AO_Telemetry_get_timing_status() {
    StarcomTimingStatus s{};
    s.tai_correlated = g_timingState.tai_correlated;
    s.time_dist_synced = g_timingState.time_dist_synced;
    s.tx_tag_valid = g_timingState.last_tx_valid;
    s.rx_tag_valid = g_timingState.last_rx_valid;
    s.corr_valid = g_timingState.corr_valid;
    s.last_tx_fsn = g_timingState.last_tx_fsn;
    s.last_rx_fsn = g_timingState.last_rx_fsn;
    s.time_dist_rx_count = g_timingState.time_dist_rx_count;
    s.corr_err_us = g_timingState.corr_err_us;
    s.corr_rx_err_us = g_timingState.corr_rx_err_us;
    return s;
}

void AO_Telemetry_print_timing_status() {
    const StarcomTimingStatus ts = AO_Telemetry_get_timing_status();
    rc::rc_log("TIME: corr=%u synced=%u td_rx=%u tx_ok=%u rx_ok=%u err_us=%ld rx_err_us=%ld tx_fsn=%u rx_fsn=%u\n",
               ts.tai_correlated ? 1U : 0U,
               ts.time_dist_synced ? 1U : 0U,
               static_cast<unsigned>(ts.time_dist_rx_count),
               ts.tx_tag_valid ? 1U : 0U,
               ts.rx_tag_valid ? 1U : 0U,
               static_cast<long>(ts.corr_err_us),
               static_cast<long>(ts.corr_rx_err_us),
               static_cast<unsigned>(ts.last_tx_fsn),
               static_cast<unsigned>(ts.last_rx_fsn));
}

#if defined(ROCKETCHIP_DEV_MODE)
bool AO_Telemetry_trigger_time_dist(uint64_t seed_tai_us) {
    if (seed_tai_us > 0ULL) {
        g_timingState.tai_offset_us =
            static_cast<int64_t>(seed_tai_us) - static_cast<int64_t>(mono_us());
        g_timingState.tai_correlated = true;
    } else {
        try_sync_gps_tai_offset();
        if (!g_timingState.tai_correlated) {
            const uint64_t bench_tai_us =
                static_cast<uint64_t>(kDefaultBenchEpochTaiS) * 1000000ULL;
            g_timingState.tai_offset_us =
                static_cast<int64_t>(bench_tai_us) - static_cast<int64_t>(mono_us());
            g_timingState.tai_correlated = true;
        }
    }
    starcom::ccsds::TimeDistSpdu td{};
    td.type = starcom::ccsds::TimeDistType::time_transfer;
    if (!rc::starcom_adapt::pump_queue_time_distribution(g_pump, td)) {
        return false;
    }
    g_timingState.pending_td_stamp = true;
    g_timingState.corr_valid = false;
    (void)starcom_drain_to_radio();
    return true;
}
#endif

void AO_Telemetry_send_command(uint16_t command, const MavCmdParams& params) {
    AO_Telemetry_send_tracked_command(command, params.p1, params.p2,
                                      params.p3, params.p4, params.p5);
}

void AO_Telemetry_send_tracked_command(uint16_t command, float p1,
                                       float p2, float p3,
                                       float p4, float p5) {
#ifndef ROCKETCHIP_HOST_TEST
    const uint32_t t = now_ms();
    if (!rc::station_cmd_presend_ok(
            g_stationCmd, make_station_cmd_env(), command, p5, t)) {
        return;
    }
    const rc::StationCmdParams params{p1, p2, p3, p4, p5};
    uint8_t seq = 0;
    if (!rc::station_cmd_begin_send(
            g_stationCmd, command, params, cmd_latch_fop_view(), t, &seq)) {
        return;
    }
    std::byte pkt[6u + rc::kCmdSduUserBytes];
    const rc::CmdSduFields fields{command, seq, {p1, p2, p3, p4, p5}};
    const auto n = rc::starcom_adapt::pump_pack_cmd_packet(g_pump, pkt, fields);
    if (n.has_value() && *n > 0) {
        const auto sub = rc::starcom_adapt::pump_submit_sdu(
            g_pump, std::span<const std::byte>(pkt, *n), false);
        if (!sub.has_value()) {
            rc::rc_log("[CMD] COP-P submit failed\n");
            rc::station_cmd_release_unsent(g_stationCmd, now_ms());
        }
        starcom_drain_to_radio();
    } else {
        rc::rc_log("[CMD] command packet not built\n");
        rc::station_cmd_release_unsent(g_stationCmd, now_ms());
    }
#else
    (void)command; (void)p1; (void)p2; (void)p3; (void)p4; (void)p5;
#endif
}

bool AO_Telemetry_is_cmd_pending() {
    return g_stationCmd.pending.pending;
}

void AO_Telemetry_get_pending_cmd_status(PendingCmdStatus* out) {
    if (out == nullptr) {
        return;
    }
    rc::StationPendingCmdSnapshot snap{};
    rc::station_cmd_get_pending_status(g_stationCmd, cmd_latch_fop_view(), &snap);
    out->pending                   = snap.pending;
    out->cmd_id                    = snap.cmd_id;
    out->resends                   = snap.resends;
    out->awaiting_confirmation     = snap.awaiting_confirmation;
    out->last_result_valid         = snap.last_result_valid;
    out->last_result_ok            = snap.last_result_ok;
    out->last_result_link_only     = snap.last_result_link_only;
    out->last_result_not_confirmed = snap.last_result_not_confirmed;
    out->last_cmd_id               = snap.last_cmd_id;
    out->last_rtt_ms               = snap.last_rtt_ms;
    out->last_result_ms            = snap.last_result_ms;
}

uint8_t AO_Telemetry_get_retry_stats(CmdRetryStatsLine* rows, uint8_t max_rows) {
    rc::StationCmdRetryRow tmp[rc::kCmdClassCount] = {};
    const uint8_t cap = (max_rows < rc::kCmdClassCount)
        ? max_rows : static_cast<uint8_t>(rc::kCmdClassCount);
    const uint8_t n = rc::station_cmd_get_retry_stats(g_stationCmd, tmp, cap);
    for (uint8_t i = 0; i < n; ++i) {
        rows[i].name               = tmp[i].name;
        rows[i].sent               = tmp[i].sent;
        rows[i].first_try          = tmp[i].first_try;
        rows[i].retry_rescued      = tmp[i].retry_rescued;
        rows[i].failed             = tmp[i].failed;
        rows[i].total_retries_used = tmp[i].total_retries_used;
    }
    return n;
}

void AO_Telemetry_cmd_retry_tick(uint32_t t_ms) {
#if !defined(ROCKETCHIP_HOST_TEST) && defined(ROCKETCHIP_JOB_STATION)
    rc::station_cmd_step_delivery(g_stationCmd, cmd_latch_fop_view(), t_ms);
#else
    (void)t_ms;
#endif
}

void AO_Telemetry_feed_usb_byte(uint8_t byte) {
    rc::usb_gcs_feed_byte(g_telemAo.usb_gcs, byte, now_ms(), &vehicle_on_usb_cmd);
}

bool AO_Telemetry_feed_cfdp_usb_byte(uint8_t byte) {
#ifdef ROCKETCHIP_JOB_STATION
    bool ready = false;
    const bool consumed = g_cfdpUsbParser.feed(byte, &ready);
    if (ready) {
        const auto sp = g_cfdpUsbParser.frame();
        const auto dec = starcom::ccsds::decodeSpacePacket(
            std::as_bytes(sp));
        if (dec.has_value() &&
            (dec->fields.apid == rc::starcom_adapt::kCfdpApid) &&
            (sp.size() <= g_cfdpUplinkBuf.size())) {
            memcpy(g_cfdpUplinkBuf.data(), sp.data(), sp.size());
            g_cfdpUplinkLen = sp.size();
            g_cfdpRelayLastMs = now_ms();
        }
    }
    return consumed;
#else
    (void)byte;
    return false;
#endif
}

bool AO_Telemetry_cfdp_relay_active() {
#ifdef ROCKETCHIP_JOB_STATION
    if (g_cfdpRelayLastMs == 0U) {
        return false;
    }
    return (now_ms() - g_cfdpRelayLastMs) < kCfdpRelayQuietWindowMs;
#else
    return false;
#endif
}

bool AO_Telemetry_is_gcs_connected() {
    return rc::usb_gcs_is_connected(g_telemAo.usb_gcs);
}

void AO_Telemetry_notify_gcs_heartbeat() {
    rc::usb_gcs_notify_heartbeat(g_telemAo.usb_gcs, now_ms());
}

void AO_Telemetry_start(uint8_t prio) {
    QActive_ctor(&g_telemAo.super,
                 Q_STATE_CAST(&telem_ao_initial));

    QTimeEvt_ctorX(&g_telemAo.tick_timer, &g_telemAo.super,
                   SIG_TELEM_TICK, 0U);

    memset(&g_telemAo.latest_telem, 0, sizeof(g_telemAo.latest_telem));
    g_telemAo.telem_valid = false;
    memset(&g_telemAo.rx_snapshot, 0, sizeof(g_telemAo.rx_snapshot));
    g_telemAo.starcom_nav_sdu = false;
    g_telemAo.starcom_last_rx_sens_dbm = -123;
    power_on_starcom_session();
#ifndef ROCKETCHIP_HOST_TEST
    AO_Radio_set_controls(rc::starcom_adapt::pump_radio_controls(g_pump));
#endif

    QActive_start(&g_telemAo.super,
                  Q_PRIO(prio, 0U),
                  g_telemAoQueue,
                  Q_DIM(g_telemAoQueue),
                  nullptr, 0U,
                  nullptr);
}
