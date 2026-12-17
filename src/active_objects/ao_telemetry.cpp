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
#include "flight_director/command_handler.h"
#include "flight_director/flight_director.h"
#include "rocketchip/station_output_mode.h"
#include "rocketchip/ao_signals.h"
#include "rocketchip/command_ack.h"
#include "rocketchip/radio_config.h"
#include "rocketchip/radio_config_table.h"
#include "rocketchip/fsk_catalog_gen.h"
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
#endif

#include "rocketchip/rc_log.h"
#include "diag/radio_rate_counters.h"
#include "diag/link_baseline.h"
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

static void encode_and_send(TelemAo* me) {
    if (starcom_tx_held_to_spdu()) {
        return;
    }

    send_pending_ack_if_any();
    fsk_s50_flush_imminent_plcw();

    // 211.0 table 6-14: NEED_PLCW / seq / exp before a new nav submit.
    if (g_pump.copp.seq_n != 0 || g_pump.copp.exp_full ||
        g_pump.copp.sys.need_plcw) {
        (void)starcom_drain_to_radio();
#ifndef ROCKETCHIP_HOST_TEST
        if (!AO_Radio_tx_active() &&
            (g_pump.copp.seq_n != 0 || g_pump.copp.exp_full ||
             g_pump.copp.sys.need_plcw)) {
            (void)starcom_drain_to_radio();
        }
#endif
        if (g_pump.copp.seq_n != 0 || g_pump.copp.exp_full) {
            return;
        }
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
        me->starcom_rx_ok_count++;
        me->starcom_last_rx_ms = now_ms();
        me->starcom_last_rx_rssi = rx_evt->rssi;
        me->starcom_last_rx_snr = rx_evt->snr;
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
    rc::starcom_adapt::pump_init_for_this_job(g_pump);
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
    s.peer_plcw    = g_pump.copp.fop.plcw_heard;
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
