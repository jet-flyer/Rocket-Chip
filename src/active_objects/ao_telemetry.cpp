// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// AO_Telemetry — Telemetry Protocol Active Object
//
// Air: Starcom COP-P (nav/cmd/ACK SDUs). USB GCS: station gcs_mavlink.
// No radio hardware references. Posts SIG_RADIO_TX to AO_Radio.
// Receives SIG_RADIO_RX for decode + station USB re-encode.
//============================================================================

#include "ao_telemetry.h"
#include "ao_telemetry_tx.h"
#include "ao_radio.h"
#include "ao_flight_director.h"
#include "flight_director/flight_director.h"
#include "rocketchip/station_output_mode.h"
#include "rocketchip/ao_signals.h"
#include "rocketchip/telemetry_encoder.h"
#include "rocketchip/mavlink_rx.h"
// c_library_v2 (third-party, auto-generated) has a packed struct warning
// in mavlink_msg_obstacle_distance.h — we don't use that message.
// Suppressing here is standard practice for this library (ArduPilot does the same).
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Waddress-of-packed-member"
#include "common/mavlink.h"
#pragma GCC diagnostic pop
#include "common/mavlink.h"        // MAVLink c_library_v2 (COMMAND_LONG encoding)
#include "rocketchip/radio_config.h"
#include "rocketchip/radio_config_table.h"          // SET_RADIO_CONFIG whitelist
#include "rocketchip/job.h"
#include "starcom_adapt/sc_air.h"
#include "starcom_adapt/byte_pump.h"
#include "starcom_adapt/nav_sdu.h"
#include "starcom_adapt/cmd_sdu.h"
#include "station/gcs_mavlink.h"
#include "station/cmd_latch.h"
#include "rocketchip/sensor_seqlock.h"
#include "rocketchip/time_sync.h"
#include "cli/rc_os_dashboard.h"
#include "flight_director/mission_profile_data.h"  // kDefaultRocketRadioConfig
#include <math.h>                                   // lroundf (float→int for SET_RADIO_CONFIG)
#ifdef ROCKETCHIP_JOB_STATION
#include "safety/station_fault_inject.h"  // runtime-gated; flags are 0 unless armed
#endif

#ifndef ROCKETCHIP_HOST_TEST
#include "pico/time.h"
#include "pico/stdio.h"
#include "tusb.h"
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

// GCS connection state (USB lockout). Stream policy is gcs_mavlink.
enum class GcsState : uint8_t {
    kWaitingForGcs = 0,
    kGcsConnected  = 1,
    kGcsLost       = 2,
};


// Airtime-scaled tracked-command retry timeout. AO_Radio pushes a value
// from {SF, BW, max payload} on every SET_RADIO_CONFIG apply. Seed 250 ms
// until first apply. 8 × 250 ms ≈ 2 s before the CMD row says "awaiting
// confirmation". That is a display time only: FOP-P has no give-up (R-61).
static uint32_t g_ackRetryTimeoutMs = 250U;

static constexpr uint8_t kCmdDisplayTimeoutSteps = 8U;

struct TelemAo {
    QActive super;
    QTimeEvt tick_timer;    // 100 Hz (QF 100 Hz / 1)

    // Protocol state (USB MAVLink is separate from LoRa Starcom)
    rc::MavlinkEncoder  mav_encoder;
    rc::GcsMavlink      gcs;
    rc::TelemetryState  latest_telem;
    bool                telem_valid;
    uint8_t             rate_hz;
    uint32_t            interval_ms;
    uint32_t            last_tx_ms;

    // GCS connection tracking
    GcsState            gcs_state;
    uint32_t            last_gcs_heartbeat_ms;

    // MAVLink RX parser (USB command ACKs / GCS detect)
    rc::MavlinkRxState  mavlink_rx;
    uint8_t             gcs_heartbeat_count;

    // Station RX: latest decoded telemetry for CLI/WiFi access
    RxTelemSnapshot     rx_snapshot;
    bool                starcom_nav_sdu;
};

static TelemAo g_telemAo;
static rc::starcom_adapt::BytePump g_pump;
// QF 100 Hz. Nav still 10 Hz (ticks_per_nav). HD MAC (211.0 §6) owns
// TX/RX contacts; do not skip nav to fake leftover RX.
static constexpr uint8_t kTelemTickHz = 100;
static uint8_t g_navTickAcc = 0;

// Queue depth 32: match other 100 Hz AOs (AO_Radio, AO_FlightDirector, AO_Logger)
static QEvtPtr g_telemAoQueue[32];

// Forward declarations
static QState telem_ao_initial(TelemAo * const me, QEvt const * const e);
static QState telem_ao_running(TelemAo * const me, QEvt const * const e);

// ============================================================================
// Helpers
// ============================================================================

// USB CDC write — direct TinyUSB, bypasses stdio entirely.
// Drops data if buffer full (like lost radio packet). Never blocks.
// Safe to call from AO tick handlers.
static void usb_write_nonblocking(const uint8_t* buf, uint16_t len) {
#ifndef ROCKETCHIP_HOST_TEST
    // tud_cdc_connected() is DTR; QGC 5.x blips DTR while CDC stays configured.
    // Match pico-sdk CONNECTION_WITHOUT_DTR (tud_ready()).
    if (!tud_ready()) { return; }
    if (tud_cdc_write_available() < len) { return; }  // Drop if won't fit
    tud_cdc_write(buf, len);
    // Don't call tud_cdc_write_flush() — it competes with stdio's tud_task().
    // Data flushes when stdio's background IRQ next calls tud_task().
    // With 1024B TX buffer, multiple frames accumulate and flush together.
#else
    (void)buf; (void)len;
#endif
}

static uint32_t now_ms() {
#ifndef ROCKETCHIP_HOST_TEST
    return to_ms_since_boot(get_absolute_time());
#else
    return 0;
#endif
}

static void gcs_usb_write(const uint8_t* data, uint16_t len, void* ctx) {
    (void)ctx;
    usb_write_nonblocking(data, len);
}

static rc::GcsMavlinkSink gcs_usb_sink() {
    rc::GcsMavlinkSink sink{};
    sink.write = &gcs_usb_write;
    sink.ctx = nullptr;
    return sink;
}

static bool gcs_mode_active() {
#ifndef ROCKETCHIP_HOST_TEST
    return AO_RCOS_get_output_mode() == StationOutputMode::kMavlink;
#else
    return false;
#endif
}

static void gcs_station_rx_drain() {
#ifndef ROCKETCHIP_HOST_TEST
    if (!gcs_mode_active()) { return; }
    int c = getchar_timeout_us(0);
    while (c != PICO_ERROR_TIMEOUT) {
        AO_Telemetry_feed_usb_byte(static_cast<uint8_t>(c));
        c = getchar_timeout_us(0);
    }
#endif
}

// Per decoded nav SDU. Same as old dispatch_nav_output kMavlink
// (ATTITUDE + GLOBAL_POSITION_INT), plus GPS_RAW.
static void dispatch_nav_mavlink(TelemAo* me, const rc::TelemetryState& telem) {
#ifndef ROCKETCHIP_HOST_TEST
    if (AO_RCOS_get_output_mode() != StationOutputMode::kMavlink) {
        return;
    }
    (void)rc::gcs_mavlink_on_nav(&me->gcs, telem, now_ms(), gcs_usb_sink());
#else
    (void)me;
    (void)telem;
#endif
}

static void gcs_station_tick(TelemAo* me) {
    if constexpr (!job::kRadioModeRx) { return; }
#ifndef ROCKETCHIP_HOST_TEST
    if (!gcs_mode_active()) { return; }
    gcs_station_rx_drain();
    const uint32_t t = now_ms();
    if (me->rx_snapshot.valid) {
        me->gcs.last_telem = me->rx_snapshot.telem;
        me->gcs.telem_valid = true;
    }
    (void)rc::gcs_mavlink_tick(&me->gcs, t, gcs_usb_sink());
    shared_sensor_data_t snap = {};
    if (seqlock_read(&g_sensorSeqlock, &snap)) {
        rc::GcsStationGps gps{};
        gps.lat_1e7 = snap.gps_lat_1e7;
        gps.lon_1e7 = snap.gps_lon_1e7;
        gps.alt_mm = static_cast<int32_t>(lroundf(snap.gps_alt_msl_m * 1000.0F));
        gps.speed_mps = snap.gps_ground_speed_mps;
        gps.fix_type = snap.gps_fix_type;
        gps.valid = snap.gps_valid;
        (void)rc::gcs_mavlink_on_station_gps(&me->gcs, gps, t, gcs_usb_sink());
    }
#else
    (void)me;
#endif
}

// Vehicle-side pending ACK (queued for next TX opportunity)
static rc::ccsds::CommandAckPayload g_pendingAck = {};
static bool g_pendingAckValid = false;
// SET_RADIO_CONFIG deny reason. Copied into the ACK reserved byte.
static uint8_t g_cmdRejectReason = 0;

// Station-side pending command. p1..p5 replay SET_RADIO_CONFIG on retry.
static struct {
    bool pending;
    uint8_t seq;
    uint16_t cmd_id;
    uint32_t sent_ms;
    // SE1 resends of the Sent queue since this command was sent. A statistic,
    // never a cap (211.0-B-6 7.2.3: FOP-P has no retry limit). Saturates at 255.
    uint8_t resends;
    bool awaiting_confirmation;  // display timeout passed; FOP-P still holds the frame
    float p1;
    float p2;
    float p3;
    float p4;
    float p5;
} g_pendingCmd = {};

// R-61: FOP-P completion for the pending command (station/cmd_latch.h).
static rc::CmdLatch g_cmdLatch = {};
// R-68: matches the vehicle's Expedited execution ACK SDU after PLCW delivery.
static rc::ExecAckLatch g_awaitingExecAck = {};

// Send pending command ACK before nav frame
// One PLTU per call. COP-P resends unacked seq if no peer PLCW; draining
// a window of frames every 10 Hz tick floods the half-duplex radio.
// 211.0 table 6-14: NEED_PLCW then SDU. Cap 2 posts the SDU while PLCW
// is on air (hold until TxDone). Status PLCWs stop after one fill.
static constexpr uint8_t kStarcomDrainCap = 2;
// One slot per posted frame; QP posts the pointer (R-70 / 6f.1).
static rc::ScTxRing g_scTxRing;
// R-32 R3: station PLCW/ACK air, not mute. Named cell "B5r (PLCW every 4th)"
// in RADIO_SOAK_PASS_AB_2026-09-03.md (unrun). T1 B4 station-TX-on ~7.7 Hz
// vs T3 mute ~9.9 Hz; busy_drop=0 (H3). Skip drain keeps sys.need_plcw.
static constexpr uint8_t kStationPlcwEveryNthNav = 4;
static uint32_t g_stationLastAirMs = 0;
static uint8_t g_stationNavRxSincePlcw = 0;

static bool station_plcw_cadence_allows() {
    if constexpr (!job::kRadioModeRx) {
        return true;
    }
    const uint32_t now = now_ms();
    if (g_stationLastAirMs == 0) {
        return true;
    }
    uint32_t nav_ms = g_telemAo.interval_ms;
    if (nav_ms == 0) {
        const uint8_t hz = rc::kDefaultRocketRadioConfig.nav_rate_hz;
        nav_ms = (hz == 0) ? 200U : (1000U / hz);
    }
    const uint32_t min_ms =
        static_cast<uint32_t>(kStationPlcwEveryNthNav) * nav_ms;
    return (now - g_stationLastAirMs) >= min_ms;
}

// Expedited FARM-P RE3 does not set need_plcw (Blue Book). Product still
// wants sparse status PLCWs. Arm every Nth CRC-ok station RX; drain
// cadence keeps air at ~nav_hz/N (B5r). Do not change starcom RE3.
static void station_arm_sparse_plcw() {
    if constexpr (!job::kRadioModeRx) {
        return;
    }
    g_stationNavRxSincePlcw++;
    if (g_stationNavRxSincePlcw < kStationPlcwEveryNthNav) {
        return;
    }
    g_stationNavRxSincePlcw = 0;
    g_pump.copp.sys.need_plcw = true;
}

#ifndef ROCKETCHIP_HOST_TEST
static rc::RadioConfig radio_from_catalog(uint8_t idx) {
    const rc::RadioConfig* cur = AO_Radio_get_runtime_config();
    rc::RadioConfig cfg = (cur != nullptr) ? *cur : rc::kDefaultRocketRadioConfig;
    if (idx >= rc::kRadioConfigTableSize) {
        return cfg;
    }
    const auto& e = rc::kRadioConfigTable[idx];
    cfg.bandwidth_khz = e.bw_khz;
    cfg.nav_rate_hz = e.nav_rate_hz;
    cfg.spreading_factor = e.sf;
    cfg.coding_rate = e.cr;
    return cfg;
}
static bool g_commChangeArmed = false;
static rc::RadioConfig g_commChangePending = rc::kDefaultRocketRadioConfig;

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

static const char* starcom_turn_text(rc::starcom_adapt::TurnCause c) {
    using rc::starcom_adapt::TurnCause;
    switch (c) {
    case TurnCause::token:
        return "E49-token";
    case TurnCause::timer_e48:
        return "E48-timer";
    case TurnCause::timer_e50:
        return "E50-timer";
    case TurnCause::hail:
        return "E30-hail";
    case TurnCause::remote_comm_change:
        return "E69";
    case TurnCause::none:
        break;
    }
    return "none";
}

static uint32_t g_pumpEventsLostLogged = 0;

static const char* starcom_spdu_text(uint8_t type) {
    switch (type) {
    case starcom::ccsds::kSetTxDirectiveType:
        return "SET-TX";
    case starcom::ccsds::kSetRxDirectiveType:
        return "SET-RX";
    case starcom::ccsds::kSetPlExtDirectiveType:
        return "SET-PL";
    case starcom::ccsds::kSetControlDirectiveType:
        return "SET-CONTROL";
    default:
        break;
    }
    return "other";
}

static const char* starcom_turn_event_text(rc::starcom_adapt::TurnEvent t) {
    using rc::starcom_adapt::TurnEvent;
    switch (t) {
    case TurnEvent::enter_s50:
    case TurnEvent::enter_s60:
    case TurnEvent::enter_s61:
    case TurnEvent::enter_s62:
        return "enter";
    case TurnEvent::e44:
        return "E44";
    case TurnEvent::e45:
        return "E45";
    case TurnEvent::e48:
        return "E48";
    case TurnEvent::e49:
        return "E49";
    case TurnEvent::e50:
        return "E50";
    case TurnEvent::s50_dwell:
        return "s50_dwell";
    case TurnEvent::plcw_tx:
        return "plcw_tx";
    case TurnEvent::none:
        break;
    }
    return "none";
}

// R-37 log of one pump event. t is the device time in ms (now_ms). A drop
// is one line for each dropped SPDU; idx=255 means no SET PL in the frame.
static void starcom_log_pump_event(rc::starcom_adapt::PumpEvent const& e) {
    if (e.turn == rc::starcom_adapt::TurnEvent::none) {
        rc::rc_log("[SC] COMM_CHANGE dropped S%u why=%s n=%lu idx=%u "
                   "cmd=%u/%u type=%s t=%lu\n",
                   static_cast<unsigned>(e.state),
                   "not-S60/S61",
                   static_cast<unsigned long>(e.drop_n),
                   static_cast<unsigned>(e.idx),
                   static_cast<unsigned>(e.cmd_pos),
                   static_cast<unsigned>(e.cmd_n),
                   starcom_spdu_text(e.cmd_type),
                   static_cast<unsigned long>(e.t));
        return;
    }
    if (e.turn == rc::starcom_adapt::TurnEvent::plcw_tx) {
        // R-63 bench log: one line per PLCW selected for output.
        rc::rc_log("[SC] plcw tx t=%lu\n", static_cast<unsigned long>(e.t));
        return;
    }
    if (e.turn == rc::starcom_adapt::TurnEvent::s50_dwell) {
        // R-63 bench log: the board left S50 (any exit). dwell, sd and t are firmware ms; sd is the session
        // send_duration, so the bench limit needs no constant.
        rc::rc_log("[SC] s50 dwell=%lu sd=%lu t=%lu y=%u\n",
                   static_cast<unsigned long>(e.dwell_ms),
                   static_cast<unsigned long>(e.sd_ms),
                   static_cast<unsigned long>(e.t),
                   static_cast<unsigned>(e.y));
        return;
    }
    rc::rc_log("[SC] MAC %s S%u t=%lu\n", starcom_turn_event_text(e.turn),
               static_cast<unsigned>(e.state),
               static_cast<unsigned long>(e.t));
}

// R-37 logs: the COMM_CHANGE send (table 6-11 E65), each received
// COMM_CHANGE SPDU that did not start E69, and the MAC turn events. The
// pump keeps the events in a ring; this poll loop prints them.
static void starcom_log_comm_change_air() {
    if (g_pump.cc_sent_new) {
        g_pump.cc_sent_new = false;
        rc::rc_log("[SC] COMM_CHANGE sent idx=%u request S%u turn=%s try=%u\n",
                   static_cast<unsigned>(g_pump.pending_catalog_idx),
                   static_cast<unsigned>(g_pump.cc_sent_state),
                   starcom_turn_text(g_pump.cc_sent_turn),
                   static_cast<unsigned>(g_pump.cc_sent_n) + 1U);
    }
    g_pump.cc_drop_new = false;
    rc::starcom_adapt::PumpEvent e{};
    for (uint8_t i = 0; i < rc::starcom_adapt::kPumpEventCap; ++i) {
        if (!rc::starcom_adapt::pump_take_event(g_pump, e)) {
            break;
        }
        starcom_log_pump_event(e);
    }
    if (g_pump.ev_lost != g_pumpEventsLostLogged) {
        g_pumpEventsLostLogged = g_pump.ev_lost;
        rc::rc_log("[SC] MAC events lost n=%lu\n",
                   static_cast<unsigned long>(g_pumpEventsLostLogged));
    }
}

// comm_change_revert (limit false): no E68 inside Comm_Change_Lifetime.
// token_pass_limit (limit true): 211.0-B-6 Table 6-10 E83 (caller) or
// project addition PA4 (responder). Both reconfigure the transceiver back
// to the initial Hail settings (ruling HC1: the boot default). Any hop in
// flight ends. The PHY change keeps the session (W6, AO_Telemetry_on_radio_phy_applied):
// the MAC goes on from S80 (caller, E84 after the S80 wait) or S2 (responder, PA4),
// and the FARM-P/FOP-P values are kept (E83 "Utilize (do not reset)").
static void starcom_back_to_hail(bool limit) {
    g_commChangeArmed = false;
    if (limit) {
        rc::starcom_adapt::pump_cancel_comm_change(g_pump);
    } else {
        g_pump.local_comm_change = false;
    }
    AO_Radio_request_config(
        radio_from_catalog(
            rc::starcom_adapt::pump_hail_catalog_idx(g_pump)));
    rc::rc_log(limit ? "[SC] token pass limit, back to hail\n"
                     : "[SC] COMM_CHANGE revert hail\n");
}

static void starcom_poll_mac_radio() {
    rc::flash_gate_note_mac_poll();  // Measurement only (FSK item 2)
    starcom_log_comm_change_air();
    // Drain the Annex D queue and the PHY request (W5: a 4-entry ring plus
    // one extra poll, so a second notification in the same tick is not lost).
    for (;;) {
        const auto n = rc::starcom_adapt::pump_poll_mac_notify(g_pump);
        if (n == starcom::ccsds::MacNotify::none) {
            break;
        }
        if (n == starcom::ccsds::MacNotify::comm_change_apply_rx &&
            g_pump.pending_catalog_valid) {
            g_commChangePending = radio_from_catalog(g_pump.pending_catalog_idx);
            g_commChangeArmed = true;
            AO_Radio_load_rx_config(g_commChangePending);
            rc::rc_log("[SC] COMM_CHANGE RX armed idx=%u BW=%u nav=%u\n",
                       static_cast<unsigned>(g_pump.pending_catalog_idx),
                       static_cast<unsigned>(g_commChangePending.bandwidth_khz),
                       static_cast<unsigned>(g_commChangePending.nav_rate_hz));
        } else if (n == starcom::ccsds::MacNotify::comm_change_ok) {
            g_pump.local_comm_change = false;
            g_commChangeArmed = false;
            AO_Radio_request_config(g_commChangePending);
            rc::rc_log("[SC] COMM_CHANGE ok\n");
        } else if (n == starcom::ccsds::MacNotify::comm_change_revert ||
                   n == starcom::ccsds::MacNotify::token_pass_limit) {
            starcom_back_to_hail(n == starcom::ccsds::MacNotify::token_pass_limit);
        } else if (n == starcom::ccsds::MacNotify::hail_ok) {
            rc::rc_log("[SC] hail ok\n");
        } else if (n == starcom::ccsds::MacNotify::hail_fail) {
            // c10: 211.0 4.2.2.5.4-5 is abort + notify only. Do not restart
            // the session on the current preset. The local controller hails
            // again after the failure notice.
            rc::rc_log("[SC] hail fail\n");
        }
        starcom_end_hop(n);
    }
    // E69 (ruling J4): responder applies TX and RX immediately upon COMM_CHANGE receipt.
    if (g_pump.remote_apply_now && g_pump.pending_catalog_valid) {
        const auto idx = g_pump.pending_catalog_idx;
        g_pump.remote_apply_now = false;
        g_commChangePending = radio_from_catalog(idx);
        AO_Radio_set_controls(rc::starcom_adapt::pump_radio_controls(g_pump));
        rc::rc_log("[SC] COMM_CHANGE remote armed idx=%u\n",
                   static_cast<unsigned>(idx));
        AO_Radio_request_config(g_commChangePending);
        rc::rc_log("[SC] COMM_CHANGE remote apply idx=%u\n",
                   static_cast<unsigned>(idx));
    }
    // Read the MAC again, not phy: the controls must follow the MAC as it is
    // after any apply above (AO_Telemetry_on_radio_phy_applied).
    AO_Radio_set_controls(rc::starcom_adapt::pump_radio_controls(g_pump));
}

// 3.1 rows C2, C3: the radio's receiver status evidence into the MAC signals.
static void starcom_take_modem_sample() {
    rc::starcom_adapt::pump_note_modem_sample(
        g_pump, AO_Radio_take_modem_sample(),
        static_cast<starcom::ccsds::Tick>(now_ms()));
}
#endif

static void starcom_on_frame_selected() {
#ifdef ROCKETCHIP_JOB_STATION
    // Send New SEQ Frame reports V(S) to the I/O sublayer (211.0-B-6 7.2.3.1.8 f).
    // Record that N(S) for the pending command. Only the first new SEQ frame
    // after arming counts (cmd_latch_note_new_seq). This runs before the
    // error check: if the encode failed, the frame still has its N(S) in the
    // Sent queue and goes out later as a resend.
    if (g_cmdLatch.active && !g_cmdLatch.ns_known &&
        g_pump.copp.fop.last_send_kind == starcom::ccsds::FopPSend::new_seq) {
        rc::cmd_latch_note_new_seq(g_cmdLatch, g_pump.copp.fop.last_send_fsn);
    }
#endif
}

static void starcom_post_tx_evt(rc::RadioTxEvt* evt) {
    QACTIVE_POST(AO_Radio, &evt->super, AO_Telemetry);
    radio_rate_inc_pltu_post();
    if constexpr (job::kRadioModeRx) {
        g_stationLastAirMs = now_ms();
    }
}

static bool starcom_drain_to_radio() {
#ifndef ROCKETCHIP_HOST_TEST
    // pump_air_to_send takes the next frame the MAC selected, which can be a COP-P AD. Do not drain while the
    // radio is already sending — FOP-P would think the frame is in
    // flight.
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
    // R-32: spare status PLCWs ~nav/4. Seq cmd/ACK must not wait on that
    // timer. Table 6-10 E39 is one owed PLCW then the pass token in the
    // same contact; the cadence must not park that token in S56.
    if constexpr (job::kRadioModeRx) {
        const bool new_seq = g_pump.copp.seq_n != 0;
        const bool must_air_now = g_pendingCmd.pending || g_pendingAckValid;
        // No write to NEED_PLCW here. It is one variable (211.0-B-6 6.2.3.6.2): it goes false only when a PLCW is
        // selected for output. The MAC picks (4.1.3.3): an owed PLCW goes first under case b when the last frame sent
        // was a U-frame. When the last frame sent was a PLCW and a U-frame is waiting, that U-frame goes first (c or
        // d) and sets the flag true, so the owed PLCW goes out next under case b. Case e applies only when no U-frame
        // is waiting. Inside the U-frame request
        // coppBytesToSend gives the expedited ACK before the Sequence Controlled command, so the drain
        // (kStarcomDrainCap 2) airs the PLCW and the next frame.
        const auto src = rc::starcom_adapt::pump_fifo_source(g_pump);
        const bool contact_close =
            src == starcom::ccsds::MacFifoSource::spdu ||
            (g_pump.mac.persistence &&
             src == starcom::ccsds::MacFifoSource::plcw);
        if (!new_seq && !must_air_now && !contact_close &&
            !station_plcw_cadence_allows()) {
            return false;
        }
    }
#endif
    // room() is checked before selection, so a selected frame always has an accepted post (6f.4).
    return rc::drain_frames(g_pump, g_scTxRing, kStarcomDrainCap,
                            starcom_post_tx_evt, starcom_on_frame_selected);
}

static void send_pending_ack_if_any() {
    if (!g_pendingAckValid) return;
    // TX busy: keep the latch and retry. 211.0 7.3.1 RE3: expedited ACK.
    if (AO_Radio_tx_active()) {
        return;
    }
    std::byte pkt[6u + rc::kAckSduUserBytes];
    const auto n = rc::starcom_adapt::pump_pack_ack_packet(
        g_pump, pkt, g_pendingAck);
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
    g_pendingAckValid = false;
    rc::rc_log("[SC] ack SDU id=%u seq=%u\n",
               static_cast<unsigned>(g_pendingAck.cmd_id),
               static_cast<unsigned>(g_pendingAck.cmd_seq));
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

static void encode_and_send(TelemAo* me) {
    if (starcom_tx_held_to_spdu()) {
        return;
    }

    send_pending_ack_if_any();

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
    if (!n.has_value() || *n == 0) { return; }
    (void)rc::starcom_adapt::pump_submit_sdu(
        g_pump, std::span<const std::byte>(pkt, *n), true);
    (void)starcom_drain_to_radio();
}

// LoRa MAVLink RX — uses MAVLINK_COMM_2 (separate from USB on COMM_1)
// Power gate. Does not write the config.
static bool set_radio_power_ok(uint8_t new_pwr) {
    const bool allow = AO_Radio_tx_high_power_enabled();
    const rc::RadioPowerReject why = rc::radio_power_reject(new_pwr, allow);
    if (why == rc::RadioPowerReject::kOk) {
        g_cmdRejectReason = 0;
        return true;
    }
    g_cmdRejectReason = static_cast<uint8_t>(why);
    rc::rc_log("[CMD] SET denied — pwr=%u reason=%u %s\n",
               static_cast<unsigned>(new_pwr),
               static_cast<unsigned>(g_cmdRejectReason),
               rc::radio_power_reject_text(why));
    return false;
}

static bool validate_set_radio_config(const rc::RadioConfig& cur,
                                      uint16_t new_bw, uint8_t new_nav,
                                      uint8_t new_sf, uint8_t new_cr,
                                      uint8_t new_pwr) {
    if (!AO_FlightDirector_is_ground_state()) {
        rc::rc_log("[CMD] SET denied — not ground state\n");
        return false;
    }
    if (!set_radio_power_ok(new_pwr)) {
        return false;
    }
    if (!rc::radio_config_sx1276_legal(new_bw, new_nav, new_sf, new_cr, new_pwr)) {
        rc::rc_log("[CMD] SET denied — illegal BW=%u nav=%u SF=%u CR=%u pwr=%u\n",
                   static_cast<unsigned>(new_bw), static_cast<unsigned>(new_nav),
                   static_cast<unsigned>(new_sf), static_cast<unsigned>(new_cr),
                   static_cast<unsigned>(new_pwr));
        return false;
    }
    if (!rc::radio_config_nav_fits_hz(new_bw, new_nav, new_sf,
                                      rc::kRadioConfigNavPltuBytes)) {
        rc::rc_log("[CMD] SET denied — nav ToA does not fit %u Hz (BW=%u SF=%u)\n",
                   static_cast<unsigned>(new_nav), static_cast<unsigned>(new_bw),
                   static_cast<unsigned>(new_sf));
        return false;
    }
    const bool phy_changed =
        (new_bw != cur.bandwidth_khz) || (new_nav != cur.nav_rate_hz) ||
        (new_sf != cur.spreading_factor) || (new_cr != cur.coding_rate);
    if (phy_changed &&
        (rc::radio_config_phy_catalog_index(new_bw, new_nav, new_sf, new_cr) ==
         rc::kRadioConfigNoIndex)) {
        rc::rc_log("[CMD] SET denied — PHY tuple not in COMM_CHANGE catalog "
                   "BW=%u nav=%u SF=%u CR=%u\n",
                   static_cast<unsigned>(new_bw), static_cast<unsigned>(new_nav),
                   static_cast<unsigned>(new_sf), static_cast<unsigned>(new_cr));
        return false;
    }
    return true;
}

// SET_RADIO_CONFIG dispatcher. Returns ACK result.
static uint8_t dispatch_set_radio_config(const mavlink_command_long_t& cmd) {
    g_cmdRejectReason = 0;
    const uint16_t new_bw  = static_cast<uint16_t>(lroundf(cmd.param1));
    const uint8_t  new_nav = static_cast<uint8_t> (lroundf(cmd.param2));
    const uint8_t  new_sf  = static_cast<uint8_t> (lroundf(cmd.param3));
    const uint8_t  new_cr  = static_cast<uint8_t> (lroundf(cmd.param4));
    const uint8_t  new_pwr = static_cast<uint8_t> (lroundf(cmd.param5));
    const rc::RadioConfig* cur = AO_Radio_get_runtime_config();
    if ((cur == nullptr) ||
        !validate_set_radio_config(*cur, new_bw, new_nav, new_sf, new_cr, new_pwr)) {
        return static_cast<uint8_t>(rc::ccsds::CmdAckResult::kDenied);
    }
    // 211.0-B-6 §6.3.3.1.3: station initiates COMM_CHANGE after receiving kAccepted;
    // TX power-only updates apply locally without altering link PHY state.
    if (new_pwr != cur->power_dbm) {
        rc::RadioConfig pwr_cfg = *cur;
        pwr_cfg.power_dbm = new_pwr;
        AO_Radio_request_config(pwr_cfg);
    }
    rc::rc_log("[CMD] SET accepted BW=%u nav=%u SF=%u CR=%u pwr=%u\n",
               static_cast<unsigned>(new_bw), static_cast<unsigned>(new_nav),
               static_cast<unsigned>(new_sf), static_cast<unsigned>(new_cr),
               static_cast<unsigned>(new_pwr));
    return static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted);
}

static bool g_tminusEchoValid = false;
static uint64_t g_tminusEcho = 0;

static bool vehicle_gps_sod(uint32_t* sod) {
    shared_sensor_data_t snap = {};
    if (!seqlock_read(&g_sensorSeqlock, &snap) || !snap.gps_time_valid) {
        return false;
    }
    *sod = (static_cast<uint32_t>(snap.gps_hour) * 3600U) +
           (static_cast<uint32_t>(snap.gps_minute) * 60U) +
           static_cast<uint32_t>(snap.gps_second);
    return true;
}

// Operator T-. The vehicle writes the UTC it will honor. No GPS time
// on the vehicle means deny: the station must not become the locus.
static uint8_t dispatch_tminus(const mavlink_command_long_t& cmd) {
    g_tminusEchoValid = false;
    uint32_t now_sod = 0;
    if (!vehicle_gps_sod(&now_sod)) {
        rc::rc_log("[CMD] T- denied — vehicle has no GPS time\n");
        return static_cast<uint8_t>(rc::ccsds::CmdAckResult::kDenied);
    }
    uint32_t accepted = 0;
    if (cmd.param1 < 0.5F) {
        const int minutes = static_cast<int>(lroundf(cmd.param2));
        if (minutes < 1 || minutes > 1440) {
            return static_cast<uint8_t>(rc::ccsds::CmdAckResult::kDenied);
        }
        accepted = (now_sod + (static_cast<uint32_t>(minutes) * 60U)) %
                   rc::kSodPerDay;
    } else {
        const int sod = static_cast<int>(lroundf(cmd.param2));
        if (sod < 0 || sod >= static_cast<int>(rc::kSodPerDay)) {
            return static_cast<uint8_t>(rc::ccsds::CmdAckResult::kDenied);
        }
        accepted = static_cast<uint32_t>(sod);
    }
    g_tminusEcho = rc::tminus_pack_echo(accepted, now_sod);
    g_tminusEchoValid = true;
    rc::rc_log("[CMD] T- accepted sod=%lu\n", (unsigned long)accepted);
    return static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted);
}

// Dispatch a single MAVLink COMMAND_LONG. Returns ack_result.
static uint8_t dispatch_command(TelemAo* me, const mavlink_command_long_t& cmd) {
    uint8_t ack_result = static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted);
    switch (cmd.command) {
    case MAV_CMD_COMPONENT_ARM_DISARM: {
        uint16_t sig = (cmd.param1 > 0.5F)
            ? static_cast<uint16_t>(rc::SIG_ARM)
            : static_cast<uint16_t>(rc::SIG_DISARM);
        AO_FlightDirector_dispatch_signal(sig);
        rc::rc_log("[FD] radio %s\n",
                   (sig == static_cast<uint16_t>(rc::SIG_ARM)) ? "ARM" : "DISARM");
        break;
    }
    case MAV_CMD_DO_FLIGHTTERMINATION:
        AO_FlightDirector_dispatch_signal(static_cast<uint16_t>(rc::SIG_ABORT));
        break;
    case MAV_CMD_USER_1: {
        // GCS-initiated manual beacon. Static event (QP publish must outlive call).
        static QEvt g_beaconCmdEvt;
        g_beaconCmdEvt.sig = rc::SIG_BEACON_MANUAL;
        QActive_publish_(&g_beaconCmdEvt, &me->super, me->super.prio);
        break;
    }
    case MAV_CMD_USER_2:
        // SET_RADIO_CONFIG (4 gates inside).
        ack_result = dispatch_set_radio_config(cmd);
        break;
    case MAV_CMD_USER_3:
        // QUERY_RADIO_CONFIG — read-only, echo fields populated below.
        break;
    case 31013:  // MAV_CMD_USER_4 — T- appointment
        ack_result = dispatch_tminus(cmd);
        break;
    default:
        ack_result = static_cast<uint8_t>(rc::ccsds::CmdAckResult::kDenied);
        break;
    }
    return ack_result;
}

// Build the pending CCSDS ACK for a dispatched command. Populates cfg-echo
// fields on QUERY responses (sub 2e).
static void stage_cmd_ack(const mavlink_command_long_t& cmd, uint8_t ack_result) {
    g_pendingAck.cmd_seq = static_cast<uint8_t>(cmd.confirmation);
    g_pendingAck.cmd_id  = cmd.command;
    g_pendingAck.result  = ack_result;
    g_pendingAck.reserved = g_cmdRejectReason;
    g_cmdRejectReason = 0;
    if (cmd.command == MAV_CMD_USER_3) {
        const rc::RadioConfig* cur = AO_Radio_get_runtime_config();
        g_pendingAck.cfg_bw_khz = cur->bandwidth_khz;
        g_pendingAck.cfg_nav_hz = cur->nav_rate_hz;
        g_pendingAck.cfg_sf     = cur->spreading_factor;
        g_pendingAck.cfg_cr     = cur->coding_rate;
    } else if (cmd.command == 31013 && g_tminusEchoValid) {
        g_pendingAck.cfg_bw_khz = static_cast<uint16_t>(g_tminusEcho & 0xFFFFU);
        g_pendingAck.cfg_nav_hz = static_cast<uint8_t>((g_tminusEcho >> 16) & 0xFFU);
        g_pendingAck.cfg_sf     = static_cast<uint8_t>((g_tminusEcho >> 24) & 0xFFU);
        g_pendingAck.cfg_cr     = static_cast<uint8_t>((g_tminusEcho >> 32) & 0xFFU);
    } else {
        g_pendingAck.cfg_bw_khz = 0;
        g_pendingAck.cfg_nav_hz = 0;
        g_pendingAck.cfg_sf     = 0;
        g_pendingAck.cfg_cr     = 0;
    }
    g_pendingAckValid = true;
}

// Last-command-result latch for dashboard. Cleared on send; set on ACK
// or retry exhaustion. Dashboard holds the result for a brief window.
static struct {
    bool     valid;
    bool     ok;
    uint16_t cmd_id;
    uint16_t rtt_ms;
    uint32_t at_ms;
    bool     not_confirmed;  // ok == false because FOP-P Initialize emptied the Sent queue (R-61)
    bool     link_only;      // ok == true from a PLCW: FARM-P received the frame, not "the command ran" (R-61)
} g_lastCmdResult = {};

// ============================================================================
// Retry counters (cumulative since boot). Indexed by CmdClass, not raw
// MAV_CMD, so the table stays bounded. "Other" is the long tail.
// ============================================================================
enum CmdClass : uint8_t {
    kCmdClassArm          = 0,   // MAV_CMD_COMPONENT_ARM_DISARM param1>0.5
    kCmdClassDisarm       = 1,   // MAV_CMD_COMPONENT_ARM_DISARM param1<0.5
    kCmdClassAbort        = 2,   // MAV_CMD_DO_FLIGHTTERMINATION
    kCmdClassSetConfig    = 3,   // MAV_CMD_USER_2
    kCmdClassQueryConfig  = 4,   // MAV_CMD_USER_3
    kCmdClassOther        = 5,   // fallthrough bucket
    kCmdClassCount        = 6,
};

struct RetryStats {
    uint32_t sent_count;
    uint32_t first_try_ack_count;  // delivered or ACK'd with no SE1 resend
    uint32_t retry_ack_count;      // ACK after >=1 retry
    uint32_t fail_count;           // not confirmed: FOP-P Initialize emptied the Sent queue (R-61)
    uint32_t total_retries_used;   // sum of SE1 resends over all deliveries and ACKs
};
static RetryStats g_retryStats[kCmdClassCount] = {};

static CmdClass classify_tracked_cmd(uint16_t cmd_id, float p1) {
    if (cmd_id == MAV_CMD_COMPONENT_ARM_DISARM) {
        return p1 > 0.5F ? kCmdClassArm : kCmdClassDisarm;
    }
    if (cmd_id == MAV_CMD_DO_FLIGHTTERMINATION) { return kCmdClassAbort; }
    if (cmd_id == 31011U /* MAV_CMD_USER_2 */)   { return kCmdClassSetConfig; }
    if (cmd_id == 31012U /* MAV_CMD_USER_3 */)   { return kCmdClassQueryConfig; }
    return kCmdClassOther;
}

static const char* cmd_class_name(CmdClass c) {
    switch (c) {
    case kCmdClassArm:         return "ARM";
    case kCmdClassDisarm:      return "DISARM";
    case kCmdClassAbort:       return "ABORT";
    case kCmdClassSetConfig:   return "SET_CFG";
    case kCmdClassQueryConfig: return "QRY_CFG";
    case kCmdClassOther:       return "OTHER";
    case kCmdClassCount:       return "?";
    }
    return "?";
}


// Handle received packet from AO_Radio
// Match a CCSDS command ACK against the station pending command.
#ifdef ROCKETCHIP_JOB_STATION
// ACK for SET_RADIO_CONFIG — apply TX power locally, route link PHY change via COMM_CHANGE.
static void station_on_set_radio_ack(float p1, float p2, float p3,
                                     float p4, float p5) {
    const rc::RadioConfig* cur = AO_Radio_get_runtime_config();
    if (cur == nullptr) { return; }
    const uint16_t new_bw  = static_cast<uint16_t>(lroundf(p1));
    const uint8_t  new_nav = static_cast<uint8_t> (lroundf(p2));
    const uint8_t  new_sf  = static_cast<uint8_t> (lroundf(p3));
    const uint8_t  new_cr  = static_cast<uint8_t> (lroundf(p4));
    const uint8_t  new_pwr = static_cast<uint8_t> (lroundf(p5));
    if (new_pwr != cur->power_dbm) {
        rc::RadioConfig pwr_cfg = *cur;
        pwr_cfg.power_dbm = new_pwr;
        AO_Radio_request_config(pwr_cfg);
        rc::rc_log("[CMD] station TX power -> %u dBm\n",
                   static_cast<unsigned>(new_pwr));
    }
    const bool phy_changed =
        (new_bw != cur->bandwidth_khz) || (new_nav != cur->nav_rate_hz) ||
        (new_sf != cur->spreading_factor) || (new_cr != cur->coding_rate);
    if (!phy_changed) { return; }
    const uint8_t idx =
        rc::radio_config_phy_catalog_index(new_bw, new_nav, new_sf, new_cr);
    if (idx == rc::kRadioConfigNoIndex) {
        rc::rc_log("[CMD] SET_RADIO_CONFIG COMM_CHANGE refused "
                   "BW=%u nav=%u SF=%u CR=%u\n",
                   static_cast<unsigned>(new_bw),
                   static_cast<unsigned>(new_nav),
                   static_cast<unsigned>(new_sf),
                   static_cast<unsigned>(new_cr));
        return;
    }
    if (!AO_Telemetry_request_comm_change(idx)) {
        rc::rc_log("[CMD] SET_RADIO_CONFIG COMM_CHANGE refused idx=%u\n",
                   static_cast<unsigned>(idx));
        return;
    }
    rc::rc_log("[CMD] SET_RADIO_CONFIG COMM_CHANGE queued idx=%u "
               "BW=%u nav=%u SF=%u CR=%u\n",
               static_cast<unsigned>(idx),
               static_cast<unsigned>(new_bw),
               static_cast<unsigned>(new_nav),
               static_cast<unsigned>(new_sf),
               static_cast<unsigned>(new_cr));
}

// ACK for QUERY_RADIO_CONFIG — print echoed vehicle config.
static void station_on_query_ack(const rc::ccsds::CommandAckPayload& ack) {
    if (ack.cfg_bw_khz == 0) { return; }  // vehicle didn't populate
    rc::rc_log("[CMD] vehicle config: BW=%u nav=%u SF=%u CR=%u\n",
               static_cast<unsigned>(ack.cfg_bw_khz),
               static_cast<unsigned>(ack.cfg_nav_hz),
               static_cast<unsigned>(ack.cfg_sf),
               static_cast<unsigned>(ack.cfg_cr));
}
#endif

// Post-ACK: dashboard latch + retry stats. Split out for function size.
static void record_ack_outcome(uint16_t matched_cmd, float matched_p1,
                               uint8_t resends_at_ack,
                               uint32_t rtt_ms, bool accepted,
                               bool link_only) {
    // Dashboard latch.
    g_lastCmdResult.valid  = true;
    g_lastCmdResult.ok     = accepted;
    g_lastCmdResult.link_only = link_only;
    g_lastCmdResult.cmd_id = matched_cmd;
    g_lastCmdResult.rtt_ms = (rtt_ms > 0xFFFFU) ? 0xFFFFU
                                                   : static_cast<uint16_t>(rtt_ms);
    g_lastCmdResult.at_ms  = now_ms();

    // Retry stats.
    CmdClass cls = classify_tracked_cmd(matched_cmd, matched_p1);
    const uint8_t retries_used = resends_at_ack;
    g_retryStats[cls].total_retries_used += retries_used;
    if (retries_used == 0) {
        g_retryStats[cls].first_try_ack_count++;
    } else {
        g_retryStats[cls].retry_ack_count++;
    }
}

#ifdef ROCKETCHIP_JOB_STATION
static void station_on_tminus_ack(const rc::ccsds::CommandAckPayload& ack) {
    const uint64_t packed = static_cast<uint64_t>(ack.cfg_bw_khz) |
        (static_cast<uint64_t>(ack.cfg_nav_hz) << 16) |
        (static_cast<uint64_t>(ack.cfg_sf) << 24) |
        (static_cast<uint64_t>(ack.cfg_cr) << 32);
    uint32_t accepted_sod = 0;
    uint32_t vehicle_now = 0;
    rc::tminus_unpack_echo(packed, &accepted_sod, &vehicle_now);
    const bool retargeted = ansi_dashboard_retarget_tminus_sod(
        accepted_sod, now_ms());
    shared_sensor_data_t snap = {};
    const bool station_gps = seqlock_read(&g_sensorSeqlock, &snap) &&
                             snap.gps_time_valid;
    if (station_gps) {
        const uint32_t station_sod =
            (static_cast<uint32_t>(snap.gps_hour) * 3600U) +
            (static_cast<uint32_t>(snap.gps_minute) * 60U) +
            static_cast<uint32_t>(snap.gps_second);
        ansi_dashboard_note_latency(
            true, rc::link_latency_s(station_sod, vehicle_now));
    } else {
        ansi_dashboard_note_latency(false, 0);
    }
    rc::rc_log("[CMD] T- vehicle sod=%lu%s\n",
               (unsigned long)accepted_sod,
               retargeted ? "" : " (station has no GPS time)");
}
#endif

static void log_cmd_ack_result(uint8_t seq, bool accepted, uint8_t reason) {
    if (accepted) {
        rc::rc_log("[CMD] ACK'd (seq=%u)\n", seq);
        return;
    }
    if (reason == 0U) {
        rc::rc_log("[CMD] DENIED (seq=%u)\n", seq);
        return;
    }
    const auto why = static_cast<rc::RadioPowerReject>(reason);
    rc::rc_log("[CMD] DENIED (seq=%u) reason=%u %s\n",
               seq, static_cast<unsigned>(reason),
               rc::radio_power_reject_text(why));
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

// R-61: count each SE1 resend (7.2.3, Resend SEQ Frame) of the pending command.
// Statistic only: nothing here ends the wait.
static void cmd_latch_sync_resends() {
    if (!g_pendingCmd.pending) {
        return;
    }
    const uint32_t resends =
        cmd_latch_fop_view().retransmit_n - g_cmdLatch.retransmit_base;
    g_pendingCmd.resends = (resends > 255U) ? static_cast<uint8_t>(255)
                                            : static_cast<uint8_t>(resends);
}

static void dispatch_station_ack_side_effects(
    const rc::ccsds::CommandAckPayload& ack, uint16_t cmd_id,
    const MavCmdParams& params) {
#ifdef ROCKETCHIP_JOB_STATION
    if (cmd_id == 31011U /* MAV_CMD_USER_2 */) {
        station_on_set_radio_ack(params.p1, params.p2, params.p3,
                                 params.p4, params.p5);
    } else if (cmd_id == 31012U /* MAV_CMD_USER_3 */) {
        station_on_query_ack(ack);
    } else if (cmd_id == rc::kCmdTMinus) {
        station_on_tminus_ack(ack);
    }
#else
    (void)ack; (void)cmd_id; (void)params;
#endif
}

// Vehicle execution ACK SDU (4.1.3.3 c). Matches either the active pending
// command or the post-PLCW ExecAckLatch (R-68).
static bool apply_cmd_ack_payload(const rc::ccsds::CommandAckPayload& ack) {
#ifdef ROCKETCHIP_JOB_STATION
    // Inject ACK suppression (runtime-gated; 0 on production boots).
    if (g_fault_station_ack_suppress_remaining > 0) {
        g_fault_station_ack_suppress_remaining =
            g_fault_station_ack_suppress_remaining - 1;
        return true;
    }
#endif
    const bool match_pending = g_pendingCmd.pending &&
        ack.cmd_seq == g_pendingCmd.seq && ack.cmd_id == g_pendingCmd.cmd_id;
    const bool match_delivered = !match_pending &&
        g_awaitingExecAck.match_and_consume(ack.cmd_seq, ack.cmd_id);
    if (!match_pending && !match_delivered) {
        rc::rc_log("[CMD] ack ignore seq=%u id=%u pend=%u\n",
                   static_cast<unsigned>(ack.cmd_seq),
                   static_cast<unsigned>(ack.cmd_id),
                   g_pendingCmd.pending ? 1u : 0u);
        return true;
    }
    const uint16_t matched_cmd = match_pending ? g_pendingCmd.cmd_id : g_awaitingExecAck.cmd_id;
    const uint32_t sent_ms = match_pending ? g_pendingCmd.sent_ms : g_awaitingExecAck.sent_ms;
    const MavCmdParams params = match_pending
        ? MavCmdParams{g_pendingCmd.p1, g_pendingCmd.p2, g_pendingCmd.p3, g_pendingCmd.p4, g_pendingCmd.p5}
        : MavCmdParams{g_awaitingExecAck.p[0], g_awaitingExecAck.p[1], g_awaitingExecAck.p[2],
                       g_awaitingExecAck.p[3], g_awaitingExecAck.p[4]};
    const uint32_t now = now_ms();
    const uint32_t rtt_ms = static_cast<uint32_t>(now - sent_ms);
    const bool accepted = (ack.result == static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted));
    if (match_pending) {
        cmd_latch_sync_resends();
        const uint8_t resends_at_ack = g_pendingCmd.resends;
        g_pendingCmd.pending = false;
        g_cmdLatch.active = false;
        g_awaitingExecAck.clear();
        record_ack_outcome(matched_cmd, params.p1, resends_at_ack, rtt_ms, accepted, false);
    } else {
        g_lastCmdResult.valid = true;
        g_lastCmdResult.ok = accepted;
        g_lastCmdResult.link_only = false;
        g_lastCmdResult.cmd_id = matched_cmd;
        g_lastCmdResult.rtt_ms = (rtt_ms > 0xFFFFU) ? 0xFFFFU : static_cast<uint16_t>(rtt_ms);
        g_lastCmdResult.at_ms = now;
    }
    log_cmd_ack_result(ack.cmd_seq, accepted, ack.reserved);
    if (accepted) {
        dispatch_station_ack_side_effects(ack, matched_cmd, params);
    }
    return true;
}

#ifndef ROCKETCHIP_HOST_TEST
static void dispatch_nav_csv(const rc::RadioRxEvt* rx_evt, uint16_t seq) {
    if (AO_RCOS_get_output_mode() != StationOutputMode::kCsv) {
        return;
    }
    rc::rc_log("RX,%u,%d,%d\n",
               static_cast<unsigned>(seq),
               static_cast<int>(rx_evt->rssi),
               static_cast<int>(rx_evt->snr));
}
#endif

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
    me->rx_snapshot.telem = telem;
    me->rx_snapshot.met_ms = telem.met_ms;
    me->rx_snapshot.seq = seq;
    me->rx_snapshot.valid = true;
    me->starcom_nav_sdu = true;
    return true;
}

static bool starcom_handle_cmd_sdu(TelemAo* me, std::span<const std::byte> data) {
    rc::CmdSduFields fields{};
    uint8_t user[rc::kCmdSduUserBytes];
    if (data.size() != rc::kCmdSduUserBytes) {
        return false;
    }
    for (std::size_t i = 0; i < rc::kCmdSduUserBytes; ++i) {
        user[i] = static_cast<uint8_t>(data[i]);
    }
    if (!rc::unpack_cmd_sdu_user(user, rc::kCmdSduUserBytes, fields)) {
        return false;
    }
    mavlink_command_long_t cmd{};
    cmd.command = fields.cmd_id;
    cmd.confirmation = fields.seq;
    cmd.param1 = fields.p[0];
    cmd.param2 = fields.p[1];
    cmd.param3 = fields.p[2];
    cmd.param4 = fields.p[3];
    cmd.param5 = fields.p[4];
    rc::rc_log("[SC] cmd SDU id=%u seq=%u\n",
               static_cast<unsigned>(fields.cmd_id),
               static_cast<unsigned>(fields.seq));
    const uint8_t ack_result = dispatch_command(me, cmd);
    stage_cmd_ack(cmd, ack_result);
    send_pending_ack_if_any();
    return false;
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
        return starcom_handle_nav_sdu(me, pkt->data, pkt->fields.seq_count);
    }
    if (pkt->fields.apid != rc::starcom_adapt::kCmdApid) {
        return false;
    }
    if (pkt->fields.telecommand) {
        return starcom_handle_cmd_sdu(me, pkt->data);
    }
    rc::ccsds::CommandAckPayload ack{};
    uint8_t user[rc::kAckSduUserBytes];
    if (pkt->data.size() != rc::kAckSduUserBytes) {
        return false;
    }
    for (std::size_t i = 0; i < rc::kAckSduUserBytes; ++i) {
        user[i] = static_cast<uint8_t>(pkt->data[i]);
    }
    if (rc::unpack_ack_sdu_user(user, rc::kAckSduUserBytes, &ack)) {
        rc::rc_log("[SC] ack SDU id=%u seq=%u\n",
                   static_cast<unsigned>(ack.cmd_id),
                   static_cast<unsigned>(ack.cmd_seq));
        (void)apply_cmd_ack_payload(ack);
    }
    return false;
}

#ifdef ROCKETCHIP_JOB_STATION
// R-61, 211.0-B-6 8.2 e and 4.4.3.3 c: a valid PLCW that covers the frame is the
// acknowledged transfer: FOP-P SE2 takes the frame off the Sent queue (NN(R)
// passes N(S), 7.2.3.1.2). That is delivery over the link, not execution. The
// wall-clock timeout is display only. See station/cmd_latch.h for the rules.
static void note_seq_delivered(uint32_t now) {
    if (!g_pendingCmd.pending || !g_cmdLatch.active) {
        return;
    }
    const uint32_t display_timeout_ms =
        static_cast<uint32_t>(kCmdDisplayTimeoutSteps) * g_ackRetryTimeoutMs;
    const rc::CmdLatchStep step = rc::cmd_latch_step(
        g_cmdLatch, cmd_latch_fop_view(), now, display_timeout_ms);
    cmd_latch_sync_resends();
    g_pendingCmd.awaiting_confirmation = step.awaiting_confirmation;
    if (step.event == rc::CmdLatchEvent::kNotConfirmed) {
        // 7.2.3.1.1: Initialize emptied the Sent queue. Not a success.
        rc::rc_log("[CMD] seq=%u not confirmed: FOP-P Initialize emptied the Sent queue\n",
                   static_cast<unsigned>(g_pendingCmd.seq));
        g_lastCmdResult.valid = true;
        g_lastCmdResult.ok = false;
        g_lastCmdResult.not_confirmed = true;
        g_lastCmdResult.cmd_id = g_pendingCmd.cmd_id;
        g_lastCmdResult.rtt_ms = 0;
        g_lastCmdResult.at_ms = now;
        g_retryStats[classify_tracked_cmd(g_pendingCmd.cmd_id, g_pendingCmd.p1)].fail_count++;
        g_pendingCmd.pending = false;
        g_pendingCmd.awaiting_confirmation = false;
        g_awaitingExecAck.clear();
        return;
    }
    if (step.event == rc::CmdLatchEvent::kNone) {
        return;
    }
    if (step.event == rc::CmdLatchEvent::kDeliveredLinkLate) {
        rc::rc_log("[CMD] seq=%u delivered late (link, PLCW)\n",
                   static_cast<unsigned>(g_pendingCmd.seq));
    }
    const uint32_t rtt_ms = static_cast<uint32_t>(now - g_pendingCmd.sent_ms);
    rc::rc_log("[CMD] delivered (link, PLCW) seq=%u; the vehicle ACK says if it ran\n",
               static_cast<unsigned>(g_pendingCmd.seq));
    record_ack_outcome(g_pendingCmd.cmd_id, g_pendingCmd.p1,
                       g_pendingCmd.resends, rtt_ms, true, true);
    const float params[5] = {g_pendingCmd.p1, g_pendingCmd.p2, g_pendingCmd.p3,
                           g_pendingCmd.p4, g_pendingCmd.p5};
    g_awaitingExecAck.arm(g_pendingCmd.seq, g_pendingCmd.cmd_id,
                          g_pendingCmd.sent_ms, params);
    g_pendingCmd.pending = false;
    g_pendingCmd.awaiting_confirmation = false;
    g_cmdLatch.active = false;
}
#endif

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

static void starcom_handle_rx(TelemAo* me, const rc::RadioRxEvt* rx_evt) {
    std::byte in[256];
    const uint8_t n = rx_evt->len;
    if (n == 0) {
        return;
    }
    for (uint8_t i = 0; i < n; ++i) {
        in[i] = std::byte{rx_evt->buf[i]};
    }
    const bool crc_ok = note_starcom_pltu_crc(std::span<const std::byte>(in, n));
#ifndef ROCKETCHIP_HOST_TEST
    starcom_take_modem_sample();  // carrier and lock evidence come before the frame
#endif
    rc::starcom_adapt::pump_handle_air(
        g_pump, std::span<const std::byte>(in, n));
#ifdef ROCKETCHIP_JOB_STATION
    note_seq_delivered(now_ms());
#endif
#ifndef ROCKETCHIP_HOST_TEST
    starcom_poll_mac_radio();
#endif
    if (crc_ok) {
        station_arm_sparse_plcw();
    }
    starcom_drain_to_radio();
    // RX must empty the FARM queue, not stop at one SDU.
    for (uint8_t i = 0; i < starcom::ccsds::kCoppSeqSlots; ++i) {
        std::byte sdu[starcom::ccsds::kCoppHold];
        const auto got = rc::starcom_adapt::pump_take_sdu(
            g_pump, std::span<std::byte>(sdu, sizeof(sdu)));
        if (!got.has_value() || *got == 0) {
            break;
        }
        if (starcom_handle_sdu(me, std::span<const std::byte>(sdu, *got))) {
#ifndef ROCKETCHIP_HOST_TEST
            dispatch_nav_mavlink(me, me->rx_snapshot.telem);
            dispatch_nav_csv(rx_evt, me->rx_snapshot.seq);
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

// ============================================================================
// State Handlers
// ============================================================================

static QState telem_ao_initial(TelemAo * const me, QEvt const * const e) {
    (void)e;

    me->mav_encoder.init();
    me->telem_valid = false;
    // Output mode owned by AO_RCOS (station_output_mode.h)
    // Seed from kDefaultRocketRadioConfig so boot nav_rate_hz is commanded;
    // telem_ao_initial runs after AO_Radio_set_rate and would otherwise
    // snap back to a hardcoded 5 Hz.
    me->rate_hz = rc::kDefaultRocketRadioConfig.nav_rate_hz;
    if (me->rate_hz == 0) { me->rate_hz = 5; }
    me->interval_ms = 1000U / me->rate_hz;
    me->last_tx_ms = 0;
    me->gcs_state = GcsState::kWaitingForGcs;
    me->last_gcs_heartbeat_ms = 0;
    rc::mavlink_rx_init(&me->mavlink_rx, &me->mav_encoder);
    rc::gcs_mavlink_init(&me->gcs);
    me->gcs_heartbeat_count = 0;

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
#endif
#ifndef ROCKETCHIP_HOST_TEST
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
        gcs_station_tick(me);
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

// CLI access — safe under QV cooperative scheduling
void AO_Telemetry_set_telem_snapshot(const rc::TelemetryState& telem) {
    g_telemAo.latest_telem = telem;
    g_telemAo.telem_valid = true;
}

// Legacy compat for vehicle mode (TX) — delegates to AO_RCOS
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

// SET_RADIO_CONFIG → vehicle TX interval. Rate policy is radio_config_table.
// Power-on: the station (caller) stays off the air for the post-boot wait before its first hail (ruling PA6,
// pump_post_boot_wait_ms). pump_init already loads the boot-default hail value (ruling HC1). A PHY change
// (AO_Telemetry_on_radio_phy_applied) does not start a session (W6).
static void power_on_starcom_session() {
    rc::starcom_adapt::pump_init_for_this_job(g_pump);
    constexpr bool kCaller = job::kRadioModeRx;
    rc::starcom_adapt::pump_power_on_session(
        g_pump, kCaller, static_cast<starcom::ccsds::Tick>(now_ms()));
}

// W6 (G1): the radio driver already runs the new settings (AO_Radio applies them before this call, with
// its airtime-scaled timers). The session goes on: no pump_init, no pump_start_session, so the MAC state and
// the FARM-P/FOP-P values carry over. Hop: 211.0-B-6 Table 6-11 (E62 to E69), inside the session. E83 retune
// and COMM_CHANGE revert (reconnect): Table 6-2 S80 and the E83 and E85 actions "Utilize (do not reset)";
// §1.5.1.2 defines reconnect. The MIB
// does not depend on the runtime settings (flight_mac_mib reads the boot default), so nothing is reloaded.
// A one-end reboot: the end that gets invalid PLCWs runs FOP-P SE3 and SE4 and sends SET V(R) (211.0-B-6
// 7.2.3.2, pump_synch_timeout_ms), so the counters match again inside the session.
void AO_Telemetry_on_radio_phy_applied() {
#ifndef ROCKETCHIP_HOST_TEST
    g_commChangeArmed = false;
    // The radio sampled the old settings before the retune; credit those
    // counts to the contact that ends below.
    starcom_take_modem_sample();
#endif
    rc::starcom_adapt::pump_on_phy_applied(g_pump);
    rc::rc_log("[SC] radio PHY applied, session kept\n");
    // Per-contact chip counters (ITEM3_P33_SCOPE): what the old settings heard.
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

void AO_Telemetry_set_rate(uint8_t rate_hz) {
    if (rate_hz == 0) { rate_hz = 5; }
    if (rate_hz > 50) { rate_hz = 50; }  // sanity: 50 Hz ~ 20ms period
    g_telemAo.rate_hz = rate_hz;
    g_telemAo.interval_ms = 1000U / rate_hz;
    g_navTickAcc = 0;
}

// Airtime-scaled ACK-retry timeout from AO_Radio ({SF, BW, payload}).
void AO_Telemetry_set_ack_retry_timeout_ms(uint32_t timeout_ms) {
    if (timeout_ms < 100U)  { timeout_ms = 100U; }
    if (timeout_ms > 5000U) { timeout_ms = 5000U; }
    g_ackRetryTimeoutMs = timeout_ms;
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
    s.on = true;
    s.peer_plcw = g_pump.copp.fop.plcw_heard;
    s.nav_sdu = g_telemAo.starcom_nav_sdu;
    s.v_s = g_pump.copp.fop.v_s;
    s.nn_r = g_pump.copp.fop.nn_r;
    s.farm_vr = g_pump.copp.farm.v_r;
    s.mac_mode = static_cast<uint8_t>(g_pump.mac.mode);
    s.mac_state = static_cast<uint8_t>(g_pump.mac.state);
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

// Tracked command — pending-cmd state for ACK tracking.
static uint8_t g_cmdSeq = 0;

#ifndef ROCKETCHIP_HOST_TEST

// Populate s_pending_cmd + params (used by both fresh-send and dedupe-replace).
static void populate_pending(uint16_t command, uint8_t seq,
                             const MavCmdParams& params) {
    g_pendingCmd.pending = true;
    g_pendingCmd.seq = seq;
    g_pendingCmd.cmd_id = command;
    g_pendingCmd.sent_ms = to_ms_since_boot(get_absolute_time());
    g_pendingCmd.resends = 0U;
    g_pendingCmd.awaiting_confirmation = false;
    // The frame is not built yet, so its N(S) is not known. starcom_drain_to_radio
    // records the N(S) that FOP-P reports when it builds the new SEQ frame
    // (211.0-B-6 7.2.3.1.8 f, 4.4.3.3 a). One command is one frame, so the frame
    // with the last octet is this one.
    rc::cmd_latch_arm(g_cmdLatch, cmd_latch_fop_view(), g_pendingCmd.sent_ms);
    g_awaitingExecAck.clear();
    g_pendingCmd.p1 = params.p1;
    g_pendingCmd.p2 = params.p2;
    g_pendingCmd.p3 = params.p3;
    g_pendingCmd.p4 = params.p4;
    g_pendingCmd.p5 = params.p5;

    // Dedupe-replace is still a new send (new seq, fresh ACK window).
    CmdClass c = classify_tracked_cmd(command, params.p1);
    g_retryStats[c].sent_count++;

    // Clear last-result so dashboard shows pending, not stale ACK.
    g_lastCmdResult.valid = false;
    g_lastCmdResult.not_confirmed = false;
    g_lastCmdResult.link_only = false;
}
#endif  // !ROCKETCHIP_HOST_TEST

#ifndef ROCKETCHIP_HOST_TEST
// Station check before a SET leaves the radio. A reject does not send
// and does not change the local config.
static bool station_set_presend_ok(uint16_t command, float p5) {
    if (command != 31011U) {
        return true;
    }
    const long rounded = lroundf(p5);
    const uint8_t pwr = ((rounded < 0) || (rounded > 255))
        ? static_cast<uint8_t>(0)
        : static_cast<uint8_t>(rounded);
    const bool allow = AO_Radio_tx_high_power_enabled();
    const rc::RadioPowerReject why = rc::radio_power_reject(pwr, allow);
    if (why == rc::RadioPowerReject::kOk) {
        return true;
    }
    rc::rc_log("[CMD] SET rejected pre-send pwr=%u reason=%u %s\n",
               static_cast<unsigned>(pwr),
               static_cast<unsigned>(static_cast<uint8_t>(why)),
               rc::radio_power_reject_text(why));
    g_lastCmdResult.valid = true;
    g_lastCmdResult.ok = false;
    g_lastCmdResult.cmd_id = command;
    g_lastCmdResult.rtt_ms = 0;
    g_lastCmdResult.at_ms = to_ms_since_boot(get_absolute_time());
    return false;
}
#endif

#ifndef ROCKETCHIP_HOST_TEST
// No frame left the station for this command, so FOP-P has nothing to confirm.
// Release the latch now (it would wait forever) and show it as failed.
static void release_unsent_command() {
    g_lastCmdResult.valid = true;
    g_lastCmdResult.ok = false;
    g_lastCmdResult.cmd_id = g_pendingCmd.cmd_id;
    g_lastCmdResult.rtt_ms = 0;
    g_lastCmdResult.at_ms = to_ms_since_boot(get_absolute_time());
    g_pendingCmd.pending = false;
    g_cmdLatch.active = false;
}
#endif  // !ROCKETCHIP_HOST_TEST

void AO_Telemetry_send_tracked_command(uint16_t command, float p1,
                                       float p2, float p3,
                                       float p4, float p5) {
#ifndef ROCKETCHIP_HOST_TEST
    if (!station_set_presend_ok(command, p5)) {
        return;
    }
    // 211.0 7.2.3 SE1: resend the Sent-queue; do not mint a new N(S).
    if (g_pendingCmd.pending) {
        rc::rc_log("[CMD] skip submit, FOP resends pending %u\n",
                   static_cast<unsigned>(g_pendingCmd.cmd_id));
        return;
    }
    uint8_t seq = g_cmdSeq++;
    const MavCmdParams params{p1, p2, p3, p4, p5};
    populate_pending(command, seq, params);
    std::byte pkt[6u + rc::kCmdSduUserBytes];
    const rc::CmdSduFields fields{command, seq, {p1, p2, p3, p4, p5}};
    const auto n = rc::starcom_adapt::pump_pack_cmd_packet(g_pump, pkt, fields);
    if (n.has_value() && *n > 0) {
        const auto sub = rc::starcom_adapt::pump_submit_sdu(
            g_pump, std::span<const std::byte>(pkt, *n), false);
        if (!sub.has_value()) {
            rc::rc_log("[CMD] COP-P submit failed\n");
            release_unsent_command();
        }
        starcom_drain_to_radio();
    } else {
        rc::rc_log("[CMD] command packet not built\n");
        release_unsent_command();
    }
#else
    (void)command; (void)p1; (void)p2; (void)p3; (void)p4; (void)p5;
#endif
}

bool AO_Telemetry_is_cmd_pending() {
    return g_pendingCmd.pending;
}

// Dashboard snapshot of pending/recent-ack. Core 0 cooperative, no locks.
void AO_Telemetry_get_pending_cmd_status(PendingCmdStatus* out) {
    if (out == nullptr) { return; }
    out->pending      = g_pendingCmd.pending;
    out->cmd_id       = g_pendingCmd.cmd_id;
    cmd_latch_sync_resends();
    out->resends = g_pendingCmd.resends;
    out->awaiting_confirmation = g_pendingCmd.pending &&
                                 g_pendingCmd.awaiting_confirmation;
    out->last_result_not_confirmed = g_lastCmdResult.not_confirmed;
    out->last_result_link_only = g_lastCmdResult.link_only;
    out->last_result_valid = g_lastCmdResult.valid;
    out->last_result_ok    = g_lastCmdResult.ok;
    out->last_cmd_id       = g_lastCmdResult.cmd_id;
    out->last_rtt_ms       = g_lastCmdResult.rtt_ms;
    out->last_result_ms    = g_lastCmdResult.at_ms;
}

// Retry-stats snapshot for CLI/diag.
uint8_t AO_Telemetry_get_retry_stats(CmdRetryStatsLine* rows, uint8_t max_rows) {
    uint8_t n = 0;
    for (uint8_t i = 0; i < static_cast<uint8_t>(kCmdClassCount) && n < max_rows; ++i) {
        rows[n].name               = cmd_class_name(static_cast<CmdClass>(i));
        rows[n].sent               = g_retryStats[i].sent_count;
        rows[n].first_try          = g_retryStats[i].first_try_ack_count;
        rows[n].retry_rescued      = g_retryStats[i].retry_ack_count;
        rows[n].failed             = g_retryStats[i].fail_count;
        rows[n].total_retries_used = g_retryStats[i].total_retries_used;
        n++;
    }
    return n;
}

void AO_Telemetry_cmd_retry_tick(uint32_t now_ms) {
#ifndef ROCKETCHIP_HOST_TEST
    // COP-P owns on-wire resend and has no give-up (211.0-B-6 7.2.3). This tick
    // only sets the display timeout ("awaiting confirmation") and notices an
    // Initialize. It never removes the frame and never reports failure (R-61).
#ifdef ROCKETCHIP_JOB_STATION
    note_seq_delivered(now_ms);
#else
    (void)now_ms;
#endif
#else
    (void)now_ms;
#endif
}

// USB MAVLink in (QGC / Mission Planner). Station does not execute ARM
// on the pad MCU; pad ARM stays the operator path. QGC→Starcom commands
// are a later sitting.
void AO_Telemetry_feed_usb_byte(uint8_t byte) {
#ifndef ROCKETCHIP_HOST_TEST
    mavlink_message_t msg;
    mavlink_status_t status;

    if (mavlink_parse_char(MAVLINK_COMM_0, byte, &msg, &status) == 0) {
        return;
    }
    if ((msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) && (msg.sysid != 0)) {
        AO_Telemetry_notify_gcs_heartbeat();
        g_telemAo.gcs_heartbeat_count++;
        if constexpr (job::kRadioModeRx) {
            AO_RCOS_set_output_mode(StationOutputMode::kMavlink);
        }
    }
    (void)rc::gcs_mavlink_handle_usb_frame(
        &g_telemAo.gcs, &msg, gcs_usb_sink());
    if constexpr (!job::kRadioModeRx) {
        if (msg.msgid == MAVLINK_MSG_ID_COMMAND_LONG) {
            mavlink_command_long_t cmd;
            mavlink_msg_command_long_decode(&msg, &cmd);
            if (cmd.command == MAV_CMD_COMPONENT_ARM_DISARM) {
                uint16_t sig = (cmd.param1 > 0.5F)
                    ? static_cast<uint16_t>(rc::SIG_ARM)
                    : static_cast<uint16_t>(rc::SIG_DISARM);
                AO_FlightDirector_dispatch_signal(sig);
            } else if (cmd.command == MAV_CMD_DO_FLIGHTTERMINATION) {
                AO_FlightDirector_dispatch_signal(
                    static_cast<uint16_t>(rc::SIG_ABORT));
            }
        }
    }
#else
    (void)byte;
#endif
}

bool AO_Telemetry_is_gcs_connected() {
    return g_telemAo.gcs_state == GcsState::kGcsConnected;
}

// Notify that a GCS heartbeat was received (USB or LoRa)
void AO_Telemetry_notify_gcs_heartbeat() {
    g_telemAo.last_gcs_heartbeat_ms = now_ms();
    if (g_telemAo.gcs_state != GcsState::kGcsConnected) {
        g_telemAo.gcs_state = GcsState::kGcsConnected;
    }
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
