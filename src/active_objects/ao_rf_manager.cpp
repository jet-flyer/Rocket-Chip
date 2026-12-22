// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// AO_RfManager — RF link manager implementation.
//
// Event flow:
//   AO_Radio posts SIG_RADIO_RX on every valid RX → AO_RfManager handles,
//   updates per-RX state (LQ, anchor_estimate, consec counters, state-machine
//   transitions).
//   10 Hz internal tick drives forced-ACQ / miss accounting on RX absence.
//
// Design: docs/plans/STAGE_T_T14_DESIGN.md
//============================================================================

#include "ao_rf_manager.h"
#include "ao_telemetry.h"            // AO_Telemetry_get_starcom_link
#include "safety/rf_link_health.h"   // pure state-machine helpers (host-testable)
#include "rocketchip/ao_signals.h"   // rc::RadioRxEvt, rc::SIG_RADIO_RX
#include "rocketchip/board.h"        // board::kNeoPixelCount
#include "rocketchip/job.h"          // job::kRole
#include "rocketchip/rc_log.h"
#include "ao_notify.h"               // IVP-T14 #10 + CCSDS station link notify
#include "diag/radio_rate_counters.h"
#include "starcom/ccsds/copp.h"      // FopPState
#include "starcom/ccsds/mac.h"       // MacMode, MacState
#include "starcom_adapt/rf_signal_scale.h"
#include <string.h>

#ifndef ROCKETCHIP_HOST_TEST
#include "pico/time.h"
#endif

namespace rc {

// ============================================================================
// Constants — AO-specific (pure state-machine constants live in
// safety/rf_link_health.h, shared with host tests).
// ============================================================================

// 10 Hz internal tick: 100 Hz QF base / 10 = every 10 ticks.
// Drives the deadman/forced-ACQ checks that fire on absence of RX.
static constexpr uint16_t kRfTickInterval = 10U;

// ============================================================================
// Private signal — 10 Hz tick
// ============================================================================
enum : uint16_t {
    SIG_RFMGR_TICK = rc::SIG_AO_MAX + 20
};

// ============================================================================
// AO struct
// ============================================================================

struct RfManager {
    QActive super;                // QP/C base (must be first)
    QTimeEvt tick_timer;
    RfManagerState state;         // Snapshot exposed via get_state()
    uint32_t nav_period_ms;       // Current nav cadence (for deadman math)
    uint16_t alpha_scaled;        // Filter coefficient × kAlphaScale
    // LQ sliding window: 1 bit per RX slot (1=good, 0=miss/crc_err).
    // Window advances per 10 Hz tick (if no RX occurred, slot = 0) AND
    // per RX event (slot = 1, displaces oldest).
    uint16_t lq_window;           // uses low kLqWindowSize bits
    uint8_t  lq_window_count;     // valid bits in window (0..kLqWindowSize)
    uint32_t next_miss_due_ms;    // 0 = none; one miss per nav slot
    starcom::adapters::LinkNotifyState link_notify;
    uint8_t  link_bar_level;
    bool     had_active_session;
    bool     link_notify_inited;
};

static RfManager g_rf;

// Queue depth 16: 10 Hz tick + bursty SIG_RADIO_RX at up to nav_rate (10 Hz).
// LL Entry 32 / Stage 9 queue-overflow analysis: 16 handles a 160 ms stall
// (e.g., flash op) without overflow.
static QEvtPtr g_rfQueue[16];

// ============================================================================
// Forward declarations
// ============================================================================
static QState rf_initial(RfManager * const me, QEvt const * const e);
static QState rf_running(RfManager * const me, QEvt const * const e);

static void handle_valid_rx(RfManager * const me, const RadioRxEvt * const rx);
static void handle_tick(RfManager * const me);
static void apply_mac_step(RfManager * const me, bool mac_data_active,
                           bool peer_plcw, RfMacLossReason loss_event,
                           uint8_t mac_state);
static void update_station_link_notify(RfManager * const me,
                                       const StarcomLinkStatus& sc,
                                       bool loss_active);
static void sync_from_telemetry(RfManager * const me);

static_assert(kMacModeActive == static_cast<uint8_t>(starcom::ccsds::MacMode::active),
              "kMacModeActive drifted from starcom::ccsds::MacMode::active");
static_assert(kMacStateS80 == static_cast<uint8_t>(starcom::ccsds::MacState::s80),
              "kMacStateS80 drifted from starcom::ccsds::MacState::s80");

// ============================================================================
// Utility
// ============================================================================
static uint32_t now_ms_impl() {
#ifndef ROCKETCHIP_HOST_TEST
    return to_ms_since_boot(get_absolute_time());
#else
    return 0;
#endif
}

static uint32_t now_us_impl() {
#ifndef ROCKETCHIP_HOST_TEST
    return time_us_32();
#else
    return 0;
#endif
}

// Advance the LQ window, inserting `good_bit` (1=good RX, 0=miss/crc_err).
// Delegates bit-shift to shared helper; increments count guard.
static void lq_window_push(RfManager * me, uint8_t good_bit) {
    me->lq_window = rf_lq_window_push(me->lq_window, good_bit);
    if (me->lq_window_count < kRfLqWindowSize) {
        me->lq_window_count++;
    }
}

// ============================================================================
// Transition handlers (W13 / J23: Prox-1 MAC session + Annex D link-loss UX)
// ============================================================================

static void apply_mac_step(RfManager * const me, bool mac_data_active,
                           bool peer_plcw, RfMacLossReason loss_event,
                           uint8_t mac_state) {
    RfManagerState& s = me->state;
    s.lq_pct = rf_lq_compute_pct(me->lq_window, me->lq_window_count);

    RfMacLinkInput in{};
    in.current         = s.state;
    in.mac_data_active = mac_data_active;
    in.peer_plcw       = peer_plcw;
    in.loss_event      = loss_event;
    in.lq_pct          = s.lq_pct;
    in.lq_window_count = me->lq_window_count;

    const RfMacStepResult res = rf_mac_link_step(in);
    s.state = res.next;
    if (res.next == LinkState::kAcq) {
        s.anchor_valid = false;
        s.consec_good_rx = 0;
    }
    if (res.post_vehicle_lost) {
        AO_Notify_post_vehicle_lost();
        rc::rc_log("[RF] vehicle_lost (reason=%s mac=s%u)\n",
                   rf_mac_loss_reason_name(loss_event),
                   static_cast<unsigned>(mac_state));
    }
    if (res.post_vehicle_found) {
        AO_Notify_post_vehicle_found();
        rc::rc_log("[RF] vehicle_found (mac=A/s%u)\n",
                   static_cast<unsigned>(mac_state));
    }
}

static starcom::adapters::LinkNotifyInput build_station_link_input(
    const RfManager * const me, const StarcomLinkStatus& sc, bool loss_active) {
    starcom::adapters::LinkNotifyInput in{};
    in.mac_mode = static_cast<starcom::ccsds::MacMode>(sc.mac_mode);
    in.mac_state = static_cast<starcom::ccsds::MacState>(sc.mac_state);
    in.fop_state = sc.fop_resync ? starcom::ccsds::FopPState::s2_resync
                                 : starcom::ccsds::FopPState::s1_active;
    in.plcw_heard = sc.peer_plcw;
    in.comm_change_active = sc.comm_change_active;
    in.loss_active = loss_active;
    in.had_active_session = me->had_active_session;
    in.link_degraded = (me->state.state == LinkState::kTrackDegraded);
    if (sc.rx_ok_count > 0U) {
        const int16_t eff_rssi = rc::starcom_adapt::lora_effective_rssi_dbm(
            sc.last_rx_rssi, sc.last_rx_snr);
        in.signal_pct = rc::starcom_adapt::rf_margin_to_signal_pct(
            eff_rssi, sc.last_rx_sens_dbm);
    } else {
        in.signal_pct = 0U;
    }
    in.prev_margin_grade = me->link_notify.margin_grade;
    return in;
}

static void update_station_link_notify(RfManager * const me,
                                       const StarcomLinkStatus& sc,
                                       bool loss_active) {
    if constexpr (job::kRole != job::DeviceRole::kStation) {
        (void)me;
        (void)sc;
        (void)loss_active;
        return;
    }
    const auto mac_mode = static_cast<starcom::ccsds::MacMode>(sc.mac_mode);
    const auto mac_state = static_cast<starcom::ccsds::MacState>(sc.mac_state);
    if (starcom::adapters::macDataActive(mac_mode, mac_state) && !loss_active) {
        me->had_active_session = true;
    }
    const starcom::adapters::LinkNotifyInput in =
        build_station_link_input(me, sc, loss_active);
    const starcom::adapters::LinkNotifyState prev = me->link_notify;
    const starcom::adapters::LinkNotifyState next =
        starcom::adapters::evaluateLinkNotify(in);

    constexpr uint8_t kBarSteps =
        (board::kNeoPixelCount > 1U) ? board::kNeoPixelCount : 1U;
    const uint8_t bar_level =
        (next.kind == starcom::adapters::LinkNotifyKind::kActiveSynced)
            ? starcom::adapters::quantizeSignalLevel(
                  next.signal_pct, kBarSteps, me->link_bar_level)
            : 0U;

    const bool changed = !me->link_notify_inited ||
                         (next.kind != prev.kind) ||
                         (next.grade != prev.grade);
    me->link_notify = next;
    me->link_bar_level = bar_level;
    me->link_notify_inited = true;

    if (changed) {
        rc::rc_log("[NOTIFY] link %s -> %s (grade=%s sig=%u%% mac=%u/s%u)\n",
                   starcom::adapters::linkNotifyKindName(prev.kind),
                   starcom::adapters::linkNotifyKindName(next.kind),
                   starcom::adapters::signalGradeName(next.grade),
                   static_cast<unsigned>(next.signal_pct),
                   static_cast<unsigned>(sc.mac_mode),
                   static_cast<unsigned>(sc.mac_state));
    }
    AO_Notify_post_station_link(static_cast<uint8_t>(next.kind),
                                static_cast<uint8_t>(next.grade),
                                bar_level);
}

static void sync_from_telemetry(RfManager * const me) {
    const StarcomLinkStatus sc = AO_Telemetry_get_starcom_link();
    apply_mac_step(me, rf_mac_data_active(sc.mac_mode, sc.mac_state),
                   sc.peer_plcw, RfMacLossReason::kNone, sc.mac_state);
    update_station_link_notify(me, sc, false);
}

// ============================================================================
// RX event handler — display/telemetry metrics only; link state follows MAC
// ============================================================================
static void handle_valid_rx(RfManager * const me, const RadioRxEvt * const rx) {
    RfManagerState& s = me->state;

    uint32_t now_us = now_us_impl();
    uint32_t now_ms = now_ms_impl();

    const bool good = (rx->len > 0);

    if (good) {
        s.packets_good++;
        lq_window_push(me, 1U);

        // Anchor-estimate filter (§3). On first RX, seed directly.
        if (!s.anchor_valid) {
            s.anchor_estimate_us = static_cast<int32_t>(now_us);
            s.anchor_valid = true;
        } else {
            // Expected next arrival relative to the filter: s.anchor + nav_period.
            int32_t expected_us = s.anchor_estimate_us +
                                  static_cast<int32_t>(me->nav_period_ms) * 1000;
            int32_t error_us = static_cast<int32_t>(now_us) - expected_us;
            s.anchor_estimate_us +=
                rf_anchor_correction_us(error_us, me->alpha_scaled);
        }

        s.last_rx_us = now_us;
        s.last_rx_ms = now_ms;
        me->next_miss_due_ms = now_ms + me->nav_period_ms;
        s.last_rx_rssi_dbm = rx->rssi;
        s.last_rx_snr_db = rx->snr;
        s.consec_good_rx++;
        s.consec_missed_rx = 0;
    } else {
        s.packets_crc_err++;
        lq_window_push(me, 0U);
        s.consec_good_rx = 0;
    }

    sync_from_telemetry(me);
}

// ============================================================================
// 10 Hz tick handler — display LQ accounting; link-loss owned by Prox-1 MAC
// ============================================================================
static void handle_tick(RfManager * const me) {
    RfManagerState& s = me->state;
    uint32_t now_ms = now_ms_impl();

    // Pure display LQ accounting while tracking an active anchor.
    if (s.state != LinkState::kAcq && s.anchor_valid) {
        uint32_t nav_period_ms = me->nav_period_ms;
        if (nav_period_ms == 0) { nav_period_ms = 200U; }  // sanity

        if (rf_charge_miss_slot(now_ms, s.last_rx_ms, nav_period_ms,
                                &me->next_miss_due_ms)) {
            lq_window_push(me, 0U);
            s.consec_missed_rx++;
            s.consec_good_rx = 0;
            s.packets_missed++;
            s.lq_pct = rf_lq_compute_pct(me->lq_window, me->lq_window_count);
        }
    }

    sync_from_telemetry(me);
}

// ============================================================================
// State handlers
// ============================================================================

static QState rf_initial(RfManager * const me, QEvt const * const e) {
    (void)e;

    // Subscribe to RadioRx events from AO_Radio.
    // Both station and vehicle need RF link health tracking.
    QActive_subscribe(&me->super, rc::SIG_RADIO_RX);

    // Arm 10 Hz internal tick
    QTimeEvt_armX(&me->tick_timer, kRfTickInterval, kRfTickInterval);

    return Q_TRAN(&rf_running);
}

static QState rf_running(RfManager * const me, QEvt const * const e) {
    switch (e->sig) {
    case SIG_RFMGR_TICK: {
        handle_tick(me);
        return Q_HANDLED();
    }
    case rc::SIG_RADIO_RX: {
        auto const * rx = rc::evt_cast<rc::RadioRxEvt>(e);
        handle_valid_rx(me, rx);
        return Q_HANDLED();
    }
    default:
        break;
    }
    return Q_SUPER(&QHsm_top);
}

// ============================================================================
// Public interface
// ============================================================================

QActive * const AO_RfManager = &g_rf.super;

void AO_RfManager_start(uint8_t prio, uint32_t nav_period_ms_init) {
    // Initialize AO state before Q_NEW_REF-style init so first RX has
    // sensible defaults.
    memset(&g_rf.state, 0, sizeof(g_rf.state));
    g_rf.state.state = LinkState::kAcq;
    g_rf.state.anchor_valid = false;
    g_rf.nav_period_ms = (nav_period_ms_init != 0) ? nav_period_ms_init : 200U;
    g_rf.alpha_scaled = kRfAlphaInit;
    g_rf.lq_window = 0;
    g_rf.lq_window_count = 0;
    g_rf.next_miss_due_ms = 0;
    g_rf.link_notify = {};
    g_rf.link_bar_level = 0U;
    g_rf.had_active_session = false;
    g_rf.link_notify_inited = false;

    QActive_ctor(&g_rf.super, Q_STATE_CAST(&rf_initial));
    QTimeEvt_ctorX(&g_rf.tick_timer, &g_rf.super, SIG_RFMGR_TICK, 0U);

    QActive_start(&g_rf.super,
                  Q_PRIO(prio, 0U),
                  g_rfQueue,
                  Q_DIM(g_rfQueue),
                  nullptr, 0U,
                  nullptr);
}

const RfManagerState* AO_RfManager_get_state() {
    // Cooperative-dispatch-only invariant documented in header. No runtime
    // guard — invariant is contract, not enforcement. Debug builds could
    // assert-on-Core1-access in future.
    return &g_rf.state;
}

const starcom::adapters::LinkNotifyState* AO_RfManager_get_link_notify() {
    return &g_rf.link_notify;
}

void AO_RfManager_set_nav_period_ms(uint32_t nav_period_ms) {
    if (nav_period_ms == 0) { nav_period_ms = 200U; }
    if (nav_period_ms > 5000U) { nav_period_ms = 5000U; }  // sanity cap
    if (g_rf.nav_period_ms == nav_period_ms) {
        return;
    }
    g_rf.nav_period_ms = nav_period_ms;
    // Old 10 Hz miss bits would keep TRACK_DEGRADED after a 10->2 Hz hop.
    g_rf.lq_window = 0;
    g_rf.lq_window_count = 0;
    g_rf.next_miss_due_ms = 0;
    g_rf.link_notify = {};
    g_rf.link_bar_level = 0U;
    g_rf.had_active_session = false;
    g_rf.link_notify_inited = false;
    g_rf.state.consec_missed_rx = 0;
    // New nav period. Do not mix the old pad RX span with the new one.
#ifndef ROCKETCHIP_HOST_TEST
    radio_rate_rx_window_reset(to_ms_since_boot(get_absolute_time()));
#else
    radio_rate_rx_window_reset(0U);
#endif
    rc::rc_log("[RF] nav period %u ms\n",
               static_cast<unsigned>(nav_period_ms));
}

const char* link_state_name(LinkState s) {
    switch (s) {
    case LinkState::kAcq:           return "ACQ";
    case LinkState::kTentative:     return "TENTATIVE";
    case LinkState::kTrack:         return "TRACK";
    case LinkState::kTrackDegraded: return "TRACK_DEGRADED";
    }
    return "?";
}

void AO_RfManager_on_mac_link_loss(RfMacLossReason reason) {
    const StarcomLinkStatus sc = AO_Telemetry_get_starcom_link();
    apply_mac_step(&g_rf, false, sc.peer_plcw, reason, sc.mac_state);
    update_station_link_notify(&g_rf, sc, true);
}

void AO_RfManager_sync_mac_link(uint8_t mac_mode, uint8_t mac_state,
                                bool peer_plcw) {
    apply_mac_step(&g_rf, rf_mac_data_active(mac_mode, mac_state), peer_plcw,
                   RfMacLossReason::kNone, mac_state);
    StarcomLinkStatus sc = AO_Telemetry_get_starcom_link();
    sc.mac_mode = mac_mode;
    sc.mac_state = mac_state;
    sc.peer_plcw = peer_plcw;
    update_station_link_notify(&g_rf, sc, false);
}

} // namespace rc
