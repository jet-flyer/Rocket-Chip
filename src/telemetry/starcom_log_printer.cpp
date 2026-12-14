// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// [SC] diagnostic event and COMM_CHANGE log formatting for AO_Telemetry.
// Extracted from ao_telemetry.cpp (Item 4 Step 4.3).

#include "telemetry/starcom_log_printer.h"

#include "rocketchip/rc_log.h"
#include "starcom/ccsds/spdu.h"

namespace rc {

static bool g_sc_trace_enabled = false;

bool starcom_sc_trace_enabled() noexcept {
    return g_sc_trace_enabled;
}

void starcom_sc_trace_set(bool enabled) noexcept {
    g_sc_trace_enabled = enabled;
}

bool starcom_sc_trace_toggle() noexcept {
    g_sc_trace_enabled = !g_sc_trace_enabled;
    return g_sc_trace_enabled;
}

const char* starcom_turn_text(starcom_adapt::TurnCause c) noexcept {
    using starcom_adapt::TurnCause;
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

const char* starcom_spdu_text(uint8_t type) noexcept {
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

const char* starcom_turn_event_text(starcom_adapt::TurnEvent t) noexcept {
    using starcom_adapt::TurnEvent;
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

void starcom_log_pump_event(const starcom_adapt::PumpEvent& e) {
    if (e.turn == starcom_adapt::TurnEvent::none) {
        rc_log("[SC] COMM_CHANGE dropped S%u why=%s n=%lu idx=%u "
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
    if (e.turn == starcom_adapt::TurnEvent::plcw_tx) {
        // R-63 bench log: one line per PLCW selected for output.
        rc_log("[SC] plcw tx t=%lu\n", static_cast<unsigned long>(e.t));
        return;
    }
    if (e.turn == starcom_adapt::TurnEvent::s50_dwell) {
        // R-63 bench log: the board left S50 (any exit). dwell, sd and t are
        // firmware ms; sd is the session send_duration, so the bench limit
        // needs no constant.
        rc_log("[SC] s50 dwell=%lu sd=%lu t=%lu y=%u\n",
               static_cast<unsigned long>(e.dwell_ms),
               static_cast<unsigned long>(e.sd_ms),
               static_cast<unsigned long>(e.t),
               static_cast<unsigned>(e.y));
        return;
    }
    rc_log("[SC] MAC %s S%u t=%lu\n", starcom_turn_event_text(e.turn),
           static_cast<unsigned>(e.state),
           static_cast<unsigned long>(e.t));
}

void starcom_log_comm_change_air(starcom_adapt::ProxLinkSession& pump,
                                 uint32_t& events_lost_logged) {
    if (pump.cc_sent_new) {
        pump.cc_sent_new = false;
        rc_log("[SC] COMM_CHANGE sent idx=%u request S%u turn=%s try=%u\n",
               static_cast<unsigned>(pump.pending_catalog_idx),
               static_cast<unsigned>(pump.cc_sent_state),
               starcom_turn_text(pump.cc_sent_turn),
               static_cast<unsigned>(pump.cc_sent_n) + 1U);
    }
    pump.cc_drop_new = false;
    starcom_adapt::PumpEvent e{};
    for (uint8_t i = 0; i < starcom_adapt::kPumpEventCap; ++i) {
        if (!starcom_adapt::pump_take_event(pump, e)) {
            break;
        }
        if ((e.turn == starcom_adapt::TurnEvent::none) || g_sc_trace_enabled) {
            starcom_log_pump_event(e);
        }
    }
    if (pump.ev_lost != events_lost_logged) {
        events_lost_logged = pump.ev_lost;
        if (g_sc_trace_enabled) {
            rc_log("[SC] MAC events lost n=%lu\n",
                   static_cast<unsigned long>(events_lost_logged));
        }
    }
}

}  // namespace rc
