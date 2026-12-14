// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// [SC] diagnostic event and COMM_CHANGE log formatting for AO_Telemetry.
// Extracted from ao_telemetry.cpp (Item 4 Step 4.3).

#ifndef ROCKETCHIP_TELEMETRY_STARCOM_LOG_PRINTER_H
#define ROCKETCHIP_TELEMETRY_STARCOM_LOG_PRINTER_H

#include <cstdint>

#include "starcom_adapt/prox_link_session.h"
#include "starcom_adapt/starcom_diag_events.h"

namespace rc {

const char* starcom_turn_text(starcom_adapt::TurnCause c) noexcept;

const char* starcom_spdu_text(uint8_t type) noexcept;

const char* starcom_turn_event_text(starcom_adapt::TurnEvent t) noexcept;

// Per-turnaround [SC] MAC/PLCW/dwell trace lines (R-37 / R-63).
// Defaults OFF at boot so operator terminals stay quiet; bench tooling
// enables via CLI debug 't' when running radio_link_bench.
bool starcom_sc_trace_enabled() noexcept;
void starcom_sc_trace_set(bool enabled) noexcept;
bool starcom_sc_trace_toggle() noexcept;

// R-37 / R-63 log of one pump event.
void starcom_log_pump_event(const starcom_adapt::PumpEvent& e);

// Drains cc_sent_new, the pump event ring, and ev_lost delta into rc_log.
void starcom_log_comm_change_air(starcom_adapt::ProxLinkSession& pump,
                                 uint32_t& events_lost_logged);

}  // namespace rc

#endif  // ROCKETCHIP_TELEMETRY_STARCOM_LOG_PRINTER_H
