// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// [SC] diagnostic event ring and turn/dwell/drop logging types (R-37, R-63).

#ifndef ROCKETCHIP_STARCOM_DIAG_EVENTS_H
#define ROCKETCHIP_STARCOM_DIAG_EVENTS_H

#include "starcom/ccsds/mac.h"
#include "starcom_adapt/comm_catalog_map.h"

#include <array>
#include <cstdint>

namespace rc::starcom_adapt {

// R-37 logs. How this side got its send turn (211.0-B-6 table 6-10):
// E49 token, E48 or E50 timer back-up, E30 hail, or table 6-11 E69.
enum class TurnCause : std::uint8_t {
  none = 0,
  token,
  timer_e48,
  timer_e50,
  hail,
  remote_comm_change,
};

// R-37 logs. Why a received COMM_CHANGE did not start E69 (table 6-11).
enum class CommChangeDrop : std::uint8_t {
  none = 0,
  not_s60_61,  // table 6-11 E69 starts only in S60 or S61
};

// R-37 logs. A MAC turn event (211.0-B-6 table 6-10) or a state entry.
enum class TurnEvent : std::uint8_t {
  none = 0,  // the event is a COMM_CHANGE drop, not a turn event
  enter_s50,
  enter_s60,
  enter_s61,
  enter_s62,
  e44,  // Receive_Duration ended with carrier: stay in S60
  e45,  // Receive_Duration ended with carrier: stay in S61
  e48,  // Receive_Duration ended in S60 without carrier: take the turn
  e49,  // token received: take the turn
  e50,  // Receive_Duration ended in S61 or S62 without carrier: take the turn
  // R-63 bench logs, not turn events. They share the ring.
  s50_dwell,  // the board left S50 (any exit): dwell_ms, y and sd_ms are set
  plcw_tx,    // a PLCW was selected for output (coppBytesToSend, CoppOutput::plcw)
};

// R-37 logs. One pump event for the AO log, with the device time in ms.
// A drop has turn == none. The AO drains the ring in its poll loop.
struct PumpEvent {
  starcom::ccsds::Tick t = 0;
  TurnEvent turn = TurnEvent::none;
  starcom::ccsds::MacState state = starcom::ccsds::MacState::s1;
  CommChangeDrop why = CommChangeDrop::none;
  std::uint8_t idx = 0;        // catalog idx of the frame; kNoCatalogIdx: none
  std::uint8_t cmd_pos = 0;    // 1-based position of the SPDU in the frame
  std::uint8_t cmd_n = 0;      // SPDUs in the frame
  std::uint8_t cmd_type = 0;   // 211.0 directive type of the dropped SPDU
  std::uint32_t drop_n = 0;    // cc_drop_n after this drop
  std::uint32_t dwell_ms = 0;  // s50_dwell: time from the S50 entry to its exit
  std::uint8_t y = 0;          // s50_dwell: the last MAC Y seen while in S50
  std::uint32_t sd_ms = 0;     // s50_dwell: the session send_duration from the MIB
};

// Where one SPDU sits in its P-frame, for the drop log.
struct SpduPos {
  std::uint8_t idx = kNoCatalogIdx;  // catalog idx from the frame SET PL
  std::uint8_t pos = 0;              // 1-based
  std::uint8_t n = 0;
  std::uint8_t type = 0;
};

// Project choice: 16 events hold more than one contact cycle of turn events
// (about 6) and the 3 drops of one frame. The AO drains every tick.
inline constexpr std::uint8_t kPumpEventCap = 16;

// Non-owning view of the diagnostic event ring fields on ProxLinkSession.
struct DiagRingRef {
  std::array<PumpEvent, kPumpEventCap>& ev;
  std::uint8_t& head;
  std::uint8_t& len;
  std::uint32_t& lost;
};

// Non-owning view of the S50 dwell and state-transition tracker fields.
struct DiagStateRef {
  starcom::ccsds::MacState& ev_state;
  starcom::ccsds::Tick& s50_enter_t;
  std::uint8_t& s50_y;
  bool& s50_open;
};

void diag_push_event(DiagRingRef ring, PumpEvent const& e) noexcept;

void diag_push_turn(DiagRingRef ring, starcom::ccsds::MacSession const& mac,
                    TurnEvent turn) noexcept;

bool diag_take_event(std::array<PumpEvent, kPumpEventCap> const& ev,
                     std::uint8_t& ev_head, std::uint8_t& ev_len,
                     PumpEvent& out) noexcept;

// Record S50/S60/S61/S62 state entries and R-63 S50 dwell on exit.
void diag_note_state(DiagRingRef ring, DiagStateRef st,
                     starcom::ccsds::MacSession const& mac) noexcept;

// Record Table 6-10 timer turn events (E44, E45, E48, E50) for one MAC tick.
void diag_note_tick_turn(DiagRingRef ring, TurnCause& turn_cause,
                         starcom::ccsds::MacSession const& mac,
                         starcom::ccsds::MacState before,
                         starcom::ccsds::MacNotify notify_before) noexcept;

}  // namespace rc::starcom_adapt

#endif  // ROCKETCHIP_STARCOM_DIAG_EVENTS_H
