// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project

#include "starcom_adapt/starcom_diag_events.h"

namespace rc::starcom_adapt {

void diag_push_event(DiagRingRef ring, PumpEvent const& e) noexcept {
  if (ring.len >= kPumpEventCap) {
    ++ring.lost;
    return;
  }
  const auto slot =
      static_cast<std::uint8_t>((ring.head + ring.len) % kPumpEventCap);
  ring.ev[slot] = e;
  ++ring.len;
}

void diag_push_turn(DiagRingRef ring, starcom::ccsds::MacSession const& mac,
                    TurnEvent turn) noexcept {
  PumpEvent e{};
  e.t = mac.last_now;
  e.turn = turn;
  e.state = mac.state;
  diag_push_event(ring, e);
}

bool diag_take_event(std::array<PumpEvent, kPumpEventCap> const& ev,
                     std::uint8_t& ev_head, std::uint8_t& ev_len,
                     PumpEvent& out) noexcept {
  if (ev_len == 0U) {
    return false;
  }
  out = ev[ev_head];
  ev_head = static_cast<std::uint8_t>((ev_head + 1U) % kPumpEventCap);
  --ev_len;
  return true;
}

void diag_note_state(DiagRingRef ring, DiagStateRef st,
                     starcom::ccsds::MacSession const& mac) noexcept {
  const auto cur = mac.state;
  if (cur == starcom::ccsds::MacState::s50) {
    st.s50_y = mac.y;  // Y can change inside S50 (E63 sets Y=2)
  }
  if (cur == st.ev_state) {
    return;
  }
  if (st.ev_state == starcom::ccsds::MacState::s50 && st.s50_open) {
    PumpEvent e{};
    e.t = mac.last_now;
    e.turn = TurnEvent::s50_dwell;
    e.state = cur;
    e.dwell_ms = static_cast<std::uint32_t>(mac.last_now - st.s50_enter_t);
    e.y = st.s50_y;
    e.sd_ms = static_cast<std::uint32_t>(mac.mib.send_duration);
    diag_push_event(ring, e);
    st.s50_open = false;
  }
  st.ev_state = cur;
  switch (cur) {
    case starcom::ccsds::MacState::s50:
      st.s50_enter_t = mac.last_now;
      st.s50_open = true;
      diag_push_turn(ring, mac, TurnEvent::enter_s50);
      break;
    case starcom::ccsds::MacState::s60:
      diag_push_turn(ring, mac, TurnEvent::enter_s60);
      break;
    case starcom::ccsds::MacState::s61:
      diag_push_turn(ring, mac, TurnEvent::enter_s61);
      break;
    case starcom::ccsds::MacState::s62:
      diag_push_turn(ring, mac, TurnEvent::enter_s62);
      break;
    default:
      break;
  }
}

void diag_note_tick_turn(DiagRingRef ring, TurnCause& turn_cause,
                         starcom::ccsds::MacSession const& mac,
                         starcom::ccsds::MacState before,
                         starcom::ccsds::MacNotify notify_before) noexcept {
  using starcom::ccsds::MacState;
  const auto cur = mac.state;
  if (cur == MacState::s51 && before == MacState::s60) {
    turn_cause = TurnCause::timer_e48;
    diag_push_turn(ring, mac, TurnEvent::e48);
  } else if (cur == MacState::s51 &&
             (before == MacState::s61 || before == MacState::s62)) {
    turn_cause = TurnCause::timer_e50;
    diag_push_turn(ring, mac, TurnEvent::e50);
  } else if (cur == before && mac.notify != notify_before) {
    if (cur == MacState::s60 &&
        mac.notify == starcom::ccsds::MacNotify::sender_overran) {
      diag_push_turn(ring, mac, TurnEvent::e44);
    } else if (cur == MacState::s61 &&
               mac.notify == starcom::ccsds::MacNotify::no_data_this_contact) {
      diag_push_turn(ring, mac, TurnEvent::e45);
    } else {
      /* no action: another notify, not a turn event */
    }
  } else {
    /* no action: no timer turn event this tick */
  }
}

}  // namespace rc::starcom_adapt
