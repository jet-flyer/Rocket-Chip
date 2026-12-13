// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// CCSDS 211.1-B-4 §3.2 radio top-edge bridge: converts MAC control variables
// into radio_top::Controls and drives CARRIER_ACQUIRED / SYMBOL_INLOCK_STATUS
// from ModemSample polls, decoded frames, and Tail_Idle_Duration decay.

#ifndef ROCKETCHIP_STARCOM_PHY_SIGNAL_BRIDGE_H
#define ROCKETCHIP_STARCOM_PHY_SIGNAL_BRIDGE_H

#include "rocketchip/radio_top_edge.h"
#include "starcom/ccsds/mac.h"

namespace rc::starcom_adapt {

// 211.1-B-4 §3.2: read the four MAC control variables (MODE, DUPLEX, TRANSMIT, MODULATION).
rc::radio_top::Controls phy_bridge_controls(
    starcom::ccsds::MacSession const& mac) noexcept;

// Monotonic clock advance for the PHY signal tracker.
starcom::ccsds::Tick phy_bridge_advance_clock(
    starcom::ccsds::Tick& phy_now, starcom::ccsds::Tick now) noexcept;

// W4 (211.1-B-4 Table 3-3): in half duplex, TRANSMIT on turns the receiver off
// and drops CARRIER_ACQUIRED and SYMBOL_INLOCK_STATUS immediately.
void phy_bridge_follow_transmit(rc::radio_top::SignalTracker& phy,
                                bool& rx_off_for_tx,
                                starcom::ccsds::Tick phy_now,
                                starcom::ccsds::MacSession& mac) noexcept;

// Feed one ModemSample (rows C2, C3) into SignalTracker and MacSession.
void phy_bridge_note_evidence(rc::radio_top::SignalTracker& phy,
                              bool& rx_off_for_tx,
                              starcom::ccsds::Tick phy_now,
                              starcom::ccsds::MacSession& mac,
                              rc::radio_top::ModemSample const& s,
                              starcom::ccsds::Tick now) noexcept;

// Record carrier + symbol-inlock evidence from a decoded air frame.
void phy_bridge_note_frame_evidence(rc::radio_top::SignalTracker& phy,
                                    bool& rx_off_for_tx,
                                    starcom::ccsds::Tick phy_now,
                                    starcom::ccsds::MacSession& mac) noexcept;

// C4 decay check on MAC tick. Returns true when CARRIER_ACQUIRED fell false.
bool phy_bridge_tick(rc::radio_top::SignalTracker& phy,
                     starcom::ccsds::Tick& phy_now,
                     starcom::ccsds::MacSession& mac,
                     starcom::ccsds::Tick now_in) noexcept;

}  // namespace rc::starcom_adapt

#endif  // ROCKETCHIP_STARCOM_PHY_SIGNAL_BRIDGE_H
