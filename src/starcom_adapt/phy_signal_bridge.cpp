// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project

#include "starcom_adapt/phy_signal_bridge.h"

namespace rc::starcom_adapt {

// 211.1-B-4 §3.2: the radio_top enums match Starcom's MacMode / MacDuplex values.
static_assert(static_cast<int>(rc::radio_top::Mode::active) ==
              static_cast<int>(starcom::ccsds::MacMode::active));
static_assert(static_cast<int>(rc::radio_top::Mode::connecting_t) ==
              static_cast<int>(starcom::ccsds::MacMode::connecting_t));
static_assert(static_cast<int>(rc::radio_top::Duplex::simplex_receive) ==
              static_cast<int>(starcom::ccsds::MacDuplex::simplex_receive));
static_assert(static_cast<int>(rc::radio_top::Duplex::half) ==
              static_cast<int>(starcom::ccsds::MacDuplex::half));

rc::radio_top::Controls phy_bridge_controls(
    starcom::ccsds::MacSession const& mac) noexcept {
  const starcom::ccsds::MacPhy phy = starcom::ccsds::macPhy(mac);
  rc::radio_top::Controls c{};
  c.mode = static_cast<rc::radio_top::Mode>(mac.mode);
  c.duplex = static_cast<rc::radio_top::Duplex>(mac.duplex);
  c.transmit = phy.transmit;
  c.modulation = phy.modulation;
  return c;
}

starcom::ccsds::Tick phy_bridge_advance_clock(
    starcom::ccsds::Tick& phy_now, starcom::ccsds::Tick now) noexcept {
  if (now > phy_now) {
    phy_now = now;
  }
  return phy_now;
}

void phy_bridge_follow_transmit(rc::radio_top::SignalTracker& phy,
                                bool& rx_off_for_tx,
                                starcom::ccsds::Tick phy_now,
                                starcom::ccsds::MacSession& mac) noexcept {
  const bool off =
      rc::radio_top::receiver_off_for_transmit(phy_bridge_controls(mac));
  if (off && !rx_off_for_tx) {
    rc::radio_top::tracker_receiver_off(phy);
    if (mac.symbol_inlock) {
      starcom::ccsds::macSetSymbolInlock(mac, false, phy_now);
    }
    if (mac.carrier_acquired) {
      starcom::ccsds::macSetCarrierAcquired(mac, false, phy_now);
    }
  }
  rx_off_for_tx = off;
}

void phy_bridge_note_evidence(rc::radio_top::SignalTracker& phy,
                              bool& rx_off_for_tx,
                              starcom::ccsds::Tick phy_now,
                              starcom::ccsds::MacSession& mac,
                              rc::radio_top::ModemSample const& s,
                              starcom::ccsds::Tick now) noexcept {
  phy_bridge_follow_transmit(phy, rx_off_for_tx, phy_now, mac);
  if (rx_off_for_tx) {
    rc::radio_top::ModemSample counts{};
    counts.header_count = s.header_count;
    counts.packet_count = s.packet_count;
    rc::radio_top::tracker_note(phy, counts, now);
    return;
  }
  rc::radio_top::tracker_note(phy, s, now);
  if (rc::radio_top::carrier_evidence(s)) {
    starcom::ccsds::macSetCarrierAcquired(mac, true, now);
  }
  if (rc::radio_top::lock_evidence(s)) {
    starcom::ccsds::macSetSymbolInlock(mac, true, now);
  }
}

void phy_bridge_note_frame_evidence(rc::radio_top::SignalTracker& phy,
                                    bool& rx_off_for_tx,
                                    starcom::ccsds::Tick phy_now,
                                    starcom::ccsds::MacSession& mac) noexcept {
  rc::radio_top::ModemSample s{};
  s.packet_ok = true;
  phy_bridge_note_evidence(phy, rx_off_for_tx, phy_now, mac, s, phy_now);
}

bool phy_bridge_tick(rc::radio_top::SignalTracker& phy,
                     starcom::ccsds::Tick& phy_now,
                     starcom::ccsds::MacSession& mac,
                     starcom::ccsds::Tick now_in) noexcept {
  const starcom::ccsds::Tick now = phy_bridge_advance_clock(phy_now, now_in);
  const rc::radio_top::Signals before = phy.out;
  rc::radio_top::tracker_tick(phy, now, mac.mib.tail_idle_duration);
  if (before.symbol_inlock && !phy.out.symbol_inlock) {
    starcom::ccsds::macSetSymbolInlock(mac, false, now);
  }
  if (before.carrier_acquired && !phy.out.carrier_acquired) {
    starcom::ccsds::macSetCarrierAcquired(mac, false, now);
    return true;
  }
  return false;
}

}  // namespace rc::starcom_adapt
