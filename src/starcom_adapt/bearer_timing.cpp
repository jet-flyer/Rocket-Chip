// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project

#include "starcom_adapt/bearer_timing.h"

namespace rc::starcom_adapt {

starcom::ccsds::MacMib build_prox_mib(BearerTimingProfile const& prof,
                                      starcom::ccsds::Scid local) noexcept {
  starcom::ccsds::MacMib m{};
  const MacSessionWindows w = compute_mac_windows(prof);
  m.carrier_only_duration = prof.carrier_only_ms;
  m.acquisition_idle_duration = prof.acquisition_idle_ms;
  m.tail_idle_duration = prof.tail_idle_ms;
  const bool station = (local == starcom::ccsds::Scid{2});
  if (station) {
    m.send_duration = w.stn_send;
    m.receive_duration = w.stn_recv;
  } else {
    m.send_duration = w.veh_send;
    m.receive_duration = w.veh_recv;
  }
  m.hail_wait_duration = prof.hail_wait_ms;
  m.hail_lifetime = prof.hail_lifetime_ms;
  // 211.0-B-6 Table 6-2 S80, Annex C Drop_Carrier_Duration (DLL-172) and
  // Tables 6-7/6-10 Reconnect_Wait_Duration: hold caller TX off for
  // (Maximum_Failed_Token_Passes + 1) token cycles so responder enters S2 before E84.
  m.drop_carrier_duration = w.reconnect_wait;
  m.reconnect_wait_duration = w.reconnect_wait;
  m.maximum_failed_token_passes = w.max_failed_token_passes;
  m.comm_change_lifetime = prof.comm_change_lifetime;
  m.carrier_loss_timer_duration = w.carrier_loss;
  m.plcw_repeat_interval = w.veh_send;
  // 211.0-B-6 SET V(R) persistent activity (7.2.3.2.1 b, e; Annex C DLL-179, DLL-176).
  m.resync_waiting_period = w.token_cycle;
  m.resync_lifetime = w.reconnect_wait;
  m.local_scid = local;
  m.local_pcid = kSoakPcid;
  return m;
}

starcom::ccsds::MacMib flight_mac_mib(starcom::ccsds::Scid local) noexcept {
  return build_prox_mib(kLoraBearerTiming, local);
}

starcom::ccsds::MacMib flight_mac_mib_for_modem(
    starcom::ccsds::Scid local, bool fsk) noexcept {
  return build_prox_mib(fsk ? kFskBearerTiming : kLoraBearerTiming, local);
}

}  // namespace rc::starcom_adapt
