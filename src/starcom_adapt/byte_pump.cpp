// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project

#include "starcom_adapt/byte_pump.h"

#include "starcom_adapt/nav_sdu.h"
#include "starcom_adapt/cmd_sdu.h"
#include "flight_director/mission_profile_data.h"
#include "rocketchip/radio_config_table.h"
#include "rocketchip/radio_config_airtime.h"
#include "rocketchip/job.h"
#include "rocketchip/host_build.h"
#include "starcom/error.h"

#include <tl/expected.hpp>

#include <cstring>
#include "starcom_adapt/prox/prox_comm.h"

namespace rc::starcom_adapt {

namespace {

// Airtime in whole ms (ceil) from the radio port query. The port answers
// per preset (rocketchip/radio_config_airtime.h); no modem formula here.
starcom::ccsds::Tick preset_airtime_ms(rc::RadioConfigEntry const& e,
                                       std::uint8_t octets) noexcept {
  const std::uint32_t us = rc::radio_preset_airtime_us(e, octets);
  return static_cast<starcom::ccsds::Tick>((us + 999U) / 1000U);
}

// The slowest preset in the rate table for this frame size.
starcom::ccsds::Tick worst_preset_airtime_ms(std::uint8_t octets) noexcept {
  starcom::ccsds::Tick worst = 0;
  for (std::size_t i = 0; i < rc::kRadioConfigTableSize; ++i) {
    const auto t = preset_airtime_ms(rc::kRadioConfigTable[i], octets);
    if (t > worst) {
      worst = t;
    }
  }
  return worst;
}

// The hailing preset as a rate-table row: the row of the boot default (prox::kHailingCatalogIdx, ruling HC1).
rc::RadioConfigEntry const& hail_preset() noexcept {
  return rc::kRadioConfigTable[prox::kHailingCatalogIdx];
}

// Session-static MAC windows in ms. Annex C: these timers are session
// static and set before the session (210.0-G-2 2.3.4.3), so they are sized
// once for the slowest preset in the rate table and do not change at a hop.
struct MacWindows {
  starcom::ccsds::Tick stn_send = 0;
  starcom::ccsds::Tick veh_send = 0;
  starcom::ccsds::Tick stn_recv = 0;
  starcom::ccsds::Tick veh_recv = 0;
  starcom::ccsds::Tick carrier_loss = 0;
};

MacWindows session_windows(starcom::ccsds::Tick nav_ms,
                           starcom::ccsds::Tick turn_ms) noexcept {
  // The PLCW is a 2-octet fixed SPDU (211.0-B-6 3.2.4.3.2, Fig 3-5). The E39
  // SET CONTROL token is one directive in a Type 1 SPDU: a header octet and
  // 2 octets (3.2.4.2.2, B1.1.2). Both leave after Send_Duration (table 6-10
  // E38 then E39).
  constexpr unsigned kReportOctets = starcom::ccsds::kSpduFixedOctets;
  constexpr uint8_t kReportPltuSum = static_cast<uint8_t>(
      starcom::ccsds::kPltuAsmSize + starcom::ccsds::kV3HeaderSize +
      kReportOctets + starcom::ccsds::kPltuCrcSize);
  static_assert(kReportPltuSum == kReportPltuBytes, "report PLTU layout drifted");
  constexpr uint8_t kTokenPltuSum = static_cast<uint8_t>(
      kReportPltuSum + 1U);  // + the Type 1 SPDU header octet
  MacWindows w{};
  // 211.0 6.2.4.17: each side's Send_Duration is local. Sized on the hail
  // preset, as before. N = ceil(9 tax / nav), ~90% packing. starcom_adapt/README.md.
  w.stn_send = preset_airtime_ms(hail_preset(), rc::kRadioConfigNavPltuBytes);
  const starcom::ccsds::Tick tax_ms = w.stn_send + (2U * turn_ms);
  w.veh_send = ((9U * tax_ms) + (nav_ms - 1U)) / nav_ms * nav_ms;
  // R-37. Receive_Duration (6.2.4.18) is the timer back-up for a missed
  // token (table 6-10 E48/E50); the token is the primary turnaround
  // (210.0-G-2 4.1.6.5.3). The contact tail is the open and tail idles,
  // one frame still on air at E38, and the PLCW and the token.
  const starcom::ccsds::Tick contact_tail =
      turn_ms + worst_preset_airtime_ms(rc::kRadioConfigNavPltuBytes) +
      worst_preset_airtime_ms(kReportPltuSum) +
      worst_preset_airtime_ms(kTokenPltuSum);
  w.veh_recv = w.stn_send + contact_tail;
  // R-37 hop 12 (bench 2026-11-25). A lost station frame leaves the
  // vehicle without a token. The vehicle waits its Receive_Duration, takes
  // the turn by E48 or E50, then sends one whole contact. The station window
  // holds all of that, so the station repeat follows the vehicle token (E49)
  // and does not leave by E50 while the vehicle sends. One more turn_ms is
  // slack for the 10 ms tick of each end (project choice).
  w.stn_recv = w.veh_recv + turn_ms + w.veh_send + contact_tail;
  // One vehicle data-services contact, including the frames after E38.
  // Only the responder uses it (table 6-10 E85, S60 to S2).
  w.carrier_loss = w.veh_send + contact_tail;
  return w;
}

starcom::ccsds::MacMib flight_mac_mib(starcom::ccsds::Scid local) noexcept {
  starcom::ccsds::MacMib m{};
  const uint8_t hz = rc::kDefaultRocketRadioConfig.nav_rate_hz;
  const starcom::ccsds::Tick nav_ms =
      (hz == 0U) ? 200U : static_cast<starcom::ccsds::Tick>(1000U / hz);
  // Lead-in covers the peer TX to RX turnaround (byte_pump.h
  // kAcquisitionIdleMs). Both ends use the same values, so it holds for the
  // station request and for the vehicle echo and hail.
  m.carrier_only_duration = kCarrierOnlyMs;
  m.acquisition_idle_duration = kAcquisitionIdleMs;
  m.tail_idle_duration = kMacIdleTickMs;
  const starcom::ccsds::Tick turn_ms =
      m.carrier_only_duration + m.acquisition_idle_duration +
      m.tail_idle_duration;
  const MacWindows w = session_windows(nav_ms, turn_ms);
  const bool station = (local == starcom::ccsds::Scid{2});
  if (station) {
    m.send_duration = w.stn_send;
    m.receive_duration = w.stn_recv;
  } else {
    m.send_duration = w.veh_send;
    m.receive_duration = w.veh_recv;
  }
  m.hail_wait_duration = kHailWaitMs;  // byte_pump.h, one value for all presets
  m.hail_lifetime = kHailLifetimeMs;  // project choice, finite duration (W5 / J20)
  m.drop_carrier_duration = kDropCarrierMs;
  m.maximum_failed_token_passes = kMaxFailedTokenPasses;  // Annex C, project value (byte_pump.h)
  m.comm_change_lifetime = kCommChangeLifetime;
  m.carrier_loss_timer_duration = w.carrier_loss;
  m.plcw_repeat_interval = w.veh_send;
  // 211.0-B-6 SET V(R) persistent activity (7.2.3.2.1 b and e; Annex C, DLL-179 and DLL-176). Both values are
  // implementation specific; the book gives none. The vehicle answers a SET V(R) with a PLCW in its next contact
  // (RE2 sets NEED_PLCW), so the Resync_Response comes within one token cycle (the vehicle CARRIER_LOSS_TIMER
  // duration plus its Receive_Duration, the PA6 cycle in pump_post_boot_wait_ms): Resync_Waiting_Period is one
  // cycle. Resync_Lifetime is Maximum_Failed_Token_Passes + 1 cycles, the PA6 window; a peer silent that long has
  // also reached the token-pass limit (project choice).
  const starcom::ccsds::Tick token_cycle = w.carrier_loss + w.veh_recv;
  m.resync_waiting_period = token_cycle;
  m.resync_lifetime =
      (static_cast<starcom::ccsds::Tick>(kMaxFailedTokenPasses) + 1U) * token_cycle;
  m.local_scid = local;
  m.local_pcid = kSoakPcid;
  return m;
}

starcom::ccsds::Result<std::size_t> wrap_mac_p_frame(
    BytePump& p, std::span<std::byte> out,
    std::span<const std::byte> spdu) noexcept {
  starcom::ccsds::V3Fields hdr{};
  hdr.p_frame = true;
  hdr.qos_expedited = true;
  hdr.pcid = kSoakPcid;
  hdr.scid = p.remote_scid;
  hdr.destination = true;
  std::array<std::byte, 5U + starcom::ccsds::kMacSpduWireCap> frame{};
  const auto vn = starcom::ccsds::encodeV3(frame, hdr, spdu);
  if (!vn) {
    return vn;
  }
  return starcom::ccsds::encodePltu(
      out, std::span<const std::byte>(frame.data(), *vn));
}

std::uint8_t catalog_from_pl(starcom::ccsds::MacPlExt const& pl) noexcept {
  return static_cast<std::uint8_t>((pl.mode_select & 0x03U) |
                                   ((pl.scrambler & 0x03U) << 2));
}

starcom::ccsds::MacPlExt pl_from_catalog(std::uint8_t idx) noexcept {
  starcom::ccsds::MacPlExt pl{};
  pl.mode_select = static_cast<std::uint8_t>(idx & 0x03U);
  pl.scrambler = static_cast<std::uint8_t>((idx >> 2) & 0x03U);
  return pl;
}

void load_pending_from_idx(BytePump& p, std::uint8_t idx) noexcept {
  p.pending_catalog_idx = idx;
  p.pending_catalog_valid = true;
  starcom::ccsds::macLoadPendingCommValue(p.mac,
                                          pump_comm_value_for_catalog(idx));
}

// A local COMM_CHANGE (E62, E63, PA2). Half duplex runs through the generated Prox machine, which loads the Comm Value
// Buffer and sets Y itself. False: PA2 refused it and nothing changed (Y and the buffer stay as they were). Outside
// the half-duplex chart the hand-coded rows in the MAC still apply.
bool dispatch_local_comm_change(BytePump& p, std::uint8_t idx,
                                starcom::ccsds::Tick now) noexcept {
  const ProxResult r =
      proxLocalCommChange(p.mac, pump_comm_value_for_catalog(idx));
  if (!r.routed) {
    load_pending_from_idx(p, idx);
    starcom::ccsds::macLocalCommChange(p.mac, now);
    return true;
  }
  if (r.refused) {
    return false;
  }
  p.pending_catalog_idx = idx;
  p.pending_catalog_valid = true;
  return true;
}

// Give a held press to the machine once S56 has ended.
void release_held_comm_change(BytePump& p, starcom::ccsds::Tick now) noexcept {
  p.cc_held = false;
  if (!dispatch_local_comm_change(p, p.cc_held_idx, now)) {
    p.local_comm_change = false;  // PA2 refused it at release: the press ends here
    return;
  }
  // Table 6-11 E65: NoFramesPending in S50 Y=2 queues COMM_CHANGE this contact.
  starcom::ccsds::macOnNoFramesPending(p.mac, now);
}

// R-37 logs. Keep the event if the ring has space, else count it as lost.
void push_event(BytePump& p, PumpEvent const& e) noexcept {
  if (p.ev_len >= kPumpEventCap) {
    ++p.ev_lost;
    return;
  }
  const auto slot = static_cast<std::uint8_t>((p.ev_head + p.ev_len) %
                                              kPumpEventCap);
  p.ev[slot] = e;
  ++p.ev_len;
}

void push_turn(BytePump& p, TurnEvent turn) noexcept {
  PumpEvent e{};
  e.t = p.mac.last_now;
  e.turn = turn;
  e.state = p.mac.state;
  push_event(p, e);
}

// The one clock for p.phy (BytePump::phy_now). It only moves forward.
starcom::ccsds::Tick phy_clock(BytePump& p, starcom::ccsds::Tick now) noexcept {
  if (now > p.phy_now) {
    p.phy_now = now;
  }
  return p.phy_now;
}

// W4. 211.1-B-4 Table 3-3 (§3.2.3.1): half duplex, TRANSMIT on means the receiver is off. At that edge both §3.2
// signals go false at once (CARRIER_ACQUIRED §3.2.3.3.2, SYMBOL_INLOCK_STATUS §3.2.3.4.2). The MAC starts no
// carrier-loss timer for it: that timer runs only while TRANSMIT is off (211.0-B-6 §6.3.1.3.2 d; macSetCarrierAcquired
// checks transmit_on). Called on every pump entry (note_state) and before any evidence is taken.
void follow_transmit(BytePump& p) noexcept {
  const bool off = rc::radio_top::receiver_off_for_transmit(pump_radio_controls(p));
  if (off && !p.rx_off_for_tx) {
    rc::radio_top::tracker_receiver_off(p.phy);
    if (p.mac.symbol_inlock) {
      starcom::ccsds::macSetSymbolInlock(p.mac, false, p.phy_now);
    }
    if (p.mac.carrier_acquired) {
      starcom::ccsds::macSetCarrierAcquired(p.mac, false, p.phy_now);
    }
  }
  p.rx_off_for_tx = off;
}

// 211.1-B-4 §3.2 signals to the MAC (item 3 phase 3.1, rows C2, C3). Each new piece of evidence sets the signal
// true again: Table 6-10 E47 (S62 to S61 on carrier) is checked in macSetCarrierAcquired each time it is set true.
// Carrier comes before symbol lock. now is on the phy clock. W4: while the receiver is off for our own transmit, no
// evidence sets a signal (a sample or frame from before the edge must not carry over); the counts are still kept.
void note_phy_evidence(BytePump& p, rc::radio_top::ModemSample const& s,
                       starcom::ccsds::Tick now) noexcept {
  follow_transmit(p);
  if (p.rx_off_for_tx) {
    rc::radio_top::ModemSample counts{};
    counts.header_count = s.header_count;
    counts.packet_count = s.packet_count;
    rc::radio_top::tracker_note(p.phy, counts, now);
    return;
  }
  rc::radio_top::tracker_note(p.phy, s, now);
  if (rc::radio_top::carrier_evidence(s)) {
    starcom::ccsds::macSetCarrierAcquired(p.mac, true, now);
  }
  if (rc::radio_top::lock_evidence(s)) {
    starcom::ccsds::macSetSymbolInlock(p.mac, true, now);
  }
}

// A decoded frame is a received packet: the modem had carrier and symbol lock to decode it. Stamped on the phy
// clock (the newest caller time), the same clock as the polls and the C4 timeout.
void note_frame_evidence(BytePump& p) noexcept {
  rc::radio_top::ModemSample s{};
  s.packet_ok = true;
  note_phy_evidence(p, s, p.phy_now);
}

// C4: carrier loss is a hold time with no evidence (211.1-B-4 §3.2.3.3.2: false when not in lock). Symbol lock goes
// false first, or with the carrier. The hold value is Tail_Idle_Duration, a project reuse: that parameter is
// send-side idle (211.0-B-6 §6.2.4.5), not a receiver timer. Kept after W4: the TRANSMIT edge (follow_transmit)
// covers only our own transmit; this is the only drop while TRANSMIT stays off (a long receive with no evidence).
void tick_phy_signals(BytePump& p, starcom::ccsds::Tick now_in) noexcept {
  const starcom::ccsds::Tick now = phy_clock(p, now_in);
  const rc::radio_top::Signals before = p.phy.out;
  rc::radio_top::tracker_tick(p.phy, now, p.mac.mib.tail_idle_duration);
  if (before.symbol_inlock && !p.phy.out.symbol_inlock) {
    starcom::ccsds::macSetSymbolInlock(p.mac, false, now);
  }
  if (before.carrier_acquired && !p.phy.out.carrier_acquired) {
    starcom::ccsds::macSetCarrierAcquired(p.mac, false, now);
    p.air_heard = false;
  }
}

// R-37 logs. Record entry to S50 (send) or S60, S61, S62 (receive).
// R-63: also one s50_dwell event on every exit from S50, whatever the cause. A visit that starts and ends inside
// one pump entry is not seen (only the final state is).
void note_state(BytePump& p) noexcept {
  follow_transmit(p);
  const auto st = p.mac.state;
  if (st == starcom::ccsds::MacState::s50) {
    p.s50_y = p.mac.y;  // Y can change inside S50 (E63 sets Y=2)
  }
  if (st == p.ev_state) {
    return;
  }
  if (p.ev_state == starcom::ccsds::MacState::s50 && p.s50_open) {
    PumpEvent e{};
    e.t = p.mac.last_now;
    e.turn = TurnEvent::s50_dwell;
    e.state = st;
    e.dwell_ms = static_cast<std::uint32_t>(p.mac.last_now - p.s50_enter_t);
    e.y = p.s50_y;
    e.sd_ms = static_cast<std::uint32_t>(p.mac.mib.send_duration);
    push_event(p, e);
    p.s50_open = false;
  }
  p.ev_state = st;
  switch (st) {
    case starcom::ccsds::MacState::s50:
      p.s50_enter_t = p.mac.last_now;
      p.s50_open = true;
      push_turn(p, TurnEvent::enter_s50);
      break;
    case starcom::ccsds::MacState::s60:
      push_turn(p, TurnEvent::enter_s60);
      break;
    case starcom::ccsds::MacState::s61:
      push_turn(p, TurnEvent::enter_s61);
      break;
    case starcom::ccsds::MacState::s62:
      push_turn(p, TurnEvent::enter_s62);
      break;
    default:
      break;
  }
}

// Where one SPDU sits in its P-frame, for the drop log.
struct SpduPos {
  std::uint8_t idx = kNoCatalogIdx;  // catalog idx from the frame SET PL
  std::uint8_t pos = 0;              // 1-based
  std::uint8_t n = 0;
  std::uint8_t type = 0;
};

void note_comm_change_drop(BytePump& p, CommChangeDrop why,
                           SpduPos const& at) noexcept {
  p.cc_drop_new = true;
  p.cc_drop_state = p.mac.state;
  p.cc_drop_why = why;
  ++p.cc_drop_n;
  PumpEvent e{};
  e.t = p.mac.last_now;
  e.state = p.mac.state;
  e.why = why;
  e.idx = at.idx;
  e.cmd_pos = at.pos;
  e.cmd_n = at.n;
  e.cmd_type = at.type;
  e.drop_n = p.cc_drop_n;
  push_event(p, e);
}

// What one received SET PL / SET TX / SET RX directive is. 211.0-B-6 §6.3.3.2.1 and §6.3.3.1.3: the same
// directives carry a hail and a COMM_CHANGE, so neither the preset they name nor the frame type tells them apart.
// The state of this end does (Duke, 2026-11-28). The preset is never compared with the hail value: that value is
// the boot default (ruling HC1), and a hop back to the default is an ordinary COMM_CHANGE.
enum class DirectiveRole : std::uint8_t {
  comm_change_response,  // sender, Y=3 (table 6-11 E67): the answer to this end's own COMM_CHANGE
  own_hop,               // sender, Y=1 or 2: this end's own COMM_CHANGE is not sent yet
  hail,                  // receiver in S2 Waiting for Hail, MODE connecting-L: table 6-10 E30
  comm_change,           // receiver in S60 or S61, MODE active: table 6-11 E69
  not_listening,         // S50 to S52: this end holds the send turn
  none,                  // any other state, including a hail sender (MODE connecting-T)
};

DirectiveRole classify_directive(BytePump const& p) noexcept {
  using starcom::ccsds::MacState;
  // Sender side. 211.0 §6.2.3.2: Y is set on the transmit side and reset on the receive side, and Y!=0 is a
  // COMM_CHANGE of this end's own (table 6-11 E62 to E67). Tell the echo from a new request by Y (R-37).
  if (p.mac.y == 3) {
    return DirectiveRole::comm_change_response;
  }
  if (p.local_comm_change) {
    return DirectiveRole::own_hop;
  }
  // §6.2.2.1 b: the Hail activity is conducted while MODE is connecting-T (half duplex S11 to S13, entered by
  // E31 or E84). A hail sender sends the directives; it does not take them as a hail or as E69.
  if (p.mac.mode == starcom::ccsds::MacMode::connecting_t) {
    return DirectiveRole::none;
  }
  switch (p.mac.state) {
    case MacState::s2:  // E30: directives that arrive while Waiting for Hail are the hail
      return DirectiveRole::hail;
    case MacState::s60:
    case MacState::s61:  // E69: directives that arrive in an established session are a COMM_CHANGE
      return DirectiveRole::comm_change;
    case MacState::s50:
    case MacState::s51:
    case MacState::s52:
      return DirectiveRole::not_listening;
    default:  // a frame in S62 ran E47 (S62 to S61) before dispatch
      return DirectiveRole::none;
  }
}

void on_comm_change_spdu(BytePump& p, starcom::ccsds::Tick now,
                         bool have_pl, starcom::ccsds::MacPlExt const* pl,
                         SpduPos const& at) noexcept {
  switch (classify_directive(p)) {
    case DirectiveRole::comm_change_response:
      // Only the echo with the catalog this end asked for confirms the hop (project echo, CONFORMANCE.md
      // "COMM_CHANGE echo").
      if (p.local_comm_change && have_pl && pl != nullptr && p.pending_catalog_valid &&
          catalog_from_pl(*pl) == p.pending_catalog_idx) {
        p.peer_comm_change = true;
      }
      break;
    case DirectiveRole::own_hop:
      // Do not take a peer request now; the peer hop ends at its lifetime.
      note_comm_change_drop(p, CommChangeDrop::own_hop, at);
      break;
    case DirectiveRole::hail:
      starcom::ccsds::macOnHailReceived(p.mac, now);  // E30
      break;
    case DirectiveRole::comm_change:
      // E69: load the Comm Value Buffer, set NEED_PLCW. Any preset, the hail preset too.
      if (have_pl && pl != nullptr) {
        load_pending_from_idx(p, catalog_from_pl(*pl));
      }
      starcom::ccsds::macOnRemoteCommChange(p.mac, now);
      if (p.mac.state == starcom::ccsds::MacState::s51) {
        p.turn_cause = TurnCause::remote_comm_change;
      }
      p.remote_apply_now = p.pending_catalog_valid;
      break;
    case DirectiveRole::not_listening:
      // Table 6-11 E69 starts only in S60 or S61, so the request is lost.
      note_comm_change_drop(p, CommChangeDrop::not_s60_61, at);
      break;
    case DirectiveRole::none:
      break;
  }
}

// The 16-bit directives of a P-frame, in order. 211.0-B-6 3.2.4: each SPDU is
// read by its Format ID (book bit 0) first. Only Type 1 SPDUs (3.2.4.4.2)
// carry directives (B1.1.2). A PLCW (fixed SPDU, 3.2.4.3.1) and the other
// SPDU types are for COP-P or reserved, so they add nothing here.
// kMaxFrameDirectives is a local buffer size: four times a hail frame.
constexpr std::size_t kMaxFrameDirectives = 16;

struct FrameDirectives {
  std::array<std::span<const std::byte>, kMaxFrameDirectives> d{};
  std::size_t n = 0;
};

FrameDirectives frame_directives(std::span<const std::byte> data) noexcept {
  FrameDirectives out{};
  std::size_t pos = 0;
  while (pos < data.size()) {
    const auto s = starcom::ccsds::nextSpdu(data, pos);
    if (!s) {
      break;  // the SPDU runs past the data field; nothing after it is read
    }
    if (s->kind != starcom::ccsds::SpduKind::type1) {
      continue;
    }
    const auto body = s->body;
    for (std::size_t i = 0; i + starcom::ccsds::kSpduObjectOctets <= body.size() &&
                            out.n < out.d.size();
         i += starcom::ccsds::kSpduObjectOctets) {
      out.d[out.n] = body.subspan(i, starcom::ccsds::kSpduObjectOctets);
      ++out.n;
    }
  }
  return out;
}

bool is_mac_directive(std::uint8_t type) noexcept {
  return type == starcom::ccsds::kSetPlExtDirectiveType ||
         type == starcom::ccsds::kSetControlDirectiveType ||
         type == starcom::ccsds::kSetRxDirectiveType ||
         type == starcom::ccsds::kSetTxDirectiveType;
}

// True when the frame carries a SET PL EXTENSIONS, SET CONTROL, SET RX or
// SET TX directive. A PLCW cannot match: it is a fixed SPDU, not Type 1.
bool p_frame_is_mac_spdu(std::span<const std::byte> data) noexcept {
  const auto fd = frame_directives(data);
  for (std::size_t i = 0; i < fd.n; ++i) {
    if (is_mac_directive(starcom::ccsds::spduDirectiveType(fd.d[i]))) {
      return true;
    }
  }
  return false;
}

// The catalog idx of the first SET PL EXTENSIONS directive in the frame.
std::uint8_t frame_catalog_idx(FrameDirectives const& fd) noexcept {
  for (std::size_t i = 0; i < fd.n; ++i) {
    const auto chunk = fd.d[i];
    if (starcom::ccsds::spduDirectiveType(chunk) ==
        starcom::ccsds::kSetPlExtDirectiveType) {
      const auto pl = starcom::ccsds::decodeSetPlExt(chunk);
      if (pl) {
        return catalog_from_pl(*pl);
      }
    }
  }
  return kNoCatalogIdx;
}

void dispatch_set_control(BytePump& p, std::span<const std::byte> chunk,
                          starcom::ccsds::Tick now, bool& consumed) noexcept {
  const auto ctl = starcom::ccsds::decodeSetControl(chunk);
  if (!ctl) {
    return;
  }
  consumed = true;
  if (ctl->pass) {
    // Table 6-10 E47 before E49. Other directives still see S62.
    note_frame_evidence(p);
    const auto before = p.mac.state;
    starcom::ccsds::macOnToken(p.mac, now);
    if (before != p.mac.state &&
        p.mac.state == starcom::ccsds::MacState::s51) {
      p.turn_cause = TurnCause::token;  // E49
      push_turn(p, TurnEvent::e49);
    }
  }
  if (ctl->rnmd) {
    starcom::ccsds::macOnRnmd(p.mac, now);
  }
}

bool dispatch_p_frame_spdu(BytePump& p, std::span<const std::byte> data,
                           starcom::ccsds::Tick now) noexcept {
  bool consumed = false;
  const auto fd = frame_directives(data);
  SpduPos at{};
  at.idx = frame_catalog_idx(fd);
  at.n = static_cast<std::uint8_t>(fd.n);
  for (std::size_t i = 0; i < fd.n; ++i) {
    const auto chunk = fd.d[i];
    const auto type = starcom::ccsds::spduDirectiveType(chunk);
    at.pos = static_cast<std::uint8_t>(i + 1U);
    at.type = type;
    if (type == starcom::ccsds::kSetPlExtDirectiveType) {
      const auto pl = starcom::ccsds::decodeSetPlExt(chunk);
      if (pl) {
        consumed = true;
        on_comm_change_spdu(p, now, true, &*pl, at);
      }
    } else if (type == starcom::ccsds::kSetTxDirectiveType ||
               type == starcom::ccsds::kSetRxDirectiveType) {
      bool is_tx = false;
      if (starcom::ccsds::decodeSetPhy(chunk, &is_tx)) {
        consumed = true;
        on_comm_change_spdu(p, now, false, nullptr, at);
      }
    } else if (type == starcom::ccsds::kSetControlDirectiveType) {
      dispatch_set_control(p, chunk, now, consumed);
    } else {
      /* no action: directive type is not SET PL, SET TX, SET RX, or SET CONTROL */
    }
  }
  return consumed;
}

}  // namespace

void pump_init(BytePump& p, starcom::ccsds::Scid local,
               starcom::ccsds::Scid remote) noexcept {
  p.boot_wait = false;
  p.local_scid = local;
  p.remote_scid = remote;
  p.pending_catalog_valid = false;
  p.remote_apply_now = false;
  p.peer_comm_change = false;
  p.local_comm_change = false;
  p.cc_held = false;
  p.air_heard = false;
  p.last_air_tick = 0;
  p.rx_off_for_tx = false;
  rc::radio_top::tracker_close_contact(p.phy);  // macInit below clears the MAC's copy of both signals
  p.defer_spdu_fifo_empty = false;
  p.spdu_on_air = false;
  p.turn_cause = TurnCause::none;
  p.cc_sent_new = false;
  p.cc_drop_new = false;
  starcom::ccsds::CoppMib mib{};
  mib.transmission_window = 4;
  mib.synch_timeout = pump_synch_timeout_ms();
  mib.resync_local = true;  // 211.0-B-6 7.2.3.2.1 f, Annex C (DLL-175): SE4 starts SET V(R)
  // coppInit clears the endpoint. Keep the link counts since boot (a radio
  // setting change no longer calls pump_init, W6; the counts stay as before).
  const std::uint32_t retransmit_n = p.copp.retransmit_n;
  const std::uint32_t sync_loss_n = p.copp.sync_loss_n;
  const std::uint32_t plcw_tx_n = p.copp.plcw_tx_n;
  starcom::ccsds::coppInit(p.copp, mib, kSoakPcid, local, remote, kSoakPort);  // continues initialize_n
  p.copp.retransmit_n = retransmit_n;
  p.copp.sync_loss_n = sync_loss_n;
  p.copp.plcw_tx_n = plcw_tx_n;
  starcom::ccsds::macInit(p.mac, flight_mac_mib(local),
                          starcom::ccsds::MacDuplex::half, &p.copp);
  // E64-E68 and E69 go through the generated machine (MacSession is the
  // source of truth). macInit clears the hook, so bind every time.
  proxBindMacChart(p.mac);
  // The one Hailing_Channel / Hailing_Data_Rate setting (ruling HC1): the row of the boot default. The MAC session
  // holds it (hail_cv, the S80 revert target); there is no second copy in the pump.
  starcom::ccsds::macLoadHailCommValue(
      p.mac, pump_comm_value_for_catalog(prox::kHailingCatalogIdx));
  p.ev_state = p.mac.state;
  p.s50_open = false;
}

void pump_init_for_this_job(BytePump& p) noexcept {
  // Station local SCID is 2. Vehicle and relay local SCID is 1.
  // job::kRole is the compile-time role from job.h.
  if constexpr (job::kRole == job::DeviceRole::kStation) {
    pump_init(p, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
  } else {
    pump_init(p, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
  }
  // Firmware waits for PHY TxDone before the FIFO-empty event.
  // The host test build clears the FIFO at post.
  if constexpr (!rc::kHostTest) {
    p.defer_spdu_fifo_empty = true;
  }
}

starcom::ccsds::Result<std::size_t> pump_encode_pltu(
    std::span<std::byte> out, std::span<const std::byte> frame) noexcept {
  return starcom::ccsds::encodePltu(out, frame);
}

starcom::ccsds::Result<std::size_t> pump_repeat_pltu(
    std::span<std::byte> out, std::span<const std::byte> octets) noexcept {
  return starcom::ccsds::repeatPltu(out, octets);
}

namespace {

starcom::ccsds::Result<std::size_t> pack_user_packet(
    std::span<std::byte> out, starcom::ccsds::SpacePacketFields const& sp,
    std::span<const std::byte> user) noexcept {
  return starcom::ccsds::encodeSpacePacket(out, sp, user);
}

void copy_user(std::span<std::byte> dst, const uint8_t* src, std::size_t n) noexcept {
  for (std::size_t i = 0; i < n; ++i) {
    dst[i] = std::byte{src[i]};
  }
}

SpaceSeqLane* seq_lane(BytePump& p, starcom::ccsds::Apid apid) noexcept {
  if (apid == kNavApid) {
    return &p.seq_nav;
  }
  if (apid == kCmdApid) {
    return &p.seq_cmd;
  }
  return nullptr;
}

std::uint16_t peek_tx_seq(BytePump& p, starcom::ccsds::Apid apid) noexcept {
  SpaceSeqLane* lane = seq_lane(p, apid);
  if (lane == nullptr) {
    return 0;
  }
  return static_cast<std::uint16_t>(lane->tx & kSpaceSeqMask);
}

void commit_tx_seq(BytePump& p, starcom::ccsds::Apid apid) noexcept {
  SpaceSeqLane* lane = seq_lane(p, apid);
  if (lane == nullptr) {
    return;
  }
  lane->tx = static_cast<std::uint16_t>(
      (static_cast<unsigned>(lane->tx) + 1U) & kSpaceSeqMask);
}

}  // namespace

void pump_note_rx_seq(BytePump& p, starcom::ccsds::Apid apid,
                      std::uint16_t seq_count) noexcept {
  SpaceSeqLane* lane = seq_lane(p, apid);
  if (lane == nullptr) {
    return;
  }
  const std::uint16_t got =
      static_cast<std::uint16_t>(seq_count & kSpaceSeqMask);
  const std::uint16_t gap = static_cast<std::uint16_t>(
      (static_cast<unsigned>(got) - lane->rx_expect) & kSpaceSeqMask);
  if (gap != 0U) {
    lane->rx_lost += gap;
  }
  lane->rx_expect = static_cast<std::uint16_t>(
      (static_cast<unsigned>(got) + 1U) & kSpaceSeqMask);
}

starcom::ccsds::Result<std::size_t> pump_pack_nav_packet(
    BytePump& p, std::span<std::byte> out, const TelemetryState& telem) noexcept {
  uint8_t user[kNavSduUserBytes] = {};
  if (pack_nav_sdu_user(user, sizeof(user), telem) != kNavSduUserBytes) {
    return starcom::ccsds::Result<std::size_t>{
        tl::unexpect, starcom::ccsds::Error::buffer_too_small};
  }
  std::array<std::byte, kNavSduUserBytes> user_b{};
  copy_user(user_b, user, user_b.size());
  starcom::ccsds::SpacePacketFields sp{};
  sp.apid = kNavApid;
  sp.seq_count = peek_tx_seq(p, kNavApid);
  const auto n = pack_user_packet(out, sp, user_b);
  if (n.has_value()) {
    commit_tx_seq(p, kNavApid);
  }
  return n;
}

starcom::ccsds::Result<std::size_t> pump_pack_cmd_packet(
    BytePump& p, std::span<std::byte> out, const CmdSduFields& f) noexcept {
  uint8_t user[kCmdSduUserBytes] = {};
  if (pack_cmd_sdu_user(user, sizeof(user), f) != kCmdSduUserBytes) {
    return starcom::ccsds::Result<std::size_t>{
        tl::unexpect, starcom::ccsds::Error::buffer_too_small};
  }
  std::array<std::byte, kCmdSduUserBytes> user_b{};
  copy_user(user_b, user, user_b.size());
  starcom::ccsds::SpacePacketFields sp{};
  sp.telecommand = true;
  sp.apid = kCmdApid;
  sp.seq_count = peek_tx_seq(p, kCmdApid);
  const auto n = pack_user_packet(out, sp, user_b);
  if (n.has_value()) {
    commit_tx_seq(p, kCmdApid);
  }
  return n;
}

starcom::ccsds::Result<std::size_t> pump_pack_ack_packet(
    BytePump& p, std::span<std::byte> out,
    const ccsds::CommandAckPayload& ack) noexcept {
  uint8_t user[kAckSduUserBytes] = {};
  if (pack_ack_sdu_user(user, sizeof(user), ack) != kAckSduUserBytes) {
    return starcom::ccsds::Result<std::size_t>{
        tl::unexpect, starcom::ccsds::Error::buffer_too_small};
  }
  std::array<std::byte, kAckSduUserBytes> user_b{};
  copy_user(user_b, user, user_b.size());
  starcom::ccsds::SpacePacketFields sp{};
  sp.apid = kCmdApid;
  sp.seq_count = peek_tx_seq(p, kCmdApid);
  const auto n = pack_user_packet(out, sp, user_b);
  if (n.has_value()) {
    commit_tx_seq(p, kCmdApid);
  }
  return n;
}

starcom::ccsds::Result<std::size_t> pump_encode_nav(
    BytePump& p, std::span<std::byte> out,
    const TelemetryState& telem) noexcept {
  std::array<std::byte, 6U + kNavSduUserBytes> packet{};
  const auto pn = pump_pack_nav_packet(p, packet, telem);
  if (!pn) {
    return pn;
  }

  starcom::ccsds::V3Fields v3{};
  v3.scid = p.local_scid;
  std::array<std::byte, 5U + 6U + kNavSduUserBytes> frame{};
  const auto fn = starcom::ccsds::encodeV3(
      frame, v3, std::span<const std::byte>(packet.data(), *pn));
  if (!fn) {
    return fn;
  }
  return starcom::ccsds::encodePltu(
      out, std::span<const std::byte>(frame.data(), *fn));
}

starcom::ccsds::Result<std::size_t> pump_submit_sdu(
    BytePump& p, std::span<const std::byte> packet, bool expedited) noexcept {
  return starcom::ccsds::coppSubmitSdu(p.copp, packet, expedited);
}

void pump_receive_bytes(BytePump& p, std::span<const std::byte> octets) noexcept {
  starcom::ccsds::coppReceiveBytes(p.copp, octets);
}

namespace {

// This side sent a COMM_CHANGE and waits for the response (211.0 table 6-11
// E67: Y=3 in S62, or S61 after E47).
bool hop_wait(BytePump const& p) noexcept {
  return p.local_comm_change && p.mac.y == 3 &&
         (p.mac.state == starcom::ccsds::MacState::s61 ||
          p.mac.state == starcom::ccsds::MacState::s62);
}

void handle_air_frame(BytePump& p, std::span<const std::byte> octets) noexcept {
  const auto pltu = starcom::ccsds::decodePltu(octets);
  if (!pltu) {
    starcom::ccsds::coppReceiveBytes(p.copp, octets);
    return;
  }
  const auto v3 = starcom::ccsds::decodeV3(pltu->frame);
  if (!v3) {
    starcom::ccsds::coppReceiveBytes(p.copp, octets);
    return;
  }
  const auto now = p.mac.last_now;
  p.air_heard = true;
  p.last_air_tick = now;
  // R-37 adapter gate (CONFORMANCE.md "COMM_CHANGE echo"). The SX1276 has
  // one modem setting for TX and RX, so the caller cannot listen on the new
  // settings before E63/E64 as 211.0 table 6-11 expects. A frame on the old
  // settings then proves nothing. While this side waits for the response,
  // only the peer echo may run E68 (211.0 6.2.4.8). Any other frame (nav,
  // PLCW, token, hail) does not.
  const bool waiting = hop_wait(p);
  if (v3->fields.p_frame && !v3->data.empty()) {
    // 211.0 table 6-10 E30: hail is SET TX/RX/PL chunks, not a whole-P-frame type.
    const bool s2_hail = (p.mac.state == starcom::ccsds::MacState::s2);
    if (s2_hail || p_frame_is_mac_spdu(v3->data)) {
      // R-37: a received frame means carrier (RxDone, row C2/C3). 211.0 table 6-10 E47 (S62 to
      // S61) runs before the SPDUs, so a COMM_CHANGE request meets E69 in
      // S61 (table 6-11), the same as the token path (E47 before E49).
      note_frame_evidence(p);
      if (dispatch_p_frame_spdu(p, v3->data, now)) {
        // Reconnect hail (E30 S51) must not run macOnValidFrame (that reset
        // token_fail and kept active). 211.0-B-6 2.1.4.3: a Transfer Frame
        // carries user or protocol data (directives, reports), so a
        // directive-only P-frame is a valid frame. In S36 it is the
        // Hail_Response (6.2.4.12): table 6-10 E37, S36 to S60. E47 (S62 to
        // S61) ran above; S61 E46/E68 run here.
        const auto st = p.mac.state;
        const bool session_rx = (st == starcom::ccsds::MacState::s60 ||
                                 st == starcom::ccsds::MacState::s61) &&
                                (!waiting || p.peer_comm_change);
        if (session_rx || st == starcom::ccsds::MacState::s36) {
          starcom::ccsds::macOnValidFrame(p.mac, now);
        }
        return;
      }
    }
  }
  if (!waiting) {
    starcom::ccsds::macOnValidFrame(p.mac, now);
  }
  note_frame_evidence(p);
  starcom::ccsds::coppReceiveBytes(p.copp, octets);
}

}  // namespace

void pump_handle_air(BytePump& p, std::span<const std::byte> octets) noexcept {
  handle_air_frame(p, octets);
  note_state(p);
}

void pump_note_modem_sample(BytePump& p, rc::radio_top::ModemSample const& s,
                            starcom::ccsds::Tick now) noexcept {
  note_phy_evidence(p, s, phy_clock(p, now));
  note_state(p);
}

void pump_cancel_comm_change(BytePump& p) noexcept {
  p.local_comm_change = false;
  p.cc_held = false;
  p.peer_comm_change = false;
  p.remote_apply_now = false;
  p.pending_catalog_valid = false;
  // Project choice: 211.0 4.2.2.5.4 aborts the activity but does not say
  // which settings the caller keeps. Keep the session hail value (the Hailing setting, ruling HC1).
  starcom::ccsds::macLoadHailCommValue(
      p.mac, pump_comm_value_for_catalog(pump_hail_catalog_idx(p)));
}

starcom::ccsds::Result<std::size_t> pump_take_sdu(
    BytePump& p, std::span<std::byte> out) noexcept {
  return starcom::ccsds::coppTakeSdu(p.copp, out);
}

// Table 6-10 timer events of one MAC tick, for turn_cause and the R-37 log.
static void note_tick_turn(BytePump& p, starcom::ccsds::MacState before,
                           starcom::ccsds::MacNotify notify_before) noexcept {
  using starcom::ccsds::MacState;
  const auto st = p.mac.state;
  if (st == MacState::s51 && before == MacState::s60) {
    p.turn_cause = TurnCause::timer_e48;
    push_turn(p, TurnEvent::e48);
  } else if (st == MacState::s51 &&
             (before == MacState::s61 || before == MacState::s62)) {
    p.turn_cause = TurnCause::timer_e50;
    push_turn(p, TurnEvent::e50);
  } else if (st == before && p.mac.notify != notify_before) {
    // E44 and E45 reload Receive_Duration and keep the state.
    if (st == MacState::s60 &&
        p.mac.notify == starcom::ccsds::MacNotify::sender_overran) {
      push_turn(p, TurnEvent::e44);
    } else if (st == MacState::s61 &&
               p.mac.notify ==
                   starcom::ccsds::MacNotify::no_data_this_contact) {
      push_turn(p, TurnEvent::e45);
    } else {
      /* no action: another notify, not a turn event */
    }
  } else {
    /* no action: no timer turn event this tick */
  }
  note_state(p);
}

void pump_tick(BytePump& p, starcom::ccsds::Tick now) noexcept {
  // Ruling PA6: the post-boot wait is over, so the caller hails (Table 6-10 E31).
  if (p.boot_wait && (now - p.boot_wait_start) >= p.boot_wait_ms) {
    pump_start_session(p, true, now);
  }
  // 211.0 6.5.2: CARRIER_ACQUIRED follows the PHY (211.1-B-4 §3.2, rows C2 to C4).
  tick_phy_signals(p, now);
  const auto before = p.mac.state;
  const auto notify_before = p.mac.notify;
  starcom::ccsds::macTick(p.mac, now);
  note_tick_turn(p, before, notify_before);
  // The SET V(R) activity failed (Resync_Lifetime ran out, Annex D #1). FOP-P has no S2 exit on failure (7.2.3.3:
  // SE2 or SE7 only), so the controller, this adapter, issues the Reset Request (SE7). FOP-P re-initializes and
  // returns to S1; a later invalid PLCW starts SE3 and SE4 again.
  if (p.mac.resync_abort) {
    // SE7 is a FOP-P event: Initialize only (7.2.3.1.1), which empties the Sent and Seq queues.
    // The local FARM-P, V(R) included, is not changed.
    starcom::ccsds::coppInitialize(p.copp);
    p.mac.resync_abort = false;
  }
  // 211.0 table 6-10 E39: NEED_PLCW clear and an empty queue => token.
  if (p.mac.mode == starcom::ccsds::MacMode::active && p.mac.persistence &&
      !p.mac.mac_frame_pending) {
    starcom::ccsds::macOnNoFramesPending(p.mac, now);
  }
  if (p.cc_held && p.mac.state != starcom::ccsds::MacState::s56) {
    release_held_comm_change(p, now);
  }
  note_state(p);
}

// Ruling PA6 (Duke, 2026-11-28, option b): the Post-boot wait. A station (caller) that reboots with no PHY change
// finds the vehicle (responder) still in its data-services session; the vehicle reads each new hail in S60/S61 as a
// COMM_CHANGE (Table 6-11 E69) and drops it in S50-S52, so no new session starts. Kept off the air for longer than
// the responder takes to give up on it, the caller's first hail meets a responder in S2 (Table 6-10 E30), and a new
// session starts at both ends (7.3.1 RE0). The responder gives up after Maximum_Failed_Token_Passes failed token
// cycles (Annex C: S50-S56-S58-S62-E50-S51-S52-S50; then PA4 to S2) or a carrier loss in S60 (E85 to S2),
// whichever comes first. One failed cycle is its Send_Duration, the contact tail and its Receive_Duration, which
// is its CARRIER_LOSS_TIMER duration (Send_Duration and the contact tail, session_windows) plus its Receive_Duration.
// One cycle more than the limit is the margin: the cycle in progress when the caller went off the air may end
// without a counted miss. Like Reconnect_Wait_Duration (Annex C), a value the project sets.
starcom::ccsds::Tick pump_post_boot_wait_ms() noexcept {
  const starcom::ccsds::MacMib v = flight_mac_mib(starcom::ccsds::Scid{1});
  const starcom::ccsds::Tick cycle =
      v.carrier_loss_timer_duration + v.receive_duration;
  return (static_cast<starcom::ccsds::Tick>(v.maximum_failed_token_passes) + 1U) *
         cycle;
}

// 211.0-B-6 Synch_Timeout (7.2.2 i, Annex C, DLL-182): after an invalid PLCW (SE3) FOP-P waits this long for a
// valid one, then SE4 notifies the controller (Annex D #8) and, with Resync_Local true, starts the SET V(R)
// activity (7.2.3.2), which sets the far V(R) to this end's NN(R). The book gives no value. The vehicle sends a
// PLCW at least once per token cycle (PLCW_Repeat_Interval is its Send_Duration, flight_mac_mib), so in a
// synchronized session the next valid PLCW comes within one cycle (the PA6 cycle above). One more cycle rides out
// one lost contact (project choice, same margin as the PA6 wait). After a one-end reboot every PLCW is invalid, so
// SE4 comes after this time. The timer starts only at an invalid PLCW (SE3): with no PLCW at all (a dead link) it
// does not run, and the carrier-loss path (E85, the token-pass limit) handles the loss.
starcom::ccsds::Tick pump_synch_timeout_ms() noexcept {
  const starcom::ccsds::MacMib v = flight_mac_mib(starcom::ccsds::Scid{1});
  const starcom::ccsds::Tick cycle =
      v.carrier_loss_timer_duration + v.receive_duration;
  return 2U * cycle;
}

void pump_power_on_session(BytePump& p, bool caller,
                           starcom::ccsds::Tick now) noexcept {
  if (!caller) {
    pump_start_session(p, false, now);
    return;
  }
  // MODE inactive always runs enterS1 (macSetMode), which is the COP-P session startup: RE0, then Initialize.
  starcom::ccsds::macSetMode(p.mac, starcom::ccsds::MacMode::inactive, now);
  p.boot_wait = true;
  p.boot_wait_start = now;
  p.boot_wait_ms = pump_post_boot_wait_ms();
  note_state(p);
}

// W6 (G1): a radio settings change keeps the session. Three paths reach it:
// - a COMM_CHANGE hop: 211.0-B-6 Table 6-11 (Half Duplex Communication Change, E62 to E69). The change runs
//   inside the session and no row of that table resets COP-P or the MAC. Project deviation: the responder's E69
//   also sets Y=2, so it echoes the COMM_CHANGE, and on the caller only that echo runs E68 (CONFORMANCE,
//   "COMM_CHANGE echo"; W7).
// - the E83 retune to the hail preset and a COMM_CHANGE revert: the reconnect. Table 6-2 S80 ("The FARM-P and
//   FOP-P variables of the caller and responder are not reset") and the E83 and E85 actions "Utilize (do not
//   reset)". §1.5.1.2 defines reconnect.
// Not touched here: the MAC state, its MIB, COP-P. flight_mac_mib() reads the boot default
// (kDefaultRocketRadioConfig), not the runtime settings, so the old re-init (pump_init and pump_start_session)
// set the same MIB again. A one-end reboot is recovered by FOP-P SE3, SE4 and SET V(R) (pump_synch_timeout_ms).
void pump_on_phy_applied(BytePump& p) noexcept {
  // The hop flags of this adapter end, as at pump_init. The MAC's own Y and Comm Value Buffer stay with the MAC.
  pump_cancel_comm_change(p);
  // Per-contact receive counts (ITEM3_P33_SCOPE): what the old settings heard.
  rc::radio_top::tracker_roll_contact(p.phy);
}

void pump_start_session(BytePump& p, bool caller,
                        starcom::ccsds::Tick now) noexcept {
  p.boot_wait = false;
  // A new session ends any hop in flight (R-37).
  p.local_comm_change = false;
  p.cc_held = false;
  p.peer_comm_change = false;
  p.remote_apply_now = false;
  // MODE inactive always runs enterS1 (macSetMode), even when the MAC is already in S1. enterS1 is the COP-P
  // session startup (RE0, then Initialize, once), so there is no separate coppReset.
  starcom::ccsds::macSetMode(p.mac, starcom::ccsds::MacMode::inactive, now);
  starcom::ccsds::macSetMode(
      p.mac,
      caller ? starcom::ccsds::MacMode::connecting_t
             : starcom::ccsds::MacMode::connecting_l,
      now);
  note_state(p);
}

static bool pump_copp_blocked(BytePump& p,
                              starcom::ccsds::MacPhy const& phy,
                              starcom::ccsds::MacFifoSource src) noexcept {
  if (p.mac.mode == starcom::ccsds::MacMode::connecting_l ||
      p.mac.mode == starcom::ccsds::MacMode::connecting_t) {
    return true;
  }
  if (p.mac.mode == starcom::ccsds::MacMode::active && !phy.transmit) {
    return true;
  }
  // Table 6-10 E38 stops user data. An owed PLCW or queued SPDU still leaves.
  if (src == starcom::ccsds::MacFifoSource::plcw ||
      src == starcom::ccsds::MacFifoSource::spdu) {
    return false;
  }
  const bool active = p.mac.mode == starcom::ccsds::MacMode::active;
  if (active && (p.mac.persistence ||
                 src == starcom::ccsds::MacFifoSource::none ||
                 src == starcom::ccsds::MacFifoSource::idle ||
                 src == starcom::ccsds::MacFifoSource::carrier_only)) {
    if (p.mac.persistence && !p.mac.mac_frame_pending) {
      starcom::ccsds::macOnNoFramesPending(p.mac, p.mac.last_now);
    }
    return true;
  }
  return false;
}

static starcom::ccsds::Result<std::size_t> air_to_send(
    BytePump& p, std::span<std::byte> out) noexcept {
  // last_send_kind describes the frame this call assigns. A MAC SPDU is not a COP-P
  // frame, so clear it here; coppBytesToSend sets it when FOP-P assigns a COP-P frame.
  p.copp.fop.last_send_kind = starcom::ccsds::FopPSend::none;
  // SDU Pending (table 6-14 note 3): a U-frame is available to send. That includes FOP-P resend demand, the test SE1
  // uses for Progressive Retransmission (NN(R) < V(S), which also covers VV(S) < V(S)): an unacked frame is a frame
  // to send, so it is not idle and pump_copp_blocked does not stop it.
  const bool seq_busy =
      p.copp.seq_n != 0 ||
      starcom::ccsds::seqLt(p.copp.fop.nn_r, p.copp.fop.v_s);
  const bool sdu_pending = p.copp.exp_full || seq_busy;
  starcom::ccsds::macSetSduPending(p.mac, sdu_pending);
  const auto phy = starcom::ccsds::macPhy(p.mac);
  const auto src = starcom::ccsds::macFifoSource(p.mac);
  if (src == starcom::ccsds::MacFifoSource::spdu) {
    if (p.spdu_on_air) {
      return std::size_t{0};
    }
    std::array<std::byte, starcom::ccsds::kMacSpduWireCap> spdu{};
    const auto n = starcom::ccsds::macCopySpdu(p.mac, spdu);
    if (!n || *n == 0) {
      return std::size_t{0};
    }
    // 4.1.3.3 note 3: a MAC-queue frame is another frame sent, so U-frame_last_sent goes true.
    p.copp.sys.u_frame_last_sent = true;
    const auto pltu = wrap_mac_p_frame(
        p, out, std::span<const std::byte>(spdu.data(), *n));
    if (pltu && *pltu > 0) {
      // Table 6-11 E65/E66: Y=2 means this P-frame is the COMM_CHANGE.
      if (p.mac.y == 2) {
        p.cc_sent_new = true;
        p.cc_sent_state = p.mac.state;
        p.cc_sent_turn = p.turn_cause;
        p.cc_sent_n = p.mac.comm_change_sends;
      }
      p.spdu_on_air = true;
      if (!p.defer_spdu_fifo_empty) {
        p.spdu_on_air = false;
        starcom::ccsds::macOnFifoEmpty(p.mac, p.mac.last_now);
      }
    }
    return pltu;
  }
  // 211.0 6.5.1 / table 6-14: COP-P only in an active send contact.
  if (pump_copp_blocked(p, phy, src)) {
    return std::size_t{0};
  }
  // 4.1.3.3: the MAC (macFifoSource) is the single selector; COP-P builds the unit it is asked for. NEED_PLCW is
  // one variable, p.copp.sys.need_plcw, which coppBytesToSend clears when it sends the PLCW. Table 6-14 applies
  // only with TRANSMIT and MODULATION on, so none, carrier_only and idle make no COP-P call.
  if (src == starcom::ccsds::MacFifoSource::plcw) {
    const std::uint32_t plcw_before = starcom::ccsds::coppPlcwTxCount(p.copp);
    const auto n = starcom::ccsds::coppBytesToSend(p.copp, out, starcom::ccsds::CoppOutput::plcw);
    if (starcom::ccsds::coppPlcwTxCount(p.copp) != plcw_before) {
      push_turn(p, TurnEvent::plcw_tx);  // R-63 bench log: one event per PLCW selected
    }
    // 6.3.1.4.3: reload the PLCW TIMER at selection, not up to one tick later.
    starcom::ccsds::macApplyPlcwTimerReload(p.mac);
    return n;
  }
  if (src == starcom::ccsds::MacFifoSource::sdu) {
    return starcom::ccsds::coppBytesToSend(p.copp, out, starcom::ccsds::CoppOutput::u_frame);
  }
  return std::size_t{0};
}

starcom::ccsds::Result<std::size_t> pump_air_to_send(
    BytePump& p, std::span<std::byte> out) noexcept {
  if (p.boot_wait) {
    return std::size_t{0};  // ruling PA6: off the air until the post-boot wait ends
  }
  const auto n = air_to_send(p, out);
  note_state(p);
  return n;
}

void pump_spdu_air_complete(BytePump& p,
                            starcom::ccsds::Tick now) noexcept {
  if (!p.spdu_on_air) {
    return;
  }
  p.spdu_on_air = false;
  starcom::ccsds::macOnFifoEmpty(p.mac, now);
  note_state(p);
}

starcom::ccsds::MacPhy pump_mac_phy(BytePump const& p) noexcept {
  return starcom::ccsds::macPhy(p.mac);
}

// 211.1-B-4 §3.2: the MAC's four control variables for the radio top edge (item 3 phase 3.1). The radio_top enums
// use the MAC's values.
static_assert(static_cast<int>(rc::radio_top::Mode::active) == static_cast<int>(starcom::ccsds::MacMode::active));
static_assert(static_cast<int>(rc::radio_top::Mode::connecting_t) ==
              static_cast<int>(starcom::ccsds::MacMode::connecting_t));
static_assert(static_cast<int>(rc::radio_top::Duplex::simplex_receive) ==
              static_cast<int>(starcom::ccsds::MacDuplex::simplex_receive));
static_assert(static_cast<int>(rc::radio_top::Duplex::half) == static_cast<int>(starcom::ccsds::MacDuplex::half));

rc::radio_top::Controls pump_radio_controls(BytePump const& p) noexcept {
  const starcom::ccsds::MacPhy phy = starcom::ccsds::macPhy(p.mac);
  rc::radio_top::Controls c{};
  c.mode = static_cast<rc::radio_top::Mode>(p.mac.mode);
  c.duplex = static_cast<rc::radio_top::Duplex>(p.mac.duplex);
  c.transmit = phy.transmit;
  c.modulation = phy.modulation;
  return c;
}

starcom::ccsds::MacFifoSource pump_fifo_source(BytePump const& p) noexcept {
  return starcom::ccsds::macFifoSource(p.mac);
}

starcom::ccsds::MacNotify pump_poll_mac_notify(BytePump& p) noexcept {
  return starcom::ccsds::macPollNotify(p.mac);
}

starcom::ccsds::MacCommValue pump_comm_value_for_catalog(
    std::uint8_t idx) noexcept {
  starcom::ccsds::MacCommValue cv{};
  cv.tx.encoding = starcom::ccsds::kPhyEncodingBypass;
  cv.rx.encoding = starcom::ccsds::kPhyEncodingBypass;
  cv.pl_tx = pl_from_catalog(idx);
  cv.pl_rx = pl_from_catalog(idx);
  cv.has_pl_tx = true;
  cv.has_pl_rx = true;
  return cv;
}

bool pump_catalog_fits(std::uint8_t idx) noexcept {
  if (idx >= rc::kRadioConfigTableSize) {
    return false;
  }
  const auto& e = rc::kRadioConfigTable[idx];
  return rc::radio_config_nav_fits_hz(e.bw_khz, e.nav_rate_hz, e.sf,
                                      rc::kRadioConfigNavPltuBytes);
}

bool pump_begin_comm_change(BytePump& p, std::uint8_t idx,
                            starcom::ccsds::Tick now) noexcept {
  if (!pump_catalog_fits(idx)) {
    return false;
  }
  if (p.cc_held) {
    return false;  // PA2: a change is already waiting for S56 to end
  }
  // R-37: E39 already queued the token in S56. E42 needs Y=0 to leave S56
  // (211.0 table 6-10), so E62 (Y=1) here would hold this side in S56: the
  // book has no row that takes Y=1 out of S56. Hold the press and give it to
  // the machine when S56 ends (pump_tick). Only Y=0 is held: in S56 with Y=2 (reached by
  // E65) the machine refuses with PA2, same as in S50 (ruling PA3, Duke 2026-11-28).
  if (p.mac.duplex == starcom::ccsds::MacDuplex::half &&
      p.mac.state == starcom::ccsds::MacState::s56 && p.mac.y == 0) {
    p.cc_held = true;
    p.cc_held_idx = idx;
    p.local_comm_change = true;
    p.remote_apply_now = false;
    p.peer_comm_change = false;
    return true;
  }
  if (!dispatch_local_comm_change(p, idx, now)) {
    return false;
  }
  p.local_comm_change = true;
  p.remote_apply_now = false;
  p.peer_comm_change = false;
  // Table 6-11 E65: NoFramesPending in S50 Y=2 queues COMM_CHANGE this contact.
  starcom::ccsds::macOnNoFramesPending(p.mac, now);
  note_state(p);
  return true;
}

std::uint8_t pump_catalog_from_pl(
    starcom::ccsds::MacPlExt const& pl) noexcept {
  return catalog_from_pl(pl);
}

std::uint8_t pump_hail_catalog_idx(BytePump const& p) noexcept {
  return p.mac.hail_cv.has_pl_tx ? catalog_from_pl(p.mac.hail_cv.pl_tx)
                                 : kNoCatalogIdx;
}

bool pump_take_event(BytePump& p, PumpEvent& out) noexcept {
  if (p.ev_len == 0U) {
    return false;
  }
  out = p.ev[p.ev_head];
  p.ev_head = static_cast<std::uint8_t>((p.ev_head + 1U) % kPumpEventCap);
  --p.ev_len;
  return true;
}

}  // namespace rc::starcom_adapt
