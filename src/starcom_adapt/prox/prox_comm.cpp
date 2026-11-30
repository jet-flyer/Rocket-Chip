// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project

#include "prox_comm.h"

namespace rc::starcom_adapt {

namespace {

using starcom::ccsds::MacState;

struct Pair {
  MacState state;
  ProxLeaf leaf;
};

// Index = ProxLeaf.
constexpr Pair kPairs[PROX_LEAF_COUNT] = {
    {MacState::s1, PROX_LEAF_S1},   {MacState::s2, PROX_LEAF_S2},   {MacState::s11, PROX_LEAF_S11},
    {MacState::s12, PROX_LEAF_S12}, {MacState::s13, PROX_LEAF_S13}, {MacState::s14, PROX_LEAF_S14},
    {MacState::s36, PROX_LEAF_S36}, {MacState::s50, PROX_LEAF_S50}, {MacState::s51, PROX_LEAF_S51},
    {MacState::s52, PROX_LEAF_S52}, {MacState::s54, PROX_LEAF_S54}, {MacState::s55, PROX_LEAF_S55},
    {MacState::s56, PROX_LEAF_S56}, {MacState::s58, PROX_LEAF_S58}, {MacState::s60, PROX_LEAF_S60},
    {MacState::s61, PROX_LEAF_S61}, {MacState::s62, PROX_LEAF_S62}, {MacState::s80, PROX_LEAF_S80},
};

}  // namespace

bool proxLeafFromState(MacState s, ProxLeaf& out) noexcept {
  for (const Pair& p : kPairs) {
    if (p.state == s) {
      out = p.leaf;
      return true;
    }
  }
  return false;
}

MacState proxStateFromLeaf(ProxLeaf leaf) noexcept {
  return kPairs[static_cast<unsigned>(leaf)].state;
}

ProxResult proxDispatch(starcom::ccsds::MacSession& m, ProxEvent ev,
                        starcom::ccsds::MacCommValue const* request) noexcept {
  ProxResult r{};
  ProxLeaf from{};
  if (m.duplex != starcom::ccsds::MacDuplex::half || !proxLeafFromState(m.state, from)) {
    return r;
  }
  ProxRunResult out{};
  const ProxLeaf after = prox_run(from, ev, &m, request, &out);
  r.routed = true;
  r.refused = out.refused;
  r.state_changed = after != from;
  r.state_after = proxStateFromLeaf(after);
  r.effect_n = out.effect_n;
  for (std::uint8_t i = 0; i < out.effect_n; ++i) {
    r.effects[i] = out.effects[i];
  }
  r.hook_n = out.hook_n;
  for (std::uint8_t i = 0; i < out.hook_n; ++i) {
    r.hooks[i] = out.hooks[i];
  }
  // handled at the core seam: a row fired, not merely that this state is a leaf.
  r.taken = r.state_changed || r.refused || r.hook_n > 0 || r.effect_n > 0;
  return r;
}

ProxResult proxLocalCommChange(starcom::ccsds::MacSession& m,
                               starcom::ccsds::MacCommValue const& cv) noexcept {
  return proxDispatch(m, PROX_EV_LOCAL_COMM_CHANGE, &cv);
}

namespace {

starcom::ccsds::MacChartOutcome macChartDispatch(starcom::ccsds::MacSession& m,
                                                 starcom::ccsds::MacChartEvent ev) {
  ProxEvent pe{};
  switch (ev) {
    case starcom::ccsds::MacChartEvent::receive_comm_change:
      pe = PROX_EV_RECEIVE_COMM_CHANGE;
      break;
    case starcom::ccsds::MacChartEvent::no_frames_pending:
      pe = PROX_EV_NO_FRAMES_PENDING;
      break;
    case starcom::ccsds::MacChartEvent::wt_timeout_tail_idle:
      pe = PROX_EV_WT_TIMEOUT_TAIL_IDLE;
      break;
    case starcom::ccsds::MacChartEvent::valid_frame:
      pe = PROX_EV_VALID_FRAME;
      break;
    case starcom::ccsds::MacChartEvent::wt_timeout_acquisition_idle:
      pe = PROX_EV_WT_TIMEOUT_ACQUISITION_IDLE;
      break;
    case starcom::ccsds::MacChartEvent::carrier_lock_true:
      pe = PROX_EV_CARRIER_LOCK_TRUE;
      break;
    default:
      return {};
  }
  // E69: the adapter already loaded the CVB (on_comm_change_spdu) before
  // macOnRemoteCommChange, so the request pointer is not needed here.
  const ProxResult r = proxDispatch(m, pe, nullptr);
  starcom::ccsds::MacChartOutcome o{};
  o.handled = r.taken;
  o.state_changed = r.state_changed;
  o.state_after = r.state_after;
  return o;
}

}  // namespace

void proxBindMacChart(starcom::ccsds::MacSession& m) noexcept {
  starcom::ccsds::macSetChartDispatch(m, &macChartDispatch);
}

}  // namespace rc::starcom_adapt
