// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project

#include "prox_comm.h"

#include <cstring>

namespace rc::starcom_adapt {

namespace {

using starcom::ccsds::MacChartEffects;
using starcom::ccsds::MacState;

struct EffectBit {
  const char* name;
  std::uint32_t bit;
};

constexpr EffectBit kEffectBits[] = {
    {"E65_CVB_set_COMM_CHANGE_directives", MacChartEffects::kQueueCommChange},
    {"E39_MAC_QUEUE_set_token_via_SET_CONTROL_PARAMETERS", MacChartEffects::kQueueToken},
    {"E53_MAC_QUEUE_set_RNMD", MacChartEffects::kQueueRnmd},
    {"E55_MAC_QUEUE_set_RNMD", MacChartEffects::kQueueRnmd},
    {"E31_CVB_set_HAIL_directives", MacChartEffects::kQueueHail},
    {"E36_CVB_set_HAIL_directives", MacChartEffects::kQueueHail},
    {"E84_CVB_set_HAIL_directives",
     MacChartEffects::kQueueHail | MacChartEffects::kStartHailLife},
    {"E41_WT_set_Send_Duration", MacChartEffects::kLoadWtSendDuration},
    {"E34_WT_set_Tail_Idle_Duration", MacChartEffects::kLoadWtTailIdle},
    {"E42_WT_set_Tail_Idle_Duration", MacChartEffects::kLoadWtTailIdle},
    {"E56_WT_set_Tail_Idle_Duration", MacChartEffects::kLoadWtTailIdle},
    {"E66_WT_set_Tail_Idle_Duration", MacChartEffects::kLoadWtTailIdle},
    {"E37_WT_set_Receive_Duration", MacChartEffects::kLoadWtReceiveDuration},
    {"E43_WT_set_Receive_Duration", MacChartEffects::kLoadWtReceiveDuration},
    {"E44_WT_set_Receive_Duration", MacChartEffects::kLoadWtReceiveDuration},
    {"E45_WT_set_Receive_Duration", MacChartEffects::kLoadWtReceiveDuration},
    {"E67_WT_set_Receive_Duration", MacChartEffects::kLoadWtReceiveDuration},
    {"E30_WT_set_Carrier_Only_Duration", MacChartEffects::kLoadWtCarrierOnly},
    {"E31_WT_set_Carrier_Only_Duration", MacChartEffects::kLoadWtCarrierOnly},
    {"E36_WT_set_Carrier_Only_Duration", MacChartEffects::kLoadWtCarrierOnly},
    {"E48_WT_set_Carrier_Only_Duration", MacChartEffects::kLoadWtCarrierOnly},
    {"E49_WT_set_Carrier_Only_Duration", MacChartEffects::kLoadWtCarrierOnly},
    {"E50_WT_set_Carrier_Only_Duration", MacChartEffects::kLoadWtCarrierOnly},
    {"E59_WT_set_Carrier_Only_Duration", MacChartEffects::kLoadWtCarrierOnly},
    {"E60_WT_set_Carrier_Only_Duration", MacChartEffects::kLoadWtCarrierOnly},
    {"E84_WT_set_Carrier_Only_Duration", MacChartEffects::kLoadWtCarrierOnly},
    {"E83_WT_set_Reconnect_Wait_Duration", MacChartEffects::kLoadWtReconnectWait},
    {"PA1_S80_WT_set_Reconnect_Wait_Duration", MacChartEffects::kLoadWtReconnectWait},
    {"E43_SWITCH_TRANSMIT_TO_RECEIVE", MacChartEffects::kSwitchTxToRx},
    {"E67_SWITCH_TRANSMIT_TO_RECEIVE", MacChartEffects::kSwitchTxToRx},
    {"E48_SWITCH_RECEIVE_TO_TRANSMIT", MacChartEffects::kSwitchRxToTx},
    {"E49_SWITCH_RECEIVE_TO_TRANSMIT", MacChartEffects::kSwitchRxToTx},
    {"E50_SWITCH_RECEIVE_TO_TRANSMIT", MacChartEffects::kSwitchRxToTx},
    {"E63_SET_RECEIVER_PARAMETERS_FROM_CVB", MacChartEffects::kApplyCvbRx},
    {"E64_SET_RECEIVER_PARAMETERS_FROM_CVB", MacChartEffects::kApplyCvbRx},
    {"E68_SET_TRANSMITTER_PARAMETERS_FROM_CVB", MacChartEffects::kApplyCvbTx},
    {"E69_SET_TRANSMITTER_AND_RECEIVER_PARAMETERS_FROM_CVB", MacChartEffects::kApplyCvbBoth},
    {"E83_RECONFIGURE_TRANSCEIVER_TO_INITIAL_HAIL_SETTINGS",
     MacChartEffects::kRevertToHail | MacChartEffects::kNotifyTokenPassLimit},
    {"PA1_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE",
     MacChartEffects::kRevertToHail | MacChartEffects::kNotifyCommChangeRevert},
    {"PA4_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE",
     MacChartEffects::kRevertToHail | MacChartEffects::kNotifyTokenPassLimit},
    {"E85_KEEP_FARM_P_AND_FOP_P_VALUES",
     MacChartEffects::kNotifyCarrierLoss},
};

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
  ProxLeaf from{};
  if (m.duplex == starcom::ccsds::MacDuplex::half && proxLeafFromState(m.state, from) && m.y == 0) {
    // 211.0-B-6 §6.3.3.1.4 (DLL-89): LOAD COMMUNICATIONS VALUE BUFFER before LOCAL COMM_CHANGE (§6.3.3.1.3).
    starcom::ccsds::macLoadPendingCommValue(m, cv);
  }
  return proxDispatch(m, PROX_EV_LOCAL_COMM_CHANGE, &cv);
}

std::uint32_t proxEffectsToMask(ProxResult const& r) noexcept {
  std::uint32_t mask = MacChartEffects::kNone;
  const std::uint8_t n = r.effect_n < PROX_EFFECT_CAP ? r.effect_n : PROX_EFFECT_CAP;
  for (std::uint8_t i = 0; i < n; ++i) {
    const char* name = r.effects[i];
    if (name == nullptr) {
      continue;
    }
    for (const EffectBit& entry : kEffectBits) {
      if (std::strcmp(name, entry.name) == 0) {
        mask |= entry.bit;
        break;
      }
    }
  }
  return mask;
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
    case starcom::ccsds::MacChartEvent::token_pass_attempts_exceeded:
      pe = PROX_EV_TOKEN_PASS_ATTEMPTS_EXCEEDED;
      break;
    case starcom::ccsds::MacChartEvent::carrier_loss_timer_expires:
      pe = PROX_EV_CARRIER_LOSS_TIMER_EXPIRES;
      break;
    case starcom::ccsds::MacChartEvent::wt_timeout_reconnect_wait:
      pe = PROX_EV_WT_TIMEOUT_RECONNECT_WAIT;
      break;
    case starcom::ccsds::MacChartEvent::comm_change_lifetime_expires:
      pe = PROX_EV_COMM_CHANGE_LIFETIME_EXPIRES;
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
  o.effects = proxEffectsToMask(r);
  return o;
}

}  // namespace

void proxBindMacChart(starcom::ccsds::MacSession& m) noexcept {
  starcom::ccsds::macSetChartDispatch(m, &macChartDispatch);
}

}  // namespace rc::starcom_adapt
