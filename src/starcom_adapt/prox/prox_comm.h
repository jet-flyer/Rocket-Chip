// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Hand-written. C++ face of the generated Prox half-duplex machine (src/starcom_adapt/prox_gen). The machine lives on
// the Rocket Chip side because the Starcom core has no QP types. It works on a starcom MacSession through public
// fields only. No heap, no recursion, one step per call, no blocking.
#ifndef STARCOM_ADAPT_PROX_COMM_H_
#define STARCOM_ADAPT_PROX_COMM_H_

#include <cstdint>

#include "prox_run.h"
#include "starcom/ccsds/mac.h"

namespace rc::starcom_adapt {

struct ProxResult {
  bool routed = false;         // false: duplex or state not in the chart, nothing was done
  bool taken = false;          // a chart row actually fired (not merely a known leaf)
  bool refused = false;        // PA2: "change in progress", CVB and Y unchanged
  bool state_changed = false;  // an external row ran
  starcom::ccsds::MacState state_after = starcom::ccsds::MacState::s1;
  std::uint8_t effect_n = 0;   // mechanical effects the hooks asked the MAC to do
  const char* effects[PROX_EFFECT_CAP] = {};
  std::uint8_t hook_n = 0;     // hook names, in call order
  const char* hooks[PROX_EFFECT_CAP] = {};
};

// Map between the session state and the chart's leaf. False if the session state is not a leaf of the chart.
[[nodiscard]] bool proxLeafFromState(starcom::ccsds::MacState s, ProxLeaf& out) noexcept;
[[nodiscard]] starcom::ccsds::MacState proxStateFromLeaf(ProxLeaf leaf) noexcept;

// Run one event through the generated machine, seeded from m.state. Half duplex only. The hooks write m (Y, X,
// the Comm Value Buffer = pending_cv, PERSISTENCE, notify, ...). m.state is NOT changed: a caller that wants the
// state change reads state_after (the MAC applies state changes itself, with their timers).
// request: the COMM_CHANGE value the event carries (local request or received), or nullptr.
[[nodiscard]] ProxResult proxDispatch(starcom::ccsds::MacSession& m, ProxEvent ev,
                                      starcom::ccsds::MacCommValue const* request) noexcept;

// Local COMM_CHANGE (211.0-B-6 §6.3.3.1.3): runs LOAD COMMUNICATIONS VALUE BUFFER
// (§6.3.3.1.4, DLL-89) when Y == 0 in half-duplex before dispatching E62/E63/PA2.
[[nodiscard]] ProxResult proxLocalCommChange(starcom::ccsds::MacSession& m,
                                             starcom::ccsds::MacCommValue const& cv) noexcept;

// Convert ProxResult::effects[] strings into a starcom::ccsds::MacChartEffects bitmask.
[[nodiscard]] std::uint32_t proxEffectsToMask(ProxResult const& r) noexcept;

// Core event seam (item 3 phase 3.3): bind the STARS dispatcher to this
// session. mac.cpp then routes E64-E68 and E69 through the generated
// machine, seeded from m.state. A valid frame in S62 at Y=3 first
// posts E47 (carrier lock) so E68 is taken only from S61. PA1 stays in
// mac.cpp. Call after every macInit (macInit clears the hook).
void proxBindMacChart(starcom::ccsds::MacSession& m) noexcept;

}  // namespace rc::starcom_adapt

#endif  // STARCOM_ADAPT_PROX_COMM_H_
