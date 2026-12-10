// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// AO_Radio QEP states (item 3 phase 3.3 step 1). Not book S-states;
// those stay in starcom mac.cpp. Header-only so host tests can cover
// the follow table without pulling qp_port.h or linking ao_radio.cpp.
#ifndef ROCKETCHIP_AO_RADIO_QSTATE_H
#define ROCKETCHIP_AO_RADIO_QSTATE_H

#include <stdint.h>
#include "rocketchip/radio_top_edge.h"

enum class RadioAoQState : uint8_t {
    idle = 0,
    tx,
    rx,
    retune_in_progress,
};

// Next QEP state from observable radio facts.
inline RadioAoQState radio_ao_next_qstate(bool initialized, bool tx_active,
                                          bool rx_allowed,
                                          bool rx_write_pending) {
    if (!initialized) {
        return RadioAoQState::idle;
    }
    if (tx_active) {
        return RadioAoQState::tx;
    }
    if (rx_allowed && rx_write_pending) {
        return RadioAoQState::retune_in_progress;
    }
    if (rx_allowed) {
        return RadioAoQState::rx;
    }
    return RadioAoQState::idle;
}

// 211.1-B-4 Tables 3-2 & 3-3 receiver/transmitter gates across all MODEs
// (211.0-B-6 §6.2.2.1(b), Table 6-4). Non-Prox-1 Relay role bypasses MAC
// controls and stays RX-active / relay-TX-enabled (R-45).
inline constexpr bool radio_ao_gate_rx_allowed(
    const rc::radio_top::Controls& c, bool relay_role) noexcept {
    return relay_role || rc::radio_top::receiver_on(c);
}

inline constexpr bool radio_ao_gate_tx_allowed(
    const rc::radio_top::Controls& c, bool relay_role) noexcept {
    return relay_role ||
           (rc::radio_top::transmitter_state(c) != rc::radio_top::TxState::off);
}

#endif  // ROCKETCHIP_AO_RADIO_QSTATE_H
