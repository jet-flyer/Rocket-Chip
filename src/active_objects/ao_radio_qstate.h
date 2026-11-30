// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// AO_Radio QEP states (item 3 phase 3.3 step 1). Not book S-states;
// those stay in starcom mac.cpp. Header-only so host tests can cover
// the follow table without pulling qp_port.h or linking ao_radio.cpp.
#ifndef ROCKETCHIP_AO_RADIO_QSTATE_H
#define ROCKETCHIP_AO_RADIO_QSTATE_H

#include <stdint.h>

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

#endif  // ROCKETCHIP_AO_RADIO_QSTATE_H
