// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Station command latch decision. See cmd_latch.h for the book rules.

#include "station/cmd_latch.h"

#include "starcom/ccsds/copp.h"

namespace rc {

void cmd_latch_arm(CmdLatch& latch, const CmdLatchFopView& fop, uint32_t now_ms) {
    latch.active = true;
    latch.ns_known = false;
    latch.ns = 0U;
    latch.initialize_n = fop.initialize_n;
    latch.retransmit_base = fop.retransmit_n;
    latch.armed_ms = now_ms;
    latch.display_timeout = false;
    latch.resends = 0U;
}

void cmd_latch_note_new_seq(CmdLatch& latch, uint8_t reported_ns) {
    if (!latch.active || latch.ns_known) {
        return;
    }
    latch.ns = reported_ns;
    latch.ns_known = true;
}

CmdLatchStep cmd_latch_step(CmdLatch& latch, const CmdLatchFopView& fop,
                            uint32_t now_ms, uint32_t display_timeout_ms) {
    CmdLatchStep step{CmdLatchEvent::kNone, false, latch.resends};
    if (!latch.active) {
        return step;
    }

    // SE1 resends: a statistic, counted from the endpoint count (never a cap).
    latch.resends = fop.retransmit_n - latch.retransmit_base;
    step.resends = latch.resends;

    // 7.2.3.1.1: Initialize empties the Sent queue and sets NN(R) = 0. Check it
    // before NN(R): after an Initialize, "ns < NN(R)" is meaningless and could
    // read as a delivery (ns = 255, NN(R) = 0).
    if (fop.initialize_n != latch.initialize_n) {
        latch.active = false;
        step.event = CmdLatchEvent::kNotConfirmed;
        return step;
    }

    // 4.4.3.3 b, 7.2.3.1.2: SE2 removed the frame when NN(R) passed N(S).
    // Modulo-256 compare, window <= 127 (7.2.3.3 note 4). Before FOP-P reports
    // N(S), the frame is not built, so nothing can be delivered.
    if (latch.ns_known && starcom::ccsds::seqLt(latch.ns, fop.nn_r)) {
        latch.active = false;
        step.event = latch.display_timeout ? CmdLatchEvent::kDeliveredLinkLate
                                           : CmdLatchEvent::kDeliveredLink;
        return step;
    }

    // Display only. The frame stays in the Sent queue and FOP-P keeps resending.
    if (!latch.display_timeout &&
        (now_ms - latch.armed_ms) >= display_timeout_ms) {
        latch.display_timeout = true;
    }
    step.awaiting_confirmation = latch.display_timeout;
    return step;
}

}  // namespace rc