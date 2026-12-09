// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// Station command latch: the decision for one tracked command that waits on
// FOP-P (211.0-B-6 7.2). No hardware, no RTOS, no clock: the caller passes the
// FOP-P values and the time. R-61.
//
// Book rules, 211.0-B-6:
//  - 4.4.3.3 a-c: a frame is complete when the I/O sublayer reports it. Here
//    that is SE2 taking the frame off the Sent queue on a valid PLCW with
//    N(R) > NN(R) (7.2.3.1.2). The test is "ns < NN(R)" in modulo-256
//    arithmetic, valid inside the window (Transmission_Window <= 127, 7.2.3.3 note 4).
//  - NN(R) comes from the stored valid PLCW only. FOP-P stores N(R) into
//    NN(R) only after the PLCW passed the validity check, so an invalid PLCW
//    never moves it.
//  - FOP-P has no retry limit and no give-up. The display timeout here only
//    changes what the operator sees. It does not remove the frame and it does
//    not report failure. A later PLCW that covers the frame is "delivered late".
//  - A PLCW that covers the frame proves delivery over the link only (4.4.3.3 c,
//    acknowledged transfer; 8.2 e). It does not prove the vehicle ran the
//    command: only the vehicle's ACK SDU does. The events say "delivered (link)".
//  - Initialize (7.2.3.1.1) empties the Sent queue and sets NN(R) to 0. SE0 is
//    the Initialize event; SE7 is "Reset Request". The controller issues SE7
//    when Resync_Lifetime expires; that is our choice, not a book rule. NN(R)
//    then says nothing about the frame, so the latch is released as
//    "not confirmed", never as success.
//  - N(S) of the command frame comes from FOP-P, not from a guess. Send New SEQ
//    Frame reports V(S) to the I/O sublayer (7.2.3.1.8 f), and the I/O sublayer
//    keeps the SDU-to-frame-number link (4.4.3.3 a). The latch is armed when the
//    command is submitted, before its frame is built, so N(S) is not known yet.
//    The caller records it with cmd_latch_note_new_seq when FOP-P builds the new
//    SEQ frame (FopP::last_send_kind == new_seq, N(S) = FopP::last_send_fsn).
//    Until then the latch cannot read a delivery.
//  - The latch keys on the frame that holds the last octet of the SDU. A
//    command today is one frame, so that is the only frame.
//  - Resends (SE1 "Resend SEQ Frame") are counted for statistics only. They
//    are never a cap.
//============================================================================
#ifndef ROCKETCHIP_STATION_CMD_LATCH_H
#define ROCKETCHIP_STATION_CMD_LATCH_H

#include <stdint.h>

namespace rc {

// What the latch reads from FOP-P. The caller fills it from the stored FOP-P
// variables (FopP::nn_r, FopP::initialize_n) and the endpoint resend count.
struct CmdLatchFopView {
    uint8_t  nn_r;          // NN(R), from the last valid PLCW
    uint32_t initialize_n;  // Initialize count, rises on every Initialize
    uint32_t retransmit_n;  // Resend count since boot (SE1), never reset
};

struct CmdLatch {
    bool     active;
    bool     ns_known;         // FOP-P built the new SEQ frame and reported its N(S)
    uint8_t  ns;               // N(S) of the frame that holds the command, once known
    uint32_t initialize_n;     // Initialize count when armed
    uint32_t retransmit_base;  // Resend count when armed
    uint32_t armed_ms;
    bool     display_timeout;  // sticky, display only
    uint32_t resends;          // SE1 resends since armed (statistic)
};

enum class CmdLatchEvent : uint8_t {
    kNone = 0,
    kDeliveredLink,      // SE2 removed the frame in time (link delivery, not execution)
    kDeliveredLinkLate,  // SE2 removed the frame after the display timeout
    kNotConfirmed,       // Initialize emptied the Sent queue first
};

struct CmdLatchStep {
    CmdLatchEvent event;
    bool          awaiting_confirmation;  // display: the timeout passed, FOP-P still holds the frame
    uint32_t      resends;                // SE1 resends since armed
};

// Start waiting on the command. Its frame is not built yet, so N(S) is not known.
void cmd_latch_arm(CmdLatch& latch, const CmdLatchFopView& fop, uint32_t now_ms);

// FOP-P built the new SEQ frame for the command and reported N(S) = reported_ns
// (7.2.3.1.8 f). Only the first report after arming counts.
void cmd_latch_note_new_seq(CmdLatch& latch, uint8_t reported_ns);

// Run after every received frame and on every tick. The latch ends itself
// (active = false) on kDeliveredLink, kDeliveredLinkLate and kNotConfirmed.
CmdLatchStep cmd_latch_step(CmdLatch& latch, const CmdLatchFopView& fop,
                            uint32_t now_ms, uint32_t display_timeout_ms);

// R-68: carries delivered command identity after PLCW link delivery
// (211.0-B-6 4.4.3.3 c) so the vehicle's Expedited execution ACK SDU
// (4.1.3.3 c) still matches without blocking new commands if the ACK is lost.
struct ExecAckLatch {
    bool     valid = false;
    uint8_t  seq = 0U;
    uint16_t cmd_id = 0U;
    uint32_t sent_ms = 0U;
    float    p[5] = {};

    void clear() noexcept { valid = false; }

    void arm(uint8_t s, uint16_t id, uint32_t t_ms,
             const float (&params)[5]) noexcept {
        valid = true;
        seq = s;
        cmd_id = id;
        sent_ms = t_ms;
        for (int i = 0; i < 5; ++i) {
            p[i] = params[i];
        }
    }

    bool match_and_consume(uint8_t s, uint16_t id) noexcept {
        if (!valid || seq != s || cmd_id != id) {
            return false;
        }
        valid = false;
        return true;
    }
};

}  // namespace rc

#endif  // ROCKETCHIP_STATION_CMD_LATCH_H
