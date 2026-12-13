// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// R-61: station command latch. A command is acknowledged at the link when FOP-P
// SE2 takes its frame off the Sent queue (211.0-B-6 4.4.3.3 a-c, 7.2.3.1.2).
// That is delivery, not execution. The display timeout is not a give-up.
// Initialize releases the latch as "not confirmed", never as success.

#include <gtest/gtest.h>

#include "station/cmd_latch.h"
#include "starcom/ccsds/copp.h"
#include "starcom/ccsds/mac.h"
#include "starcom/ccsds/plcw.h"
#include "starcom/ccsds/space_packet.h"

#include <array>
#include <cstdint>
#include <memory>

namespace sc = starcom::ccsds;

namespace {

constexpr uint32_t kDisplayTimeoutMs = 2000U;

rc::CmdLatchFopView view_of(const sc::CoppEndpoint& e) {
    return rc::CmdLatchFopView{e.fop.nn_r, e.fop.initialize_n,
                               sc::coppRetransmitCount(e)};
}

// Pure decision with hand-made FOP-P values.
TEST(CmdLatch, IdleLatchDoesNothing) {
    rc::CmdLatch latch{};
    const rc::CmdLatchFopView fop{5U, 1U, 0U};
    const auto step = rc::cmd_latch_step(latch, fop, 100U, kDisplayTimeoutMs);
    EXPECT_EQ(step.event, rc::CmdLatchEvent::kNone);
    EXPECT_FALSE(step.awaiting_confirmation);
}

TEST(CmdLatch, DisplayTimeoutOnlyChangesTheDisplay) {
    rc::CmdLatch latch{};
    const rc::CmdLatchFopView fop{0U, 1U, 0U};
    rc::cmd_latch_arm(latch, fop, 1000U);
    rc::cmd_latch_note_new_seq(latch, 0U);
    auto step = rc::cmd_latch_step(latch, fop, 1000U + kDisplayTimeoutMs - 1U,
                                   kDisplayTimeoutMs);
    EXPECT_EQ(step.event, rc::CmdLatchEvent::kNone);
    EXPECT_FALSE(step.awaiting_confirmation);
    step = rc::cmd_latch_step(latch, fop, 1000U + kDisplayTimeoutMs,
                              kDisplayTimeoutMs);
    EXPECT_EQ(step.event, rc::CmdLatchEvent::kNone);  // no failure, no release
    EXPECT_TRUE(step.awaiting_confirmation);
    EXPECT_TRUE(latch.active);
    // A long wait later the latch is still waiting.
    step = rc::cmd_latch_step(latch, fop, 1000U + 100U * kDisplayTimeoutMs,
                              kDisplayTimeoutMs);
    EXPECT_EQ(step.event, rc::CmdLatchEvent::kNone);
    EXPECT_TRUE(step.awaiting_confirmation);
    EXPECT_TRUE(latch.active);
}

TEST(CmdLatch, TimeoutCompareSurvivesClockWrap) {
    rc::CmdLatch latch{};
    const rc::CmdLatchFopView fop{0U, 1U, 0U};
    rc::cmd_latch_arm(latch, fop, 0xFFFFFF00U);
    rc::cmd_latch_note_new_seq(latch, 0U);
    const auto step = rc::cmd_latch_step(latch, fop, 0xFFFFFF00U + 3000U,
                                         kDisplayTimeoutMs);
    EXPECT_TRUE(step.awaiting_confirmation);
}

TEST(CmdLatch, InitializeBeatsNnrEvenWhenNnrLooksLikeADelivery) {
    // ns = 255 and NN(R) = 0 after an Initialize reads as "255 < 0" in modulo
    // 256. The Initialize count must win.
    rc::CmdLatch latch{};
    rc::cmd_latch_arm(latch, rc::CmdLatchFopView{255U, 4U, 0U}, 0U);
    rc::cmd_latch_note_new_seq(latch, 255U);
    const auto step = rc::cmd_latch_step(latch, rc::CmdLatchFopView{0U, 5U, 0U},
                                         10U, kDisplayTimeoutMs);
    EXPECT_EQ(step.event, rc::CmdLatchEvent::kNotConfirmed);
    EXPECT_FALSE(latch.active);
}

TEST(CmdLatch, ArmClearsTheDisplayTimeoutAndResendBase) {
    rc::CmdLatch latch{};
    rc::cmd_latch_arm(latch, rc::CmdLatchFopView{0U, 1U, 10U}, 0U);
    rc::cmd_latch_note_new_seq(latch, 0U);
    (void)rc::cmd_latch_step(latch, rc::CmdLatchFopView{0U, 1U, 13U}, 5000U,
                             kDisplayTimeoutMs);
    EXPECT_TRUE(latch.display_timeout);
    EXPECT_EQ(latch.resends, 3U);
    rc::cmd_latch_arm(latch, rc::CmdLatchFopView{1U, 1U, 13U}, 6000U);
    rc::cmd_latch_note_new_seq(latch, 1U);
    EXPECT_FALSE(latch.display_timeout);
    EXPECT_EQ(latch.resends, 0U);
    const auto step = rc::cmd_latch_step(latch, rc::CmdLatchFopView{1U, 1U, 13U},
                                         6001U, kDisplayTimeoutMs);
    EXPECT_EQ(step.resends, 0U);
}

// Two real COP-P endpoints: tx is the station, rx the vehicle.
struct Loop {
    std::unique_ptr<sc::CoppEndpoint> tx{new sc::CoppEndpoint};
    std::unique_ptr<sc::CoppEndpoint> rx{new sc::CoppEndpoint};
    std::array<std::byte, 128> wire{};
    std::array<std::byte, 16> pkt{};
    std::size_t pkt_n = 0;

    Loop() {
        sc::CoppMib mib{};
        mib.transmission_window = 4;
        sc::coppInit(*rx, mib, sc::Pcid{0}, sc::Scid{2}, sc::Scid{1}, sc::PortId{1});
        sc::coppInit(*tx, mib, sc::Pcid{0}, sc::Scid{1}, sc::Scid{2}, sc::PortId{1});
        sc::SpacePacketFields sp{};
        const std::array<std::byte, 1> user{std::byte{0xAA}};
        const auto pn = sc::encodeSpacePacket(pkt, sp, user);
        EXPECT_TRUE(pn.has_value());
        pkt_n = pn.value_or(0U);
    }

    // One frame from a to b. Returns the byte count (0 when a has nothing to send).
    // test stand-in for selection, PLCW first; not the 4.1.3.3 order
    std::size_t air(sc::CoppEndpoint& a, sc::CoppEndpoint& b, sc::CoppOutput output) {
        const auto n = sc::coppBytesToSend(a, wire, output);
        EXPECT_TRUE(n.has_value());
        const std::size_t len = n.value_or(0U);
        if (len > 0U) {
            sc::coppReceiveBytes(b, std::span<const std::byte>(wire.data(), len));
        }
        return len;
    }

    // Both sides start with NEED_PLCW (RE0, SE0). Send those two PLCW frames.
    // test stand-in for selection, PLCW first; not the 4.1.3.3 order
    void warm_up() {
        EXPECT_GT(air(*rx, *tx, sc::CoppOutput::plcw), 0U);
        EXPECT_GT(air(*tx, *rx, sc::CoppOutput::plcw), 0U);
    }

    void submit(bool expedited = false) {
        ASSERT_TRUE(sc::coppSubmitSdu(
            *tx, std::span<const std::byte>(pkt.data(), pkt_n), expedited).has_value());
    }
};

// The station drain's report step (ao_telemetry starcom_drain): after each
// coppBytesToSend, record the first new SEQ frame N(S) for the armed latch.
void drain_note(rc::CmdLatch& latch, const sc::CoppEndpoint& tx) {
    if (latch.active && !latch.ns_known &&
        tx.fop.last_send_kind == sc::FopPSend::new_seq) {
        rc::cmd_latch_note_new_seq(latch, tx.fop.last_send_fsn);
    }
}

TEST(CmdLatchFop, AcknowledgedOnTimeWhenSe2TakesTheFrame) {
    Loop l;
    l.warm_up();
    rc::CmdLatch latch{};
    rc::cmd_latch_arm(latch, view_of(*l.tx), 0U);
    rc::cmd_latch_note_new_seq(latch, l.tx->fop.v_s);
    l.submit();

    EXPECT_GT(l.air(*l.tx, *l.rx, sc::CoppOutput::u_frame), 0U);  // the command frame
    EXPECT_EQ(l.tx->fop.sent_n, 1U);
    EXPECT_EQ(rc::cmd_latch_step(latch, view_of(*l.tx), 100U, kDisplayTimeoutMs).event,
              rc::CmdLatchEvent::kNone);

    EXPECT_GT(l.air(*l.rx, *l.tx, sc::CoppOutput::plcw), 0U);  // PLCW N(R) = 1: SE2
    EXPECT_EQ(l.tx->fop.sent_n, 0U);
    const auto step = rc::cmd_latch_step(latch, view_of(*l.tx), 300U, kDisplayTimeoutMs);
    EXPECT_EQ(step.event, rc::CmdLatchEvent::kDeliveredLink);
    EXPECT_FALSE(latch.active);
}

TEST(CmdLatchFop, AcknowledgedAfterTheOld3840msMark) {
    Loop l;
    l.warm_up();
    rc::CmdLatch latch{};
    rc::cmd_latch_arm(latch, view_of(*l.tx), 0U);
    rc::cmd_latch_note_new_seq(latch, l.tx->fop.v_s);
    l.submit();
    EXPECT_GT(l.air(*l.tx, *l.rx, sc::CoppOutput::u_frame), 0U);

    // The PLCW is slow. The display timeout passes first.
    auto step = rc::cmd_latch_step(latch, view_of(*l.tx), 3840U, kDisplayTimeoutMs);
    EXPECT_EQ(step.event, rc::CmdLatchEvent::kNone);
    EXPECT_TRUE(step.awaiting_confirmation);
    // The frame is still on the Sent queue: the timeout removed nothing.
    EXPECT_EQ(l.tx->fop.sent_n, 1U);
    EXPECT_TRUE(latch.active);

    EXPECT_GT(l.air(*l.rx, *l.tx, sc::CoppOutput::plcw), 0U);  // the late PLCW
    step = rc::cmd_latch_step(latch, view_of(*l.tx), 4740U, kDisplayTimeoutMs);
    EXPECT_EQ(step.event, rc::CmdLatchEvent::kDeliveredLinkLate);
    EXPECT_FALSE(latch.active);
}

TEST(CmdLatchFop, SentQueueClearedByInitializeIsNeverSuccess) {
    enum class How { kStartSession, kReset, kFopReset };
    for (const How how : {How::kStartSession, How::kReset, How::kFopReset}) {
        Loop l;
        l.warm_up();
        rc::CmdLatch latch{};
        rc::cmd_latch_arm(latch, view_of(*l.tx), 0U);
        rc::cmd_latch_note_new_seq(latch, l.tx->fop.v_s);
        l.submit();
        EXPECT_GT(l.air(*l.tx, *l.rx, sc::CoppOutput::u_frame), 0U);
        l.submit();  // a second SDU waits in the Seq queue
        EXPECT_GT(l.tx->seq_n, 0U);

        switch (how) {
        case How::kStartSession: sc::coppStartSession(*l.tx); break;  // SE0, PA5
        case How::kReset: sc::coppReset(*l.tx); break;                // SE0 on a session start
        case How::kFopReset: sc::coppInitialize(*l.tx); break;         // SE7 "Reset Request" (Initialize only); the controller issues it on Resync_Lifetime expiry
        }
        EXPECT_EQ(l.tx->fop.sent_n, 0U);  // the Sent queue is empty
        EXPECT_EQ(l.tx->seq_n, 0U);       // and so is the Seq queue (7.2.3.1.1 d)
        const auto step = rc::cmd_latch_step(latch, view_of(*l.tx), 50U, kDisplayTimeoutMs);
        EXPECT_EQ(step.event, rc::CmdLatchEvent::kNotConfirmed);
        EXPECT_FALSE(latch.active);
    }
}

TEST(CmdLatchFop, SentQueueClearedByInitializeAtN255IsNeverSuccess) {
    Loop l;
    l.warm_up();
    // Put the sender at N(S) = 255 (and the receiver at V(R) = 255).
    l.tx->fop.v_s = l.tx->fop.vv_s = l.tx->fop.nn_r = l.tx->fop.n_r = 255U;
    sc::farmPSetVr(l.rx->farm, l.rx->sys, 255U);
    rc::CmdLatch latch{};
    rc::cmd_latch_arm(latch, view_of(*l.tx), 0U);
    rc::cmd_latch_note_new_seq(latch, l.tx->fop.v_s);
    EXPECT_EQ(latch.ns, 255U);
    l.submit();
    EXPECT_GT(l.air(*l.tx, *l.rx, sc::CoppOutput::u_frame), 0U);

    sc::coppReset(*l.tx);
    EXPECT_EQ(l.tx->fop.nn_r, 0U);  // "255 < 0" in modulo 256 would read as delivered
    const auto step = rc::cmd_latch_step(latch, view_of(*l.tx), 50U, kDisplayTimeoutMs);
    EXPECT_EQ(step.event, rc::CmdLatchEvent::kNotConfirmed);
}

TEST(CmdLatchFop, InvalidPlcwIsIgnored) {
    Loop l;
    l.warm_up();
    rc::CmdLatch latch{};
    rc::cmd_latch_arm(latch, view_of(*l.tx), 0U);
    rc::cmd_latch_note_new_seq(latch, l.tx->fop.v_s);
    l.submit();
    EXPECT_GT(l.air(*l.tx, *l.rx, sc::CoppOutput::u_frame), 0U);
    ASSERT_EQ(l.tx->fop.v_s, 1U);

    // Format not valid: a good N(R) must not count.
    sc::Plcw16 w{};
    w.report_value = 1U;
    sc::coppOnPlcw(*l.tx, w, false);
    EXPECT_EQ(l.tx->fop.nn_r, 0U);
    EXPECT_EQ(rc::cmd_latch_step(latch, view_of(*l.tx), 10U, kDisplayTimeoutMs).event,
              rc::CmdLatchEvent::kNone);

    // N(R) past V(S): not a valid PLCW (7.2.3.3 note 5), so NN(R) stays.
    w.report_value = 5U;
    sc::coppOnPlcw(*l.tx, w, true);
    EXPECT_EQ(l.tx->fop.nn_r, 0U);
    EXPECT_EQ(rc::cmd_latch_step(latch, view_of(*l.tx), 20U, kDisplayTimeoutMs).event,
              rc::CmdLatchEvent::kNone);
    EXPECT_TRUE(latch.active);
    EXPECT_EQ(l.tx->fop.sent_n, 1U);

    // The real PLCW still confirms it.
    EXPECT_GT(l.air(*l.rx, *l.tx, sc::CoppOutput::plcw), 0U);
    EXPECT_EQ(rc::cmd_latch_step(latch, view_of(*l.tx), 30U, kDisplayTimeoutMs).event,
              rc::CmdLatchEvent::kDeliveredLink);
}

TEST(CmdLatchFop, NrWrapsPast255) {
    Loop l;
    l.warm_up();
    l.tx->fop.v_s = l.tx->fop.vv_s = l.tx->fop.nn_r = l.tx->fop.n_r = 255U;
    sc::farmPSetVr(l.rx->farm, l.rx->sys, 255U);
    rc::CmdLatch latch{};
    rc::cmd_latch_arm(latch, view_of(*l.tx), 0U);
    rc::cmd_latch_note_new_seq(latch, l.tx->fop.v_s);
    l.submit();
    EXPECT_GT(l.air(*l.tx, *l.rx, sc::CoppOutput::u_frame), 0U);
    EXPECT_EQ(l.tx->fop.v_s, 0U);  // V(S) wrapped
    EXPECT_EQ(rc::cmd_latch_step(latch, view_of(*l.tx), 10U, kDisplayTimeoutMs).event,
              rc::CmdLatchEvent::kNone);

    EXPECT_GT(l.air(*l.rx, *l.tx, sc::CoppOutput::plcw), 0U);  // PLCW N(R) = 0
    EXPECT_EQ(l.tx->fop.nn_r, 0U);
    EXPECT_EQ(rc::cmd_latch_step(latch, view_of(*l.tx), 20U, kDisplayTimeoutMs).event,
              rc::CmdLatchEvent::kDeliveredLink);
}

TEST(CmdLatchFop, CountsEachSe1ResendAndNeverGivesUp) {
    Loop l;
    l.warm_up();
    rc::CmdLatch latch{};
    rc::cmd_latch_arm(latch, view_of(*l.tx), 0U);
    rc::cmd_latch_note_new_seq(latch, l.tx->fop.v_s);
    l.submit();

    // New frame lost on the air (nobody receives it): not a resend.
    // test stand-in for selection, PLCW first; not the 4.1.3.3 order
    EXPECT_GT(sc::coppBytesToSend(*l.tx, l.wire, sc::CoppOutput::u_frame).value_or(0U), 0U);
    EXPECT_EQ(rc::cmd_latch_step(latch, view_of(*l.tx), 10U, kDisplayTimeoutMs).resends, 0U);

    // Twelve SE1 resends, more than the old limit of 8, all lost.
    for (uint32_t i = 1U; i <= 12U; ++i) {
        EXPECT_GT(sc::coppBytesToSend(*l.tx, l.wire, sc::CoppOutput::u_frame).value_or(0U), 0U);
        const auto step = rc::cmd_latch_step(latch, view_of(*l.tx), 10U + i * 480U,
                                             kDisplayTimeoutMs);
        EXPECT_EQ(step.resends, i);
        EXPECT_EQ(step.event, rc::CmdLatchEvent::kNone);  // never a failure
        EXPECT_TRUE(latch.active);
    }
    EXPECT_EQ(l.tx->fop.sent_n, 1U);

    // The frame finally gets through. Delivered, with the resends counted.
    EXPECT_GT(l.air(*l.tx, *l.rx, sc::CoppOutput::u_frame), 0U);
    EXPECT_GT(l.air(*l.rx, *l.tx, sc::CoppOutput::plcw), 0U);
    const auto step = rc::cmd_latch_step(latch, view_of(*l.tx), 9000U, kDisplayTimeoutMs);
    EXPECT_EQ(step.event, rc::CmdLatchEvent::kDeliveredLinkLate);
    EXPECT_EQ(step.resends, 13U);
}

TEST(CmdLatchFop, ResendCountKeepsCountingAcrossAReset) {
    Loop l;
    l.warm_up();
    rc::CmdLatch latch{};
    rc::cmd_latch_arm(latch, view_of(*l.tx), 0U);
    rc::cmd_latch_note_new_seq(latch, l.tx->fop.v_s);
    l.submit();
    // test stand-in for selection, PLCW first; not the 4.1.3.3 order
    EXPECT_GT(sc::coppBytesToSend(*l.tx, l.wire, sc::CoppOutput::u_frame).value_or(0U), 0U);
    EXPECT_GT(sc::coppBytesToSend(*l.tx, l.wire, sc::CoppOutput::u_frame).value_or(0U), 0U);  // one resend
    sc::coppReset(*l.tx);  // the endpoint count since boot survives
    const auto step = rc::cmd_latch_step(latch, view_of(*l.tx), 10U, kDisplayTimeoutMs);
    EXPECT_EQ(step.event, rc::CmdLatchEvent::kNotConfirmed);
    EXPECT_EQ(step.resends, 1U);
}

}  // namespace
TEST(CmdLatchFop, LatchArmsFromTheNsThatFopPReports) {
    Loop l;
    l.warm_up();
    // Move the sender on, so the next new SEQ frame is not N(S) = 0.
    l.submit();
    EXPECT_GT(l.air(*l.tx, *l.rx, sc::CoppOutput::u_frame), 0U);
    EXPECT_GT(l.air(*l.rx, *l.tx, sc::CoppOutput::plcw), 0U);  // PLCW covers it
    ASSERT_EQ(l.tx->fop.v_s, 1U);

    rc::CmdLatch latch{};
    rc::cmd_latch_arm(latch, view_of(*l.tx), 0U);
    EXPECT_TRUE(latch.active);
    EXPECT_FALSE(latch.ns_known);  // the frame is not built yet
    l.submit();

    // Nothing is built while the latch waits: no delivery, even if NN(R) moves.
    EXPECT_EQ(rc::cmd_latch_step(latch, view_of(*l.tx), 10U, kDisplayTimeoutMs).event,
              rc::CmdLatchEvent::kNone);

    EXPECT_GT(l.air(*l.tx, *l.rx, sc::CoppOutput::u_frame), 0U);  // FOP-P builds the new SEQ frame
    EXPECT_EQ(l.tx->fop.last_send_kind, sc::FopPSend::new_seq);
    rc::cmd_latch_note_new_seq(latch, l.tx->fop.last_send_fsn);  // the caller records the report
    EXPECT_TRUE(latch.ns_known);
    EXPECT_EQ(latch.ns, 1U);

    // A later resend reports the same frame again; the first report stays.
    rc::cmd_latch_note_new_seq(latch, 7U);
    EXPECT_EQ(latch.ns, 1U);

    EXPECT_GT(l.air(*l.rx, *l.tx, sc::CoppOutput::plcw), 0U);  // PLCW N(R) = 2: SE2
    EXPECT_EQ(rc::cmd_latch_step(latch, view_of(*l.tx), 20U, kDisplayTimeoutMs).event,
              rc::CmdLatchEvent::kDeliveredLink);
}

TEST(CmdLatchFop, NoDeliveryBeforeFopPReportsNs) {
    // NN(R) past 0 must not deliver a latch whose frame is not built yet.
    rc::CmdLatch latch{};
    rc::cmd_latch_arm(latch, rc::CmdLatchFopView{0U, 1U, 0U}, 0U);
    const auto step = rc::cmd_latch_step(latch, rc::CmdLatchFopView{3U, 1U, 0U}, 10U,
                                         kDisplayTimeoutMs);
    EXPECT_EQ(step.event, rc::CmdLatchEvent::kNone);
    EXPECT_TRUE(latch.active);
}

TEST(CmdLatchFop, StartSessionClearsQueuedSeqFrameAndNothingIsDelivered) {
    Loop l;
    l.warm_up();
    rc::CmdLatch latch{};
    rc::cmd_latch_arm(latch, view_of(*l.tx), 0U);
    l.submit();
    ASSERT_EQ(l.tx->seq_n, 1U);  // queued, not built yet

    sc::coppStartSession(*l.tx);  // SE0, PA5: Initialize (7.2.3.1.1 d clears both queues)
    EXPECT_EQ(l.tx->seq_n, 0U);
    EXPECT_EQ(l.tx->fop.sent_n, 0U);
    auto step = rc::cmd_latch_step(latch, view_of(*l.tx), 10U, kDisplayTimeoutMs);
    EXPECT_EQ(step.event, rc::CmdLatchEvent::kNotConfirmed);
    EXPECT_FALSE(latch.active);

    // The dropped frame never goes out later, neither new nor as a resend. Send
    // everything the sender has (the SE0 PLCW at most) and check the receiver.
    const uint8_t vs = l.tx->fop.v_s;
    const uint8_t vr = l.rx->farm.v_r;
    for (int i = 0; i < 4; ++i) {
        // test stand-in for selection, PLCW first; not the 4.1.3.3 order
        const std::size_t sent = l.air(*l.tx, *l.rx, l.tx->sys.need_plcw ? sc::CoppOutput::plcw : sc::CoppOutput::u_frame);
        EXPECT_EQ(l.tx->fop.last_send_kind, sc::FopPSend::none) << i;
        if (sent == 0U) {
            break;
        }
    }
    // test stand-in for selection, PLCW first; not the 4.1.3.3 order
    EXPECT_EQ(sc::coppBytesToSend(*l.tx, l.wire, sc::CoppOutput::u_frame).value_or(1U), 0U);  // nothing left
    EXPECT_EQ(l.tx->fop.v_s, vs);
    EXPECT_EQ(l.tx->fop.sent_n, 0U);
    EXPECT_EQ(l.rx->farm.v_r, vr);  // no SEQ frame reached the receiver
    std::array<std::byte, 16> got{};
    EXPECT_FALSE(sc::coppTakeSdu(*l.rx, got).value_or(0U) > 0U);

    // A second command is armed and built after the Initialize. Its PLCW must not
    // read as a delivery of the first command: the first latch stays released.
    rc::CmdLatch second{};
    rc::cmd_latch_arm(second, view_of(*l.tx), 20U);
    l.submit();
    EXPECT_GT(l.air(*l.tx, *l.rx, sc::CoppOutput::u_frame), 0U);
    EXPECT_EQ(l.tx->fop.last_send_kind, sc::FopPSend::new_seq);
    rc::cmd_latch_note_new_seq(second, l.tx->fop.last_send_fsn);
    EXPECT_GT(l.air(*l.rx, *l.tx, sc::CoppOutput::plcw), 0U);
    EXPECT_EQ(rc::cmd_latch_step(second, view_of(*l.tx), 30U, kDisplayTimeoutMs).event,
              rc::CmdLatchEvent::kDeliveredLink);
    EXPECT_EQ(rc::cmd_latch_step(latch, view_of(*l.tx), 30U, kDisplayTimeoutMs).event,
              rc::CmdLatchEvent::kNone);
    EXPECT_FALSE(latch.active);
}

TEST(CmdLatchFop, MacHailFailClearsQueuedSeqFrameAndNextLatchGetsItsOwnNs) {
    // 211.0-B-6 7.2.3.1.1 d: the MAC Initialize (enterS1, here on hail fail) clears
    // the Seq queue too. The command still queued at the event is "not confirmed",
    // and the next command latches on its own N(S), not the stale frame's.
    Loop l;
    sc::MacMib mb{};
    mb.carrier_only_duration = 2;
    mb.acquisition_idle_duration = 2;
    mb.tail_idle_duration = 2;
    mb.hail_wait_duration = 3;
    mb.hail_lifetime = 5;
    mb.local_scid = sc::Scid{1};
    mb.local_pcid = sc::Pcid{0};
    auto mac = std::make_unique<sc::MacSession>();
    sc::macInit(*mac, mb, sc::MacDuplex::half, l.tx.get());
    l.warm_up();

    rc::CmdLatch latch{};
    rc::cmd_latch_arm(latch, view_of(*l.tx), 0U);
    l.submit();
    ASSERT_EQ(l.tx->seq_n, 1U);  // queued, not built yet

    sc::macSetMode(*mac, sc::MacMode::connecting_t, 0);
    sc::macTick(*mac, 0);
    sc::macTick(*mac, 6);  // Hail_Lifetime expiry: hail fail, enterS1 Initialize
    ASSERT_EQ(mac->state, sc::MacState::s1);
    EXPECT_EQ(l.tx->seq_n, 0U);
    EXPECT_EQ(l.tx->fop.sent_n, 0U);
    EXPECT_EQ(rc::cmd_latch_step(latch, view_of(*l.tx), 10U, kDisplayTimeoutMs).event,
              rc::CmdLatchEvent::kNotConfirmed);
    EXPECT_FALSE(latch.active);

    // Nothing stale goes out after the Initialize.
    l.tx->sys.need_plcw = false;
    // test stand-in for selection, PLCW first; not the 4.1.3.3 order
    EXPECT_EQ(sc::coppBytesToSend(*l.tx, l.wire, sc::CoppOutput::u_frame).value_or(1U), 0U);

    // The next command gets the first N(S) after Initialize, and its PLCW delivers it.
    l.rx->sys.need_plcw = false;
    sc::farmPInit(l.rx->farm, l.rx->sys);  // the vehicle end also starts over (RE0)
    rc::CmdLatch second{};
    rc::cmd_latch_arm(second, view_of(*l.tx), 20U);
    const uint8_t vs = l.tx->fop.v_s;
    l.submit();
    EXPECT_GT(l.air(*l.tx, *l.rx, sc::CoppOutput::u_frame), 0U);
    ASSERT_EQ(l.tx->fop.last_send_kind, sc::FopPSend::new_seq);
    EXPECT_EQ(l.tx->fop.last_send_fsn, vs);
    rc::cmd_latch_note_new_seq(second, l.tx->fop.last_send_fsn);
    EXPECT_EQ(second.ns, vs);
    EXPECT_GT(l.air(*l.rx, *l.tx, sc::CoppOutput::plcw), 0U);
    EXPECT_EQ(rc::cmd_latch_step(second, view_of(*l.tx), 30U, kDisplayTimeoutMs).event,
              rc::CmdLatchEvent::kDeliveredLink);
}

TEST(CmdLatchFop, ExpeditedFrameBetweenArmAndSeqFrameDoesNotSetNs) {
    // Duke: an Expedited frame goes out between arming and the command's new SEQ
    // frame. The latch must take the SEQ frame's N(S), not the Expedited FSN.
    Loop l;
    l.warm_up();
    // Move V(S) on so the SEQ N(S) differs from the Expedited counter
    // (warm_up's opening PLCW already advanced VE(S) to 1 per R-52 / §3.2.2.11.3).
    l.submit();
    EXPECT_GT(l.air(*l.tx, *l.rx, sc::CoppOutput::u_frame), 0U);
    l.submit();
    EXPECT_GT(l.air(*l.tx, *l.rx, sc::CoppOutput::u_frame), 0U);
    EXPECT_GT(l.air(*l.rx, *l.tx, sc::CoppOutput::plcw), 0U);
    ASSERT_EQ(l.tx->fop.v_s, 2U);
    ASSERT_EQ(l.tx->fop.ve_s, 1U);

    rc::CmdLatch latch{};
    rc::cmd_latch_arm(latch, view_of(*l.tx), 0U);
    l.submit();      // the command (SEQ)
    l.submit(true);  // an Expedited SDU queued behind it

    EXPECT_GT(l.air(*l.tx, *l.rx, sc::CoppOutput::u_frame), 0U);  // Expedited goes first (SE1)
    ASSERT_EQ(l.tx->fop.last_send_kind, sc::FopPSend::expedited);
    drain_note(latch, *l.tx);
    EXPECT_FALSE(latch.ns_known);

    EXPECT_GT(l.air(*l.tx, *l.rx, sc::CoppOutput::u_frame), 0U);  // the command's new SEQ frame
    ASSERT_EQ(l.tx->fop.last_send_kind, sc::FopPSend::new_seq);
    drain_note(latch, *l.tx);
    EXPECT_TRUE(latch.ns_known);
    EXPECT_EQ(latch.ns, 2U);

    EXPECT_GT(l.air(*l.rx, *l.tx, sc::CoppOutput::plcw), 0U);  // PLCW N(R) = 3: SE2
    EXPECT_EQ(rc::cmd_latch_step(latch, view_of(*l.tx), 20U, kDisplayTimeoutMs).event,
              rc::CmdLatchEvent::kDeliveredLink);
}

TEST(CmdLatchFop, EncodeFailureAfterNsAssignedDoesNotStickTheLatch) {
    // Duke: the encode fails after FOP-P assigned N(S). The report still names
    // that N(S), so the latch learns it; the frame goes out later as a resend and
    // its PLCW delivers the command.
    Loop l;
    l.warm_up();
    rc::CmdLatch latch{};
    rc::cmd_latch_arm(latch, view_of(*l.tx), 0U);
    const uint8_t vs = l.tx->fop.v_s;
    l.submit();

    std::array<std::byte, 4> tiny{};
    // test stand-in for selection, PLCW first; not the 4.1.3.3 order
    EXPECT_FALSE(sc::coppBytesToSend(*l.tx, tiny, sc::CoppOutput::u_frame).has_value());
    drain_note(latch, *l.tx);  // the drain notes before its error check
    EXPECT_TRUE(latch.ns_known);
    EXPECT_EQ(latch.ns, vs);
    EXPECT_EQ(l.tx->fop.sent_n, 1U);

    EXPECT_GT(l.air(*l.tx, *l.rx, sc::CoppOutput::u_frame), 0U);  // SE1 resend of the same N(S)
    EXPECT_EQ(l.tx->fop.last_send_kind, sc::FopPSend::resend_seq);
    EXPECT_EQ(l.tx->fop.last_send_fsn, vs);
    EXPECT_GT(l.air(*l.rx, *l.tx, sc::CoppOutput::plcw), 0U);  // PLCW covers it: SE2
    const auto step = rc::cmd_latch_step(latch, view_of(*l.tx), 30U, kDisplayTimeoutMs);
    EXPECT_EQ(step.event, rc::CmdLatchEvent::kDeliveredLink);
    EXPECT_FALSE(latch.active);
}

TEST(ExecAckLatchTest, MatchesVehicleAckAfterPlcwDelivery) {
    rc::ExecAckLatch latch{};
    const float params[5] = {250.0F, 10.0F, 7.0F, 5.0F, 2.0F};
    latch.arm(3U, 400U, 1234U, params);
    EXPECT_TRUE(latch.valid);
    EXPECT_TRUE(latch.match_and_consume(3U, 400U));
    EXPECT_FALSE(latch.valid);
    EXPECT_EQ(latch.sent_ms, 1234U);
    EXPECT_FLOAT_EQ(latch.p[0], 250.0F);
    EXPECT_FLOAT_EQ(latch.p[4], 2.0F);
    // Duplicate ACK SDU is ignored after consumption.
    EXPECT_FALSE(latch.match_and_consume(3U, 400U));
}

TEST(ExecAckLatchTest, RejectsWrongSeqOrIdWithoutConsuming) {
    rc::ExecAckLatch latch{};
    const float params[5] = {1.0F, 0.0F, 0.0F, 0.0F, 0.0F};
    latch.arm(7U, 400U, 500U, params);
    EXPECT_FALSE(latch.match_and_consume(6U, 400U));
    EXPECT_TRUE(latch.valid);
    EXPECT_FALSE(latch.match_and_consume(7U, 401U));
    EXPECT_TRUE(latch.valid);
    EXPECT_TRUE(latch.match_and_consume(7U, 400U));
    EXPECT_FALSE(latch.valid);
}

TEST(ExecAckLatchTest, ClearedByNewCommand) {
    rc::ExecAckLatch latch{};
    const float params[5] = {};
    latch.arm(1U, 400U, 100U, params);
    latch.clear();
    EXPECT_FALSE(latch.valid);
    EXPECT_FALSE(latch.match_and_consume(1U, 400U));
}

TEST(ExecAckLatchTest, HandlesSetQueryAndTMinusCommands) {
    rc::ExecAckLatch latch{};
    const float set_params[5] = {500.0F, 10.0F, 7.0F, 5.0F, 14.0F};
    latch.arm(11U, 31011U, 2000U, set_params);
    EXPECT_FALSE(latch.match_and_consume(11U, 31012U));
    EXPECT_TRUE(latch.match_and_consume(11U, 31011U));
    EXPECT_FLOAT_EQ(latch.p[0], 500.0F);
    EXPECT_FLOAT_EQ(latch.p[1], 10.0F);
    EXPECT_FLOAT_EQ(latch.p[2], 7.0F);
    EXPECT_FLOAT_EQ(latch.p[3], 5.0F);
    EXPECT_FLOAT_EQ(latch.p[4], 14.0F);
    EXPECT_FALSE(latch.match_and_consume(11U, 31011U));

    const float qry_params[5] = {};
    latch.arm(12U, 31012U, 3000U, qry_params);
    EXPECT_TRUE(latch.match_and_consume(12U, 31012U));
    EXPECT_FALSE(latch.valid);

    const float tminus_params[5] = {0.0F, 15.0F, 0.0F, 0.0F, 0.0F};
    latch.arm(13U, 31013U, 4000U, tminus_params);
    EXPECT_TRUE(latch.match_and_consume(13U, 31013U));
    EXPECT_FLOAT_EQ(latch.p[1], 15.0F);
    EXPECT_FALSE(latch.valid);
}
