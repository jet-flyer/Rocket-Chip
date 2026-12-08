// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Item 3 phase 3.1: radio top edge, CCSDS 211.1-B-4 §3.2.
// Table 3-2 (transmitter), Table 3-3 (receiver), and the LoRa stand-ins for
// CARRIER_ACQUIRED and SYMBOL_INLOCK_STATUS (plan rows C2, C3, C4, C6).

#include <gtest/gtest.h>

#include "rocketchip/radio_top_edge.h"

namespace {

using rc::radio_top::Controls;
using rc::radio_top::Duplex;
using rc::radio_top::Mode;
using rc::radio_top::ModemSample;
using rc::radio_top::SignalTracker;
using rc::radio_top::TxState;

Controls make(Mode m, Duplex d, bool transmit, bool modulation) {
    Controls c{};
    c.mode = m;
    c.duplex = d;
    c.transmit = transmit;
    c.modulation = modulation;
    return c;
}

constexpr Mode kNotInactive[] = {Mode::connecting_l, Mode::connecting_t,
                                 Mode::active};
constexpr Duplex kAllDuplex[] = {Duplex::full, Duplex::half,
                                 Duplex::simplex_transmit,
                                 Duplex::simplex_receive};

}  // namespace

// A value-initialized Controls is MODE inactive: both ends off.
TEST(RadioTopEdge, ZeroedControlsAreInactive) {
    const Controls c{};
    EXPECT_EQ(c.mode, Mode::inactive);
    EXPECT_EQ(rc::radio_top::transmitter_state(c), TxState::off);
    EXPECT_FALSE(rc::radio_top::receiver_on(c));
}

// Table 3-2 row 1: MODE inactive, transmitter off for any other value.
TEST(RadioTopEdge, Table32InactiveIsOff) {
    for (Duplex d : kAllDuplex) {
        for (int t = 0; t < 2; ++t) {
            for (int m = 0; m < 2; ++m) {
                EXPECT_EQ(rc::radio_top::transmitter_state(
                              make(Mode::inactive, d, t != 0, m != 0)),
                          TxState::off);
            }
        }
    }
}

// Table 3-2 rows 2 to 4, for every MODE except inactive.
TEST(RadioTopEdge, Table32ActiveRows) {
    for (Mode mode : kNotInactive) {
        EXPECT_EQ(rc::radio_top::transmitter_state(
                      make(mode, Duplex::half, false, true)),
                  TxState::off);
        EXPECT_EQ(rc::radio_top::transmitter_state(
                      make(mode, Duplex::half, false, false)),
                  TxState::off);
        EXPECT_EQ(rc::radio_top::transmitter_state(
                      make(mode, Duplex::half, true, false)),
                  TxState::carrier_only);
        EXPECT_EQ(rc::radio_top::transmitter_state(
                      make(mode, Duplex::half, true, true)),
                  TxState::modulated);
    }
}

// Table 3-3, every row.
TEST(RadioTopEdge, Table33Rows) {
    for (Duplex d : kAllDuplex) {
        EXPECT_FALSE(rc::radio_top::receiver_on(make(Mode::inactive, d, false, false)));
        EXPECT_FALSE(rc::radio_top::receiver_on(make(Mode::inactive, d, true, true)));
    }
    for (Mode mode : kNotInactive) {
        for (int t = 0; t < 2; ++t) {
            EXPECT_TRUE(rc::radio_top::receiver_on(make(mode, Duplex::full, t != 0, true)));
            EXPECT_TRUE(rc::radio_top::receiver_on(
                make(mode, Duplex::simplex_receive, t != 0, true)));
            EXPECT_FALSE(rc::radio_top::receiver_on(
                make(mode, Duplex::simplex_transmit, t != 0, true)));
        }
        EXPECT_FALSE(rc::radio_top::receiver_on(make(mode, Duplex::half, true, true)));
        EXPECT_TRUE(rc::radio_top::receiver_on(make(mode, Duplex::half, false, false)));
    }
}

// C6: only the carrier-only state is outside what LoRa can radiate.
TEST(RadioTopEdge, LoraRefusesOnlyCarrierOnly) {
    EXPECT_FALSE(rc::radio_top::lora_supports(make(Mode::active, Duplex::half, true, false)));
    EXPECT_TRUE(rc::radio_top::lora_supports(make(Mode::active, Duplex::half, true, true)));
    EXPECT_TRUE(rc::radio_top::lora_supports(make(Mode::active, Duplex::half, false, false)));
    EXPECT_TRUE(rc::radio_top::lora_supports(make(Mode::inactive, Duplex::half, true, false)));
}

// C2: RegModemStat bit 0 alone is carrier, not symbol lock.
TEST(RadioTopEdge, SignalDetectedIsCarrierOnly) {
    SignalTracker t{};
    ModemSample s{};
    s.carrier_seen = true;
    rc::radio_top::tracker_note(t, s, 100U);
    EXPECT_TRUE(t.out.carrier_acquired);
    EXPECT_FALSE(t.out.symbol_inlock);
}

// C3: bit 1 is symbol lock, and carrier comes with it (211.1-B-4 §3.2).
TEST(RadioTopEdge, SignalSynchronizedIsLockAndCarrier) {
    SignalTracker t{};
    ModemSample s{};
    s.lock_seen = true;
    rc::radio_top::tracker_note(t, s, 100U);
    EXPECT_TRUE(t.out.carrier_acquired);
    EXPECT_TRUE(t.out.symbol_inlock);
}

// C3 fallback: ValidHeader sets lock when the bit 1 poll missed it.
TEST(RadioTopEdge, ValidHeaderIsLockFallback) {
    SignalTracker t{};
    ModemSample s{};
    s.header_seen = true;
    rc::radio_top::tracker_note(t, s, 100U);
    EXPECT_TRUE(t.out.carrier_acquired);
    EXPECT_TRUE(t.out.symbol_inlock);
}

// A decoded frame (RxDone) proves both signals.
TEST(RadioTopEdge, RxDoneIsLockAndCarrier) {
    SignalTracker t{};
    ModemSample s{};
    s.packet_ok = true;
    rc::radio_top::tracker_note(t, s, 100U);
    EXPECT_TRUE(t.out.carrier_acquired);
    EXPECT_TRUE(t.out.symbol_inlock);
}

// No evidence changes nothing.
TEST(RadioTopEdge, EmptySampleChangesNothing) {
    SignalTracker t{};
    rc::radio_top::tracker_note(t, ModemSample{}, 100U);
    EXPECT_FALSE(t.out.carrier_acquired);
    EXPECT_FALSE(t.out.symbol_inlock);
}

// C4: carrier loss is a timeout (211.1-B-4 §3.2.3.3.2: false when not in lock).
TEST(RadioTopEdge, CarrierLossIsTimeout) {
    SignalTracker t{};
    ModemSample s{};
    s.lock_seen = true;
    rc::radio_top::tracker_note(t, s, 100U);
    rc::radio_top::tracker_tick(t, 109U, 10U);
    EXPECT_TRUE(t.out.carrier_acquired);
    EXPECT_TRUE(t.out.symbol_inlock);
    rc::radio_top::tracker_tick(t, 110U, 10U);
    EXPECT_FALSE(t.out.carrier_acquired);
    EXPECT_FALSE(t.out.symbol_inlock);
}

// Lock times out on its own while bit 0 keeps the carrier.
TEST(RadioTopEdge, LockTimesOutWhileCarrierStays) {
    SignalTracker t{};
    ModemSample lock{};
    lock.lock_seen = true;
    ModemSample carrier{};
    carrier.carrier_seen = true;
    rc::radio_top::tracker_note(t, lock, 100U);
    rc::radio_top::tracker_note(t, carrier, 108U);
    rc::radio_top::tracker_tick(t, 112U, 10U);
    EXPECT_TRUE(t.out.carrier_acquired);
    EXPECT_FALSE(t.out.symbol_inlock);
    rc::radio_top::tracker_tick(t, 118U, 10U);
    EXPECT_FALSE(t.out.carrier_acquired);
}

// SYMBOL_INLOCK_STATUS is never true while CARRIER_ACQUIRED is false.
TEST(RadioTopEdge, LockNeverWithoutCarrier) {
    SignalTracker t{};
    t.out.symbol_inlock = true;  // a state no note can make
    t.last_lock_ms = 100U;
    rc::radio_top::tracker_tick(t, 101U, 10U);
    EXPECT_FALSE(t.out.carrier_acquired);
    EXPECT_FALSE(t.out.symbol_inlock);
}

// A timeout of 0 does not make the signals stick.
TEST(RadioTopEdge, ZeroTimeoutIsOneMs) {
    SignalTracker t{};
    ModemSample s{};
    s.carrier_seen = true;
    rc::radio_top::tracker_note(t, s, 100U);
    rc::radio_top::tracker_tick(t, 100U, 0U);
    EXPECT_TRUE(t.out.carrier_acquired);
    rc::radio_top::tracker_tick(t, 101U, 0U);
    EXPECT_FALSE(t.out.carrier_acquired);
}

// Samples between two reads are OR-ed, so a short preamble is not lost.
TEST(RadioTopEdge, MergeKeepsEveryBit) {
    ModemSample a{};
    a.carrier_seen = true;
    ModemSample b{};
    b.header_seen = true;
    const ModemSample m = rc::radio_top::merge(a, b);
    EXPECT_TRUE(m.carrier_seen);
    EXPECT_FALSE(m.lock_seen);
    EXPECT_TRUE(m.header_seen);
    EXPECT_FALSE(m.packet_ok);
}

// Counts between two reads are added, and stop at the top instead of wrapping.
TEST(RadioTopEdge, MergeAddsCountsAndSaturates) {
    ModemSample a{};
    a.header_count = 3U;
    a.packet_count = UINT32_MAX - 1U;
    ModemSample b{};
    b.header_count = 4U;
    b.packet_count = 5U;
    const ModemSample m = rc::radio_top::merge(a, b);
    EXPECT_EQ(m.header_count, 7U);
    EXPECT_EQ(m.packet_count, UINT32_MAX);
}

// Counts are bookkeeping, not evidence: the driver can hand on counts it
// folded before a send or a retune, so they may be late.
TEST(RadioTopEdge, CountsAloneAreNotEvidence) {
    ModemSample s{};
    s.header_count = 2U;
    s.packet_count = 2U;
    EXPECT_FALSE(rc::radio_top::carrier_evidence(s));
    EXPECT_FALSE(rc::radio_top::lock_evidence(s));
    SignalTracker t{};
    rc::radio_top::tracker_note(t, s, 100U);
    EXPECT_FALSE(t.out.carrier_acquired);
    EXPECT_EQ(t.contact.headers, 2U);
    EXPECT_EQ(t.contact.packets, 2U);
}

// Per-contact counts add up note by note; closing the contact keeps them in
// last_contact and starts the next contact, and both signals, clear.
// W6. A retune inside the session rolls the counts to last_contact and keeps
// both signals, with their evidence times, so C4 still times them out.
TEST(RadioTopEdge, RollContactKeepsSignals) {
    SignalTracker t{};
    ModemSample s{};
    s.lock_seen = true;
    s.header_count = 2U;
    s.packet_count = 1U;
    rc::radio_top::tracker_note(t, s, 100U);
    rc::radio_top::tracker_note(t, s, 105U);
    ASSERT_TRUE(t.out.carrier_acquired);
    ASSERT_TRUE(t.out.symbol_inlock);
    rc::radio_top::tracker_roll_contact(t);
    EXPECT_EQ(t.last_contact.headers, 4U);
    EXPECT_EQ(t.last_contact.packets, 2U);
    EXPECT_EQ(t.contact.headers, 0U);
    EXPECT_EQ(t.contact.packets, 0U);
    EXPECT_TRUE(t.out.carrier_acquired);
    EXPECT_TRUE(t.out.symbol_inlock);
    EXPECT_EQ(t.last_carrier_ms, 105U);
    EXPECT_EQ(t.last_lock_ms, 105U);
}

TEST(RadioTopEdge, CloseContactKeepsItsCounts) {
    SignalTracker t{};
    ModemSample s{};
    s.lock_seen = true;
    s.header_count = 2U;
    s.packet_count = 1U;
    rc::radio_top::tracker_note(t, s, 100U);
    rc::radio_top::tracker_note(t, s, 105U);
    EXPECT_EQ(t.contact.headers, 4U);
    EXPECT_EQ(t.contact.packets, 2U);
    rc::radio_top::tracker_close_contact(t);
    EXPECT_EQ(t.last_contact.headers, 4U);
    EXPECT_EQ(t.last_contact.packets, 2U);
    EXPECT_EQ(t.contact.headers, 0U);
    EXPECT_EQ(t.contact.packets, 0U);
    EXPECT_FALSE(t.out.carrier_acquired);
    EXPECT_FALSE(t.out.symbol_inlock);
    rc::radio_top::tracker_close_contact(t);  // an empty contact
    EXPECT_EQ(t.last_contact.headers, 0U);
}
