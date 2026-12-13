// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Item 3 phase 3.1: the byte pump consumes the radio's two top-edge signals
// (CCSDS 211.1-B-4 §3.2: CARRIER_ACQUIRED, SYMBOL_INLOCK_STATUS) instead of
// a software flag set only by decoded frames. Plan rows C2, C3, C4; X31.

#include <gtest/gtest.h>

#include <array>

#include "starcom_adapt/prox_link_session.h"
#include "starcom/ccsds/mac.h"
#include "starcom_enter_s50.h"

namespace {

using rc::radio_top::ModemSample;
using rc::starcom_adapt::BytePump;
using rc::starcom_adapt::pump_air_to_send;
using rc::starcom_adapt::pump_handle_air;
using rc::starcom_adapt::pump_radio_controls;
using rc::starcom_adapt::pump_init;
using rc::starcom_adapt::pump_mac_phy;
using rc::starcom_adapt::pump_note_modem_sample;
using rc::starcom_adapt::pump_poll_mac_notify;
using rc::starcom_adapt::pump_start_session;
using rc::starcom_adapt::pump_tick;
using starcom::ccsds::MacState;
using starcom::ccsds::Tick;

ModemSample detected() {
    ModemSample s{};
    s.carrier_seen = true;
    return s;
}

ModemSample synchronized() {
    ModemSample s{};
    s.lock_seen = true;
    return s;
}

ModemSample valid_header() {
    ModemSample s{};
    s.header_seen = true;
    return s;
}

void fresh(BytePump& p) {
    pump_init(p, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
}

// Responder after a hail, run to its first receive contact (S62), as in
// StarcomBytePump.TokenInS62IsE49. Returns the time reached.
Tick to_s62(BytePump& v) {
    fresh(v);
    pump_start_session(v, false, 0);
    starcom::ccsds::macOnHailReceived(v.mac, 1);
    (void)pump_poll_mac_notify(v);
    const Tick t_end = v.mac.mib.send_duration + 200;
    for (Tick t = 10; t <= t_end; t += 10) {
        pump_tick(v, t);
        std::array<std::byte, 255> dump{};
        (void)pump_air_to_send(v, dump);
        if (pump_mac_phy(v).receive && v.mac.state == MacState::s62) {
            return t;
        }
    }
    return 0;
}

}  // namespace

// C2: RegModemStat bit 0 sets CARRIER_ACQUIRED and not SYMBOL_INLOCK_STATUS.
TEST(StarcomTopEdgeSignals, SignalDetectedSetsCarrierOnly) {
    static BytePump p{};
    fresh(p);
    pump_note_modem_sample(p, detected(), 100);
    EXPECT_TRUE(p.mac.carrier_acquired);
    EXPECT_FALSE(p.mac.symbol_inlock);
}

// C3: bit 1 sets both (carrier comes before symbol lock).
TEST(StarcomTopEdgeSignals, SignalSynchronizedSetsBoth) {
    static BytePump p{};
    fresh(p);
    pump_note_modem_sample(p, synchronized(), 100);
    EXPECT_TRUE(p.mac.carrier_acquired);
    EXPECT_TRUE(p.mac.symbol_inlock);
}

// C3 fallback: ValidHeader sets both.
TEST(StarcomTopEdgeSignals, ValidHeaderSetsBoth) {
    static BytePump p{};
    fresh(p);
    pump_note_modem_sample(p, valid_header(), 100);
    EXPECT_TRUE(p.mac.carrier_acquired);
    EXPECT_TRUE(p.mac.symbol_inlock);
}

// C4 and X31: after Tail_Idle_Duration with no evidence both signals go
// false. Before 3.1 SYMBOL_INLOCK_STATUS was never set false.
TEST(StarcomTopEdgeSignals, BothFallAfterTailIdle) {
    static BytePump p{};
    fresh(p);
    const Tick hold = p.mac.mib.tail_idle_duration;
    ASSERT_GT(hold, 0U);
    pump_note_modem_sample(p, synchronized(), 100);
    pump_tick(p, 100 + hold - 1);
    EXPECT_TRUE(p.mac.carrier_acquired);
    EXPECT_TRUE(p.mac.symbol_inlock);
    pump_tick(p, 100 + hold);
    EXPECT_FALSE(p.mac.carrier_acquired);
    EXPECT_FALSE(p.mac.symbol_inlock);
}

// Bit 0 polls keep the carrier while symbol lock times out.
TEST(StarcomTopEdgeSignals, CarrierHeldLockDrops) {
    static BytePump p{};
    fresh(p);
    const Tick hold = p.mac.mib.tail_idle_duration;
    pump_note_modem_sample(p, synchronized(), 100);
    pump_note_modem_sample(p, detected(), 100 + hold - 1);
    pump_tick(p, 100 + hold);
    EXPECT_TRUE(p.mac.carrier_acquired);
    EXPECT_FALSE(p.mac.symbol_inlock);
}

// pump_init starts a new session with both signals false, even if the
// radio had carrier just before.
TEST(StarcomTopEdgeSignals, InitClearsSignals) {
    static BytePump p{};
    fresh(p);
    pump_note_modem_sample(p, synchronized(), 100);
    fresh(p);
    EXPECT_FALSE(p.mac.carrier_acquired);
    EXPECT_FALSE(p.mac.symbol_inlock);
    EXPECT_FALSE(p.phy.out.carrier_acquired);
    pump_tick(p, 105);
    EXPECT_FALSE(p.mac.carrier_acquired);
}

// 211.0 Table 6-10 E47: carrier from the modem poll alone (no decoded frame
// yet) takes S62 to S61.
TEST(StarcomTopEdgeSignals, ModemCarrierInS62IsE47) {
    static BytePump v{};
    const Tick t = to_s62(v);
    ASSERT_EQ(v.mac.state, MacState::s62);
    pump_note_modem_sample(v, detected(), t + 1);
    EXPECT_EQ(v.mac.state, MacState::s61);
}

// E45: carrier still there when Receive_Duration ends keeps S61.
// E50: no carrier when it ends takes the turn (S51).
TEST(StarcomTopEdgeSignals, ReceiveDurationEndE45ThenE50) {
    static BytePump v{};
    const Tick t0 = to_s62(v);
    ASSERT_EQ(v.mac.state, MacState::s62);
    pump_note_modem_sample(v, detected(), t0 + 1);
    ASSERT_EQ(v.mac.state, MacState::s61);
    const Tick rd = v.mac.mib.receive_duration;
    bool saw_e45 = false;
    for (Tick t = t0 + 2; t <= t0 + rd + 20; ++t) {
        pump_note_modem_sample(v, detected(), t);
        pump_tick(v, t);
        if (pump_poll_mac_notify(v) ==
            starcom::ccsds::MacNotify::no_data_this_contact) {
            saw_e45 = true;
        }
        ASSERT_EQ(v.mac.state, MacState::s61) << "t=" << t;
    }
    EXPECT_TRUE(saw_e45);
    const Tick t1 = t0 + rd + 20;
    for (Tick t = t1 + 1; t <= t1 + rd + 20; ++t) {
        pump_tick(v, t);
        if (v.mac.state != MacState::s61) {
            break;
        }
    }
    EXPECT_FALSE(v.mac.carrier_acquired);
    EXPECT_NE(v.mac.state, MacState::s61);
}

// One clock: a decoded frame carries no time, so it is stamped on the phy
// clock (the newest caller time), not on mac.last_now, which is one tick old.
// Stamped on last_now, the frame's evidence would be timed out at once.
TEST(StarcomTopEdgeSignals, FrameStampedOnPhyClock) {
    static BytePump station{};
    static BytePump vehicle{};
    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    enter_s50(station);  // a send contact for the station (S50, PERSISTENCE false)
    fresh(vehicle);
    station.copp.sys.need_plcw = true;
    std::array<std::byte, 255> wire{};
    const auto n = pump_air_to_send(station, wire);
    ASSERT_TRUE(n.has_value());
    ASSERT_GT(*n, 0U);

    const Tick hold = vehicle.mac.mib.tail_idle_duration;
    ASSERT_GT(hold, 0U);
    pump_tick(vehicle, 1000);
    ASSERT_EQ(vehicle.mac.last_now, 1000U);
    pump_note_modem_sample(vehicle, ModemSample{}, 1000 + hold);  // a later poll
    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *n));
    EXPECT_EQ(vehicle.phy.last_carrier_ms, 1000 + hold);
    pump_tick(vehicle, 1000 + (2 * hold) - 1);
    EXPECT_TRUE(vehicle.mac.carrier_acquired);
    EXPECT_TRUE(vehicle.phy.out.carrier_acquired);
}

// The phy clock never runs back: an older time is read as the newest one.
TEST(StarcomTopEdgeSignals, PhyClockNeverRunsBack) {
    static BytePump p{};
    fresh(p);
    pump_note_modem_sample(p, ModemSample{}, 2000);
    pump_note_modem_sample(p, detected(), 1990);
    EXPECT_EQ(p.phy_now, 2000U);
    EXPECT_EQ(p.phy.last_carrier_ms, 2000U);
}

// Receive counts from the radio add to this contact. Counts alone are not
// evidence. pump_init (a boot) ends the contact and keeps its counts in
// last_contact. A retune keeps the session (W6): pump_on_phy_applied rolls
// the counts the same way but leaves the signals (PhyAppliedRollsContactKeepsSession).
TEST(StarcomTopEdgeSignals, ContactCountsKeptAcrossReinit) {
    static BytePump p{};
    fresh(p);
    ModemSample counts{};
    counts.header_count = 3U;
    counts.packet_count = 2U;
    pump_note_modem_sample(p, counts, 100);
    EXPECT_FALSE(p.mac.carrier_acquired);
    ModemSample more = synchronized();
    more.header_count = 1U;
    pump_note_modem_sample(p, more, 110);
    EXPECT_EQ(p.phy.contact.headers, 4U);
    EXPECT_EQ(p.phy.contact.packets, 2U);

    fresh(p);
    EXPECT_EQ(p.phy.last_contact.headers, 4U);
    EXPECT_EQ(p.phy.last_contact.packets, 2U);
    EXPECT_EQ(p.phy.contact.headers, 0U);
    EXPECT_FALSE(p.mac.carrier_acquired);
}

// The radio's four controls are read from the MAC at the call. A new session
// (pump_init, a boot) makes the MAC inactive, and a MacPhy saved before it
// would still say receive in MODE active. A retune keeps the session (W6).
TEST(StarcomTopEdgeSignals, RadioControlsReadAfterReinit) {
    static BytePump v{};
    (void)to_s62(v);
    ASSERT_EQ(v.mac.state, MacState::s62);
    const auto saved = pump_mac_phy(v);
    ASSERT_TRUE(saved.receive);
    rc::radio_top::Controls c = pump_radio_controls(v);
    EXPECT_EQ(c.mode, rc::radio_top::Mode::active);
    EXPECT_EQ(c.transmit, saved.transmit);
    EXPECT_EQ(c.modulation, saved.modulation);
    EXPECT_TRUE(rc::radio_top::receiver_on(c));

    fresh(v);  // a new session, as at boot

    c = pump_radio_controls(v);
    EXPECT_EQ(c.mode, rc::radio_top::Mode::inactive);
    EXPECT_EQ(c.transmit, pump_mac_phy(v).transmit);
    EXPECT_FALSE(rc::radio_top::receiver_on(c));
}
