// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Test-only fixture shared by the Starcom pump tests (R-63 C2, plan rev 6c).

#ifndef ROCKETCHIP_TEST_STARCOM_ENTER_S50_H
#define ROCKETCHIP_TEST_STARCOM_ENTER_S50_H

#include <gtest/gtest.h>

#include "starcom_adapt/prox_link_session.h"
#include "starcom/ccsds/mac.h"

// A send contact for the host loop: start the session and take the hail as the responder (responder-only), and tick in
// 10 ms steps until S50 with PERSISTENCE false. This is the item 3 fixture (enter_s50_with_one_unacked) without its
// submit. The test runs pump_init first, so it picks the SCIDs. pump_start_session runs enterS1, which runs
// coppStartSession (RE0, SE0), so SDUs are submitted after this fixture, and no pump_tick follows it.
inline void enter_s50(rc::starcom_adapt::BytePump& p) {
    rc::starcom_adapt::pump_start_session(p, false, 0);
    starcom::ccsds::macOnHailReceived(p.mac, 1);
    EXPECT_EQ(rc::starcom_adapt::pump_poll_mac_notify(p), starcom::ccsds::MacNotify::hail_ok);
    bool in_s50 = false;
    for (starcom::ccsds::Tick t = 10; t <= 400 && !in_s50; t += 10) {
        rc::starcom_adapt::pump_tick(p, t);
        (void)rc::starcom_adapt::pump_poll_mac_notify(p);
        in_s50 = p.mac.state == starcom::ccsds::MacState::s50 && !p.mac.persistence;
    }
    EXPECT_TRUE(in_s50);
}

#endif  // ROCKETCHIP_TEST_STARCOM_ENTER_S50_H
