// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Host tests for station late-join PHY scan (RC consumer).

#include <gtest/gtest.h>
#include "safety/station_phy_scan.h"

using namespace rc;

TEST(StationPhyScan, UniquePhysAreTableBwSet) {
    EXPECT_EQ(kPhyScanCount, 5);
    EXPECT_EQ(phy_scan_key(0).bw_khz, 125);
    EXPECT_EQ(phy_scan_key(1).bw_khz, 250);
    EXPECT_EQ(phy_scan_key(2).bw_khz, 500);
    EXPECT_EQ(phy_scan_key(2).sf, 7);
    EXPECT_EQ(phy_scan_key(3).bw_khz, 500);
    EXPECT_EQ(phy_scan_key(3).sf, 8);
    EXPECT_EQ(phy_scan_key(3).cr, 5);
    EXPECT_EQ(phy_scan_key(4).bw_khz, 500);
    EXPECT_EQ(phy_scan_key(4).sf, 9);
    EXPECT_EQ(phy_scan_key(4).cr, 5);
    EXPECT_EQ(phy_scan_key(0).sf, 7);
    EXPECT_EQ(phy_scan_key(0).cr, 5);
}

TEST(StationPhyScan, DwellIsThreeSlowestNavPeriods) {
    EXPECT_EQ(phy_scan_slowest_nav_hz(), 2);
    EXPECT_EQ(kPhyScanDwellMs, 1500U);
}

TEST(StationPhyScan, StartsAtZeroWhenEnteringAcq) {
    PhyScan s{};
    EXPECT_TRUE(phy_scan_tick(s, true, 0));
    EXPECT_TRUE(s.running);
    EXPECT_EQ(s.idx, 0);
}

TEST(StationPhyScan, DoesNotAdvanceInsideDwell) {
    PhyScan s{};
    ASSERT_TRUE(phy_scan_tick(s, true, 100));
    EXPECT_FALSE(phy_scan_tick(s, true, 100 + kPhyScanDwellMs - 1));
    EXPECT_EQ(s.idx, 0);
}

TEST(StationPhyScan, AdvancesAndWrapsAfterDwell) {
    PhyScan s{};
    ASSERT_TRUE(phy_scan_tick(s, true, 0));
    EXPECT_TRUE(phy_scan_tick(s, true, kPhyScanDwellMs));
    EXPECT_EQ(s.idx, 1);
    EXPECT_TRUE(phy_scan_tick(s, true, 2 * kPhyScanDwellMs));
    EXPECT_EQ(s.idx, 2);
    EXPECT_TRUE(phy_scan_tick(s, true, 3 * kPhyScanDwellMs));
    EXPECT_EQ(s.idx, 3);
    EXPECT_TRUE(phy_scan_tick(s, true, 4 * kPhyScanDwellMs));
    EXPECT_EQ(s.idx, 4);
    EXPECT_TRUE(phy_scan_tick(s, true, 5 * kPhyScanDwellMs));
    EXPECT_EQ(s.idx, 0);
}

TEST(StationPhyScan, StopsWhenNotAcq) {
    PhyScan s{};
    ASSERT_TRUE(phy_scan_tick(s, true, 0));
    EXPECT_FALSE(phy_scan_tick(s, false, kPhyScanDwellMs));
    EXPECT_FALSE(s.running);
}
