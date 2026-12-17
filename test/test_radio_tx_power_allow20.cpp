// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Host check of RC_SX1276_ALLOW_20DBM / RC_RFM95_ALLOW_20DBM.

#include <gtest/gtest.h>

#include "drivers/sx1276_regs.h"

TEST(RadioTxPowerAllow20, CompileFlagRaisesInitOptIn) {
    EXPECT_TRUE(sx1276::kSx1276Allow20DbmDefault);
}
