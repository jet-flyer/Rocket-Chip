// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Host decode of radio HW PaConfig and PaDac. No SPI.

#include <gtest/gtest.h>

#include "drivers/sx1276_regs.h"

TEST(RadioPaDecode, DefaultDacFullByteIs2Dbm) {
    EXPECT_EQ(sx1276::decode_tx_power_dbm(0xF0U, 0x84U), 2);
}

TEST(RadioPaDecode, DefaultDacMaskedFieldIs2Dbm) {
    EXPECT_EQ(sx1276::decode_tx_power_dbm(0xF0U, 0x04U), 2);
}

TEST(RadioPaDecode, Plus20EncodingIs20Dbm) {
    EXPECT_EQ(sx1276::decode_tx_power_dbm(0xFFU, 0x87U), 20);
}

TEST(RadioPaDecode, Plus20DacOtherOutputIsUnverified) {
    EXPECT_EQ(sx1276::decode_tx_power_dbm(0xFAU, 0x87U), -2);
}

TEST(RadioPaDecode, BoostClearIsUnread) {
    EXPECT_EQ(sx1276::decode_tx_power_dbm(0x70U, 0x84U), -1);
}
