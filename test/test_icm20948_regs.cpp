// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
/**
 * @file test_icm20948_regs.cpp
 * @brief Host tests for ICM-20948 rate/filter/range register math (drivers/icm20948_regs.h)
 *
 * Tests:
 *   - Logger config: ±16 g / ±2000 dps, DLPFCFG 3, divider 4 -> 0x1F, 0x04, 0x00/0x04
 *   - Field decode round-trips every FS_SEL x DLPFCFG x FCHOICE
 *   - Reset value 0x01 decodes as DLPF on, cfg 0, FS 0 (flight default path)
 *   - 12-bit accel divider split, masking and range limit
 *   - ODR and sample period from the divider (1125 / (1 + div))
 */

#include <gtest/gtest.h>
#include "drivers/icm20948_regs.h"

using namespace icm20948_regs;

TEST(Icm20948Regs, LoggerConfigValues) {
    // DS-000189 §10.2 / §10.15: DLPFCFG 3 << 3 | FS 3 << 1 | FCHOICE 1.
    EXPECT_EQ(config_value(3U, true, 3U), 0x1FU);
    EXPECT_EQ(accel_div_msb(4U), 0x00U);
    EXPECT_EQ(accel_div_lsb(4U), 0x04U);
    EXPECT_EQ(odr_mhz(4U), 225000U);
    EXPECT_EQ(sample_period_us(4U), 4444U);
}

TEST(Icm20948Regs, FieldRoundTrip) {
    for (uint8_t fs = 0; fs <= kFsSelMax; ++fs) {
        for (uint8_t cfg = 0; cfg <= kDlpfCfgMax; ++cfg) {
            for (int en = 0; en < 2; ++en) {
                const uint8_t v = config_value(fs, en != 0, cfg);
                EXPECT_EQ(config_fs_sel(v), fs);
                EXPECT_EQ(config_dlpf_cfg(v), cfg);
                EXPECT_EQ(config_dlpf_enabled(v), en != 0);
                EXPECT_EQ(v & 0xC0U, 0U) << "reserved bits 7:6 must stay 0";
                EXPECT_TRUE(config_in_range(fs, cfg));
            }
        }
    }
}

TEST(Icm20948Regs, ResetValueIsFlightDefault) {
    EXPECT_EQ(config_fs_sel(kConfigResetValue), 0U);
    EXPECT_EQ(config_dlpf_cfg(kConfigResetValue), 0U);
    EXPECT_TRUE(config_dlpf_enabled(kConfigResetValue));
    // Flight RMW of FS only (±4 g / 500 dps) keeps FCHOICE and DLPFCFG 0.
    EXPECT_EQ(config_value(1U, true, 0U), 0x03U);
    EXPECT_EQ(odr_mhz(0U), 1125000U);
}

TEST(Icm20948Regs, AccelDividerSplit) {
    EXPECT_EQ(accel_div_msb(0x0FFFU), 0x0FU);
    EXPECT_EQ(accel_div_lsb(0x0FFFU), 0xFFU);
    EXPECT_EQ(accel_div_msb(0x0123U), 0x01U);
    EXPECT_EQ(accel_div_lsb(0x0123U), 0x23U);
    EXPECT_EQ(accel_div_from_regs(0x01U, 0x23U), 0x0123U);
    EXPECT_EQ(accel_div_from_regs(0xF1U, 0x23U), 0x0123U) << "reserved MSB bits ignored";
    for (uint16_t d = 0; d <= kAccelSmplrtDivMax; ++d) {
        ASSERT_EQ(accel_div_from_regs(accel_div_msb(d), accel_div_lsb(d)), d);
    }
    EXPECT_TRUE(accel_div_in_range(4095U));
    EXPECT_FALSE(accel_div_in_range(4096U));
}

TEST(Icm20948Regs, RangeChecks) {
    EXPECT_FALSE(config_in_range(4U, 0U));
    EXPECT_FALSE(config_in_range(0U, 8U));
}

TEST(Icm20948Regs, OdrTable) {
    EXPECT_EQ(odr_mhz(0U), 1125000U);
    EXPECT_EQ(odr_mhz(1U), 562500U);
    EXPECT_EQ(odr_mhz(10U), 102272U);
    EXPECT_EQ(odr_mhz(255U), 4394U);
    EXPECT_EQ(sample_period_us(0U), 888U);
    EXPECT_EQ(sample_period_us(255U), 227555U);
}
