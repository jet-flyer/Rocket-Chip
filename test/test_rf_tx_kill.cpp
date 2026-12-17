// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Host tests for PIO2 SM3 autonomous RF TX kill watchdog (Stage 0.5A, K1.1/K1.4).

#include <gtest/gtest.h>

#include "safety/rf_tx_kill.h"

namespace {

class RfTxKillTest : public ::testing::Test {
protected:
    void SetUp() override {
        rc::rf_tx_kill_test_reset();
    }
};

TEST_F(RfTxKillTest, PowerCeilingMatchesRegulatoryBounds) {
    EXPECT_EQ(rc::rf_tx_kill_ceiling_ms(2), 10000U);
    EXPECT_EQ(rc::rf_tx_kill_ceiling_ms(17), 10000U);
    EXPECT_EQ(rc::rf_tx_kill_ceiling_ms(18), 100U);
    EXPECT_EQ(rc::rf_tx_kill_ceiling_ms(20), 100U);
}

TEST_F(RfTxKillTest, BudgetDoublesPlannedAndClampsWithoutOverflow) {
    EXPECT_EQ(rc::rf_tx_kill_compute_budget_ms(0U, 2), 1U);
    EXPECT_EQ(rc::rf_tx_kill_compute_budget_ms(1U, 2), 2U);
    EXPECT_EQ(rc::rf_tx_kill_compute_budget_ms(25U, 2), 50U);
    EXPECT_EQ(rc::rf_tx_kill_compute_budget_ms(500U, 17), 1000U);
    EXPECT_EQ(rc::rf_tx_kill_compute_budget_ms(6000U, 17), 10000U);
    EXPECT_EQ(rc::rf_tx_kill_compute_budget_ms(40U, 20), 80U);
    EXPECT_EQ(rc::rf_tx_kill_compute_budget_ms(60U, 20), 100U);
    EXPECT_EQ(rc::rf_tx_kill_compute_budget_ms(0xFFFFFFFFU, 2), 10000U);
    EXPECT_EQ(rc::rf_tx_kill_compute_budget_ms(0xFFFFFFFFU, 20), 100U);
}

TEST_F(RfTxKillTest, MsToPioTicksAt100kHz) {
    EXPECT_EQ(rc::rf_tx_kill_ms_to_pio_ticks(1U), 100U);
    EXPECT_EQ(rc::rf_tx_kill_ms_to_pio_ticks(50U), 5000U);
    EXPECT_EQ(rc::rf_tx_kill_ms_to_pio_ticks(100U), 10000U);
    EXPECT_EQ(rc::rf_tx_kill_ms_to_pio_ticks(10000U), 1000000U);
    EXPECT_EQ(rc::rf_tx_kill_ms_to_pio_ticks(0xFFFFFFFFU), 0xFFFFFFFFU);
}

TEST_F(RfTxKillTest, RejectsInvalidPinAndRequiresInitBeforeArm) {
    rc::rf_tx_kill_early_boot_reset(32U);
    EXPECT_EQ(rc::rf_tx_kill_test_early_boot_reset_count(), 0U);
    rc::rf_tx_kill_early_boot_reset(11U);
    EXPECT_EQ(rc::rf_tx_kill_test_early_boot_reset_count(), 1U);

    EXPECT_FALSE(rc::rf_tx_kill_is_initialized());
    EXPECT_FALSE(rc::rf_tx_kill_arm(25U, 2));
    EXPECT_FALSE(rc::rf_tx_kill_init(32U));
    EXPECT_TRUE(rc::rf_tx_kill_init(11U));
    EXPECT_TRUE(rc::rf_tx_kill_init(6U));
    EXPECT_TRUE(rc::rf_tx_kill_is_initialized());
}

TEST_F(RfTxKillTest, NormalDisarmClearsArmedWithoutFaultLatch) {
    ASSERT_TRUE(rc::rf_tx_kill_init(11U));
    ASSERT_TRUE(rc::rf_tx_kill_arm(250U, 2));
    EXPECT_TRUE(rc::rf_tx_kill_is_armed());
    EXPECT_EQ(rc::rf_tx_kill_test_last_ticks(), 50000U);
    EXPECT_EQ(rc::rf_tx_kill_test_arm_count(), 1U);

    rc::rf_tx_kill_disarm();
    EXPECT_FALSE(rc::rf_tx_kill_is_armed());
    EXPECT_FALSE(rc::rf_tx_kill_fired());
    EXPECT_EQ(rc::rf_tx_kill_test_disarm_count(), 1U);
}

TEST_F(RfTxKillTest, ExpiryLatchesFaultUntilCleared) {
    ASSERT_TRUE(rc::rf_tx_kill_init(6U));
    ASSERT_TRUE(rc::rf_tx_kill_arm(25U, 2));
    EXPECT_EQ(rc::rf_tx_kill_test_last_ticks(), 5000U);

    rc::rf_tx_kill_test_simulate_expiry();
    EXPECT_FALSE(rc::rf_tx_kill_is_armed());
    EXPECT_TRUE(rc::rf_tx_kill_fired());

    rc::rf_tx_kill_clear_fault();
    EXPECT_FALSE(rc::rf_tx_kill_fired());

    rc::rf_tx_kill_deinit();
    EXPECT_FALSE(rc::rf_tx_kill_is_initialized());
}

}  // namespace
