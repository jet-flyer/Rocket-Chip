// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Host unit tests for PIO2 backup deployment timers (R-39 3a-3c).

#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include "safety/pio_backup_timer.h"

namespace {

constexpr rc::OptionalParam<float> kDisabled{false, 0.0F};

constexpr rc::OptionalParam<float> enabled_s(float s) {
    return rc::OptionalParam<float>{true, s};
}

class PioBackupTimerTest : public ::testing::Test {
protected:
    void SetUp() override {
        rc::pio_backup_timer_host_reset();
    }
};

// R-39 (3a): arm ONLY on launch (kBoost), never while armed on pad (kArmed);
// disarm on any return to kIdle (DISARM, auto-DISARM, timeout, RESET) or kLanded.
TEST_F(PioBackupTimerTest, PhasePolicyArmsOnlyOnBoostAndDisarmsOnIdleOrLanded) {
    EXPECT_FALSE(rc::pio_backup_should_arm_on_phase(rc::FlightPhase::kIdle));
    EXPECT_FALSE(rc::pio_backup_should_arm_on_phase(rc::FlightPhase::kArmed));
    EXPECT_TRUE(rc::pio_backup_should_arm_on_phase(rc::FlightPhase::kBoost));
    EXPECT_FALSE(rc::pio_backup_should_arm_on_phase(rc::FlightPhase::kCoast));
    EXPECT_FALSE(rc::pio_backup_should_arm_on_phase(rc::FlightPhase::kDrogueDescent));
    EXPECT_FALSE(rc::pio_backup_should_arm_on_phase(rc::FlightPhase::kMainDescent));
    EXPECT_FALSE(rc::pio_backup_should_arm_on_phase(rc::FlightPhase::kLanded));
    EXPECT_FALSE(rc::pio_backup_should_arm_on_phase(rc::FlightPhase::kAbort));

    EXPECT_TRUE(rc::pio_backup_should_disarm_on_phase(rc::FlightPhase::kIdle));
    EXPECT_TRUE(rc::pio_backup_should_disarm_on_phase(rc::FlightPhase::kLanded));
    EXPECT_FALSE(rc::pio_backup_should_disarm_on_phase(rc::FlightPhase::kArmed));
    EXPECT_FALSE(rc::pio_backup_should_disarm_on_phase(rc::FlightPhase::kBoost));
    EXPECT_FALSE(rc::pio_backup_should_disarm_on_phase(rc::FlightPhase::kCoast));
    EXPECT_FALSE(rc::pio_backup_should_disarm_on_phase(rc::FlightPhase::kDrogueDescent));
    EXPECT_FALSE(rc::pio_backup_should_disarm_on_phase(rc::FlightPhase::kMainDescent));
}

// R-39 (3b): exact 200 ms pulse ticks at 1 MHz and safe timeout conversion.
TEST_F(PioBackupTimerTest, PulseDurationAndTimeoutConversionAreExact) {
    EXPECT_EQ(rc::kPioBackupSmClockHz, 1000000U);
    EXPECT_EQ(rc::kPioBackupPulseUs, 200000U);
    EXPECT_EQ(rc::kPioBackupPulseTicks, 199999U);

    EXPECT_EQ(rc::pio_backup_timeout_to_ticks(kDisabled), 0U);
    EXPECT_EQ(rc::pio_backup_timeout_to_ticks(enabled_s(0.0F)), 0U);
    EXPECT_EQ(rc::pio_backup_timeout_to_ticks(enabled_s(-5.0F)), 0U);
    EXPECT_EQ(rc::pio_backup_timeout_to_ticks(
                  enabled_s(std::numeric_limits<float>::quiet_NaN())),
              0U);
    EXPECT_EQ(rc::pio_backup_timeout_to_ticks(
                  enabled_s(std::numeric_limits<float>::infinity())),
              0U);

    EXPECT_EQ(rc::pio_backup_timeout_to_ticks(enabled_s(15.0F)), 14999999U);
    EXPECT_EQ(rc::pio_backup_timeout_to_ticks(enabled_s(45.0F)), 44999999U);
    EXPECT_EQ(rc::pio_backup_timeout_to_ticks(enabled_s(1e-7F)), 1U);
    EXPECT_EQ(rc::pio_backup_timeout_to_ticks(enabled_s(10000.0F)),
              std::numeric_limits<uint32_t>::max());
}

// R-39 (3c): per-SM latched fire detection survives polling until cleared.
TEST_F(PioBackupTimerTest, FiredLatchPersistsAcrossPollsAndClearsOnDisarmOrRearm) {
    ASSERT_TRUE(rc::pio_backup_timer_init(12U, 13U));

    rc::pio_backup_timer_arm(enabled_s(15.0F), enabled_s(45.0F));
    EXPECT_TRUE(rc::pio_backup_timer_armed(rc::BackupTimerId::kDrogue));
    EXPECT_TRUE(rc::pio_backup_timer_armed(rc::BackupTimerId::kMain));
    EXPECT_EQ(rc::pio_backup_timer_host_last_countdown(rc::BackupTimerId::kDrogue), 14999999U);
    EXPECT_EQ(rc::pio_backup_timer_host_last_pulse_ticks(rc::BackupTimerId::kDrogue), 199999U);
    EXPECT_EQ(rc::pio_backup_timer_host_last_countdown(rc::BackupTimerId::kMain), 44999999U);
    EXPECT_EQ(rc::pio_backup_timer_host_last_pulse_ticks(rc::BackupTimerId::kMain), 199999U);

    rc::pio_backup_timer_host_simulate_fire(rc::BackupTimerId::kDrogue);
    EXPECT_FALSE(rc::pio_backup_timer_armed(rc::BackupTimerId::kDrogue));
    EXPECT_TRUE(rc::pio_backup_timer_fired(rc::BackupTimerId::kDrogue));
    EXPECT_TRUE(rc::pio_backup_timer_fired(rc::BackupTimerId::kDrogue));  // Latched
    EXPECT_FALSE(rc::pio_backup_timer_fired(rc::BackupTimerId::kMain));
    EXPECT_TRUE(rc::pio_backup_timer_armed(rc::BackupTimerId::kMain));

    rc::pio_backup_timer_cancel(rc::BackupTimerId::kMain);
    EXPECT_FALSE(rc::pio_backup_timer_armed(rc::BackupTimerId::kMain));
    EXPECT_TRUE(rc::pio_backup_timer_fired(rc::BackupTimerId::kDrogue));

    rc::pio_backup_timer_disarm();
    EXPECT_FALSE(rc::pio_backup_timer_fired(rc::BackupTimerId::kDrogue));
    EXPECT_FALSE(rc::pio_backup_timer_fired(rc::BackupTimerId::kMain));
}

TEST_F(PioBackupTimerTest, DisabledPinOrParamDoesNotArm) {
    ASSERT_TRUE(rc::pio_backup_timer_init(0xFFU, 13U));
    rc::pio_backup_timer_arm(enabled_s(15.0F), kDisabled);
    EXPECT_FALSE(rc::pio_backup_timer_armed(rc::BackupTimerId::kDrogue));
    EXPECT_FALSE(rc::pio_backup_timer_armed(rc::BackupTimerId::kMain));
}

}  // namespace
