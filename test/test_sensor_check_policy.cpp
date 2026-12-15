// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Boot hardware check policy tests for expected/required sensors from
// scripts/ci/board_profiles.json (R-36).

#include <gtest/gtest.h>

#include "rocketchip/board_expected_hw_gen.h"
#include "rocketchip/sensor_check_policy.h"

using rc::BoardExpectedHw;
using rc::SensorCheck;
using rc::SensorExpectation;
using rc::sensor_boot_check;

TEST(SensorCheckPolicy, RequiredSensorFailsEvenWhenUnattempted) {
    EXPECT_EQ(sensor_boot_check(SensorExpectation::kRequired, false, false),
              SensorCheck::kFail);
    EXPECT_EQ(sensor_boot_check(SensorExpectation::kRequired, true, false),
              SensorCheck::kFail);
    EXPECT_EQ(sensor_boot_check(SensorExpectation::kRequired, true, true),
              SensorCheck::kPass);
}

TEST(SensorCheckPolicy, AbsentExpectedAndOptionalWaitForAttemptWhenUninitialized) {
    for (SensorExpectation exp :
         {SensorExpectation::kAbsent, SensorExpectation::kOptional,
          SensorExpectation::kExpected}) {
        EXPECT_EQ(sensor_boot_check(exp, false, false), SensorCheck::kNotCounted);
        EXPECT_EQ(sensor_boot_check(exp, true, false), SensorCheck::kFail);
        EXPECT_EQ(sensor_boot_check(exp, true, true), SensorCheck::kPass);
    }
}

TEST(SensorCheckPolicy, GeneratedBoardProfilesMatchExpectedRules) {
    constexpr BoardExpectedHw feather = rc::kFeatherRp2350ExpectedHw;
    EXPECT_EQ(feather.imu, SensorExpectation::kRequired);
    EXPECT_EQ(feather.baro, SensorExpectation::kRequired);
    EXPECT_EQ(feather.radio, SensorExpectation::kExpected);
    EXPECT_EQ(feather.gps, SensorExpectation::kExpected);

    constexpr BoardExpectedHw jam = rc::kFruitJamExpectedHw;
    EXPECT_EQ(jam.imu, SensorExpectation::kAbsent);
    EXPECT_EQ(jam.baro, SensorExpectation::kAbsent);
    EXPECT_EQ(jam.radio, SensorExpectation::kExpected);
    EXPECT_EQ(jam.gps, SensorExpectation::kExpected);

    // Warm-reset I2C latch on Feather (IMU/baro unattempted) cannot pass silently.
    EXPECT_EQ(sensor_boot_check(feather.imu, false, false), SensorCheck::kFail);
    EXPECT_EQ(sensor_boot_check(feather.baro, false, false), SensorCheck::kFail);
    // Fruit Jam stays N/A for absent IMU/baro.
    EXPECT_EQ(sensor_boot_check(jam.imu, false, false), SensorCheck::kNotCounted);
    EXPECT_EQ(sensor_boot_check(jam.baro, false, false), SensorCheck::kNotCounted);
}
