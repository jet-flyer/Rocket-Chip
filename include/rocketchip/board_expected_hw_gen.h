// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Generated from scripts/ci/board_profiles.json by scripts/generate_board_expected_hw.py.
// Do not hand-edit. Edit scripts/ci/board_profiles.json and re-run the generator.

#ifndef ROCKETCHIP_BOARD_EXPECTED_HW_GEN_H
#define ROCKETCHIP_BOARD_EXPECTED_HW_GEN_H

#include "rocketchip/sensor_check_policy.h"

namespace rc {

inline constexpr BoardExpectedHw kFeatherRp2350ExpectedHw = {
    SensorExpectation::kRequired,  // imu
    SensorExpectation::kRequired,  // baro
    SensorExpectation::kExpected,  // radio
    SensorExpectation::kExpected,  // gps
};

inline constexpr BoardExpectedHw kFruitJamExpectedHw = {
    SensorExpectation::kAbsent,  // imu
    SensorExpectation::kAbsent,  // baro
    SensorExpectation::kExpected,  // radio
    SensorExpectation::kExpected,  // gps
};

inline constexpr BoardExpectedHw kDefaultExpectedHw = {
    SensorExpectation::kOptional,  // imu
    SensorExpectation::kOptional,  // baro
    SensorExpectation::kOptional,  // radio
    SensorExpectation::kOptional,  // gps
};

inline constexpr BoardExpectedHw board_expected_hw() {
#if defined(ADAFRUIT_FRUIT_JAM)
    return kFruitJamExpectedHw;
#elif defined(ADAFRUIT_FEATHER_RP2350) || defined(ROCKETCHIP_HOST_TEST)
    return kFeatherRp2350ExpectedHw;
#else
    return kDefaultExpectedHw;
#endif
}

}  // namespace rc

#endif  // ROCKETCHIP_BOARD_EXPECTED_HW_GEN_H
