// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Boot hardware check policy for sensors, matching scripts/ci/board_profiles.json.
// Required sensors (e.g. Feather IMU/baro) count as FAIL even when an I2C latch
// keeps InitAttempted false; absent sensors (e.g. Fruit Jam IMU/baro) stay N/A.

#ifndef ROCKETCHIP_SENSOR_CHECK_POLICY_H
#define ROCKETCHIP_SENSOR_CHECK_POLICY_H

#include <stdint.h>

namespace rc {

enum class SensorExpectation : uint8_t {
    kAbsent = 0,
    kOptional,
    kExpected,
    kRequired,
};

struct BoardExpectedHw {
    SensorExpectation imu;
    SensorExpectation baro;
    SensorExpectation radio;
    SensorExpectation gps;
};

enum class SensorCheck : uint8_t {
    kNotCounted = 0,  // Not required on boot when unattempted
    kPass,
    kFail,            // Probed and failed, or required by board profile and missing
};

constexpr SensorCheck sensor_boot_check(SensorExpectation expect,
                                        bool attempted,
                                        bool initialized) {
    if (initialized) {
        return SensorCheck::kPass;
    }
    if (attempted || expect == SensorExpectation::kRequired) {
        return SensorCheck::kFail;
    }
    return SensorCheck::kNotCounted;
}

}  // namespace rc

#endif  // ROCKETCHIP_SENSOR_CHECK_POLICY_H
