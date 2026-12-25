// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Flight-log full-media policy enum shared by MissionProfile and LogStore.

#ifndef ROCKETCHIP_LOG_POLICY_H
#define ROCKETCHIP_LOG_POLICY_H

#include <stdint.h>

namespace rc {

// Full-media policy (default kStop on NOR flash: no wrap in flight).
// kTriggerRing and kMovingRing are explicit variants for future PSRAM or
// rotating SD-file ultra-high-rate capture modes.
enum class LogFullPolicy : uint8_t {
    kStop = 0U,
    kTriggerRing = 1U,
    kMovingRing = 2U,
};

}  // namespace rc

#endif  // ROCKETCHIP_LOG_POLICY_H
