// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Command ACK payload — vehicle -> station after telecommand dispatch.
// Extracted from retired telemetry_encoder.h (Item 4 Step 4.3 / T1-H).
// Big-endian explicit codec replacement lands in Item 4 Step 4.4a.

#ifndef ROCKETCHIP_COMMAND_ACK_H
#define ROCKETCHIP_COMMAND_ACK_H

#include <stdint.h>

namespace rc {
namespace ccsds {

// Command ACK result codes
enum class CmdAckResult : uint8_t {
    kAccepted = 0,
    kDenied   = 1,
    kFailed   = 2,
};

// Command ACK payload — vehicle -> station after dispatch (ARM/DISARM/ABORT).
// 10 B: 5 B ACK + 5 B config_echo (QUERY_RADIO_CONFIG only; zeroed else).
struct __attribute__((packed)) CommandAckPayload {
    uint8_t  cmd_seq;      // Sequence number echoed from COMMAND_LONG confirmation field
    uint16_t cmd_id;       // MAVLink command ID (e.g., MAV_CMD_COMPONENT_ARM_DISARM = 400)
    uint8_t  result;       // CmdAckResult
    uint8_t  reserved;     // SET deny: RadioPowerReject. Else 0.
    // Sub 2e: config echo (QUERY responses only; zero for others; T-minus echo on 31013)
    uint16_t cfg_bw_khz;       // 125 / 250 / 500
    uint8_t  cfg_nav_hz;       // 2 / 5 / 10
    uint8_t  cfg_sf;           // 7 (only supported)
    uint8_t  cfg_cr;           // 5 (only supported — CR 4/5)
};  // 10 bytes

constexpr uint8_t kCmdAckPayloadLen = sizeof(CommandAckPayload);
static_assert(kCmdAckPayloadLen == 10, "CommandAckPayload layout changed");

}  // namespace ccsds
}  // namespace rc

#endif  // ROCKETCHIP_COMMAND_ACK_H
