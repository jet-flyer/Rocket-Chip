// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Command ACK payload — vehicle -> station after telecommand dispatch.
// In-memory typed representation; explicit big-endian wire serialization lives
// in src/starcom_adapt/rc_sdu_codecs.{h,cpp} (Item 4 Step 4.4a / G-M4).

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

// Explicit discriminator for trailing ACK sub-payload (replaces 40-bit cfg_* alias).
enum class AckPayloadKind : uint8_t {
    kNone        = 0,  // No trailing sub-payload (ARM/DISARM/ABORT/SET/BEACON)
    kRadioConfig = 1,  // QUERY_RADIO_CONFIG live radio config fields
    kTMinusEcho  = 2,  // T-minus accepted appointment + vehicle_now echo
};

struct RadioConfigAckData {
    uint16_t bw_khz = 0;     // 125 / 250 / 500
    uint8_t  nav_hz = 0;     // 2 / 5 / 10
    uint8_t  sf = 0;         // 7..12
    uint8_t  cr = 0;         // 5..8
    uint8_t  power_dbm = 0;  // 2..20
};

struct TMinusAckData {
    uint32_t accepted_sod = 0;     // Accepted UTC second-of-day (0..86399)
    uint32_t vehicle_now_sod = 0;  // Vehicle UTC second-of-day at accept (0..86399)
};

// Typed in-memory command ACK (never memcpy'd onto the wire).
struct CommandAckPayload {
    uint8_t            cmd_seq = 0;      // Echoed from CmdSduFields.seq
    uint16_t           cmd_id = 0;       // MAVLink command ID
    uint8_t            result = 0;       // CmdAckResult
    uint8_t            reserved = 0;     // SET deny: RadioPowerReject. Else 0.
    AckPayloadKind     payload_kind = AckPayloadKind::kNone;
    RadioConfigAckData radio_cfg = {};   // Valid when payload_kind == kRadioConfig
    TMinusAckData      tminus = {};      // Valid when payload_kind == kTMinusEcho
};

}  // namespace ccsds
}  // namespace rc

#endif  // ROCKETCHIP_COMMAND_ACK_H
