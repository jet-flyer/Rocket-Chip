// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// MAVLink v2 telemetry encoder for station USB GCS (QGC / Mission Planner).
// Air TX is Starcom COP-P; this encoder is USB-only (src/station/gcs_mavlink.cpp).
// Extracted from retired telemetry_encoder.h (Item 4 Step 4.3 / T1-H).

#ifndef ROCKETCHIP_MAVLINK_ENCODER_H
#define ROCKETCHIP_MAVLINK_ENCODER_H

#include <stdint.h>
#include "rocketchip/telemetry_state.h"

namespace rc {

// ============================================================================
// Encoder Result Buffer
// ============================================================================

struct EncodeResult {
    uint8_t  buf[256];    // Encoded packet(s) — fits 4 MAVLink v2 frames
    uint16_t len;         // Total bytes written
    bool     ok;          // Encode succeeded
};

// ============================================================================
// MAVLink Encoder (c_library_v2 — official MAVLink C library)
// ============================================================================

// Flight state -> MAV_STATE mapping
uint8_t flight_state_to_mav_state(uint8_t flight_state);

struct MavlinkEncoder {
    uint8_t  system_id;
    uint8_t  component_id;
    uint8_t  seq;          // MAVLink sequence number (wrapping uint8, monotonic across all messages)

    void init(uint8_t sysid = 1, uint8_t compid = 1);

    // buf Output buffer (must be >= 21 bytes)
    uint16_t encode_heartbeat(uint8_t flight_state, uint8_t* buf);

    // buf Output buffer (must be >= 43 bytes)
    uint16_t encode_sys_status(const TelemetryState& telem, uint8_t* buf);

    // buf Output buffer (must be >= 40 bytes)
    uint16_t encode_attitude(const TelemetryState& telem, uint32_t boot_ms,
                             uint8_t* buf);

    // buf Output buffer (must be >= 40 bytes)
    uint16_t encode_global_pos(const TelemetryState& telem, uint32_t boot_ms,
                               uint8_t* buf);

    // GPS_RAW_INT. Unknown HDOP/VDOP/COG/acc = UINT16_MAX / 0 per mavlink.
    // buf Output buffer (must be >= 64 bytes)
    uint16_t encode_gps_raw(const TelemetryState& telem, uint32_t boot_ms,
                            uint8_t* buf);

    // result Output buffer and length (all 4 frames concatenated)
    void encode_nav(const TelemetryState& telem, uint32_t met_ms,
                    EncodeResult& result);

    // Max single frame: GPS_RAW_INT v2 is 64 B. encode_nav is still 4 frames.
    static constexpr uint8_t max_packet_size() { return 144; }
};

}  // namespace rc

#endif  // ROCKETCHIP_MAVLINK_ENCODER_H
