// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// USB GCS MAVLink bridge (TinyUSB CDC non-blocking TX, USB MAVLink RX parse,
// 1 Hz heartbeat / station GPS / CSV nav dispatch).
// Extracted from ao_telemetry.cpp (Item 4 Step 4.3).

#ifndef ROCKETCHIP_STATION_USB_GCS_BRIDGE_H
#define ROCKETCHIP_STATION_USB_GCS_BRIDGE_H

#include <cstdint>

#include "rocketchip/mavlink_encoder.h"
#include "rocketchip/mavlink_rx.h"
#include "rocketchip/telemetry_state.h"
#include "station/gcs_mavlink.h"

namespace rc {

// GCS connection state (USB lockout). Stream policy is gcs_mavlink.
enum class GcsState : uint8_t {
    kWaitingForGcs = 0,
    kGcsConnected  = 1,
    kGcsLost       = 2,
};

struct UsbGcsBridge {
    MavlinkEncoder mav_encoder = {};
    GcsMavlink     gcs = {};
    MavlinkRxState mavlink_rx = {};
    GcsState       gcs_state = GcsState::kWaitingForGcs;
    uint32_t       last_gcs_heartbeat_ms = 0;
    uint8_t        gcs_heartbeat_count = 0;
};

void usb_gcs_init(UsbGcsBridge& b);

void usb_gcs_notify_heartbeat(UsbGcsBridge& b, uint32_t now_ms) noexcept;

bool usb_gcs_is_connected(const UsbGcsBridge& b) noexcept;

void usb_gcs_dispatch_nav_mavlink(UsbGcsBridge& b, const TelemetryState& telem,
                                  uint32_t now_ms);

void usb_gcs_dispatch_nav_csv(uint16_t seq, int16_t rssi, int8_t snr);

void usb_gcs_station_tick(UsbGcsBridge& b, bool rx_valid,
                          const TelemetryState& rx_telem, uint32_t now_ms,
                          void (*on_rx_byte)(uint8_t byte));

// Parses one incoming USB byte as MAVLink v2 on MAVLINK_COMM_0.
// On vehicle builds (!job::kRadioModeRx), ARM/DISARM/FLIGHTTERMINATION
// COMMAND_LONG messages are forwarded to on_vehicle_cmd(command, param1) and
// ACK'd with MAV_RESULT_ACCEPTED or MAV_RESULT_DENIED based on its return value.
void usb_gcs_feed_byte(UsbGcsBridge& b, uint8_t byte, uint32_t now_ms,
                       bool (*on_vehicle_cmd)(uint16_t command, float param1));

}  // namespace rc

#endif  // ROCKETCHIP_STATION_USB_GCS_BRIDGE_H
