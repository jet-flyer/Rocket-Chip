// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// USB GCS MAVLink bridge.
// Extracted from ao_telemetry.cpp (Item 4 Step 4.3).

#include "station/usb_gcs_bridge.h"

#include <math.h>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Waddress-of-packed-member"
#include "common/mavlink.h"
#pragma GCC diagnostic pop

#include "rocketchip/job.h"
#include "rocketchip/rc_log.h"
#include "rocketchip/sensor_seqlock.h"
#include "rocketchip/station_output_mode.h"

#ifndef ROCKETCHIP_HOST_TEST
#include "pico/stdio.h"
#include "tusb.h"
#endif

namespace rc {

namespace {

// USB CDC write — direct TinyUSB, bypasses stdio entirely.
// Drops data if buffer full (like lost radio packet). Never blocks.
// Safe to call from AO tick handlers.
void usb_write_nonblocking(const uint8_t* buf, uint16_t len) {
#ifndef ROCKETCHIP_HOST_TEST
    // tud_cdc_connected() is DTR; QGC 5.x blips DTR while CDC stays configured.
    // Match pico-sdk CONNECTION_WITHOUT_DTR (tud_ready()).
    if (!tud_ready()) {
        return;
    }
    if (tud_cdc_write_available() < len) {
        return;  // Drop if won't fit
    }
    tud_cdc_write(buf, len);
    // Don't call tud_cdc_write_flush() — it competes with stdio's tud_task().
    // Data flushes when stdio's background IRQ next calls tud_task().
#else
    (void)buf;
    (void)len;
#endif
}

void gcs_usb_write(const uint8_t* data, uint16_t len, void* ctx) {
    (void)ctx;
    usb_write_nonblocking(data, len);
}

GcsMavlinkSink gcs_usb_sink() {
    GcsMavlinkSink sink{};
    sink.write = &gcs_usb_write;
    sink.ctx = nullptr;
    return sink;
}

bool gcs_mode_active() {
#ifndef ROCKETCHIP_HOST_TEST
    return AO_RCOS_get_output_mode() == StationOutputMode::kMavlink;
#else
    return false;
#endif
}

#ifndef ROCKETCHIP_HOST_TEST
bool handle_vehicle_usb_cmd(UsbGcsBridge& b, const mavlink_message_t& msg,
                            bool (*on_vehicle_cmd)(uint16_t command,
                                                   float param1)) {
    if constexpr (job::kRadioModeRx) {
        (void)b;
        (void)msg;
        (void)on_vehicle_cmd;
        return false;
    }
    if (msg.msgid != MAVLINK_MSG_ID_COMMAND_LONG) {
        return false;
    }
    mavlink_command_long_t cmd{};
    mavlink_msg_command_long_decode(&msg, &cmd);
    if ((cmd.command != MAV_CMD_COMPONENT_ARM_DISARM) &&
        (cmd.command != MAV_CMD_DO_FLIGHTTERMINATION)) {
        return false;
    }
    const bool accepted =
        (on_vehicle_cmd != nullptr) && on_vehicle_cmd(cmd.command, cmd.param1);
    const uint8_t res = accepted ? static_cast<uint8_t>(MAV_RESULT_ACCEPTED)
                                 : static_cast<uint8_t>(MAV_RESULT_DENIED);
    (void)gcs_mavlink_emit_command_ack(&b.gcs, cmd.command, res, gcs_usb_sink());
    return true;
}
#endif

void gcs_station_rx_drain(void (*on_rx_byte)(uint8_t byte)) {
#ifndef ROCKETCHIP_HOST_TEST
    if (!gcs_mode_active() || (on_rx_byte == nullptr)) {
        return;
    }
    int c = getchar_timeout_us(0);
    while (c != PICO_ERROR_TIMEOUT) {
        on_rx_byte(static_cast<uint8_t>(c));
        c = getchar_timeout_us(0);
    }
#else
    (void)on_rx_byte;
#endif
}

}  // namespace

void usb_gcs_init(UsbGcsBridge& b) {
    b.mav_encoder.init();
    b.gcs_state = GcsState::kWaitingForGcs;
    b.last_gcs_heartbeat_ms = 0;
    mavlink_rx_init(&b.mavlink_rx, &b.mav_encoder);
    gcs_mavlink_init(&b.gcs);
    b.gcs_heartbeat_count = 0;
}

void usb_gcs_notify_heartbeat(UsbGcsBridge& b, uint32_t now_ms) noexcept {
    b.last_gcs_heartbeat_ms = now_ms;
    if (b.gcs_state != GcsState::kGcsConnected) {
        b.gcs_state = GcsState::kGcsConnected;
    }
}

bool usb_gcs_is_connected(const UsbGcsBridge& b) noexcept {
    return b.gcs_state == GcsState::kGcsConnected;
}

void usb_gcs_dispatch_nav_mavlink(UsbGcsBridge& b, const TelemetryState& telem,
                                  uint32_t now_ms) {
#ifndef ROCKETCHIP_HOST_TEST
    if (AO_RCOS_get_output_mode() != StationOutputMode::kMavlink) {
        return;
    }
    (void)gcs_mavlink_on_nav(&b.gcs, telem, now_ms, gcs_usb_sink());
#else
    (void)b;
    (void)telem;
    (void)now_ms;
#endif
}

void usb_gcs_dispatch_nav_csv(uint16_t seq, int16_t rssi, int8_t snr) {
#ifndef ROCKETCHIP_HOST_TEST
    if (AO_RCOS_get_output_mode() != StationOutputMode::kCsv) {
        return;
    }
    rc_log("RX,%u,%d,%d\n",
           static_cast<unsigned>(seq),
           static_cast<int>(rssi),
           static_cast<int>(snr));
#else
    (void)seq;
    (void)rssi;
    (void)snr;
#endif
}

void usb_gcs_station_tick(UsbGcsBridge& b, bool rx_valid,
                          const TelemetryState& rx_telem, uint32_t now_ms,
                          void (*on_rx_byte)(uint8_t byte)) {
    if constexpr (!job::kRadioModeRx) {
        (void)b;
        (void)rx_valid;
        (void)rx_telem;
        (void)now_ms;
        (void)on_rx_byte;
        return;
    }
#ifndef ROCKETCHIP_HOST_TEST
    if (!gcs_mode_active()) {
        return;
    }
    gcs_station_rx_drain(on_rx_byte);
    if (rx_valid) {
        b.gcs.last_telem = rx_telem;
        b.gcs.telem_valid = true;
    }
    (void)gcs_mavlink_tick(&b.gcs, now_ms, gcs_usb_sink());
    shared_sensor_data_t snap = {};
    if (seqlock_read(&g_sensorSeqlock, &snap)) {
        GcsStationGps gps{};
        gps.lat_1e7   = snap.gps_lat_1e7;
        gps.lon_1e7   = snap.gps_lon_1e7;
        gps.alt_mm    = static_cast<int32_t>(lroundf(snap.gps_alt_msl_m * 1000.0F));
        gps.speed_mps = snap.gps_ground_speed_mps;
        gps.fix_type  = snap.gps_fix_type;
        gps.valid     = snap.gps_valid;
        (void)gcs_mavlink_on_station_gps(&b.gcs, gps, now_ms, gcs_usb_sink());
    }
#else
    (void)b;
    (void)rx_valid;
    (void)rx_telem;
    (void)now_ms;
    (void)on_rx_byte;
#endif
}

void usb_gcs_feed_byte(UsbGcsBridge& b, uint8_t byte, uint32_t now_ms,
                       bool (*on_vehicle_cmd)(uint16_t command, float param1)) {
#ifndef ROCKETCHIP_HOST_TEST
    mavlink_message_t msg;
    mavlink_status_t status;

    if (mavlink_parse_char(MAVLINK_COMM_0, byte, &msg, &status) == 0) {
        return;
    }
    if ((msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) && (msg.sysid != 0)) {
        usb_gcs_notify_heartbeat(b, now_ms);
        b.gcs_heartbeat_count++;
        if constexpr (job::kRadioModeRx) {
            AO_RCOS_set_output_mode(StationOutputMode::kMavlink);
        }
    }
    if (handle_vehicle_usb_cmd(b, msg, on_vehicle_cmd)) {
        return;
    }
    (void)gcs_mavlink_handle_usb_frame(&b.gcs, &msg, gcs_usb_sink());
#else
    (void)b;
    (void)byte;
    (void)now_ms;
    (void)on_vehicle_cmd;
#endif
}

}  // namespace rc
