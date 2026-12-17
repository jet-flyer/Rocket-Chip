// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// PA1010D I2C NMEA driver (unified non-blocking state machine).
// Prior Art: GlobalTop NMEA-over-I2C v1.2; MediaTek PMTK manual; lwGPS.

#ifndef ROCKETCHIP_GPS_PA1010D_H
#define ROCKETCHIP_GPS_PA1010D_H

#include "gps.h"
#include "rocketchip/i2c_strap.h"
#include <stddef.h>
#include <stdint.h>

constexpr uint8_t kGpsPa1010dAddr = kI2cAddrPa1010d;

enum class GpsPa1010dInitStatus : uint8_t {
    kIdle = 0,
    kBusy,
    kDone,
    kFailed,
};

[[nodiscard]] bool gps_pa1010d_init(void);
void gps_pa1010d_init_start(void);
[[nodiscard]] GpsPa1010dInitStatus gps_pa1010d_init_service(void);
[[nodiscard]] bool gps_pa1010d_init_probe_acked(void);
[[nodiscard]] bool gps_pa1010d_ready(void);
[[nodiscard]] bool gps_pa1010d_update(void);

// Station idle hook. One slice: arm the I2C IRQ read, harvest it, wait out
// the 2 ms GlobalTop refill, or run non-blocking PMTK re-init after a
// mid-session $PMTK010 module reboot. true = a poll read finished.
[[nodiscard]] bool gps_pa1010d_service(void);

// true unless the last finished service() read failed. Clears that latch.
[[nodiscard]] bool gps_pa1010d_consume_read_ok(void);
[[nodiscard]] bool gps_pa1010d_get_data(gps_data_t* data);
[[nodiscard]] bool gps_pa1010d_has_fix(void);
[[nodiscard]] bool gps_pa1010d_get_last_raw(const uint8_t** buf, size_t* len);
[[nodiscard]] uint16_t gps_pa1010d_reboot_count(void);
void gps_pa1010d_get_debug_status(char* buf, size_t len);
void gps_pa1010d_get_event_trace(char* buf, size_t len);

#endif
