// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Radio port query: time on air of one frame on one rate-table preset.
// Modulation-agnostic. The MAC session windows (starcom_adapt/byte_pump.cpp)
// use it and do not call a modem formula. The radio port implements it:
// LoRa in radio_config_lora_airtime_us (SX1276 4.1.1.6) via sx1276. An FSK
// port implements the same function in its own translation unit.
#ifndef ROCKETCHIP_RADIO_CONFIG_AIRTIME_H
#define ROCKETCHIP_RADIO_CONFIG_AIRTIME_H

#include <stdint.h>

#include "rocketchip/radio_config_table.h"

namespace rc {

// Microseconds on air for frame_octets modem payload octets on preset.
inline uint32_t radio_preset_airtime_us(const RadioConfigEntry& preset,
                                        uint8_t frame_octets) {
    return radio_config_lora_airtime_us(preset.sf, preset.bw_khz,
                                        frame_octets, preset.cr);
}

}  // namespace rc

#endif  // ROCKETCHIP_RADIO_CONFIG_AIRTIME_H
