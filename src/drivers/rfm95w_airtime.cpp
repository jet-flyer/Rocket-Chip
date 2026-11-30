// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// RFM95W (SX1276) LoRa time on air, and the LoRa radio port for the
// modulation-agnostic airtime query (rocketchip/radio_config_airtime.h).
// Pure integer math, no SPI or SDK calls, so the host tests link it too.
// Prior Art: SX1276 datasheet Rev 7, May 2020, section 4.1.1.6 p.31.
// LoRa-only. An FSK port implements radio_preset_airtime_us in its own file.

#include "rfm95w.h"
#include "rocketchip/radio_config_airtime.h"

#include <stddef.h>

uint32_t rfm95w_airtime_us(uint8_t sf, uint16_t bw_khz, uint8_t payload_bytes,
                           uint8_t cr) {
    return rc::radio_config_lora_airtime_us(sf, bw_khz, payload_bytes, cr);
}

namespace rc {

uint32_t radio_preset_airtime_us(const RadioConfigEntry& preset,
                                 uint8_t frame_octets) {
    return rfm95w_airtime_us(preset.sf, preset.bw_khz, frame_octets, preset.cr);
}

}  // namespace rc