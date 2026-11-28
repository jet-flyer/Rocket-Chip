// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// Station late-join PHY scan — RC consumer, host-testable.
//
// Vehicle already on: station must match SX1276 SF/BW/CR before Starcom can
// hunt a PLTU or take a peer PLCW (COP-P lock). Prox-1 211.0 §6 MAC/hailing
// is Starcom increment 13 and is not this module.
//
// Unique keys from kRadioConfigTable (nav_rate is cadence, not PHY).
// Dwell is 3 periods of the slowest table nav_rate so one vehicle packet
// can land on that PHY (table min is 2 Hz → 1500 ms).
//============================================================================
#ifndef ROCKETCHIP_STATION_PHY_SCAN_H
#define ROCKETCHIP_STATION_PHY_SCAN_H

#include "rocketchip/radio_config_table.h"
#include <stddef.h>
#include <stdint.h>

namespace rc {

struct PhyScanKey {
    uint16_t bw_khz;
    uint8_t  sf;
    uint8_t  cr;
};

inline constexpr bool phy_scan_same(const RadioConfigEntry& e,
                                    const PhyScanKey& k) {
    return e.bw_khz == k.bw_khz && e.sf == k.sf && e.cr == k.cr;
}

inline constexpr bool phy_scan_entry_eq(const RadioConfigEntry& a,
                                        const RadioConfigEntry& b) {
    return a.bw_khz == b.bw_khz && a.sf == b.sf && a.cr == b.cr;
}

inline constexpr uint8_t phy_scan_slowest_nav_hz() {
    uint8_t slowest = 255;
    for (size_t i = 0; i < kRadioConfigTableSize; ++i) {
        const uint8_t n = kRadioConfigTable[i].nav_rate_hz;
        if (n != 0 && n < slowest) {
            slowest = n;
        }
    }
    return slowest;
}

inline constexpr uint8_t phy_scan_count() {
    uint8_t n = 0;
    for (size_t i = 0; i < kRadioConfigTableSize; ++i) {
        bool seen = false;
        for (size_t j = 0; j < i; ++j) {
            if (phy_scan_entry_eq(kRadioConfigTable[i],
                                  kRadioConfigTable[j])) {
                seen = true;
                break;
            }
        }
        if (!seen) {
            n++;
        }
    }
    return n;
}

inline constexpr uint32_t kPhyScanDwellMs =
    3000U / static_cast<uint32_t>(phy_scan_slowest_nav_hz());

inline constexpr uint8_t kPhyScanCount = phy_scan_count();

inline constexpr PhyScanKey phy_scan_key(uint8_t idx) {
    uint8_t n = 0;
    for (size_t i = 0; i < kRadioConfigTableSize; ++i) {
        bool seen = false;
        for (size_t j = 0; j < i; ++j) {
            if (phy_scan_entry_eq(kRadioConfigTable[i],
                                  kRadioConfigTable[j])) {
                seen = true;
                break;
            }
        }
        if (!seen) {
            if (n == idx) {
                const auto& e = kRadioConfigTable[i];
                return PhyScanKey{e.bw_khz, e.sf, e.cr};
            }
            n++;
        }
    }
    const auto& e = kRadioConfigTable[0];
    return PhyScanKey{e.bw_khz, e.sf, e.cr};
}

struct PhyScan {
    uint8_t  idx;
    uint32_t dwell_start_ms;
    bool     running;
};

// in_acq: RfManager kAcq (no lock yet). Returns true when idx changed
// and the caller must apply phy_scan_key(s.idx) to the radio.
inline bool phy_scan_tick(PhyScan& s, bool in_acq, uint32_t now_ms) {
    if (!in_acq) {
        s.running = false;
        return false;
    }
    if (!s.running) {
        s.running = true;
        s.idx = 0;
        s.dwell_start_ms = now_ms;
        return true;
    }
    if ((now_ms - s.dwell_start_ms) < kPhyScanDwellMs) {
        return false;
    }
    s.idx = static_cast<uint8_t>(
        static_cast<uint8_t>(s.idx + 1U) % kPhyScanCount);
    s.dwell_start_ms = now_ms;
    return true;
}

}  // namespace rc

#endif  // ROCKETCHIP_STATION_PHY_SCAN_H
