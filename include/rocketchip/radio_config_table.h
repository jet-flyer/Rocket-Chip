// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// RadioConfig presets (tested tuples) plus sx1276_legal() for SET.
// Preset membership is radio_config_in_whitelist. Production SET_RADIO_CONFIG
// uses radio_config_sx1276_legal(), not this table alone.
//============================================================================
#ifndef ROCKETCHIP_RADIO_CONFIG_TABLE_H
#define ROCKETCHIP_RADIO_CONFIG_TABLE_H

#include <stddef.h>
#include <stdint.h>
#include "rocketchip/telemetry_state.h"

namespace rc {

struct RadioConfigEntry {
    uint16_t bw_khz;        // presets: 125, 250, 500
    uint8_t  nav_rate_hz;   // presets: 2, 5, 10
    uint8_t  sf;            // presets: 7, 8, 9
    uint8_t  cr;            // presets: 5 (CR 4/5)
    uint8_t  power_dbm;     // presets: 2 (SET allows 2-17, or 20 with opt-in)
};

// Tested runtime-SET tuples. Default first, then higher-rate / wider-BW,
// then lower-rate fallbacks.
// idx 1 (125/10 SF7) is chip-legal leftover: nav PLTU ToA does not fit
// 10 Hz. COMM_CHANGE / NAV_PRESET / SET skip it via radio_config_next_fit
// / radio_config_nav_fits_hz. Do not reorder — catalog idx rides SET PL
// EXTENSIONS.
inline constexpr RadioConfigEntry kRadioConfigTable[] = {
    { .bw_khz = 125, .nav_rate_hz = 5,  .sf = 7, .cr = 5, .power_dbm = 2 },
    { .bw_khz = 125, .nav_rate_hz = 10, .sf = 7, .cr = 5, .power_dbm = 2 },
    { .bw_khz = 250, .nav_rate_hz = 10, .sf = 7, .cr = 5, .power_dbm = 2 },
    { .bw_khz = 500, .nav_rate_hz = 10, .sf = 7, .cr = 5, .power_dbm = 2 },
    { .bw_khz = 125, .nav_rate_hz = 2,  .sf = 7, .cr = 5, .power_dbm = 2 },
    { .bw_khz = 250, .nav_rate_hz = 5,  .sf = 7, .cr = 5, .power_dbm = 2 },
    { .bw_khz = 500, .nav_rate_hz = 10, .sf = 8, .cr = 5, .power_dbm = 2 },
    { .bw_khz = 500, .nav_rate_hz = 5,  .sf = 9, .cr = 5, .power_dbm = 2 },
};

inline constexpr size_t kRadioConfigTableSize =
    sizeof(kRadioConfigTable) / sizeof(kRadioConfigTable[0]);

// Exact match against kRadioConfigTable. Not the SET_RADIO_CONFIG gate.
inline constexpr bool radio_config_in_whitelist(uint16_t bw_khz,
                                                 uint8_t nav_rate_hz,
                                                 uint8_t sf,
                                                 uint8_t cr,
                                                 uint8_t power_dbm) {
    for (size_t i = 0; i < kRadioConfigTableSize; ++i) {
        const auto& e = kRadioConfigTable[i];
        if (e.bw_khz == bw_khz && e.nav_rate_hz == nav_rate_hz &&
            e.sf == sf && e.cr == cr && e.power_dbm == power_dbm) {
            return true;
        }
    }
    return false;
}

// Why SET_RADIO_CONFIG rejects a power byte. 0 is accept.
// The vehicle copies this value into CommandAckPayload.reserved.
enum class RadioPowerReject : uint8_t {
    kOk = 0,
    kOutOfRange = 1,       // below 2 dBm or above 20 dBm
    kNoRegisterCode = 2,   // 18 dBm or 19 dBm
    kOptInRequired = 3,    // 20 dBm and the high-power opt-in is off
    kRegulatoryLocked = 4, // > 2 dBm narrowband FSK blocked under §3.6(1) Part 15 guard
};

inline constexpr RadioPowerReject radio_power_reject(uint8_t power_dbm,
                                                     bool allow_20) {
    if ((power_dbm < 2U) || (power_dbm > 20U)) {
        return RadioPowerReject::kOutOfRange;
    }
    if ((power_dbm == 18U) || (power_dbm == 19U)) {
        return RadioPowerReject::kNoRegisterCode;
    }
    if ((power_dbm > 17U) && !allow_20) {
        return RadioPowerReject::kOptInRequired;
    }
    return RadioPowerReject::kOk;
}

inline constexpr RadioPowerReject radio_power_reject_for_modem(uint8_t power_dbm,
                                                               bool allow_20,
                                                               bool is_fsk) {
    if (is_fsk && (power_dbm > 2U)) {
        return RadioPowerReject::kRegulatoryLocked;
    }
    return radio_power_reject(power_dbm, allow_20);
}

inline const char* radio_power_reject_text(RadioPowerReject why) {
    switch (why) {
    case RadioPowerReject::kOk:
        return "ok";
    case RadioPowerReject::kOutOfRange:
        return "out of range";
    case RadioPowerReject::kNoRegisterCode:
        return "18-19 not programmable";
    case RadioPowerReject::kOptInRequired:
        return "20 needs opt-in";
    case RadioPowerReject::kRegulatoryLocked:
        return "part 15 fsk power locked <= 2 dBm";
    }
    return "unknown";
}

static_assert(radio_power_reject_for_modem(2, false, true) == RadioPowerReject::kOk,
              "FSK 2 dBm stays allowed under Part 15");
static_assert(radio_power_reject_for_modem(3, true, true) == RadioPowerReject::kRegulatoryLocked,
              "FSK > 2 dBm blocked even with allow_20");
static_assert(radio_power_reject_for_modem(17, false, true) == RadioPowerReject::kRegulatoryLocked,
              "FSK 17 dBm blocked under Part 15 guard");
static_assert(radio_power_reject_for_modem(17, false, false) == RadioPowerReject::kOk,
              "LoRa 17 dBm stays allowed");

// SX1276 gate: BW 125/250/500, SF 7-12, CR 5-8, power 2-17 or 20, nav 1-50 Hz.
// 18 dBm and 19 dBm are not legal. 20 dBm still needs the opt-in at SET.
// Project-legal SX1276 subset (excludes SF6 and BW < 125 kHz; adds nav 1-50 Hz).
// Hops (COMM_CHANGE / NAV_PRESET / SET) also need
// radio_config_nav_fits_hz so commanded Hz can actually air.
inline constexpr bool radio_config_sx1276_legal(uint16_t bw_khz,
                                                 uint8_t nav_rate_hz,
                                                 uint8_t sf,
                                                 uint8_t cr,
                                                 uint8_t power_dbm) {
    if (bw_khz != 125 && bw_khz != 250 && bw_khz != 500) { return false; }
    if (sf < 7 || sf > 12) { return false; }
    if (cr < 5 || cr > 8) { return false; }
    if (radio_power_reject(power_dbm, true) != RadioPowerReject::kOk) {
        return false;
    }
    if (nav_rate_hz == 0 || nav_rate_hz > 50) { return false; }
    return true;
}

static_assert(!radio_config_sx1276_legal(250, 10, 7, 5, 18),
              "18 dBm has no PA code");
static_assert(!radio_config_sx1276_legal(250, 10, 7, 5, 19),
              "19 dBm has no PA code");
static_assert(radio_config_sx1276_legal(250, 10, 7, 5, 20),
              "20 dBm is a PA code");
static_assert(radio_config_sx1276_legal(250, 10, 7, 5, 17),
              "17 dBm stays legal");

// Nav PLTU on air: ASM+V-3+Space Packet+CRC = 18 + kNavSduUserBytes (51).
// Source: test_starcom_byte_pump encode_nav. LoRa ToA is SX1276 Rev 7
// §4.1.1.6 p.31 (explicit header, CRC on, 8-sym preamble). LDRO (DE)
// is on when T_sym > 16 ms. cr is the denominator (5 = 4/5 ... 8 = 4/8).
inline constexpr uint8_t kRadioConfigNavPltuBytes = 69;
static_assert(18U + sizeof(TelemetryState) == kRadioConfigNavPltuBytes,
              "nav airtime byte count drifted from the SDU");
inline constexpr uint8_t kRadioConfigNoIndex = 0xFF;

// LoRa-only airtime. An FSK port does not use this helper.
inline constexpr uint32_t radio_config_lora_airtime_us(uint8_t sf, uint16_t bw_khz,
                                                       uint8_t payload_bytes,
                                                       uint8_t cr = 5) {
    if (bw_khz == 0) { bw_khz = 125; }
    if (sf < 7) { sf = 7; }
    if (sf > 12) { sf = 12; }
    if (cr < 5) { cr = 5; }
    if (cr > 8) { cr = 8; }
    const uint32_t t_sym_us =
        (static_cast<uint32_t>(1U) << sf) * 1000U / bw_khz;
    const bool ldro = t_sym_us > 16000U;
    const uint32_t t_preamble_us = (t_sym_us * 49U) / 4U;
    const int32_t numerator = static_cast<int32_t>(8U * payload_bytes)
                              - static_cast<int32_t>(4U * sf) + 44;
    const int32_t de = ldro ? 2 : 0;
    const int32_t denominator = static_cast<int32_t>(4U * (static_cast<int32_t>(sf) - de));
    int32_t chunks = 0;
    if (numerator > 0) {
        chunks = (numerator + denominator - 1) / denominator;
    }
    const uint32_t n_payload = 8U + static_cast<uint32_t>(chunks) * static_cast<uint32_t>(cr);
    return t_preamble_us + n_payload * t_sym_us;
}

// 3-argument form kept for existing callers. CR 4/5, LDRO from SF/BW.
inline constexpr uint32_t radio_config_nav_airtime_us(uint8_t sf, uint16_t bw_khz,
                                                      uint8_t payload_bytes) {
    return radio_config_lora_airtime_us(sf, bw_khz, payload_bytes, 5);
}

// Existing goldens (CR 4/5, SF7, LDRO off) must not move.
static_assert(radio_config_lora_airtime_us(7, 125, 69, 5) == 128256U, "SF7/125/69 CR4/5");
static_assert(radio_config_lora_airtime_us(7, 250, 69, 5) == 64128U, "SF7/250/69 CR4/5");
static_assert(radio_config_lora_airtime_us(7, 500, 69, 5) == 32064U, "SF7/500/69 CR4/5");
static_assert(radio_config_lora_airtime_us(8, 500, 69, 5) == 56448U, "SF8/500/69 CR4/5");
static_assert(radio_config_lora_airtime_us(9, 500, 69, 5) == 102656U, "SF9/500/69 CR4/5");
static_assert(radio_config_lora_airtime_us(7, 125, 14, 5) == 46336U, "SF7/125/14 CR4/5");

inline constexpr bool radio_config_nav_fits_hz(uint16_t bw_khz, uint8_t nav_hz,
                                               uint8_t sf,
                                               uint8_t payload_bytes) {
    if (nav_hz == 0) { return false; }
    const uint32_t slot_us = 1000000U / static_cast<uint32_t>(nav_hz);
    return radio_config_nav_airtime_us(sf, bw_khz, payload_bytes) < slot_us;
}

// Next table row whose nav PLTU ToA fits commanded Hz. current_idx >=
// kRadioConfigTableSize means "not in table" — first fitting row (idx 0).
inline constexpr uint8_t radio_config_next_fit(size_t current_idx) {
    const size_t n = kRadioConfigTableSize;
    if (n == 0) { return kRadioConfigNoIndex; }
    const size_t start = (current_idx >= n) ? 0 : ((current_idx + 1) % n);
    for (size_t k = 0; k < n; ++k) {
        const size_t i = (start + k) % n;
        const auto& e = kRadioConfigTable[i];
        if (radio_config_nav_fits_hz(e.bw_khz, e.nav_rate_hz, e.sf,
                                     kRadioConfigNavPltuBytes)) {
            return static_cast<uint8_t>(i);
        }
    }
    return kRadioConfigNoIndex;
}

inline constexpr uint8_t radio_config_catalog_index(uint16_t bw_khz,
                                                    uint8_t nav_rate_hz,
                                                    uint8_t sf, uint8_t cr,
                                                    uint8_t power_dbm) {
    for (size_t i = 0; i < kRadioConfigTableSize; ++i) {
        const auto& e = kRadioConfigTable[i];
        if (e.bw_khz == bw_khz && e.nav_rate_hz == nav_rate_hz &&
            e.sf == sf && e.cr == cr && e.power_dbm == power_dbm) {
            return static_cast<uint8_t>(i);
        }
    }
    return kRadioConfigNoIndex;
}

// Match link-layer PHY fields (BW, nav rate, SF, CR) for COMM_CHANGE
// independent of local power_dbm.
inline constexpr uint8_t radio_config_phy_catalog_index(uint16_t bw_khz,
                                                        uint8_t nav_rate_hz,
                                                        uint8_t sf,
                                                        uint8_t cr) {
    for (size_t i = 0; i < kRadioConfigTableSize; ++i) {
        const auto& e = kRadioConfigTable[i];
        if (e.bw_khz == bw_khz && e.nav_rate_hz == nav_rate_hz &&
            e.sf == sf && e.cr == cr) {
            return static_cast<uint8_t>(i);
        }
    }
    return kRadioConfigNoIndex;
}

static_assert(radio_config_phy_catalog_index(125, 5, 7, 5) == 0U,
              "PHY catalog lookup 125/5/7/5 -> idx 0");
static_assert(radio_config_phy_catalog_index(250, 10, 7, 5) == 2U,
              "PHY catalog lookup 250/10/7/5 -> idx 2");
static_assert(radio_config_phy_catalog_index(500, 10, 7, 5) == 3U,
              "PHY catalog lookup 500/10/7/5 -> idx 3");
static_assert(radio_config_phy_catalog_index(500, 10, 8, 5) == 6U,
              "PHY catalog lookup 500/10/8/5 -> idx 6");
static_assert(radio_config_phy_catalog_index(500, 5, 9, 5) == 7U,
              "PHY catalog lookup 500/5/9/5 -> idx 7");
static_assert(radio_config_phy_catalog_index(250, 10, 8, 5) == kRadioConfigNoIndex,
              "Non-catalog SF8 tuple returns kRadioConfigNoIndex");

static_assert(!radio_config_nav_fits_hz(125, 10, 7, kRadioConfigNavPltuBytes),
              "125/10 SF7 nav PLTU must not fit a 100 ms slot");
static_assert(radio_config_nav_fits_hz(250, 10, 7, kRadioConfigNavPltuBytes),
              "250/10 SF7 nav PLTU must fit a 100 ms slot");
static_assert(radio_config_nav_fits_hz(500, 10, 8, kRadioConfigNavPltuBytes),
              "500/10 SF8 nav PLTU must fit a 100 ms slot");
static_assert(radio_config_nav_fits_hz(500, 5, 9, kRadioConfigNavPltuBytes),
              "500/5 SF9 nav PLTU must fit a 200 ms slot");
static_assert(!radio_config_nav_fits_hz(500, 10, 9, kRadioConfigNavPltuBytes),
              "500/10 SF9 nav PLTU must not fit a 100 ms slot");
static_assert(radio_config_next_fit(0) == 2, "NAV_PRESET skips 125/10");
static_assert(radio_config_next_fit(1) == 2, "from leftover 125/10 -> 250/10");
static_assert(radio_config_next_fit(2) == 3, "250/10 -> 500/10");
static_assert(radio_config_next_fit(5) == 6, "250/5 -> 500/10 SF8");
static_assert(radio_config_next_fit(6) == 7, "500/10 SF8 -> 500/5 SF9");
static_assert(radio_config_next_fit(7) == 0, "wrap to 125/5");
static_assert(radio_config_next_fit(kRadioConfigTableSize) == 0,
              "unknown current -> first fitting row");

} // namespace rc

#endif // ROCKETCHIP_RADIO_CONFIG_TABLE_H
