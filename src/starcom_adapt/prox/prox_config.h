// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// The configured values of the half-duplex comm-change work, in one place. Both
// Comm_Change_Lifetime and the hailing row are Rocket Chip project decisions
// (211.0-B-6 leaves Comm_Change_Lifetime to the mission).
#ifndef PROX_CONFIG_H_
#define PROX_CONFIG_H_

#include <cstdint>

#include "flight_director/mission_profile_data.h"  // rc::kDefaultRocketRadioConfig
#include "rocketchip/radio_config_table.h"         // rc::kRadioConfigTable, rc::radio_config_catalog_index

namespace rc::starcom_adapt::prox {

// Rocket Chip project decision (not a CCSDS 211.0-B-6 mandate): Comm_Change_Lifetime
// (211.0-B-6 6.2.4.10) as a repeat count. Today: 1 repeat, 2 sends. Why 1:
// A lost request leaves the vehicle without a token, so it takes its next turn by the E48/E50 timer. The station
// Receive_Duration holds that whole vehicle timer contact (flight_mac_mib, R-37 hop 12), so each repeat follows the
// vehicle token (E49) and meets a listening vehicle. Sized so Comm_Change_Lifetime + 1 < Maximum_Failed_Token_Passes
// (derived as 3 turns from MissionProfile::los_timeout_s = 7.0 s): abort + Annex D #1 finishes strictly before
// token-pass disconnect. Each repeat adds one contact cycle to abort time.
inline constexpr std::uint8_t kCommChangeLifetime = 1;

// DECIDED (Nathan + Duke, 2026-11-28; project ruling HC1 in
// docs/plans/prox_half_duplex/project_rulings_2026-11-28_hailing_default.md): the hailing channel and rate are the
// boot default, not a separate number. 211.0-B-6 Annex C has one MIB parameter each for Hailing_Channel and
// Hailing_Data_Rate, and Table 6-10 E83 says 'back to initial Hail settings'. 211.0-B-6 6.2.4.15: the hailing channel
// is the default Physical Layer configuration. 211.1-B-4 3.3.2.3 Note 2: hailing runs at a low data rate.
//
// This is the row of rc::kRadioConfigTable (BW, SF, CR, nav rate and power are one row; the carrier frequency does
// not change) that rc::kDefaultRocketRadioConfig is. Boot (pump_init), the hail wait window, the hail value the MAC
// holds and the PA1/E83 return all read it. There is no fallback index: a default that is not a row of the table
// stops the build here.
inline constexpr std::uint8_t kHailingCatalogIdx = rc::radio_config_catalog_index(
    rc::kDefaultRocketRadioConfig.bandwidth_khz, rc::kDefaultRocketRadioConfig.nav_rate_hz,
    rc::kDefaultRocketRadioConfig.spreading_factor, rc::kDefaultRocketRadioConfig.coding_rate,
    rc::kDefaultRocketRadioConfig.power_dbm);
static_assert(kHailingCatalogIdx != rc::kRadioConfigNoIndex && kHailingCatalogIdx < rc::kRadioConfigTableSize,
              "kDefaultRocketRadioConfig must be a row of kRadioConfigTable: it is the hailing channel and rate (ruling HC1)");

}  // namespace rc::starcom_adapt::prox

#endif  // PROX_CONFIG_H_
