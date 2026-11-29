// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// The configured values of the half-duplex comm-change work, in one place. kCommChangeLifetime is still an OPEN VALUE
// FOR NATHAN: the book (211.0-B-6) leaves it to the mission, and no mission value has been chosen. The hailing row is
// decided (below).
#ifndef PROX_CONFIG_H_
#define PROX_CONFIG_H_

#include <cstdint>

#include "flight_director/mission_profile_data.h"  // rc::kDefaultRocketRadioConfig
#include "rocketchip/radio_config_table.h"         // rc::kRadioConfigTable, rc::radio_config_catalog_index

namespace rc::starcom_adapt::prox {

// OPEN (Nathan): Comm_Change_Lifetime, 211.0-B-6 6.2.4.10, as a repeat count. How many times a COMM_CHANGE is sent
// again after the first send before the activity is aborted (4.2.2.5.4, PA1). Today: 2 repeats, 3 sends. Why 2 (R-37):
// A lost request leaves the vehicle without a token, so it takes its next turn by the E48/E50 timer. The station Receive_Duration holds
// that whole vehicle timer contact (flight_mac_mib, R-37 hop 12), so each
// repeat follows the vehicle token (E49) and meets a listening vehicle.
// The vehicle does not receive in its send contact (ao_radio.cpp, E43), so
// a repeat sent by the station E50 timer in that contact is lost. Each
// repeat can recover one lost request. 2 repeats recover 2 lost requests
// in a row. Each repeat adds one contact cycle (about 1.8 s) to the abort
// time.
inline constexpr std::uint8_t kCommChangeLifetime = 2;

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
