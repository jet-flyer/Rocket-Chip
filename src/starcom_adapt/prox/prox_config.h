// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// The open values of the half-duplex comm-change work, in one place. Each holds today's default. Each is an OPEN
// VALUE FOR NATHAN: the book (211.0-B-6) leaves it to the mission, and no mission value has been chosen.
#ifndef PROX_CONFIG_H_
#define PROX_CONFIG_H_

#include <cstdint>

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

// OPEN (Nathan): the hailing channel and rate, as an index into rc::kRadioConfigTable (BW, SF, CR and nav rate are one
// row; the carrier frequency does not change). PA1 returns both radios to this row. Today the hail row is the one
// that rc::kDefaultRocketRadioConfig maps to. This index is only the fallback when that mapping finds no row.
// Today: row 2 (250 kHz, 10 Hz).
inline constexpr std::uint8_t kHailingCatalogFallbackIdx = 2;

}  // namespace rc::starcom_adapt::prox

#endif  // PROX_CONFIG_H_
