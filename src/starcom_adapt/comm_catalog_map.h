// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// LoRa catalog <-> CCSDS 211.0-B-6 Annex B1.7 SET PL EXTENSIONS mapping.
// Preserves today's working LoRa over-the-air directive encoding cleanly;
// FSK Rate Table = 0 mapping (D13 / X38) belongs to FSK T1-B / T1-E.

#ifndef ROCKETCHIP_STARCOM_COMM_CATALOG_MAP_H
#define ROCKETCHIP_STARCOM_COMM_CATALOG_MAP_H

#include "starcom/ccsds/spdu.h"

#include <cstdint>

namespace rc::starcom_adapt {

inline constexpr std::uint8_t kNoCatalogIdx = 0xFF;

// Pack/unpack the 4-bit LoRa catalog index into SET PL EXTENSIONS bits 7-10.
std::uint8_t catalog_idx_from_pl_ext(starcom::ccsds::MacPlExt const& pl) noexcept;
starcom::ccsds::MacPlExt pl_ext_from_catalog_idx(std::uint8_t idx) noexcept;

// Build a MacCommValue carrying TX/RX PHY + SET PL EXTENSIONS for catalog idx.
starcom::ccsds::MacCommValue comm_value_for_catalog_idx(
    std::uint8_t idx) noexcept;

// True when catalog idx is in-range and its nav rate fits the LoRa airtime budget.
bool catalog_idx_fits_nav_rate(std::uint8_t idx) noexcept;

// Return the catalog idx of the first SET PL EXTENSIONS directive in fd, or kNoCatalogIdx.
std::uint8_t first_catalog_idx_in_directives(
    starcom::ccsds::SpduDirectives const& fd) noexcept;

}  // namespace rc::starcom_adapt

#endif  // ROCKETCHIP_STARCOM_COMM_CATALOG_MAP_H
