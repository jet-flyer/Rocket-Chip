// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// LoRa catalog <-> SET PL EXTENSIONS and FSK 8-rate catalog <-> CCSDS 211.0-B-6
// §B1.2.6 SET TX/RX PARAMETERS + OD-3 1-bit modem-select in SET PL EXTENSIONS.

#ifndef ROCKETCHIP_STARCOM_COMM_CATALOG_MAP_H
#define ROCKETCHIP_STARCOM_COMM_CATALOG_MAP_H

#include "starcom/ccsds/spdu.h"

#include <cstdint>

namespace rc::starcom_adapt {

inline constexpr std::uint8_t kNoCatalogIdx = 0xFF;

// OD-3: 1-bit modem selector packed in MacPlExt::carrier_mod (bit 0).
inline constexpr std::uint8_t kPlExtModemMask = 0x01U;
inline constexpr std::uint8_t kPlExtModemLoRa = 0x00U;
inline constexpr std::uint8_t kPlExtModemFsk  = 0x01U;

struct CommCatalogSelection {
  bool is_fsk = false;
  std::uint8_t tx_idx = kNoCatalogIdx;  // Remote TX (= caller RX) index
  std::uint8_t rx_idx = kNoCatalogIdx;  // Remote RX (= caller TX) index
};

// Pack/unpack the 4-bit LoRa catalog index into SET PL EXTENSIONS bits 7-10.
std::uint8_t catalog_idx_from_pl_ext(starcom::ccsds::MacPlExt const& pl) noexcept;
starcom::ccsds::MacPlExt pl_ext_from_catalog_idx(std::uint8_t idx) noexcept;

// Build a MacCommValue carrying TX/RX PHY + SET PL EXTENSIONS for LoRa catalog idx.
starcom::ccsds::MacCommValue comm_value_for_catalog_idx(
    std::uint8_t idx) noexcept;

// True when LoRa catalog idx is in-range and its nav rate fits the airtime budget.
bool catalog_idx_fits_nav_rate(std::uint8_t idx) noexcept;

// Return the LoRa catalog idx of the first SET PL EXTENSIONS directive in fd, or kNoCatalogIdx.
std::uint8_t first_catalog_idx_in_directives(
    starcom::ccsds::SpduDirectives const& fd) noexcept;

// OD-3 / §B1.2.6 FSK catalog mapping & asymmetric rate-pair helpers.
bool pl_ext_is_fsk(starcom::ccsds::MacPlExt const& pl) noexcept;
bool fsk_catalog_idx_valid(std::uint8_t idx) noexcept;
bool fsk_rate_pair_valid(std::uint8_t tx_fsk_idx, std::uint8_t rx_fsk_idx,
                         bool enforce_vehicle_rx_cap = true) noexcept;
starcom::ccsds::MacCommValue comm_value_for_fsk_rates(
    std::uint8_t tx_fsk_idx, std::uint8_t rx_fsk_idx) noexcept;
starcom::ccsds::MacCommValue comm_value_for_selection(
    CommCatalogSelection const& sel) noexcept;
bool decode_comm_directives(starcom::ccsds::SpduDirectives const& fd,
                            CommCatalogSelection& out) noexcept;

}  // namespace rc::starcom_adapt

#endif  // ROCKETCHIP_STARCOM_COMM_CATALOG_MAP_H
