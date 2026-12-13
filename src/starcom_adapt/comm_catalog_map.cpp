// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project

#include "starcom_adapt/comm_catalog_map.h"

#include "rocketchip/radio_config_table.h"

namespace rc::starcom_adapt {

std::uint8_t catalog_idx_from_pl_ext(
    starcom::ccsds::MacPlExt const& pl) noexcept {
  return static_cast<std::uint8_t>(
      (static_cast<unsigned>(pl.mode_select) & 0x03U) |
      ((static_cast<unsigned>(pl.scrambler) & 0x03U) << 2U));
}

starcom::ccsds::MacPlExt pl_ext_from_catalog_idx(std::uint8_t idx) noexcept {
  starcom::ccsds::MacPlExt pl{};
  pl.mode_select =
      static_cast<std::uint8_t>(static_cast<unsigned>(idx) & 0x03U);
  pl.scrambler =
      static_cast<std::uint8_t>((static_cast<unsigned>(idx) >> 2U) & 0x03U);
  return pl;
}

starcom::ccsds::MacCommValue comm_value_for_catalog_idx(
    std::uint8_t idx) noexcept {
  starcom::ccsds::MacCommValue cv{};
  cv.tx.encoding = starcom::ccsds::kPhyEncodingBypass;
  cv.rx.encoding = starcom::ccsds::kPhyEncodingBypass;
  cv.pl_tx = pl_ext_from_catalog_idx(idx);
  cv.pl_rx = pl_ext_from_catalog_idx(idx);
  cv.has_pl_tx = true;
  cv.has_pl_rx = true;
  return cv;
}

bool catalog_idx_fits_nav_rate(std::uint8_t idx) noexcept {
  if (idx >= rc::kRadioConfigTableSize) {
    return false;
  }
  const auto& e = rc::kRadioConfigTable[idx];
  return rc::radio_config_nav_fits_hz(e.bw_khz, e.nav_rate_hz, e.sf,
                                      rc::kRadioConfigNavPltuBytes);
}

std::uint8_t first_catalog_idx_in_directives(
    starcom::ccsds::SpduDirectives const& fd) noexcept {
  for (std::size_t i = 0; i < fd.n; ++i) {
    const auto chunk = fd.d[i];
    if (starcom::ccsds::spduDirectiveType(chunk) ==
        starcom::ccsds::kSetPlExtDirectiveType) {
      const auto pl = starcom::ccsds::decodeSetPlExt(chunk);
      if (pl) {
        return catalog_idx_from_pl_ext(*pl);
      }
    }
  }
  return kNoCatalogIdx;
}

}  // namespace rc::starcom_adapt
