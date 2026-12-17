// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project

#include "starcom_adapt/comm_catalog_map.h"

#include "rocketchip/fsk_catalog_gen.h"
#include "rocketchip/radio_config_table.h"

namespace rc::starcom_adapt {

namespace {

starcom::ccsds::MacPhyParams make_fsk_phy_params(
    rc::FskCatalogEntry const& e) noexcept {
  starcom::ccsds::MacPhyParams phy{};
  phy.mode = starcom::ccsds::kPhyModeProximity1;
  phy.data_rate = starcom::ccsds::encodePhyDataRate(
      e.info_rate_bps, false, e.extended_rate_table);
  phy.modulation = starcom::ccsds::kPhyModNonCoherent;
  phy.encoding = e.phy_encoding;
  phy.frequency = 0U;
  return phy;
}

starcom::ccsds::MacPlExt make_fsk_pl_ext(
    rc::FskCatalogEntry const& e, bool direction_rx) noexcept {
  starcom::ccsds::MacPlExt pl{};
  pl.direction = direction_rx;
  pl.rate_table = e.extended_rate_table;
  pl.carrier_mod = kPlExtModemFsk;
  return pl;
}

struct ParsedCommDirs {
  bool saw_fsk = false;
  bool has_pl_tx = false;
  bool has_pl_rx = false;
  bool has_tx = false;
  bool has_rx = false;
  std::uint8_t first_lora_idx = kNoCatalogIdx;
  starcom::ccsds::MacPlExt pl_tx{};
  starcom::ccsds::MacPlExt pl_rx{};
  starcom::ccsds::MacPhyParams tx_phy{};
  starcom::ccsds::MacPhyParams rx_phy{};
};

void collect_comm_dirs(starcom::ccsds::SpduDirectives const& fd,
                       ParsedCommDirs& d) noexcept {
  for (std::size_t i = 0; i < fd.n; ++i) {
    const auto chunk = fd.d[i];
    const auto type = starcom::ccsds::spduDirectiveType(chunk);
    if (type == starcom::ccsds::kSetPlExtDirectiveType) {
      const auto pl = starcom::ccsds::decodeSetPlExt(chunk);
      if (!pl) {
        continue;
      }
      if (pl_ext_is_fsk(*pl)) {
        d.saw_fsk = true;
      } else if (d.first_lora_idx == kNoCatalogIdx) {
        d.first_lora_idx = catalog_idx_from_pl_ext(*pl);
      }
      if (!pl->direction) {
        d.has_pl_tx = true;
        d.pl_tx = *pl;
      } else {
        d.has_pl_rx = true;
        d.pl_rx = *pl;
      }
    } else if (type == starcom::ccsds::kSetTxDirectiveType ||
               type == starcom::ccsds::kSetRxDirectiveType) {
      bool is_tx = false;
      const auto phy = starcom::ccsds::decodeSetPhy(chunk, &is_tx);
      if (!phy) {
        continue;
      }
      if (is_tx) {
        d.has_tx = true;
        d.tx_phy = *phy;
      } else {
        d.has_rx = true;
        d.rx_phy = *phy;
      }
    }
  }
}

bool resolve_fsk_selection(ParsedCommDirs const& d,
                           CommCatalogSelection& out) noexcept {
  out = CommCatalogSelection{};
  out.is_fsk = true;
  if (d.has_tx) {
    const bool ext = d.has_pl_tx && d.pl_tx.rate_table;
    out.tx_idx = rc::fsk_catalog_find_by_phy(
        d.tx_phy.data_rate, d.tx_phy.encoding, ext);
    if (out.tx_idx == kNoCatalogIdx) {
      return false;
    }
  }
  if (d.has_rx) {
    const bool ext = d.has_pl_rx && d.pl_rx.rate_table;
    out.rx_idx = rc::fsk_catalog_find_by_phy(
        d.rx_phy.data_rate, d.rx_phy.encoding, ext);
    if (out.rx_idx == kNoCatalogIdx) {
      return false;
    }
  }
  if (!d.has_tx && !d.has_rx) {
    return false;
  }
  if (!d.has_rx) {
    out.rx_idx = out.tx_idx;
  } else if (!d.has_tx) {
    out.tx_idx = out.rx_idx;
  }
  return true;
}

}  // namespace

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
      if (pl && !pl_ext_is_fsk(*pl)) {
        return catalog_idx_from_pl_ext(*pl);
      }
    }
  }
  return kNoCatalogIdx;
}

bool pl_ext_is_fsk(starcom::ccsds::MacPlExt const& pl) noexcept {
  return (pl.carrier_mod & kPlExtModemMask) == kPlExtModemFsk;
}

bool fsk_catalog_idx_valid(std::uint8_t idx) noexcept {
  return idx < rc::kFskCatalogSize;
}

bool fsk_rate_pair_valid(std::uint8_t tx_fsk_idx, std::uint8_t rx_fsk_idx,
                         bool enforce_vehicle_rx_cap) noexcept {
  if (!fsk_catalog_idx_valid(tx_fsk_idx) ||
      !fsk_catalog_idx_valid(rx_fsk_idx)) {
    return false;
  }
  if (enforce_vehicle_rx_cap && !rc::kFskCatalogTable[rx_fsk_idx].vehicle_rx_ok) {
    return false;
  }
  return true;
}

starcom::ccsds::MacCommValue comm_value_for_fsk_rates(
    std::uint8_t tx_fsk_idx, std::uint8_t rx_fsk_idx) noexcept {
  const std::uint8_t tx_i = fsk_catalog_idx_valid(tx_fsk_idx)
      ? tx_fsk_idx
      : rc::kFskHailingCatalogIdx;
  const std::uint8_t rx_i = fsk_catalog_idx_valid(rx_fsk_idx)
      ? rx_fsk_idx
      : rc::kFskHailingCatalogIdx;
  const auto& tx_e = rc::kFskCatalogTable[tx_i];
  const auto& rx_e = rc::kFskCatalogTable[rx_i];

  starcom::ccsds::MacCommValue cv{};
  cv.tx = make_fsk_phy_params(tx_e);
  cv.rx = make_fsk_phy_params(rx_e);
  cv.pl_tx = make_fsk_pl_ext(tx_e, false);
  cv.pl_rx = make_fsk_pl_ext(rx_e, true);
  cv.has_pl_tx = true;
  cv.has_pl_rx = true;
  return cv;
}

starcom::ccsds::MacCommValue comm_value_for_selection(
    CommCatalogSelection const& sel) noexcept {
  if (sel.is_fsk) {
    return comm_value_for_fsk_rates(sel.tx_idx, sel.rx_idx);
  }
  return comm_value_for_catalog_idx(sel.tx_idx);
}

bool decode_comm_directives(starcom::ccsds::SpduDirectives const& fd,
                            CommCatalogSelection& out) noexcept {
  ParsedCommDirs d{};
  collect_comm_dirs(fd, d);
  if (d.saw_fsk) {
    return resolve_fsk_selection(d, out);
  }
  if (d.first_lora_idx == kNoCatalogIdx) {
    out = CommCatalogSelection{};
    return false;
  }
  out.is_fsk = false;
  out.tx_idx = d.first_lora_idx;
  out.rx_idx = d.first_lora_idx;
  return true;
}

}  // namespace rc::starcom_adapt
