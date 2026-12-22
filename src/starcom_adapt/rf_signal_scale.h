// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// RF Signal Margin-to-Percentage Scale & Relay Link-Notify Helper
//
// Maps SX1276 Rev. 4 Band 1 HF sensitivity (Table 8 split-path FSK, Table 10
// split-path LoRa, and §5.5.5 negative-SNR LoRa packet strength) into a
// hardware-decoupled 0..100% link-margin scale consumed by Starcom's
// non-core starcom::adapters::evaluateLinkNotify().
//============================================================================
#ifndef ROCKETCHIP_RF_SIGNAL_SCALE_H
#define ROCKETCHIP_RF_SIGNAL_SCALE_H

#include "rocketchip/fsk_catalog_gen.h"
#include "starcom/adapters/link_notify.h"

#include <stdint.h>

namespace rc {
namespace starcom_adapt {

// 40 dB full-scale link-margin span: 0 dB = 0%, +40 dB = 100% (10% = 4 dB).
inline constexpr int16_t kRfMarginFullScaleDb = 40;
inline constexpr uint8_t kRfSignalPctMax = 100U;
inline constexpr uint32_t kRelayLinkHoldDefaultMs = 2000U;

// SX1276 Rev. 4 Table 10 (p. 20, RFS_L*_HF, Band 1 HF, split Rx/Tx, LnaBoost on).
// Indexed by (sf - 7) for SF7..SF12 across BW125 / BW250 / BW500.
inline constexpr int16_t kSx1276LoraSens125Dbm[6] = {-123, -126, -129, -132, -133, -136};
inline constexpr int16_t kSx1276LoraSens250Dbm[6] = {-120, -123, -125, -128, -130, -133};
inline constexpr int16_t kSx1276LoraSens500Dbm[6] = {-116, -119, -122, -125, -128, -130};

// SX1276 Rev. 4 Table 8 (p. 16, RFS_F_HF, Band 1 HF, split RF paths, LnaBoost on).
// Matched to kFskCatalogTable[0..7]: 2k, 4k, 8k, 16k, 32k (hail), 64k, 128k, 256k.
// Datasheet anchor points: 4.8k = -119 dBm, 38.4k = -109 dBm, 250k = -96 dBm;
// intermediate rates linearly interpolated in log2(rate). Uncoded 0.1% BER basis.
inline constexpr int16_t kSx1276FskSensDbm[kFskCatalogSize] = {
    -119,  // idx 0: 2 ksym/s
    -119,  // idx 1: 4 ksym/s
    -114,  // idx 2: 8 ksym/s
    -114,  // idx 3: 16 ksym/s
    -109,  // idx 4: 32 ksym/s (hail)
    -105,  // idx 5: 64 ksym/s
    -100,  // idx 6: 128 ksym/s
     -96,  // idx 7: 256 ksym/s
};

inline constexpr int16_t sx1276_lora_sensitivity_dbm(uint16_t bw_khz,
                                                     uint8_t sf) noexcept {
    uint8_t clamped_sf = sf;
    if (clamped_sf < 7U) {
        clamped_sf = 7U;
    } else if (clamped_sf > 12U) {
        clamped_sf = 12U;
    }
    const uint8_t idx = static_cast<uint8_t>(clamped_sf - 7U);
    if (bw_khz >= 500U) {
        return kSx1276LoraSens500Dbm[idx];
    }
    if (bw_khz >= 250U) {
        return kSx1276LoraSens250Dbm[idx];
    }
    return kSx1276LoraSens125Dbm[idx];
}

inline constexpr int16_t sx1276_fsk_sensitivity_dbm(uint8_t fsk_idx) noexcept {
    const uint8_t idx =
        (fsk_idx < kFskCatalogSize) ? fsk_idx : kFskHailingCatalogIdx;
    return kSx1276FskSensDbm[idx];
}

// SX1276 Rev. 4 §5.5.5 (p. 87): below the thermal noise floor (SNR < 0),
// Packet Strength (dBm) = -157 + PacketRssi + PacketSnr * 0.25.
// sx1276_lora.cpp already divides RegPktSnrValue by 4, so snr_db is PacketSnr * 0.25.
inline constexpr int16_t lora_effective_rssi_dbm(int16_t rssi_dbm,
                                                 int8_t snr_db) noexcept {
    if (snr_db < 0) {
        return static_cast<int16_t>(rssi_dbm + static_cast<int16_t>(snr_db));
    }
    return rssi_dbm;
}

// Convert (effective_rssi_dbm - rx_sens_dbm) into normalized 0..100% margin.
inline constexpr uint8_t rf_margin_to_signal_pct(int16_t effective_rssi_dbm,
                                                 int16_t rx_sens_dbm) noexcept {
    const int32_t margin =
        static_cast<int32_t>(effective_rssi_dbm) - static_cast<int32_t>(rx_sens_dbm);
    if (margin <= 0) {
        return 0U;
    }
    if (margin >= static_cast<int32_t>(kRfMarginFullScaleDb)) {
        return kRfSignalPctMax;
    }
    return static_cast<uint8_t>(
        (margin * static_cast<int32_t>(kRfSignalPctMax)) /
        static_cast<int32_t>(kRfMarginFullScaleDb));
}

// Pure Relay-role link-notify helper (Relay runs repeatPltu without COP-P or AO_RfManager).
// Non-zero hold_ms guard avoids any 0 = disabled sentinel (House Rule 2026-12-08).
inline constexpr starcom::adapters::LinkNotifyKind evaluate_relay_link_notify(
    uint32_t rx_count, uint32_t rx_age_ms, uint32_t hold_ms) noexcept {
    const uint32_t eff_hold = (hold_ms == 0U) ? kRelayLinkHoldDefaultMs : hold_ms;
    if (rx_count == 0U) {
        return starcom::adapters::LinkNotifyKind::kInactive;
    }
    if (rx_age_ms < eff_hold) {
        return starcom::adapters::LinkNotifyKind::kActiveUnsynced;
    }
    return starcom::adapters::LinkNotifyKind::kLinkLost;
}

}  // namespace starcom_adapt
}  // namespace rc

#endif  // ROCKETCHIP_RF_SIGNAL_SCALE_H
