// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// Host unit tests for src/starcom_adapt/rf_signal_scale.h:
//   - SX1276 Rev. 4 Band 1 HF Table 10 (LoRa) & Table 8 (FSK) sensitivity
//   - SX1276 Rev. 4 §5.5.5 negative-SNR LoRa effective RSSI correction
//   - 40 dB full-scale margin-to-percentage clamping
//   - Relay-role pure link-notify helper (evaluate_relay_link_notify)
//============================================================================

#include <gtest/gtest.h>
#include "starcom_adapt/rf_signal_scale.h"

using namespace rc::starcom_adapt;
using starcom::adapters::LinkNotifyKind;

TEST(RfSignalScale, LoraSensitivityTableMatchesSx1276Table10) {
    // BW125: SF7=-123, SF8=-126, SF9=-129, SF10=-132, SF11=-133, SF12=-136
    EXPECT_EQ(sx1276_lora_sensitivity_dbm(125U, 7U), -123);
    EXPECT_EQ(sx1276_lora_sensitivity_dbm(125U, 8U), -126);
    EXPECT_EQ(sx1276_lora_sensitivity_dbm(125U, 9U), -129);
    EXPECT_EQ(sx1276_lora_sensitivity_dbm(125U, 10U), -132);
    EXPECT_EQ(sx1276_lora_sensitivity_dbm(125U, 11U), -133);
    EXPECT_EQ(sx1276_lora_sensitivity_dbm(125U, 12U), -136);
    // BW250 & BW500 spot checks
    EXPECT_EQ(sx1276_lora_sensitivity_dbm(250U, 7U), -120);
    EXPECT_EQ(sx1276_lora_sensitivity_dbm(250U, 12U), -133);
    EXPECT_EQ(sx1276_lora_sensitivity_dbm(500U, 7U), -116);
    EXPECT_EQ(sx1276_lora_sensitivity_dbm(500U, 12U), -130);
    // Clamping out-of-range SF
    EXPECT_EQ(sx1276_lora_sensitivity_dbm(125U, 5U), -123);
    EXPECT_EQ(sx1276_lora_sensitivity_dbm(125U, 15U), -136);
}

TEST(RfSignalScale, FskSensitivityTableMatchesSx1276Table8) {
    EXPECT_EQ(sx1276_fsk_sensitivity_dbm(0U), -119);  // 2 ksym/s
    EXPECT_EQ(sx1276_fsk_sensitivity_dbm(1U), -119);  // 4 ksym/s
    EXPECT_EQ(sx1276_fsk_sensitivity_dbm(4U), -109);  // 32 ksym/s (hail)
    EXPECT_EQ(sx1276_fsk_sensitivity_dbm(5U), -105);  // 64 ksym/s
    EXPECT_EQ(sx1276_fsk_sensitivity_dbm(7U), -96);   // 256 ksym/s
    // Out-of-bounds falls back to hailing sensitivity
    EXPECT_EQ(sx1276_fsk_sensitivity_dbm(99U), -109);
}

TEST(RfSignalScale, NegativeSnrLoraCorrectionAppliesOnlyBelowZero) {
    // Positive / zero SNR leaves PacketRssi unchanged (also safe for FSK snr=0)
    EXPECT_EQ(lora_effective_rssi_dbm(-85, 8), -85);
    EXPECT_EQ(lora_effective_rssi_dbm(-100, 0), -100);
    // SX1276 Rev. 4 §5.5.5: below noise floor (SNR < 0), add negative SNR
    EXPECT_EQ(lora_effective_rssi_dbm(-118, -5), -123);   // SF7 BW125 floor
    EXPECT_EQ(lora_effective_rssi_dbm(-118, -18), -136);  // SF12 BW125 floor
}

TEST(RfSignalScale, MarginToSignalPctCoversZeroToFullScaleAndClamps) {
    const int16_t sf7_sens = sx1276_lora_sensitivity_dbm(125U, 7U);  // -123 dBm
    EXPECT_EQ(rf_margin_to_signal_pct(-130, sf7_sens), 0U);
    EXPECT_EQ(rf_margin_to_signal_pct(-123, sf7_sens), 0U);
    EXPECT_EQ(rf_margin_to_signal_pct(-109, sf7_sens), 35U);   // +14 dB = 35%
    EXPECT_EQ(rf_margin_to_signal_pct(-103, sf7_sens), 50U);   // +20 dB = 50%
    EXPECT_EQ(rf_margin_to_signal_pct(-83, sf7_sens), 100U);   // +40 dB = 100%
    EXPECT_EQ(rf_margin_to_signal_pct(-40, sf7_sens), 100U);   // clamped
    // Negative-SNR SF12 packet right at floor reports 0%, not ~45%
    const int16_t sf12_sens = sx1276_lora_sensitivity_dbm(125U, 12U);
    const int16_t eff = lora_effective_rssi_dbm(-118, -18);
    EXPECT_EQ(rf_margin_to_signal_pct(eff, sf12_sens), 0U);
    // Same -95 dBm RSSI on FSK 32k (-109 sens) vs FSK 256k (-96 sens)
    EXPECT_EQ(rf_margin_to_signal_pct(-95, sx1276_fsk_sensitivity_dbm(4U)), 35U);
    EXPECT_EQ(rf_margin_to_signal_pct(-95, sx1276_fsk_sensitivity_dbm(7U)), 2U);
}

TEST(RfSignalScale, RelayHelperCoversInactiveActiveAndLinkLost) {
    EXPECT_EQ(evaluate_relay_link_notify(0U, 0U, 2000U),
              LinkNotifyKind::kInactive);
    EXPECT_EQ(evaluate_relay_link_notify(3U, 0U, 2000U),
              LinkNotifyKind::kActiveUnsynced);
    EXPECT_EQ(evaluate_relay_link_notify(10U, 1999U, 2000U),
              LinkNotifyKind::kActiveUnsynced);
    EXPECT_EQ(evaluate_relay_link_notify(10U, 2000U, 2000U),
              LinkNotifyKind::kLinkLost);
    EXPECT_EQ(evaluate_relay_link_notify(10U, 60000U, 2000U),
              LinkNotifyKind::kLinkLost);
    // Non-zero hold guard (0 falls back to default 2000 ms, never disabled)
    EXPECT_EQ(evaluate_relay_link_notify(5U, 1999U, 0U),
              LinkNotifyKind::kActiveUnsynced);
    EXPECT_EQ(evaluate_relay_link_notify(5U, 2000U, 0U),
              LinkNotifyKind::kLinkLost);
}
