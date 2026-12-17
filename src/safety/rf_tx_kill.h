// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Autonomous RF TX Kill Watchdog on PIO2 SM3 (K1.1 / K1.4).
//
// Bounds SX1276 continuous/packet TX duration independently of ARM cores.
// While idle or disarmed, NRESET stays input (high-Z + pull-up). When armed
// for a TX turn, PIO2 SM3 counts down at 100 kHz; if ARM fails to disarm
// before expiry, SM3 drives NRESET LOW for 320 us (>= 100 us DS 7.2.2) and
// latches PIO2 IRQ flag 2.

#ifndef ROCKETCHIP_SAFETY_RF_TX_KILL_H
#define ROCKETCHIP_SAFETY_RF_TX_KILL_H

#include <cstdint>

namespace rc {

inline constexpr uint32_t kRfTxKillSm = 3U;
inline constexpr uint32_t kRfTxKillIrq = 2U;
inline constexpr uint32_t kRfTxKillClockHz = 100000U;
inline constexpr uint32_t kRfTxKillTicksPerMs = kRfTxKillClockHz / 1000U;
inline constexpr uint32_t kRfTxKillMinMs = 1U;
inline constexpr uint32_t kRfTxKillCeilingLoPowerMs = 10000U;
inline constexpr uint32_t kRfTxKillCeilingHiPowerMs = 100U;
inline constexpr int8_t kRfTxKillLoPowerThresholdDbm = 17;

constexpr uint32_t rf_tx_kill_ceiling_ms(int8_t power_dbm) {
    return (power_dbm <= kRfTxKillLoPowerThresholdDbm)
        ? kRfTxKillCeilingLoPowerMs
        : kRfTxKillCeilingHiPowerMs;
}

constexpr uint32_t rf_tx_kill_compute_budget_ms(uint32_t planned_tx_ms,
                                                int8_t power_dbm) {
    const uint32_t ceiling = rf_tx_kill_ceiling_ms(power_dbm);
    const uint64_t doubled = static_cast<uint64_t>(planned_tx_ms) * 2ULL;
    if (doubled < static_cast<uint64_t>(kRfTxKillMinMs)) {
        return kRfTxKillMinMs;
    }
    if (doubled > static_cast<uint64_t>(ceiling)) {
        return ceiling;
    }
    return static_cast<uint32_t>(doubled);
}

constexpr uint32_t rf_tx_kill_ms_to_pio_ticks(uint32_t timeout_ms) {
    constexpr uint32_t kMaxMs = 0xFFFFFFFFU / kRfTxKillTicksPerMs;
    if (timeout_ms >= kMaxMs) {
        return 0xFFFFFFFFU;
    }
    return timeout_ms * kRfTxKillTicksPerMs;
}

// K1.4: Force SX1276 NRESET LOW at earliest boot before peripheral init so a
// chip left transmitting across an ARM watchdog or AIRCR reset returns to POR
// Standby immediately.
void rf_tx_kill_early_boot_reset(uint8_t rst_pin);

// Claim PIO2 SM3, load rf_tx_kill.pio, and park SM3 in idle high-Z state.
bool rf_tx_kill_init(uint8_t rst_pin);

// Arm PIO2 SM3 with 2x planned duration clamped to power-legal ceiling.
bool rf_tx_kill_arm(uint32_t planned_tx_ms, int8_t power_dbm);

// Disarm PIO2 SM3 cleanly on normal TX end without pulsing NRESET.
void rf_tx_kill_disarm();

// True if PIO2 IRQ flag 2 is latched (autonomous kill fired).
bool rf_tx_kill_fired();

// Clear latched PIO2 IRQ flag 2 after recovery.
void rf_tx_kill_clear_fault();

// Disable SM3, unclaim it, remove PIO program, and restore pin pull-up input.
void rf_tx_kill_deinit();

bool rf_tx_kill_is_initialized();
bool rf_tx_kill_is_armed();

#ifdef ROCKETCHIP_HOST_TEST
void rf_tx_kill_test_reset();
void rf_tx_kill_test_simulate_expiry();
uint32_t rf_tx_kill_test_last_ticks();
uint32_t rf_tx_kill_test_arm_count();
uint32_t rf_tx_kill_test_disarm_count();
uint32_t rf_tx_kill_test_early_boot_reset_count();
#endif

}  // namespace rc

#endif  // ROCKETCHIP_SAFETY_RF_TX_KILL_H
