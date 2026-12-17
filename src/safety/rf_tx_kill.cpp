// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Autonomous RF TX Kill Watchdog on PIO2 SM3 (see header).

#include "rf_tx_kill.h"

#ifndef ROCKETCHIP_HOST_TEST

#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "pico/time.h"
#include "rf_tx_kill.pio.h"

namespace rc {

namespace {

constexpr uint32_t kEarlyResetLowMs = 5U;
constexpr uint32_t kEarlyResetPostMs = 5U;

PIO g_pio = nullptr;
uint32_t g_offset = 0U;
uint8_t g_rstPin = 0xFFU;
bool g_initialized = false;
bool g_armed = false;

void reset_sm_to_idle() {
    pio_sm_set_enabled(g_pio, kRfTxKillSm, false);
    pio_sm_clear_fifos(g_pio, kRfTxKillSm);
    pio_gpio_init(g_pio, g_rstPin);
    gpio_pull_up(g_rstPin);
    pio_sm_set_pins_with_mask(g_pio, kRfTxKillSm, 0U, 1U << g_rstPin);
    pio_sm_exec(g_pio, kRfTxKillSm, pio_encode_set(pio_pindirs, 0U));
    pio_sm_restart(g_pio, kRfTxKillSm);
    pio_sm_exec(
        g_pio,
        kRfTxKillSm,
        pio_encode_jmp(g_offset + rf_tx_kill_offset_entry_point));
    pio_sm_set_enabled(g_pio, kRfTxKillSm, true);
}

}  // namespace

void rf_tx_kill_early_boot_reset(uint8_t rst_pin) {
    if (rst_pin >= 32U) {
        return;
    }
    gpio_init(rst_pin);
    gpio_set_dir(rst_pin, GPIO_OUT);
    gpio_put(rst_pin, 0);
    busy_wait_ms(kEarlyResetLowMs);
    gpio_put(rst_pin, 1);
    busy_wait_ms(kEarlyResetPostMs);
    gpio_set_dir(rst_pin, GPIO_IN);
    gpio_pull_up(rst_pin);
}

bool rf_tx_kill_init(uint8_t rst_pin) {
    if (g_initialized) {
        return true;
    }
    if (rst_pin >= 32U) {
        return false;
    }

    PIO target_pio = pio2;
    if (pio_get_gpio_base(target_pio) != 0U) {
        return false;
    }
    if (pio_sm_is_claimed(target_pio, kRfTxKillSm)) {
        return false;
    }
    pio_sm_claim(target_pio, kRfTxKillSm);

    if (!pio_can_add_program(target_pio, &rf_tx_kill_program)) {
        pio_sm_unclaim(target_pio, kRfTxKillSm);
        return false;
    }

    g_pio = target_pio;
    g_rstPin = rst_pin;
    g_offset = pio_add_program(g_pio, &rf_tx_kill_program);
    pio_interrupt_clear(g_pio, kRfTxKillIrq);
    rf_tx_kill_program_init(g_pio, kRfTxKillSm, g_offset, g_rstPin);
    g_armed = false;
    g_initialized = true;
    return true;
}

bool rf_tx_kill_arm(uint32_t planned_tx_ms, int8_t power_dbm) {
    if (!g_initialized) {
        return false;
    }
    reset_sm_to_idle();
    const uint32_t budget_ms = rf_tx_kill_compute_budget_ms(planned_tx_ms, power_dbm);
    const uint32_t ticks = rf_tx_kill_ms_to_pio_ticks(budget_ms);
    if (pio_sm_is_tx_fifo_full(g_pio, kRfTxKillSm)) {
        return false;
    }
    g_armed = true;
    pio_sm_put(g_pio, kRfTxKillSm, ticks);
    return true;
}

void rf_tx_kill_disarm() {
    if (!g_initialized) {
        return;
    }
    reset_sm_to_idle();
    g_armed = false;
}

bool rf_tx_kill_fired() {
    if (!g_initialized) {
        return false;
    }
    return pio_interrupt_get(g_pio, kRfTxKillIrq);
}

void rf_tx_kill_clear_fault() {
    if (!g_initialized) {
        return;
    }
    pio_interrupt_clear(g_pio, kRfTxKillIrq);
    g_armed = false;
}

void rf_tx_kill_deinit() {
    if (!g_initialized) {
        return;
    }
    pio_sm_set_enabled(g_pio, kRfTxKillSm, false);
    pio_sm_clear_fifos(g_pio, kRfTxKillSm);
    pio_interrupt_clear(g_pio, kRfTxKillIrq);
    pio_remove_program(g_pio, &rf_tx_kill_program, g_offset);
    pio_sm_unclaim(g_pio, kRfTxKillSm);
    gpio_init(g_rstPin);
    gpio_set_dir(g_rstPin, GPIO_IN);
    gpio_pull_up(g_rstPin);
    g_armed = false;
    g_initialized = false;
    g_pio = nullptr;
    g_rstPin = 0xFFU;
}

bool rf_tx_kill_is_initialized() {
    return g_initialized;
}

bool rf_tx_kill_is_armed() {
    return g_armed;
}

}  // namespace rc

#else

namespace rc {

namespace {

bool g_hostInitialized = false;
bool g_hostArmed = false;
bool g_hostFired = false;
uint8_t g_hostRstPin = 0xFFU;
uint32_t g_hostLastTicks = 0U;
uint32_t g_hostArmCount = 0U;
uint32_t g_hostDisarmCount = 0U;
uint32_t g_hostEarlyBootCount = 0U;

}  // namespace

void rf_tx_kill_early_boot_reset(uint8_t rst_pin) {
    if (rst_pin >= 32U) {
        return;
    }
    ++g_hostEarlyBootCount;
}

bool rf_tx_kill_init(uint8_t rst_pin) {
    if (g_hostInitialized) {
        return true;
    }
    if (rst_pin >= 32U) {
        return false;
    }
    g_hostRstPin = rst_pin;
    g_hostInitialized = true;
    g_hostArmed = false;
    g_hostFired = false;
    return true;
}

bool rf_tx_kill_arm(uint32_t planned_tx_ms, int8_t power_dbm) {
    if (!g_hostInitialized) {
        return false;
    }
    const uint32_t budget_ms = rf_tx_kill_compute_budget_ms(planned_tx_ms, power_dbm);
    g_hostLastTicks = rf_tx_kill_ms_to_pio_ticks(budget_ms);
    g_hostArmed = true;
    ++g_hostArmCount;
    return true;
}

void rf_tx_kill_disarm() {
    if (!g_hostInitialized) {
        return;
    }
    g_hostArmed = false;
    ++g_hostDisarmCount;
}

bool rf_tx_kill_fired() {
    return g_hostInitialized && g_hostFired;
}

void rf_tx_kill_clear_fault() {
    if (!g_hostInitialized) {
        return;
    }
    g_hostFired = false;
    g_hostArmed = false;
}

void rf_tx_kill_deinit() {
    g_hostInitialized = false;
    g_hostArmed = false;
    g_hostFired = false;
    g_hostRstPin = 0xFFU;
}

bool rf_tx_kill_is_initialized() {
    return g_hostInitialized;
}

bool rf_tx_kill_is_armed() {
    return g_hostArmed;
}

void rf_tx_kill_test_reset() {
    g_hostInitialized = false;
    g_hostArmed = false;
    g_hostFired = false;
    g_hostRstPin = 0xFFU;
    g_hostLastTicks = 0U;
    g_hostArmCount = 0U;
    g_hostDisarmCount = 0U;
    g_hostEarlyBootCount = 0U;
}

void rf_tx_kill_test_simulate_expiry() {
    if (g_hostInitialized && g_hostArmed) {
        g_hostFired = true;
        g_hostArmed = false;
    }
}

uint32_t rf_tx_kill_test_last_ticks() {
    return g_hostLastTicks;
}

uint32_t rf_tx_kill_test_arm_count() {
    return g_hostArmCount;
}

uint32_t rf_tx_kill_test_disarm_count() {
    return g_hostDisarmCount;
}

uint32_t rf_tx_kill_test_early_boot_reset_count() {
    return g_hostEarlyBootCount;
}

}  // namespace rc

#endif  // ROCKETCHIP_HOST_TEST
