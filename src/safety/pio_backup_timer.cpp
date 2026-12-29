// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// PIO2 drogue/main backup timers (see header).
#include "pio_backup_timer.h"

#include <cmath>
#include <limits>

namespace rc {

uint32_t pio_backup_timeout_to_ticks(OptionalParam<float> timeout_s) {
    if (!timeout_s.enabled || !std::isfinite(timeout_s.value) ||
        timeout_s.value <= 0.0F) {
        return 0U;
    }
    const double raw = static_cast<double>(timeout_s.value) *
                       static_cast<double>(kPioBackupSmClockHz);
    if (raw <= 1.0) {
        return 1U;
    }
    const double max_u32 =
        static_cast<double>(std::numeric_limits<uint32_t>::max());
    if (raw >= max_u32) {
        return std::numeric_limits<uint32_t>::max();
    }
    return static_cast<uint32_t>(raw) - 1U;
}

bool pio_backup_should_arm_on_phase(FlightPhase phase) {
    return phase == FlightPhase::kBoost;
}

bool pio_backup_should_disarm_on_phase(FlightPhase phase) {
    return (phase == FlightPhase::kIdle) || (phase == FlightPhase::kLanded);
}

}  // namespace rc

#ifndef ROCKETCHIP_HOST_TEST

#include "hardware/pio.h"
#include "hardware/gpio.h"
#include "backup_timer.pio.h"

namespace rc {

static constexpr uint8_t kPinDisabled = 0xFFU;

static PIO g_pio = nullptr;
static uint32_t g_offset = 0;
static bool g_initialized = false;
static uint32_t g_drogueSm = 0;
static uint32_t g_mainSm = 0;
static uint8_t g_droguePin = kPinDisabled;
static uint8_t g_mainPin = kPinDisabled;
static bool g_drogueArmed = false;
static bool g_mainArmed = false;

static void park_pin_low(uint8_t pin) {
    if (pin != kPinDisabled) {
        gpio_set_function(pin, GPIO_FUNC_SIO);
        gpio_set_dir(pin, GPIO_OUT);
        gpio_put(pin, 0);
    }
}

static void start_channel(uint32_t sm, uint8_t pin, uint32_t countdown_ticks) {
    // Restore SM + pin and clear any prior RX completion latch before enabling.
    // backup_timer_program_init() is idempotent (LL Entry 42).
    backup_timer_program_init(g_pio, sm, g_offset, pin);
    pio_sm_set_enabled(g_pio, sm, true);
    pio_sm_put_blocking(g_pio, sm, countdown_ticks);
    pio_sm_put_blocking(g_pio, sm, kPioBackupPulseTicks);
}

bool pio_backup_timer_init(uint8_t drogue_pin, uint8_t main_pin) {
    if (g_initialized) {
        return true;
    }

    g_pio = pio2;
    g_droguePin = drogue_pin;
    g_mainPin = main_pin;

    // Claim available SMs (heartbeat WD and RF TX kill share PIO2).
    int sm1 = pio_claim_unused_sm(g_pio, false);
    if (sm1 < 0) { return false; }
    g_drogueSm = static_cast<uint32_t>(sm1);

    int sm2 = pio_claim_unused_sm(g_pio, false);
    if (sm2 < 0) {
        pio_sm_unclaim(g_pio, g_drogueSm);
        return false;
    }
    g_mainSm = static_cast<uint32_t>(sm2);

    if (!pio_can_add_program(g_pio, &backup_timer_program)) {
        pio_sm_unclaim(g_pio, g_drogueSm);
        pio_sm_unclaim(g_pio, g_mainSm);
        return false;
    }
    g_offset = pio_add_program(g_pio, &backup_timer_program);

    // Initialize SMs but do NOT enable — enabled on launch (kBoost).
    if (drogue_pin != kPinDisabled) {
        backup_timer_program_init(g_pio, g_drogueSm, g_offset, drogue_pin);
    }
    if (main_pin != kPinDisabled) {
        backup_timer_program_init(g_pio, g_mainSm, g_offset, main_pin);
    }

    g_initialized = true;
    return true;
}

void pio_backup_timer_arm(OptionalParam<float> drogue_timeout_s,
                          OptionalParam<float> main_timeout_s) {
    if (!g_initialized) {
        return;
    }

    const uint32_t drogue_ticks = pio_backup_timeout_to_ticks(drogue_timeout_s);
    if ((drogue_ticks > 0U) && (g_droguePin != kPinDisabled)) {
        start_channel(g_drogueSm, g_droguePin, drogue_ticks);
        g_drogueArmed = true;
    }

    const uint32_t main_ticks = pio_backup_timeout_to_ticks(main_timeout_s);
    if ((main_ticks > 0U) && (g_mainPin != kPinDisabled)) {
        start_channel(g_mainSm, g_mainPin, main_ticks);
        g_mainArmed = true;
    }
}

void pio_backup_timer_cancel(BackupTimerId id) {
    if (!g_initialized) {
        return;
    }

    const uint32_t sm = (id == BackupTimerId::kDrogue) ? g_drogueSm : g_mainSm;
    pio_sm_set_enabled(g_pio, sm, false);
    pio_sm_clear_fifos(g_pio, sm);

    const uint8_t pin = (id == BackupTimerId::kDrogue) ? g_droguePin : g_mainPin;
    park_pin_low(pin);

    if (id == BackupTimerId::kDrogue) {
        g_drogueArmed = false;
    } else {
        g_mainArmed = false;
    }
}

void pio_backup_timer_disarm() {
    if (!g_initialized) {
        return;
    }

    pio_sm_set_enabled(g_pio, g_drogueSm, false);
    pio_sm_set_enabled(g_pio, g_mainSm, false);
    pio_sm_clear_fifos(g_pio, g_drogueSm);
    pio_sm_clear_fifos(g_pio, g_mainSm);

    // Return pins to SIO control LOW. Program stays loaded for chip lifetime
    // (LL Entry 42).
    park_pin_low(g_droguePin);
    park_pin_low(g_mainPin);

    g_drogueArmed = false;
    g_mainArmed = false;
}

bool pio_backup_timer_fired(BackupTimerId id) {
    if (!g_initialized) {
        return false;
    }
    const uint8_t pin = (id == BackupTimerId::kDrogue) ? g_droguePin : g_mainPin;
    if (pin == kPinDisabled) {
        return false;
    }
    // Hardware-latched per-SM RX FIFO completion token pushed after the pulse.
    const uint32_t sm = (id == BackupTimerId::kDrogue) ? g_drogueSm : g_mainSm;
    return !pio_sm_is_rx_fifo_empty(g_pio, sm);
}

bool pio_backup_timer_armed(BackupTimerId id) {
    return (id == BackupTimerId::kDrogue) ? g_drogueArmed : g_mainArmed;
}

}  // namespace rc

#else  // ROCKETCHIP_HOST_TEST
// HOST_TEST: models SM armed state, pushed FIFO words, and per-SM RX latch.

namespace rc {

static bool g_host_initialized = false;
static uint8_t g_host_drogue_pin = 0xFFU;
static uint8_t g_host_main_pin = 0xFFU;
static bool g_drogue_armed = false;
static bool g_main_armed = false;
static bool g_drogue_fired = false;
static bool g_main_fired = false;
static uint32_t g_drogue_countdown = 0U;
static uint32_t g_main_countdown = 0U;
static uint32_t g_drogue_pulse_ticks = 0U;
static uint32_t g_main_pulse_ticks = 0U;

void pio_backup_timer_host_reset() {
    g_host_initialized = false;
    g_host_drogue_pin = 0xFFU;
    g_host_main_pin = 0xFFU;
    g_drogue_armed = false;
    g_main_armed = false;
    g_drogue_fired = false;
    g_main_fired = false;
    g_drogue_countdown = 0U;
    g_main_countdown = 0U;
    g_drogue_pulse_ticks = 0U;
    g_main_pulse_ticks = 0U;
}

void pio_backup_timer_host_simulate_fire(BackupTimerId id) {
    if (id == BackupTimerId::kDrogue) {
        if (g_drogue_armed) {
            g_drogue_armed = false;
            g_drogue_fired = true;
        }
    } else if (g_main_armed) {
        g_main_armed = false;
        g_main_fired = true;
    }
}

uint32_t pio_backup_timer_host_last_countdown(BackupTimerId id) {
    return (id == BackupTimerId::kDrogue) ? g_drogue_countdown : g_main_countdown;
}

uint32_t pio_backup_timer_host_last_pulse_ticks(BackupTimerId id) {
    return (id == BackupTimerId::kDrogue) ? g_drogue_pulse_ticks : g_main_pulse_ticks;
}

bool pio_backup_timer_init(uint8_t drogue_pin, uint8_t main_pin) {
    g_host_initialized = true;
    g_host_drogue_pin = drogue_pin;
    g_host_main_pin = main_pin;
    g_drogue_fired = false;
    g_main_fired = false;
    return true;
}

void pio_backup_timer_arm(OptionalParam<float> drogue_s,
                          OptionalParam<float> main_s) {
    if (!g_host_initialized) { return; }
    const uint32_t d_ticks = pio_backup_timeout_to_ticks(drogue_s);
    if ((d_ticks > 0U) && (g_host_drogue_pin != 0xFFU)) {
        g_drogue_armed = true;
        g_drogue_fired = false;
        g_drogue_countdown = d_ticks;
        g_drogue_pulse_ticks = kPioBackupPulseTicks;
    }
    const uint32_t m_ticks = pio_backup_timeout_to_ticks(main_s);
    if ((m_ticks > 0U) && (g_host_main_pin != 0xFFU)) {
        g_main_armed = true;
        g_main_fired = false;
        g_main_countdown = m_ticks;
        g_main_pulse_ticks = kPioBackupPulseTicks;
    }
}

void pio_backup_timer_cancel(BackupTimerId id) {
    if (!g_host_initialized) { return; }
    if (id == BackupTimerId::kDrogue) {
        g_drogue_armed = false;
        g_drogue_fired = false;
    } else {
        g_main_armed = false;
        g_main_fired = false;
    }
}

void pio_backup_timer_disarm() {
    if (!g_host_initialized) { return; }
    g_drogue_armed = false;
    g_main_armed = false;
    g_drogue_fired = false;
    g_main_fired = false;
}

bool pio_backup_timer_fired(BackupTimerId id) {
    return (id == BackupTimerId::kDrogue) ? g_drogue_fired : g_main_fired;
}

bool pio_backup_timer_armed(BackupTimerId id) {
    return (id == BackupTimerId::kDrogue) ? g_drogue_armed : g_main_armed;
}

}  // namespace rc

#endif
