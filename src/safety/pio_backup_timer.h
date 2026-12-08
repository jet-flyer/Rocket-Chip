// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
#ifndef ROCKETCHIP_SAFETY_PIO_BACKUP_TIMER_H
#define ROCKETCHIP_SAFETY_PIO_BACKUP_TIMER_H

// PIO-based backup deployment timers.
//
// WIP (R-39): unvetted evaluation code — compiled only with
// ROCKETCHIP_DEV_MODE=ON and ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER=ON, and gated
// by MissionProfile::pio_backup_timer_en (default false in all profiles).
//
// Two autonomous countdown timers (drogue + main) on PIO2.
// Loaded at ARM time, fire pyro GPIOs on expiry.
// Cancelled on successful smart deployment.
// Completely independent of ARM cores — survives crashes.
//
// Each SM drives the pin it was given at init (drogue SM → drogue pin,
// main SM → main pin). Timeout seconds come from the profile
// (DROGUE_TIMER_S / MAIN_TIMER_S). Channel routing is not a cfg field.

#include <cstdint>
#include "flight_director/mission_profile.h"

namespace rc {

// Timer IDs
enum class BackupTimerId : uint8_t {
    kDrogue = 0,
    kMain = 1,
};

// Initialize backup timer system on PIO2.
// drogue_pin, main_pin: GPIO pins for pyro channels (0xFF = disabled).
// Returns false if PIO resources unavailable.
bool pio_backup_timer_init(uint8_t drogue_pin, uint8_t main_pin);

// Arm enabled timers: start countdown.
// Channels with .enabled == false are skipped (0 is not used as disabled).
// Called on SIG_ARM command.
void pio_backup_timer_arm(OptionalParam<float> drogue_timeout_s,
                          OptionalParam<float> main_timeout_s);

// Cancel a specific timer (successful smart deploy).
// Stops the PIO SM. Idempotent — safe to call multiple times.
void pio_backup_timer_cancel(BackupTimerId id);

// Disarm both timers and clear PIO instruction memory.
// Called on SIG_DISARM or SIG_RESET.
void pio_backup_timer_disarm();

// Check if a timer has fired (for diagnostics).
bool pio_backup_timer_fired(BackupTimerId id);

// Check if a timer is armed and counting.
bool pio_backup_timer_armed(BackupTimerId id);

}  // namespace rc

#endif  // ROCKETCHIP_SAFETY_PIO_BACKUP_TIMER_H
