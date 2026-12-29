// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
#ifndef ROCKETCHIP_SAFETY_PIO_BACKUP_TIMER_H
#define ROCKETCHIP_SAFETY_PIO_BACKUP_TIMER_H

// PIO-based backup deployment timers.
//
// WIP (R-39): compiled only with ROCKETCHIP_DEV_MODE=ON and
// ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER=ON, and gated by
// MissionProfile::pio_backup_timer_en (default false in all profiles).
// Hardware verification awaits real HPR pyro pins (R-39 item 3d).
//
// Two autonomous countdown timers (drogue + main) on PIO2.
// Started on launch (FlightPhase::kBoost), never while sitting armed on pad.
// Cancelled on successful smart deployment; disarmed on return to kIdle/kLanded.
// Completely independent of ARM cores — survives crashes.
//
// Each SM drives the pin it was given at init (drogue SM -> drogue pin,
// main SM -> main pin). Timeout seconds come from the profile
// (DROGUE_TIMER_S / MAIN_TIMER_S). Channel routing is not a cfg field.

#include <cstdint>
#include "flight_director/flight_state.h"
#include "flight_director/mission_profile.h"

namespace rc {

// PIO2 SM clock rate (1 us/tick) and nominal e-match pulse width (200 ms).
inline constexpr uint32_t kPioBackupSmClockHz = 1000000U;
inline constexpr uint32_t kPioBackupPulseUs = 200000U;
inline constexpr uint32_t kPioBackupPulseTicks = kPioBackupPulseUs - 1U;

// Timer IDs
enum class BackupTimerId : uint8_t {
    kDrogue = 0,
    kMain = 1,
};

// Pure countdown conversion helper: returns 0 when disabled/invalid, else
// clamped [1, UINT32_MAX] tick count for the 1 MHz PIO countdown loop.
uint32_t pio_backup_timeout_to_ticks(OptionalParam<float> timeout_s);

// Phase policy helpers (R-39 3a): arm only on liftoff (kBoost), disarm on
// any transition into kIdle (DISARM, auto-DISARM, timeout, RESET) or kLanded.
bool pio_backup_should_arm_on_phase(FlightPhase phase);
bool pio_backup_should_disarm_on_phase(FlightPhase phase);

// Initialize backup timer system on PIO2.
// drogue_pin, main_pin: GPIO pins for pyro channels (0xFF = disabled).
// Returns false if PIO resources unavailable.
bool pio_backup_timer_init(uint8_t drogue_pin, uint8_t main_pin);

// Arm enabled timers: start countdown with 200 ms ignition pulse.
// Channels with .enabled == false are skipped (0 is not used as disabled).
// Called on launch (FlightPhase::kBoost).
void pio_backup_timer_arm(OptionalParam<float> drogue_timeout_s,
                          OptionalParam<float> main_timeout_s);

// Cancel a specific timer (successful smart deploy).
// Stops the PIO SM, clears its FIFOs, and drives the pin LOW. Idempotent.
void pio_backup_timer_cancel(BackupTimerId id);

// Disarm both timers, clear FIFOs, and return pins to SIO LOW.
// Called on return to kIdle or kLanded (including auto-DISARM and timeout).
void pio_backup_timer_disarm();

// Check if a timer has fired (hardware-latched per-SM RX FIFO completion token).
bool pio_backup_timer_fired(BackupTimerId id);

// Check if a timer is armed and counting.
bool pio_backup_timer_armed(BackupTimerId id);

#ifdef ROCKETCHIP_HOST_TEST
void pio_backup_timer_host_reset();
void pio_backup_timer_host_simulate_fire(BackupTimerId id);
uint32_t pio_backup_timer_host_last_countdown(BackupTimerId id);
uint32_t pio_backup_timer_host_last_pulse_ticks(BackupTimerId id);
#endif

}  // namespace rc

#endif  // ROCKETCHIP_SAFETY_PIO_BACKUP_TIMER_H
