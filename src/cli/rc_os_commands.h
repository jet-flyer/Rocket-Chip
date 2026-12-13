// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// RC_OS Commands — Umbrella Header and Shared Command Dispatchers
//
// Part of the RC_OS CLI subsystem. Re-exports split display/command headers
// (cli_hw_status, cli_sensor_eskf, cli_flight_log, cli_radio_gps) and
// declares shared top-level commands.
//============================================================================
#ifndef ROCKETCHIP_RC_OS_COMMANDS_H
#define ROCKETCHIP_RC_OS_COMMANDS_H

#include "cli/cli_flight_log.h"
#include "cli/cli_hw_status.h"
#include "cli/cli_radio_gps.h"
#include "cli/cli_sensor_eskf.h"

#if defined(ROCKETCHIP_RADIO_OFF)
// Shared radio-disabled notice printed by boot/hw/station/radio screens.
void cli_print_radio_disabled_by_build();
#endif

// Manual beacon ('b'). SIG_BEACON_MANUAL -> Notify pure-white 2 Hz.
// Valid in any phase; clears on the next non-recovery phase change.
void cmd_findme_beacon();

#endif // ROCKETCHIP_RC_OS_COMMANDS_H
