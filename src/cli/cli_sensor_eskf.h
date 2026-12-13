// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// RC_OS CLI — Sensor and ESKF Status Displays
//
// Part of the RC_OS CLI subsystem. Pure display code — reads state from
// sensor seqlock, calibration manager, and ESKF runner, owns no state.
//============================================================================
#ifndef ROCKETCHIP_CLI_SENSOR_ESKF_H
#define ROCKETCHIP_CLI_SENSOR_ESKF_H

// Sensor status display (vehicle mode 's' key)
void cli_print_sensor_status();

// Compact ESKF live output (1Hz, 'e' key)
void cli_print_eskf_live();

#endif // ROCKETCHIP_CLI_SENSOR_ESKF_H
