// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// RC_OS CLI — Radio and Station GPS Status Commands
//
// Part of the RC_OS CLI subsystem. Pure command/display code — reads
// state from AO_Radio, AO_Telemetry, and GPS drivers.
//============================================================================
#ifndef ROCKETCHIP_CLI_RADIO_GPS_H
#define ROCKETCHIP_CLI_RADIO_GPS_H

// Station RX telemetry display (station mode 's' key)
void cli_print_station_status();

void cmd_radio_status();
void cmd_station_gps();
void cmd_station_distance();

#endif // ROCKETCHIP_CLI_RADIO_GPS_H
