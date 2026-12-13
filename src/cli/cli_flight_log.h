// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// RC_OS CLI — Flight Log Flush, Erase, List, and Download Commands
//
// Part of the RC_OS CLI subsystem. Coordinates non-blocking flash log jobs
// stepped by AO_RCOS.
//============================================================================
#ifndef ROCKETCHIP_CLI_FLIGHT_LOG_H
#define ROCKETCHIP_CLI_FLIGHT_LOG_H

// 'l': start a non-blocking flush. AO_RCOS calls cmd_flush_log_step each
// tick until it returns true (one flash sector each call).
void cmd_flush_log();
bool cmd_flush_log_step();

// 'x' after confirm: start/step non-blocking flight log erase.
bool cli_do_erase_flights();
bool cmd_erase_flights_step();

void cmd_list_flights();
bool cli_do_download_flight(int num);

#endif // ROCKETCHIP_CLI_FLIGHT_LOG_H
