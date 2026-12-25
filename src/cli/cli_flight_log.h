// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// RC_OS CLI — Format 3 Flight Log Status, Erase, List, and Download Commands
//============================================================================
#ifndef ROCKETCHIP_CLI_FLIGHT_LOG_H
#define ROCKETCHIP_CLI_FLIGHT_LOG_H

// 'l': print Format 3 logger HSM, storage, FIFO, and WCET status.
void cmd_flush_log();
bool cmd_flush_log_step();

// 'x' after YES confirm: request Idle-only top-down NOR log erase.
bool cli_do_erase_flights();
bool cmd_erase_flights_step();

// 'g': list Format 3 sessions discovered by NorFlashLogStore scan.
void cmd_list_flights();

// 'd': start non-blocking LOGDUMP raw SPG1 page stream for 1-based flight #.
bool cli_do_download_flight(int num);

#endif  // ROCKETCHIP_CLI_FLIGHT_LOG_H
