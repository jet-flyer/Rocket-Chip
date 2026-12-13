// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// RC_OS CLI — Hardware Status, Boot Summary, and Preflight Displays
//
// Part of the RC_OS CLI subsystem. Pure display/diagnostic code — reads
// state from AO public APIs, health monitor, and hardware drivers.
//============================================================================
#ifndef ROCKETCHIP_CLI_HW_STATUS_H
#define ROCKETCHIP_CLI_HW_STATUS_H

// Compact boot summary (auto-printed on connect)
void cli_print_boot_summary();

// Full hardware init detail ('b' Boot Log key)
void cli_print_hw_status();

// Debug 'i' — 7-bit scan; skips PA1010D 0x10 at this job edge.
void cli_print_i2c_scan();

// Full boot output (summary + HW detail, first connect only)
void cli_print_boot_status();

// Preflight Go/No-Go poll ('p')
void cli_print_preflight();

#endif // ROCKETCHIP_CLI_HW_STATUS_H
