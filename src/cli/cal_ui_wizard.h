// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// RC_OS Calibration & Non-Blocking Input UI Wizard
//
// Extracted from ao_rcos.cpp (Step 4.5b). Driven at 20 Hz by AO_RCOS.
// Owns calibration prompts, 6-pos / mag wizards, reset/erase confirms,
// and flight number input state.
//============================================================================
#ifndef ROCKETCHIP_CAL_UI_WIZARD_H
#define ROCKETCHIP_CAL_UI_WIZARD_H

void cal_ui_wizard_init();
void cal_ui_wizard_tick(bool ao_queue_nonempty);
bool cal_ui_wizard_active();
bool cal_ui_wizard_owns_keys();

void cal_ui_start_gyro();
void cal_ui_start_level();
void cal_ui_start_baro();
void cal_ui_start_6pos();
void cal_ui_start_mag();
void cal_ui_start_wizard();
void cal_ui_start_reset();
void cal_ui_start_save();
void cal_ui_start_erase_flights();
void cal_ui_start_flush_log();
void cal_ui_start_download_flight();

#endif // ROCKETCHIP_CAL_UI_WIZARD_H
