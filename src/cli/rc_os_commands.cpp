// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// CLI command handlers — shared dispatchers (beacon, radio-off notice, T2 cheat).
// Domain screens and jobs live in cli_hw_status, cli_sensor_eskf,
// cli_flight_log, and cli_radio_gps.

#include "cli/rc_os_commands.h"

#include "active_objects/ao_rcos.h"
#include "active_objects/ao_telemetry.h"
#include "rocketchip/ao_signals.h"
#include "rocketchip/job.h"
#include "rocketchip/rc_log.h"

// MAVLink command IDs (common.h values; avoid pulling mavlink.h here).
static constexpr uint16_t kMavCmdBeacon = 31010;          // MAV_CMD_USER_1

#if defined(ROCKETCHIP_RADIO_OFF)
// Same line on the USB connect banner (cli_print_boot_summary),
// debug `b` (cli_print_hw_status), radio status `t`, and station status.
// DBG_PRINT in AO_Radio_start is before CDC is up (ao_radio.cpp).
void cli_print_radio_disabled_by_build() {
    rc::rc_log("[OFF ] Radio: disabled by build (ROCKETCHIP_RADIO_OFF), no Starcom MAC\n");
}
#endif

// Find-me beacon. SIG_BEACON_MANUAL -> Notify white 2 Hz. Any phase.
// Clears on SIG_PHASE_CHANGE out of {LANDED, ABORT}.
// Static event: QP stores the pointer (LL 35).
// Vehicle publishes locally; station sends MAV_CMD_USER_1 (same vehicle path).
void cmd_findme_beacon() {
    if constexpr (job::kRadioModeRx) {
        // Station — tracked command; param1 unused by MAV_CMD_USER_1.
        AO_Telemetry_send_tracked_command(kMavCmdBeacon, 0.0F);
        rc::rc_log("[CMD] find-me beacon command sent, waiting for ACK...\n");
    } else {
        // Vehicle — publish directly to local AO_Notify.
        static QEvt const kFindmeEvt = QEVT_INITIALIZER(rc::SIG_BEACON_MANUAL);
        QActive_publish_(&kFindmeEvt, AO_RCOS, AO_RCOS->prio);
        rc::rc_log("[CMD] find-me beacon ON (manual) — white 2Hz until state change\n");
    }
}
