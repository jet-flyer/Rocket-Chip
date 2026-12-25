// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// AO_Logger — Format 3 CCSDS Flight Data Logger Active Object
//
// Owns rc::logging::FlightLogger (STARS HSM), NorFlashLogStore (vtable-free),
// and Stage 2A Core0WcetTracker. Zero PSRAM dependency, zero heap.
//
// Architectural invariants:
//   - Zero flash_safe_execute() calls inside AO_Logger handlers (AO
//     Commandment IV). All NOR flash page programs (<= 1 x 256 B) and
//     Idle-only sector erases (<= 1 x 4 KB) run from qv_idle_bridge() via
//     AO_Logger_service_flash_step().
//   - AO_Telemetry_set_telem_snapshot() is completely decoupled from log
//     state and decimation.
//============================================================================
#ifndef ROCKETCHIP_AO_LOGGER_H
#define ROCKETCHIP_AO_LOGGER_H

extern "C" {
#include "qp_port.h"
}

#include <cstddef>
#include <cstdint>

#include "diag/core0_wcet.h"
#include "logging/flight_logger.h"
#include "logging/log_ccsds_codecs_gen.h"
#include "logging/log_store.h"

namespace rc {
struct FusedState;
}
struct shared_sensor_data_t;

extern QActive * const AO_Logger;

// Start AO_Logger on vehicle role. Scans NOR flash, checks watchdog scratch
// for mid-flight reset recovery, and starts the 50 Hz logging/telemetry tick.
void AO_Logger_start(uint8_t prio);

// Called from qv_idle_bridge() on vehicle role (AO Commandment IV).
// Executes at most ONE 256 B NOR page program OR ONE 4 KB Idle-only sector
// erase per QV idle turn.
void AO_Logger_service_flash_step();

// Read-only status and storage queries (safe on all roles).
bool AO_Logger_is_initialized();
bool AO_Logger_has_storage_space();
LoggerHsmState AO_Logger_state();
rc::logging::FlightLoggerTelemetry AO_Logger_get_telemetry();
rc::log_store::LogStoreStats AO_Logger_get_store_stats();
const rc::diag::Core0WcetTracker* AO_Logger_get_wcet();

// Session table & O(1) random-access reader (shared by CLI LOGDUMP & CFDP).
uint16_t AO_Logger_list_sessions(rc::log_store::SessionSpan* out,
                                 size_t max_out);
bool AO_Logger_find_session(uint16_t session_id,
                            rc::log_store::SessionSpan* out);
size_t AO_Logger_read_session(uint16_t session_id, uint32_t byte_offset,
                              uint8_t* out, size_t max_len);

// Strictly Idle-only non-blocking top-down erase control.
bool AO_Logger_request_erase();
bool AO_Logger_erase_active();
void AO_Logger_erase_progress(uint32_t* done_sectors, uint32_t* total_sectors);

// Discrete flight event logger (APID 0x015 LogEventTm).
void AO_Logger_log_event(rc::log_ccsds::LogEventId id,
                         uint8_t d0 = 0U, uint8_t d1 = 0U,
                         uint8_t d2 = 0U, uint8_t d3 = 0U,
                         bool flush_urgent = true);

// Build FusedState from ESKF + sensor snapshot.
// Shared utility used by AO_Logger (50 Hz) and AO_FlightDirector (100 Hz).
void AO_Logger_populate_fused_state(rc::FusedState& fused,
                                    const shared_sensor_data_t& snap);

#if defined(ROCKETCHIP_DEV_MODE)
// DEV_MODE manual start/stop toggle for desk/shake bench captures.
void AO_Logger_dev_toggle_manual();
#endif

#endif  // ROCKETCHIP_AO_LOGGER_H
