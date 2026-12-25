// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// CLI Format 3 flight log status, Idle-only erase, session list, and LOGDUMP.

#include "cli/cli_flight_log.h"

#include <array>

#include "active_objects/ao_flight_director.h"
#include "active_objects/ao_logger.h"
#include "active_objects/ao_rcos.h"
#include "core1/sensor_core1.h"
#include "logging/log_page_download.h"
#include "logging/log_store.h"
#include "logging/logger_hsm/logger_hsm_run.h"
#include "rocketchip/rc_log.h"

void cmd_flush_log() {
    if (!AO_Logger_is_initialized()) {
        rc::rc_log("Logging not initialized.\n");
        return;
    }
    const rc::logging::FlightLoggerTelemetry t = AO_Logger_get_telemetry();
    const rc::log_store::LogStoreStats s = AO_Logger_get_store_stats();
    const rc::diag::Core0WcetTracker* w = AO_Logger_get_wcet();
    const float pct = (s.total_pages > 0U)
        ? (100.0F * static_cast<float>(s.used_pages) / static_cast<float>(s.total_pages))
        : 0.0F;

    rc::rc_log("\n--- Format 3 CCSDS Logger Status ---\n");
    rc::rc_log("  HSM State:    %s (sid=%u, seq=%lu%s)\n",
               logger_hsm_state_name(t.state),
               static_cast<unsigned>(t.active_session_id),
               static_cast<unsigned long>(t.active_page_seq),
               t.recovery_session ? ", RECOVERY" : "");
    rc::rc_log("  Storage:      %lu/%lu pages (%.1f%%), %u sessions, %lu torn\n",
               static_cast<unsigned long>(s.used_pages),
               static_cast<unsigned long>(s.total_pages),
               static_cast<double>(pct),
               static_cast<unsigned>(s.session_count),
               static_cast<unsigned long>(s.torn_pages));
    rc::rc_log("  Pages:        staged=%lu written=%lu pending=%lu drops=%lu/%lu\n",
               static_cast<unsigned long>(t.pages_staged),
               static_cast<unsigned long>(t.pages_written),
               static_cast<unsigned long>(t.pending_pages),
               static_cast<unsigned long>(t.dropped_packets),
               static_cast<unsigned long>(t.dropped_pages));
    rc::rc_log("  IMU FIFO:     %s overflows=%lu\n",
               core1_imu_fifo_active() ? "ON" : "OFF",
               static_cast<unsigned long>(core1_fifo_overflow_count()));
    if (w != nullptr) {
        rc::rc_log("  Core0 WCET:   ao_sum=%lu us flash_max=%lu us combined=%lu/%lu us\n",
                   static_cast<unsigned long>(w->sum_ao_wcet_us()),
                   static_cast<unsigned long>(w->flash_prog_max_us()),
                   static_cast<unsigned long>(w->combined_wcet_us(true)),
                   static_cast<unsigned long>(rc::diag::kCore0WcetBudgetUs));
    }
    rc::rc_log("\n");
}

bool cmd_flush_log_step() {
    return true;
}

bool cli_do_erase_flights() {
    if (!AO_Logger_is_initialized()) {
        rc::rc_log("Logging not initialized.\n");
        return false;
    }
    if (!AO_FlightDirector_is_ground_state() ||
        (AO_Logger_state() != LOGGER_HSM_IDLE)) {
        rc::rc_log("Erase refused: requires IDLE logger & ground state.\n");
        return false;
    }
    if (AO_Logger_erase_active() || rc::logging::page_download_active()) {
        rc::rc_log("Busy. Try again.\n");
        return false;
    }
    if (!AO_Logger_request_erase()) {
        rc::rc_log("Nothing to erase (or erase refused).\n");
        return false;
    }
    uint32_t done = 0U;
    uint32_t total = 0U;
    AO_Logger_erase_progress(&done, &total);
    rc::rc_log("Erasing %lu used log sectors top-down in IDLE...\n",
               static_cast<unsigned long>(total));
    return true;
}

bool cmd_erase_flights_step() {
    return !AO_Logger_erase_active();
}

void cmd_list_flights() {
    if (!AO_Logger_is_initialized()) {
        rc::rc_log("Logging not initialized.\n");
        return;
    }
    std::array<rc::log_store::SessionSpan, rc::log_store::kMaxSessions> spans{};
    const uint16_t count = AO_Logger_list_sessions(spans.data(), spans.size());
    const rc::log_store::LogStoreStats s = AO_Logger_get_store_stats();
    if (count == 0U) {
        rc::rc_log("No flights stored (%lu pages free, state=%s).\n",
                   static_cast<unsigned long>(s.free_pages),
                   logger_hsm_state_name(AO_Logger_state()));
        return;
    }
    rc::rc_log("\n  #  Session  Fmt  Pages  Size(KB)  Flags\n");
    rc::rc_log("  -- -------  ---  -----  --------  -----\n");
    for (uint16_t i = 0U; i < count; ++i) {
        const rc::log_store::SessionSpan& sp = spans[i];
        const uint32_t size_kb = (sp.total_bytes + 1023U) / 1024U;
        rc::rc_log("  %2u  %6u   v%u  %5lu  %8lu  %s\n",
                   static_cast<unsigned>(i + 1U),
                   static_cast<unsigned>(sp.session_id),
                   static_cast<unsigned>(sp.format_version),
                   static_cast<unsigned long>(sp.page_count),
                   static_cast<unsigned long>(size_kb),
                   sp.has_recovery_flag ? "REC" : "-");
    }
    const float pct = (s.total_pages > 0U)
        ? (100.0F * static_cast<float>(s.used_pages) / static_cast<float>(s.total_pages))
        : 0.0F;
    rc::rc_log("\n  Flash: %.1f%% used (%u sessions, %lu pages free, %lu torn)\n\n",
               static_cast<double>(pct),
               static_cast<unsigned>(count),
               static_cast<unsigned long>(s.free_pages),
               static_cast<unsigned long>(s.torn_pages));
}

bool cli_do_download_flight(int num) {
    if (!AO_Logger_is_initialized()) {
        rc::rc_log("Logging not initialized.\n");
        return false;
    }
    std::array<rc::log_store::SessionSpan, rc::log_store::kMaxSessions> spans{};
    const uint16_t count = AO_Logger_list_sessions(spans.data(), spans.size());
    if ((num < 1) || (static_cast<uint32_t>(num) > count)) {
        rc::rc_log("Invalid flight number.\n");
        return false;
    }
    const rc::logging::PageDownloadBegin r =
        rc::logging::page_download_begin(spans[static_cast<size_t>(num - 1)]);
    if (r == rc::logging::PageDownloadBegin::kBusy) {
        rc::rc_log("Busy. Try again.\n");
        return false;
    }
    if (r != rc::logging::PageDownloadBegin::kOk) {
        rc::rc_log("Flight session empty or invalid.\n");
        return false;
    }
    return true;
}
