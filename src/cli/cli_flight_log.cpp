// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// CLI flight log flush, erase, list, and download commands.

#include "cli/cli_flight_log.h"

#include "active_objects/ao_flight_director.h"
#include "active_objects/ao_logger.h"
#include "active_objects/ao_rcos.h"
#include "drivers/i2c_master.h"
#include "logging/flash_flush.h"
#include "logging/flight_download.h"
#include "logging/flight_log_layout.h"
#include "logging/flight_table.h"
#include "logging/psram_init.h"
#include "logging/ring_buffer.h"
#include "rocketchip/pcm_frame.h"
#include "rocketchip/rc_log.h"
#include "rocketchip/shared_state.h"

// ============================================================================
// Logging / Flight Commands
// ============================================================================

static void print_flush_result(rc::FlushResult result) {
    const rc::FlightTableState* ft = AO_Logger_get_flight_table();
    const uint32_t stored = rc::flush_job_stored();
    switch (result) {
    case rc::FlushResult::kOk:
        rc::rc_log("Flush OK. Flight #%lu saved (%lu frames, %lu sectors).\n",
               (unsigned long)rc::flight_table_count(ft),
               (unsigned long)stored,
               (unsigned long)(stored * rc::kPcmFrameStandardSize + rc::kFlashSectorSize - 1)
                   / rc::kFlashSectorSize);
        break;
    case rc::FlushResult::kFlashFull:
        rc::rc_log("Flash full. Erase flights with 'x' command.\n");
        break;
    case rc::FlushResult::kTableFull:
        rc::rc_log("Flight table full (32 flights). Erase with 'x'.\n");
        break;
    case rc::FlushResult::kEraseError:
        rc::rc_log("Flash erase error.\n");
        break;
    case rc::FlushResult::kWriteError:
        rc::rc_log("Flash write error.\n");
        break;
    case rc::FlushResult::kTableSaveError:
        rc::rc_log("Flight table save error.\n");
        break;
    default:
        rc::rc_log("Flush error: %d\n", static_cast<int>(result));
        break;
    }
}

// 'l': start the flush. AO_RCOS then calls cmd_flush_log_step one time
// each 20 Hz tick, so one flash sector stalls Core 0 for one tick only.
void cmd_flush_log() {
    if (!AO_Logger_is_initialized()) {
        rc::rc_log("Logging not initialized.\n");
        return;
    }
    rc::FlightTableState* ft = AO_Logger_get_flight_table_mut();
    if (!ft->loaded) {
        rc::rc_log("Flight table not loaded.\n");
        return;
    }

    rc::RingBuffer* ring = AO_Logger_get_ring_mut();
    const uint32_t stored = rc::ring_stored_count(ring);
    if (stored == 0) {
        rc::rc_log("No frames in ring buffer.\n");
        return;
    }
    if (AO_RCOS_cal_active() || rc::flush_job_active() || rc::erase_job_active()) {
        rc::rc_log("Busy. Try again.\n");
        return;
    }

    const bool is_psram = (g_psramSize > 0 && g_psramSelfTestPassed &&
                           g_psramFlashSafePassed);
    // 50 Hz logger tick / boxcar ratio (4 -> 12.5 Hz, 8 -> 6.25 Hz);
    // legacy uint8_t FlightLogHeader field truncates to 12/6 until Format 3.
    const uint8_t rate = is_psram ? 12U : 6U;

    rc::rc_log("Flushing %lu frames to flash...\n", (unsigned long)stored);

    const rc::FlightMetadata meta = {};
    rc::FlightSummary summ = {};
    summ.frame_count = stored;

    // Stop ring pushes first, so the frame count and indexes stay fixed
    // until the last sector is written.
    AO_Logger_set_ring_hold(true);
    const rc::FlushResult result = rc::flush_job_begin(ring, ft, &meta, &summ, rate);
    if (result != rc::FlushResult::kOk) {
        AO_Logger_set_ring_hold(false);
        print_flush_result(result);
        return;
    }
    AO_RCOS_start_flush_log();
}

// One flush step (one sector, or the table save at the end). AO_RCOS
// calls it from its tick. Returns true when the job ended.
bool cmd_flush_log_step() {
    // R-17 (2026-05-07 audit): pause Core 1 I2C BEFORE the flash op to
    // prevent the LL-31 race. Each step is one or two flash_safe_execute
    // calls (one multicore_lockout window each). The pause is for this
    // step only, so Core 1 reads sensors between the steps.
    rc::core1_i2c_pause();

    const rc::FlushStep step = rc::flush_job_step();

    // R-15 (2026-05-07 audit): per LL Entry 31, runtime flash_safe_execute()
    // leaves the I2C peripheral in a corrupted state on RP2350 until a
    // peripheral reset clears it. Apply the same reset pattern that
    // ao_rcos.cpp cal_save_to_flash() uses, after each step and on each
    // result. R-17 added the pause BEFORE this point; the reset is still
    // required as belt-and-suspenders against any in-flight transaction
    // that didn't drain in time.
    if (!i2c_master_reset()) {
        rc::rc_log("[WARN] I2C master reset failed after flush\n");
    }
    rc::core1_i2c_resume();

    if (!step.done) {
        return false;
    }
    AO_Logger_set_ring_hold(false);
    print_flush_result(step.result);
    return true;
}

// 'x' after the "yes" confirm (AO_RCOS kEraseConfirm). Starts the erase
// job. AO_RCOS then calls cmd_erase_flights_step one time each tick, so
// one sector erase (45-75 ms) stalls Core 0 for one tick only.
// Returns true if the job started.
bool cli_do_erase_flights() {
    rc::FlightTableState* ft = AO_Logger_get_flight_table_mut();
    const rc::FlushResult r = rc::erase_job_begin(ft);
    if (r == rc::FlushResult::kBusy) {
        rc::rc_log("Busy. Try again.\n");
        return false;
    }
    if (r != rc::FlushResult::kOk) {
        rc::rc_log("Flight table not loaded.\n");
        return false;
    }
    const rc::EraseProgress pr = rc::erase_job_progress();
    rc::rc_log("Erasing flights: table + %lu log sectors, one each tick...\n",
               (unsigned long)pr.log_sectors);
    return true;
}

// One erase step (one flash operation). AO_RCOS calls it from its tick.
// Returns true when the job ended.
bool cmd_erase_flights_step() {
    // Never erase while ARMED or in flight. The table goes first, so a
    // stop here leaves a valid table (logging/flash_job_plan.h).
    if (!AO_FlightDirector_is_ground_state()) {
        rc::erase_job_abort();
        rc::rc_log("Erase stopped: not ground state. Do 'x' again on the ground.\n");
        return true;
    }
    // R-17 (2026-05-07 audit): pause Core 1 I2C BEFORE the flash op to
    // prevent the LL-31 race (in-flight I2C transactions corrupted by
    // multicore_lockout). The pause is for this step only.
    rc::core1_i2c_pause();

    const rc::FlushStep step = rc::erase_job_step();

    // R-15 (2026-05-07 audit): per LL Entry 31, every runtime
    // flash_safe_execute() must be followed by i2c_master_reset(), on
    // each result (same as cal_save_to_flash and cmd_flush_log_step).
    if (!i2c_master_reset()) {
        rc::rc_log("[WARN] I2C master reset failed after erase\n");
    }
    // R-17: resume Core 1 sensor reads.
    rc::core1_i2c_resume();

    const rc::EraseProgress pr = rc::erase_job_progress();
    if (!step.done) {
        if (pr.report) {
            rc::rc_log("Erase %lu/%lu\n", (unsigned long)pr.done,
                       (unsigned long)pr.total);
        }
        return false;
    }
    switch (step.result) {
    case rc::FlushResult::kOk:
        rc::rc_log("All flights erased (%lu log sectors).\n",
                   (unsigned long)pr.log_sectors);
        break;
    case rc::FlushResult::kTableSaveError:
        rc::rc_log("Table erase error.\n");
        break;
    default:
        rc::rc_log("Flash erase error (step %lu/%lu).\n",
                   (unsigned long)(pr.done + 1U), (unsigned long)pr.total);
        break;
    }
    return true;
}

// ============================================================================
// Flight Download
// ============================================================================

void cmd_list_flights() {
    const rc::FlightTableState* ft = AO_Logger_get_flight_table();
    if (!ft->loaded) {
        rc::rc_log("Flight table not loaded.\n");
        return;
    }
    uint32_t count = rc::flight_table_count(ft);
    if (count == 0) {
        rc::rc_log("No flights stored.\n");
        return;
    }
    rc::rc_log("\n  #  Frames  Rate  Sectors  Size(KB)\n");
    rc::rc_log("  -- ------  ----  -------  --------\n");
    for (uint32_t i = 0; i < count; ++i) {
        rc::FlightLogEntry entry = {};
        if (rc::flight_table_get_entry(ft, i, &entry)) {
            uint32_t size_kb = (entry.sector_count * rc::kFlashSectorSize) / 1024;
            rc::rc_log("  %2lu %6lu  %3uHz  %5lu  %6lu\n",
                   (unsigned long)(i + 1),
                   (unsigned long)entry.frame_count,
                   (unsigned)entry.log_rate_hz,
                   (unsigned long)entry.sector_count,
                   (unsigned long)size_kb);
        }
    }
    rc::rc_log("\n  Flash: %.1f%% used (%lu flights)\n\n",
           static_cast<double>(rc::flight_table_used_pct(ft)),
           (unsigned long)count);
}

// read_flight_number() removed — blocking input now in AO_RCOS (non-blocking).
// Flight number input via AO_RCOS_start_download_flight() → cal_ui_handle_flight_num().

// Entry fields come from the CRC-checked table, but a bad frame size would
// divide by zero in the layout and a bad range would read outside the log
// region, so check both before touching flash.
static bool flight_entry_layout_ok(const rc::FlightLogEntry& entry) {
    if (!rc::flight_log_frame_size_valid(entry.frame_size)) {
        return false;
    }
    const uint32_t first_log_sector = rc::kFlightLogStart / rc::kFlashSectorSize;
    const uint32_t end_log_sector = rc::kFlightLogEnd / rc::kFlashSectorSize;
    if (entry.start_sector < first_log_sector ||
        entry.sector_count > end_log_sector - entry.start_sector) {
        return false;
    }
    return rc::flight_log_sectors_needed(entry.frame_count, entry.frame_size) <=
           entry.sector_count;
}

// Download prompt + flight number input are in AO_RCOS (non-blocking).
// This starts the download job (logging/flight_download.h). AO_RCOS then
// calls download_job_step one time each tick. Wire output: the RCBIN
// line, the payload, then RCEND:<crc32>, or RCERR:<reason>:<frames_sent>
// if the host disconnects or stops reading. Returns true if the job
// started.
bool cli_do_download_flight(int num) {
    const rc::FlightTableState* ft = AO_Logger_get_flight_table();
    uint32_t count = rc::flight_table_count(ft);
    if (num < 1 || static_cast<uint32_t>(num) > count) {
        rc::rc_log("Invalid flight number.\n");
        return false;
    }

    rc::FlightLogEntry entry = {};
    if (!rc::flight_table_get_entry(ft, static_cast<uint32_t>(num - 1),
                                     &entry)) {
        rc::rc_log("Failed to read flight entry.\n");
        return false;
    }
    if (!flight_entry_layout_ok(entry)) {
        rc::rc_log("Flight entry has an invalid layout; not downloading.\n");
        return false;
    }

    const rc::DownloadBegin begin =
        rc::download_job_begin(entry, static_cast<uint32_t>(num));
    if (begin == rc::DownloadBegin::kBusy) {
        rc::rc_log("Busy. Try again.\n");
        return false;
    }
    if (begin != rc::DownloadBegin::kOk) {
        rc::rc_log("Flight entry has an invalid layout; not downloading.\n");
        return false;
    }
    return true;
}
