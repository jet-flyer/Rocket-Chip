// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// RC_OS Calibration & Non-Blocking Input UI Wizard
//
// 20 Hz UI state machine extracted verbatim from ao_rcos.cpp (Step 4.5b).
//============================================================================

#include "cli/cal_ui_wizard.h"
#include "cli/cli_flight_log.h"
#include "cli/rc_os.h"

#include "active_objects/ao_flight_director.h"
#include "active_objects/ao_logger.h"
#include "active_objects/ao_notify.h"
#include "calibration/cal_hooks.h"
#include "calibration/calibration_manager.h"
#include "drivers/i2c_master.h"
#include "logging/flash_job_plan.h"
#include "logging/log_page_download.h"
#include "rocketchip/led_patterns.h"
#include "rocketchip/rc_log.h"
#include "rocketchip/shared_state.h"

#include "pico/stdio_usb.h"
#include "pico/time.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

// ============================================================================
// Calibration UI State Machine
// ============================================================================

enum class CalUiState : uint8_t {
    kIdle = 0,
    // Async cals (gyro, level, baro) — Core 1 feeds, poll completion
    kAsyncPrompt,        // "ENTER to start, ESC to cancel" — wait for keypress
    kAsyncWaiting,
    // 6-position accel
    k6posPrompt,         // Print "Place in position N, press Enter"
    k6posSampling,       // Collecting, show progress
    k6posValidating,     // Finalize position, check result
    // Compass
    kMagPrompt,          // "ENTER to start, ESC to cancel" for mag
    kMagCollecting,      // Collecting mag samples, show progress/coverage
    // Common
    kComputing,          // Running fit (6pos or mag)
    kResult,             // Show pass/fail, auto-save
    // Blocking-replacement states (non-blocking char-by-char input)
    kResetConfirm,       // Reading "YES" + Enter for cal reset
    kEraseConfirm,       // Reading "YES" + Enter for flight erase
    kFlightNumInput,     // Reading flight number for download
    kFlushLog,           // 'l' flush: one flash sector each tick
    kEraseFlights,       // 'x' erase: one flash operation each tick
    kDownloadFlight,     // 'd' download: one bounded USB step each tick
    // Wizard mode
    kWizardNext,         // Advance to next wizard step
};

// Wizard step indices
static constexpr uint8_t kWizardGyro   = 0;
static constexpr uint8_t kWizardLevel  = 1;
static constexpr uint8_t kWizard6pos   = 2;
static constexpr uint8_t kWizardMag    = 3;
static constexpr uint8_t kWizardDone   = 4;

// Progress display granularity
static constexpr uint8_t  kCalProgressStep = 10;   // Print dot every 10%
static constexpr uint32_t kNeoFlashMs      = 1000;  // LED flash after step

// Mag cal display intervals
static constexpr uint16_t kMagProgressInterval = 25;   // Print every N samples
static constexpr uint16_t kMagMinSamples       = 50;   // Minimum for fit

// 6-pos position count (mirrors calibration_manager)
static constexpr uint8_t kAccel6posPositions = 6;

// Per-position instructions
static const char* const kPositionInstructions[kAccel6posPositions] = {
    "Place board FLAT on table, component side UP",
    "Stand board on its LEFT edge",
    "Stand board on its RIGHT edge",
    "Stand board on USB connector end (nose down)",
    "Stand board on opposite end from USB (nose up)",
    "Place board FLAT on table, component side DOWN (inverted)"
};

struct CalUiContext {
    // Calibration UI state
    CalUiState cal_ui_state;
    uint8_t    cal_async_type;       // 0=gyro, 1=level, 2=baro (for kAsyncPrompt)
    uint8_t    cal_6pos_position;    // 0-5 for current position
    uint8_t    cal_wizard_step;      // 0-3 for wizard sequence
    bool       cal_wizard_active;    // Running full wizard vs single cal
    uint8_t    cal_last_progress;    // Last progress % for dot printing
    bool       cal_is_6pos;          // True if current compute is 6pos (vs mag)

    // Mag cal tracking
    uint16_t   mag_last_printed_count;
    uint32_t   mag_total_reads;
    uint32_t   mag_reject_close;
    uint32_t   mag_reject_range;

    // Reset confirmation state
    char       confirm_buf[8];
    uint8_t    confirm_idx;
    uint8_t    confirm_timeout_ticks;   // 10s at 20Hz = 200 ticks

    // Wizard counters
    uint8_t    wizard_passed;
    uint8_t    wizard_failed;
    uint8_t    wizard_skipped;
};

static CalUiContext s_ui;

// ============================================================================
// Calibration UI — LED helper
// ============================================================================

static void cal_neo(uint8_t mode) {
    // IVP-116: translate legacy kCalNeo* pattern codes to CalIntent.
    // Caller sites still use the kCalNeo* constants for readability; this
    // shim maps them to the typed intent posted to AO_Notify.
    using rc::notify::CalIntent;
    CalIntent intent;
    switch (mode) {
        case kCalNeoGyro:        intent = CalIntent::kGyro;        break;
        case kCalNeoLevel:       intent = CalIntent::kLevel;       break;
        case kCalNeoBaro:        intent = CalIntent::kBaro;        break;
        case kCalNeoAccelWait:   intent = CalIntent::kAccelWait;   break;
        case kCalNeoAccelSample: intent = CalIntent::kAccelSample; break;
        case kCalNeoMag:         intent = CalIntent::kMag;         break;
        case kCalNeoSuccess:     intent = CalIntent::kSuccess;     break;
        case kCalNeoFail:        intent = CalIntent::kFail;        break;
        case kCalNeoOff:
        default:                 intent = CalIntent::kNone;        break;
    }
    AO_Notify_post_cal_intent(intent);
}

// ============================================================================
// Calibration UI — save helper (shared by 6-pos and mag)
// ============================================================================

static void cal_save_to_flash() {
    if (!AO_FlightDirector_is_ground_state() ||
        (AO_Logger_state() != LOGGER_HSM_IDLE) ||
        AO_Logger_erase_active()) {
        rc::rc_log("Cal save refused: requires ground state & IDLE logger.\n");
        return;
    }
    rc::rc_log("Saving to flash...");
    // R-17 (2026-05-07 audit): pause Core 1's I2C reads BEFORE flash op.
    // Without this, multicore_lockout halts Core 1's CPU but in-flight
    // DW_apb_i2c transactions outlive the lockout entry, get abandoned at
    // the APB bridge 65535-cycle timeout (datasheet §2.1.4), and corrupt
    // the peripheral. LL Entry 31's i2c_master_reset is the recovery; the
    // pause is the prevention. See R-11 SPIN model + R-17 PR notes.
    rc::core1_i2c_pause();
    cal_result_t save_result = calibration_save();
    if (save_result == CAL_RESULT_OK) {
        rc::rc_log(" OK!\n");
    } else {
        rc::rc_log(" FAILED (%d)\n", save_result);
    }
    if (!i2c_master_reset()) {
        rc::rc_log("[WARN] I2C master reset failed after save\n");
    }
    rc::core1_i2c_resume();
    // Signal Core 1 to reload calibration
    cal_post_hook();
}

// ============================================================================
// Calibration UI — State Machine Tick (20Hz)
// ============================================================================

// Read one key without blocking. Returns the character, or PICO_ERROR_TIMEOUT.
static int cal_ui_read_key() {
    return getchar_timeout_us(0);
}

// Transition helper: go to wizard next step or idle
static CalUiState cal_ui_next_or_idle() {
    return s_ui.cal_wizard_active ? CalUiState::kWizardNext : CalUiState::kIdle;
}

// ---- Async cal prompt: wait for ENTER before starting ----
static constexpr uint8_t kAsyncGyro  = 0;
static constexpr uint8_t kAsyncLevel = 1;
static constexpr uint8_t kAsyncBaro  = 2;

static void cal_ui_start_async_cal() {
    cal_result_t r = CAL_RESULT_BUSY;
    uint8_t neo = kCalNeoOff;
    switch (s_ui.cal_async_type) {
    case kAsyncGyro:
        r = calibration_start_gyro();
        neo = kCalNeoGyro;
        break;
    case kAsyncLevel:
        r = calibration_start_accel_level();
        neo = kCalNeoLevel;
        break;
    case kAsyncBaro:
        r = calibration_start_baro();
        neo = kCalNeoBaro;
        break;
    }
    if (r != CAL_RESULT_OK) {
        rc::rc_log("ERROR: Failed to start cal (%d)\n", static_cast<int>(r));
        if (s_ui.cal_wizard_active) { s_ui.wizard_failed++; }
        s_ui.cal_ui_state = cal_ui_next_or_idle();
        return;
    }
    rc::rc_log("Sampling");
    cal_neo(neo);
    s_ui.cal_last_progress = 0;
    s_ui.cal_ui_state = CalUiState::kAsyncWaiting;
}

static void cal_ui_handle_async_prompt() {
    if (!stdio_usb_connected()) {
        cal_neo(kCalNeoOff);
        s_ui.cal_wizard_active = false;
        s_ui.cal_ui_state = CalUiState::kIdle;
        return;
    }
    int ch = cal_ui_read_key();
    if (ch == 27 || ch == 'x' || ch == 'X') {
        rc::rc_log("Skipped.\n");
        if (s_ui.cal_wizard_active) { s_ui.wizard_skipped++; }
        s_ui.cal_ui_state = cal_ui_next_or_idle();
        return;
    }
    if (ch == '\r' || ch == '\n') {
        cal_ui_start_async_cal();
        return;
    }
    // Ignore other keys — keep waiting
}

// ---- Async cals (gyro, level, baro) ----
static void cal_ui_handle_async_waiting() {
    int ch = cal_ui_read_key();
    if (ch == 27 || ch == 'x' || ch == 'X') {
        calibration_cancel();
        rc::rc_log("\nCancelled.\n");
        cal_neo(kCalNeoOff);
        s_ui.cal_ui_state = CalUiState::kIdle;
        if (s_ui.cal_wizard_active) {
            s_ui.wizard_skipped++;
            s_ui.cal_ui_state = CalUiState::kWizardNext;
        }
        return;
    }
    if (!stdio_usb_connected()) {
        calibration_cancel();
        cal_neo(kCalNeoOff);
        s_ui.cal_wizard_active = false;
        s_ui.cal_ui_state = CalUiState::kIdle;
        return;
    }

    // Progress dots
    uint8_t progress = calibration_get_progress();
    if (progress / kCalProgressStep > s_ui.cal_last_progress / kCalProgressStep) {
        rc::rc_log(".");
    }
    s_ui.cal_last_progress = progress;

    // Check completion
    if (!calibration_is_active()) {
        cal_state_t state = calibration_manager_get_state();
        if (state == CAL_STATE_COMPLETE) {
            rc::rc_log(" OK!\n");
            calibration_reset_state();
            cal_save_to_flash();
            cal_neo(kCalNeoSuccess);
            if (s_ui.cal_wizard_active) { s_ui.wizard_passed++; }
        } else {
            cal_result_t result = calibration_get_result();
            if (result == CAL_RESULT_MOTION_DETECTED) {
                rc::rc_log(" FAILED - motion detected!\n");
            } else {
                rc::rc_log(" FAILED (%d)\n", result);
            }
            calibration_reset_state();
            cal_neo(kCalNeoFail);
            if (s_ui.cal_wizard_active) { s_ui.wizard_failed++; }
        }
        s_ui.cal_ui_state = cal_ui_next_or_idle();
    }
}

// ---- 6-pos: prompt for position ----
static void cal_ui_handle_6pos_prompt() {
    int ch = cal_ui_read_key();
    if (ch == 27 || ch == 'x' || ch == 'X') {
        rc::rc_log("\nCalibration cancelled.\n");
        calibration_reset_6pos();
        cal_neo(kCalNeoOff);
        if (s_ui.cal_wizard_active) { s_ui.wizard_skipped++; }
        s_ui.cal_ui_state = cal_ui_next_or_idle();
        return;
    }
    if (!stdio_usb_connected()) {
        calibration_reset_6pos();
        cal_neo(kCalNeoOff);
        s_ui.cal_wizard_active = false;
        s_ui.cal_ui_state = CalUiState::kIdle;
        return;
    }
    if (ch == '\r' || ch == '\n') {
        cal_result_t r = calibration_start_6pos_position(s_ui.cal_6pos_position);
        if (r != CAL_RESULT_OK) {
            rc::rc_log("ERROR: Failed to start position %d (%d)\n",
                   s_ui.cal_6pos_position + 1, r);
            calibration_reset_6pos();
            cal_neo(kCalNeoFail);
            if (s_ui.cal_wizard_active) { s_ui.wizard_failed++; }
            s_ui.cal_ui_state = cal_ui_next_or_idle();
            return;
        }
        rc::rc_log("  Sampling... hold still");
        cal_neo(kCalNeoAccelSample);
        s_ui.cal_ui_state = CalUiState::k6posSampling;
    }
}

// ---- 6-pos: collecting samples ----
static void cal_ui_handle_6pos_sampling() {
    if (!stdio_usb_connected()) {
        calibration_reset_6pos();
        cal_neo(kCalNeoOff);
        s_ui.cal_wizard_active = false;
        s_ui.cal_ui_state = CalUiState::kIdle;
        return;
    }
    int ch = cal_ui_read_key();
    if (ch == 27 || ch == 'x' || ch == 'X') {
        rc::rc_log("\nCalibration cancelled.\n");
        calibration_reset_6pos();
        cal_neo(kCalNeoOff);
        if (s_ui.cal_wizard_active) { s_ui.wizard_skipped++; }
        s_ui.cal_ui_state = cal_ui_next_or_idle();
        return;
    }

    uint16_t count = calibration_6pos_position_sample_count();
    if (count > 0 && count % 13 == 0) {
        rc::rc_log(".");
    }

    if (calibration_6pos_position_done()) {
        s_ui.cal_ui_state = CalUiState::k6posValidating;
    }
}

// Print the prompt for the next 6-pos position
static void cal_ui_print_6pos_position() {
    rc::rc_log("\n--- Position %d/%d: %s ---\n",
           s_ui.cal_6pos_position + 1, kAccel6posPositions,
           calibration_get_6pos_name(s_ui.cal_6pos_position));
    rc::rc_log("  %s\n", kPositionInstructions[s_ui.cal_6pos_position]);
    rc::rc_log("  Press ENTER when ready, ESC to cancel.\n");
    cal_neo(kCalNeoAccelWait);
    s_ui.cal_ui_state = CalUiState::k6posPrompt;
}

// ---- 6-pos: finalize position ----
static void cal_ui_handle_6pos_validating() {
    cal_result_t r = calibration_finalize_6pos_position();
    if (r == CAL_RESULT_OK) {
        const float* avg = calibration_get_6pos_avg(s_ui.cal_6pos_position);
        rc::rc_log(" OK!\n");
        rc::rc_log("  Avg: X=%.2f Y=%.2f Z=%.2f\n",
               (double)avg[0], (double)avg[1], (double)avg[2]);

        s_ui.cal_6pos_position++;
        if (s_ui.cal_6pos_position >= kAccel6posPositions) {
            rc::rc_log("\nAll 6 positions collected!\n");
            rc::rc_log("Computing ellipsoid fit...");
            s_ui.cal_is_6pos = true;
            s_ui.cal_ui_state = CalUiState::kComputing;
        } else {
            cal_ui_print_6pos_position();
        }
    } else {
        rc::rc_log(" FAILED (%d)\n", r);
        calibration_reset_6pos();
        cal_neo(kCalNeoFail);
        if (s_ui.cal_wizard_active) { s_ui.wizard_failed++; }
        s_ui.cal_ui_state = cal_ui_next_or_idle();
    }
}

// Process a single mag sample and update progress display
static void cal_ui_mag_process_sample(float mx, float my, float mz) {
    s_ui.mag_total_reads++;
    mag_feed_result_t result = calibration_feed_mag_sample(mx, my, mz);
    uint16_t count = calibration_get_mag_sample_count();

    if (result == mag_feed_result_t::REJECTED_CLOSE) {
        s_ui.mag_reject_close++;
    } else if (result == mag_feed_result_t::REJECTED_RANGE) {
        s_ui.mag_reject_range++;
    }

    if (result == mag_feed_result_t::ACCEPTED && count == 1) {
        float mag = sqrtf(mx*mx + my*my + mz*mz);
        rc::rc_log("  First sample: |M|=%.1f uT (read %lu)\n",
               (double)mag, (unsigned long)s_ui.mag_total_reads);
    }
    if (result == mag_feed_result_t::ACCEPTED &&
        count >= s_ui.mag_last_printed_count + kMagProgressInterval) {
        s_ui.mag_last_printed_count = count;
        uint8_t coverage = calibration_get_mag_coverage_pct();
        rc::rc_log("  Samples: %u  Coverage: %u%%  (read %lu, close:%lu range:%lu)\n",
               count, coverage, (unsigned long)s_ui.mag_total_reads,
               (unsigned long)s_ui.mag_reject_close,
               (unsigned long)s_ui.mag_reject_range);
    }

    if (result == mag_feed_result_t::BUFFER_FULL) {
        uint16_t final_count = calibration_get_mag_sample_count();
        uint8_t final_coverage = calibration_get_mag_coverage_pct();
        rc::rc_log("\nCollection complete: %u samples, %u%% coverage\n",
               final_count, final_coverage);

        if (final_count < kMagMinSamples) {
            rc::rc_log("ERROR: Not enough samples (%u < %u)\n",
                   final_count, kMagMinSamples);
            calibration_reset_mag_cal();
            g_mag_cal_active.store(false, std::memory_order_release);
            cal_neo(kCalNeoFail);
            if (s_ui.cal_wizard_active) { s_ui.wizard_failed++; }
            s_ui.cal_ui_state = cal_ui_next_or_idle();
        } else {
            rc::rc_log("Computing ellipsoid fit...");
            s_ui.cal_is_6pos = false;
            s_ui.cal_ui_state = CalUiState::kComputing;
        }
    }
}

// ---- Mag prompt: wait for ENTER before starting collection ----
static void cal_ui_begin_mag_collection() {
    rc::rc_log("Collecting...\n");
    calibration_reset_mag_cal();
    cal_reset_mag_staleness();
    g_mag_cal_active.store(true, std::memory_order_release);
    cal_neo(kCalNeoMag);
    s_ui.mag_last_printed_count = 0;
    s_ui.mag_total_reads = 0;
    s_ui.mag_reject_close = 0;
    s_ui.mag_reject_range = 0;
    s_ui.cal_ui_state = CalUiState::kMagCollecting;
}

static void cal_ui_handle_mag_prompt() {
    if (!stdio_usb_connected()) {
        cal_neo(kCalNeoOff);
        s_ui.cal_wizard_active = false;
        s_ui.cal_ui_state = CalUiState::kIdle;
        return;
    }
    int ch = cal_ui_read_key();
    if (ch == 27 || ch == 'x' || ch == 'X') {
        rc::rc_log("Skipped.\n");
        if (s_ui.cal_wizard_active) { s_ui.wizard_skipped++; }
        s_ui.cal_ui_state = cal_ui_next_or_idle();
        return;
    }
    if (ch == '\r' || ch == '\n') {
        cal_ui_begin_mag_collection();
        return;
    }
}

// ---- Mag collecting ----
static void cal_ui_handle_mag_collecting() {
    int ch = cal_ui_read_key();
    if (ch == 27 || ch == 'x' || ch == 'X') {
        rc::rc_log("\nCompass calibration cancelled.\n");
        calibration_reset_mag_cal();
        g_mag_cal_active.store(false, std::memory_order_release);
        cal_neo(kCalNeoOff);
        if (s_ui.cal_wizard_active) { s_ui.wizard_skipped++; }
        s_ui.cal_ui_state = cal_ui_next_or_idle();
        return;
    }
    if (!stdio_usb_connected()) {
        calibration_reset_mag_cal();
        g_mag_cal_active.store(false, std::memory_order_release);
        cal_neo(kCalNeoOff);
        s_ui.cal_wizard_active = false;
        s_ui.cal_ui_state = CalUiState::kIdle;
        return;
    }

    float mx = 0.0F;
    float my = 0.0F;
    float mz = 0.0F;
    if (cal_read_mag(&mx, &my, &mz)) {
        cal_ui_mag_process_sample(mx, my, mz);
    }
}

// ---- Computing fit (6pos or mag) ----
static void cal_ui_handle_computing() {
    cal_result_t fit_result;
    if (s_ui.cal_is_6pos) {
        fit_result = calibration_compute_6pos();
    } else {
        fit_result = calibration_compute_mag_cal();
    }

    if (fit_result != CAL_RESULT_OK) {
        rc::rc_log(" FAILED (%d)\n", fit_result);
        if (s_ui.cal_is_6pos) {
            rc::rc_log("Fit failed - params out of range.\n");
            calibration_reset_6pos();
        } else {
            rc::rc_log("Ellipsoid fit did not converge or params out of range.\n");
            calibration_reset_mag_cal();
            g_mag_cal_active.store(false, std::memory_order_release);
        }
        cal_neo(kCalNeoFail);
        if (s_ui.cal_wizard_active) { s_ui.wizard_failed++; }
        s_ui.cal_ui_state = cal_ui_next_or_idle();
    } else {
        rc::rc_log(" OK!\n\n");
        s_ui.cal_ui_state = CalUiState::kResult;
    }
}

// ---- Result: print and auto-save ----
static void cal_ui_handle_result() {
    const calibration_store_t* cal = calibration_manager_get();
    if (s_ui.cal_is_6pos) {
        rc::rc_log("Results:\n");
        rc::rc_log("  Offset: X=%.4f Y=%.4f Z=%.4f\n",
               (double)cal->accel.offset.x,
               (double)cal->accel.offset.y,
               (double)cal->accel.offset.z);
        rc::rc_log("  Scale:  X=%.4f Y=%.4f Z=%.4f\n",
               (double)cal->accel.scale.x,
               (double)cal->accel.scale.y,
               (double)cal->accel.scale.z);
        rc::rc_log("\n");
    } else {
        rc::rc_log("Results:\n");
        rc::rc_log("  Offset: X=%.2f Y=%.2f Z=%.2f uT\n",
               (double)cal->mag.offset.x,
               (double)cal->mag.offset.y,
               (double)cal->mag.offset.z);
        rc::rc_log("  Scale:  X=%.4f Y=%.4f Z=%.4f\n",
               (double)cal->mag.scale.x,
               (double)cal->mag.scale.y,
               (double)cal->mag.scale.z);
        rc::rc_log("  Offdiag: XY=%.4f XZ=%.4f YZ=%.4f\n",
               (double)cal->mag.offdiag.x,
               (double)cal->mag.offdiag.y,
               (double)cal->mag.offdiag.z);
        rc::rc_log("  Expected radius: %.2f uT\n",
               (double)cal->mag.expected_radius);
        rc::rc_log("  Fitness (RMS): %.3f uT\n",
               (double)calibration_get_mag_fitness());
        rc::rc_log("\n");
    }

    cal_save_to_flash();

    if (s_ui.cal_is_6pos) {
        calibration_reset_6pos();
        rc::rc_log("\n6-position accel calibration complete.\n");
    } else {
        calibration_reset_mag_cal();
        g_mag_cal_active.store(false, std::memory_order_release);
        rc::rc_log("\nCompass calibration complete.\n");
    }
    cal_neo(kCalNeoSuccess);

    if (s_ui.cal_wizard_active) { s_ui.wizard_passed++; }
    s_ui.cal_ui_state = cal_ui_next_or_idle();
}

// Print the wizard completion summary
static void cal_ui_wizard_print_summary() {
    const calibration_store_t* cal_final = calibration_manager_get();
    rc::rc_log("\n========================================\n");
    rc::rc_log("  Wizard Complete\n");
    rc::rc_log("========================================\n");
    rc::rc_log("  Passed:  %d\n", s_ui.wizard_passed);
    rc::rc_log("  Failed:  %d\n", s_ui.wizard_failed);
    rc::rc_log("  Skipped: %d\n", s_ui.wizard_skipped);
    rc::rc_log("\nCalibration flags: 0x%02lX\n",
           (unsigned long)cal_final->cal_flags);
    rc::rc_log("  Gyro:  %s\n",
           (cal_final->cal_flags & CAL_STATUS_GYRO) != 0 ? "OK" : "--");
    rc::rc_log("  Level: %s\n",
           (cal_final->cal_flags & CAL_STATUS_LEVEL) != 0 ? "OK" : "--");
    rc::rc_log("  Baro:  %s\n",
           (cal_final->cal_flags & CAL_STATUS_BARO) != 0 ? "OK" : "--");
    rc::rc_log("  Accel: %s\n",
           (cal_final->cal_flags & CAL_STATUS_ACCEL_6POS) != 0 ? "6POS" : "--");
    rc::rc_log("  Mag:   %s\n",
           (cal_final->cal_flags & CAL_STATUS_MAG) != 0 ? "OK" : "--");
    rc::rc_log("========================================\n\n");
    cal_neo(kCalNeoOff);
    s_ui.cal_wizard_active = false;
    s_ui.cal_ui_state = CalUiState::kIdle;
}

// Start wizard step: gyro
static void cal_ui_wizard_start_gyro() {
    rc::rc_log("\n--- Step 1/4: Gyro Calibration ---\n");
    if (!rc_os_imu_available) {
        rc::rc_log("  SKIPPED (IMU not available)\n");
        s_ui.wizard_skipped++;
        return;  // stays in kWizardNext
    }
    rc::rc_log("Keep device STILL for ~2s.\n");
    rc::rc_log("ENTER to start, 'x' to skip.\n");
    s_ui.cal_async_type = kAsyncGyro;
    s_ui.cal_ui_state = CalUiState::kAsyncPrompt;
}

// Start wizard step: level
static void cal_ui_wizard_start_level() {
    rc::rc_log("\n--- Step 2/4: Level Calibration ---\n");
    if (!rc_os_imu_available) {
        rc::rc_log("  SKIPPED (IMU not available)\n");
        s_ui.wizard_skipped++;
        return;
    }
    rc::rc_log("Keep device FLAT and STILL for ~1s.\n");
    rc::rc_log("ENTER to start, 'x' to skip.\n");
    s_ui.cal_async_type = kAsyncLevel;
    s_ui.cal_ui_state = CalUiState::kAsyncPrompt;
}

// Start wizard step: 6-position accel
static void cal_ui_wizard_start_6pos() {
    rc::rc_log("\n--- Step 3/4: 6-Position Accel Calibration ---\n");
    if (!rc_os_imu_available) {
        rc::rc_log("  SKIPPED (IMU not available)\n");
        s_ui.wizard_skipped++;
        return;
    }
    rc::rc_log("Calibrates offset, scale, and cross-axis coupling.\n");
    calibration_reset_6pos();
    s_ui.cal_6pos_position = 0;
    rc::rc_log("--- Position 1/%d: %s ---\n",
           kAccel6posPositions,
           calibration_get_6pos_name(0));
    rc::rc_log("  %s\n", kPositionInstructions[0]);
    rc::rc_log("  Press ENTER when ready, ESC to cancel.\n");
    cal_neo(kCalNeoAccelWait);
    s_ui.cal_ui_state = CalUiState::k6posPrompt;
}

// Start wizard step: compass
static void cal_ui_wizard_start_mag() {
    rc::rc_log("\n--- Step 4/4: Compass Calibration ---\n");
    if (!rc_os_imu_available) {
        rc::rc_log("  SKIPPED (IMU not available)\n");
        s_ui.wizard_skipped++;
        return;
    }
    rc::rc_log("Rotate device through all orientations.\n");
    rc::rc_log("ENTER to start, 'x' to skip.\n");
    s_ui.cal_ui_state = CalUiState::kMagPrompt;
}

// Dispatch to the appropriate wizard step handler
static void cal_ui_wizard_start_step() {
    switch (s_ui.cal_wizard_step) {
    case kWizardGyro:  cal_ui_wizard_start_gyro();  break;
    case kWizardLevel: cal_ui_wizard_start_level(); break;
    case kWizard6pos:  cal_ui_wizard_start_6pos();  break;
    case kWizardMag:   cal_ui_wizard_start_mag();   break;
    default:           s_ui.cal_ui_state = CalUiState::kIdle; break;
    }
}

// ---- Wizard: advance to next step ----
static void cal_ui_handle_wizard_next() {
    s_ui.cal_wizard_step++;

    if (s_ui.cal_wizard_step >= kWizardDone) {
        cal_ui_wizard_print_summary();
        return;
    }

    cal_ui_wizard_start_step();
}

// ---- Reset confirmation (non-blocking, one char per tick) ----
static constexpr uint8_t kResetTimeoutTicks = 200;  // 10s at 20Hz

static void cal_ui_handle_reset_confirm() {
    s_ui.confirm_timeout_ticks++;
    if (s_ui.confirm_timeout_ticks >= kResetTimeoutTicks) {
        rc::rc_log("\nTimeout - cancelled.\n");
        s_ui.cal_ui_state = CalUiState::kIdle;
        return;
    }

    int ch = getchar_timeout_us(0);
    if (ch == PICO_ERROR_TIMEOUT) {
        return;  // No input this tick — keep waiting
    }
    if (ch == 27) {  // ESC
        rc::rc_log("\nCancelled.\n");
        s_ui.cal_ui_state = CalUiState::kIdle;
        return;
    }
    if (ch == '\r' || ch == '\n') {
        s_ui.confirm_buf[s_ui.confirm_idx] = '\0';
        rc::rc_log("\n");
        if (strcmp(s_ui.confirm_buf, "YES") == 0) {
            rc::rc_log("Resetting all calibration data...");
            rc::core1_i2c_pause();
            cal_result_t result = calibration_reset();
            if (result == CAL_RESULT_OK) {
                rc::rc_log(" OK!\n");
            } else {
                rc::rc_log(" FAILED (%d)\n", static_cast<int>(result));
            }
            if (!i2c_master_reset()) {
                rc::rc_log("[WARN] I2C master reset failed after reset\n");
            }
            rc::core1_i2c_resume();
            cal_post_hook();
        } else {
            rc::rc_log("Cancelled (need to type 'YES' then ENTER).\n");
        }
        s_ui.cal_ui_state = CalUiState::kIdle;
        return;
    }
    if (s_ui.confirm_idx < 7) {
        s_ui.confirm_buf[s_ui.confirm_idx++] = static_cast<char>(ch);
        rc::rc_log("%c", ch);
    }
}

// ---- Erase-all-flights confirmation (non-blocking) ----
static void cal_ui_handle_erase_confirm() {
    s_ui.confirm_timeout_ticks++;
    if (s_ui.confirm_timeout_ticks >= kResetTimeoutTicks) {
        rc::rc_log("\nTimeout - erase cancelled.\n");
        s_ui.cal_ui_state = CalUiState::kIdle;
        return;
    }
    int ch = getchar_timeout_us(0);
    if (ch == PICO_ERROR_TIMEOUT) { return; }
    if (ch == 27) {
        rc::rc_log("\nErase cancelled.\n");
        s_ui.cal_ui_state = CalUiState::kIdle;
        return;
    }
    if (ch == '\r' || ch == '\n') {
        s_ui.confirm_buf[s_ui.confirm_idx] = '\0';
        rc::rc_log("\n");
        if (s_ui.confirm_idx == 3 &&
            s_ui.confirm_buf[0] == 'Y' &&
            s_ui.confirm_buf[1] == 'E' &&
            s_ui.confirm_buf[2] == 'S') {
            // Start the erase job: one flash operation each tick.
            s_ui.cal_ui_state = cli_do_erase_flights()
                ? CalUiState::kEraseFlights : CalUiState::kIdle;
            return;
        }
        rc::rc_log("Erase cancelled (need to type 'YES' then ENTER).\n");
        s_ui.cal_ui_state = CalUiState::kIdle;
        return;
    }
    if (s_ui.confirm_idx < 7) {
        s_ui.confirm_buf[s_ui.confirm_idx++] = static_cast<char>(ch);
        rc::rc_log("%c", ch);
    }
}

// ---- Flight number input for download (non-blocking) ----
static void cal_ui_handle_flight_num() {
    s_ui.confirm_timeout_ticks++;
    if (s_ui.confirm_timeout_ticks >= 60) {  // 3s at 20Hz
        rc::rc_log("\nTimeout.\n");
        s_ui.cal_ui_state = CalUiState::kIdle;
        return;
    }
    int ch = getchar_timeout_us(0);
    if (ch == PICO_ERROR_TIMEOUT) { return; }
    if (ch == 27) {
        rc::rc_log("\nCancelled.\n");
        s_ui.cal_ui_state = CalUiState::kIdle;
        return;
    }
    if (ch == '\r' || ch == '\n') {
        s_ui.confirm_buf[s_ui.confirm_idx] = '\0';
        rc::rc_log("\n");
        int num = 0;
        for (uint8_t i = 0; i < s_ui.confirm_idx; i++) {
            if (s_ui.confirm_buf[i] >= '0' && s_ui.confirm_buf[i] <= '9') {
                num = num * 10 + (s_ui.confirm_buf[i] - '0');
            }
        }
        if (num <= 0) {
            rc::rc_log("Invalid flight number.\n");
        }
        // A started download runs as a job: one step each tick.
        s_ui.cal_ui_state = (num > 0 && cli_do_download_flight(num))
            ? CalUiState::kDownloadFlight : CalUiState::kIdle;
        return;
    }
    if (ch >= '0' && ch <= '9' && s_ui.confirm_idx < 3) {
        s_ui.confirm_buf[s_ui.confirm_idx++] = static_cast<char>(ch);
        rc::rc_log("%c", ch);
    }
}

// ---- Ring flush to flash (non-blocking, CLI 'l') ----
// One sector (erase + program, 45-75 ms) each tick. That is longer than the
// 50 ms tick period, so do not start a sector when an event is in the
// queue: the queue gets time to empty (the same guard as flash_scratch).
static void cal_ui_handle_flush_log(bool ao_queue_nonempty) {
    if (ao_queue_nonempty) {
        return;
    }
    if (cmd_flush_log_step()) {
        s_ui.cal_ui_state = CalUiState::kIdle;
    }
}

// ---- Erase all flights (non-blocking, CLI 'x') ----
// One flash operation (sector erase 45-75 ms, or the table save) each
// tick, with the same queue guard as the flush: do not start an
// operation when an event waits, so the queue gets time to empty.
static void cal_ui_handle_erase_flights(bool ao_queue_nonempty) {
    if (ao_queue_nonempty) {
        return;
    }
    if (cmd_erase_flights_step()) {
        s_ui.cal_ui_state = CalUiState::kIdle;
    }
}

// ---- Flight download (non-blocking, CLI 'd') ----
// One bounded USB step each tick (logging/flight_download.h). No flash
// operations, so no queue guard.
static void cal_ui_handle_download() {
    if (rc::logging::page_download_step()) {
        s_ui.cal_ui_state = CalUiState::kIdle;
    }
}

// ============================================================================
// Public API
// ============================================================================

void cal_ui_wizard_init() {
    s_ui.cal_ui_state = CalUiState::kIdle;
    s_ui.cal_6pos_position = 0;
    s_ui.cal_wizard_step = 0;
    s_ui.cal_wizard_active = false;
    s_ui.cal_last_progress = 0;
    s_ui.cal_is_6pos = false;
    s_ui.mag_last_printed_count = 0;
    s_ui.mag_total_reads = 0;
    s_ui.mag_reject_close = 0;
    s_ui.mag_reject_range = 0;
    s_ui.wizard_passed = 0;
    s_ui.wizard_failed = 0;
    s_ui.wizard_skipped = 0;
}

void cal_ui_wizard_tick(bool ao_queue_nonempty) {
    switch (s_ui.cal_ui_state) {
    case CalUiState::kIdle:           break;
    case CalUiState::kAsyncPrompt:    cal_ui_handle_async_prompt();               break;
    case CalUiState::kAsyncWaiting:   cal_ui_handle_async_waiting();              break;
    case CalUiState::k6posPrompt:     cal_ui_handle_6pos_prompt();                break;
    case CalUiState::k6posSampling:   cal_ui_handle_6pos_sampling();              break;
    case CalUiState::k6posValidating: cal_ui_handle_6pos_validating();            break;
    case CalUiState::kMagPrompt:      cal_ui_handle_mag_prompt();                 break;
    case CalUiState::kMagCollecting:  cal_ui_handle_mag_collecting();             break;
    case CalUiState::kComputing:      cal_ui_handle_computing();                  break;
    case CalUiState::kResult:         cal_ui_handle_result();                     break;
    case CalUiState::kResetConfirm:   cal_ui_handle_reset_confirm();              break;
    case CalUiState::kEraseConfirm:   cal_ui_handle_erase_confirm();              break;
    case CalUiState::kFlightNumInput: cal_ui_handle_flight_num();                 break;
    case CalUiState::kFlushLog:       cal_ui_handle_flush_log(ao_queue_nonempty); break;
    case CalUiState::kEraseFlights:   cal_ui_handle_erase_flights(ao_queue_nonempty); break;
    case CalUiState::kDownloadFlight: cal_ui_handle_download();                   break;
    case CalUiState::kWizardNext:     cal_ui_handle_wizard_next();                break;
    }
}

void cal_ui_start_gyro() {
    if (!rc_os_imu_available) {
        rc::rc_log("\nERROR: IMU not available\n");
        return;
    }
    if (s_ui.cal_ui_state != CalUiState::kIdle) {
        rc::rc_log("\nCalibration already in progress.\n");
        return;
    }
    rc::rc_log("\nGyro Calibration — keep device STILL for ~2s.\n");
    rc::rc_log("ENTER to start, 'x' to skip.\n");
    s_ui.cal_async_type = kAsyncGyro;
    s_ui.cal_wizard_active = false;
    s_ui.cal_ui_state = CalUiState::kAsyncPrompt;
}

void cal_ui_start_level() {
    if (!rc_os_imu_available) {
        rc::rc_log("\nERROR: IMU not available\n");
        return;
    }
    if (s_ui.cal_ui_state != CalUiState::kIdle) {
        rc::rc_log("\nCalibration already in progress.\n");
        return;
    }
    rc::rc_log("\nLevel Calibration — keep device FLAT and STILL for ~1s.\n");
    rc::rc_log("ENTER to start, 'x' to skip.\n");
    s_ui.cal_async_type = kAsyncLevel;
    s_ui.cal_wizard_active = false;
    s_ui.cal_ui_state = CalUiState::kAsyncPrompt;
}

void cal_ui_start_baro() {
    if (!rc_os_baro_available) {
        rc::rc_log("\nERROR: Barometer not available\n");
        return;
    }
    if (s_ui.cal_ui_state != CalUiState::kIdle) {
        rc::rc_log("\nCalibration already in progress.\n");
        return;
    }
    rc::rc_log("\nBaro Calibration — setting ground reference (~1s).\n");
    rc::rc_log("ENTER to start, 'x' to skip.\n");
    s_ui.cal_async_type = kAsyncBaro;
    s_ui.cal_wizard_active = false;
    s_ui.cal_ui_state = CalUiState::kAsyncPrompt;
}

void cal_ui_start_6pos() {
    if (!rc_os_imu_available) {
        rc::rc_log("\nERROR: IMU not available\n");
        return;
    }
    if (s_ui.cal_ui_state != CalUiState::kIdle) {
        rc::rc_log("\nCalibration already in progress.\n");
        return;
    }
    rc::rc_log("\n========================================\n");
    rc::rc_log("  6-Position Accelerometer Calibration\n");
    rc::rc_log("========================================\n");
    rc::rc_log("Calibrates accel offset, scale, and\n");
    rc::rc_log("cross-axis coupling by measuring gravity\n");
    rc::rc_log("in 6 orientations.\n\n");

    calibration_reset_6pos();
    s_ui.cal_6pos_position = 0;
    s_ui.cal_wizard_active = false;
    s_ui.cal_is_6pos = true;

    rc::rc_log("--- Position 1/%d: %s ---\n",
           kAccel6posPositions,
           calibration_get_6pos_name(0));
    rc::rc_log("  %s\n", kPositionInstructions[0]);
    rc::rc_log("  Press ENTER when ready, ESC to cancel.\n");
    cal_neo(kCalNeoAccelWait);
    s_ui.cal_ui_state = CalUiState::k6posPrompt;
}

void cal_ui_start_mag() {
    if (!rc_os_imu_available) {
        rc::rc_log("\nERROR: IMU not available\n");
        return;
    }
    if (s_ui.cal_ui_state != CalUiState::kIdle) {
        rc::rc_log("\nCalibration already in progress.\n");
        return;
    }
    rc::rc_log("\n========================================\n");
    rc::rc_log("  Compass Calibration\n");
    rc::rc_log("========================================\n");
    rc::rc_log("Rotate the device slowly through all\n");
    rc::rc_log("orientations to cover the full sphere.\n");
    rc::rc_log("ENTER to start, ESC/'x' to cancel.\n");
    rc::rc_log("========================================\n");

    s_ui.cal_wizard_active = false;
    s_ui.cal_is_6pos = false;
    s_ui.cal_ui_state = CalUiState::kMagPrompt;
}

void cal_ui_start_wizard() {
    if (s_ui.cal_ui_state != CalUiState::kIdle) {
        rc::rc_log("\nCalibration already in progress.\n");
        return;
    }
    rc::rc_log("\n========================================\n");
    rc::rc_log("  Full Calibration Wizard\n");
    rc::rc_log("========================================\n");
    rc::rc_log("This wizard runs all calibrations:\n");
    rc::rc_log("  1. Gyro (keep still, ~2s)\n");
    rc::rc_log("  2. Level (keep flat, ~1s)\n");
    rc::rc_log("  3. 6-position accel\n");
    rc::rc_log("  4. Compass calibration\n");
    rc::rc_log("(Baro ground ref runs automatically at boot)\n");
    rc::rc_log("========================================\n\n");

    s_ui.cal_wizard_active = true;
    s_ui.cal_wizard_step = 0;  // Will be incremented to kWizardGyro in kWizardNext
    s_ui.wizard_passed = 0;
    s_ui.wizard_failed = 0;
    s_ui.wizard_skipped = 0;

    // kWizardNext pre-increments; UINT8_MAX wraps to gyro (0).
    s_ui.cal_wizard_step = UINT8_MAX;
    s_ui.cal_ui_state = CalUiState::kWizardNext;
}

bool cal_ui_wizard_active() {
    return s_ui.cal_ui_state != CalUiState::kIdle;
}

bool cal_ui_wizard_owns_keys() {
    const CalUiState s = s_ui.cal_ui_state;
    return rc::cal_ui_owns_keys(s != CalUiState::kIdle,
                                s == CalUiState::kFlushLog ||
                                    s == CalUiState::kEraseFlights ||
                                    s == CalUiState::kDownloadFlight);
}

void cal_ui_start_erase_flights() {
    if (cal_ui_wizard_active() || AO_Logger_erase_active() ||
        rc::logging::page_download_active()) {
        rc::rc_log("Busy. Try again.\n");
        return;
    }
    if (!AO_Logger_is_initialized()) {
        rc::rc_log("Logging not initialized.\n");
        return;
    }
    if (!AO_FlightDirector_is_ground_state() ||
        (AO_Logger_state() != LOGGER_HSM_IDLE)) {
        rc::rc_log("Erase refused: requires IDLE logger & ground state.\n");
        return;
    }
    const rc::log_store::LogStoreStats s = AO_Logger_get_store_stats();
    if (s.used_pages == 0U) {
        rc::rc_log("No flights to erase.\n");
        return;
    }
    rc::rc_log("Erase ALL %u session(s) (%lu pages)? Type 'YES' + ENTER to confirm: ",
               static_cast<unsigned>(s.session_count),
               static_cast<unsigned long>(s.used_pages));
    memset(s_ui.confirm_buf, 0, sizeof(s_ui.confirm_buf));
    s_ui.confirm_idx = 0;
    s_ui.confirm_timeout_ticks = 0;
    s_ui.cal_ui_state = CalUiState::kEraseConfirm;
}

void cal_ui_start_flush_log() {
    s_ui.cal_ui_state = CalUiState::kFlushLog;
}

void cal_ui_start_download_flight() {
    if (cal_ui_wizard_active() || AO_Logger_erase_active() ||
        rc::logging::page_download_active()) {
        rc::rc_log("Busy. Try again.\n");
        return;
    }
    if (!AO_Logger_is_initialized()) {
        rc::rc_log("Logging not initialized.\n");
        return;
    }
    const rc::log_store::LogStoreStats s = AO_Logger_get_store_stats();
    if (s.session_count == 0U) {
        rc::rc_log("No flights stored.\n");
        return;
    }
    rc::rc_log("Flight # (1-%u): ", static_cast<unsigned>(s.session_count));
    memset(s_ui.confirm_buf, 0, sizeof(s_ui.confirm_buf));
    s_ui.confirm_idx = 0;
    s_ui.confirm_timeout_ticks = 0;
    s_ui.cal_ui_state = CalUiState::kFlightNumInput;
}

void cal_ui_start_reset() {
    if (cal_ui_wizard_active()) {
        rc::rc_log("Busy. Try again.\n");
        return;
    }
    rc::rc_log("\n*** RESET ALL CALIBRATION ***\n");
    rc::rc_log("This will erase all calibration data!\n");
    rc::rc_log("Type 'YES' + ENTER to confirm: ");
    memset(s_ui.confirm_buf, 0, sizeof(s_ui.confirm_buf));
    s_ui.confirm_idx = 0;
    s_ui.confirm_timeout_ticks = 0;
    s_ui.cal_ui_state = CalUiState::kResetConfirm;
}

void cal_ui_start_save() {
    if (cal_ui_wizard_active()) {
        rc::rc_log("Busy. Try again.\n");
        return;
    }
    rc::rc_log("\n");
    cal_save_to_flash();
}
