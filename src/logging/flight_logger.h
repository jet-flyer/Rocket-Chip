// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Hardware-agnostic, zero-heap Format 3 CCSDS FlightLogger driven by the
// STARS-generated FlightLogger HSM (src/logging/logger_gen/).
//
// Architectural invariants:
//   - Zero flash_safe_execute() calls inside FlightLogger (AO Commandment IV).
//     Finalized 256 B SPG1 v3 pages are staged into PendingPageQueue and
//     flushed one page per QV idle turn via NorFlashLogStore / SdFatLogStore.
//   - Erase is accepted ONLY in Idle (enforced structurally by the STARS HSM).
//   - Zero heap, zero vtables, zero Pico SDK dependencies.

#ifndef ROCKETCHIP_LOGGING_FLIGHT_LOGGER_H
#define ROCKETCHIP_LOGGING_FLIGHT_LOGGER_H

#include <array>
#include <cstddef>
#include <cstdint>

#include "logging/launch_trigger.h"
#include "logging/log_ccsds_codecs.h"
#include "logging/log_store.h"
#include "logging/logger_hsm/logger_hsm_run.h"
#include "logging/sensor_page_log.h"
#include "rocketchip/optional_param.h"

namespace rc::logging {

inline constexpr size_t kPretriggerRingBytes = 12288U;  // ~3.4 s at full rate
inline constexpr size_t kPendingPageCap = 8U;           // 8 x 256 B = 2 KiB burst absorber

struct FlightLoggerConfig {
    rc::OptionalParam<uint32_t> post_landing_stop_ms{true, 120000U};
    rc::log_store::LogFullPolicy full_policy = rc::log_store::LogFullPolicy::kStop;
    rc::spl::AccelTriggerConfig accel_trigger{6144U, 100000U, 44440U};
    uint16_t imu_period_us = 4444U;
    bool log_diagnostics_en = false;
};

struct PendingPage {
    uint16_t session_id = 0U;
    std::array<uint8_t, rc::spl::kPageBytes> bytes{};
};

struct FlightLoggerTelemetry {
    LoggerHsmState state = LOGGER_HSM_IDLE;
    uint16_t active_session_id = 0U;
    uint32_t active_page_seq = 0U;
    uint32_t pages_staged = 0U;
    uint32_t pages_written = 0U;
    uint32_t dropped_packets = 0U;
    uint32_t dropped_pages = 0U;
    uint32_t pretrigger_packets_drained = 0U;
    uint32_t pending_pages = 0U;
    bool erase_pending = false;
    bool recovery_session = false;
};

class FlightLogger {
public:
    void init(const FlightLoggerConfig& cfg, uint32_t free_pages,
              uint16_t last_session_id) noexcept;

    // Update storage view from LogStore (boot, after page write, after erase).
    void sync_storage(uint32_t free_pages, uint16_t last_session_id) noexcept;

    // Session header template populated by caller (fw git hash, board, IMU regs, TAI).
    void set_session_template(const rc::log_ccsds::LogSessionSdu& tmpl) noexcept {
        session_tmpl_ = tmpl;
    }

    // Lifecycle events (dispatched through STARS HSM).
    LoggerHsmState on_arm(uint64_t now_us) noexcept;
    LoggerHsmState on_disarm(uint64_t now_us) noexcept;
    LoggerHsmState on_trigger(uint64_t now_us, uint8_t trigger_source) noexcept;
    LoggerHsmState on_manual_start(uint64_t now_us) noexcept;
    LoggerHsmState on_recovery_start(uint64_t now_us, uint16_t recovered_session_id,
                                     uint32_t next_page_seq) noexcept;
    LoggerHsmState on_landed(uint64_t now_us) noexcept;
    LoggerHsmState on_stop_request(uint64_t now_us) noexcept;
    LoggerHsmState on_reset_idle() noexcept;
    LoggerHsmState on_erase_request() noexcept;
    LoggerHsmState on_tick(uint64_t now_us) noexcept;

    // Sample & packet producers (call from AO_Logger; NEVER touch flash).
    void ingest_imu_sample(uint64_t sample_time_us, uint16_t sample_seq,
                           const rc::log_ccsds::ImuRawSample& sample,
                           uint8_t quality_bits = 0U) noexcept;
    void ingest_baro(const rc::log_ccsds::LogBaroSdu& sdu) noexcept;
    void ingest_mag(const rc::log_ccsds::LogMagSdu& sdu) noexcept;
    void ingest_nav(const rc::TelemetryState& telem) noexcept;
    void ingest_diag(const rc::DiagTmFields& diag) noexcept;
    void ingest_status(const rc::log_ccsds::LogStatusSdu& sdu) noexcept;
    void ingest_event(const rc::log_ccsds::LogEventSdu& sdu, bool flush_urgent = false) noexcept;
    void ingest_diag_tier2(const rc::log_ccsds::LogDiagTier2Sdu& sdu) noexcept;

    // QV idle writer interface (single page / single sector per idle turn).
    bool has_pending_page() const noexcept { return pending_count_ > 0U; }
    const PendingPage* peek_pending_page() const noexcept;
    void pop_pending_page(bool write_ok, uint32_t new_free_pages) noexcept;

    bool erase_pending() const noexcept { return erase_pending_; }
    void on_erase_complete(uint32_t new_free_pages) noexcept;

    LoggerHsmState state() const noexcept { return logger_hsm_state(&hsm_); }
    FlightLoggerTelemetry telemetry() const noexcept;

private:
    // STARS HSM hook trampolines (static, P10 Rule 9 compliant table).
    static void hook_on_enter_idle(void* ctx) noexcept;
    static void hook_on_enter_armed(void* ctx) noexcept;
    static void hook_on_exit_armed(void* ctx) noexcept;
    static void hook_on_enter_logging(void* ctx) noexcept;
    static void hook_on_exit_logging(void* ctx) noexcept;
    static void hook_on_enter_stopped(void* ctx) noexcept;
    static void hook_on_enter_full(void* ctx) noexcept;

    static bool hook_guard_has_space(void* ctx) noexcept;
    static bool hook_guard_storage_full(void* ctx) noexcept;
    static bool hook_guard_can_erase(void* ctx) noexcept;
    static bool hook_guard_post_landing_elapsed(void* ctx) noexcept;

    static void hook_act_prepare_armed(void* ctx) noexcept;
    static void hook_act_mark_full(void* ctx) noexcept;
    static void hook_act_open_manual_session(void* ctx) noexcept;
    static void hook_act_open_recovery_session(void* ctx) noexcept;
    static void hook_act_begin_erase(void* ctx) noexcept;
    static void hook_act_open_triggered_session(void* ctx) noexcept;
    static void hook_act_discard_pretrigger(void* ctx) noexcept;
    static void hook_act_start_post_landing(void* ctx) noexcept;
    static void hook_act_close_stopped(void* ctx) noexcept;
    static void hook_act_close_full(void* ctx) noexcept;
    static void hook_act_reset_idle(void* ctx) noexcept;

    static const LoggerHsmHooks kHooks;

    // Pre-trigger circular packet buffer (self-delimited 1 B len + packet bytes).
    void pretrigger_clear() noexcept;
    void pretrigger_push(const uint8_t* pkt, size_t len) noexcept;
    bool pretrigger_pop(uint8_t* out, size_t* out_len) noexcept;

    // Session & page staging helpers.
    void open_session(uint16_t sid, uint32_t start_seq, bool recovery,
                      bool drain_pretrigger) noexcept;
    void close_session(rc::log_ccsds::LogEventId close_event) noexcept;
    void flush_imu_batch() noexcept;
    void emit_packet(const uint8_t* pkt, size_t len, bool force_flush_page = false) noexcept;
    void stage_current_page() noexcept;
    void emit_event_internal(rc::log_ccsds::LogEventId id, uint8_t d0,
                             uint8_t d1, uint8_t d2, uint8_t d3,
                             bool force_flush) noexcept;

    LoggerHsmHandle hsm_{};
    FlightLoggerConfig cfg_{};
    rc::log_ccsds::LogSessionSdu session_tmpl_{};
    rc::log_ccsds::LogSeqCounters seq_{};
    rc::log_ccsds::ImuBatchAccumulator imu_batch_{};
    rc::spl::AccelTrigger accel_trigger_{{6144U, 100000U, 44440U}};
    rc::spl::PageBuilder page_builder_{};

    // Pre-trigger byte ring: [len_byte][pkt bytes...]
    std::array<uint8_t, kPretriggerRingBytes> pretrig_buf_{};
    size_t pretrig_head_ = 0U;
    size_t pretrig_tail_ = 0U;
    size_t pretrig_used_ = 0U;
    uint32_t pretrig_packets_ = 0U;

    // Pending finalized 256 B SPG1 pages waiting for QV idle flash program.
    std::array<PendingPage, kPendingPageCap> pending_{};
    size_t pending_head_ = 0U;
    size_t pending_tail_ = 0U;
    size_t pending_count_ = 0U;

    // Storage & runtime state
    uint32_t free_pages_ = 0U;
    uint16_t last_session_id_ = 0U;
    uint16_t active_session_id_ = 0U;
    uint32_t active_page_seq_ = 0U;
    uint8_t  active_page_flags_ = 0U;

    uint64_t now_us_ = 0U;
    bool     landed_seen_ = false;
    uint64_t landed_at_us_ = 0U;
    uint8_t  pending_trigger_source_ = 0U;
    uint16_t pending_recovery_sid_ = 0U;
    uint32_t pending_recovery_seq_ = 0U;

    uint32_t pages_staged_ = 0U;
    uint32_t pages_written_ = 0U;
    uint32_t dropped_packets_ = 0U;
    uint32_t dropped_pages_ = 0U;
    uint32_t pretrig_drained_ = 0U;
    bool     erase_pending_ = false;
    bool     recovery_session_ = false;
    bool     overflow_latched_ = false;
};

}  // namespace rc::logging

#endif  // ROCKETCHIP_LOGGING_FLIGHT_LOGGER_H
