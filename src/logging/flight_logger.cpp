// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Hardware-agnostic, zero-heap Format 3 CCSDS FlightLogger implementation.

#include "logging/flight_logger.h"

#include <cstring>

namespace rc::logging {

namespace {

constexpr uint64_t kUsPerMs = 1000ULL;
constexpr uint8_t kTriggerSourceAccel = 1U;
constexpr uint32_t kByteShift8 = 8U;
constexpr uint32_t kByteMask = 0xFFU;

FlightLogger* self_from(void* ctx) noexcept {
    return static_cast<FlightLogger*>(ctx);
}

}  // namespace

const LoggerHsmHooks FlightLogger::kHooks = {
    &FlightLogger::hook_on_enter_idle,
    &FlightLogger::hook_on_enter_armed,
    &FlightLogger::hook_on_exit_armed,
    &FlightLogger::hook_on_enter_logging,
    &FlightLogger::hook_on_exit_logging,
    &FlightLogger::hook_on_enter_stopped,
    &FlightLogger::hook_on_enter_full,
    &FlightLogger::hook_guard_has_space,
    &FlightLogger::hook_guard_storage_full,
    &FlightLogger::hook_guard_can_erase,
    &FlightLogger::hook_guard_post_landing_elapsed,
    &FlightLogger::hook_act_prepare_armed,
    &FlightLogger::hook_act_mark_full,
    &FlightLogger::hook_act_open_manual_session,
    &FlightLogger::hook_act_open_recovery_session,
    &FlightLogger::hook_act_begin_erase,
    &FlightLogger::hook_act_open_triggered_session,
    &FlightLogger::hook_act_discard_pretrigger,
    &FlightLogger::hook_act_start_post_landing,
    &FlightLogger::hook_act_close_stopped,
    &FlightLogger::hook_act_close_full,
    &FlightLogger::hook_act_reset_idle,
};

void FlightLogger::init(const FlightLoggerConfig& cfg, uint32_t free_pages,
                        uint16_t last_session_id) noexcept {
    cfg_ = cfg;
    free_pages_ = free_pages;
    last_session_id_ = last_session_id;
    active_session_id_ = 0U;
    active_page_seq_ = 0U;
    active_page_flags_ = 0U;
    now_us_ = 0U;
    landed_seen_ = false;
    landed_at_us_ = 0U;
    pages_staged_ = 0U;
    pages_written_ = 0U;
    dropped_packets_ = 0U;
    dropped_pages_ = 0U;
    pretrig_drained_ = 0U;
    erase_pending_ = false;
    recovery_session_ = false;
    overflow_latched_ = false;
    pending_head_ = 0U;
    pending_tail_ = 0U;
    pending_count_ = 0U;

    seq_.reset();
    imu_batch_.reset(cfg_.imu_period_us);
    accel_trigger_ = rc::spl::AccelTrigger(cfg_.accel_trigger);
    pretrigger_clear();
    logger_hsm_init(&hsm_, &kHooks, this);
}

void FlightLogger::sync_storage(uint32_t free_pages,
                                uint16_t last_session_id) noexcept {
    free_pages_ = free_pages;
    last_session_id_ = last_session_id;
}

LoggerHsmState FlightLogger::on_arm(uint64_t now_us) noexcept {
    now_us_ = now_us;
    return logger_hsm_dispatch(&hsm_, LOGGER_HSM_EV_ARM);
}

LoggerHsmState FlightLogger::on_disarm(uint64_t now_us) noexcept {
    now_us_ = now_us;
    return logger_hsm_dispatch(&hsm_, LOGGER_HSM_EV_DISARM);
}

LoggerHsmState FlightLogger::on_trigger(uint64_t now_us,
                                        uint8_t trigger_source) noexcept {
    now_us_ = now_us;
    pending_trigger_source_ = trigger_source;
    return logger_hsm_dispatch(&hsm_, LOGGER_HSM_EV_TRIGGER);
}

LoggerHsmState FlightLogger::on_manual_start(uint64_t now_us) noexcept {
    now_us_ = now_us;
    return logger_hsm_dispatch(&hsm_, LOGGER_HSM_EV_MANUAL_START);
}

LoggerHsmState FlightLogger::on_recovery_start(uint64_t now_us,
                                               uint16_t recovered_session_id,
                                               uint32_t next_page_seq) noexcept {
    now_us_ = now_us;
    pending_recovery_sid_ = recovered_session_id;
    pending_recovery_seq_ = next_page_seq;
    return logger_hsm_dispatch(&hsm_, LOGGER_HSM_EV_RECOVERY_START);
}

LoggerHsmState FlightLogger::on_landed(uint64_t now_us) noexcept {
    now_us_ = now_us;
    return logger_hsm_dispatch(&hsm_, LOGGER_HSM_EV_LANDED);
}

LoggerHsmState FlightLogger::on_stop_request(uint64_t now_us) noexcept {
    now_us_ = now_us;
    return logger_hsm_dispatch(&hsm_, LOGGER_HSM_EV_STOP_REQ);
}

LoggerHsmState FlightLogger::on_reset_idle() noexcept {
    return logger_hsm_dispatch(&hsm_, LOGGER_HSM_EV_RESET_IDLE);
}

LoggerHsmState FlightLogger::on_erase_request() noexcept {
    return logger_hsm_dispatch(&hsm_, LOGGER_HSM_EV_ERASE_REQ);
}

LoggerHsmState FlightLogger::on_tick(uint64_t now_us) noexcept {
    now_us_ = now_us;
    return logger_hsm_dispatch(&hsm_, LOGGER_HSM_EV_TICK);
}

void FlightLogger::ingest_imu_sample(uint64_t sample_time_us, uint16_t sample_seq,
                                     const rc::log_ccsds::ImuRawSample& sample,
                                     uint8_t quality_bits) noexcept {
    now_us_ = sample_time_us;
    const LoggerHsmState st = state();
    if ((st != LOGGER_HSM_ARMED) && (st != LOGGER_HSM_LOGGING)) {
        return;
    }

    if (imu_batch_.push(sample_time_us, sample_seq, sample, quality_bits)) {
        flush_imu_batch();
    }

    if (st == LOGGER_HSM_ARMED) {
        const uint32_t t_us32 = static_cast<uint32_t>(sample_time_us);
        if (accel_trigger_.update(sample.ax, sample.ay, sample.az, t_us32)) {
            (void)on_trigger(sample_time_us, kTriggerSourceAccel);
        }
    }
}

void FlightLogger::ingest_baro(const rc::log_ccsds::LogBaroSdu& sdu) noexcept {
    std::array<uint8_t, rc::log_ccsds::kMaxLogPacketBytes> pkt{};
    const size_t n = rc::log_ccsds::encode_log_baro_packet(pkt.data(), pkt.size(), seq_, sdu);
    if (n > 0U) {
        emit_packet(pkt.data(), n);
    }
}

void FlightLogger::ingest_mag(const rc::log_ccsds::LogMagSdu& sdu) noexcept {
    std::array<uint8_t, rc::log_ccsds::kMaxLogPacketBytes> pkt{};
    const size_t n = rc::log_ccsds::encode_log_mag_packet(pkt.data(), pkt.size(), seq_, sdu);
    if (n > 0U) {
        emit_packet(pkt.data(), n);
    }
}

void FlightLogger::ingest_nav(const rc::TelemetryState& telem) noexcept {
    std::array<uint8_t, rc::log_ccsds::kMaxLogPacketBytes> pkt{};
    const size_t n = rc::log_ccsds::encode_nav_log_packet(pkt.data(), pkt.size(), seq_, telem);
    if (n > 0U) {
        emit_packet(pkt.data(), n);
    }
}

void FlightLogger::ingest_diag(const rc::DiagTmFields& diag) noexcept {
    std::array<uint8_t, rc::log_ccsds::kMaxLogPacketBytes> pkt{};
    const size_t n = rc::log_ccsds::encode_diag_log_packet(pkt.data(), pkt.size(), seq_, diag);
    if (n > 0U) {
        emit_packet(pkt.data(), n);
    }
}

void FlightLogger::ingest_status(const rc::log_ccsds::LogStatusSdu& sdu) noexcept {
    std::array<uint8_t, rc::log_ccsds::kMaxLogPacketBytes> pkt{};
    const size_t n = rc::log_ccsds::encode_log_status_packet(pkt.data(), pkt.size(), seq_, sdu);
    if (n > 0U) {
        emit_packet(pkt.data(), n);
    }
}

void FlightLogger::ingest_event(const rc::log_ccsds::LogEventSdu& sdu,
                                bool flush_urgent) noexcept {
    std::array<uint8_t, rc::log_ccsds::kMaxLogPacketBytes> pkt{};
    const size_t n = rc::log_ccsds::encode_log_event_packet(pkt.data(), pkt.size(), seq_, sdu);
    if (n > 0U) {
        emit_packet(pkt.data(), n, flush_urgent);
    }
}

void FlightLogger::ingest_diag_tier2(const rc::log_ccsds::LogDiagTier2Sdu& sdu) noexcept {
    if (!cfg_.log_diagnostics_en) {
        return;
    }
    std::array<uint8_t, rc::log_ccsds::kMaxLogPacketBytes> pkt{};
    const size_t n = rc::log_ccsds::encode_log_diag_tier2_packet(pkt.data(), pkt.size(), seq_, sdu);
    if (n > 0U) {
        emit_packet(pkt.data(), n);
    }
}

const PendingPage* FlightLogger::peek_pending_page() const noexcept {
    return (pending_count_ > 0U) ? &pending_[pending_head_] : nullptr;
}

void FlightLogger::pop_pending_page(bool write_ok, uint32_t new_free_pages) noexcept {
    if (pending_count_ == 0U) {
        return;
    }
    pending_head_ = (pending_head_ + 1U) % kPendingPageCap;
    --pending_count_;
    free_pages_ = new_free_pages;
    if (write_ok) {
        ++pages_written_;
    } else {
        ++dropped_pages_;
    }
    if ((free_pages_ == 0U) && (state() == LOGGER_HSM_LOGGING)) {
        (void)logger_hsm_dispatch(&hsm_, LOGGER_HSM_EV_MEDIA_FULL);
    }
}

void FlightLogger::on_erase_complete(uint32_t new_free_pages) noexcept {
    erase_pending_ = false;
    free_pages_ = new_free_pages;
    last_session_id_ = 0U;
}

FlightLoggerTelemetry FlightLogger::telemetry() const noexcept {
    FlightLoggerTelemetry t{};
    t.state = state();
    t.active_session_id = active_session_id_;
    t.active_page_seq = active_page_seq_;
    t.pages_staged = pages_staged_;
    t.pages_written = pages_written_;
    t.dropped_packets = dropped_packets_;
    t.dropped_pages = dropped_pages_;
    t.pretrigger_packets_drained = pretrig_drained_;
    t.pending_pages = static_cast<uint32_t>(pending_count_);
    t.erase_pending = erase_pending_;
    t.recovery_session = recovery_session_;
    return t;
}

// ============================================================================
// Pre-trigger circular packet ring (self-delimited 1-byte length prefix)
// ============================================================================

void FlightLogger::pretrigger_clear() noexcept {
    pretrig_head_ = 0U;
    pretrig_tail_ = 0U;
    pretrig_used_ = 0U;
    pretrig_packets_ = 0U;
}

void FlightLogger::pretrigger_push(const uint8_t* pkt, size_t len) noexcept {
    if ((pkt == nullptr) || (len == 0U) || (len > rc::log_ccsds::kMaxLogPacketBytes)) {
        return;
    }
    const size_t need = 1U + len;
    if (need > kPretriggerRingBytes) {
        return;
    }
    while ((kPretriggerRingBytes - pretrig_used_) < need) {
        if (pretrig_packets_ == 0U) {
            pretrigger_clear();
            break;
        }
        const size_t oldest_len = 1U + static_cast<size_t>(pretrig_buf_[pretrig_head_]);
        pretrig_head_ = (pretrig_head_ + oldest_len) % kPretriggerRingBytes;
        pretrig_used_ -= oldest_len;
        --pretrig_packets_;
    }
    pretrig_buf_[pretrig_tail_] = static_cast<uint8_t>(len);
    pretrig_tail_ = (pretrig_tail_ + 1U) % kPretriggerRingBytes;
    for (size_t i = 0U; i < len; ++i) {
        pretrig_buf_[pretrig_tail_] = pkt[i];
        pretrig_tail_ = (pretrig_tail_ + 1U) % kPretriggerRingBytes;
    }
    pretrig_used_ += need;
    ++pretrig_packets_;
}

bool FlightLogger::pretrigger_pop(uint8_t* out, size_t* out_len) noexcept {
    if ((pretrig_packets_ == 0U) || (out == nullptr) || (out_len == nullptr)) {
        return false;
    }
    const size_t len = static_cast<size_t>(pretrig_buf_[pretrig_head_]);
    pretrig_head_ = (pretrig_head_ + 1U) % kPretriggerRingBytes;
    for (size_t i = 0U; i < len; ++i) {
        out[i] = pretrig_buf_[pretrig_head_];
        pretrig_head_ = (pretrig_head_ + 1U) % kPretriggerRingBytes;
    }
    pretrig_used_ -= (1U + len);
    --pretrig_packets_;
    *out_len = len;
    return true;
}

// ============================================================================
// Session & page staging internals
// ============================================================================

void FlightLogger::flush_imu_batch() noexcept {
    rc::log_ccsds::LogImuBatchSdu batch{};
    if (!imu_batch_.take(&batch)) {
        return;
    }
    std::array<uint8_t, rc::log_ccsds::kMaxLogPacketBytes> pkt{};
    const size_t n = rc::log_ccsds::encode_log_imu_batch_packet(pkt.data(), pkt.size(), seq_, batch);
    if (n > 0U) {
        emit_packet(pkt.data(), n);
    }
}

void FlightLogger::emit_packet(const uint8_t* pkt, size_t len,
                               bool force_flush_page) noexcept {
    const LoggerHsmState st = state();
    if (st == LOGGER_HSM_ARMED) {
        pretrigger_push(pkt, len);
        return;
    }
    if (st != LOGGER_HSM_LOGGING) {
        return;
    }
    if (!page_builder_.fits(static_cast<uint32_t>(len))) {
        stage_current_page();
    }
    if (!page_builder_.add(pkt, static_cast<uint32_t>(len))) {
        ++dropped_packets_;
        overflow_latched_ = true;
        return;
    }
    if (force_flush_page) {
        stage_current_page();
    }
}

void FlightLogger::stage_current_page() noexcept {
    if (page_builder_.empty()) {
        return;
    }
    if (overflow_latched_) {
        page_builder_.set_flags(rc::spl::kPageFlagOverflow);
        overflow_latched_ = false;
    }
    if ((free_pages_ <= pending_count_) && (cfg_.full_policy == rc::log_store::LogFullPolicy::kStop)) {
        ++dropped_pages_;
        page_builder_.begin(active_session_id_, active_page_seq_, active_page_flags_);
        return;
    }
    if (pending_count_ >= kPendingPageCap) {
        ++dropped_pages_;
        overflow_latched_ = true;
        page_builder_.begin(active_session_id_, active_page_seq_, active_page_flags_);
        return;
    }
    const uint8_t* finalized = page_builder_.finalize();
    PendingPage& slot = pending_[pending_tail_];
    slot.session_id = active_session_id_;
    std::memcpy(slot.bytes.data(), finalized, rc::spl::kPageBytes);
    pending_tail_ = (pending_tail_ + 1U) % kPendingPageCap;
    ++pending_count_;
    ++pages_staged_;
    ++active_page_seq_;
    page_builder_.begin(active_session_id_, active_page_seq_, active_page_flags_);
}

void FlightLogger::emit_event_internal(rc::log_ccsds::LogEventId id, uint8_t d0,
                                       uint8_t d1, uint8_t d2, uint8_t d3,
                                       bool force_flush) noexcept {
    rc::log_ccsds::LogEventSdu ev{};
    rc::log_ccsds::stamp_cuc_l2_us(now_us_, &ev.cuc_l2_coarse_s, &ev.cuc_l2_fine);
    ev.event_id = id;
    ev.event_d0 = d0;
    ev.event_d1 = d1;
    ev.event_d2 = d2;
    ev.event_d3 = d3;
    std::array<uint8_t, rc::log_ccsds::kMaxLogPacketBytes> pkt{};
    const size_t n = rc::log_ccsds::encode_log_event_packet(pkt.data(), pkt.size(), seq_, ev);
    if (n > 0U) {
        if (!page_builder_.fits(static_cast<uint32_t>(n))) {
            stage_current_page();
        }
        (void)page_builder_.add(pkt.data(), static_cast<uint32_t>(n));
        if (force_flush) {
            stage_current_page();
        }
    }
}

void FlightLogger::open_session(uint16_t sid, uint32_t start_seq, bool recovery,
                                bool drain_pretrigger) noexcept {
    active_session_id_ = sid;
    last_session_id_ = sid;
    active_page_seq_ = start_seq;
    recovery_session_ = recovery;
    active_page_flags_ = recovery ? rc::spl::kPageFlagRecovery : 0U;
    landed_seen_ = false;
    landed_at_us_ = 0U;
    page_builder_.begin(active_session_id_, active_page_seq_, active_page_flags_);

    // Write APID 0x010 LogSessionTm as first packet of every session.
    rc::log_ccsds::LogSessionSdu sess = session_tmpl_;
    rc::log_ccsds::stamp_cuc_l2_us(now_us_, &sess.cuc_l2_coarse_s, &sess.cuc_l2_fine);
    if (recovery) {
        sess.sess_boot_flags = static_cast<uint8_t>(sess.sess_boot_flags | 0x04U);
    }
    std::array<uint8_t, rc::log_ccsds::kMaxLogPacketBytes> pkt{};
    const size_t n = rc::log_ccsds::encode_log_session_packet(pkt.data(), pkt.size(), seq_, sess);
    if (n > 0U) {
        (void)page_builder_.add(pkt.data(), static_cast<uint32_t>(n));
    }

    if (recovery) {
        emit_event_internal(rc::log_ccsds::LogEventId::kResetRecovered,
                            static_cast<uint8_t>(sid >> kByteShift8),
                            static_cast<uint8_t>(sid & kByteMask), 0U, 0U, false);
    }

    if (drain_pretrigger) {
        const uint32_t pre_count = pretrig_packets_;
        emit_event_internal(rc::log_ccsds::LogEventId::kTriggerFired,
                            pending_trigger_source_,
                            static_cast<uint8_t>((pre_count >> kByteShift8) & kByteMask),
                            static_cast<uint8_t>(pre_count & kByteMask), 0U, false);
        // Drain pre-trigger ring into the open page builder directly.
        std::array<uint8_t, rc::log_ccsds::kMaxLogPacketBytes> tmp{};
        size_t len = 0U;
        pretrig_drained_ = 0U;
        while (pretrigger_pop(tmp.data(), &len)) {
            if (!page_builder_.fits(static_cast<uint32_t>(len))) {
                stage_current_page();
            }
            if (page_builder_.add(tmp.data(), static_cast<uint32_t>(len))) {
                ++pretrig_drained_;
            } else {
                ++dropped_packets_;
            }
        }
    }
}

void FlightLogger::close_session(rc::log_ccsds::LogEventId close_event) noexcept {
    // Flush any partial IMU batch, append close event, and seal final partial page.
    rc::log_ccsds::LogImuBatchSdu batch{};
    if (imu_batch_.take(&batch)) {
        std::array<uint8_t, rc::log_ccsds::kMaxLogPacketBytes> pkt{};
        const size_t n = rc::log_ccsds::encode_log_imu_batch_packet(pkt.data(), pkt.size(), seq_, batch);
        if (n > 0U) {
            if (!page_builder_.fits(static_cast<uint32_t>(n))) {
                stage_current_page();
            }
            (void)page_builder_.add(pkt.data(), static_cast<uint32_t>(n));
        }
    }
    emit_event_internal(close_event, 0U, 0U, 0U, 0U, true);
}

// ============================================================================
// STARS HSM Hooks
// ============================================================================

void FlightLogger::hook_on_enter_idle(void* /*ctx*/) noexcept {}
void FlightLogger::hook_on_enter_armed(void* /*ctx*/) noexcept {}
void FlightLogger::hook_on_exit_armed(void* /*ctx*/) noexcept {}
void FlightLogger::hook_on_enter_logging(void* /*ctx*/) noexcept {}
void FlightLogger::hook_on_exit_logging(void* /*ctx*/) noexcept {}
void FlightLogger::hook_on_enter_stopped(void* /*ctx*/) noexcept {}
void FlightLogger::hook_on_enter_full(void* /*ctx*/) noexcept {}

bool FlightLogger::hook_guard_has_space(void* ctx) noexcept {
    const auto* s = self_from(ctx);
    return (s->free_pages_ > s->pending_count_) && !s->erase_pending_;
}

bool FlightLogger::hook_guard_storage_full(void* ctx) noexcept {
    const auto* s = self_from(ctx);
    return (s->free_pages_ <= s->pending_count_) && !s->erase_pending_;
}

bool FlightLogger::hook_guard_can_erase(void* ctx) noexcept {
    const auto* s = self_from(ctx);
    return !s->erase_pending_ && (s->pending_count_ == 0U);
}

bool FlightLogger::hook_guard_post_landing_elapsed(void* ctx) noexcept {
    const auto* s = self_from(ctx);
    if (!s->landed_seen_ || !s->cfg_.post_landing_stop_ms.enabled) {
        return false;
    }
    const uint64_t wait_us =
        static_cast<uint64_t>(s->cfg_.post_landing_stop_ms.value) * kUsPerMs;
    return (s->now_us_ >= s->landed_at_us_) && ((s->now_us_ - s->landed_at_us_) >= wait_us);
}

void FlightLogger::hook_act_prepare_armed(void* ctx) noexcept {
    auto* s = self_from(ctx);
    s->pretrigger_clear();
    s->imu_batch_.reset(s->cfg_.imu_period_us);
    s->accel_trigger_.reset();
    s->landed_seen_ = false;
}

void FlightLogger::hook_act_mark_full(void* ctx) noexcept {
    auto* s = self_from(ctx);
    s->pretrigger_clear();
}

void FlightLogger::hook_act_open_manual_session(void* ctx) noexcept {
    auto* s = self_from(ctx);
    s->pretrigger_clear();
    s->imu_batch_.reset(s->cfg_.imu_period_us);
    const uint16_t sid = static_cast<uint16_t>(s->last_session_id_ + 1U);
    s->open_session(sid, 0U, false, false);
}

void FlightLogger::hook_act_open_recovery_session(void* ctx) noexcept {
    auto* s = self_from(ctx);
    s->pretrigger_clear();
    s->imu_batch_.reset(s->cfg_.imu_period_us);
    const uint16_t sid = (s->pending_recovery_sid_ != 0U)
                             ? s->pending_recovery_sid_
                             : static_cast<uint16_t>(s->last_session_id_ + 1U);
    s->open_session(sid, s->pending_recovery_seq_, true, false);
}

void FlightLogger::hook_act_begin_erase(void* ctx) noexcept {
    auto* s = self_from(ctx);
    s->erase_pending_ = true;
}

void FlightLogger::hook_act_open_triggered_session(void* ctx) noexcept {
    auto* s = self_from(ctx);
    // Flush any partial IMU batch into pretrigger first so zero samples are lost.
    rc::log_ccsds::LogImuBatchSdu batch{};
    if (s->imu_batch_.take(&batch)) {
        std::array<uint8_t, rc::log_ccsds::kMaxLogPacketBytes> pkt{};
        const size_t n = rc::log_ccsds::encode_log_imu_batch_packet(
            pkt.data(), pkt.size(), s->seq_, batch);
        if (n > 0U) {
            s->pretrigger_push(pkt.data(), n);
        }
    }
    const uint16_t sid = static_cast<uint16_t>(s->last_session_id_ + 1U);
    s->open_session(sid, 0U, false, true);
}

void FlightLogger::hook_act_discard_pretrigger(void* ctx) noexcept {
    auto* s = self_from(ctx);
    s->pretrigger_clear();
    s->imu_batch_.reset(s->cfg_.imu_period_us);
    s->accel_trigger_.reset();
}

void FlightLogger::hook_act_start_post_landing(void* ctx) noexcept {
    auto* s = self_from(ctx);
    if (!s->landed_seen_) {
        s->landed_seen_ = true;
        s->landed_at_us_ = s->now_us_;
    }
}

void FlightLogger::hook_act_close_stopped(void* ctx) noexcept {
    auto* s = self_from(ctx);
    s->close_session(rc::log_ccsds::LogEventId::kLogStopped);
}

void FlightLogger::hook_act_close_full(void* ctx) noexcept {
    auto* s = self_from(ctx);
    s->close_session(rc::log_ccsds::LogEventId::kLogFull);
}

void FlightLogger::hook_act_reset_idle(void* ctx) noexcept {
    auto* s = self_from(ctx);
    s->landed_seen_ = false;
    s->pretrigger_clear();
    s->imu_batch_.reset(s->cfg_.imu_period_us);
}

}  // namespace rc::logging
