// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Non-blocking Format 3 raw SPG1 page-stream download over USB CDC.

#include "logging/log_page_download.h"

#include <array>
#include <cstddef>

#include "active_objects/ao_logger.h"
#include "logging/crc32.h"
#include "pico/time.h"
#include "rocketchip/rc_log.h"
#include "tusb.h"

namespace rc::logging {
namespace {

constexpr uint32_t kStepBudgetUs = 2000U;
constexpr uint32_t kStepMaxBytes = 4096U;
constexpr size_t kChunkMaxBytes = 256U;
constexpr uint32_t kStallTimeoutUs = 2000000U;
constexpr size_t kLineBytes = 80U;
constexpr uint32_t kCrcInit = 0xFFFFFFFFU;

enum class DlPhase : uint8_t {
    kIdle = 0U,
    kDrainLog,
    kHeader,
    kPayload,
    kFooter,
};

struct PageDownloadState {
    DlPhase phase = DlPhase::kIdle;
    uint16_t session_id = 0U;
    uint32_t page_count = 0U;
    uint32_t total_bytes = 0U;
    uint32_t bytes_sent = 0U;
    uint32_t crc_state = kCrcInit;
    uint32_t last_progress_us = 0U;
    char line[kLineBytes]{};
    uint32_t line_len = 0U;
};

PageDownloadState g_dl{};

bool send_line_nonblocking() noexcept {
    if (tud_cdc_write_available() < g_dl.line_len) {
        return false;
    }
    (void)tud_cdc_write(g_dl.line, g_dl.line_len);
    tud_cdc_write_flush();
    return true;
}

void fail_download(const char* reason) noexcept {
    const uint32_t sent = g_dl.bytes_sent;
    g_dl.phase = DlPhase::kIdle;
    rc_log_hold_cdc_binary(0);
    rc::rc_log("\nLOGDUMP ERR %s %lu\n",
               reason, static_cast<unsigned long>(sent));
}

void step_drain_log(uint32_t now_us) noexcept {
    rc_log_drain_to_cdc();
    if (rc_log_pending_bytes() == 0U) {
        rc_log_hold_cdc_binary(1);
        g_dl.line_len = static_cast<uint32_t>(rc::rc_snprintf(
            g_dl.line, sizeof(g_dl.line), "LOGDUMP BEGIN %u %lu %lu\n",
            static_cast<unsigned>(g_dl.session_id),
            static_cast<unsigned long>(g_dl.page_count),
            static_cast<unsigned long>(g_dl.total_bytes)));
        g_dl.last_progress_us = now_us;
        g_dl.phase = DlPhase::kHeader;
    }
}

void step_payload(uint32_t start_us) noexcept {
    std::array<uint8_t, kChunkMaxBytes> buf{};
    uint32_t sent_this_step = 0U;

    while ((g_dl.phase == DlPhase::kPayload) &&
           (sent_this_step < kStepMaxBytes) &&
           ((time_us_32() - start_us) < kStepBudgetUs)) {
        const uint32_t room = tud_cdc_write_available();
        if (room == 0U) {
            break;
        }
        const uint32_t remaining = g_dl.total_bytes - g_dl.bytes_sent;
        if (remaining == 0U) {
            g_dl.phase = DlPhase::kFooter;
            break;
        }
        uint32_t want = remaining;
        if (want > room) {
            want = room;
        }
        if (want > kChunkMaxBytes) {
            want = static_cast<uint32_t>(kChunkMaxBytes);
        }
        if (want > (kStepMaxBytes - sent_this_step)) {
            want = kStepMaxBytes - sent_this_step;
        }

        const size_t got = AO_Logger_read_session(
            g_dl.session_id, g_dl.bytes_sent, buf.data(), want);
        if (got == 0U) {
            fail_download("READ");
            return;
        }
        const uint32_t written = tud_cdc_write(buf.data(), static_cast<uint32_t>(got));
        if (written > 0U) {
            g_dl.crc_state = rc::crc32_update(g_dl.crc_state, buf.data(), written);
            g_dl.bytes_sent += written;
            sent_this_step += written;
            g_dl.last_progress_us = time_us_32();
            if (g_dl.bytes_sent >= g_dl.total_bytes) {
                g_dl.phase = DlPhase::kFooter;
            }
        }
    }
    if (sent_this_step > 0U) {
        tud_cdc_write_flush();
    }
}

bool step_footer() noexcept {
    const uint32_t final_crc = g_dl.crc_state ^ kCrcInit;
    g_dl.line_len = static_cast<uint32_t>(rc::rc_snprintf(
        g_dl.line, sizeof(g_dl.line), "LOGDUMP END %08lX\n",
        static_cast<unsigned long>(final_crc)));
    if (!send_line_nonblocking()) {
        return false;
    }
    g_dl.phase = DlPhase::kIdle;
    rc_log_hold_cdc_binary(0);
    return true;
}

}  // namespace

PageDownloadBegin page_download_begin(const rc::log_store::SessionSpan& span) noexcept {
    if ((g_dl.phase != DlPhase::kIdle) || AO_Logger_erase_active()) {
        return PageDownloadBegin::kBusy;
    }
    if ((span.session_id == 0U) || (span.total_bytes == 0U)) {
        return PageDownloadBegin::kNotFound;
    }
    g_dl = PageDownloadState{};
    g_dl.phase = DlPhase::kDrainLog;
    g_dl.session_id = span.session_id;
    g_dl.page_count = span.page_count;
    g_dl.total_bytes = span.total_bytes;
    g_dl.crc_state = kCrcInit;
    g_dl.last_progress_us = time_us_32();
    return PageDownloadBegin::kOk;
}

bool page_download_step() noexcept {
    if (g_dl.phase == DlPhase::kIdle) {
        return true;
    }
    if (!tud_cdc_connected()) {
        fail_download("DISCONNECT");
        return true;
    }
    const uint32_t now_us = time_us_32();
    if ((now_us - g_dl.last_progress_us) >= kStallTimeoutUs) {
        fail_download("STALL");
        return true;
    }

    switch (g_dl.phase) {
    case DlPhase::kDrainLog:
        step_drain_log(now_us);
        return false;
    case DlPhase::kHeader:
        if (send_line_nonblocking()) {
            g_dl.last_progress_us = time_us_32();
            g_dl.phase = (g_dl.total_bytes > 0U) ? DlPhase::kPayload : DlPhase::kFooter;
        }
        return false;
    case DlPhase::kPayload:
        step_payload(now_us);
        return g_dl.phase == DlPhase::kIdle;
    case DlPhase::kFooter:
        return step_footer();
    case DlPhase::kIdle:
    default:
        return true;
    }
}

bool page_download_active() noexcept {
    return g_dl.phase != DlPhase::kIdle;
}

void page_download_abort() noexcept {
    if (g_dl.phase != DlPhase::kIdle) {
        fail_download("ABORT");
    }
}

PageDownloadProgress page_download_progress() noexcept {
    PageDownloadProgress p{};
    p.session_id = g_dl.session_id;
    p.bytes_sent = g_dl.bytes_sent;
    p.total_bytes = g_dl.total_bytes;
    return p;
}

}  // namespace rc::logging
