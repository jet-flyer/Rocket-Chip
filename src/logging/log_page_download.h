// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Non-blocking Format 3 raw SPG1 page-stream download over USB CDC.
//
// Wire framing (matched by scripts/decode_flight_log.py):
//   LOGDUMP BEGIN <session_id> <page_count> <total_bytes>\n
//   <total_bytes of raw 256-byte SPG1 pages>
//   LOGDUMP END <crc32_hex>\n
// Or on stall/disconnect/abort:
//   LOGDUMP ERR <reason> <bytes_sent>\n
//
// Bounded per tick (<= 2 ms and <= 4 KiB per AO_RCOS step), zero flash ops,
// zero heap. Uses AO_Logger_read_session() so NOR and future SD stores work
// identically.

#ifndef ROCKETCHIP_LOGGING_LOG_PAGE_DOWNLOAD_H
#define ROCKETCHIP_LOGGING_LOG_PAGE_DOWNLOAD_H

#include <cstdint>

#include "logging/log_store.h"

namespace rc::logging {

enum class PageDownloadBegin : uint8_t {
    kOk = 0U,
    kBusy,
    kNotFound,
};

struct PageDownloadProgress {
    uint16_t session_id = 0U;
    uint32_t bytes_sent = 0U;
    uint32_t total_bytes = 0U;
};

PageDownloadBegin page_download_begin(const rc::log_store::SessionSpan& span) noexcept;
bool page_download_step() noexcept;
bool page_download_active() noexcept;
void page_download_abort() noexcept;
PageDownloadProgress page_download_progress() noexcept;

}  // namespace rc::logging

#endif  // ROCKETCHIP_LOGGING_LOG_PAGE_DOWNLOAD_H
