// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Log region rules shared by the flash store and host tests: the single
// write-gate check and the append scan. Pure (no SDK); bounds are passed in
// (the target takes them from flash_layout.h).

#ifndef ROCKETCHIP_LOG_REGION_H
#define ROCKETCHIP_LOG_REGION_H

#include <stdint.h>

#include "logging/sensor_page_log.h"

namespace rc::spl {

// Half-open flash offset range [start, end).
struct LogRegion {
    uint32_t start;
    uint32_t end;
};

// Write gate: a non-empty range wholly inside the region. Anything that
// starts below start, or touches end or above (config/cal), is refused.
constexpr bool region_permits(const LogRegion& r, uint32_t offset, uint32_t size) {
    return size != 0U && r.start < r.end && offset >= r.start && offset < r.end &&
           size <= r.end - offset;
}

// Append point as a page index: one past the highest page holding any
// non-0xFF byte, 0 when empty. Partially programmed or partially erased
// pages count as used, so they are never reprogrammed.
inline uint32_t region_find_end_page(const uint8_t* image, uint32_t pages) {
    uint32_t end = pages;
    while (end > 0U && page_is_erased(&image[(end - 1U) * kPageBytes])) {
        --end;
    }
    return end;
}

// Session of the newest CRC-valid page below endPage, skipping torn pages.
inline uint16_t region_last_session(const uint8_t* image, uint32_t endPage) {
    while (endPage > 0U) {
        --endPage;
        const uint8_t* page = &image[endPage * kPageBytes];
        if (page_check(page) == PageStatus::kValid) {
            return page_session(page);
        }
    }
    return 0U;
}

// Cached append point: scanned once (boot, after erase), then advanced on
// every page write so arming and dumping never rescan while sampling.
struct LogCursor {
    uint32_t endPage;      // first page to write
    uint16_t lastSession;  // newest valid session below endPage (0 if none)
};

inline LogCursor region_scan(const uint8_t* image, uint32_t pages) {
    const uint32_t end = region_find_end_page(image, pages);
    return {end, region_last_session(image, end)};
}

constexpr LogCursor cursor_after_page(const LogCursor& c, uint16_t session) {
    return {c.endPage + 1U, session};
}

} // namespace rc::spl

#endif // ROCKETCHIP_LOG_REGION_H
