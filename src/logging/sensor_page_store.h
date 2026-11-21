// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Flash store for sensor_page_log pages, bounded to the flash_layout.h log
// region [kFlashLogStart, kFlashLogEnd). Every program and erase goes through
// store_flash_write(), the single write gate. Board-independent: sizes come
// from flash_layout.h and the SDK. Target only (hardware_flash). Callers
// sharing I2C must reattach it after each flash op (LL Entry 31).

#ifndef ROCKETCHIP_SENSOR_PAGE_STORE_H
#define ROCKETCHIP_SENSOR_PAGE_STORE_H

#include <stdint.h>

#include "hardware/flash.h"
#include "pico/error.h"
#include "pico/flash.h"
#include "pico/platform.h"
#include "rocketchip/flash_layout.h"
#include "logging/log_region.h"
#include "logging/sensor_page_log.h"

namespace rc::spl {

inline constexpr LogRegion kStoreRegion = {kFlashLogStart, kFlashLogEnd};
inline constexpr uint32_t kStoreStart = kStoreRegion.start;
inline constexpr uint32_t kStoreEnd   = kStoreRegion.end;
inline constexpr uint32_t kStoreBytes = kStoreEnd - kStoreStart;
inline constexpr uint32_t kStorePages = kStoreBytes / kPageBytes;
// Single-core caller: flash_safe_execute only masks IRQs, no lockout wait.
inline constexpr uint32_t kStoreSafeTimeoutMs = 100U;

static_assert(kPageBytes == FLASH_PAGE_SIZE, "Log page must equal flash program page");
static_assert(kStoreStart % FLASH_SECTOR_SIZE == 0U, "Log start not sector aligned");
static_assert(kStoreEnd % FLASH_SECTOR_SIZE == 0U, "Log end not sector aligned");
static_assert(kStoreEnd <= kFlashSafeTestOffset, "Log region reaches the config/cal sectors");
static_assert(kStoreStart >= kFlashFirmwareReserve, "Log region overlaps the firmware image");

enum class StoreOp : uint8_t {
    kProgramPage,
    kEraseSector,
};

struct StoreOpArgs {
    StoreOp        op;
    uint32_t       offset;
    const uint8_t* data;
};

inline void __no_inline_not_in_flash_func(store_flash_cb)(void* param) {
    const auto* a = static_cast<const StoreOpArgs*>(param);
    if (a->op == StoreOp::kProgramPage) {
        flash_range_program(a->offset, a->data, FLASH_PAGE_SIZE);
    } else {
        flash_range_erase(a->offset, FLASH_SECTOR_SIZE);
    }
}

inline const uint8_t* store_ptr(uint32_t offset) {
    return reinterpret_cast<const uint8_t*>(XIP_BASE + offset);
}

inline bool store_range_erased(uint32_t offset, uint32_t size) {
    const uint8_t* p = store_ptr(offset);
    for (uint32_t i = 0; i < size; ++i) {
        if (p[i] != 0xFFU) {
            return false;
        }
    }
    return true;
}

// Single write gate: refuses any range outside the log region (below the log
// base or touching the config/cal sectors) and misaligned ops.
inline int store_flash_write(StoreOp op, uint32_t offset, const uint8_t* data) {
    const uint32_t size = (op == StoreOp::kProgramPage) ? FLASH_PAGE_SIZE : FLASH_SECTOR_SIZE;
    if (!region_permits(kStoreRegion, offset, size) || (offset % size) != 0U) {
        return PICO_ERROR_NOT_PERMITTED;
    }
    if (op == StoreOp::kProgramPage && (data == nullptr || !store_range_erased(offset, size))) {
        return PICO_ERROR_NOT_PERMITTED;
    }
    StoreOpArgs args = {op, offset, data};
    int rc = flash_safe_execute(store_flash_cb, &args, kStoreSafeTimeoutMs);
    if (rc == PICO_OK && op == StoreOp::kEraseSector && !store_range_erased(offset, size)) {
        rc = PICO_ERROR_IO;
    }
    return rc;
}

// Full-region append scan (~0.3 s over 3.5 MB of XIP reads): boot and
// after erase only; callers then keep the cursor with cursor_after_page().
inline LogCursor store_scan() {
    return region_scan(store_ptr(kStoreStart), kStorePages);
}

inline uint32_t store_cursor_offset(const LogCursor& c) {
    return kStoreStart + c.endPage * kPageBytes;
}

} // namespace rc::spl

#endif // ROCKETCHIP_SENSOR_PAGE_STORE_H
