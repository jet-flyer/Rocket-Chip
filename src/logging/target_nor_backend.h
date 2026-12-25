// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Target-only, vtable-free (P10 Rule 9) RP2350 QSPI NOR flash backend for
// rc::log_store::NorFlashLogStore<TargetNorFlashBackend>.
//
// Enforces every RP2350 multicore flash invariant:
//   - Single write gate via rc::spl::store_flash_write() (bounds + blank-check)
//   - Core 1 I2C pause BEFORE flash_safe_execute (R-17)
//   - flash_gate_begin() / flash_gate_end() stall timing (FSK item 2)
//   - i2c_master_reset() AFTER every flash op (LL Entry 31)
//   - Core 1 I2C resume AFTER I2C recovery
//   - Reports page-program duration to Core0WcetTracker (Stage 2A budget)

#ifndef ROCKETCHIP_LOGGING_TARGET_NOR_BACKEND_H
#define ROCKETCHIP_LOGGING_TARGET_NOR_BACKEND_H

#include <cstdint>
#include <cstring>

#include "diag/core0_wcet.h"
#include "drivers/i2c_master.h"
#include "logging/flash_gate.h"
#include "logging/sensor_page_store.h"
#include "pico/error.h"
#include "pico/time.h"
#include "rocketchip/rc_log.h"
#include "rocketchip/shared_state.h"

namespace rc::logging {

class TargetNorFlashBackend {
public:
    static constexpr uint32_t kPagesPerSector =
        FLASH_SECTOR_SIZE / FLASH_PAGE_SIZE;

    explicit TargetNorFlashBackend(rc::diag::Core0WcetTracker* wcet = nullptr) noexcept
        : wcet_(wcet) {}

    void set_wcet_tracker(rc::diag::Core0WcetTracker* wcet) noexcept {
        wcet_ = wcet;
    }

    static constexpr uint32_t total_pages() noexcept {
        return rc::spl::kStorePages;
    }

    static constexpr uint32_t pages_per_sector() noexcept {
        return kPagesPerSector;
    }

    static constexpr uint32_t total_sectors() noexcept {
        return rc::spl::kStorePages / kPagesPerSector;
    }

    const uint8_t* page_ptr(uint32_t page_idx) const noexcept {
        if (page_idx >= rc::spl::kStorePages) {
            return nullptr;
        }
        return rc::spl::store_ptr(
            rc::spl::kStoreStart + (page_idx * rc::spl::kPageBytes));
    }

    bool read_page(uint32_t page_idx, uint8_t* out) const noexcept {
        const uint8_t* src = page_ptr(page_idx);
        if ((src == nullptr) || (out == nullptr)) {
            return false;
        }
        std::memcpy(out, src, rc::spl::kPageBytes);
        return true;
    }

    bool program_page(uint32_t page_idx, const uint8_t* page) noexcept {
        if ((page_idx >= rc::spl::kStorePages) || (page == nullptr)) {
            return false;
        }
        const uint32_t offset =
            rc::spl::kStoreStart + (page_idx * rc::spl::kPageBytes);

        rc::core1_i2c_pause();
        const uint64_t t0 = rc::flash_gate_begin();
        const int res = rc::spl::store_flash_write(
            rc::spl::StoreOp::kProgramPage, offset, page);
        const uint64_t t1 = time_us_64();
        rc::flash_gate_end(rc::FlashOpType::kProgram, t0, res);

        if (!i2c_master_reset()) {
            rc::rc_log("[WARN] I2C reset failed after log page program\n");
        }
        rc::core1_i2c_resume();

        if (wcet_ != nullptr) {
            const uint32_t dt_us = (t1 >= t0)
                ? static_cast<uint32_t>(t1 - t0)
                : 0U;
            wcet_->note_flash_prog_us(dt_us);
        }
        return res == PICO_OK;
    }

    bool erase_sector(uint32_t sector_idx) noexcept {
        if (sector_idx >= total_sectors()) {
            return false;
        }
        const uint32_t offset =
            rc::spl::kStoreStart + (sector_idx * FLASH_SECTOR_SIZE);

        rc::core1_i2c_pause();
        const uint64_t t0 = rc::flash_gate_begin();
        const int res = rc::spl::store_flash_write(
            rc::spl::StoreOp::kEraseSector, offset, nullptr);
        rc::flash_gate_end(rc::FlashOpType::kErase, t0, res);

        if (!i2c_master_reset()) {
            rc::rc_log("[WARN] I2C reset failed after log sector erase\n");
        }
        rc::core1_i2c_resume();

        return res == PICO_OK;
    }

private:
    rc::diag::Core0WcetTracker* wcet_ = nullptr;
};

}  // namespace rc::logging

#endif  // ROCKETCHIP_LOGGING_TARGET_NOR_BACKEND_H
