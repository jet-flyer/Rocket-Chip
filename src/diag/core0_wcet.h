// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Pure Core 0 per-AO WCET tracker & Stage 2A budget verifier.
//
// Stage 2A scheduling invariant (LOGGING_REWORK_PLAN_2026-12-24.md):
//   sum(Core 0 AO WCETs) + flash_prog_max_us <= kCore0WcetBudgetUs (9,000 us)
// leaving >= 1,000 us margin inside the 10,000 us (100 Hz) QV tick period
// (with 3,000 us nominal allowance for one 256 B NOR flash page program).
//
// Zero heap, zero SDK dependencies; feeds APID 0x014 LogStatusTm.

#ifndef ROCKETCHIP_DIAG_CORE0_WCET_H
#define ROCKETCHIP_DIAG_CORE0_WCET_H

#include <array>
#include <cstddef>
#include <cstdint>

namespace rc::diag {

inline constexpr uint32_t kCore0TickPeriodUs       = 10000U;  // 100 Hz QF tick
inline constexpr uint32_t kCore0FlashAllowanceUs   = 3000U;   // Stage 2A 256 B page-program cap
inline constexpr uint32_t kCore0WcetBudgetUs       = 9000U;   // sum(AO WCETs) + flash <= 9 ms

enum class Core0AoSlot : uint8_t {
    kFlightDirector = 0U,
    kLogger         = 1U,
    kTelemetry      = 2U,
    kRadio          = 3U,
    kRfManager      = 4U,
    kHealthMonitor  = 5U,
    kLedEngine      = 6U,
    kNotify         = 7U,
    kRcOs           = 8U,
    kCount          = 9U,
};

inline constexpr size_t kCore0AoSlotCount = static_cast<size_t>(Core0AoSlot::kCount);

class Core0WcetTracker {
public:
    void reset() noexcept {
        ao_max_us_.fill(0U);
        flash_prog_max_us_ = 0U;
        over_budget_count_ = 0U;
    }

    void note_ao_us(Core0AoSlot slot, uint32_t dur_us) noexcept {
        const size_t idx = static_cast<size_t>(slot);
        if (idx >= kCore0AoSlotCount) {
            return;
        }
        if (dur_us > ao_max_us_[idx]) {
            ao_max_us_[idx] = dur_us;
        }
        if (!within_budget()) {
            ++over_budget_count_;
        }
    }

    void note_flash_prog_us(uint32_t dur_us) noexcept {
        if (dur_us > flash_prog_max_us_) {
            flash_prog_max_us_ = dur_us;
        }
        if (!within_budget()) {
            ++over_budget_count_;
        }
    }

    uint32_t ao_max_us(Core0AoSlot slot) const noexcept {
        const size_t idx = static_cast<size_t>(slot);
        return (idx < kCore0AoSlotCount) ? ao_max_us_[idx] : 0U;
    }

    uint32_t sum_ao_wcet_us() const noexcept {
        uint32_t sum = 0U;
        for (uint32_t v : ao_max_us_) {
            sum += v;
        }
        return sum;
    }

    uint32_t flash_prog_max_us() const noexcept { return flash_prog_max_us_; }

    // Effective flash stall term: max(measured, nominal 3 ms allowance) for
    // conservative Stage 2A margin checks.
    uint32_t combined_wcet_us(bool include_nominal_flash = true) const noexcept {
        const uint32_t flash_term =
            (include_nominal_flash && (flash_prog_max_us_ < kCore0FlashAllowanceUs))
                ? kCore0FlashAllowanceUs
                : flash_prog_max_us_;
        return sum_ao_wcet_us() + flash_term;
    }

    bool within_budget(bool include_nominal_flash = true) const noexcept {
        return combined_wcet_us(include_nominal_flash) <= kCore0WcetBudgetUs;
    }

    uint32_t over_budget_count() const noexcept { return over_budget_count_; }

    uint16_t clamped_u16_sum_ao_us() const noexcept {
        const uint32_t s = sum_ao_wcet_us();
        return (s > 0xFFFFU) ? 0xFFFFU : static_cast<uint16_t>(s);
    }

    uint16_t clamped_u16_flash_us() const noexcept {
        return (flash_prog_max_us_ > 0xFFFFU)
                   ? 0xFFFFU
                   : static_cast<uint16_t>(flash_prog_max_us_);
    }

private:
    std::array<uint32_t, kCore0AoSlotCount> ao_max_us_{};
    uint32_t flash_prog_max_us_ = 0U;
    uint32_t over_budget_count_ = 0U;
};

}  // namespace rc::diag

#endif  // ROCKETCHIP_DIAG_CORE0_WCET_H
