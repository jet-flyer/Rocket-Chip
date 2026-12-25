// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Host tests for hardware-agnostic Core 1 -> Core 0 RawSampleRing SPSC queue
// and Core 0 Stage 2A WCET budget tracker.

#include <gtest/gtest.h>

#include <cstdint>

#include "core1/raw_sample_ring.h"
#include "diag/core0_wcet.h"

using namespace rc::core1;
using namespace rc::diag;

TEST(RawSampleRingTest, FifoOrderWrapAndDropAccounting) {
    RawSampleRing<RawImuSample, 8U> ring;
    EXPECT_TRUE(ring.empty());
    EXPECT_EQ(ring.size(), 0U);
    EXPECT_EQ(ring.drops(), 0U);

    // Capacity 8 holds 7 usable items cleanly.
    for (uint16_t i = 0U; i < 7U; ++i) {
        RawImuSample s{};
        s.sample_seq = i;
        s.timestamp_us = 1000ULL + (i * 4444ULL);
        s.accel[2] = static_cast<int16_t>(2048 + i);
        EXPECT_TRUE(ring.push(s));
    }
    EXPECT_EQ(ring.size(), 7U);

    // 8th push fails without corrupting existing items and counts drop.
    RawImuSample extra{};
    extra.sample_seq = 99U;
    EXPECT_FALSE(ring.push(extra));
    EXPECT_EQ(ring.drops(), 1U);

    // Pop 4 items, push 4 more to test wrap-around.
    for (uint16_t i = 0U; i < 4U; ++i) {
        RawImuSample out{};
        ASSERT_TRUE(ring.pop(&out));
        EXPECT_EQ(out.sample_seq, i);
    }
    for (uint16_t i = 7U; i < 11U; ++i) {
        RawImuSample s{};
        s.sample_seq = i;
        EXPECT_TRUE(ring.push(s));
    }
    for (uint16_t i = 4U; i < 11U; ++i) {
        RawImuSample out{};
        ASSERT_TRUE(ring.pop(&out));
        EXPECT_EQ(out.sample_seq, i);
    }
    EXPECT_TRUE(ring.empty());
    RawImuSample dummy{};
    EXPECT_FALSE(ring.pop(&dummy));
}

TEST(RawSampleRingTest, ClipFlagsAndSramFootprint) {
    const int16_t ok_a[3] = {100, -200, 2048};
    const int16_t ok_g[3] = {10, -20, 30};
    EXPECT_EQ(raw_imu_clip_flags(ok_a, ok_g), 0U);

    const int16_t clip_a[3] = {32767, 0, 0};
    const int16_t clip_g[3] = {0, -32768, 0};
    EXPECT_EQ(raw_imu_clip_flags(clip_a, ok_g), kRawQualityAccelClip);
    EXPECT_EQ(raw_imu_clip_flags(ok_a, clip_g), kRawQualityGyroClip);
    EXPECT_EQ(raw_imu_clip_flags(clip_a, clip_g),
              static_cast<uint8_t>(kRawQualityAccelClip | kRawQualityGyroClip));

    // Verify compact SRAM footprint (~4.6 KiB total across all three SPSC rings).
    const size_t total_bytes =
        sizeof(RawImuRing) + sizeof(RawBaroRing) + sizeof(RawMagRing);
    EXPECT_LE(total_bytes, 4800U);
}

TEST(Core0WcetTrackerTest, Stage2ABudgetEnforcement) {
    Core0WcetTracker wcet;
    wcet.reset();
    EXPECT_TRUE(wcet.within_budget());
    EXPECT_EQ(wcet.combined_wcet_us(true), kCore0FlashAllowanceUs);

    // Typical Core 0 AO WCETs summing to 5,200 us + 3,000 us flash = 8,200 <= 9,000 us
    wcet.note_ao_us(Core0AoSlot::kFlightDirector, 1200U);
    wcet.note_ao_us(Core0AoSlot::kLogger, 900U);
    wcet.note_ao_us(Core0AoSlot::kTelemetry, 1100U);
    wcet.note_ao_us(Core0AoSlot::kRadio, 1400U);
    wcet.note_ao_us(Core0AoSlot::kHealthMonitor, 600U);
    wcet.note_flash_prog_us(1800U);
    EXPECT_EQ(wcet.sum_ao_wcet_us(), 5200U);
    EXPECT_EQ(wcet.flash_prog_max_us(), 1800U);
    EXPECT_EQ(wcet.combined_wcet_us(true), 8200U);
    EXPECT_EQ(wcet.combined_wcet_us(false), 7000U);
    EXPECT_TRUE(wcet.within_budget());
    EXPECT_EQ(wcet.over_budget_count(), 0U);

    // Exceeding budget (5,200 + 1,000 + 3,000 = 9,200 > 9,000 us) flags violation.
    wcet.note_ao_us(Core0AoSlot::kRcOs, 1000U);
    EXPECT_FALSE(wcet.within_budget(true));
    EXPECT_GT(wcet.over_budget_count(), 0U);
}
