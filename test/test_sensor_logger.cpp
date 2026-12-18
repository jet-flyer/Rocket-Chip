// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
/**
 * @file test_sensor_logger.cpp
 * @brief Host tests for the sensor logger's flash rules, ring and trigger
 *
 * Tests:
 *   - Write gate (logging/log_region.h): boundaries at the log base and the
 *     config/cal base (0x3F9000 on 4 MB), size 0, overflow, inside ranges
 *   - Append scan: partially programmed / partially erased pages are used,
 *     torn page skipped for the session number, empty and full regions
 *   - Record ring (logging/record_ring.h): keep-newest limit, full refusal, FIFO order
 *   - Accel trigger (logging/launch_trigger.h): hold time, spikes, gaps, threshold
 *   - Cached append cursor: advancing per page write matches a fresh rescan
 *   - DPS310 plausibility limits (drivers/baro_dps310_limits.h), incl. the
 *     bench's bogus post-'c' sample (79,275 Pa, 109.5 C) and NaN
 */

#include <gtest/gtest.h>
#include <cstring>
#include <limits>
#include <vector>
#include "logging/launch_trigger.h"
#include "logging/log_region.h"
#include "logging/record_ring.h"
#include "logging/sensor_page_log.h"
#include "drivers/baro_dps310_limits.h"

using namespace rc::spl;

namespace {

// flash_layout.h on a 4 MB part: log [512 KB, 0x3F9000); config/cal above.
constexpr LogRegion kRegion = {0x080000U, 0x3F9000U};
constexpr uint32_t kSector = 4096U;

std::vector<uint8_t> erased_image(uint32_t pages) {
    return std::vector<uint8_t>(pages * kPageBytes, 0xFFU);
}

void write_valid_page(std::vector<uint8_t>& img, uint32_t index, uint16_t session,
                      uint32_t seq) {
    PageBuilder b;
    b.begin(session, seq);
    uint8_t r[kMaxRecordBytes];
    (void)b.add(r, encode_imu({seq, 0U, {1, 2, 3}, {4, 5, 6}, 7}, r));
    memcpy(&img[index * kPageBytes], b.finalize(), kPageBytes);
}

} // namespace

TEST(LogRegionGate, InsideRangesAllowed) {
    EXPECT_TRUE(region_permits(kRegion, kRegion.start, kPageBytes));
    EXPECT_TRUE(region_permits(kRegion, kRegion.start, kSector));
    EXPECT_TRUE(region_permits(kRegion, kRegion.end - kPageBytes, kPageBytes));
    EXPECT_TRUE(region_permits(kRegion, kRegion.end - kSector, kSector));
    EXPECT_TRUE(region_permits(kRegion, kRegion.start, kRegion.end - kRegion.start));
}

TEST(LogRegionGate, BelowLogBaseRefused) {
    EXPECT_FALSE(region_permits(kRegion, kRegion.start - kPageBytes, kPageBytes));
    EXPECT_FALSE(region_permits(kRegion, kRegion.start - kSector, kSector));
    EXPECT_FALSE(region_permits(kRegion, kRegion.start - 1U, 2U));
    EXPECT_FALSE(region_permits(kRegion, 0U, kPageBytes));
}

TEST(LogRegionGate, ConfigCalBaseRefused) {
    // Touching 0x3F9000 or above: test sector, radio cfg, table, cal.
    EXPECT_FALSE(region_permits(kRegion, kRegion.end, kPageBytes));
    EXPECT_FALSE(region_permits(kRegion, kRegion.end, kSector));
    EXPECT_FALSE(region_permits(kRegion, kRegion.end - kPageBytes, kPageBytes + 1U));
    EXPECT_FALSE(region_permits(kRegion, kRegion.end - kPageBytes, kSector));
    EXPECT_FALSE(region_permits(kRegion, kRegion.end - 1U, 2U));
    EXPECT_FALSE(region_permits(kRegion, 0x3FA000U, kSector));
    EXPECT_FALSE(region_permits(kRegion, 0x3FC000U, kSector));
    EXPECT_FALSE(region_permits(kRegion, 0x3FE000U, kSector));
    EXPECT_FALSE(region_permits(kRegion, kRegion.start, kRegion.end - kRegion.start + 1U));
}

TEST(LogRegionGate, DegenerateRefused) {
    EXPECT_FALSE(region_permits(kRegion, kRegion.start, 0U));
    EXPECT_FALSE(region_permits(kRegion, 0xFFFFFF00U, 0x200U));
    EXPECT_FALSE(region_permits(kRegion, kRegion.start, 0xFFFFFFFFU));
    EXPECT_FALSE(region_permits({0x1000U, 0x1000U}, 0x1000U, 1U));
    EXPECT_FALSE(region_permits({0x2000U, 0x1000U}, 0x1800U, 1U));
}

TEST(LogAppendScan, EmptyAndFull) {
    auto img = erased_image(8);
    EXPECT_EQ(region_find_end_page(img.data(), 8), 0U);
    EXPECT_EQ(region_last_session(img.data(), 0), 0U);
    write_valid_page(img, 7, 4U, 0U);
    EXPECT_EQ(region_find_end_page(img.data(), 8), 8U);
}

TEST(LogAppendScan, PartiallyProgrammedPageIsUsed) {
    auto img = erased_image(8);
    write_valid_page(img, 0, 1U, 0U);
    write_valid_page(img, 1, 1U, 1U);
    // Cut mid-program: only the first 40 bytes of page 2 landed.
    PageBuilder b;
    b.begin(1U, 2U);
    memcpy(&img[2 * kPageBytes], b.finalize(), 40);
    EXPECT_EQ(region_find_end_page(img.data(), 8), 3U);
    // A single programmed bit at the very end of a page also counts.
    img[5 * kPageBytes + kPageBytes - 1U] = 0xFEU;
    EXPECT_EQ(region_find_end_page(img.data(), 8), 6U);
}

TEST(LogAppendScan, PartiallyErasedPageIsUsed) {
    auto img = erased_image(8);
    write_valid_page(img, 3, 2U, 0U);
    // Cut mid-erase: the back half of page 3 erased, the front still old data.
    memset(&img[3 * kPageBytes + kPageBytes / 2U], 0xFF, kPageBytes / 2U);
    EXPECT_EQ(region_find_end_page(img.data(), 8), 4U);
    EXPECT_NE(page_check(&img[3 * kPageBytes]), PageStatus::kValid);
}

TEST(LogAppendScan, TornLastPageSkippedForSession) {
    auto img = erased_image(8);
    write_valid_page(img, 0, 6U, 0U);
    write_valid_page(img, 1, 6U, 1U);
    write_valid_page(img, 2, 6U, 2U);
    img[2 * kPageBytes + 20U] ^= 0x01U;  // torn: CRC fails
    const uint32_t end = region_find_end_page(img.data(), 8);
    EXPECT_EQ(end, 3U);
    EXPECT_EQ(region_last_session(img.data(), end), 6U);
}

TEST(RecordRing, KeepNewestHonoursLimit) {
    RecordRing<8, 4> ring;
    for (uint8_t i = 0; i < 20; ++i) {
        const uint8_t rec[2] = {i, static_cast<uint8_t>(i + 1U)};
        EXPECT_TRUE(ring.push_keep_newest(rec, 2, 5));
        EXPECT_LE(ring.size(), 5U);
    }
    uint32_t len = 0;
    const uint8_t* r = ring.front(&len);
    ASSERT_NE(r, nullptr);
    EXPECT_EQ(len, 2U);
    EXPECT_EQ(r[0], 15U);
}

TEST(RecordRing, PushRefusesWhenFullAndKeepsOrder) {
    RecordRing<3, 4> ring;
    const uint8_t a[1] = {1};
    const uint8_t b[1] = {2};
    const uint8_t c[1] = {3};
    const uint8_t d[1] = {4};
    EXPECT_TRUE(ring.push(a, 1));
    EXPECT_TRUE(ring.push(b, 1));
    EXPECT_TRUE(ring.push(c, 1));
    EXPECT_TRUE(ring.full());
    EXPECT_FALSE(ring.push(d, 1));
    uint32_t len = 0;
    for (uint8_t want = 1; want <= 3; ++want) {
        const uint8_t* r = ring.front(&len);
        ASSERT_NE(r, nullptr);
        EXPECT_EQ(r[0], want);
        ring.pop();
    }
    EXPECT_TRUE(ring.empty());
    EXPECT_EQ(ring.front(&len), nullptr);
    EXPECT_EQ(len, 0U);
}

TEST(RecordRing, RejectsOversizedAndEmpty) {
    RecordRing<2, 4> ring;
    const uint8_t big[5] = {};
    EXPECT_FALSE(ring.push(big, 5));
    EXPECT_FALSE(ring.push(big, 0));
    EXPECT_TRUE(ring.empty());
}

TEST(RecordRing, RejectsNullAndZeroLimitPreservingState) {
    RecordRing<3, 4> ring;
    EXPECT_FALSE(ring.push(nullptr, 1));
    EXPECT_EQ(ring.front(nullptr), nullptr);
    EXPECT_TRUE(ring.empty());

    const uint8_t rec1[2] = {0x11U, 0x22U};
    const uint8_t big[5] = {};
    ASSERT_TRUE(ring.push(rec1, 2));
    EXPECT_EQ(ring.size(), 1U);

    // Invalid push_keep_newest calls must fail without evicting existing records.
    EXPECT_FALSE(ring.push_keep_newest(rec1, 2, 0U));
    EXPECT_FALSE(ring.push_keep_newest(nullptr, 2, 1U));
    EXPECT_FALSE(ring.push_keep_newest(big, 5, 1U));
    EXPECT_EQ(ring.size(), 1U);

    const uint8_t* data = ring.front(nullptr);
    ASSERT_NE(data, nullptr);
    EXPECT_EQ(data[0], 0x11U);
    EXPECT_EQ(data[1], 0x22U);
}

namespace {
// 3 g at ±16 g (2048 LSB/g), 100 ms hold, 10 x 4444 us gap limit.
constexpr AccelTriggerConfig kTrig = {6144U, 100000U, 44440U};
constexpr uint32_t kDt = 4444U;
}  // namespace

TEST(AccelTrigger, SustainedAboveTriggersAfterHold) {
    AccelTrigger t(kTrig);
    uint32_t now = 1000U;
    bool fired = false;
    uint32_t firedAt = 0;
    for (int i = 0; i < 40 && !fired; ++i, now += kDt) {
        fired = t.update(0, 0, 8000, now);
        firedAt = now;
    }
    ASSERT_TRUE(fired);
    EXPECT_GT(firedAt - 1000U, kTrig.hold_us);
    EXPECT_LE(firedAt - 1000U, kTrig.hold_us + kDt);
    EXPECT_EQ(t.above_since_us(), 1000U);
}

TEST(AccelTrigger, ShortSpikeDoesNotTrigger) {
    AccelTrigger t(kTrig);
    uint32_t now = 0;
    for (int i = 0; i < 22; ++i, now += kDt) {  // 22 x 4.444 ms = 97.8 ms
        EXPECT_FALSE(t.update(20000, 0, 0, now));
    }
    EXPECT_FALSE(t.update(0, 0, 2048, now));  // back to 1 g resets the hold
    now += kDt;
    for (int i = 0; i < 22; ++i, now += kDt) {
        EXPECT_FALSE(t.update(20000, 0, 0, now));
    }
}

TEST(AccelTrigger, MagnitudeUsesAllAxesAndStrictThreshold) {
    AccelTrigger t(kTrig);
    // Exactly 3 g never counts; |(4000, 4000, 2000)| = 6000 < 6144 either.
    for (uint32_t now = 0; now < 300000U; now += kDt) {
        EXPECT_FALSE(t.update(6144, 0, 0, now));
    }
    t.reset();
    for (uint32_t now = 0; now < 300000U; now += kDt) {
        EXPECT_FALSE(t.update(4000, 4000, 2000, now));
    }
    t.reset();
    bool fired = false;
    for (uint32_t now = 0; now < 300000U && !fired; now += kDt) {
        fired = t.update(-4000, 4000, -2500, now);  // |a| ~ 6185 counts
    }
    EXPECT_TRUE(fired);
}

TEST(AccelTrigger, SampleGapRestartsHold) {
    AccelTrigger t(kTrig);
    uint32_t now = 0;
    for (int i = 0; i < 15; ++i, now += kDt) {
        EXPECT_FALSE(t.update(0, 0, 9000, now));
    }
    now += 60000U;  // dropout longer than max_gap_us
    for (int i = 0; i < 20; ++i, now += kDt) {
        EXPECT_FALSE(t.update(0, 0, 9000, now));
    }
}

TEST(AccelTrigger, TimerWrapSafe) {
    AccelTrigger t(kTrig);
    uint32_t now = 0xFFFFFFFFU - 50000U;
    bool fired = false;
    for (int i = 0; i < 40 && !fired; ++i, now += kDt) {
        fired = t.update(0, 0, 8000, now);
    }
    EXPECT_TRUE(fired);
}

TEST(LogCursor, AdvanceMatchesRescan) {
    auto img = erased_image(16);
    write_valid_page(img, 0, 3U, 0U);
    write_valid_page(img, 1, 3U, 1U);
    LogCursor c = region_scan(img.data(), 16);
    EXPECT_EQ(c.endPage, 2U);
    EXPECT_EQ(c.lastSession, 3U);
    // New session: write pages at the cached cursor and advance without scanning.
    for (uint32_t seq = 0; seq < 5U; ++seq) {
        write_valid_page(img, c.endPage, 4U, seq);
        c = cursor_after_page(c, 4U);
        const LogCursor fresh = region_scan(img.data(), 16);
        EXPECT_EQ(c.endPage, fresh.endPage);
        EXPECT_EQ(c.lastSession, fresh.lastSession);
    }
    EXPECT_EQ(c.endPage, 7U);
}

TEST(LogCursor, ScanAfterTornPageResumesAboveIt) {
    auto img = erased_image(8);
    write_valid_page(img, 0, 9U, 0U);
    img[1 * kPageBytes] = 0x00U;  // torn first bytes of page 1
    const LogCursor c = region_scan(img.data(), 8);
    EXPECT_EQ(c.endPage, 2U);
    EXPECT_EQ(c.lastSession, 9U);
}

TEST(BaroLimits, OperatingRange) {
    EXPECT_TRUE(baro_dps310_sample_plausible(101325.0F, 21.0F));
    EXPECT_TRUE(baro_dps310_sample_plausible(kBaroDps310MinPressurePa, kBaroDps310MinTempC));
    EXPECT_TRUE(baro_dps310_sample_plausible(kBaroDps310MaxPressurePa, kBaroDps310MaxTempC));
    EXPECT_FALSE(baro_dps310_sample_plausible(29999.0F, 21.0F));
    EXPECT_FALSE(baro_dps310_sample_plausible(120001.0F, 21.0F));
    EXPECT_FALSE(baro_dps310_sample_plausible(101325.0F, -40.5F));
    EXPECT_FALSE(baro_dps310_sample_plausible(101325.0F, 85.5F));
}

TEST(BaroLimits, BenchBogusSampleAndNanRejected) {
    // Seen right after 'c': pressure in range, temperature is not.
    EXPECT_FALSE(baro_dps310_sample_plausible(79275.0F, 109.5F));
    const float nan = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(baro_dps310_sample_plausible(nan, 21.0F));
    EXPECT_FALSE(baro_dps310_sample_plausible(101325.0F, nan));
}
