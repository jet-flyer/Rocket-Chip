// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Host tests for watchdog scratch recovery token (log_recovery_scratch.h)
// and NorFlashLogStore top-down non-blocking erase helpers.

#include <gtest/gtest.h>

#include <array>
#include <cstdint>

#include "logging/log_recovery_scratch.h"
#include "logging/log_store.h"
#include "logging/sensor_page_log.h"

using namespace rc::logging;
using namespace rc::log_store;

TEST(LogRecoveryScratchTest, PackUnpackRoundTripAndCorruptionRejection) {
    uint32_t s0 = 0U;
    uint32_t s1 = 0U;
    pack_recovery_scratch(42U, 12345U, &s0, &s1);

    const LogRecoveryToken ok = unpack_recovery_scratch(s0, s1);
    EXPECT_TRUE(ok.valid);
    EXPECT_EQ(ok.session_id, 42U);
    EXPECT_EQ(ok.next_page_seq, 12345U);

    // Flipping any bit in s0 or s1 invalidates the token.
    EXPECT_FALSE(unpack_recovery_scratch(s0 ^ 0x00010000U, s1).valid);
    EXPECT_FALSE(unpack_recovery_scratch(s0 ^ 0x00000001U, s1).valid);
    EXPECT_FALSE(unpack_recovery_scratch(s0, s1 ^ 0x00000004U).valid);
    EXPECT_FALSE(unpack_recovery_scratch(s0, s1 ^ 0x01000000U).valid);

    // Session ID 0 is rejected.
    pack_recovery_scratch(0U, 10U, &s0, &s1);
    EXPECT_FALSE(unpack_recovery_scratch(s0, s1).valid);

    // Clear produces invalid token.
    clear_recovery_scratch(&s0, &s1);
    EXPECT_EQ(s0, 0U);
    EXPECT_EQ(s1, 0U);
    EXPECT_FALSE(unpack_recovery_scratch(s0, s1).valid);
}

TEST(LogRecoveryScratchTest, TopDownSingleSectorErasePreservesLowerSessionsOnAbort) {
    MemoryFlashBackend<64U, 16U> flash;  // 4 sectors x 16 pages
    NorFlashLogStore<MemoryFlashBackend<64U, 16U>> store(flash);
    store.scan();
    EXPECT_EQ(store.used_sectors(), 0U);

    // Write 17 valid SPG1 v3 pages across 2 sessions (spanning sector 0 and sector 1).
    rc::spl::PageBuilder pb;
    for (uint32_t i = 0U; i < 17U; ++i) {
        const uint16_t sid = (i < 16U) ? 1U : 2U;
        pb.begin(sid, i);
        const uint8_t rec[8] = {0x08U, 0x15U, 0xC0U, 0x00U, 0x00U, 0x01U, 0xAAU, 0x55U};
        ASSERT_TRUE(pb.add(rec, sizeof(rec)));
        const uint8_t* page = pb.finalize();
        ASSERT_TRUE(store.append_page(page));
    }
    EXPECT_EQ(store.used_sectors(), 2U);

    // Erase top-down: sector 1 first, then simulate abort -> rescan.
    ASSERT_TRUE(store.erase_single_sector(1U));
    store.scan();
    // Session 1 in sector 0 survived intact!
    SessionSpan s1_span{};
    EXPECT_TRUE(store.find_session(1U, &s1_span));
    EXPECT_EQ(s1_span.page_count, 16U);
    SessionSpan s2_span{};
    EXPECT_FALSE(store.find_session(2U, &s2_span));

    // Finish erasing sector 0 -> mark_erased clears cleanly.
    ASSERT_TRUE(store.erase_single_sector(0U));
    store.mark_erased();
    EXPECT_EQ(store.used_sectors(), 0U);
    EXPECT_EQ(store.free_pages(), 64U);
}
