// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Counters for false receiver evidence right after our own transmit
// (W2b (d)). Pure header, no SPI.

#include <gtest/gtest.h>

#include <string.h>

#include "active_objects/radio_post_tx_lock.h"

TEST(RadioPostTxLock, PollWithoutTxDoneCountsNothing) {
    PostTxLockStats st{};
    EXPECT_FALSE(post_tx_lock_note_poll(st, true, true, true, 1000U));
    EXPECT_EQ(st.polls, 0U);
    EXPECT_EQ(st.false_n, 0U);
}

TEST(RadioPostTxLock, QuietPollCountsAsCheckedNotFalse) {
    PostTxLockStats st{};
    post_tx_lock_note_tx_done(st, 1000U);
    EXPECT_FALSE(post_tx_lock_note_poll(st, false, false, false, 1010U));
    EXPECT_EQ(st.polls, 1U);
    EXPECT_EQ(st.false_n, 0U);
    EXPECT_EQ(st.last_dt, 10U);
    EXPECT_FALSE(st.pending);
}

TEST(RadioPostTxLock, EachFlagCountsAndAnyFlagIsFalseAndPrints) {
    PostTxLockStats st{};
    post_tx_lock_note_tx_done(st, 0U);
    EXPECT_TRUE(post_tx_lock_note_poll(st, true, false, false, 5U));
    post_tx_lock_note_tx_done(st, 100U);
    EXPECT_TRUE(post_tx_lock_note_poll(st, false, true, false, 105U));
    post_tx_lock_note_tx_done(st, 200U);
    EXPECT_TRUE(post_tx_lock_note_poll(st, false, false, true, 205U));
    post_tx_lock_note_tx_done(st, 300U);
    EXPECT_TRUE(post_tx_lock_note_poll(st, true, true, true, 300U));
    EXPECT_EQ(st.polls, 4U);
    EXPECT_EQ(st.false_n, 4U);
    EXPECT_EQ(st.carrier, 2U);
    EXPECT_EQ(st.lock, 2U);
    EXPECT_EQ(st.hdr, 2U);
}

TEST(RadioPostTxLock, OnlyTheFirstPollAfterTxDoneIsChecked) {
    PostTxLockStats st{};
    post_tx_lock_note_tx_done(st, 0U);
    EXPECT_FALSE(post_tx_lock_note_poll(st, false, false, false, 10U));
    // A second poll with evidence is a received frame, not a post-TX check.
    EXPECT_FALSE(post_tx_lock_note_poll(st, true, true, true, 20U));
    EXPECT_EQ(st.polls, 1U);
    EXPECT_EQ(st.false_n, 0U);
}

TEST(RadioPostTxLock, FirstPollOutsideTheWindowIsLateAndNotChecked) {
    PostTxLockStats st{};
    post_tx_lock_note_tx_done(st, 0U);
    EXPECT_FALSE(post_tx_lock_note_poll(st, true, true, true, kPostTxWindowMs + 1U));
    EXPECT_EQ(st.polls, 0U);
    EXPECT_EQ(st.false_n, 0U);
    EXPECT_EQ(st.late, 1U);
    // The window edge itself is inside.
    post_tx_lock_note_tx_done(st, 1000U);
    EXPECT_TRUE(post_tx_lock_note_poll(st, true, false, false, 1000U + kPostTxWindowMs));
    EXPECT_EQ(st.polls, 1U);
    EXPECT_EQ(st.false_n, 1U);
}

TEST(RadioPostTxLock, TimeWrapKeepsTheWindow) {
    PostTxLockStats st{};
    post_tx_lock_note_tx_done(st, 0xFFFFFFF0U);
    EXPECT_TRUE(post_tx_lock_note_poll(st, true, false, false, 0x00000005U));
    EXPECT_EQ(st.polls, 1U);
    EXPECT_EQ(st.last_dt, 21U);
}

TEST(RadioPostTxLock, QuietPollsPrintOnlyEveryNth) {
    PostTxLockStats st{};
    uint32_t prints = 0;
    for (uint32_t i = 0; i < kPostTxPrintEvery * 3U; ++i) {
        post_tx_lock_note_tx_done(st, i * 100U);
        if (post_tx_lock_note_poll(st, false, false, false, i * 100U + 10U)) {
            ++prints;
            EXPECT_EQ(st.polls % kPostTxPrintEvery, 0U);
        }
    }
    EXPECT_EQ(prints, 3U);
    EXPECT_EQ(st.polls, kPostTxPrintEvery * 3U);
}

// The format is a contract with POST_TX_RE in scripts/radio_link_bench.py.
TEST(RadioPostTxLock, FormatMatchesTheBenchScriptLine) {
    PostTxLockStats st{};
    st.polls = 32U;
    st.false_n = 3U;
    st.carrier = 2U;
    st.lock = 1U;
    st.hdr = 3U;
    st.last_dt = 10U;
    char line[160];
    const int n = post_tx_lock_format(line, sizeof(line), st);
    ASSERT_GT(n, 0);
    EXPECT_STREQ(line,
                 "RADIO: post-TX lock polls=32 false=3 carrier=2 lock=1 hdr=3 "
                 "last_dt=10\n");
}

TEST(RadioPostTxLock, FormatOfTheLargestCountsFitsTheAoBuffer) {
    PostTxLockStats st{};
    st.polls = st.false_n = st.carrier = st.lock = st.hdr = st.last_dt = UINT32_MAX;
    char line[160];
    const int n = post_tx_lock_format(line, sizeof(line), st);
    ASSERT_GT(n, 0);
    EXPECT_LT(static_cast<size_t>(n), sizeof(line));
    EXPECT_EQ(strlen(line), static_cast<size_t>(n));
}
