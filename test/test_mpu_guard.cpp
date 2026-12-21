// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Host unit tests for PMSAv8 MPU XN region calculation.

#include <gtest/gtest.h>

#include <cstdint>

#include "safety/fault_protection.h"

namespace {

TEST(MpuGuardTest, FlashDataRegionIsReadOnlyXnNormal) {
    constexpr uintptr_t kXipBase = 0x10000000U;
    constexpr uintptr_t kFlashReserve = 512U * 1024U;
    constexpr uintptr_t kFlashSize = 8U * 1024U * 1024U;

    const MpuRegionRegs r = mpu_compute_xn_region(
        kXipBase + kFlashReserve, kXipBase + kFlashSize - 1U, true, 1U);
    ASSERT_TRUE(r.valid);
    EXPECT_EQ(r.rbar & 0x1FU, (2U << 1U) | 1U);  // SH=0, AP=RO-Priv, XN=1
    EXPECT_EQ(r.rbar & ~0x1FU, 0x10080000U);
    EXPECT_EQ(r.rlar & 0x1FU, (1U << 1U) | 1U);  // AttrIdx=1, EN=1
    EXPECT_EQ(r.rlar & ~0x1FU, 0x107FFFE0U);
}

TEST(MpuGuardTest, SramHeapRegionRoundsInwardAboveBssAndStaysRwXn) {
    // Unaligned start (__bss_end__) rounds UP so .bss (boot2_copyout) stays executable.
    const MpuRegionRegs r =
        mpu_compute_xn_region(0x2005F94CU, 0x2007FFFFU, false, 1U);
    ASSERT_TRUE(r.valid);
    EXPECT_EQ(r.rbar & ~0x1FU, 0x2005F960U);
    EXPECT_EQ(r.rbar & 0x1FU, (0U << 1U) | 1U);  // AP=RW-Priv, XN=1
    EXPECT_EQ(r.rlar & ~0x1FU, 0x2007FFE0U);
    EXPECT_EQ(r.rlar & 0x1FU, (1U << 1U) | 1U);
    // Does not overlap SCRATCH_X / SCRATCH_Y (0x20080000+).
    EXPECT_LT((r.rlar & ~0x1FU) + 31U, 0x20080000U);
}

TEST(MpuGuardTest, RejectsEmptyOrInvertedRanges) {
    EXPECT_FALSE(mpu_compute_xn_region(0x20001000U, 0x20000FFFU, false, 1U).valid);
    // Range smaller than one aligned 32-byte block after inward rounding.
    EXPECT_FALSE(mpu_compute_xn_region(0x20001004U, 0x2000101FU, false, 1U).valid);
}

TEST(MpuGuardTest, SingleAlignedBlockIsValid) {
    const MpuRegionRegs r =
        mpu_compute_xn_region(0x20002000U, 0x2000201FU, true, 0U);
    ASSERT_TRUE(r.valid);
    EXPECT_EQ(r.rbar & ~0x1FU, 0x20002000U);
    EXPECT_EQ(r.rlar & ~0x1FU, 0x20002000U);
    EXPECT_EQ(r.rlar & 0x1FU, 1U);  // AttrIdx=0, EN=1
}

}  // namespace
