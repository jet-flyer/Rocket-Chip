// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
/**
 * @file test_sensor_page_log.cpp
 * @brief Host tests for the raw sensor page log format (logging/sensor_page_log.h)
 *
 * Tests:
 *   - Fresh page layout (magic, version, session, seq, erased padding)
 *   - Format 2 little-endian encoding of every record type
 *   - Trailer length/count and page CRC match rc::crc32
 *   - Page-full refusal without partial writes
 *   - Corruption detection (bit flip, magic, version, length)
 *   - Format 1 pages still classify as valid (same page frame)
 *   - Erased page classification
 */

#include <gtest/gtest.h>
#include <cstring>
#include "logging/sensor_page_log.h"
#include "logging/crc32.h"

using namespace rc::spl;

namespace {

PageBuilder make_page(uint16_t session, uint32_t seq) {
    PageBuilder b;
    b.begin(session, seq);
    return b;
}

float get_f32(const uint8_t* p) {
    uint32_t bits = get_u32(p);
    float v = 0.0F;
    memcpy(&v, &bits, sizeof(v));
    return v;
}

} // namespace

TEST(SensorPageLog, LayoutConstants) {
    EXPECT_EQ(kPageBytes, kHeaderBytes + kPayloadBytes + kTrailerBytes);
    EXPECT_EQ(kCrcOffset, kPageBytes - 4U);
    EXPECT_EQ(kPayloadBytes, 236U);
    EXPECT_EQ(kFormatVersion, 3U);
    EXPECT_GE(kMaxRecordBytes, kSessionRecordBytes);
    EXPECT_GE(kMaxRecordBytes, kImuRecordBytes);
    EXPECT_GE(kMaxRecordBytes, kTriggerRecordBytes);
}

TEST(SensorPageLog, FreshPageHeader) {
    PageBuilder b = make_page(0x1234U, 0xA1B2C3D4U);
    EXPECT_TRUE(b.empty());
    EXPECT_EQ(b.free_bytes(), kPayloadBytes);
    const uint8_t* p = b.finalize();
    EXPECT_EQ(get_u32(&p[0]), kPageMagic);
    EXPECT_EQ(p[4], kFormatVersion);
    EXPECT_EQ(page_session(p), 0x1234U);
    EXPECT_EQ(page_seq(p), 0xA1B2C3D4U);
    EXPECT_EQ(p[kHeaderBytes], 0xFFU);
    EXPECT_EQ(page_check(p), PageStatus::kValid);
}

TEST(SensorPageLog, ImuRecordLittleEndian) {
    uint8_t r[kMaxRecordBytes];
    ImuRaw s = {0x01020304U, 0xBEEFU, {-1, 2, -32768}, {32767, -2, 0x0102}, -1234};
    ASSERT_EQ(encode_imu(s, r), kImuRecordBytes);
    EXPECT_EQ(r[0], static_cast<uint8_t>(RecordType::kImu));
    EXPECT_EQ(get_u32(&r[1]), 0x01020304U);
    EXPECT_EQ(r[1], 0x04U);
    EXPECT_EQ(get_u16(&r[5]), 0xBEEFU);
    EXPECT_EQ(static_cast<int16_t>(get_u16(&r[7])), -1);
    EXPECT_EQ(static_cast<int16_t>(get_u16(&r[11])), -32768);
    EXPECT_EQ(static_cast<int16_t>(get_u16(&r[13])), 32767);
    EXPECT_EQ(r[17], 0x02U);
    EXPECT_EQ(r[18], 0x01U);
    EXPECT_EQ(static_cast<int16_t>(get_u16(&r[19])), -1234);

    PageBuilder b = make_page(1U, 0U);
    ASSERT_TRUE(b.add(r, kImuRecordBytes));
    const uint8_t* p = b.finalize();
    EXPECT_EQ(memcmp(&p[kHeaderBytes], r, kImuRecordBytes), 0);
    EXPECT_EQ(get_u16(&p[kHeaderBytes + kPayloadBytes]), kImuRecordBytes);
    EXPECT_EQ(get_u16(&p[kHeaderBytes + kPayloadBytes + 2U]), 1U);
}

TEST(SensorPageLog, SessionRecordCarriesConfigReadback) {
    uint8_t r[kMaxRecordBytes];
    SessionInfo s = {10U, kBootWatchdog, kSensorImu | kSensorBaro, 3U, 3U,
                     0x04U, 0x1FU, 0x00U, 0x04U, 0x1FU, 32U, 0x00010000U};
    ASSERT_EQ(encode_session(s, r), kSessionRecordBytes);
    EXPECT_EQ(r[0], static_cast<uint8_t>(RecordType::kSession));
    EXPECT_EQ(get_u32(&r[1]), 10U);
    EXPECT_EQ(r[5], kBootWatchdog);
    EXPECT_EQ(r[6], kSensorImu | kSensorBaro);
    EXPECT_EQ(r[9], 0x04U);
    EXPECT_EQ(r[10], 0x1FU);
    EXPECT_EQ(r[11], 0x00U);
    EXPECT_EQ(r[12], 0x04U);
    EXPECT_EQ(r[13], 0x1FU);
    EXPECT_EQ(get_u16(&r[14]), 32U);
    EXPECT_EQ(get_u32(&r[16]), 0x00010000U);
}

TEST(SensorPageLog, StatusRecordCountersAndFaults) {
    uint8_t r[kMaxRecordBytes];
    LogStatus s = {0x11223344U, 5U, 6U, 7U, 8U, 9U, 0x0102U,
                   kFaultImuRead | kFaultBaroReject, 0x0304U, 0x0506U};
    ASSERT_EQ(encode_status(s, r), kStatusRecordBytes);
    EXPECT_EQ(r[0], static_cast<uint8_t>(RecordType::kStatus));
    EXPECT_EQ(get_u32(&r[1]), 0x11223344U);
    EXPECT_EQ(get_u32(&r[5]), 5U);
    EXPECT_EQ(get_u32(&r[9]), 6U);
    EXPECT_EQ(get_u32(&r[13]), 7U);
    EXPECT_EQ(get_u32(&r[17]), 8U);
    EXPECT_EQ(get_u32(&r[21]), 9U);
    EXPECT_EQ(get_u16(&r[25]), 0x0102U);
    EXPECT_EQ(r[27], kFaultImuRead | kFaultBaroReject);
    EXPECT_EQ(get_u16(&r[28]), 0x0304U);
    EXPECT_EQ(get_u16(&r[30]), 0x0506U);
    EXPECT_EQ(kMaxRecordBytes, kStatusRecordBytes);
}

TEST(SensorPageLog, BaroTriggerMagRecords) {
    uint8_t r[kMaxRecordBytes];
    ASSERT_EQ(encode_baro({20U, 101325.5F, 21.25F}, r), kBaroRecordBytes);
    EXPECT_EQ(r[0], static_cast<uint8_t>(RecordType::kBaro));
    EXPECT_FLOAT_EQ(get_f32(&r[5]), 101325.5F);
    EXPECT_FLOAT_EQ(get_f32(&r[9]), 21.25F);

    ASSERT_EQ(encode_trigger({500U, kTriggerAccel, 387U, 400U}, r), kTriggerRecordBytes);
    EXPECT_EQ(r[0], static_cast<uint8_t>(RecordType::kTrigger));
    EXPECT_EQ(get_u32(&r[1]), 500U);
    EXPECT_EQ(r[5], kTriggerAccel);
    EXPECT_EQ(get_u16(&r[6]), 387U);
    EXPECT_EQ(get_u32(&r[8]), 400U);

    ASSERT_EQ(encode_mag({30U, {-100, 0, 4912}}, r), kMagRecordBytes);
    EXPECT_EQ(static_cast<int16_t>(get_u16(&r[9])), 4912);
}

TEST(SensorPageLog, CrcMatchesIeee) {
    PageBuilder b = make_page(2U, 9U);
    uint8_t r[kMaxRecordBytes];
    ASSERT_TRUE(b.add(r, encode_imu({1U, 0U, {1, 2, 3}, {4, 5, 6}, 7}, r)));
    const uint8_t* p = b.finalize();
    EXPECT_EQ(get_u32(&p[kCrcOffset]), rc::crc32(p, kCrcOffset));
}

TEST(SensorPageLog, PageFullRefusesWithoutPartialWrite) {
    PageBuilder b = make_page(1U, 0U);
    uint8_t r[kMaxRecordBytes];
    uint32_t added = 0;
    while (b.add(r, encode_imu({added, 0U, {0, 0, 0}, {0, 0, 0}, 0}, r))) {
        ++added;
    }
    EXPECT_EQ(added, kPayloadBytes / kImuRecordBytes);
    EXPECT_EQ(b.count(), added);
    EXPECT_EQ(b.free_bytes(), kPayloadBytes - added * kImuRecordBytes);
    EXPECT_FALSE(b.add(r, 0U));
    const uint8_t* p = b.finalize();
    EXPECT_EQ(get_u16(&p[kHeaderBytes + kPayloadBytes + 2U]), added);
    EXPECT_EQ(p[kHeaderBytes + added * kImuRecordBytes], 0xFFU);
    EXPECT_EQ(page_check(p), PageStatus::kValid);
}

TEST(SensorPageLog, CorruptionDetected) {
    PageBuilder b = make_page(1U, 0U);
    uint8_t r[kMaxRecordBytes];
    ASSERT_TRUE(b.add(r, encode_imu({1U, 0U, {1, 2, 3}, {4, 5, 6}, 7}, r)));
    uint8_t good[kPageBytes];
    memcpy(good, b.finalize(), kPageBytes);
    uint8_t bad[kPageBytes];

    for (uint32_t i = 0; i < kCrcOffset; ++i) {
        memcpy(bad, good, kPageBytes);
        bad[i] ^= 0x01U;
        EXPECT_NE(page_check(bad), PageStatus::kValid) << "byte " << i;
    }
    memcpy(bad, good, kPageBytes);
    bad[0] ^= 0x80U;
    EXPECT_EQ(page_check(bad), PageStatus::kBadMagic);
    memcpy(bad, good, kPageBytes);
    bad[4] = kFormatVersion + 1U;
    EXPECT_EQ(page_check(bad), PageStatus::kBadVersion);
    memcpy(bad, good, kPageBytes);
    bad[4] = 0U;
    EXPECT_EQ(page_check(bad), PageStatus::kBadVersion);
    memcpy(bad, good, kPageBytes);
    put_u16(&bad[kHeaderBytes + kPayloadBytes], kPayloadBytes + 1U);
    EXPECT_EQ(page_check(bad), PageStatus::kBadLength);
    memcpy(bad, good, kPageBytes);
    bad[kCrcOffset] ^= 0x01U;
    EXPECT_EQ(page_check(bad), PageStatus::kBadCrc);
}

TEST(SensorPageLog, FormatOneAndTwoPagesStillValid) {
    PageBuilder b = make_page(3U, 4U);
    uint8_t page[kPageBytes];
    memcpy(page, b.finalize(), kPageBytes);
    for (uint8_t ver = kFormatVersionMin; ver < kFormatVersion; ++ver) {
        page[4] = ver;
        put_u32(&page[kCrcOffset], rc::crc32(page, kCrcOffset));
        EXPECT_EQ(page_check(page), PageStatus::kValid);
        EXPECT_EQ(page_version(page), ver);
        EXPECT_EQ(page_session(page), 3U);
    }
}

TEST(SensorPageLog, FormatThreeFlagsPreserved) {
    PageBuilder b;
    b.begin(7U, 11U, kPageFlagRecovery);
    b.set_flags(kPageFlagOverflow);
    const uint8_t* p = b.finalize();
    EXPECT_EQ(page_check(p), PageStatus::kValid);
    EXPECT_EQ(page_version(p), kFormatVersion);
    EXPECT_EQ(page_flags(p), static_cast<uint8_t>(kPageFlagRecovery | kPageFlagOverflow));
}

TEST(SensorPageLog, ErasedPage) {
    uint8_t page[kPageBytes];
    memset(page, 0xFF, sizeof(page));
    EXPECT_TRUE(page_is_erased(page));
    EXPECT_EQ(page_check(page), PageStatus::kErased);
    page[100] = 0xFEU;
    EXPECT_FALSE(page_is_erased(page));
    EXPECT_EQ(page_check(page), PageStatus::kBadMagic);
}
