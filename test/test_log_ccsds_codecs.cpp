// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Host tests for SEDS-generated Format 3 CCSDS flight-log codecs,
// per-APID 14-bit sequence counters, ImuBatchAccumulator, and PagePacketIter.

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <cstring>

#include "logging/log_ccsds_codecs.h"
#include "logging/sensor_page_log.h"

using namespace rc::log_ccsds;

TEST(LogCcsdsCodecs, SequenceCountersIndependentAndWrapAt14Bits) {
    LogSeqCounters seq{};
    EXPECT_EQ(seq.next(kApidLogImuBatch), 0U);
    EXPECT_EQ(seq.next(kApidLogImuBatch), 1U);
    EXPECT_EQ(seq.next(kApidLogBaro), 0U);
    EXPECT_EQ(seq.next(kApidNav), 0U);
    EXPECT_EQ(seq.next(kApidDiag), 0U);

    // Advance kApidLogEvent to 16383 and verify wrap to 0.
    for (uint16_t i = 0U; i < 16383U; ++i) {
        ASSERT_EQ(seq.next(kApidLogEvent), i);
    }
    EXPECT_EQ(seq.next(kApidLogEvent), 16383U);
    EXPECT_EQ(seq.next(kApidLogEvent), 0U);
    // Unrelated APID unchanged.
    EXPECT_EQ(seq.peek(kApidLogBaro), 1U);
}

TEST(LogCcsdsCodecs, SessionRoundTripBigEndian) {
    LogSessionSdu in{};
    in.cuc_l2_coarse_s = 0x11223344U;
    in.cuc_l2_fine = 0x5566U;
    in.sess_fw_git_hash = 0xAABBCCDDU;
    in.sess_reset_reason = 0x01020304U;
    in.sess_cuc_l1_tai_epoch_s = 2175814960U;
    in.sess_board_id = 3U;
    in.sess_profile_id = 2U;
    in.sess_boot_flags = 0x07U;
    in.sess_sensors_mask = 0x1FU;
    in.sess_accel_fs_sel = 3U;
    in.sess_gyro_fs_sel = 3U;
    in.sess_gyro_smplrt_div = 4U;
    in.sess_gyro_config1 = 0x1FU;
    in.sess_accel_smplrt_div1 = 0U;
    in.sess_accel_smplrt_div2 = 4U;
    in.sess_accel_config = 0x1FU;
    in.sess_baro_hz = 32U;
    in.sess_fused_hz_x10 = 125U;
    in.sess_imu_odr_hz = 225U;
    in.sess_log_flags = 0x0003U;

    std::array<uint8_t, kLogSessionSduBytes> buf{};
    ASSERT_EQ(pack_log_session_sdu(buf.data(), buf.size(), in), kLogSessionSduBytes);
    // Verify big-endian wire order for first two fields.
    EXPECT_EQ(buf[0], 0x11U);
    EXPECT_EQ(buf[1], 0x22U);
    EXPECT_EQ(buf[2], 0x33U);
    EXPECT_EQ(buf[3], 0x44U);
    EXPECT_EQ(buf[4], 0x55U);
    EXPECT_EQ(buf[5], 0x66U);

    LogSessionSdu out{};
    ASSERT_TRUE(unpack_log_session_sdu(buf.data(), buf.size(), &out));
    EXPECT_EQ(out.cuc_l2_coarse_s, in.cuc_l2_coarse_s);
    EXPECT_EQ(out.cuc_l2_fine, in.cuc_l2_fine);
    EXPECT_EQ(out.sess_fw_git_hash, in.sess_fw_git_hash);
    EXPECT_EQ(out.sess_cuc_l1_tai_epoch_s, in.sess_cuc_l1_tai_epoch_s);
    EXPECT_EQ(out.sess_imu_odr_hz, in.sess_imu_odr_hz);
    EXPECT_EQ(out.sess_log_flags, in.sess_log_flags);

    // Reject short buffers / wrong lengths.
    EXPECT_EQ(pack_log_session_sdu(buf.data(), kLogSessionSduBytes - 1U, in), 0U);
    EXPECT_FALSE(unpack_log_session_sdu(buf.data(), kLogSessionSduBytes - 1U, &out));
}

TEST(LogCcsdsCodecs, ImuBatchAccumulatorAndMaxFit) {
    ImuBatchAccumulator acc;
    acc.reset(4444U);
    EXPECT_TRUE(acc.empty());
    EXPECT_FALSE(acc.full());

    for (uint16_t i = 0U; i < kLogImuBatchMaxSamples; ++i) {
        const ImuRawSample s{
            1U,
            static_cast<int16_t>(-1000 + static_cast<int16_t>(i * 10)),
            static_cast<int16_t>(2000 - static_cast<int16_t>(i * 5)),
            static_cast<int16_t>(2048 + static_cast<int16_t>(i)),
            static_cast<int16_t>(-50 + static_cast<int16_t>(i)),
            static_cast<int16_t>(60 - static_cast<int16_t>(i)),
            static_cast<int16_t>(70 + static_cast<int16_t>(i)),
        };
        const bool is_full = acc.push(5000000ULL + (static_cast<uint64_t>(i) * 4444ULL),
                                      static_cast<uint16_t>(100U + i), s,
                                      (i == 7U) ? 0x04U : 0U);
        EXPECT_EQ(is_full, (i == (kLogImuBatchMaxSamples - 1U)));
    }
    EXPECT_TRUE(acc.full());
    EXPECT_EQ(acc.count(), kLogImuBatchMaxSamples);

    LogImuBatchSdu batch{};
    ASSERT_TRUE(acc.take(&batch));
    EXPECT_TRUE(acc.empty());
    EXPECT_EQ(batch.cuc_l2_coarse_s, 5U);
    EXPECT_EQ(batch.cuc_l2_fine, 0U);
    EXPECT_EQ(batch.imu_first_sample_seq, 100U);
    EXPECT_EQ(batch.imu_period_us, 4444U);
    EXPECT_EQ(batch.imu_sample_count, kLogImuBatchMaxSamples);
    EXPECT_EQ(batch.imu_quality, 0x04U);

    // Pack as full 14-sample Space Packet and confirm it fits inside 236 B SPG1 page!
    LogSeqCounters seq{};
    std::array<uint8_t, kMaxLogPacketBytes> pkt{};
    const size_t pkt_len = encode_log_imu_batch_packet(pkt.data(), pkt.size(), seq, batch);
    EXPECT_EQ(pkt_len, 6U + kLogImuBatchMaxSduBytes);
    EXPECT_EQ(pkt_len, 200U);
    EXPECT_LE(pkt_len, rc::spl::kPayloadBytes);

    // Reject count == 0 and count > 14.
    LogImuBatchSdu bad = batch;
    bad.imu_sample_count = 0U;
    EXPECT_EQ(pack_log_imu_batch_sdu(pkt.data(), pkt.size(), bad), 0U);
    bad.imu_sample_count = static_cast<uint8_t>(kLogImuBatchMaxSamples + 1U);
    EXPECT_EQ(pack_log_imu_batch_sdu(pkt.data(), pkt.size(), bad), 0U);
}

TEST(LogCcsdsCodecs, AllFixedLogPacketsRoundTripInFormat3Page) {
    LogSeqCounters seq{};
    rc::spl::PageBuilder pb;
    pb.begin(42U, 7U, rc::spl::kPageFlagRecovery);
    std::array<uint8_t, kMaxLogPacketBytes> pkt{};

    // 1) Baro
    LogBaroSdu baro{12U, 32768U, 100250.5F, 19.75F};
    size_t n = encode_log_baro_packet(pkt.data(), pkt.size(), seq, baro);
    ASSERT_EQ(n, 20U);
    ASSERT_TRUE(pb.add(pkt.data(), static_cast<uint32_t>(n)));

    // 2) Mag
    LogMagSdu mag{12U, 40000U, -100, 200, -300};
    n = encode_log_mag_packet(pkt.data(), pkt.size(), seq, mag);
    ASSERT_EQ(n, 18U);
    ASSERT_TRUE(pb.add(pkt.data(), static_cast<uint32_t>(n)));

    // 3) Event
    LogEventSdu ev{12U, 45000U, LogEventId::kPyroFiredDrogue, 1U, 2U, 3U, 4U};
    n = encode_log_event_packet(pkt.data(), pkt.size(), seq, ev);
    ASSERT_EQ(n, 17U);
    ASSERT_TRUE(pb.add(pkt.data(), static_cast<uint32_t>(n)));

    // 4) Status
    LogStatusSdu st{};
    st.cuc_l2_coarse_s = 13U;
    st.status_flash_prog_max_us = 1500U;
    st.status_core0_wcet_max_us = 3900U;
    st.status_logger_state = 2U;
    n = encode_log_status_packet(pkt.data(), pkt.size(), seq, st);
    ASSERT_EQ(n, 50U);
    ASSERT_TRUE(pb.add(pkt.data(), static_cast<uint32_t>(n)));

    // 5) Nav (0x001)
    rc::TelemetryState nav{};
    nav.met_ms = 13500U;
    nav.q_w = 32767;
    nav.baro_alt_mm = 123456;
    n = encode_nav_log_packet(pkt.data(), pkt.size(), seq, nav);
    ASSERT_EQ(n, 57U);
    ASSERT_TRUE(pb.add(pkt.data(), static_cast<uint32_t>(n)));

    // 6) Diag (0x002)
    rc::DiagTmFields diag{};
    diag.met_ms = 13600U;
    diag.last_rssi_dbm = -64;
    n = encode_diag_log_packet(pkt.data(), pkt.size(), seq, diag);
    ASSERT_EQ(n, 43U);
    ASSERT_TRUE(pb.add(pkt.data(), static_cast<uint32_t>(n)));

    const uint8_t* page = pb.finalize();
    ASSERT_EQ(rc::spl::page_check(page), rc::spl::PageStatus::kValid);
    ASSERT_EQ(rc::spl::page_version(page), 3U);
    ASSERT_EQ(rc::spl::page_flags(page), rc::spl::kPageFlagRecovery);
    ASSERT_EQ(rc::spl::page_record_count(page), 6U);

    PagePacketIter it(page);
    ASSERT_TRUE(it.valid_page());
    PagePacketIter::DecodedPacket dec{};

    ASSERT_TRUE(it.next(&dec));
    EXPECT_EQ(static_cast<uint16_t>(dec.header.apid), kApidLogBaro);
    LogBaroSdu baro_out{};
    ASSERT_TRUE(unpack_log_baro_sdu(dec.sdu, dec.sdu_len, &baro_out));
    EXPECT_FLOAT_EQ(baro_out.baro_pressure_pa, 100250.5F);
    EXPECT_FLOAT_EQ(baro_out.baro_temp_c, 19.75F);

    ASSERT_TRUE(it.next(&dec));
    EXPECT_EQ(static_cast<uint16_t>(dec.header.apid), kApidLogMag);
    LogMagSdu mag_out{};
    ASSERT_TRUE(unpack_log_mag_sdu(dec.sdu, dec.sdu_len, &mag_out));
    EXPECT_EQ(mag_out.mag_raw_x, -100);
    EXPECT_EQ(mag_out.mag_raw_y, 200);
    EXPECT_EQ(mag_out.mag_raw_z, -300);

    ASSERT_TRUE(it.next(&dec));
    EXPECT_EQ(static_cast<uint16_t>(dec.header.apid), kApidLogEvent);
    LogEventSdu ev_out{};
    ASSERT_TRUE(unpack_log_event_sdu(dec.sdu, dec.sdu_len, &ev_out));
    EXPECT_EQ(ev_out.event_id, LogEventId::kPyroFiredDrogue);
    EXPECT_EQ(ev_out.event_d3, 4U);

    ASSERT_TRUE(it.next(&dec));
    EXPECT_EQ(static_cast<uint16_t>(dec.header.apid), kApidLogStatus);
    LogStatusSdu st_out{};
    ASSERT_TRUE(unpack_log_status_sdu(dec.sdu, dec.sdu_len, &st_out));
    EXPECT_EQ(st_out.status_flash_prog_max_us, 1500U);
    EXPECT_EQ(st_out.status_core0_wcet_max_us, 3900U);

    ASSERT_TRUE(it.next(&dec));
    EXPECT_EQ(static_cast<uint16_t>(dec.header.apid), kApidNav);
    rc::TelemetryState nav_out{};
    ASSERT_TRUE(rc::unpack_nav_sdu_user(dec.sdu, static_cast<uint8_t>(dec.sdu_len), &nav_out));
    EXPECT_EQ(nav_out.baro_alt_mm, 123456);

    ASSERT_TRUE(it.next(&dec));
    EXPECT_EQ(static_cast<uint16_t>(dec.header.apid), kApidDiag);
    rc::DiagTmFields diag_out{};
    ASSERT_TRUE(rc::unpack_diag_sdu_user(dec.sdu, static_cast<uint8_t>(dec.sdu_len), &diag_out));
    EXPECT_EQ(diag_out.last_rssi_dbm, -64);

    EXPECT_FALSE(it.next(&dec));
    EXPECT_FALSE(it.has_error());
    EXPECT_EQ(it.visited_count(), 6U);
}

TEST(LogCcsdsCodecs, PagePacketIterRejectsFormat2AndCorruptLength) {
    rc::spl::PageBuilder pb;
    pb.begin(1U, 0U, 0U, 2U);
    uint8_t rec[rc::spl::kMaxRecordBytes]{};
    ASSERT_TRUE(pb.add(rec, rc::spl::encode_mag({10U, {1, 2, 3}}, rec)));
    const uint8_t* p2 = pb.finalize();
    PagePacketIter it2(p2);
    EXPECT_FALSE(it2.valid_page());

    // Format 3 page with bogus Space Packet length exceeding payload.
    rc::spl::PageBuilder pb3;
    pb3.begin(1U, 0U, 0U, 3U);
    const std::array<uint8_t, 8> bad_pkt{0x08U, 0x12U, 0xC0U, 0x00U, 0x00U, 0xFFU, 0x00U, 0x00U};
    ASSERT_TRUE(pb3.add(bad_pkt.data(), static_cast<uint32_t>(bad_pkt.size())));
    PagePacketIter it3(pb3.finalize());
    ASSERT_TRUE(it3.valid_page());
    PagePacketIter::DecodedPacket dec{};
    EXPECT_FALSE(it3.next(&dec));
    EXPECT_TRUE(it3.has_error());
}
