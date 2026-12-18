// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Host unit tests for explicit big-endian rc_sdu_codecs (Item 4 Step 4.4a):
//   - CCSDS 301.0-B-4 §3.2 CUC Level 2 (4,2) monotonic/MET & Level 1 (4,0) TAI
//   - Nav TM (0x001, 51 B BE), Cmd TC (0x003, 24 B BE), typed CmdAck TM (0x006, 6/12/14 B BE)

#include <gtest/gtest.h>

#include <array>
#include <cstdint>

#include "starcom_adapt/rc_sdu_codecs.h"
#include "starcom_adapt/sc_air.h"

namespace {

TEST(RcSduCodecs, AirDialectIsStarcom) {
    EXPECT_STREQ(rc::kAirDialect, "starcom");
}

TEST(RcSduCodecs, CucLevel2ExactMillisecondRoundTrip) {
    // Exhaustively verify all 0..999 sub-second ms round-trip with 0 ms error.
    for (uint32_t ms = 0U; ms < 1000U; ++ms) {
        const uint32_t total = 12345000U + ms;
        const rc::CucLevel2Time c = rc::cuc_l2_from_ms(total);
        EXPECT_EQ(c.coarse_s, 12345U);
        EXPECT_EQ(rc::cuc_l2_to_ms(c), total) << "ms=" << ms;
    }
    const rc::CucLevel2Time half = rc::cuc_l2_from_ms(500U);
    EXPECT_EQ(half.coarse_s, 0U);
    EXPECT_EQ(half.fine_subsec, 0x8000U);
}

TEST(RcSduCodecs, CucLevel1TaiEpochConstantsAndRoundTrip) {
    // 1980-01-06T00:00:00 GPS = 1980-01-06T00:00:19 TAI = 694,656,019 s from 1958-01-01 TAI.
    // Note: in 1980 TAI-UTC was 19 s; with current kTaiMinusUtcS=37, test Unix+37 consistency
    // plus the exact constant kTaiGpsEpochOffsetS == 694,656,019 s.
    EXPECT_EQ(rc::kTaiGpsEpochOffsetS, 694656019U);
    EXPECT_EQ(rc::kCucL2PField, 0x2EU);
    EXPECT_EQ(rc::kCucL1PField, 0x1CU);

    // 2026-12-13T01:02:03 UTC round-trip
    const rc::CivilUtcFields in{2026U, 12U, 13U, 1U, 2U, 3U};
    const rc::CucLevel1Tai l1 = rc::cuc_l1_from_utc(in);
    ASSERT_TRUE(l1.correlated);
    // 2026-12-13T01:02:03 UTC -> Unix 1797123723 + 378691200 + 37 = 2175814960
    EXPECT_EQ(l1.tai_seconds, 2175814960U);

    rc::CivilUtcFields back{};
    ASSERT_TRUE(rc::cuc_l1_to_utc(l1.tai_seconds, &back));
    EXPECT_EQ(back.year, 2026U);
    EXPECT_EQ(back.month, 12U);
    EXPECT_EQ(back.day, 13U);
    EXPECT_EQ(back.hour, 1U);
    EXPECT_EQ(back.minute, 2U);
    EXPECT_EQ(back.second, 3U);

    // Leap day 2024-02-29T23:59:59 UTC
    const rc::CivilUtcFields leap{2024U, 2U, 29U, 23U, 59U, 59U};
    const rc::CucLevel1Tai l1_leap = rc::cuc_l1_from_utc(leap);
    ASSERT_TRUE(l1_leap.correlated);
    ASSERT_TRUE(rc::cuc_l1_to_utc(l1_leap.tai_seconds, &back));
    EXPECT_EQ(back.year, 2024U);
    EXPECT_EQ(back.month, 2U);
    EXPECT_EQ(back.day, 29U);
    EXPECT_EQ(back.hour, 23U);
    EXPECT_EQ(back.minute, 59U);
    EXPECT_EQ(back.second, 59U);

    // Invalid date -> correlated = false, tai_seconds = 0
    const rc::CivilUtcFields bad{2026U, 0U, 13U, 1U, 2U, 3U};
    const rc::CucLevel1Tai l1_bad = rc::cuc_l1_from_utc(bad);
    EXPECT_FALSE(l1_bad.correlated);
    EXPECT_EQ(l1_bad.tai_seconds, 0U);
}

TEST(RcSduCodecs, NavSduBigEndianPinnedBytesAndRoundTrip) {
    rc::TelemetryState in{};
    in.q_w = 0x7FFF;
    in.q_x = -0x1234;
    in.q_y = 0x0055;
    in.q_z = -1;
    in.lat_1e7 = 474000000;     // 0x1C40AA80
    in.lon_1e7 = -1222000000;   // 0xB729C280
    in.alt_mm = 100000;         // 0x000186A0
    in.vel_n_cms = 100;
    in.vel_e_cms = -250;
    in.vel_d_cms = 12;
    in.baro_alt_mm = 50000;
    in.baro_vvel_cms = -33;
    in.gps_speed_cms = 1234;
    in.gps_fix_sats = 0x3C;
    in.flight_state = 2;
    in.health = 0xAB;
    in.temperature_c = -10;
    in.battery_mv = 3700;       // 0x0E74
    in.met_ms = 12500U;         // 12 s + 0.5 s -> coarse=0x0000000C, fine=0x8000
    in.flags = static_cast<uint8_t>(rc::kFlagsZuptActive | rc::kFlagsMetMission |
                                    rc::kFlagsUtcValid);
    in.utc_year = 26;
    in.utc_month = 12;
    in.utc_day = 13;
    in.utc_hour = 1;
    in.utc_minute = 2;
    in.utc_second = 3;

    uint8_t buf[rc::kNavSduUserBytes] = {};
    ASSERT_EQ(rc::pack_nav_sdu_user(buf, sizeof(buf), in), rc::kNavSduUserBytes);

    // Verify big-endian CUC L2 secondary header at [0..5]
    EXPECT_EQ(buf[0], 0x00U);
    EXPECT_EQ(buf[1], 0x00U);
    EXPECT_EQ(buf[2], 0x00U);
    EXPECT_EQ(buf[3], 0x0CU);
    EXPECT_EQ(buf[4], 0x80U);
    EXPECT_EQ(buf[5], 0x00U);

    // Verify big-endian q_w (0x7FFF) at [6..7] and lat_1e7 (0x1C40AA80) at [14..17]
    EXPECT_EQ(buf[6], 0x7FU);
    EXPECT_EQ(buf[7], 0xFFU);
    EXPECT_EQ(buf[14], 0x1CU);
    EXPECT_EQ(buf[15], 0x40U);
    EXPECT_EQ(buf[16], 0xAAU);
    EXPECT_EQ(buf[17], 0x80U);

    // Verify big-endian battery_mv (0x0E74) at [44..45]
    EXPECT_EQ(buf[44], 0x0EU);
    EXPECT_EQ(buf[45], 0x74U);

    // Verify flags [46] and big-endian CUC L1 TAI (2175814960 = 0x81B04D30) at [47..50]
    EXPECT_EQ(buf[46], in.flags);
    EXPECT_EQ(buf[47], 0x81U);
    EXPECT_EQ(buf[48], 0xB0U);
    EXPECT_EQ(buf[49], 0x4DU);
    EXPECT_EQ(buf[50], 0x30U);

    rc::TelemetryState out{};
    ASSERT_TRUE(rc::unpack_nav_sdu_user(buf, sizeof(buf), &out));
    EXPECT_EQ(out.q_w, in.q_w);
    EXPECT_EQ(out.q_x, in.q_x);
    EXPECT_EQ(out.q_y, in.q_y);
    EXPECT_EQ(out.q_z, in.q_z);
    EXPECT_EQ(out.lat_1e7, in.lat_1e7);
    EXPECT_EQ(out.lon_1e7, in.lon_1e7);
    EXPECT_EQ(out.alt_mm, in.alt_mm);
    EXPECT_EQ(out.vel_n_cms, in.vel_n_cms);
    EXPECT_EQ(out.vel_e_cms, in.vel_e_cms);
    EXPECT_EQ(out.vel_d_cms, in.vel_d_cms);
    EXPECT_EQ(out.baro_alt_mm, in.baro_alt_mm);
    EXPECT_EQ(out.baro_vvel_cms, in.baro_vvel_cms);
    EXPECT_EQ(out.gps_speed_cms, in.gps_speed_cms);
    EXPECT_EQ(out.gps_fix_sats, in.gps_fix_sats);
    EXPECT_EQ(out.flight_state, in.flight_state);
    EXPECT_EQ(out.health, in.health);
    EXPECT_EQ(out.temperature_c, in.temperature_c);
    EXPECT_EQ(out.battery_mv, in.battery_mv);
    EXPECT_EQ(out.met_ms, in.met_ms);
    EXPECT_EQ(out.flags, in.flags);
    EXPECT_EQ(out.utc_year, in.utc_year);
    EXPECT_EQ(out.utc_month, in.utc_month);
    EXPECT_EQ(out.utc_day, in.utc_day);
    EXPECT_EQ(out.utc_hour, in.utc_hour);
    EXPECT_EQ(out.utc_minute, in.utc_minute);
    EXPECT_EQ(out.utc_second, in.utc_second);
}

TEST(RcSduCodecs, NavSduUncorrelatedClearsFlagAndTai) {
    rc::TelemetryState in{};
    in.met_ms = 5001U;
    // Time valid flag set but month=0 (no calendar date) -> must NOT claim TAI correlation
    in.flags = static_cast<uint8_t>(rc::kFlagsZuptActive | rc::kFlagsUtcValid);
    in.utc_month = 0;

    uint8_t buf[rc::kNavSduUserBytes] = {};
    ASSERT_EQ(rc::pack_nav_sdu_user(buf, sizeof(buf), in), rc::kNavSduUserBytes);
    EXPECT_EQ(buf[46] & rc::kFlagsUtcValid, 0U);
    EXPECT_EQ(buf[47], 0U);
    EXPECT_EQ(buf[48], 0U);
    EXPECT_EQ(buf[49], 0U);
    EXPECT_EQ(buf[50], 0U);

    rc::TelemetryState out{};
    ASSERT_TRUE(rc::unpack_nav_sdu_user(buf, sizeof(buf), &out));
    EXPECT_EQ(out.met_ms, 5001U);
    EXPECT_EQ(out.flags, rc::kFlagsZuptActive);
    EXPECT_EQ(out.utc_month, 0U);
}

TEST(RcSduCodecs, CmdSduBigEndianPinnedBytesAndRoundTrip) {
    // cmd_id 400 (0x0190 BE), seq 7, p = {1.0, 2.0, 3.0, -4.5, 1e6} IEEE-754 BE.
    constexpr uint8_t kPinned[rc::kCmdSduUserBytes] = {
        0x01, 0x90, 0x07, 0x00,
        0x3F, 0x80, 0x00, 0x00,
        0x40, 0x00, 0x00, 0x00,
        0x40, 0x40, 0x00, 0x00,
        0xC0, 0x90, 0x00, 0x00,
        0x49, 0x74, 0x24, 0x00,
    };
    uint8_t buf[rc::kCmdSduUserBytes] = {};
    const rc::CmdSduFields fields{400U, 7U, {1.0F, 2.0F, 3.0F, -4.5F, 1.0e6F}};
    ASSERT_EQ(rc::pack_cmd_sdu_user(buf, sizeof(buf), fields),
              rc::kCmdSduUserBytes);
    for (uint8_t i = 0; i < rc::kCmdSduUserBytes; ++i) {
        EXPECT_EQ(buf[i], kPinned[i]) << "index " << static_cast<unsigned>(i);
    }

    rc::CmdSduFields out{};
    ASSERT_TRUE(rc::unpack_cmd_sdu_user(buf, sizeof(buf), out));
    EXPECT_EQ(out.cmd_id, 400U);
    EXPECT_EQ(out.seq, 7U);
    EXPECT_FLOAT_EQ(out.p[0], 1.0F);
    EXPECT_FLOAT_EQ(out.p[3], -4.5F);
    EXPECT_FLOAT_EQ(out.p[4], 1.0e6F);
}

TEST(RcSduCodecs, TypedAckSduNoneRadioConfigAndTMinus) {
    uint8_t buf[rc::kAckSduMaxUserBytes] = {};

    // 1) kNone (6 B): ARM/DISARM/ABORT/SET
    rc::ccsds::CommandAckPayload ack_none{};
    ack_none.cmd_seq = 3U;
    ack_none.cmd_id = 400U;  // 0x0190 BE
    ack_none.result = static_cast<uint8_t>(rc::ccsds::CmdAckResult::kDenied);
    ack_none.reserved = 2U;
    ack_none.payload_kind = rc::ccsds::AckPayloadKind::kNone;
    ASSERT_EQ(rc::pack_ack_sdu_user(buf, sizeof(buf), ack_none),
              rc::kAckSduNoneBytes);
    EXPECT_EQ(buf[0], 0x03U);
    EXPECT_EQ(buf[1], 0x01U);
    EXPECT_EQ(buf[2], 0x90U);
    EXPECT_EQ(buf[3], 0x01U);
    EXPECT_EQ(buf[4], 0x02U);
    EXPECT_EQ(buf[5], 0x00U);

    rc::ccsds::CommandAckPayload out{};
    ASSERT_TRUE(rc::unpack_ack_sdu_user(buf, rc::kAckSduNoneBytes, &out));
    EXPECT_EQ(out.cmd_seq, 3U);
    EXPECT_EQ(out.cmd_id, 400U);
    EXPECT_EQ(out.result, 1U);
    EXPECT_EQ(out.reserved, 2U);
    EXPECT_EQ(out.payload_kind, rc::ccsds::AckPayloadKind::kNone);

    // 2) kRadioConfig (12 B): QUERY_RADIO_CONFIG
    rc::ccsds::CommandAckPayload ack_cfg{};
    ack_cfg.cmd_seq = 9U;
    ack_cfg.cmd_id = 31012U;
    ack_cfg.result = static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted);
    ack_cfg.payload_kind = rc::ccsds::AckPayloadKind::kRadioConfig;
    ack_cfg.radio_cfg = {250U, 10U, 7U, 5U, 2U};
    ASSERT_EQ(rc::pack_ack_sdu_user(buf, sizeof(buf), ack_cfg),
              rc::kAckSduRadioConfigBytes);
    EXPECT_EQ(buf[5], 0x01U);
    EXPECT_EQ(buf[6], 0x00U);
    EXPECT_EQ(buf[7], 0xFAU);  // 250 BE
    EXPECT_EQ(buf[8], 10U);
    EXPECT_EQ(buf[9], 7U);
    EXPECT_EQ(buf[10], 5U);
    EXPECT_EQ(buf[11], 2U);

    ASSERT_TRUE(rc::unpack_ack_sdu_user(buf, rc::kAckSduRadioConfigBytes, &out));
    EXPECT_EQ(out.payload_kind, rc::ccsds::AckPayloadKind::kRadioConfig);
    EXPECT_EQ(out.radio_cfg.bw_khz, 250U);
    EXPECT_EQ(out.radio_cfg.nav_hz, 10U);
    EXPECT_EQ(out.radio_cfg.sf, 7U);
    EXPECT_EQ(out.radio_cfg.cr, 5U);
    EXPECT_EQ(out.radio_cfg.power_dbm, 2U);

    // 3) kTMinusEcho (14 B): T-minus explicit accepted_sod + vehicle_now_sod
    rc::ccsds::CommandAckPayload ack_tm{};
    ack_tm.cmd_seq = 12U;
    ack_tm.cmd_id = 31013U;
    ack_tm.result = static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted);
    ack_tm.payload_kind = rc::ccsds::AckPayloadKind::kTMinusEcho;
    ack_tm.tminus = {43500U, 43200U};  // 0x0000A9EC, 0x0000A8C0 BE
    ASSERT_EQ(rc::pack_ack_sdu_user(buf, sizeof(buf), ack_tm),
              rc::kAckSduTMinusBytes);
    EXPECT_EQ(buf[5], 0x02U);
    EXPECT_EQ(buf[6], 0x00U);
    EXPECT_EQ(buf[7], 0x00U);
    EXPECT_EQ(buf[8], 0xA9U);
    EXPECT_EQ(buf[9], 0xECU);
    EXPECT_EQ(buf[10], 0x00U);
    EXPECT_EQ(buf[11], 0x00U);
    EXPECT_EQ(buf[12], 0xA8U);
    EXPECT_EQ(buf[13], 0xC0U);

    ASSERT_TRUE(rc::unpack_ack_sdu_user(buf, rc::kAckSduTMinusBytes, &out));
    EXPECT_EQ(out.payload_kind, rc::ccsds::AckPayloadKind::kTMinusEcho);
    EXPECT_EQ(out.tminus.accepted_sod, 43500U);
    EXPECT_EQ(out.tminus.vehicle_now_sod, 43200U);

    // Reject length mismatch and invalid payload_kind
    EXPECT_FALSE(rc::unpack_ack_sdu_user(buf, rc::kAckSduNoneBytes, &out));
    buf[5] = 0x7FU;
    EXPECT_FALSE(rc::unpack_ack_sdu_user(buf, rc::kAckSduTMinusBytes, &out));
}

TEST(RcSduCodecs, RejectsShortBuffers) {
    uint8_t tiny[4] = {};
    const rc::TelemetryState t{};
    const rc::CmdSduFields f{400U, 0U, {0.0F, 0.0F, 0.0F, 0.0F, 0.0F}};
    const rc::ccsds::CommandAckPayload ack{};
    const rc::DiagTmFields diag{};
    EXPECT_EQ(rc::pack_nav_sdu_user(tiny, sizeof(tiny), t), 0U);
    EXPECT_EQ(rc::pack_cmd_sdu_user(tiny, sizeof(tiny), f), 0U);
    EXPECT_EQ(rc::pack_ack_sdu_user(tiny, sizeof(tiny), ack), 0U);
    EXPECT_EQ(rc::pack_diag_sdu_user(tiny, sizeof(tiny), diag), 0U);
}

TEST(RcSduCodecs, Cuc53Cuc12Cuc42ExactIntegerRoundTrips) {
    for (uint64_t sub : {0ULL, 1ULL, 500000ULL, 999999ULL, 123456ULL}) {
        const uint64_t tai_us = 2176243237ULL * 1000000ULL + sub;
        uint64_t c53 = 0ULL;
        uint32_t f24 = 0U;
        rc::cuc53_from_tai_us(tai_us, &c53, &f24);
        const uint64_t back53 = rc::cuc53_to_tai_us(c53, f24);
        const int64_t err53 = static_cast<int64_t>(back53) - static_cast<int64_t>(tai_us);
        EXPECT_LE(err53 < 0 ? -err53 : err53, 1LL);

        uint32_t c42 = 0U;
        uint16_t f16 = 0U;
        rc::cuc42_from_tai_us(tai_us, &c42, &f16);
        const uint64_t back42 = rc::cuc42_to_tai_us(c42, f16);
        const int64_t err42 = static_cast<int64_t>(back42) - static_cast<int64_t>(tai_us);
        EXPECT_LE(err42 < 0 ? -err42 : err42, 16LL);
    }

    for (uint32_t us : {0U, 120U, 120870U, 1000500U, 255000000U}) {
        uint8_t c = 0U;
        uint16_t f = 0U;
        rc::cuc12_from_us(us, &c, &f);
        const uint32_t back = rc::cuc12_to_us(c, f);
        const int32_t err = static_cast<int32_t>(back) - static_cast<int32_t>(us);
        EXPECT_LE(err < 0 ? -err : err, 16);
    }
}

TEST(RcSduCodecs, DiagTmPackUnpackAndSessionTimeDistFlow) {
    rc::DiagTmFields in{};
    in.met_ms = 25000U;
    in.flags = static_cast<uint8_t>(
        rc::kDiagFlagFskActive | rc::kDiagFlagTaiCorrelated |
        rc::kDiagFlagTimeDistSynced | rc::kDiagFlagTxTagValid);
    in.tx_rate_idx = 5U;
    in.rx_rate_idx = 4U;
    in.last_tx_fsn = 17U;
    in.last_rx_fsn = 9U;
    in.last_rssi_dbm = -58;
    in.last_fei_hz = -2136;
    in.tx_tag_coarse_s = 2176243250U;
    in.tx_tag_fine = 0x4000U;
    in.rx_tag_coarse_s = 2176243249U;
    in.rx_tag_fine = 0xC000U;
    in.corr_err_us = -142;
    in.time_dist_rx_count = 3U;
    in.rx_crc_errors = 1U;

    uint8_t buf[rc::kDiagSduUserBytes] = {};
    ASSERT_EQ(rc::pack_diag_sdu_user(buf, sizeof(buf), in), rc::kDiagSduUserBytes);
    rc::DiagTmFields out{};
    ASSERT_TRUE(rc::unpack_diag_sdu_user(buf, sizeof(buf), &out));
    EXPECT_EQ(out.met_ms, in.met_ms);
    EXPECT_EQ(out.flags, in.flags);
    EXPECT_EQ(out.tx_rate_idx, 5U);
    EXPECT_EQ(out.rx_rate_idx, 4U);
    EXPECT_EQ(out.last_tx_fsn, 17U);
    EXPECT_EQ(out.last_rx_fsn, 9U);
    EXPECT_EQ(out.last_rssi_dbm, -58);
    EXPECT_EQ(out.last_fei_hz, -2136);
    EXPECT_EQ(out.tx_tag_coarse_s, in.tx_tag_coarse_s);
    EXPECT_EQ(out.tx_tag_fine, in.tx_tag_fine);
    EXPECT_EQ(out.rx_tag_coarse_s, in.rx_tag_coarse_s);
    EXPECT_EQ(out.rx_tag_fine, in.rx_tag_fine);
    EXPECT_EQ(out.corr_err_us, -142);
    EXPECT_EQ(out.time_dist_rx_count, 3U);
    EXPECT_EQ(out.rx_crc_errors, 1U);
}

}  // namespace
