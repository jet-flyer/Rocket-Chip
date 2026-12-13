// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
/**
 * @file test_mavlink_encoder.cpp
 * @brief Host-side tests for USB GCS MAVLink v2 encoder, CommandAckPayload,
 *        and Starcom host-link smoke checks.
 *
 * Extracted from retired test_telemetry_encoder.cpp (Item 4 Step 4.3 / T1-H).
 */

#include <gtest/gtest.h>
#include "rocketchip/command_ack.h"
#include "rocketchip/mavlink_encoder.h"
#include "starcom/ccsds/pltu.h"
#include "starcom/ccsds/space_packet.h"
#include "starcom/ccsds/v3.h"
#include "starcom/version.h"
#include "starcom_adapt/rc_sdu_codecs.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <span>

extern "C" {
#include "common/mavlink.h"
}

using namespace rc;

static TelemetryState make_test_telem() {
    TelemetryState t{};
    t.q_w = 32767;
    t.q_x = 0;
    t.q_y = 0;
    t.q_z = 0;
    t.lat_1e7 = 474000000;    // 47.4 deg N
    t.lon_1e7 = -1222000000;  // -122.2 deg W
    t.alt_mm  = 100000;       // 100m MSL
    t.vel_n_cms = 100;
    t.vel_e_cms = 0;
    t.vel_d_cms = 0;
    t.baro_alt_mm   = 50000;  // 50m AGL
    t.baro_vvel_cms = 0;
    t.gps_speed_cms = 100;    // 1 m/s ground speed
    t.gps_fix_sats  = 0x3C;   // fix=3, sats=12
    t.flight_state  = 0;      // IDLE
    t.health        = 0xFF;   // All 4 subsystems healthy (0b11 each)
    t.temperature_c = 22;
    t.battery_mv    = 3700;
    t.met_ms        = 12345;
    t.flags         = 0;
    return t;
}

// ============================================================================
// CommandAckPayload Layout Tests
// ============================================================================

TEST(CommandAckTest, WireSizesAndEnums) {
    EXPECT_EQ(rc::kAckSduBaseBytes, 6u);
    EXPECT_EQ(rc::kAckSduNoneBytes, 6u);
    EXPECT_EQ(rc::kAckSduRadioConfigBytes, 12u);
    EXPECT_EQ(rc::kAckSduTMinusBytes, 14u);
    EXPECT_EQ(static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted), 0u);
    EXPECT_EQ(static_cast<uint8_t>(rc::ccsds::CmdAckResult::kDenied), 1u);
    EXPECT_EQ(static_cast<uint8_t>(rc::ccsds::CmdAckResult::kFailed), 2u);
    EXPECT_EQ(static_cast<uint8_t>(rc::ccsds::AckPayloadKind::kNone), 0u);
    EXPECT_EQ(static_cast<uint8_t>(rc::ccsds::AckPayloadKind::kRadioConfig), 1u);
    EXPECT_EQ(static_cast<uint8_t>(rc::ccsds::AckPayloadKind::kTMinusEcho), 2u);
}

// ============================================================================
// MAVLink Encoder Tests (IVP-61: c_library_v2)
// ============================================================================

class MavlinkEncoderTest : public ::testing::Test {
protected:
    MavlinkEncoder enc;
    TelemetryState telem;
    uint8_t frame[MAVLINK_MAX_PACKET_LEN];

    void SetUp() override {
        enc.init();
        telem = make_test_telem();
        memset(frame, 0, sizeof(frame));
    }
};

TEST_F(MavlinkEncoderTest, HeartbeatWireFormat) {
    uint16_t len = enc.encode_heartbeat(0, frame);
    EXPECT_GT(len, 0);
    EXPECT_EQ(frame[0], 0xFD) << "MAVLink v2 magic byte";
    EXPECT_EQ(frame[1], 9) << "HEARTBEAT payload length";
    EXPECT_EQ(frame[7], 0);
    EXPECT_EQ(frame[8], 0);
    EXPECT_EQ(frame[9], 0);
}

TEST_F(MavlinkEncoderTest, HeartbeatFlightStateMapping) {
    EXPECT_EQ(flight_state_to_mav_state(0), MAV_STATE_STANDBY);
    EXPECT_EQ(flight_state_to_mav_state(1), MAV_STATE_ACTIVE);
    EXPECT_EQ(flight_state_to_mav_state(2), MAV_STATE_ACTIVE);
    EXPECT_EQ(flight_state_to_mav_state(3), MAV_STATE_ACTIVE);
    EXPECT_EQ(flight_state_to_mav_state(4), MAV_STATE_ACTIVE);
    EXPECT_EQ(flight_state_to_mav_state(5), MAV_STATE_STANDBY);
    EXPECT_EQ(flight_state_to_mav_state(6), MAV_STATE_CRITICAL);
    EXPECT_EQ(flight_state_to_mav_state(255), MAV_STATE_BOOT);
}

TEST_F(MavlinkEncoderTest, SysStatusWireFormat) {
    uint16_t len = enc.encode_sys_status(telem, frame);
    EXPECT_GT(len, 0);
    EXPECT_EQ(frame[0], 0xFD);
    EXPECT_EQ(frame[7], 1);
    EXPECT_EQ(frame[8], 0);
    EXPECT_EQ(frame[9], 0);
}

TEST_F(MavlinkEncoderTest, AttitudeIdentityQuaternion) {
    telem.q_w = 32767;
    telem.q_x = 0;
    telem.q_y = 0;
    telem.q_z = 0;
    uint16_t len = enc.encode_attitude(telem, 1000, frame);
    EXPECT_GT(len, 0);

    mavlink_message_t msg;
    mavlink_status_t status;
    for (uint16_t i = 0; i < len; i++) {
        if (mavlink_parse_char(MAVLINK_COMM_0, frame[i], &msg, &status)) {
            EXPECT_EQ(msg.msgid, MAVLINK_MSG_ID_ATTITUDE);
            mavlink_attitude_t att;
            mavlink_msg_attitude_decode(&msg, &att);
            EXPECT_NEAR(att.roll, 0.0F, 0.001F);
            EXPECT_NEAR(att.pitch, 0.0F, 0.001F);
            EXPECT_NEAR(att.yaw, 0.0F, 0.001F);
        }
    }
}

TEST_F(MavlinkEncoderTest, Attitude45DegRoll) {
    float half = 22.5F * 3.14159265F / 180.0F;
    telem.q_w = static_cast<int16_t>(cosf(half) * 32767.0F);
    telem.q_x = static_cast<int16_t>(sinf(half) * 32767.0F);
    telem.q_y = 0;
    telem.q_z = 0;
    uint16_t len = enc.encode_attitude(telem, 1000, frame);

    mavlink_message_t msg;
    mavlink_status_t status;
    for (uint16_t i = 0; i < len; i++) {
        if (mavlink_parse_char(MAVLINK_COMM_1, frame[i], &msg, &status)) {
            mavlink_attitude_t att;
            mavlink_msg_attitude_decode(&msg, &att);
            EXPECT_NEAR(att.roll, 3.14159265F / 4.0F, 0.01F);
        }
    }
}

TEST_F(MavlinkEncoderTest, AttitudeClampsAsinDomain) {
    telem.q_w = 32767;
    telem.q_x = 0;
    telem.q_y = 32767;
    telem.q_z = 0;
    uint16_t len = enc.encode_attitude(telem, 1000, frame);
    mavlink_message_t msg;
    mavlink_status_t status;
    bool parsed = false;
    for (uint16_t i = 0; i < len; i++) {
        if (mavlink_parse_char(MAVLINK_COMM_2, frame[i], &msg, &status) == 0) {
            continue;
        }
        parsed = true;
        mavlink_attitude_t att;
        mavlink_msg_attitude_decode(&msg, &att);
        EXPECT_FALSE(std::isnan(att.pitch));
        EXPECT_NEAR(att.pitch, 3.14159265F / 2.0F, 0.02F);
    }
    EXPECT_TRUE(parsed);
}

TEST_F(MavlinkEncoderTest, AttitudeWireFormat) {
    uint16_t len = enc.encode_attitude(telem, 1000, frame);
    EXPECT_GT(len, 0);
    EXPECT_EQ(frame[0], 0xFD);
    EXPECT_EQ(frame[7], 30);
}

TEST_F(MavlinkEncoderTest, GlobalPosIntWireFormat) {
    uint16_t len = enc.encode_global_pos(telem, 1000, frame);
    EXPECT_GT(len, 0);
    EXPECT_EQ(frame[0], 0xFD);
    EXPECT_EQ(frame[7], 33);
}

TEST_F(MavlinkEncoderTest, GlobalPosNoGps) {
    telem.gps_fix_sats = 0x0C;  // fix=0, sats=12
    uint16_t len = enc.encode_global_pos(telem, 1000, frame);

    mavlink_message_t msg;
    mavlink_status_t status;
    for (uint16_t i = 0; i < len; i++) {
        if (mavlink_parse_char(MAVLINK_COMM_2, frame[i], &msg, &status)) {
            mavlink_global_position_int_t pos;
            mavlink_msg_global_position_int_decode(&msg, &pos);
            EXPECT_EQ(pos.lat, 0);
            EXPECT_EQ(pos.lon, 0);
            EXPECT_EQ(pos.alt, 0);
            EXPECT_EQ(pos.relative_alt, telem.baro_alt_mm);
            EXPECT_EQ(pos.vx, telem.vel_n_cms);
            EXPECT_EQ(pos.hdg, UINT16_MAX);
        }
    }
}

TEST_F(MavlinkEncoderTest, SysStatusUnknownBattery) {
    telem.battery_mv = 0;
    uint16_t len = enc.encode_sys_status(telem, frame);
    mavlink_message_t msg{};
    mavlink_status_t status{};
    bool parsed = false;
    for (uint16_t i = 0; i < len; i++) {
        if (mavlink_parse_char(MAVLINK_COMM_3, frame[i], &msg, &status) != 0) {
            mavlink_sys_status_t sys{};
            mavlink_msg_sys_status_decode(&msg, &sys);
            EXPECT_EQ(sys.voltage_battery, UINT16_MAX);
            EXPECT_EQ(sys.current_battery, -1);
            EXPECT_EQ(sys.battery_remaining, -1);
            parsed = true;
        }
    }
    EXPECT_TRUE(parsed);
}

TEST_F(MavlinkEncoderTest, HeartbeatArmedFlag) {
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uint16_t len = enc.encode_heartbeat(1, buf);  // ARMED
    mavlink_message_t msg{};
    mavlink_status_t status{};
    for (uint16_t i = 0; i < len; i++) {
        if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &msg, &status) != 0) {
            mavlink_heartbeat_t hb{};
            mavlink_msg_heartbeat_decode(&msg, &hb);
            EXPECT_NE((hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED), 0);
        }
    }
}

TEST_F(MavlinkEncoderTest, GpsRawUnknownFields) {
    uint16_t len = enc.encode_gps_raw(telem, 1000, frame);
    mavlink_message_t msg{};
    mavlink_status_t status{};
    bool parsed = false;
    for (uint16_t i = 0; i < len; i++) {
        if (mavlink_parse_char(MAVLINK_COMM_1, frame[i], &msg, &status) != 0) {
            mavlink_gps_raw_int_t gps{};
            mavlink_msg_gps_raw_int_decode(&msg, &gps);
            EXPECT_EQ(gps.fix_type, 3);
            EXPECT_EQ(gps.lat, telem.lat_1e7);
            EXPECT_EQ(gps.eph, UINT16_MAX);
            EXPECT_EQ(gps.epv, UINT16_MAX);
            EXPECT_EQ(gps.cog, UINT16_MAX);
            EXPECT_EQ(gps.vel, telem.gps_speed_cms);
            EXPECT_EQ(gps.satellites_visible, 12);
            EXPECT_EQ(gps.yaw, 0);
            parsed = true;
        }
    }
    EXPECT_TRUE(parsed);
}

TEST_F(MavlinkEncoderTest, SequenceMonotonic) {
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    enc.encode_heartbeat(0, buf);
    EXPECT_EQ(enc.seq, 1);
    enc.encode_sys_status(telem, buf);
    EXPECT_EQ(enc.seq, 2);
    enc.encode_attitude(telem, 1000, buf);
    EXPECT_EQ(enc.seq, 3);
    enc.encode_global_pos(telem, 1000, buf);
    EXPECT_EQ(enc.seq, 4);
}

TEST_F(MavlinkEncoderTest, EncodeNavFourFrames) {
    EncodeResult result{};
    enc.encode_nav(telem, 12345, result);
    EXPECT_TRUE(result.ok);
    int frame_count = 0;
    uint16_t pos = 0;
    while (pos < result.len) {
        ASSERT_EQ(result.buf[pos], 0xFD);
        uint8_t payload_len = result.buf[pos + 1];
        pos += 10 + payload_len + 2;
        frame_count++;
    }
    EXPECT_EQ(frame_count, 4);
    EXPECT_EQ(pos, result.len);
}

TEST_F(MavlinkEncoderTest, BinaryIntegrity0x0A) {
    telem.vel_n_cms = 0x0A0A;

    MavlinkEncoder fresh;
    fresh.init();
    EncodeResult result{};
    fresh.encode_nav(telem, 1000, result);
    EXPECT_TRUE(result.ok);
    EXPECT_GT(result.len, 0);

    int frame_count = 0;
    uint16_t pos = 0;
    while (pos < result.len) {
        ASSERT_EQ(result.buf[pos], 0xFD);
        uint8_t payload_len = result.buf[pos + 1];
        pos += 10 + payload_len + 2;
        frame_count++;
    }
    EXPECT_EQ(frame_count, 4);
    EXPECT_EQ(pos, result.len);

    bool found_0a = false;
    for (uint16_t i = 0; i < result.len; i++) {
        if (result.buf[i] == 0x0A) {
            found_0a = true;
            break;
        }
    }
    EXPECT_TRUE(found_0a);
}

TEST(MavlinkEncoderStandaloneTest, EncodeNavAndMaxPacketSize) {
    MavlinkEncoder enc;
    enc.init();
    EncodeResult result{};
    TelemetryState telem = make_test_telem();
    enc.encode_nav(telem, 12345, result);
    EXPECT_TRUE(result.ok);
    EXPECT_GT(result.len, 0);
    EXPECT_EQ(MavlinkEncoder::max_packet_size(), 144);
}

// ============================================================================
// Starcom Host Link Smoke Tests (preserved from retired test_telemetry_encoder)
// ============================================================================

TEST(StarcomHostLink, VersionHeaderVisible) {
    EXPECT_EQ(starcom::kVersionMajor, 0);
    EXPECT_EQ(starcom::kVersionMinor, 2);
    EXPECT_EQ(starcom::kVersionPatch, 25);
    EXPECT_STREQ(starcom::kVersionString, "0.2.25");
}

TEST(StarcomHostLink, PltuV3HeaderOnlyRoundTrip) {
    constexpr std::array<std::byte, 5> kV3HeaderOnly{
        std::byte{0x80}, std::byte{0x00}, std::byte{0x00}, std::byte{0x04},
        std::byte{0x00}};
    std::array<std::byte, 16> out{};
    const auto n = starcom::ccsds::encodePltu(out, kV3HeaderOnly);
    ASSERT_TRUE(n.has_value());
    ASSERT_EQ(*n, 12u);
    EXPECT_EQ(out[0], std::byte{0xFA});
    EXPECT_EQ(out[1], std::byte{0xF3});
    EXPECT_EQ(out[2], std::byte{0x20});
    EXPECT_EQ(out[8], std::byte{0xBC});
    EXPECT_EQ(out[9], std::byte{0xC0});
    EXPECT_EQ(out[10], std::byte{0x04});
    EXPECT_EQ(out[11], std::byte{0xE7});

    const auto view = starcom::ccsds::decodePltu(
        std::span<const std::byte>(out.data(), *n));
    ASSERT_TRUE(view.has_value());
    ASSERT_EQ(view->frame.size(), kV3HeaderOnly.size());
    EXPECT_TRUE(std::equal(view->frame.begin(), view->frame.end(),
                           kV3HeaderOnly.begin()));
}

TEST(StarcomHostLink, NavSduPltuEighteenPlusN) {
    const TelemetryState in = make_test_telem();
    uint8_t user[rc::kNavSduUserBytes] = {};
    ASSERT_EQ(rc::pack_nav_sdu_user(user, sizeof(user), in), rc::kNavSduUserBytes);

    std::array<std::byte, rc::kNavSduUserBytes> user_b{};
    for (std::size_t i = 0; i < user_b.size(); ++i) {
        user_b[i] = std::byte{user[i]};
    }

    starcom::ccsds::SpacePacketFields sp{};
    sp.apid = starcom::ccsds::Apid{0x001};
    std::array<std::byte, 64> packet{};
    const auto pn = starcom::ccsds::encodeSpacePacket(packet, sp, user_b);
    ASSERT_TRUE(pn.has_value());
    ASSERT_EQ(*pn, 6u + rc::kNavSduUserBytes);

    starcom::ccsds::V3Fields v3{};
    std::array<std::byte, 80> frame{};
    const auto fn = starcom::ccsds::encodeV3(
        frame, v3, std::span<const std::byte>(packet.data(), *pn));
    ASSERT_TRUE(fn.has_value());

    std::array<std::byte, 96> pltu{};
    const auto plen = starcom::ccsds::encodePltu(
        pltu, std::span<const std::byte>(frame.data(), *fn));
    ASSERT_TRUE(plen.has_value());
    EXPECT_EQ(*plen, 18u + rc::kNavSduUserBytes);

    const auto env = starcom::ccsds::decodePltu(
        std::span<const std::byte>(pltu.data(), *plen));
    ASSERT_TRUE(env.has_value());
    const auto vf = starcom::ccsds::decodeV3(env->frame);
    ASSERT_TRUE(vf.has_value());
    const auto spv = starcom::ccsds::decodeSpacePacket(vf->data);
    ASSERT_TRUE(spv.has_value());
    ASSERT_EQ(spv->data.size(), rc::kNavSduUserBytes);

    uint8_t back[rc::kNavSduUserBytes] = {};
    for (std::size_t i = 0; i < spv->data.size(); ++i) {
        back[i] = std::to_integer<uint8_t>(spv->data[i]);
    }
    TelemetryState out{};
    ASSERT_TRUE(rc::unpack_nav_sdu_user(back, sizeof(back), &out));
    EXPECT_EQ(out.lat_1e7, in.lat_1e7);
    EXPECT_EQ(out.battery_mv, in.battery_mv);
    EXPECT_EQ(out.met_ms, in.met_ms);
    EXPECT_EQ(out.flags, in.flags);
}
