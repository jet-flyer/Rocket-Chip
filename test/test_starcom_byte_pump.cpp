// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// IVP 21: AO byte pump encodes PLTU / repeats / COP-P without a radio.

#include <gtest/gtest.h>

#include "starcom_adapt/prox_link_session.h"
#include "starcom_adapt/rc_sdu_codecs.h"
#include "rocketchip/radio_config_airtime.h"
#include "rocketchip/radio_config_table.h"
#include "rocketchip/job.h"
#include "rocketchip/host_build.h"
#include "flight_director/mission_profile_data.h"
#include "starcom/ccsds/pltu.h"
#include "starcom/ccsds/v3.h"
#include "starcom/ccsds/space_packet.h"
#include "starcom/ccsds/mac.h"
#include "starcom/ccsds/frame_sublayer.h"
#include "starcom/ccsds/plcw.h"
#include "starcom/version.h"
#include "starcom_enter_s50.h"

#include <algorithm>
#include <array>
#include <vector>

static_assert(rc::starcom_adapt::kMacIdleTickMs == 10U);
static_assert(rc::starcom_adapt::kHailWaitSlackMs == 20U);
static_assert(rc::starcom_adapt::kMaxFailedTokenPasses == 3U);
static_assert(rc::starcom_adapt::kReportPltuBytes == 14U);
static_assert(rc::kCmdSduP2Offset == 12U);
static_assert(rc::kCmdSduP4Offset == 20U);
// Acquisition idle beyond the 10 ms these hand-timed tests were written for.
constexpr starcom::ccsds::Tick kExtraAcqMs =
    rc::starcom_adapt::kAcquisitionIdleMs - 10U;
#include <cstring>

using rc::starcom_adapt::BytePump;
using rc::starcom_adapt::kAirMtu;
using rc::starcom_adapt::pump_encode_nav;
using rc::starcom_adapt::pump_encode_pltu;
using rc::starcom_adapt::pump_init;
using rc::starcom_adapt::pump_init_for_this_job;
using rc::starcom_adapt::pump_receive_bytes;
using rc::starcom_adapt::pump_repeat_pltu;

// 211.0-B-6 3.2.4.2.2: directives go on the air behind a Type 1 SPDU header.
template <std::size_t N>
std::array<std::byte, N + 1> type1_spdu(std::array<std::byte, N> const& directives) {
    std::array<std::byte, N + 1> out{};
    EXPECT_TRUE(starcom::ccsds::encodeType1Spdus(out, directives).has_value());
    return out;
}
using rc::starcom_adapt::pump_submit_sdu;
using rc::starcom_adapt::pump_take_sdu;
using rc::starcom_adapt::pump_tick;
using rc::starcom_adapt::pump_start_session;
using rc::starcom_adapt::pump_air_to_send;
using rc::starcom_adapt::pump_spdu_air_complete;
using rc::starcom_adapt::pump_handle_air;
using rc::starcom_adapt::pump_begin_comm_change;
using rc::starcom_adapt::pump_catalog_fits;
using rc::starcom_adapt::pump_comm_value_for_catalog;
using rc::starcom_adapt::pump_catalog_from_pl;
using rc::starcom_adapt::pump_poll_mac_notify;
using rc::starcom_adapt::pump_mac_phy;
using rc::starcom_adapt::pump_mac_phy;
using rc::starcom_adapt::pump_fifo_source;
using rc::starcom_adapt::pump_poll_mac_notify;
using rc::starcom_adapt::kCmdAckApid;
using rc::starcom_adapt::kCmdApid;
using rc::starcom_adapt::kNavApid;
using rc::starcom_adapt::pump_note_rx_seq;
using rc::starcom_adapt::pump_pack_nav_packet;
using rc::starcom_adapt::pump_pack_cmd_packet;
using rc::starcom_adapt::pump_pack_ack_packet;

TEST(StarcomBytePump, PinsKnownCommandPacketBytes) {
    // Same user fields as RcSduCodecs.CmdSduBigEndianPinnedBytesAndRoundTrip, seq count 0.
    constexpr uint8_t kPinned[6u + rc::kCmdSduUserBytes] = {
        0x10, 0x03, 0xC0, 0x00, 0x00, 0x17,
        0x01, 0x90, 0x07, 0x00,
        0x3F, 0x80, 0x00, 0x00,
        0x40, 0x00, 0x00, 0x00,
        0x40, 0x40, 0x00, 0x00,
        0xC0, 0x90, 0x00, 0x00,
        0x49, 0x74, 0x24, 0x00,
    };
    static BytePump station{};
    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    std::array<std::byte, 64> pkt{};
    const rc::CmdSduFields fields{400, 7, {1.0F, 2.0F, 3.0F, -4.5F, 1.0e6F}};
    const auto n = pump_pack_cmd_packet(station, pkt, fields);
    ASSERT_TRUE(n.has_value());
    ASSERT_EQ(*n, sizeof(kPinned));
    for (std::size_t i = 0; i < sizeof(kPinned); ++i) {
        EXPECT_EQ(pkt[i], std::byte{kPinned[i]}) << i;
    }
}

TEST(StarcomBytePump, NoRadioIncludesInPumpHeader) {
    // Compile-time: this TU includes the pump and never the radio.
    SUCCEED();
}

TEST(StarcomBytePump, EncodePltuV3HeaderOnly) {
    constexpr std::array<std::byte, 5> kV3HeaderOnly{
        std::byte{0x80}, std::byte{0x00}, std::byte{0x00}, std::byte{0x04},
        std::byte{0x00}};
    std::array<std::byte, 16> out{};
    const auto n = pump_encode_pltu(out, kV3HeaderOnly);
    ASSERT_TRUE(n.has_value());
    ASSERT_EQ(*n, 12u);
    EXPECT_EQ(out[0], std::byte{0xFA});
    EXPECT_EQ(out[1], std::byte{0xF3});
    EXPECT_EQ(out[2], std::byte{0x20});
}

TEST(StarcomBytePump, RepeatPltuBitExact) {
    constexpr std::array<std::byte, 5> kV3HeaderOnly{
        std::byte{0x80}, std::byte{0x00}, std::byte{0x00}, std::byte{0x04},
        std::byte{0x00}};
    std::array<std::byte, 16> encoded{};
    const auto n = pump_encode_pltu(encoded, kV3HeaderOnly);
    ASSERT_TRUE(n.has_value());
    std::array<std::byte, 16> repeated{};
    const auto r = pump_repeat_pltu(
        repeated, std::span<const std::byte>(encoded.data(), *n));
    ASSERT_TRUE(r.has_value());
    ASSERT_EQ(*r, *n);
    EXPECT_TRUE(std::equal(encoded.begin(), encoded.begin() + static_cast<std::ptrdiff_t>(*n),
                           repeated.begin()));
}

TEST(StarcomBytePump, EncodeNavIsEighteenPlusN) {
    static BytePump pump{};
    pump_init(pump, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    rc::TelemetryState telem{};
    telem.q_w = 32767;
    telem.met_ms = 12345;
    std::array<std::byte, kAirMtu> out{};
    const auto n = pump_encode_nav(pump, out, telem);
    ASSERT_TRUE(n.has_value());
    EXPECT_EQ(*n, 18u + rc::kNavSduUserBytes);
    EXPECT_EQ(out[0], std::byte{0xFA});
    EXPECT_LE(*n, kAirMtu);
}

TEST(StarcomBytePump, CoppHostLoopNoRadio) {
    static BytePump tx{};
    static BytePump rx{};
    pump_init(tx, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_init(rx, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    enter_s50(tx);
    enter_s50(rx);

    starcom::ccsds::SpacePacketFields sp{};
    const std::array<std::byte, 1> user{std::byte{0xAA}};
    std::array<std::byte, 16> pkt{};
    const auto pn = starcom::ccsds::encodeSpacePacket(pkt, sp, user);
    ASSERT_TRUE(pn.has_value());
    ASSERT_TRUE(pump_submit_sdu(tx, std::span<const std::byte>(pkt.data(), *pn), false)
                    .has_value());

    std::array<std::byte, 128> wire{};
    const auto p0 = pump_air_to_send(rx, wire);
    ASSERT_TRUE(p0.has_value());
    ASSERT_GT(*p0, 0u);
    pump_receive_bytes(tx, std::span<const std::byte>(wire.data(), *p0));
    EXPECT_TRUE(tx.copp.fop.plcw_heard);
    const auto t0 = pump_air_to_send(tx, wire);
    ASSERT_TRUE(t0.has_value());
    ASSERT_GT(*t0, 0u);
    pump_receive_bytes(rx, std::span<const std::byte>(wire.data(), *t0));

    const auto p1 = pump_air_to_send(tx, wire);
    ASSERT_TRUE(p1.has_value());
    ASSERT_GT(*p1, 0u);
    pump_receive_bytes(rx, std::span<const std::byte>(wire.data(), *p1));
    std::array<std::byte, 16> sdu{};
    const auto tn = pump_take_sdu(rx, sdu);
    ASSERT_TRUE(tn.has_value());
    ASSERT_EQ(*tn, *pn);
}

TEST(StarcomBytePump, CoppNavSduNotOldEncoder) {
    static BytePump tx{};
    static BytePump rx{};
    pump_init(tx, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_init(rx, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    enter_s50(tx);
    enter_s50(rx);
    rc::TelemetryState telem{};
    telem.q_w = 32767;
    std::array<std::byte, 64> pkt{};
    const auto pn = pump_pack_nav_packet(tx, pkt, telem);
    ASSERT_TRUE(pn.has_value());
    ASSERT_TRUE(pump_submit_sdu(tx, std::span<const std::byte>(pkt.data(), *pn),
                                false)
                    .has_value());

    std::array<std::byte, 255> wire{};
    const auto p0 = pump_air_to_send(rx, wire);
    ASSERT_TRUE(p0.has_value());
    ASSERT_GT(*p0, 0u);
    pump_receive_bytes(tx, std::span<const std::byte>(wire.data(), *p0));
    const auto t0 = pump_air_to_send(tx, wire);
    ASSERT_TRUE(t0.has_value());
    ASSERT_GT(*t0, 0u);
    pump_receive_bytes(rx, std::span<const std::byte>(wire.data(), *t0));
    const auto t1 = pump_air_to_send(tx, wire);
    ASSERT_TRUE(t1.has_value());
    ASSERT_GT(*t1, 0u);
    pump_receive_bytes(rx, std::span<const std::byte>(wire.data(), *t1));

    std::array<std::byte, 64> sdu{};
    const auto tn = pump_take_sdu(rx, sdu);
    ASSERT_TRUE(tn.has_value());
    ASSERT_EQ(*tn, *pn);
    EXPECT_EQ(sdu[0] & std::byte{0xE0}, std::byte{0x00});
}

TEST(StarcomBytePump, CoppCommandSduRoundTrip) {
    static BytePump station{};
    static BytePump vehicle{};
    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    enter_s50(station);
    enter_s50(vehicle);
    std::array<std::byte, 64> pkt{};
    const auto pn = pump_pack_cmd_packet(station, pkt, rc::CmdSduFields{400, 1, {1.0F, 0.0F, 0.0F, 0.0F, 0.0F}});
    ASSERT_TRUE(pn.has_value());
    ASSERT_TRUE(pump_submit_sdu(
                    station, std::span<const std::byte>(pkt.data(), *pn), false)
                    .has_value());

    std::array<std::byte, 255> wire{};
    const auto v0 = pump_air_to_send(vehicle, wire);
    ASSERT_TRUE(v0.has_value());
    ASSERT_GT(*v0, 0u);
    pump_receive_bytes(station, std::span<const std::byte>(wire.data(), *v0));
    const auto s0 = pump_air_to_send(station, wire);
    ASSERT_TRUE(s0.has_value());
    ASSERT_GT(*s0, 0u);
    pump_receive_bytes(vehicle, std::span<const std::byte>(wire.data(), *s0));
    const auto s1 = pump_air_to_send(station, wire);
    ASSERT_TRUE(s1.has_value());
    ASSERT_GT(*s1, 0u);
    pump_receive_bytes(vehicle, std::span<const std::byte>(wire.data(), *s1));

    std::array<std::byte, 64> sdu{};
    const auto tn = pump_take_sdu(vehicle, sdu);
    ASSERT_TRUE(tn.has_value());
    ASSERT_EQ(*tn, *pn);

    rc::ccsds::CommandAckPayload ack{};
    ack.cmd_seq = 1;
    ack.cmd_id = 400;
    const auto an = pump_pack_ack_packet(vehicle, pkt, ack);
    ASSERT_TRUE(an.has_value());
    ASSERT_TRUE(pump_submit_sdu(
                    vehicle, std::span<const std::byte>(pkt.data(), *an), false)
                    .has_value());
}

// Air order after vehicle nav is already flowing: station hears a PLTU,
// then one command AD is enough for take_sdu (no extra control round).
TEST(StarcomBytePump, CoppCommandAfterVehicleNav) {
    static BytePump station{};
    static BytePump vehicle{};
    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    enter_s50(station);
    enter_s50(vehicle);
    rc::TelemetryState telem{};
    telem.q_w = 32767;
    std::array<std::byte, 64> nav{};
    const auto nn = pump_pack_nav_packet(vehicle, nav, telem);
    ASSERT_TRUE(nn.has_value());
    ASSERT_TRUE(pump_submit_sdu(
                    vehicle, std::span<const std::byte>(nav.data(), *nn), false)
                    .has_value());

    std::array<std::byte, 255> wire{};
    const auto v0 = pump_air_to_send(vehicle, wire);
    ASSERT_TRUE(v0.has_value());
    ASSERT_GT(*v0, 0u);
    pump_receive_bytes(station, std::span<const std::byte>(wire.data(), *v0));
    const auto s_plcw = pump_air_to_send(station, wire);
    ASSERT_TRUE(s_plcw.has_value());
    ASSERT_GT(*s_plcw, 0u);
    pump_receive_bytes(vehicle, std::span<const std::byte>(wire.data(), *s_plcw));

    std::array<std::byte, 64> cmd{};
    const auto cn = pump_pack_cmd_packet(station, cmd, rc::CmdSduFields{400, 1, {1.0F, 0.0F, 0.0F, 0.0F, 0.0F}});
    ASSERT_TRUE(cn.has_value());
    ASSERT_TRUE(pump_submit_sdu(
                    station, std::span<const std::byte>(cmd.data(), *cn), false)
                    .has_value());
    const auto s_cmd = pump_air_to_send(station, wire);
    ASSERT_TRUE(s_cmd.has_value());
    ASSERT_GT(*s_cmd, 0u);
    pump_receive_bytes(vehicle, std::span<const std::byte>(wire.data(), *s_cmd));
    std::array<std::byte, 64> sdu{};
    const auto tn = pump_take_sdu(vehicle, sdu);
    ASSERT_TRUE(tn.has_value());
    ASSERT_EQ(*tn, *cn);
}

// 211.0 table 6-14: NEED_PLCW before SDU. One contact can emit both.
TEST(StarcomBytePump, PlcwThenSeqInOneContact) {
    static BytePump station{};
    static BytePump vehicle{};
    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    enter_s50(station);
    std::array<std::byte, 64> cmd{};
    const auto cn = pump_pack_cmd_packet(station, cmd, rc::CmdSduFields{400, 1, {1.0F, 0.0F, 0.0F, 0.0F, 0.0F}});
    ASSERT_TRUE(cn.has_value());
    ASSERT_TRUE(pump_submit_sdu(
                    station, std::span<const std::byte>(cmd.data(), *cn), false)
                    .has_value());
    station.copp.sys.need_plcw = true;

    std::array<std::byte, 255> wire{};
    const auto n = pump_air_to_send(station, wire);
    ASSERT_TRUE(n.has_value());
    ASSERT_GT(*n, 0u);
    const auto pltu = starcom::ccsds::decodePltu(
        std::span<const std::byte>(wire.data(), *n));
    ASSERT_TRUE(pltu.has_value());
    const auto v3 = starcom::ccsds::decodeV3(pltu->frame);
    ASSERT_TRUE(v3.has_value());
    EXPECT_TRUE(v3->fields.p_frame);
    EXPECT_FALSE(station.copp.sys.need_plcw);

    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *n));
    EXPECT_TRUE(vehicle.copp.fop.plcw_heard);

    const auto n2 = pump_air_to_send(station, wire);
    ASSERT_TRUE(n2.has_value());
    ASSERT_GT(*n2, 0u);
    const auto pltu2 = starcom::ccsds::decodePltu(
        std::span<const std::byte>(wire.data(), *n2));
    ASSERT_TRUE(pltu2.has_value());
    const auto v32 = starcom::ccsds::decodeV3(pltu2->frame);
    ASSERT_TRUE(v32.has_value());
    EXPECT_FALSE(v32->fields.p_frame);

    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *n2));
    EXPECT_EQ(vehicle.copp.farm.v_r, 1u);
    std::array<std::byte, 64> sdu{};
    const auto tn = pump_take_sdu(vehicle, sdu);
    ASSERT_TRUE(tn.has_value());
    ASSERT_EQ(*tn, *cn);

    station.copp.sys.need_plcw = false;
    const auto n3 = pump_air_to_send(station, wire);
    ASSERT_TRUE(n3.has_value());
    ASSERT_GT(*n3, 0u);
}

// 211.0 table 6-14: first S50 air is PLCW even with no nav submitted.
TEST(StarcomBytePump, SendContactEmitsPlcwWithoutNav) {
    static BytePump vehicle{};
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(vehicle, false, 0);
    starcom::ccsds::macOnHailReceived(vehicle.mac, 1);
    ASSERT_EQ(pump_poll_mac_notify(vehicle), starcom::ccsds::MacNotify::hail_ok);
    std::array<std::byte, 255> wire{};
    bool saw_plcw = false;
    for (starcom::ccsds::Tick t = 10; t <= 400; t += 10) {
        pump_tick(vehicle, t);
        (void)pump_poll_mac_notify(vehicle);
        if (vehicle.mac.state != starcom::ccsds::MacState::s50) {
            continue;
        }
        if (vehicle.mac.persistence) {
            break;
        }
        vehicle.copp.sys.need_plcw = true;
        const auto n = pump_air_to_send(vehicle, wire);
        if (!n.has_value() || *n == 0) {
            continue;
        }
        const auto pltu = starcom::ccsds::decodePltu(
            std::span<const std::byte>(wire.data(), *n));
        ASSERT_TRUE(pltu.has_value());
        const auto v3 = starcom::ccsds::decodeV3(pltu->frame);
        ASSERT_TRUE(v3.has_value());
        EXPECT_TRUE(v3->fields.p_frame);
        EXPECT_FALSE(vehicle.copp.sys.need_plcw);
        saw_plcw = true;
        break;
    }
    EXPECT_TRUE(saw_plcw);
}

// The station's must-air-now case (a pending command and an ACK, with a PLCW owed) in a send contact. NEED_PLCW is
// one variable: nothing clears it before a PLCW is selected for output (6.2.3.6.2). Table 6-14 puts the owed PLCW
// first, FOP-P puts the expedited frame (the ACK) before the Sequence Controlled frame (the command), and the pass
// token (E39) waits for the owed PLCW.
TEST(StarcomBytePump, OwedPlcwAirsFirstThenAckThenCommandThenToken) {
    static BytePump p{};
    pump_init(p, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(p, false, 0);
    starcom::ccsds::macOnHailReceived(p.mac, 1);
    ASSERT_EQ(pump_poll_mac_notify(p), starcom::ccsds::MacNotify::hail_ok);
    bool in_s50 = false;
    for (starcom::ccsds::Tick t = 10; t <= 400 && !in_s50; t += 10) {
        pump_tick(p, t);
        (void)pump_poll_mac_notify(p);
        in_s50 = p.mac.state == starcom::ccsds::MacState::s50 && !p.mac.persistence;
    }
    ASSERT_TRUE(in_s50);

    std::array<std::byte, 64> cmd{};
    const auto cn = pump_pack_cmd_packet(p, cmd, rc::CmdSduFields{400, 1, {1.0F, 0.0F, 0.0F, 0.0F, 0.0F}});
    ASSERT_TRUE(cn.has_value());
    rc::ccsds::CommandAckPayload ack{};
    ack.cmd_id = 400;
    std::array<std::byte, 64> pkt{};
    const auto an = pump_pack_ack_packet(p, pkt, ack);
    ASSERT_TRUE(an.has_value());
    ASSERT_TRUE(pump_submit_sdu(p, std::span<const std::byte>(cmd.data(), *cn), false).has_value());
    ASSERT_TRUE(pump_submit_sdu(p, std::span<const std::byte>(pkt.data(), *an), true).has_value());
    p.copp.sys.need_plcw = true;  // owed

    struct Kind {
        bool p_frame;
        bool expedited;
    };
    std::array<Kind, 3> kinds{};
    std::array<std::byte, 255> wire{};
    for (std::size_t i = 0; i < kinds.size(); ++i) {
        const auto n = pump_air_to_send(p, wire);
        ASSERT_TRUE(n.has_value());
        ASSERT_GT(*n, 0u);
        const auto pltu = starcom::ccsds::decodePltu(std::span<const std::byte>(wire.data(), *n));
        ASSERT_TRUE(pltu.has_value());
        const auto v3 = starcom::ccsds::decodeV3(pltu->frame);
        ASSERT_TRUE(v3.has_value());
        kinds[i] = {v3->fields.p_frame, v3->fields.qos_expedited};
        // The token is not passed while a frame is still to go.
        EXPECT_EQ(p.mac.state, starcom::ccsds::MacState::s50);
        if (i == 0) {
            EXPECT_FALSE(p.copp.sys.need_plcw);  // cleared by selecting the PLCW, not before
        }
    }
    EXPECT_TRUE(kinds[0].p_frame);                              // the owed PLCW
    EXPECT_FALSE(kinds[1].p_frame);                             // then the expedited ACK
    EXPECT_TRUE(kinds[1].expedited);
    EXPECT_FALSE(kinds[2].p_frame);                             // then the Sequence Controlled command
    EXPECT_FALSE(kinds[2].expedited);
}

// Table 6-10 E39 is one owed PLCW, then the pass token. With NEED_PLCW true and nothing else to send, the MAC holds
// the token in S50. The PLCW airs, which clears the one variable, and only then does the token go (S56).
TEST(StarcomBytePump, OwedPlcwHoldsTokenUntilItAirs) {
    static BytePump p{};
    pump_init(p, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(p, false, 0);
    starcom::ccsds::macOnHailReceived(p.mac, 1);
    ASSERT_EQ(pump_poll_mac_notify(p), starcom::ccsds::MacNotify::hail_ok);
    starcom::ccsds::Tick now = 0;
    bool in_s50 = false;
    for (now = 10; now <= 400 && !in_s50; now += 10) {
        pump_tick(p, now);
        (void)pump_poll_mac_notify(p);
        in_s50 = p.mac.state == starcom::ccsds::MacState::s50 && !p.mac.persistence;
    }
    ASSERT_TRUE(in_s50);
    ASSERT_EQ(p.mac.y, 0);
    p.copp.sys.need_plcw = true;  // owed
    starcom::ccsds::macOnNoFramesPending(p.mac, now);
    EXPECT_EQ(p.mac.state, starcom::ccsds::MacState::s50);  // E39 waits for the PLCW
    std::array<std::byte, 255> wire{};
    const auto n = pump_air_to_send(p, wire);
    ASSERT_TRUE(n.has_value());
    ASSERT_GT(*n, 0u);
    EXPECT_FALSE(p.copp.sys.need_plcw);
    starcom::ccsds::macOnNoFramesPending(p.mac, now);
    EXPECT_EQ(p.mac.state, starcom::ccsds::MacState::s56);  // the token goes after the PLCW
}

namespace {
// Item 3 fixture: the vehicle in S50 (PERSISTENCE false) with one SEQ frame aired and not acknowledged, its Seq queue
// empty. Returns the tick of S50 entry.
starcom::ccsds::Tick enter_s50_with_one_unacked(BytePump& p) {
    pump_init(p, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(p, false, 0);
    starcom::ccsds::macOnHailReceived(p.mac, 1);
    EXPECT_EQ(pump_poll_mac_notify(p), starcom::ccsds::MacNotify::hail_ok);
    starcom::ccsds::Tick t0 = 0;
    bool in_s50 = false;
    for (starcom::ccsds::Tick t = 10; t <= 400 && !in_s50; t += 10) {
        pump_tick(p, t);
        (void)pump_poll_mac_notify(p);
        in_s50 = p.mac.state == starcom::ccsds::MacState::s50 && !p.mac.persistence;
        t0 = t;
    }
    EXPECT_TRUE(in_s50);
    std::array<std::byte, 64> cmd{};
    const auto cn = pump_pack_cmd_packet(p, cmd, rc::CmdSduFields{400, 1, {1.0F, 0.0F, 0.0F, 0.0F, 0.0F}});
    EXPECT_TRUE(cn.has_value());
    EXPECT_TRUE(pump_submit_sdu(p, std::span<const std::byte>(cmd.data(), cn.value_or(0U)), false).has_value());
    std::array<std::byte, 255> wire{};
    bool sent = false;
    for (int i = 0; i < 3 && !sent; ++i) {  // an owed PLCW goes first (table 6-14)
        const auto n = pump_air_to_send(p, wire);
        EXPECT_TRUE(n.has_value() && *n > 0U);
        sent = p.copp.fop.last_send_kind == starcom::ccsds::FopPSend::new_seq;
    }
    EXPECT_TRUE(sent);
    return t0;
}
}  // namespace

// Item 3 (7.2.3.3 SE1): an aired, unacked SEQ frame is a U-frame to send even with no new SDU, so sdu_pending is true,
// the FIFO source is the SDU, and pump_copp_blocked does not stop the resend.
TEST(StarcomBytePump, UnackedFrameResentWithNoNewSdu) {
    static BytePump p{};
    (void)enter_s50_with_one_unacked(p);
    ASSERT_EQ(p.mac.state, starcom::ccsds::MacState::s50);
    ASSERT_FALSE(p.mac.persistence);
    ASSERT_EQ(p.copp.seq_n, 0u);
    ASSERT_FALSE(p.copp.exp_full);
    ASSERT_FALSE(p.copp.sys.need_plcw);
    std::array<std::byte, 255> wire{};
    const auto n = pump_air_to_send(p, wire);
    ASSERT_TRUE(n.has_value());
    EXPECT_GT(*n, 0u);
    EXPECT_EQ(p.copp.fop.last_send_kind, starcom::ccsds::FopPSend::resend_seq);
    EXPECT_EQ(pump_fifo_source(p), starcom::ccsds::MacFifoSource::sdu);  // as set by that call (seq_n == 0)
}

// Item 3 and table 6-10 E38/E39: unacked frames keep the sender in S50 for its Send_Duration, airing a frame each call
// (a resend, or a PLCW when the PLCW TIMER fires). E38 then sets PERSISTENCE, and E39 passes the token (S56) once
// NEED_PLCW is false.
TEST(StarcomBytePump, UnackedFramesHoldS50UntilSendDuration) {
    static BytePump p{};
    const starcom::ccsds::Tick t0 = enter_s50_with_one_unacked(p);
    const starcom::ccsds::Tick sd = p.mac.mib.send_duration;
    RecordProperty("send_duration", static_cast<int>(sd));
    ASSERT_GT(sd, 0u);
    std::array<std::byte, 255> wire{};
    bool persisted = false;
    starcom::ccsds::Tick t_persist = 0;
    bool left = false;
    starcom::ccsds::Tick t_left = 0;
    for (starcom::ccsds::Tick t = t0 + 10; t <= t0 + sd + 100; t += 10) {
        pump_tick(p, t);
        (void)pump_poll_mac_notify(p);
        if (!persisted && p.mac.persistence) {
            persisted = true;
            t_persist = t;
        }
        if (p.mac.state != starcom::ccsds::MacState::s50) {
            left = true;
            t_left = t;
            if (!persisted) {  // E38 and E39 in the same tick
                persisted = true;
                t_persist = t;
            }
            break;
        }
        if (!persisted) {
            EXPECT_LT(t - t0, sd + 10u) << "PERSISTENCE late at t=" << t;
            const bool plcw_owed = p.copp.sys.need_plcw;
            const auto n = pump_air_to_send(p, wire);
            ASSERT_TRUE(n.has_value());
            EXPECT_GT(*n, 0u) << "no frame at t=" << t;
            if (plcw_owed) {
                EXPECT_FALSE(p.copp.sys.need_plcw);
            } else {
                EXPECT_EQ(p.copp.fop.last_send_kind, starcom::ccsds::FopPSend::resend_seq);
            }
        } else if (p.copp.sys.need_plcw) {  // E39 waits on NEED_PLCW: the owed PLCW still airs
            const auto n = pump_air_to_send(p, wire);
            ASSERT_TRUE(n.has_value());
            EXPECT_GT(*n, 0u);
            EXPECT_FALSE(p.copp.sys.need_plcw);
        }
    }
    ASSERT_TRUE(persisted);
    EXPECT_GE(t_persist + 10u, t0 + sd);
    EXPECT_LE(t_persist, t0 + sd + 10u);
    ASSERT_TRUE(left);
    EXPECT_EQ(p.mac.state, starcom::ccsds::MacState::s56);
    EXPECT_LE(t_left, t_persist + 10u);
}

// 4.1.3.3: in S50 an owed PLCW and the unacked frame's resends take turns. The PLCW goes when the last frame sent
// was a U-frame (b). After a PLCW, an owed PLCW that comes due goes after the resend (c/d); the resend sets the flag
// true, so that owed PLCW goes out under case b. Case e applies only when no U-frame is waiting.
TEST(StarcomBytePump, PlcwAlternatesWithResendsInS50) {
    static BytePump p{};
    const starcom::ccsds::Tick t0 = enter_s50_with_one_unacked(p);
    ASSERT_TRUE(p.copp.sys.u_frame_last_sent);
    // The PLCW TIMER runs out every second 10 ms step; the selection reloads it (6.3.1.4.3).
    p.mac.mib.plcw_repeat_interval = 20;
    p.mac.plcw_left = 20;
    std::array<std::byte, 255> wire{};
    int plcw_n = 0;
    int u_n = 0;
    int u_while_owed = 0;
    bool last_plcw = false;
    for (starcom::ccsds::Tick t = t0 + 10; t <= t0 + p.mac.mib.send_duration + 100; t += 10) {
        pump_tick(p, t);
        (void)pump_poll_mac_notify(p);
        if (p.mac.state != starcom::ccsds::MacState::s50 || p.mac.persistence) {
            break;
        }
        const bool owed = p.copp.sys.need_plcw;
        const auto n = pump_air_to_send(p, wire);
        ASSERT_TRUE(n.has_value());
        ASSERT_GT(*n, 0u) << "no frame at t=" << t;
        const auto pltu = starcom::ccsds::decodePltu(std::span<const std::byte>(wire.data(), *n));
        ASSERT_TRUE(pltu.has_value());
        const auto v3 = starcom::ccsds::decodeV3(pltu->frame);
        ASSERT_TRUE(v3.has_value());
        const bool is_plcw = v3->fields.p_frame;
        if (is_plcw) {
            EXPECT_FALSE(last_plcw) << "two PLCWs in a row at t=" << t;  // c/d before e
            EXPECT_FALSE(p.copp.sys.need_plcw);
            ++plcw_n;
            u_while_owed = 0;
        } else {
            EXPECT_EQ(p.copp.fop.last_send_kind, starcom::ccsds::FopPSend::resend_seq);
            ++u_n;
            if (owed) {
                ++u_while_owed;
                EXPECT_LE(u_while_owed, 1) << "owed PLCW waited past one U-frame at t=" << t;
            }
        }
        last_plcw = is_plcw;
    }
    EXPECT_GE(plcw_n, 2);
    EXPECT_GE(u_n, 2);
}

// 4.1.3.3 note 3: a frame from the MAC queue is another frame sent, so U-frame_last_sent goes true.
TEST(StarcomBytePump, AirToSendMacSpduSetsUFrameLastSent) {
    static BytePump p{};
    pump_init(p, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    enter_s50(p);
    p.copp.sys.u_frame_last_sent = false;
    // The bytes 0x50 0x00 stand in for a MAC frame; they are not a real directive.
    p.mac.mac_queue[0] = std::byte{0x50};
    p.mac.mac_queue[1] = std::byte{0x00};
    p.mac.mac_queue_len = 2;
    p.mac.mac_frame_pending = true;
    ASSERT_EQ(pump_fifo_source(p), starcom::ccsds::MacFifoSource::spdu);
    std::array<std::byte, 255> wire{};
    const auto n = pump_air_to_send(p, wire);
    ASSERT_TRUE(n.has_value());
    EXPECT_GT(*n, 0u);
    EXPECT_TRUE(p.copp.sys.u_frame_last_sent);
}

namespace {
// S50 with PERSISTENCE true (E38) and a command still queued. NEED_PLCW from the session start holds E39.
void enter_persistence_with_queued_command(BytePump& p) {
    pump_init(p, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    enter_s50(p);
    std::array<std::byte, 64> cmd{};
    const auto cn = pump_pack_cmd_packet(p, cmd, rc::CmdSduFields{400, 1, {1.0F, 0.0F, 0.0F, 0.0F, 0.0F}});
    EXPECT_TRUE(cn.has_value());
    EXPECT_TRUE(pump_submit_sdu(p, std::span<const std::byte>(cmd.data(), cn.value_or(0U)), false).has_value());
    EXPECT_TRUE(p.copp.sys.need_plcw);
    const starcom::ccsds::Tick t0 = p.mac.last_now;
    for (starcom::ccsds::Tick t = t0 + 10; t <= t0 + p.mac.mib.send_duration + 100 && !p.mac.persistence; t += 10) {
        pump_tick(p, t);
        (void)pump_poll_mac_notify(p);
    }
    EXPECT_TRUE(p.mac.persistence);
    EXPECT_EQ(p.mac.state, starcom::ccsds::MacState::s50);
}
}  // namespace

// Narrow 5B (DLL-28 exception X108): under PERSISTENCE, with NEED_PLCW true and U-frame_last_sent false, only the PLCW
// goes; the queued command does not.
TEST(StarcomBytePump, PersistenceNeedPlcwUFrameNotLastSendsOnlyPlcw) {
    static BytePump p{};
    enter_persistence_with_queued_command(p);
    p.copp.sys.u_frame_last_sent = false;
    const auto seq_n = p.copp.seq_n;
    const auto vs = p.copp.fop.v_s;
    std::array<std::byte, 255> wire{};
    auto n = pump_air_to_send(p, wire);
    ASSERT_TRUE(n.has_value());
    ASSERT_GT(*n, 0u);
    const auto pltu = starcom::ccsds::decodePltu(std::span<const std::byte>(wire.data(), *n));
    ASSERT_TRUE(pltu.has_value());
    const auto v3 = starcom::ccsds::decodeV3(pltu->frame);
    ASSERT_TRUE(v3.has_value());
    EXPECT_TRUE(v3->fields.p_frame);
    EXPECT_FALSE(p.copp.sys.need_plcw);
    // R-55 / E39: once the owed PLCW clears NEED_PLCW, E39 moves S50 -> S56 and
    // queues the SET CONTROL token P-frame; the queued command still does not go.
    n = pump_air_to_send(p, wire);
    ASSERT_TRUE(n.has_value());
    EXPECT_GT(*n, 0u);
    const auto token_pltu = starcom::ccsds::decodePltu(std::span<const std::byte>(wire.data(), *n));
    ASSERT_TRUE(token_pltu.has_value());
    const auto token_v3 = starcom::ccsds::decodeV3(token_pltu->frame);
    ASSERT_TRUE(token_v3.has_value());
    EXPECT_TRUE(token_v3->fields.p_frame);
    EXPECT_EQ(p.mac.state, starcom::ccsds::MacState::s58);
    EXPECT_EQ(p.copp.seq_n, seq_n);
    EXPECT_EQ(p.copp.fop.v_s, vs);
}

// 4.2.2.5.2: under PERSISTENCE with no NEED_PLCW, nothing goes, not the queued command and not a status-only PLCW.
TEST(StarcomBytePump, PersistenceNothingOwedSendsNothing) {
    static BytePump p{};
    enter_persistence_with_queued_command(p);
    p.copp.sys.need_plcw = false;
    p.copp.sys.need_status_report = true;
    const auto seq_n = p.copp.seq_n;
    std::array<std::byte, 255> wire{};
    const auto n = pump_air_to_send(p, wire);
    ASSERT_TRUE(n.has_value());
    EXPECT_EQ(*n, 0u);
    EXPECT_EQ(p.copp.seq_n, seq_n);
    EXPECT_TRUE(p.copp.sys.need_status_report);
}

// 6.3.1.4.3: the pump reloads the PLCW TIMER when it sends the PLCW, not on the next tick.
TEST(StarcomBytePump, PlcwSendReloadsPlcwTimerInPump) {
    static BytePump p{};
    pump_init(p, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    enter_s50(p);
    p.mac.mib.plcw_repeat_interval = 1000;
    p.mac.plcw_left = 100;
    p.copp.sys.need_plcw = true;
    std::array<std::byte, 255> wire{};
    const auto n = pump_air_to_send(p, wire);
    ASSERT_TRUE(n.has_value());
    ASSERT_GT(*n, 0u);
    EXPECT_FALSE(p.copp.sys.need_plcw);
    EXPECT_EQ(p.mac.plcw_left, 1000u);
    EXPECT_FALSE(p.copp.sys.plcw_timer_reload);
}

// R-63 item 8c: each PLCW selected for output pushes one plcw_tx event stamped with the firmware clock. A U-frame
// pushes none. plcw_tx_n (the LINK count) equals the number of events.
namespace {
using rc::starcom_adapt::PumpEvent;
using rc::starcom_adapt::TurnEvent;

std::vector<PumpEvent> drain_events(BytePump& p) {
    std::vector<PumpEvent> out;
    PumpEvent e{};
    while (rc::starcom_adapt::pump_take_event(p, e)) {
        out.push_back(e);
    }
    return out;
}

std::size_t count_turn(std::vector<PumpEvent> const& v, TurnEvent t) {
    return static_cast<std::size_t>(std::count_if(v.begin(), v.end(),
                                                  [t](PumpEvent const& e) { return e.turn == t; }));
}
}  // namespace

TEST(StarcomBytePump, PlcwTxEventPerPlcw) {
    static BytePump p{};
    pump_init(p, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    enter_s50(p);
    (void)drain_events(p);
    ASSERT_EQ(starcom::ccsds::coppPlcwTxCount(p.copp), 0u);
    std::array<std::byte, 255> wire{};
    std::size_t plcw_events = 0;
    // A PLCW: one event, stamped with the firmware clock.
    p.copp.sys.need_plcw = true;
    auto n = pump_air_to_send(p, wire);
    ASSERT_TRUE(n.has_value());
    ASSERT_GT(*n, 0u);
    auto ev = drain_events(p);
    ASSERT_EQ(count_turn(ev, TurnEvent::plcw_tx), 1u);
    for (auto const& e : ev) {
        if (e.turn == TurnEvent::plcw_tx) {
            EXPECT_EQ(e.t, p.mac.last_now);
        }
    }
    plcw_events += 1;
    EXPECT_EQ(starcom::ccsds::coppPlcwTxCount(p.copp), plcw_events);
    // Another PLCW.
    p.copp.sys.need_plcw = true;
    n = pump_air_to_send(p, wire);
    ASSERT_TRUE(n.has_value());
    ASSERT_GT(*n, 0u);
    ev = drain_events(p);
    EXPECT_EQ(count_turn(ev, TurnEvent::plcw_tx), 1u);
    plcw_events += 1;
    EXPECT_EQ(starcom::ccsds::coppPlcwTxCount(p.copp), plcw_events);
    // A U-frame (a submitted command) pushes none and does not change the count.
    std::array<std::byte, 64> cmd{};
    const auto cn = pump_pack_cmd_packet(p, cmd, rc::CmdSduFields{400, 1, {1.0F, 0.0F, 0.0F, 0.0F, 0.0F}});
    ASSERT_TRUE(cn.has_value());
    ASSERT_TRUE(pump_submit_sdu(p, std::span<const std::byte>(cmd.data(), *cn), false).has_value());
    p.copp.sys.need_plcw = false;
    n = pump_air_to_send(p, wire);
    ASSERT_TRUE(n.has_value());
    ASSERT_GT(*n, 0u);
    ASSERT_EQ(p.copp.fop.last_send_kind, starcom::ccsds::FopPSend::new_seq);
    ev = drain_events(p);
    EXPECT_EQ(count_turn(ev, TurnEvent::plcw_tx), 0u);
    EXPECT_EQ(starcom::ccsds::coppPlcwTxCount(p.copp), plcw_events);
    // Nothing selectable (idle): no event, no count.
    p.copp.sys.need_plcw = false;
    p.copp.sys.need_status_report = false;
    (void)pump_air_to_send(p, wire);
    ev = drain_events(p);
    EXPECT_EQ(count_turn(ev, TurnEvent::plcw_tx), 0u);
    EXPECT_EQ(starcom::ccsds::coppPlcwTxCount(p.copp), plcw_events);
}

// R-63 item 8b (plan revision 6d): one s50_dwell event on every exit from S50, whatever the cause, with
// dwell_ms equal to the time from the enter_s50 event to the exit and y equal to the Y of the contact. Each row
// below is a row of the S50 exit-path table (plan 2.5, 8b). Row 3 (E65 right after E41, one call, one t) is not
// logged, by design (Duke): this test does not build that visit.
namespace {
struct S50Exit {
    std::vector<PumpEvent> ev;
    starcom::ccsds::MacState final_state = starcom::ccsds::MacState::s50;
};

// Enter S50 as the responder (the vehicle), set Y to `y0` (what E64 does on a COMM_CHANGE contact) and let one tick
// note it, run `trigger` at the next tick time, tick once, and return the events. `final_state` is the state the
// trigger itself left (read before the tick, which can move on from there); when the trigger leaves S50 to the tick
// (the token pass limit rows), it is the state after the tick.
template <typename Trigger>
S50Exit run_s50_exit(BytePump& p, Trigger trigger, std::uint8_t y0 = 0) {
    pump_init(p, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    enter_s50(p);
    (void)drain_events(p);
    S50Exit r;
    // The S50 entry was logged by enter_s50 before the drain; re-read it from the open-visit fields.
    EXPECT_TRUE(p.s50_open);
    const starcom::ccsds::Tick t_enter = p.s50_enter_t;
    p.mac.y = y0;
    pump_tick(p, p.mac.last_now + 5);
    EXPECT_EQ(p.mac.state, starcom::ccsds::MacState::s50);
    EXPECT_EQ(count_turn(drain_events(p), TurnEvent::s50_dwell), 0u);
    const starcom::ccsds::Tick t = p.mac.last_now + 5;
    trigger(p, t);
    r.final_state = p.mac.state;
    pump_tick(p, t);
    if (r.final_state == starcom::ccsds::MacState::s50) {
        r.final_state = p.mac.state;
    }
    r.ev = drain_events(p);
    // Every event of this exit: the dwell is the time from the entry to the exit.
    for (auto const& e : r.ev) {
        if (e.turn == TurnEvent::s50_dwell) {
            EXPECT_EQ(e.dwell_ms, e.t - t_enter);
            EXPECT_EQ(e.sd_ms, p.mac.mib.send_duration);  // plan 6e: the event carries the session send_duration
        }
    }
    return r;
}

void expect_one_dwell(S50Exit const& r, starcom::ccsds::MacState to, std::uint8_t y, char const* row) {
    EXPECT_EQ(count_turn(r.ev, TurnEvent::s50_dwell), 1u) << row;
    EXPECT_EQ(r.final_state, to) << row;
    for (auto const& e : r.ev) {
        if (e.turn == TurnEvent::s50_dwell) {
            EXPECT_EQ(e.y, y) << row;
        }
    }
}
}  // namespace

TEST(StarcomBytePump, S50DwellEventOnEachS50Exit) {
    using starcom::ccsds::MacState;
    static BytePump p{};
    // Row 1, E39: the normal token pass. The send contact runs Send_Duration, then E38 and E39.
    {
        pump_init(p, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
        enter_s50(p);
        (void)drain_events(p);
        const starcom::ccsds::Tick t_enter = p.s50_enter_t;
        std::array<std::byte, 255> wire{};
        std::vector<PumpEvent> all;
        for (starcom::ccsds::Tick t = p.mac.last_now + 10;
             t <= t_enter + p.mac.mib.send_duration + 400 && p.mac.state == MacState::s50; t += 10) {
            if (p.copp.sys.need_plcw) {
                (void)pump_air_to_send(p, wire);
            }
            pump_tick(p, t);
            (void)pump_poll_mac_notify(p);
            for (auto const& e : drain_events(p)) {
                all.push_back(e);
            }
        }
        S50Exit r;
        r.ev = all;
        r.final_state = p.mac.state;
        expect_one_dwell(r, MacState::s56, 0, "row 1 E39");
        for (auto const& e : all) {
            if (e.turn == TurnEvent::s50_dwell) {
                EXPECT_EQ(e.sd_ms, p.mac.mib.send_duration);
                EXPECT_GE(e.dwell_ms, p.mac.mib.send_duration);
                EXPECT_LE(e.dwell_ms, p.mac.mib.send_duration + 20u);
            }
        }
    }
    // Row 2, E65: NoFramesPending in S50 with Y=2.
    expect_one_dwell(run_s50_exit(p, [](BytePump& q, starcom::ccsds::Tick t) {
                         starcom::ccsds::macOnNoFramesPending(q.mac, t);
                     }, 2),
                     MacState::s56, 2, "row 2 E65");
    // Row 4, E55: NoFramesPending in S50 with X=4.
    expect_one_dwell(run_s50_exit(p, [](BytePump& q, starcom::ccsds::Tick t) {
                         q.mac.x = 4;
                         starcom::ccsds::macOnNoFramesPending(q.mac, t);
                     }),
                     MacState::s54, 0, "row 4 E55");
    // Row 6: token pass limit, caller (E83). Y := 0 before the state change, so y is the Y the contact had.
    expect_one_dwell(run_s50_exit(p, [](BytePump& q, starcom::ccsds::Tick) {
                         q.mac.role = starcom::ccsds::MacRole::caller;
                         q.mac.mib.maximum_failed_token_passes = 3;
                         q.mac.token_fail_n = 3;
                         q.mac.wait_armed = false;
                     }),
                     MacState::s80, 0, "row 6 E83");
    // Row 7: token pass limit, responder (PA4, project step).
    expect_one_dwell(run_s50_exit(p, [](BytePump& q, starcom::ccsds::Tick) {
                         q.mac.mib.maximum_failed_token_passes = 3;
                         q.mac.token_fail_n = 3;
                         q.mac.wait_armed = false;
                     }),
                     MacState::s2, 0, "row 7 PA4");
    // Row 9: E28, SET MODE inactive / a new session.
    expect_one_dwell(run_s50_exit(p, [](BytePump& q, starcom::ccsds::Tick t) {
                         pump_start_session(q, false, t);
                     }),
                     MacState::s2, 0, "row 9 E28");  // the MAC step is S1; the session start goes on to S2
}

// No dwell event while the board stays in S50: E53 (RNMD queued, X := 2),
// E38 (PERSISTENCE set), and active-session macOnHailReceived (J26 removed).
TEST(StarcomBytePump, S50DwellNotLoggedWhileStayingInS50) {
    using starcom::ccsds::MacState;
    static BytePump p{};
    // E53.
    {
        const auto r = run_s50_exit(p, [](BytePump& q, starcom::ccsds::Tick t) {
            q.mac.x = 1;
            starcom::ccsds::macOnNoFramesPending(q.mac, t);
        });
        EXPECT_EQ(r.final_state, MacState::s50);
        EXPECT_EQ(count_turn(r.ev, TurnEvent::s50_dwell), 0u);
        EXPECT_TRUE(p.s50_open);
    }
    // J26 removed: macOnHailReceived while active in S50 stays in S50 (no dwell).
    {
        const auto r = run_s50_exit(p, [](BytePump& q, starcom::ccsds::Tick t) {
            starcom::ccsds::macOnHailReceived(q.mac, t);
        });
        EXPECT_EQ(r.final_state, MacState::s50);
        EXPECT_EQ(count_turn(r.ev, TurnEvent::s50_dwell), 0u);
        EXPECT_TRUE(p.s50_open);
    }
    // E38: tick to the end of Send_Duration with a PLCW owed, so E39 does not pass the token.
    {
        pump_init(p, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
        enter_s50(p);
        (void)drain_events(p);
        const starcom::ccsds::Tick t_enter = p.s50_enter_t;
        bool persisted = false;
        for (starcom::ccsds::Tick t = p.mac.last_now + 10;
             t <= t_enter + p.mac.mib.send_duration + 100 && !persisted; t += 10) {
            p.copp.sys.need_plcw = true;
            pump_tick(p, t);
            (void)pump_poll_mac_notify(p);
            persisted = p.mac.persistence;
        }
        ASSERT_TRUE(persisted);
        EXPECT_EQ(p.mac.state, MacState::s50);
        EXPECT_EQ(count_turn(drain_events(p), TurnEvent::s50_dwell), 0u);
        EXPECT_TRUE(p.s50_open);
    }
}

// 211.0 table 6-14 + 7.3.1 RE3: NEED_PLCW then expedited ACK U-frame.
TEST(StarcomBytePump, PlcwThenExpAckInOneContact) {
    static BytePump vehicle{};
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    enter_s50(vehicle);
    rc::ccsds::CommandAckPayload ack{};
    ack.cmd_id = 400;
    ack.cmd_seq = 0;
    ack.result = 0;
    std::array<std::byte, 64> pkt{};
    const auto n = pump_pack_ack_packet(vehicle, pkt, ack);
    ASSERT_TRUE(n.has_value());
    ASSERT_TRUE(pump_submit_sdu(
                    vehicle, std::span<const std::byte>(pkt.data(), *n), true)
                    .has_value());
    vehicle.copp.sys.need_plcw = true;

    std::array<std::byte, 255> wire{};
    const auto n1 = pump_air_to_send(vehicle, wire);
    ASSERT_TRUE(n1.has_value());
    ASSERT_GT(*n1, 0u);
    const auto pltu1 = starcom::ccsds::decodePltu(
        std::span<const std::byte>(wire.data(), *n1));
    ASSERT_TRUE(pltu1.has_value());
    const auto v31 = starcom::ccsds::decodeV3(pltu1->frame);
    ASSERT_TRUE(v31.has_value());
    EXPECT_TRUE(v31->fields.p_frame);
    EXPECT_FALSE(vehicle.copp.sys.need_plcw);
    EXPECT_TRUE(vehicle.copp.exp_full);

    const auto n2 = pump_air_to_send(vehicle, wire);
    ASSERT_TRUE(n2.has_value());
    ASSERT_GT(*n2, 0u);
    const auto pltu2 = starcom::ccsds::decodePltu(
        std::span<const std::byte>(wire.data(), *n2));
    ASSERT_TRUE(pltu2.has_value());
    const auto v32 = starcom::ccsds::decodeV3(pltu2->frame);
    ASSERT_TRUE(v32.has_value());
    EXPECT_FALSE(v32->fields.p_frame);
    EXPECT_TRUE(v32->fields.qos_expedited);
    EXPECT_EQ(vehicle.copp.fop.v_s, 0u);
    EXPECT_FALSE(vehicle.copp.exp_full);
}

// 211.0 7.3.1 RE3: command ACK is expedited (does not consume V(S)).
TEST(StarcomBytePump, CmdAckIsExpedited) {
    static BytePump vehicle{};
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    enter_s50(vehicle);
    rc::ccsds::CommandAckPayload ack{};
    ack.cmd_id = 400;
    ack.result = 0;
    std::array<std::byte, 64> pkt{};
    const auto n = pump_pack_ack_packet(vehicle, pkt, ack);
    ASSERT_TRUE(n.has_value());
    ASSERT_TRUE(pump_submit_sdu(
                    vehicle, std::span<const std::byte>(pkt.data(), *n), true)
                    .has_value());
    vehicle.copp.sys.need_plcw = false;
    std::array<std::byte, 255> wire{};
    const auto air = pump_air_to_send(vehicle, wire);
    ASSERT_TRUE(air.has_value());
    ASSERT_GT(*air, 0u);
    const auto pltu = starcom::ccsds::decodePltu(
        std::span<const std::byte>(wire.data(), *air));
    ASSERT_TRUE(pltu.has_value());
    const auto v3 = starcom::ccsds::decodeV3(pltu->frame);
    ASSERT_TRUE(v3.has_value());
    EXPECT_TRUE(v3->fields.qos_expedited);
    EXPECT_EQ(vehicle.copp.fop.v_s, 0u);
}

// Expedited nav must not starve FARM NEED_PLCW.
TEST(StarcomBytePump, NavDoesNotStarveFarmPlcw) {
    static BytePump vehicle{};
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    enter_s50(vehicle);
    rc::TelemetryState telem{};
    telem.q_w = 32767;
    std::array<std::byte, 64> pkt{};
    const auto pn = pump_pack_nav_packet(vehicle, pkt, telem);
    ASSERT_TRUE(pn.has_value());
    ASSERT_TRUE(pump_submit_sdu(
                    vehicle, std::span<const std::byte>(pkt.data(), *pn), true)
                    .has_value());
    vehicle.copp.sys.need_plcw = true;

    std::array<std::byte, 255> wire{};
    const auto n = pump_air_to_send(vehicle, wire);
    ASSERT_TRUE(n.has_value());
    ASSERT_GT(*n, 0u);
    const auto pltu = starcom::ccsds::decodePltu(
        std::span<const std::byte>(wire.data(), *n));
    ASSERT_TRUE(pltu.has_value());
    const auto v3 = starcom::ccsds::decodeV3(pltu->frame);
    ASSERT_TRUE(v3.has_value());
    EXPECT_TRUE(v3->fields.p_frame);
    EXPECT_FALSE(vehicle.copp.sys.need_plcw);

    const auto n2 = pump_air_to_send(vehicle, wire);
    ASSERT_TRUE(n2.has_value());
    ASSERT_GT(*n2, 0u);
    const auto pltu2 = starcom::ccsds::decodePltu(
        std::span<const std::byte>(wire.data(), *n2));
    ASSERT_TRUE(pltu2.has_value());
    const auto v32 = starcom::ccsds::decodeV3(pltu2->frame);
    ASSERT_TRUE(v32.has_value());
    EXPECT_FALSE(v32->fields.p_frame);
}

// 211.0 table 6-10 S2: connecting-L TRANSMIT off. Nav in S2 lets the
// caller E37 on vehicle TM while the vehicle never sees hail (E30).
TEST(StarcomBytePump, ConnectingLDoesNotRadiate) {
    static BytePump vehicle{};
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(vehicle, false, 0);
    EXPECT_EQ(vehicle.mac.mode, starcom::ccsds::MacMode::connecting_l);
    EXPECT_FALSE(pump_mac_phy(vehicle).transmit);
    EXPECT_TRUE(pump_mac_phy(vehicle).receive);
    rc::TelemetryState telem{};
    telem.q_w = 32767;
    std::array<std::byte, 64> pkt{};
    const auto pn = pump_pack_nav_packet(vehicle, pkt, telem);
    ASSERT_TRUE(pn.has_value());
    ASSERT_TRUE(pump_submit_sdu(
                    vehicle, std::span<const std::byte>(pkt.data(), *pn), true)
                    .has_value());
    vehicle.copp.sys.need_plcw = true;
    std::array<std::byte, 255> wire{};
    const auto n = pump_air_to_send(vehicle, wire);
    ASSERT_TRUE(n.has_value());
    EXPECT_EQ(*n, 0u);
}

// 211.0 E30: SET TRANSMITTER first (modulation bit7 == PLCW Format ID 1)
// must still hail. Whole-buffer p_frame_is_mac_spdu used to skip it.
TEST(StarcomBytePump, HailSetTxFirstStillE30) {
    static BytePump vehicle{};
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(vehicle, false, 0);
    starcom::ccsds::MacPhyParams phy{};
    phy.encoding = starcom::ccsds::kPhyEncodingBypass;
    phy.modulation = 1;
    std::array<std::byte, 4> spdu{};
    ASSERT_TRUE(starcom::ccsds::encodeSetPhy(
                    std::span<std::byte>(spdu.data(), 2), phy, true)
                    .has_value());
    ASSERT_TRUE(starcom::ccsds::encodeSetPhy(
                    std::span<std::byte>(spdu.data() + 2, 2), phy, false)
                    .has_value());
    starcom::ccsds::V3Fields hdr{};
    hdr.p_frame = true;
    hdr.qos_expedited = true;
    hdr.pcid = rc::starcom_adapt::kSoakPcid;
    hdr.scid = vehicle.local_scid;
    hdr.destination = true;
    std::array<std::byte, 32> frame{};
    const auto vn = starcom::ccsds::encodeV3(frame, hdr, type1_spdu(spdu));
    ASSERT_TRUE(vn.has_value());
    std::array<std::byte, 255> wire{};
    const auto pn = starcom::ccsds::encodePltu(
        wire, std::span<const std::byte>(frame.data(), *vn));
    ASSERT_TRUE(pn.has_value());
    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *pn));
    EXPECT_EQ(pump_poll_mac_notify(vehicle), starcom::ccsds::MacNotify::hail_ok);
    EXPECT_TRUE(pump_mac_phy(vehicle).transmit);
    EXPECT_EQ(vehicle.mac.state, starcom::ccsds::MacState::s51);
}

// dispatch_p_frame_spdu: a chunk whose type is not SET PL / TX / RX /
// CONTROL is skipped. The next chunk still runs. A Type 1 SPDU whose
// Data Field Length runs past the frame (211.0-B-6 3.2.4.2.2) ends the
// walk with nothing consumed.
TEST(StarcomBytePump, DispatchSkipsUnknownChunk) {
    static BytePump vehicle{};
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(vehicle, false, 0);
    const auto state_before = vehicle.mac.state;
    EXPECT_FALSE(pump_mac_phy(vehicle).transmit);

    const std::array<std::byte, 2> one{std::byte{0x02}, std::byte{0x00}};
    starcom::ccsds::V3Fields hdr{};
    hdr.p_frame = true;
    hdr.qos_expedited = true;
    hdr.pcid = rc::starcom_adapt::kSoakPcid;
    hdr.scid = vehicle.local_scid;
    hdr.destination = true;
    std::array<std::byte, 32> frame{};
    auto vn = starcom::ccsds::encodeV3(frame, hdr, one);
    ASSERT_TRUE(vn.has_value());
    std::array<std::byte, 255> wire{};
    auto pn = starcom::ccsds::encodePltu(
        wire, std::span<const std::byte>(frame.data(), *vn));
    ASSERT_TRUE(pn.has_value());
    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *pn));
    EXPECT_NE(pump_poll_mac_notify(vehicle), starcom::ccsds::MacNotify::hail_ok);
    EXPECT_EQ(vehicle.mac.state, state_before);
    EXPECT_FALSE(pump_mac_phy(vehicle).transmit);

    const std::array<std::byte, 2> unknown{std::byte{0x00}, std::byte{0x07}};
    vn = starcom::ccsds::encodeV3(frame, hdr, type1_spdu(unknown));
    ASSERT_TRUE(vn.has_value());
    pn = starcom::ccsds::encodePltu(
        wire, std::span<const std::byte>(frame.data(), *vn));
    ASSERT_TRUE(pn.has_value());
    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *pn));
    EXPECT_NE(pump_poll_mac_notify(vehicle), starcom::ccsds::MacNotify::hail_ok);
    EXPECT_EQ(vehicle.mac.state, state_before);
    EXPECT_FALSE(pump_mac_phy(vehicle).transmit);

    starcom::ccsds::MacPhyParams phy{};
    phy.encoding = starcom::ccsds::kPhyEncodingBypass;
    phy.modulation = 1;
    std::array<std::byte, 4> spdu{};
    spdu[0] = std::byte{0x00};
    spdu[1] = std::byte{0x07};
    ASSERT_TRUE(starcom::ccsds::encodeSetPhy(
                    std::span<std::byte>(spdu.data() + 2, 2), phy, true)
                    .has_value());
    vn = starcom::ccsds::encodeV3(frame, hdr, type1_spdu(spdu));
    ASSERT_TRUE(vn.has_value());
    pn = starcom::ccsds::encodePltu(
        wire, std::span<const std::byte>(frame.data(), *vn));
    ASSERT_TRUE(pn.has_value());
    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *pn));
    EXPECT_EQ(pump_poll_mac_notify(vehicle), starcom::ccsds::MacNotify::hail_ok);
    EXPECT_TRUE(pump_mac_phy(vehicle).transmit);
    EXPECT_EQ(vehicle.mac.state, starcom::ccsds::MacState::s51);
}

TEST(StarcomBytePump, HailCatalogInS61IsE69) {
    static BytePump vehicle{};
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(vehicle, false, 0);
    starcom::ccsds::macOnHailReceived(vehicle.mac, 1);
    ASSERT_EQ(pump_poll_mac_notify(vehicle), starcom::ccsds::MacNotify::hail_ok);
    const starcom::ccsds::Tick t_end =
        vehicle.mac.mib.send_duration + 200;
    for (starcom::ccsds::Tick t = 10; t <= t_end; t += 10) {
        pump_tick(vehicle, t);
        std::array<std::byte, 255> dump{};
        (void)pump_air_to_send(vehicle, dump);
        if (pump_mac_phy(vehicle).receive) {
            break;
        }
    }
    ASSERT_TRUE(pump_mac_phy(vehicle).receive);
    std::array<std::byte, 2> pl{};
    ASSERT_TRUE(starcom::ccsds::encodeSetPlExt(
                    pl, rc::starcom_adapt::pump_comm_value_for_catalog(
                            rc::starcom_adapt::pump_hail_catalog_idx(vehicle))
                            .pl_tx)
                    .has_value());
    starcom::ccsds::V3Fields hdr{};
    hdr.p_frame = true;
    hdr.qos_expedited = true;
    hdr.pcid = rc::starcom_adapt::kSoakPcid;
    hdr.scid = vehicle.local_scid;
    hdr.destination = true;
    std::array<std::byte, 32> frame{};
    const auto vn = starcom::ccsds::encodeV3(frame, hdr, type1_spdu(pl));
    ASSERT_TRUE(vn.has_value());
    std::array<std::byte, 255> wire{};
    const auto pn = starcom::ccsds::encodePltu(
        wire, std::span<const std::byte>(frame.data(), *vn));
    ASSERT_TRUE(pn.has_value());
    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *pn));
    // R-37: E47 (S62 to S61) runs before dispatch (211.0 table 6-10). The
    // state decides, not the preset (211.0-B-6 6.3.3.2.1, 6.3.3.1.3; Duke
    // 2026-11-28): in S61 the directives are table 6-11 E69, even for the
    // hail preset (the boot default, ruling HC1). Book E69 keeps Y=0 and no echo.
    EXPECT_NE(pump_poll_mac_notify(vehicle), starcom::ccsds::MacNotify::hail_ok);
    EXPECT_TRUE(vehicle.remote_apply_now);
    EXPECT_EQ(vehicle.mac.y, 0u);
    EXPECT_EQ(vehicle.mac.state, starcom::ccsds::MacState::s51);
}

// After a new session start (pump_init + pump_start_session, as at
// power-on), the responder is in S2. A radio settings change keeps the
// session (W6). The first
// boot-catalog hail (HC1, catalog idx of the hail preset) is Table
// 6-10 E30, not Table 6-11 E69.
TEST(StarcomBytePump, HailCatalogInS2AfterPhyReinitIsE30) {
    static BytePump vehicle{};
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(vehicle, false, 0);
    starcom::ccsds::macOnHailReceived(vehicle.mac, 1);
    ASSERT_EQ(pump_poll_mac_notify(vehicle), starcom::ccsds::MacNotify::hail_ok);

    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(vehicle, false, 0);
    ASSERT_EQ(vehicle.mac.state, starcom::ccsds::MacState::s2);
    ASSERT_EQ(vehicle.mac.mode, starcom::ccsds::MacMode::connecting_l);
    EXPECT_FALSE(vehicle.remote_apply_now);
    EXPECT_EQ(vehicle.mac.y, 0u);

    const auto hail_idx = rc::starcom_adapt::pump_hail_catalog_idx(vehicle);
    EXPECT_EQ(hail_idx, rc::starcom_adapt::prox::kHailingCatalogIdx);
    std::array<std::byte, 2> pl{};
    ASSERT_TRUE(starcom::ccsds::encodeSetPlExt(
                    pl, rc::starcom_adapt::pump_comm_value_for_catalog(hail_idx)
                            .pl_tx)
                    .has_value());
    starcom::ccsds::V3Fields hdr{};
    hdr.p_frame = true;
    hdr.qos_expedited = true;
    hdr.pcid = rc::starcom_adapt::kSoakPcid;
    hdr.scid = vehicle.local_scid;
    hdr.destination = true;
    std::array<std::byte, 32> frame{};
    const auto vn = starcom::ccsds::encodeV3(frame, hdr, type1_spdu(pl));
    ASSERT_TRUE(vn.has_value());
    std::array<std::byte, 255> wire{};
    const auto pn = starcom::ccsds::encodePltu(
        wire, std::span<const std::byte>(frame.data(), *vn));
    ASSERT_TRUE(pn.has_value());
    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *pn));
    EXPECT_EQ(pump_poll_mac_notify(vehicle), starcom::ccsds::MacNotify::hail_ok);
    EXPECT_FALSE(vehicle.remote_apply_now);
    EXPECT_NE(vehicle.mac.y, 2u);
    EXPECT_EQ(vehicle.mac.state, starcom::ccsds::MacState::s51);
    EXPECT_TRUE(pump_mac_phy(vehicle).transmit);
}

TEST(StarcomBytePump, ConnectingTDoesNotLeakSeq) {
    static BytePump station{};
    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    pump_start_session(station, true, 0);
    std::array<std::byte, 64> cmd{};
    const auto cn = pump_pack_cmd_packet(station, cmd, rc::CmdSduFields{400, 1, {1.0F, 0.0F, 0.0F, 0.0F, 0.0F}});
    ASSERT_TRUE(cn.has_value());
    ASSERT_TRUE(pump_submit_sdu(
                    station, std::span<const std::byte>(cmd.data(), *cn), false)
                    .has_value());
    std::array<std::byte, 255> wire{};
    const auto n = pump_air_to_send(station, wire);
    ASSERT_TRUE(n.has_value());
    EXPECT_EQ(*n, 0u);
    pump_tick(station, rc::starcom_adapt::kCarrierOnlyMs);
    pump_tick(station, rc::starcom_adapt::kCarrierOnlyMs +
                          rc::starcom_adapt::kAcquisitionIdleMs);
    const auto hail = pump_air_to_send(station, wire);
    ASSERT_TRUE(hail.has_value());
    ASSERT_GT(*hail, 0u);
    const auto pltu = starcom::ccsds::decodePltu(
        std::span<const std::byte>(wire.data(), *hail));
    ASSERT_TRUE(pltu.has_value());
    const auto v3 = starcom::ccsds::decodeV3(pltu->frame);
    ASSERT_TRUE(v3.has_value());
    EXPECT_TRUE(v3->fields.p_frame);
}

TEST(StarcomBytePump, MacHalfDuplexHailFifo) {
    static BytePump station{};
    static BytePump vehicle{};
    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(station, true, 0);
    pump_start_session(vehicle, false, 0);

    EXPECT_TRUE(pump_mac_phy(station).transmit);
    EXPECT_FALSE(pump_mac_phy(station).receive);
    EXPECT_TRUE(pump_mac_phy(vehicle).receive);
    EXPECT_FALSE(pump_mac_phy(vehicle).transmit);
    EXPECT_EQ(pump_fifo_source(station),
              starcom::ccsds::MacFifoSource::carrier_only);
    EXPECT_EQ(pump_fifo_source(vehicle), starcom::ccsds::MacFifoSource::none);

    pump_tick(station, rc::starcom_adapt::kCarrierOnlyMs);
    pump_tick(station, rc::starcom_adapt::kCarrierOnlyMs +
                          rc::starcom_adapt::kAcquisitionIdleMs);
    EXPECT_EQ(pump_fifo_source(station), starcom::ccsds::MacFifoSource::spdu);

    std::array<std::byte, 255> wire{};
    const auto n = pump_air_to_send(station, wire);
    ASSERT_TRUE(n.has_value());
    ASSERT_GT(*n, 0u);
    EXPECT_EQ(station.mac.mac_queue_len, 0u);
    EXPECT_FALSE(station.mac.mac_frame_pending);
    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *n));
    EXPECT_EQ(pump_poll_mac_notify(vehicle), starcom::ccsds::MacNotify::hail_ok);
    EXPECT_TRUE(pump_mac_phy(vehicle).transmit);
    EXPECT_FALSE(pump_mac_phy(vehicle).receive);
}

// 211.0 Fig 3-5 Format ID 1 is PLCW. V(R)=1 in octet[1] looks like Annex B
// SET CONTROL type 001 and must not E49 or skip FOP.
TEST(StarcomBytePump, FormatId1PlcwIsNotSetControl) {
    static BytePump station{};
    static BytePump vehicle{};
    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(station, true, 0);
    pump_start_session(vehicle, false, 0);
    pump_tick(station, rc::starcom_adapt::kCarrierOnlyMs);
    pump_tick(station, rc::starcom_adapt::kCarrierOnlyMs +
                          rc::starcom_adapt::kAcquisitionIdleMs);
    std::array<std::byte, 255> wire{};
    const auto hail = pump_air_to_send(station, wire);
    ASSERT_TRUE(hail.has_value());
    ASSERT_GT(*hail, 0u);
    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *hail));
    ASSERT_EQ(pump_poll_mac_notify(vehicle), starcom::ccsds::MacNotify::hail_ok);
    const starcom::ccsds::Tick t_end =
        vehicle.mac.mib.send_duration + 200;
    for (starcom::ccsds::Tick t = 30; t <= t_end; t += 10) {
        pump_tick(vehicle, t);
        (void)pump_air_to_send(vehicle, wire);
        const auto phy = pump_mac_phy(vehicle);
        if (phy.receive && !phy.transmit) {
            break;
        }
    }
    ASSERT_TRUE(pump_mac_phy(vehicle).receive);
    ASSERT_FALSE(pump_mac_phy(vehicle).transmit);
    vehicle.copp.fop.v_s = 1;
    vehicle.copp.fop.vv_s = 1;

    starcom::ccsds::Plcw16 plcw{};
    plcw.report_value = 1;
    std::array<std::byte, 2> raw{};
    ASSERT_TRUE(starcom::ccsds::encodePlcw(raw, plcw).has_value());
    starcom::ccsds::V3Fields hdr{};
    hdr.p_frame = true;
    hdr.qos_expedited = true;
    hdr.pcid = rc::starcom_adapt::kSoakPcid;
    hdr.scid = vehicle.local_scid;
    hdr.destination = true;
    std::array<std::byte, 32> frame{};
    const auto vn = starcom::ccsds::encodeV3(frame, hdr, raw);
    ASSERT_TRUE(vn.has_value());
    const auto pn = starcom::ccsds::encodePltu(
        wire, std::span<const std::byte>(frame.data(), *vn));
    ASSERT_TRUE(pn.has_value());
    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *pn));
    EXPECT_TRUE(vehicle.copp.fop.plcw_heard);
    EXPECT_EQ(vehicle.copp.fop.n_r, 1u);
    EXPECT_NE(vehicle.mac.state, starcom::ccsds::MacState::s51);

    vehicle.copp.fop.v_s = 2;
    vehicle.copp.fop.vv_s = 2;
    plcw.report_value = 2;
    ASSERT_TRUE(starcom::ccsds::encodePlcw(raw, plcw).has_value());
    const auto vn2 = starcom::ccsds::encodeV3(frame, hdr, raw);
    ASSERT_TRUE(vn2.has_value());
    const auto pn2 = starcom::ccsds::encodePltu(
        wire, std::span<const std::byte>(frame.data(), *vn2));
    ASSERT_TRUE(pn2.has_value());
    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *pn2));
    EXPECT_EQ(vehicle.copp.fop.n_r, 2u);
    EXPECT_NE(vehicle.mac.state, starcom::ccsds::MacState::s51);
}

TEST(StarcomBytePump, HailLifetimeZeroKeepsCalling) {
    static BytePump station{};
    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    pump_start_session(station, true, 0);
    for (starcom::ccsds::Tick t = 20; t <= 5000; t += 20) {
        pump_tick(station, t);
        (void)pump_poll_mac_notify(station);
    }
    EXPECT_NE(station.mac.state, starcom::ccsds::MacState::s1);
    EXPECT_NE(pump_poll_mac_notify(station), starcom::ccsds::MacNotify::hail_fail);
}

TEST(StarcomBytePump, HailThenNavReachesStation) {
    static BytePump station{};
    static BytePump vehicle{};
    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(station, true, 0);
    pump_start_session(vehicle, false, 0);

    rc::TelemetryState telem{};
    telem.q_w = 32767;
    std::array<std::byte, 255> stn_wire{};
    std::array<std::byte, 255> veh_wire{};
    int vehicle_air = 0;
    int station_rx = 0;
    bool saw_receive = false;

    for (starcom::ccsds::Tick t = 10; t <= 2000; t += 10) {
        pump_tick(station, t);
        pump_tick(vehicle, t);
        (void)pump_poll_mac_notify(station);
        (void)pump_poll_mac_notify(vehicle);

        if ((t % 100) == 0) {
            std::array<std::byte, 64> pkt{};
            const auto pn = pump_pack_nav_packet(vehicle, pkt, telem);
            ASSERT_TRUE(pn.has_value());
            (void)pump_submit_sdu(
                vehicle, std::span<const std::byte>(pkt.data(), *pn), true);
        }

        const auto sn = pump_air_to_send(station, stn_wire);
        const auto vn = pump_air_to_send(vehicle, veh_wire);
        const bool stn_tx = sn.has_value() && *sn > 0;
        const bool veh_tx = vn.has_value() && *vn > 0;
        if (veh_tx) {
            ++vehicle_air;
        }
        if (stn_tx && veh_tx) {
            continue;
        }
        if (stn_tx && !veh_tx) {
            pump_handle_air(
                vehicle, std::span<const std::byte>(stn_wire.data(), *sn));
            (void)pump_poll_mac_notify(vehicle);
        }
        if (veh_tx && !stn_tx) {
            pump_handle_air(
                station, std::span<const std::byte>(veh_wire.data(), *vn));
            (void)pump_poll_mac_notify(station);
            ++station_rx;
        }
        const auto vphy = pump_mac_phy(vehicle);
        if (vehicle.mac.mode == starcom::ccsds::MacMode::active &&
            vphy.receive && !vphy.transmit) {
            saw_receive = true;
        }
    }
    EXPECT_GT(vehicle_air, 2);
    EXPECT_GT(station_rx, 0);
    EXPECT_TRUE(saw_receive);
}

// 211.0 6.2.4.17–18 / table 6-12 E38–E43: after hail, Send_Duration then
// Receive_Duration. Vehicle must stop radiating so the station seq AD fits.
TEST(StarcomBytePump, HalfDuplexReceiveWindowAfterSendDuration) {
    static BytePump vehicle{};
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(vehicle, false, 0);
    starcom::ccsds::macOnHailReceived(vehicle.mac, 1);
    EXPECT_EQ(pump_poll_mac_notify(vehicle), starcom::ccsds::MacNotify::hail_ok);

    rc::TelemetryState telem{};
    telem.q_w = 32767;
    std::array<std::byte, 64> pkt{};
    const auto pn = pump_pack_nav_packet(vehicle, pkt, telem);
    ASSERT_TRUE(pn.has_value());
    std::array<std::byte, 255> wire{};
    bool saw_receive = false;
    const starcom::ccsds::Tick t_end =
        vehicle.mac.mib.send_duration + 200;
    for (starcom::ccsds::Tick t = 10; t <= t_end; t += 10) {
        (void)pump_submit_sdu(
            vehicle, std::span<const std::byte>(pkt.data(), *pn), true);
        pump_tick(vehicle, t);
        (void)pump_poll_mac_notify(vehicle);
        const auto phy = pump_mac_phy(vehicle);
        const auto n = pump_air_to_send(vehicle, wire);
        const bool aired = n.has_value() && *n > 0;
        if (vehicle.mac.mode == starcom::ccsds::MacMode::active &&
            phy.receive && !phy.transmit) {
            EXPECT_FALSE(aired);
            saw_receive = true;
            break;
        }
    }
    EXPECT_TRUE(saw_receive);
    EXPECT_EQ(vehicle.mac.state, starcom::ccsds::MacState::s62);
}

// 211.0 table 6-10: E47 (S62→S61) before E49. A SET CONTROL pass that is
// the first frame still hands the token off.
TEST(StarcomBytePump, TokenInS62IsE49) {
    static BytePump vehicle{};
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(vehicle, false, 0);
    starcom::ccsds::macOnHailReceived(vehicle.mac, 1);
    ASSERT_EQ(pump_poll_mac_notify(vehicle), starcom::ccsds::MacNotify::hail_ok);
    const starcom::ccsds::Tick t_end =
        vehicle.mac.mib.send_duration + 200;
    for (starcom::ccsds::Tick t = 10; t <= t_end; t += 10) {
        pump_tick(vehicle, t);
        std::array<std::byte, 255> dump{};
        (void)pump_air_to_send(vehicle, dump);
        if (pump_mac_phy(vehicle).receive &&
            vehicle.mac.state == starcom::ccsds::MacState::s62) {
            break;
        }
    }
    ASSERT_EQ(vehicle.mac.state, starcom::ccsds::MacState::s62);

    starcom::ccsds::MacControlParams ctl{};
    ctl.pass = true;
    std::array<std::byte, 2> spdu{};
    ASSERT_TRUE(starcom::ccsds::encodeSetControl(spdu, ctl).has_value());
    starcom::ccsds::V3Fields hdr{};
    hdr.p_frame = true;
    hdr.qos_expedited = true;
    hdr.pcid = rc::starcom_adapt::kSoakPcid;
    hdr.scid = vehicle.local_scid;
    hdr.destination = true;
    std::array<std::byte, 32> frame{};
    const auto vn = starcom::ccsds::encodeV3(frame, hdr, type1_spdu(spdu));
    ASSERT_TRUE(vn.has_value());
    std::array<std::byte, 255> wire{};
    const auto pn = starcom::ccsds::encodePltu(
        wire, std::span<const std::byte>(frame.data(), *vn));
    ASSERT_TRUE(pn.has_value());
    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *pn));
    EXPECT_EQ(vehicle.mac.state, starcom::ccsds::MacState::s51);
    EXPECT_TRUE(pump_mac_phy(vehicle).transmit);
    EXPECT_FALSE(pump_mac_phy(vehicle).receive);
}

// 211.0 6.3.2.3: FIFO empty after the PHY has the bits. E43 must not
// open receive while the token is still on the air.
TEST(StarcomBytePump, DeferredFifoEmptyHoldsUntilComplete) {
    static BytePump vehicle{};
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    vehicle.defer_spdu_fifo_empty = true;
    pump_start_session(vehicle, false, 0);
    starcom::ccsds::macOnHailReceived(vehicle.mac, 1);
    ASSERT_EQ(pump_poll_mac_notify(vehicle), starcom::ccsds::MacNotify::hail_ok);
    std::array<std::byte, 255> wire{};
    bool posted_spdu = false;
    const starcom::ccsds::Tick t_end =
        vehicle.mac.mib.send_duration + 200;
    for (starcom::ccsds::Tick t = 10; t <= t_end; t += 10) {
        pump_tick(vehicle, t);
        (void)pump_poll_mac_notify(vehicle);
        const auto n = pump_air_to_send(vehicle, wire);
        if (n.has_value() && *n > 0 && vehicle.spdu_on_air) {
            posted_spdu = true;
            EXPECT_EQ(vehicle.mac.state, starcom::ccsds::MacState::s56);
            EXPECT_TRUE(pump_mac_phy(vehicle).transmit);
            pump_tick(vehicle, t + 5);
            EXPECT_EQ(vehicle.mac.state, starcom::ccsds::MacState::s56);
            pump_spdu_air_complete(vehicle, t + 5);
            EXPECT_EQ(vehicle.mac.state, starcom::ccsds::MacState::s58);
            break;
        } else if (n.has_value() && *n > 0) {
            pump_spdu_air_complete(vehicle, t);
        } else {
            /* idle tick */
        }
    }
    EXPECT_TRUE(posted_spdu);
}

// 211.0 table 6-12 E39–E49: SET CONTROL token, then station seq AD.
TEST(StarcomBytePump, TokenPassThenStationSeqAd) {
    static BytePump station{};
    static BytePump vehicle{};
    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(station, true, 0);
    pump_start_session(vehicle, false, 0);

    rc::TelemetryState telem{};
    telem.q_w = 32767;
    std::array<std::byte, 64> cmd{};
    const auto cn = pump_pack_cmd_packet(station, cmd, rc::CmdSduFields{400, 1, {1.0F, 0.0F, 0.0F, 0.0F, 0.0F}});
    ASSERT_TRUE(cn.has_value());
    bool cmd_queued = false;
    bool saw_token = false;
    bool station_send = false;
    bool farm_ok = false;
    std::array<std::byte, 255> stn_wire{};
    std::array<std::byte, 255> veh_wire{};

    const auto p_frame_type = [](std::span<const std::byte> octets)
        -> std::uint8_t {
        const auto pltu = starcom::ccsds::decodePltu(octets);
        if (!pltu) {
            return 0xFF;
        }
        const auto v3 = starcom::ccsds::decodeV3(pltu->frame);
        if (!v3 || !v3->fields.p_frame) {
            return 0xFF;
        }
        // The first directive of a Type 1 SPDU (211.0-B-6 3.2.4.4.2).
        std::size_t pos = 0;
        const auto s = starcom::ccsds::nextSpdu(v3->data, pos);
        if (!s || s->kind != starcom::ccsds::SpduKind::type1 ||
            s->body.size() < 2) {
            return 0xFF;
        }
        return starcom::ccsds::spduDirectiveType(s->body.subspan(0, 2));
    };

    for (starcom::ccsds::Tick t = 10; t <= 2500; t += 10) {
        pump_tick(station, t);
        pump_tick(vehicle, t);
        (void)pump_poll_mac_notify(station);
        (void)pump_poll_mac_notify(vehicle);

        if (!cmd_queued && station.mac.mode == starcom::ccsds::MacMode::active) {
            ASSERT_TRUE(pump_submit_sdu(
                            station,
                            std::span<const std::byte>(cmd.data(), *cn), false)
                            .has_value());
            cmd_queued = true;
        }
        if ((t % 100) == 0) {
            std::array<std::byte, 64> pkt{};
            const auto pn = pump_pack_nav_packet(vehicle, pkt, telem);
            ASSERT_TRUE(pn.has_value());
            (void)pump_submit_sdu(
                vehicle, std::span<const std::byte>(pkt.data(), *pn), true);
        }

        const auto sn = pump_air_to_send(station, stn_wire);
        const auto vn = pump_air_to_send(vehicle, veh_wire);
        const bool stn_tx = sn.has_value() && *sn > 0;
        const bool veh_tx = vn.has_value() && *vn > 0;
        if (stn_tx && veh_tx) {
            continue;
        }
        if (veh_tx && !stn_tx) {
            if (p_frame_type(std::span<const std::byte>(veh_wire.data(), *vn)) ==
                starcom::ccsds::kSetControlDirectiveType) {
                saw_token = true;
            }
            pump_handle_air(
                station, std::span<const std::byte>(veh_wire.data(), *vn));
            (void)pump_poll_mac_notify(station);
        }
        if (stn_tx && !veh_tx) {
            pump_handle_air(
                vehicle, std::span<const std::byte>(stn_wire.data(), *sn));
            (void)pump_poll_mac_notify(vehicle);
            if (vehicle.copp.farm.v_r == 1u) {
                farm_ok = true;
                break;
            }
        }
        const auto sphy = pump_mac_phy(station);
        if (station.mac.mode == starcom::ccsds::MacMode::active &&
            sphy.transmit) {
            station_send = true;
        }
    }
    EXPECT_TRUE(saw_token);
    EXPECT_TRUE(station_send);
    EXPECT_TRUE(farm_ok);
    EXPECT_EQ(vehicle.copp.farm.v_r, 1u);
}

// Ruling HC1 (Nathan + Duke, 2026-11-28; 211.0-B-6 Annex C, Table 6-10 E83, 6.2.4.15; 211.1-B-4 3.3.2.3 Note 2): the
// hailing channel and rate are the boot default, one value with no fallback index. The row is a compile-time fact
// (prox_config.h static_assert); this test checks that it is the row of kDefaultRocketRadioConfig, that the MAC holds
// it as its hail value, and that the PA1 / E83 return value is the same one.
TEST(StarcomBytePump, HailRowIsTheDefaultConfigRow) {
    const auto& d = rc::kDefaultRocketRadioConfig;
    constexpr std::uint8_t idx = rc::starcom_adapt::prox::kHailingCatalogIdx;
    static_assert(idx < rc::kRadioConfigTableSize);
    const auto& row = rc::kRadioConfigTable[idx];
    EXPECT_EQ(row.bw_khz, d.bandwidth_khz);
    EXPECT_EQ(row.nav_rate_hz, d.nav_rate_hz);
    EXPECT_EQ(row.sf, d.spreading_factor);
    EXPECT_EQ(row.cr, d.coding_rate);
    EXPECT_EQ(row.power_dbm, d.power_dbm);
    EXPECT_EQ(idx, rc::radio_config_catalog_index(d.bandwidth_khz, d.nav_rate_hz, d.spreading_factor,
                                                  d.coding_rate, d.power_dbm));
    EXPECT_EQ(idx, 2u);  // 250 kHz, SF7, CR 4/5, 10 Hz, 2 dBm today

    // Boot: both roles hold that row as the one hail value.
    static BytePump veh{};
    static BytePump stn{};
    pump_init(veh, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_init(stn, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    for (BytePump* p : {&veh, &stn}) {
        EXPECT_EQ(pump_hail_catalog_idx(*p), idx);
        EXPECT_TRUE(p->mac.hail_cv.has_pl_tx);
        EXPECT_EQ(pump_catalog_from_pl(p->mac.hail_cv.pl_tx), idx);
    }

    // The return after an aborted change (PA1 / E83) is that same row, whatever the pending change was.
    veh.pending_catalog_idx = 3;
    veh.pending_catalog_valid = true;
    pump_cancel_comm_change(veh);
    EXPECT_EQ(pump_hail_catalog_idx(veh), idx);
    EXPECT_EQ(pump_catalog_from_pl(veh.mac.hail_cv.pl_tx), idx);
}

TEST(StarcomBytePump, CommChangeCatalogToA) {
    EXPECT_FALSE(pump_catalog_fits(1));  // 125/10 SF7
    EXPECT_TRUE(pump_catalog_fits(2));   // 250/10
    EXPECT_TRUE(pump_catalog_fits(3));   // 500/10
    EXPECT_TRUE(pump_catalog_fits(6));   // 500/10 SF8
    EXPECT_TRUE(pump_catalog_fits(7));   // 500/5 SF9
    EXPECT_EQ(rc::radio_config_next_fit(0), 2u);  // skip leftover 125/10
    EXPECT_EQ(rc::radio_config_next_fit(1), 2u);
    EXPECT_EQ(rc::radio_config_next_fit(5), 6u);  // 250/5 -> 500/10 SF8
    EXPECT_EQ(rc::radio_config_next_fit(6), 7u);  // 500/10 SF8 -> 500/5 SF9
    EXPECT_EQ(rc::radio_config_next_fit(7), 0u);  // wrap to 125/5
    static BytePump p{};
    pump_init(p, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    EXPECT_EQ(pump_hail_catalog_idx(p), 2u);
    EXPECT_FALSE(pump_begin_comm_change(p, 1, 0));
    const auto cv = pump_comm_value_for_catalog(3);
    EXPECT_TRUE(cv.has_pl_tx);
    EXPECT_EQ(pump_catalog_from_pl(cv.pl_tx), 3u);
}

TEST(StarcomBytePump, CommChangeApplyRxAfterHail) {
    static BytePump station{};
    static BytePump vehicle{};
    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(station, true, 0);
    pump_start_session(vehicle, false, 0);
    pump_tick(station, rc::starcom_adapt::kCarrierOnlyMs);
    pump_tick(station, rc::starcom_adapt::kCarrierOnlyMs +
                          rc::starcom_adapt::kAcquisitionIdleMs);
    std::array<std::byte, 255> wire{};
    const auto n = pump_air_to_send(station, wire);
    ASSERT_TRUE(n.has_value());
    ASSERT_GT(*n, 0u);
    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *n));
    ASSERT_EQ(pump_poll_mac_notify(vehicle), starcom::ccsds::MacNotify::hail_ok);
    pump_tick(vehicle, 30);
    pump_tick(vehicle, 40 + kExtraAcqMs);
    EXPECT_TRUE(pump_begin_comm_change(vehicle, 3, 40 + kExtraAcqMs));
    EXPECT_EQ(pump_poll_mac_notify(vehicle),
              starcom::ccsds::MacNotify::comm_change_apply_rx);
    EXPECT_TRUE(vehicle.pending_catalog_valid);
    EXPECT_EQ(vehicle.pending_catalog_idx, 3u);
    // R-55 / X108: owed PLCW from session start leaves first before E66 ends S56.
    std::array<std::byte, 255> plcw_wire{};
    const auto plcw = pump_air_to_send(vehicle, plcw_wire);
    ASSERT_TRUE(plcw.has_value());
    ASSERT_GT(*plcw, 0u);
    EXPECT_EQ(vehicle.mac.state, starcom::ccsds::MacState::s56);
    const auto hop = pump_air_to_send(vehicle, wire);
    ASSERT_TRUE(hop.has_value());
    ASSERT_GT(*hop, 0u);
    EXPECT_EQ(vehicle.mac.state, starcom::ccsds::MacState::s58);
    pump_tick(vehicle, 50 + kExtraAcqMs);
    EXPECT_EQ(vehicle.mac.state, starcom::ccsds::MacState::s62);
    EXPECT_TRUE(vehicle.pending_catalog_valid);

    // Any valid peer frame (here a PLCW from station) on the new RX confirms E68 without echo.
    std::array<std::byte, 255> peer_plcw{};
    const auto peer_n = starcom::ccsds::coppBytesToSend(
        station.copp, peer_plcw, starcom::ccsds::CoppOutput::plcw);
    ASSERT_TRUE(peer_n.has_value() && *peer_n > 0u);
    pump_handle_air(vehicle, std::span<const std::byte>(peer_plcw.data(), *peer_n));
    EXPECT_FALSE(vehicle.remote_apply_now);
    EXPECT_TRUE(vehicle.local_comm_change);
    EXPECT_EQ(vehicle.mac.y, 0);
    EXPECT_EQ(vehicle.mac.state, starcom::ccsds::MacState::s60);
    EXPECT_EQ(pump_poll_mac_notify(vehicle), starcom::ccsds::MacNotify::comm_change_ok);
}

// 211.0-B-6 Table 6-11 E69 + E68 without echo: responder applies immediately at
// E69, does not echo COMM_CHANGE, and its next frame (PLCW) confirms E68.
TEST(StarcomBytePump, CommChangeNoEchoAnyValidFrameConfirmsE68) {
    static BytePump station{};
    static BytePump vehicle{};
    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(station, true, 0);
    pump_start_session(vehicle, false, 0);
    pump_tick(station, rc::starcom_adapt::kCarrierOnlyMs);
    pump_tick(station, rc::starcom_adapt::kCarrierOnlyMs +
                          rc::starcom_adapt::kAcquisitionIdleMs);
    std::array<std::byte, 255> wire{};
    const auto hail = pump_air_to_send(station, wire);
    ASSERT_TRUE(hail.has_value());
    ASSERT_GT(*hail, 0u);
    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *hail));
    ASSERT_EQ(pump_poll_mac_notify(vehicle), starcom::ccsds::MacNotify::hail_ok);
    pump_tick(station, 30 + kExtraAcqMs);
    ASSERT_EQ(station.mac.state, starcom::ccsds::MacState::s36);
    starcom::ccsds::macOnValidFrame(station.mac, 30 + kExtraAcqMs);
    ASSERT_EQ(station.mac.state, starcom::ccsds::MacState::s60);
    pump_tick(vehicle, 30);
    pump_tick(vehicle, 40 + kExtraAcqMs);
    ASSERT_EQ(vehicle.mac.state, starcom::ccsds::MacState::s50);

    EXPECT_TRUE(pump_begin_comm_change(vehicle, 3, 40 + kExtraAcqMs));
    // R-55 / X108: owed PLCW from session start leaves first before E66 ends S56.
    const auto init_plcw = pump_air_to_send(vehicle, wire);
    ASSERT_TRUE(init_plcw.has_value());
    ASSERT_GT(*init_plcw, 0u);
    EXPECT_EQ(vehicle.mac.state, starcom::ccsds::MacState::s56);
    const auto hop = pump_air_to_send(vehicle, wire);
    ASSERT_TRUE(hop.has_value());
    ASSERT_GT(*hop, 0u);
    pump_tick(vehicle, 50 + kExtraAcqMs);
    EXPECT_EQ(vehicle.mac.state, starcom::ccsds::MacState::s62);
    EXPECT_TRUE(vehicle.local_comm_change);

    pump_handle_air(station, std::span<const std::byte>(wire.data(), *hop));
    EXPECT_TRUE(station.remote_apply_now);
    EXPECT_FALSE(station.local_comm_change);
    EXPECT_EQ(station.pending_catalog_idx, 3u);
    EXPECT_EQ(station.mac.state, starcom::ccsds::MacState::s51);
    EXPECT_EQ(station.mac.y, 0);

    pump_tick(station, 60 + kExtraAcqMs);
    pump_tick(station, 70 + 2 * kExtraAcqMs);
    EXPECT_EQ(station.mac.state, starcom::ccsds::MacState::s50);
    const auto plcw = pump_air_to_send(station, wire);
    ASSERT_TRUE(plcw.has_value());
    ASSERT_GT(*plcw, 0u);

    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *plcw));
    EXPECT_FALSE(vehicle.remote_apply_now);
    EXPECT_EQ(vehicle.mac.state, starcom::ccsds::MacState::s60);
    EXPECT_EQ(vehicle.mac.y, 0);
    EXPECT_EQ(pump_poll_mac_notify(vehicle), starcom::ccsds::MacNotify::comm_change_ok);
}

// Jam reset: station COP-P/MAC reinit. Vehicle must emit PLCW without a USB POR
// (expedited nav used to starve FARM need_plcw; MAC interval never armed).
TEST(StarcomBytePump, StationReinitLocksOnVehiclePlcw) {
    static BytePump station{};
    static BytePump vehicle{};
    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(station, true, 0);
    pump_start_session(vehicle, false, 0);
    pump_tick(station, rc::starcom_adapt::kCarrierOnlyMs);
    pump_tick(station, rc::starcom_adapt::kCarrierOnlyMs +
                          rc::starcom_adapt::kAcquisitionIdleMs);
    std::array<std::byte, 255> wire{};
    const auto hail = pump_air_to_send(station, wire);
    ASSERT_TRUE(hail.has_value());
    ASSERT_GT(*hail, 0u);
    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *hail));
    ASSERT_EQ(pump_poll_mac_notify(vehicle), starcom::ccsds::MacNotify::hail_ok);
    pump_tick(vehicle, 30);
    pump_tick(vehicle, 40 + kExtraAcqMs);

    rc::TelemetryState telem{};
    telem.q_w = 32767;
    std::array<std::byte, 64> pkt{};
    const auto pn = pump_pack_nav_packet(vehicle, pkt, telem);
    ASSERT_TRUE(pn.has_value());
    ASSERT_TRUE(pump_submit_sdu(
                    vehicle, std::span<const std::byte>(pkt.data(), *pn), true)
                    .has_value());
    const auto nav = pump_air_to_send(vehicle, wire);
    ASSERT_TRUE(nav.has_value());
    ASSERT_GT(*nav, 0u);
    pump_handle_air(station, std::span<const std::byte>(wire.data(), *nav));

    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    EXPECT_FALSE(station.copp.fop.plcw_heard);

    int plcw_rx = 0;
    for (starcom::ccsds::Tick t = 50 + kExtraAcqMs; t <= 1600; t += 10) {
        pump_tick(vehicle, t);
        (void)pump_poll_mac_notify(vehicle);
        (void)pump_submit_sdu(
            vehicle, std::span<const std::byte>(pkt.data(), *pn), true);
        const auto phy = pump_mac_phy(vehicle);
        if (phy.transmit && !vehicle.mac.persistence) {
            vehicle.copp.sys.need_plcw = true;
        }
        std::array<std::byte, 255> vwire{};
        const auto vn = pump_air_to_send(vehicle, vwire);
        if (vn.has_value() && *vn > 0) {
            pump_handle_air(
                station, std::span<const std::byte>(vwire.data(), *vn));
            ++plcw_rx;
            if (station.copp.fop.plcw_heard) {
                break;
            }
        }
    }
    EXPECT_GT(plcw_rx, 0);
    EXPECT_TRUE(station.copp.fop.plcw_heard);
}

// Seq AD after lock must advance FARM V(R) via pump_handle_air.
TEST(StarcomBytePump, FarmSeqCmdAfterLockViaHandleAir) {
    static BytePump station{};
    static BytePump vehicle{};
    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    enter_s50(station);
    enter_s50(vehicle);

    rc::TelemetryState telem{};
    telem.q_w = 32767;
    std::array<std::byte, 64> nav{};
    const auto nn = pump_pack_nav_packet(vehicle, nav, telem);
    ASSERT_TRUE(nn.has_value());
    ASSERT_TRUE(pump_submit_sdu(
                    vehicle, std::span<const std::byte>(nav.data(), *nn), true)
                    .has_value());
    std::array<std::byte, 255> wire{};
    const auto vnav = pump_air_to_send(vehicle, wire);
    ASSERT_TRUE(vnav.has_value());
    ASSERT_GT(*vnav, 0u);
    pump_handle_air(station, std::span<const std::byte>(wire.data(), *vnav));

    station.copp.sys.need_plcw = true;
    const auto splcw = pump_air_to_send(station, wire);
    ASSERT_TRUE(splcw.has_value());
    ASSERT_GT(*splcw, 0u);
    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *splcw));
    EXPECT_TRUE(vehicle.copp.fop.plcw_heard);
    EXPECT_EQ(vehicle.copp.farm.v_r, 0u);

    std::array<std::byte, 64> cmd{};
    const auto cn = pump_pack_cmd_packet(station, cmd, rc::CmdSduFields{400, 1, {1.0F, 0.0F, 0.0F, 0.0F, 0.0F}});
    ASSERT_TRUE(cn.has_value());
    ASSERT_TRUE(pump_submit_sdu(
                    station, std::span<const std::byte>(cmd.data(), *cn), false)
                    .has_value());
    const auto s_cmd = pump_air_to_send(station, wire);
    ASSERT_TRUE(s_cmd.has_value());
    ASSERT_GT(*s_cmd, 0u);
    const auto pltu = starcom::ccsds::decodePltu(
        std::span<const std::byte>(wire.data(), *s_cmd));
    ASSERT_TRUE(pltu.has_value());
    const auto v3 = starcom::ccsds::decodeV3(pltu->frame);
    ASSERT_TRUE(v3.has_value());
    EXPECT_FALSE(v3->fields.p_frame);
    EXPECT_FALSE(v3->fields.qos_expedited);
    EXPECT_EQ(v3->fields.fsn, 0u);

    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *s_cmd));
    EXPECT_EQ(vehicle.copp.farm.v_r, 1u);
    std::array<std::byte, 64> sdu{};
    const auto tn = pump_take_sdu(vehicle, sdu);
    ASSERT_TRUE(tn.has_value());
    ASSERT_EQ(*tn, *cn);

    pump_handle_air(vehicle, std::span<const std::byte>(wire.data(), *vnav));
    EXPECT_EQ(vehicle.copp.farm.v_r, 1u);
}

// 211.0 table 6-10 through 7.3.1 RE3: hail, first S50 PLCW, caller E37,
// seq AD, expedited ACK. Instant PHY; one side airs per step.
TEST(StarcomBytePump, HalfDuplexSessionCmdAck) {
    static BytePump station{};
    static BytePump vehicle{};
    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(station, true, 0);
    pump_start_session(vehicle, false, 0);

    std::array<std::byte, 64> cmd{};
    const auto cn = pump_pack_cmd_packet(station, cmd, rc::CmdSduFields{400, 0, {1.0F, 0.0F, 0.0F, 0.0F, 0.0F}});
    ASSERT_TRUE(cn.has_value());
    rc::ccsds::CommandAckPayload ack{};
    ack.cmd_id = 400;
    ack.cmd_seq = 0;
    ack.result = 0;
    std::array<std::byte, 64> ack_pkt{};
    const auto an = pump_pack_ack_packet(vehicle, ack_pkt, ack);
    ASSERT_TRUE(an.has_value());

    std::array<std::byte, 255> stn_wire{};
    std::array<std::byte, 255> veh_wire{};
    bool veh_hail = false;
    bool stn_hail = false;
    bool first_plcw = false;
    bool cmd_queued = false;
    bool ack_queued = false;
    bool farm_ok = false;
    bool ack_rx = false;

    for (starcom::ccsds::Tick t = 10; t <= 4000; t += 10) {
        pump_tick(station, t);
        pump_tick(vehicle, t);
        if (pump_poll_mac_notify(vehicle) ==
            starcom::ccsds::MacNotify::hail_ok) {
            veh_hail = true;
        }
        if (pump_poll_mac_notify(station) ==
            starcom::ccsds::MacNotify::hail_ok) {
            stn_hail = true;
        }

        if (veh_hail && stn_hail &&
            station.mac.mode == starcom::ccsds::MacMode::active &&
            !cmd_queued) {
            ASSERT_TRUE(pump_submit_sdu(
                            station,
                            std::span<const std::byte>(cmd.data(), *cn), false)
                            .has_value());
            cmd_queued = true;
        }
        if (farm_ok && !ack_queued) {
            ASSERT_TRUE(pump_submit_sdu(
                            vehicle,
                            std::span<const std::byte>(ack_pkt.data(), *an),
                            true)
                            .has_value());
            ack_queued = true;
        }

        const auto sn = pump_air_to_send(station, stn_wire);
        const auto vn = pump_air_to_send(vehicle, veh_wire);
        const bool stn_tx = sn.has_value() && *sn > 0;
        const bool veh_tx = vn.has_value() && *vn > 0;
        if (stn_tx && veh_tx) {
            continue;
        }
        if (veh_tx && !stn_tx) {
            if (veh_hail && !first_plcw &&
                vehicle.mac.state == starcom::ccsds::MacState::s50 &&
                !vehicle.mac.persistence) {
                const auto pltu = starcom::ccsds::decodePltu(
                    std::span<const std::byte>(veh_wire.data(), *vn));
                if (pltu) {
                    const auto v3 = starcom::ccsds::decodeV3(pltu->frame);
                    if (v3 && v3->fields.p_frame) {
                        // A PLCW is a fixed SPDU (211.0-B-6 3.2.4.3.1).
                        std::size_t pos = 0;
                        const auto s = starcom::ccsds::nextSpdu(v3->data, pos);
                        if (s && s->kind == starcom::ccsds::SpduKind::plcw) {
                            first_plcw = true;
                        }
                    }
                }
            }
            pump_handle_air(
                station, std::span<const std::byte>(veh_wire.data(), *vn));
            if (ack_queued) {
                std::array<std::byte, 64> sdu{};
                const auto tn = pump_take_sdu(station, sdu);
                if (tn.has_value() && *tn == *an) {
                    ack_rx = true;
                    break;
                }
            }
        }
        if (stn_tx && !veh_tx) {
            pump_handle_air(
                vehicle, std::span<const std::byte>(stn_wire.data(), *sn));
            if (cmd_queued && !farm_ok) {
                std::array<std::byte, 64> sdu{};
                const auto tn = pump_take_sdu(vehicle, sdu);
                if (tn.has_value() && *tn == *cn) {
                    farm_ok = true;
                }
            }
        }
    }
    EXPECT_TRUE(veh_hail);
    EXPECT_TRUE(stn_hail);
    EXPECT_TRUE(first_plcw);
    EXPECT_TRUE(farm_ok);
    EXPECT_EQ(vehicle.copp.farm.v_r, 1u);
    EXPECT_TRUE(ack_rx);
    EXPECT_EQ(vehicle.copp.fop.v_s, 0u);
}

// R-37: the radio port query gives the SX1276 4.1.1.6 time on air for a
// preset. Known values for SF7, CR 4/5, explicit header, CRC on, 8-symbol
// preamble: 69-octet nav PLTU and 14-octet report PLTU.
TEST(StarcomBytePump, PresetAirtimeKnownValues) {
    const rc::RadioConfigEntry e125{125, 5, 7, 5, 2};
    const rc::RadioConfigEntry e250{250, 10, 7, 5, 2};
    const rc::RadioConfigEntry e500{500, 10, 7, 5, 2};
    EXPECT_EQ(rc::radio_preset_airtime_us(e125, 69), 128256u);
    EXPECT_EQ(rc::radio_preset_airtime_us(e250, 69), 64128u);
    EXPECT_EQ(rc::radio_preset_airtime_us(e500, 69), 32064u);
    EXPECT_EQ(rc::radio_preset_airtime_us(e125, 14), 46336u);
}

// 211.0 6.2.4.17–18: vehicle Send_Duration is the long side.
// Vehicle Receive_Duration is the station S51–S58 contact: that send, the open
// and tail, one frame still on air at E38, plus the PLCW and the pass
// token that leave after E38. Station Receive_Duration also holds a vehicle
// timer contact after a lost station frame: vehicle receive, the E48/E50
// turn idles, then that contact (R-37 hop 12). Carrier loss stays at the
// contact (E85 is responder only). R-37: sized once for the slowest preset in
// the rate table (annex C: session static).
TEST(StarcomBytePump, AsymmetricHdSendDuration) {
    static BytePump station{};
    static BytePump vehicle{};
    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    const auto turn = station.mac.mib.carrier_only_duration +
                      station.mac.mib.acquisition_idle_duration +
                      station.mac.mib.tail_idle_duration;
    constexpr uint8_t kReportPltuBytes = static_cast<uint8_t>(
        starcom::ccsds::kPltuAsmSize + starcom::ccsds::kV3HeaderSize + 2U +
        starcom::ccsds::kPltuCrcSize);
    uint32_t report_us = 0;
    uint32_t frame_us = 0;
    for (const auto& e : rc::kRadioConfigTable) {
        const auto r = rc::radio_config_nav_airtime_us(e.sf, e.bw_khz,
                                                       kReportPltuBytes);
        const auto f = rc::radio_config_nav_airtime_us(
            e.sf, e.bw_khz, rc::kRadioConfigNavPltuBytes);
        report_us = (r > report_us) ? r : report_us;
        frame_us = (f > frame_us) ? f : frame_us;
    }
    const starcom::ccsds::Tick report_ms =
        static_cast<starcom::ccsds::Tick>((report_us + 999U) / 1000U);
    const starcom::ccsds::Tick frame_ms =
        static_cast<starcom::ccsds::Tick>((frame_us + 999U) / 1000U);
    const auto contact_tail = turn + frame_ms + (2U * report_ms);
    EXPECT_GT(vehicle.mac.mib.send_duration, station.mac.mib.send_duration);
    EXPECT_EQ(station.mac.mib.receive_duration,
              vehicle.mac.mib.receive_duration + turn +
                  vehicle.mac.mib.send_duration + contact_tail);
    EXPECT_EQ(vehicle.mac.mib.receive_duration,
              station.mac.mib.send_duration + (2U * contact_tail));
    EXPECT_EQ(station.mac.mib.carrier_loss_timer_duration,
              vehicle.mac.mib.send_duration + contact_tail);
}

namespace {

// ao_telemetry starcom_handle_nav_sdu stores this field, and
// dispatch_nav_csv prints it as RX,<seq>,<rssi>,<snr>.
std::uint16_t decoded_seq(std::span<const std::byte> pkt) {
    const auto view = starcom::ccsds::decodeSpacePacket(pkt);
    EXPECT_TRUE(view.has_value());
    if (!view.has_value()) {
        return 0xFFFFu;
    }
    return view->fields.seq_count;
}

}  // namespace

// 133.0-B-2 §4.1.3.4.3.3/.4: count starts at 0 and is continuous modulo 16384.
TEST(StarcomBytePump, SpaceSeqCountIncrementsAndWraps) {
    static BytePump vehicle{};
    vehicle.sp = {};
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    rc::TelemetryState telem{};
    telem.q_w = 1;
    std::array<std::byte, 64> pkt{};
    for (unsigned i = 0; i < 16384u; ++i) {
        const auto n = pump_pack_nav_packet(vehicle, pkt, telem);
        ASSERT_TRUE(n.has_value());
        const auto view = starcom::ccsds::decodeSpacePacket(
            std::span<const std::byte>(pkt.data(), *n));
        ASSERT_TRUE(view.has_value());
        ASSERT_EQ(view->fields.seq_count, static_cast<std::uint16_t>(i));
        ASSERT_EQ(view->fields.apid, kNavApid);
        ASSERT_EQ(view->fields.seq_flags, 0x03);
    }
    const auto wrapped = pump_pack_nav_packet(vehicle, pkt, telem);
    ASSERT_TRUE(wrapped.has_value());
    EXPECT_EQ(decoded_seq(std::span<const std::byte>(pkt.data(), *wrapped)), 0u);

    // pump_init must not rewind a count that has not reached the modulus.
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    const auto kept = pump_pack_nav_packet(vehicle, pkt, telem);
    ASSERT_TRUE(kept.has_value());
    EXPECT_EQ(decoded_seq(std::span<const std::byte>(pkt.data(), *kept)), 1u);
}

// Directional APIDs (Step 4.4a / G-M1): Nav 0x001 TM, Cmd 0x003 TC, CmdAck 0x006 TM.
TEST(StarcomBytePump, SpaceSeqNavCmdAckIndependent) {
    static BytePump vehicle{};
    static BytePump station{};
    vehicle.sp = {};
    station.sp = {};
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    rc::TelemetryState telem{};
    telem.q_w = 1;
    rc::ccsds::CommandAckPayload ack{};
    ack.cmd_id = 400;
    std::array<std::byte, 64> pkt{};

    const auto nav0 = pump_pack_nav_packet(vehicle, pkt, telem);
    ASSERT_TRUE(nav0.has_value());
    EXPECT_EQ(decoded_seq(pkt), 0u);
    const auto nav_view = starcom::ccsds::decodeSpacePacket(
        std::span<const std::byte>(pkt.data(), *nav0));
    ASSERT_TRUE(nav_view.has_value());
    EXPECT_TRUE(nav_view->fields.secondary_header);
    EXPECT_FALSE(nav_view->fields.telecommand);
    EXPECT_EQ(nav_view->fields.apid, kNavApid);

    const auto ack0 = pump_pack_ack_packet(vehicle, pkt, ack);
    ASSERT_TRUE(ack0.has_value());
    EXPECT_EQ(decoded_seq(pkt), 0u);
    const auto ack_view = starcom::ccsds::decodeSpacePacket(
        std::span<const std::byte>(pkt.data(), *ack0));
    ASSERT_TRUE(ack_view.has_value());
    EXPECT_FALSE(ack_view->fields.telecommand);
    EXPECT_EQ(ack_view->fields.apid, kCmdAckApid);

    ASSERT_TRUE(pump_pack_nav_packet(vehicle, pkt, telem).has_value());
    EXPECT_EQ(decoded_seq(pkt), 1u);
    ASSERT_TRUE(pump_pack_ack_packet(vehicle, pkt, ack).has_value());
    EXPECT_EQ(decoded_seq(pkt), 1u);

    ASSERT_TRUE(
        pump_pack_cmd_packet(station, pkt, rc::CmdSduFields{400, 1, {0.0F, 0.0F, 0.0F, 0.0F, 0.0F}}).has_value());
    EXPECT_EQ(decoded_seq(pkt), 0u);
    const auto cmd = starcom::ccsds::decodeSpacePacket(pkt);
    ASSERT_TRUE(cmd.has_value());
    EXPECT_TRUE(cmd->fields.telecommand);
    EXPECT_EQ(cmd->fields.apid, kCmdApid);

    ASSERT_TRUE(
        pump_pack_cmd_packet(station, pkt, rc::CmdSduFields{400, 2, {0.0F, 0.0F, 0.0F, 0.0F, 0.0F}}).has_value());
    EXPECT_EQ(decoded_seq(pkt), 1u);
    ASSERT_TRUE(pump_pack_ack_packet(vehicle, pkt, ack).has_value());
    EXPECT_EQ(decoded_seq(pkt), 2u);

    EXPECT_EQ(vehicle.sp.txCount(kNavApid), 2u);
    EXPECT_EQ(vehicle.sp.txCount(kCmdAckApid), 3u);
    EXPECT_EQ(vehicle.sp.txCount(kCmdApid), 0u);
    EXPECT_EQ(station.sp.txCount(kCmdApid), 2u);
    EXPECT_EQ(station.sp.txCount(kNavApid), 0u);
    EXPECT_EQ(station.sp.txCount(kCmdAckApid), 0u);
}

// A skipped count adds (received - expected) mod 16384 to that APID's rx_lost.
TEST(StarcomBytePump, SpaceSeqRxLostOnGap) {
    static BytePump vehicle{};
    static BytePump station{};
    vehicle.sp = {};
    station.sp = {};
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    rc::TelemetryState telem{};
    std::array<std::byte, 64> pkt{};
    std::uint16_t nav_seq[5] = {};
    for (int i = 0; i < 5; ++i) {
        const auto n = pump_pack_nav_packet(vehicle, pkt, telem);
        ASSERT_TRUE(n.has_value());
        nav_seq[i] = decoded_seq(std::span<const std::byte>(pkt.data(), *n));
        EXPECT_EQ(nav_seq[i], static_cast<std::uint16_t>(i));
    }
    pump_note_rx_seq(station, kNavApid, nav_seq[0]);
    pump_note_rx_seq(station, kNavApid, nav_seq[1]);
    pump_note_rx_seq(station, kNavApid, nav_seq[3]);
    EXPECT_EQ(station.sp.rxLost(kNavApid), 1u);
    EXPECT_EQ(station.sp.rxExpect(kNavApid), 4u);
    pump_note_rx_seq(station, kNavApid, nav_seq[4]);
    EXPECT_EQ(station.sp.rxLost(kNavApid), 1u);

    std::uint16_t cmd_seq[4] = {};
    for (int i = 0; i < 4; ++i) {
        const auto n =
            pump_pack_cmd_packet(station, pkt, rc::CmdSduFields{400, 0, {0.0F, 0.0F, 0.0F, 0.0F, 0.0F}});
        ASSERT_TRUE(n.has_value());
        cmd_seq[i] = decoded_seq(std::span<const std::byte>(pkt.data(), *n));
    }
    pump_note_rx_seq(vehicle, kCmdApid, cmd_seq[0]);
    pump_note_rx_seq(vehicle, kCmdApid, cmd_seq[3]);
    EXPECT_EQ(vehicle.sp.rxLost(kCmdApid), 2u);
    EXPECT_EQ(vehicle.sp.rxExpect(kCmdApid), 4u);
    EXPECT_EQ(vehicle.sp.rxLost(kNavApid), 0u);
    EXPECT_EQ(station.sp.rxLost(kNavApid), 1u);

    static BytePump rx{};
    rx.sp = {};
    for (unsigned s = 0; s < 16384u; ++s) {
        pump_note_rx_seq(rx, kNavApid, static_cast<std::uint16_t>(s));
    }
    EXPECT_EQ(rx.sp.rxLost(kNavApid), 0u);
    EXPECT_EQ(rx.sp.rxExpect(kNavApid), 0u);
    pump_note_rx_seq(rx, kNavApid, 2);
    EXPECT_EQ(rx.sp.rxLost(kNavApid), 2u);
    EXPECT_EQ(rx.sp.rxExpect(kNavApid), 3u);
}

// Backward modulo-16384 jump (>= half range, e.g. peer reboot resetting seq to 0)
// resyncs rx_expect without counting ~16384 false missing packets.
TEST(StarcomBytePump, RxSeqPeerRebootResyncsWithoutWrapLoss) {
    static BytePump rx{};
    rx.sp = {};
    pump_note_rx_seq(rx, kCmdApid, 0);
    pump_note_rx_seq(rx, kCmdApid, 1);
    pump_note_rx_seq(rx, kCmdApid, 3);
    EXPECT_EQ(rx.sp.rxLost(kCmdApid), 1u);
    EXPECT_EQ(rx.sp.rxExpect(kCmdApid), 4u);

    // Peer reboots and starts again at seq 0, 1, 2:
    pump_note_rx_seq(rx, kCmdApid, 0);
    EXPECT_EQ(rx.sp.rxLost(kCmdApid), 1u);
    EXPECT_EQ(rx.sp.rxExpect(kCmdApid), 1u);
    pump_note_rx_seq(rx, kCmdApid, 1);
    pump_note_rx_seq(rx, kCmdApid, 2);
    EXPECT_EQ(rx.sp.rxLost(kCmdApid), 1u);
    EXPECT_EQ(rx.sp.rxExpect(kCmdApid), 3u);

    // Normal forward modulo-16384 wrap still counts missed packets:
    rx.sp = {};
    ASSERT_TRUE(rx.sp.registerPath(kCmdApid));
    starcom::ccsds::spPathFind(
        std::span<starcom::ccsds::SpacePacketPath>(rx.sp.paths), kCmdApid)
        ->rx_expect = 16383u;
    pump_note_rx_seq(rx, kCmdApid, 16383u);
    pump_note_rx_seq(rx, kCmdApid, 2u);
    EXPECT_EQ(rx.sp.rxLost(kCmdApid), 2u);
    EXPECT_EQ(rx.sp.rxExpect(kCmdApid), 3u);
}

// 133.0-B-2 §4.1.3.3.3.4: APID 0x7FF forces the secondary header flag off.
TEST(StarcomBytePump, IdleApidSecondaryHeaderFlagClear) {
    starcom::ccsds::SpacePacketFields idle{};
    idle.apid = starcom::ccsds::kIdleApid;
    idle.secondary_header = true;
    const std::array<std::byte, 1> data{std::byte{0x00}};
    std::array<std::byte, 16> out{};
    const auto n = starcom::ccsds::encodeSpacePacket(out, idle, data);
    ASSERT_TRUE(n.has_value());
    EXPECT_EQ(out[0], std::byte{0x07});
    const auto view =
        starcom::ccsds::decodeSpacePacket(std::span<const std::byte>(out.data(), *n));
    ASSERT_TRUE(view.has_value());
    EXPECT_FALSE(view->fields.secondary_header);
    EXPECT_EQ(view->fields.apid, starcom::ccsds::kIdleApid);

    starcom::ccsds::SpacePacketFields kept{};
    kept.apid = kNavApid;
    kept.secondary_header = true;
    const auto kn = starcom::ccsds::encodeSpacePacket(out, kept, data);
    ASSERT_TRUE(kn.has_value());
    EXPECT_EQ(out[0], std::byte{0x08});
}

// A radio setting change calls pump_init again. The link counts since boot stay.
TEST(StarcomBytePump, PumpInitKeepsLinkCounts) {
    static BytePump pump{};
    pump_init(pump, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    EXPECT_EQ(starcom::ccsds::coppRetransmitCount(pump.copp), 0u);
    EXPECT_EQ(starcom::ccsds::coppSyncLossCount(pump.copp), 0u);
    pump.copp.retransmit_n = 7u;
    pump.copp.sync_loss_n = 3u;
    pump_init(pump, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    EXPECT_EQ(starcom::ccsds::coppRetransmitCount(pump.copp), 7u);
    EXPECT_EQ(starcom::ccsds::coppSyncLossCount(pump.copp), 3u);
}

// R-61: pump_init is a FOP-P Initialize (SE0). The Initialize count only rises, so a
// station that waits on a command frame sees the Initialize and does not read
// NN(R) = 0 as a delivery.
TEST(StarcomBytePump, PumpInitCountsEveryInitialize) {
    static BytePump pump{};
    pump_init(pump, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    const std::uint32_t first = pump.copp.fop.initialize_n;
    EXPECT_GE(first, 1u);
    pump_init(pump, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    EXPECT_EQ(pump.copp.fop.initialize_n, first + 1u);
    starcom::ccsds::coppReset(pump.copp);
    EXPECT_EQ(pump.copp.fop.initialize_n, first + 2u);
}

// A pump session start is one COP-P session startup, so one Initialize: MODE inactive runs enterS1, which is RE0
// then Initialize. The power-on caller path (SET MODE inactive, then the boot wait) is the same.
TEST(StarcomBytePump, SessionStartIsOneInitialize) {
    static BytePump pump{};
    pump_init(pump, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    std::uint32_t n = pump.copp.fop.initialize_n;
    pump_start_session(pump, false, 0);
    EXPECT_EQ(pump.copp.fop.initialize_n, n + 1u);
    n = pump.copp.fop.initialize_n;
    pump_start_session(pump, true, 0);
    EXPECT_EQ(pump.copp.fop.initialize_n, n + 1u);
    n = pump.copp.fop.initialize_n;
    rc::starcom_adapt::pump_power_on_session(pump, true, 0);
    EXPECT_EQ(pump.copp.fop.initialize_n, n + 1u);
    n = pump.copp.fop.initialize_n;
    rc::starcom_adapt::pump_power_on_session(pump, false, 0);
    EXPECT_EQ(pump.copp.fop.initialize_n, n + 1u);
}

// Host build is the vehicle role. Local SCID 1, remote SCID 2.
// The host build does not defer the empty FIFO.
static_assert(rc::kHostTest);
static_assert(job::kRole == job::DeviceRole::kVehicle);

TEST(StarcomBytePump, InitForThisJobHostBuild) {
    static BytePump pump{};
    pump_init_for_this_job(pump);
    EXPECT_EQ(pump.local_scid, starcom::ccsds::Scid{1});
    EXPECT_EQ(pump.remote_scid, starcom::ccsds::Scid{2});
    EXPECT_FALSE(pump.defer_spdu_fifo_empty);
}

// QF tick skip (diag/tick_skip.h): after a stall the telemetry tick runs
// one time, not one time for each missed 10 ms period. The MAC timers count
// the real ms between pump_tick calls (macTick dt = now - last_now), so a
// skipped-tick burst must not change when a window ends. The RC adapter
// feeds now_ms() (wall clock), the same as these tests.
namespace {

namespace sc = starcom::ccsds;

constexpr sc::Tick kTelemTickMs = 10U;  // AO_Telemetry tick (QF 100 Hz)

// 211.0 half duplex connecting_t to S60 (the start of Receive_Duration).
sc::Tick mac_to_s60(sc::MacSession& s, const sc::MacMib& mib) {
    sc::macInit(s, mib, sc::MacDuplex::half, nullptr);
    sc::macSetMode(s, sc::MacMode::connecting_t, 0);
    sc::Tick now = s.mib.carrier_only_duration;
    sc::macTick(s, now);
    now += s.mib.acquisition_idle_duration;
    sc::macTick(s, now);
    sc::macOnFifoEmpty(s, now);
    now += s.mib.tail_idle_duration;
    sc::macTick(s, now);
    sc::macOnValidFrame(s, now);
    return now;
}

// Tick the MAC every 10 ms from t0. Calls in (gap_at, gap_at + gap_ms) do
// not occur (the QF ticks that the stall skipped). Returns the first tick
// time where done(s) is true, or 0 if it does not occur in 10 s.
template <typename Done>
sc::Tick run_until(sc::MacSession& s, sc::Tick t0, sc::Tick gap_at,
                   sc::Tick gap_ms, Done done) {
    for (sc::Tick now = t0 + kTelemTickMs; now < t0 + 10000U;
         now += kTelemTickMs) {
        if (gap_ms != 0U && now > gap_at && now < gap_at + gap_ms) {
            continue;
        }
        sc::macTick(s, now);
        if (done(s)) {
            return now;
        }
    }
    return 0U;
}

sc::MacMib station_flight_mib() {
    static BytePump station{};
    pump_init(station, sc::Scid{2}, sc::Scid{1});
    return station.mac.mib;
}

sc::Tick round_up_to_tick(sc::Tick t0, sc::Tick d) {
    return t0 + (((d + kTelemTickMs - 1U) / kTelemTickMs) * kTelemTickMs);
}

// The window ends at its wall time, or at the first tick after the stall
// if the wall time is in the stall.
sc::Tick expected_end(sc::Tick dense_end, sc::Tick gap_at, sc::Tick gap_ms) {
    sc::Tick t = dense_end;
    while (t > gap_at && t < gap_at + gap_ms) {
        t += kTelemTickMs;
    }
    return t;
}

} // namespace

// R-37: station Receive_Duration (2674 ms) ends at the same wall time with
// or without a 70 ms skipped-tick gap (early, middle, and at the end).
TEST(StarcomBytePump, ReceiveWindowKeepsWallLengthAcrossTickSkip) {
    const sc::MacMib mib = station_flight_mib();
    EXPECT_EQ(mib.receive_duration, 2674U);
    auto left_s60 = [](const sc::MacSession& m) {
        return m.state != sc::MacState::s60;
    };

    sc::MacSession dense{};
    const sc::Tick t0 = mac_to_s60(dense, mib);
    ASSERT_EQ(dense.state, sc::MacState::s60);
    sc::macSetCarrierAcquired(dense, false, t0);
    const sc::Tick dense_end = run_until(dense, t0, 0U, 0U, left_s60);
    ASSERT_NE(dense_end, 0U);
    EXPECT_EQ(dense.state, sc::MacState::s51);  // E48
    EXPECT_EQ(dense_end, round_up_to_tick(t0, mib.receive_duration));

    const sc::Tick gaps[] = {t0 + 20U, t0 + 900U, dense_end - 40U};
    for (const sc::Tick gap_at : gaps) {
        sc::MacSession s{};
        ASSERT_EQ(mac_to_s60(s, mib), t0);
        sc::macSetCarrierAcquired(s, false, t0);
        const sc::Tick end = run_until(s, t0, gap_at, 70U, left_s60);
        EXPECT_EQ(end, expected_end(dense_end, gap_at, 70U))
            << "gap at +" << (gap_at - t0) << " ms";
        EXPECT_EQ(s.state, sc::MacState::s51);
    }
}

// Station carrier-loss timer: same wall length across a skipped-tick gap.
TEST(StarcomBytePump, CarrierLossKeepsWallLengthAcrossTickSkip) {
    const sc::MacMib mib = station_flight_mib();
    ASSERT_GT(mib.carrier_loss_timer_duration, 200U);
    auto expired = [](const sc::MacSession& m) {
        return m.carrier_loss_left == 0U || m.state != sc::MacState::s60;
    };

    sc::MacSession dense{};
    const sc::Tick t0 = mac_to_s60(dense, mib);
    // 211.0-B-6 Table 6-10 E85 transitions responder out of S60/active so
    // §6.3.1.3.2 does not immediately reload carrier_loss_left on expiry.
    dense.role = sc::MacRole::responder;
    sc::macSetCarrierAcquired(dense, true, t0);
    sc::macSetCarrierAcquired(dense, false, t0);
    ASSERT_EQ(dense.carrier_loss_left, mib.carrier_loss_timer_duration);
    const sc::Tick dense_end = run_until(dense, t0, 0U, 0U, expired);
    ASSERT_NE(dense_end, 0U);
    EXPECT_EQ(dense_end,
              round_up_to_tick(t0, mib.carrier_loss_timer_duration));

    const sc::Tick gaps[] = {t0 + 20U, t0 + 500U, dense_end - 40U};
    for (const sc::Tick gap_at : gaps) {
        sc::MacSession s{};
        ASSERT_EQ(mac_to_s60(s, mib), t0);
        s.role = sc::MacRole::responder;
        sc::macSetCarrierAcquired(s, true, t0);
        sc::macSetCarrierAcquired(s, false, t0);
        const sc::Tick end = run_until(s, t0, gap_at, 70U, expired);
        EXPECT_EQ(end, expected_end(dense_end, gap_at, 70U))
            << "gap at +" << (gap_at - t0) << " ms";
    }
}

// W4. 211.1-B-4 Table 3-3 (§3.2.3.1): half duplex, TRANSMIT on means the receiver is off, so CARRIER_ACQUIRED
// (§3.2.3.3.2) and SYMBOL_INLOCK_STATUS (§3.2.3.4.2) read false at once. After TRANSMIT goes off, neither is true
// again until a new modem sample shows it: no lock from before or during the transmit carries over.
namespace {
rc::radio_top::ModemSample w4_lock_sample() {
    rc::radio_top::ModemSample s{};
    s.carrier_seen = true;
    s.lock_seen = true;
    return s;
}
void w4_half_active(BytePump& p, bool transmit) {
    p.mac.mode = sc::MacMode::active;
    p.mac.duplex = sc::MacDuplex::half;
    p.mac.transmit_on = transmit;
}
void w4_expect_signals(BytePump const& p, bool on) {
    EXPECT_EQ(p.phy.out.carrier_acquired, on);
    EXPECT_EQ(p.phy.out.symbol_inlock, on);
    EXPECT_EQ(p.mac.carrier_acquired, on);
    EXPECT_EQ(p.mac.symbol_inlock, on);
}
}  // namespace

TEST(StarcomBytePump, TransmitOnDropsBothSignalsAtOnce) {
    static BytePump pump{};
    pump_init(pump, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    w4_half_active(pump, false);
    rc::starcom_adapt::pump_note_modem_sample(pump, w4_lock_sample(), 1000U);
    w4_expect_signals(pump, true);

    w4_half_active(pump, true);
    // The next pump entry after the edge, 1 ms later: far inside Tail_Idle_Duration.
    rc::starcom_adapt::pump_note_modem_sample(pump, rc::radio_top::ModemSample{}, 1001U);
    w4_expect_signals(pump, false);
    // Our own transmit is not a carrier loss (211.0-B-6 §6.3.1.3.2 d).
    EXPECT_EQ(pump.mac.carrier_loss_left, 0U);

    // Evidence while the receiver is off sets nothing.
    rc::starcom_adapt::pump_note_modem_sample(pump, w4_lock_sample(), 1002U);
    w4_expect_signals(pump, false);
}

TEST(StarcomBytePump, TransmitOffNeedsFreshLockSample) {
    static BytePump pump{};
    pump_init(pump, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    w4_half_active(pump, false);
    rc::starcom_adapt::pump_note_modem_sample(pump, w4_lock_sample(), 1000U);
    w4_half_active(pump, true);
    rc::starcom_adapt::pump_note_modem_sample(pump, w4_lock_sample(), 1001U);
    w4_expect_signals(pump, false);

    w4_half_active(pump, false);
    rc::radio_top::ModemSample no_lock{};
    no_lock.header_count = 1U;  // counts alone are not lock
    rc::starcom_adapt::pump_note_modem_sample(pump, no_lock, 1002U);
    w4_expect_signals(pump, false);

    rc::starcom_adapt::pump_note_modem_sample(pump, w4_lock_sample(), 1003U);
    w4_expect_signals(pump, true);
}

TEST(StarcomBytePump, Se7ResyncAbortThroughPumpTickClearsSeqQueue) {
    // Duke: the SE7 Reset Request path runs in pump_tick (Resync_Lifetime ran out).
    // Its Initialize must clear the Seq queue there, not only in a direct call.
    static BytePump p{};
    pump_init(p, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    pump_tick(p, 0);
    starcom::ccsds::SpacePacketFields sp{};
    const std::array<std::byte, 1> user{std::byte{0xAA}};
    std::array<std::byte, 16> pkt{};
    const auto pn = starcom::ccsds::encodeSpacePacket(pkt, sp, user);
    ASSERT_TRUE(pn.has_value());
    ASSERT_TRUE(pump_submit_sdu(p, std::span<const std::byte>(pkt.data(), *pn), false)
                    .has_value());
    ASSERT_EQ(p.copp.seq_n, 1U);
    const auto init_before = p.copp.fop.initialize_n;

    // FOP-P is in S2 with a SET V(R) activity running. Resync_Lifetime runs out on
    // the next tick: macTickResync sets resync_abort, then pump_tick issues SE7.
    p.copp.fop.state = starcom::ccsds::FopPState::s2_resync;
    p.copp.fop.resync = true;
    p.mac.resync_running = true;
    p.mac.resync_life_left = 1;
    pump_tick(p, 1);
    EXPECT_FALSE(p.mac.resync_abort);
    EXPECT_EQ(p.copp.fop.state, starcom::ccsds::FopPState::s1_active);
    EXPECT_FALSE(p.copp.fop.resync);
    EXPECT_EQ(p.copp.fop.initialize_n, init_before + 1U);
    EXPECT_EQ(p.copp.seq_n, 0U);
    EXPECT_EQ(p.copp.fop.sent_n, 0U);
}

// R-55: pump_check_no_frames_pending waits when TX is busy or NEED_PLCW is true,
// and fires E65 / E66 once the FIFO is empty and nothing is selectable.
TEST(StarcomBytePump, R55NoFramesPendingWaitsForTxBusyAndOwedPlcw) {
    static BytePump p{};
    pump_init(p, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    pump_start_session(p, true, 0);
    pump_tick(p, rc::starcom_adapt::kCarrierOnlyMs);
    pump_tick(p, rc::starcom_adapt::kCarrierOnlyMs +
                     rc::starcom_adapt::kAcquisitionIdleMs);
    std::array<std::byte, 255> wire{};
    ASSERT_GT(*pump_air_to_send(p, wire), 0u);
    pump_tick(p, 30 + kExtraAcqMs);
    starcom::ccsds::macOnValidFrame(p.mac, 30 + kExtraAcqMs);
    pump_tick(p, 3000);
    // Drive S60 -> S51 -> S52 -> S50 (E48 then E40, E41)
    const starcom::ccsds::Tick s50_t = 3000 + p.mac.mib.receive_duration +
                                       p.mac.mib.carrier_only_duration +
                                       p.mac.mib.acquisition_idle_duration;
    pump_tick(p, 3000 + p.mac.mib.receive_duration);
    pump_tick(p, 3000 + p.mac.mib.receive_duration + p.mac.mib.carrier_only_duration);
    pump_tick(p, s50_t);
    ASSERT_EQ(p.mac.state, starcom::ccsds::MacState::s50);

    starcom::ccsds::macSetNeedPlcw(p.mac, true);
    EXPECT_TRUE(pump_begin_comm_change(p, 3, s50_t + 10U, true));
    EXPECT_EQ(p.mac.state, starcom::ccsds::MacState::s50);  // tx_busy held E65
    pump_check_no_frames_pending(p, s50_t + 20U, false);
    EXPECT_EQ(p.mac.state, starcom::ccsds::MacState::s50);  // NEED_PLCW still owed
    starcom::ccsds::macSetNeedPlcw(p.mac, false);
    pump_check_no_frames_pending(p, s50_t + 30U, false);
    EXPECT_EQ(p.mac.state, starcom::ccsds::MacState::s56);  // E65 ran now
}

// R-57: A received COMM_CHANGE in S60 or S61 starts E69 even while this end
// has local_comm_change set (Y=1 buffered from E62, not yet in S62 Y=3).
TEST(StarcomBytePump, R57RemoteCommChangeRunsE69EvenWithLocalPress) {
    static BytePump v{};
    pump_init(v, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_start_session(v, false, 0);
    starcom::ccsds::macOnHailReceived(v.mac, 1);
    const auto t_end = v.mac.mib.send_duration + 200U;
    for (starcom::ccsds::Tick t = 10U; t <= t_end; t += 10U) {
        pump_tick(v, t);
        std::array<std::byte, 255> dump{};
        (void)pump_air_to_send(v, dump);
        if (v.mac.state == starcom::ccsds::MacState::s62) {
            break;
        }
    }
    starcom::ccsds::macSetCarrierAcquired(v.mac, true, t_end + 10U);
    ASSERT_EQ(v.mac.state, starcom::ccsds::MacState::s61);
    ASSERT_TRUE(pump_begin_comm_change(v, 3, t_end + 10U));
    ASSERT_EQ(v.mac.y, 1);

    std::array<std::byte, 2> pl{};
    ASSERT_TRUE(starcom::ccsds::encodeSetPlExt(
                    pl, pump_comm_value_for_catalog(4).pl_tx)
                    .has_value());
    starcom::ccsds::V3Fields hdr{};
    hdr.p_frame = true;
    hdr.qos_expedited = true;
    hdr.pcid = rc::starcom_adapt::kSoakPcid;
    hdr.scid = v.local_scid;
    hdr.destination = true;
    std::array<std::byte, 32> frame{};
    const auto vn = starcom::ccsds::encodeV3(frame, hdr, type1_spdu(pl));
    ASSERT_TRUE(vn.has_value());
    std::array<std::byte, 255> wire{};
    const auto pn = starcom::ccsds::encodePltu(
        wire, std::span<const std::byte>(frame.data(), *vn));
    ASSERT_TRUE(pn.has_value());
    pump_handle_air(v, std::span<const std::byte>(wire.data(), *pn));
    EXPECT_EQ(v.mac.state, starcom::ccsds::MacState::s51);
    EXPECT_TRUE(v.remote_apply_now);
    EXPECT_EQ(v.pending_catalog_idx, 4U);
    EXPECT_FALSE(v.cc_drop_new);
}

// Step 3c: Time-first LOS derivation scales Maximum_Failed_Token_Passes with
// the active token cycle (including future FSK cycles) and holds S80 ignore-RX.
TEST(StarcomBytePump, DeriveMaxFailedTokenPassesAndS80IgnoresAirFrames) {
    using rc::starcom_adapt::BytePump;
    // Default LoRa cycle: 2614 ms -> ceil(7000 / 2614) = 3 turns.
    EXPECT_EQ(rc::starcom_adapt::derive_max_failed_token_passes(7000U, 2614U), 3U);
    // Faster FSK cycle: 500 ms -> ceil(7000 / 500) = 14 turns.
    EXPECT_EQ(rc::starcom_adapt::derive_max_failed_token_passes(7000U, 500U), 14U);
    // Slow cycle floor clamp: at least 2 turns so Comm_Change_Lifetime=0 fits.
    EXPECT_EQ(rc::starcom_adapt::derive_max_failed_token_passes(1000U, 5000U), 2U);

    static BytePump stn{};
    rc::starcom_adapt::pump_init(stn, starcom::ccsds::Scid{2},
                                 starcom::ccsds::Scid{1});
    rc::starcom_adapt::pump_power_on_session(stn, true, 100);
    ASSERT_EQ(stn.mac.state, starcom::ccsds::MacState::s80);
    EXPECT_EQ(stn.mac.mib.maximum_failed_token_passes, 3U);
    EXPECT_EQ(stn.mac.mib.drop_carrier_duration,
              stn.mac.mib.reconnect_wait_duration);
    EXPECT_EQ(stn.mac.mib.reconnect_wait_duration,
              rc::starcom_adapt::pump_reconnect_wait_ms());

    std::array<std::byte, 2> plcw_raw{};
    starcom::ccsds::Plcw16 plcw{};
    plcw.report_value = 3;
    ASSERT_TRUE(starcom::ccsds::encodePlcw(plcw_raw, plcw).has_value());
    starcom::ccsds::V3Fields hdr{};
    hdr.p_frame = true;
    hdr.qos_expedited = true;
    hdr.pcid = rc::starcom_adapt::kSoakPcid;
    hdr.scid = stn.local_scid;
    hdr.destination = true;
    std::array<std::byte, 32> frame{};
    const auto vn = starcom::ccsds::encodeV3(frame, hdr, plcw_raw);
    ASSERT_TRUE(vn.has_value());
    std::array<std::byte, 64> wire{};
    const auto pn = starcom::ccsds::encodePltu(
        wire, std::span<const std::byte>(frame.data(), *vn));
    ASSERT_TRUE(pn.has_value());

    rc::starcom_adapt::pump_handle_air(
        stn, std::span<const std::byte>(wire.data(), *pn));
    EXPECT_FALSE(stn.copp.fop.plcw_heard);
    EXPECT_FALSE(stn.air_heard);
    EXPECT_EQ(stn.mac.state, starcom::ccsds::MacState::s80);
}

// Step 4.1c (R-52 / DLL-12): Hail MAC P-frame, PLCW P-frame, and Expedited U-frame
// share one monotonic modulo-256 EXP_FSN (VE(S)) on the PCID.
TEST(StarcomBytePump, R52MonotonicExpFsnAcrossMacPFramePlcwAndNav) {
    static BytePump stn{};
    pump_init(stn, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    pump_start_session(stn, true, 0);
    // Advance through S11 carrier_only and S12 acquisition_idle into S13 (hail send).
    const auto t_hail =
        stn.mac.mib.carrier_only_duration + stn.mac.mib.acquisition_idle_duration;
    pump_tick(stn, stn.mac.mib.carrier_only_duration);
    pump_tick(stn, t_hail);
    ASSERT_EQ(stn.mac.state, starcom::ccsds::MacState::s13);

    std::array<std::byte, 255> wire{};
    const auto hail_n = pump_air_to_send(stn, wire);
    ASSERT_TRUE(hail_n.has_value() && *hail_n > 0U);
    auto rx = starcom::ccsds::decodeFrameSublayerRx(
        std::span<const std::byte>(wire.data(), *hail_n));
    ASSERT_TRUE(rx.has_value());
    EXPECT_TRUE(rx->v3.fields.p_frame);
    EXPECT_TRUE(rx->v3.fields.qos_expedited);
    EXPECT_EQ(rx->v3.fields.fsn, 0U);
    EXPECT_EQ(stn.copp.fop.ve_s, 1U);

    // Move into active S50 TX contact and emit PLCW (FSN 1) then Expedited SDU (FSN 2).
    stn.mac.mode = starcom::ccsds::MacMode::active;
    stn.mac.state = starcom::ccsds::MacState::s50;
    stn.mac.transmit_on = true;
    stn.mac.modulation = true;
    stn.mac.ss = 0;
    stn.mac.persistence = false;
    stn.copp.sys.need_plcw = true;
    stn.copp.sys.u_frame_last_sent = true;

    const auto plcw_n = pump_air_to_send(stn, wire);
    ASSERT_TRUE(plcw_n.has_value() && *plcw_n > 0U);
    rx = starcom::ccsds::decodeFrameSublayerRx(
        std::span<const std::byte>(wire.data(), *plcw_n));
    ASSERT_TRUE(rx.has_value());
    EXPECT_TRUE(rx->v3.fields.p_frame);
    EXPECT_EQ(rx->v3.fields.fsn, 1U);

    const std::array<std::byte, 8> exp_sdu{};
    ASSERT_TRUE(pump_submit_sdu(stn, exp_sdu, true).has_value());
    const auto u_n = pump_air_to_send(stn, wire);
    ASSERT_TRUE(u_n.has_value() && *u_n > 0U);
    rx = starcom::ccsds::decodeFrameSublayerRx(
        std::span<const std::byte>(wire.data(), *u_n));
    ASSERT_TRUE(rx.has_value());
    EXPECT_FALSE(rx->v3.fields.p_frame);
    EXPECT_TRUE(rx->v3.fields.qos_expedited);
    EXPECT_EQ(rx->v3.fields.fsn, 2U);
}

// Step 4.1c (R-47 / DLL-140 and DLL-168): pump_set_rx_sink delivers >64-octet
// U-frames directly without rx_q drops, and MIB Maximum_Packet_Size enforces kMaxAirSduBytes.
TEST(StarcomBytePump, R47DirectRxSinkAndDll168MaxPacketSize) {
    static BytePump v{};
    pump_init(v, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    EXPECT_EQ(starcom::ccsds::coppMaxPacketSize(v.copp),
              rc::starcom_adapt::kMaxAirSduBytes);

    std::array<std::byte, rc::starcom_adapt::kMaxAirSduBytes + 1U> big{};
    EXPECT_TRUE(
        pump_submit_sdu(
            v, std::span<const std::byte>(big.data(), rc::starcom_adapt::kMaxAirSduBytes),
            true)
            .has_value());
    const auto over = pump_submit_sdu(v, big, false);
    ASSERT_FALSE(over.has_value());
    EXPECT_EQ(over.error(), starcom::ccsds::Error::v3_length_oob);

    // Receive a 180-octet Sequence Controlled U-frame through direct RX sink.
    struct Cap {
        std::size_t n = 0;
        bool exp = true;
    } cap{};
    auto sink = [](void* ctx, std::span<const std::byte> data, bool exp) noexcept {
        auto* c = static_cast<Cap*>(ctx);
        c->n = data.size();
        c->exp = exp;
    };
    rc::starcom_adapt::pump_set_rx_sink(v, +sink, &cap);

    std::array<std::byte, 180> payload{};
    starcom::ccsds::V3Fields hdr{};
    hdr.scid = v.local_scid;
    hdr.destination = true;
    hdr.pcid = rc::starcom_adapt::kSoakPcid;
    hdr.port_id = rc::starcom_adapt::kSoakPort;
    hdr.qos_expedited = false;
    hdr.fsn = 0U;
    std::array<std::byte, 256> frame{};
    const auto vn = starcom::ccsds::encodeV3(frame, hdr, payload);
    ASSERT_TRUE(vn.has_value());
    std::array<std::byte, 256> pltu{};
    const auto pn = starcom::ccsds::encodePltu(
        pltu, std::span<const std::byte>(frame.data(), *vn));
    ASSERT_TRUE(pn.has_value());
    pump_handle_air(v, std::span<const std::byte>(pltu.data(), *pn));
    rc::starcom_adapt::pump_set_rx_sink(v, nullptr, nullptr);

    EXPECT_EQ(cap.n, 180U);
    EXPECT_FALSE(cap.exp);
    EXPECT_EQ(v.copp.farm.v_r, 1U);
    EXPECT_EQ(v.copp.rx_n, 0U);
}

// Stage 4a: ProxLinkSession Type 2 TIME DISTRIBUTION & SET CONTROL Time Sample roundtrip.
TEST(StarcomBytePump, Stage4aType2TimeDistAndControlTimeSampleRoundtrip) {
    static BytePump stn{};
    static BytePump veh{};
    pump_init(stn, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    pump_init(veh, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    stn.mac.mode = starcom::ccsds::MacMode::active;
    stn.mac.state = starcom::ccsds::MacState::s50;
    stn.mac.transmit_on = true;
    stn.mac.modulation = true;
    veh.mac.mode = starcom::ccsds::MacMode::active;
    veh.mac.state = starcom::ccsds::MacState::s60;

    starcom::ccsds::TimeDistSpdu td{};
    td.type = starcom::ccsds::TimeDistType::time_transfer;
    td.clock_coarse_s = 2176243237ULL;
    td.clock_fine = 0x800000U;
    td.send_delay_coarse_s = 0U;
    td.send_delay_fine = 0x1000U;
    ASSERT_TRUE(pump_request_time_sample(stn, 2U));
    ASSERT_TRUE(pump_queue_time_distribution(stn, td));
    std::array<std::byte, kAirMtu> pltu{};
    const auto pn = pump_air_to_send(stn, pltu);
    ASSERT_TRUE(pn.has_value() && (*pn > 0U));
    pump_handle_air(veh, std::span<const std::byte>(pltu.data(), *pn));
    EXPECT_EQ(pump_poll_mac_notify(veh),
              starcom::ccsds::MacNotify::time_distribution_rx);
    EXPECT_EQ(veh.mac.rx_time_sample_left, 2U);
    starcom::ccsds::TimeDistSpdu rx_td{};
    ASSERT_TRUE(starcom::ccsds::macLastRxTimeDistribution(veh.mac, rx_td));
    EXPECT_EQ(rx_td.clock_coarse_s, td.clock_coarse_s);
    EXPECT_EQ(rx_td.clock_fine, td.clock_fine);
}
