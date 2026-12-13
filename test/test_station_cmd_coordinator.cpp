// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Host unit tests for station/station_cmd_coordinator (Item 4 Step 4.3).

#include <gtest/gtest.h>

#include <cstdint>

#include "rocketchip/radio_config_table.h"
#include "rocketchip/time_sync.h"
#include "station/station_cmd_coordinator.h"

namespace {

struct MockStationEnv {
    rc::RadioConfig cur_cfg = {
        rc::RadioRole::kRx,
        rc::EncoderType::kCcsds,
        10,   // nav_rate_hz
        2,    // power_dbm
        7,    // sf
        250,  // bw_khz
        5,    // cr
    };
    bool high_power = false;
    int radio_req_calls = 0;
    rc::RadioConfig last_radio_req = {};
    int comm_change_calls = 0;
    uint8_t last_comm_idx = 255;
    bool comm_change_ok = true;
    int retarget_calls = 0;
    uint32_t last_retarget_sod = 0;
    int latency_calls = 0;
    bool last_latency_valid = false;
    int32_t last_latency_s = 0;
    bool gps_valid = true;
    uint32_t gps_sod = 43205U;
    int suppress_ack_remaining = 0;

    rc::StationCmdEnv env() {
        rc::StationCmdEnv e{};
        e.ctx = this;
        e.enable_side_effects = true;
        e.get_runtime_config = [](void* ctx) -> const rc::RadioConfig* {
            return &static_cast<MockStationEnv*>(ctx)->cur_cfg;
        };
        e.tx_high_power_enabled = [](void* ctx) {
            return static_cast<MockStationEnv*>(ctx)->high_power;
        };
        e.request_radio_config = [](const rc::RadioConfig& cfg, void* ctx) {
            auto* m = static_cast<MockStationEnv*>(ctx);
            m->last_radio_req = cfg;
            m->radio_req_calls++;
        };
        e.request_comm_change = [](uint8_t idx, void* ctx) {
            auto* m = static_cast<MockStationEnv*>(ctx);
            m->last_comm_idx = idx;
            m->comm_change_calls++;
            return m->comm_change_ok;
        };
        e.retarget_tminus_sod = [](uint32_t sod, uint32_t /*now_ms*/, void* ctx) {
            auto* m = static_cast<MockStationEnv*>(ctx);
            m->last_retarget_sod = sod;
            m->retarget_calls++;
            return true;
        };
        e.note_tminus_latency = [](bool valid, int32_t lat, void* ctx) {
            auto* m = static_cast<MockStationEnv*>(ctx);
            m->latency_calls++;
            m->last_latency_valid = valid;
            m->last_latency_s = lat;
        };
        e.get_station_gps_sod = [](uint32_t* sod, void* ctx) {
            auto* m = static_cast<MockStationEnv*>(ctx);
            if (!m->gps_valid) {
                return false;
            }
            *sod = m->gps_sod;
            return true;
        };
        e.consume_ack_suppress_fault = [](void* ctx) {
            auto* m = static_cast<MockStationEnv*>(ctx);
            if (m->suppress_ack_remaining > 0) {
                m->suppress_ack_remaining--;
                return true;
            }
            return false;
        };
        return e;
    }
};

TEST(StationCmdCoordinator, SendPlcwDeliveryAndPostPlcwExecAckSideEffect) {
    MockStationEnv mock;
    rc::StationCmdCoordinator c{};
    const auto env = mock.env();

    // Send SET_RADIO_CONFIG (250/10 -> 500/10 at 2 dBm)
    const rc::StationCmdParams params{500.0F, 10.0F, 7.0F, 5.0F, 2.0F};
    ASSERT_TRUE(rc::station_cmd_presend_ok(c, env, 31011U, params.p5, 1000U));

    rc::CmdLatchFopView fop{0, 0, 0};
    uint8_t seq = 255;
    ASSERT_TRUE(rc::station_cmd_begin_send(c, 31011U, params, fop, 1000U, &seq));
    EXPECT_EQ(seq, 0U);
    EXPECT_TRUE(c.pending.pending);

    // Duplicate send while pending is skipped (FOP-P owns resend)
    EXPECT_FALSE(rc::station_cmd_begin_send(c, 31011U, params, fop, 1050U, &seq));

    // FOP-P selects new SEQ frame with N(S)=0
    rc::station_cmd_note_new_seq(c, 0U);

    // PLCW advances NN(R) to 1 -> delivered over link, arms ExecAckLatch
    fop.nn_r = 1U;
    rc::station_cmd_step_delivery(c, fop, 1200U);
    EXPECT_FALSE(c.pending.pending);
    EXPECT_TRUE(c.last_result.valid);
    EXPECT_TRUE(c.last_result.ok);
    EXPECT_TRUE(c.last_result.link_only);
    EXPECT_EQ(c.last_result.rtt_ms, 200U);
    EXPECT_TRUE(c.awaiting_exec_ack.valid);

    // Vehicle execution ACK arrives -> matches ExecAckLatch and triggers COMM_CHANGE
    rc::ccsds::CommandAckPayload ack{};
    ack.cmd_seq = 0U;
    ack.cmd_id  = 31011U;
    ack.result  = static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted);
    ASSERT_TRUE(rc::station_cmd_apply_ack(c, env, ack, fop, 1350U));
    EXPECT_FALSE(c.last_result.link_only);
    EXPECT_TRUE(c.last_result.ok);
    EXPECT_EQ(c.last_result.rtt_ms, 350U);
    EXPECT_EQ(mock.comm_change_calls, 1);
    EXPECT_EQ(mock.last_comm_idx,
              rc::radio_config_phy_catalog_index(500U, 10U, 7U, 5U));
}

TEST(StationCmdCoordinator, PresendRejectsHighPowerWhenDisabled) {
    MockStationEnv mock;
    rc::StationCmdCoordinator c{};
    const auto env = mock.env();

    EXPECT_FALSE(rc::station_cmd_presend_ok(c, env, 31011U, 20.0F, 500U));
    EXPECT_TRUE(c.last_result.valid);
    EXPECT_FALSE(c.last_result.ok);
    EXPECT_EQ(c.last_result.cmd_id, 31011U);
    EXPECT_EQ(c.last_result.at_ms, 500U);
}

TEST(StationCmdCoordinator, FopInitializeMarksNotConfirmedAndCountsFail) {
    rc::StationCmdCoordinator c{};
    const rc::StationCmdParams params{1.0F, 0, 0, 0, 0};  // ARM
    rc::CmdLatchFopView fop{0, 1, 0};
    ASSERT_TRUE(rc::station_cmd_begin_send(c, 400U, params, fop, 1000U, nullptr));
    rc::station_cmd_note_new_seq(c, 0U);

    // FOP-P Initialize increments initialize_n
    fop.initialize_n = 2;
    rc::station_cmd_step_delivery(c, fop, 1500U);
    EXPECT_FALSE(c.pending.pending);
    EXPECT_TRUE(c.last_result.valid);
    EXPECT_FALSE(c.last_result.ok);
    EXPECT_TRUE(c.last_result.not_confirmed);

    rc::StationCmdRetryRow rows[rc::kCmdClassCount] = {};
    const uint8_t n = rc::station_cmd_get_retry_stats(c, rows, rc::kCmdClassCount);
    ASSERT_EQ(n, rc::kCmdClassCount);
    EXPECT_STREQ(rows[rc::kCmdClassArm].name, "ARM");
    EXPECT_EQ(rows[rc::kCmdClassArm].sent, 1U);
    EXPECT_EQ(rows[rc::kCmdClassArm].failed, 1U);
}

TEST(StationCmdCoordinator, DirectAckBeforePlcwAndTMinusSideEffect) {
    MockStationEnv mock;
    rc::StationCmdCoordinator c{};
    const auto env = mock.env();

    rc::CmdLatchFopView fop{0, 0, 3};
    uint8_t seq = 0;
    ASSERT_TRUE(rc::station_cmd_begin_send(
        c, rc::kCmdTMinus, rc::StationCmdParams{0.0F, 5.0F, 0, 0, 0}, fop, 2000U, &seq));
    fop.retransmit_n = 5;  // 2 SE1 resends

    const uint64_t packed = rc::tminus_pack_echo(43500U, 43200U);
    rc::ccsds::CommandAckPayload ack{};
    ack.cmd_seq    = seq;
    ack.cmd_id     = rc::kCmdTMinus;
    ack.result     = static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted);
    ack.cfg_bw_khz = static_cast<uint16_t>(packed & 0xFFFFU);
    ack.cfg_nav_hz = static_cast<uint8_t>((packed >> 16) & 0xFFU);
    ack.cfg_sf     = static_cast<uint8_t>((packed >> 24) & 0xFFU);
    ack.cfg_cr     = static_cast<uint8_t>((packed >> 32) & 0xFFU);

    ASSERT_TRUE(rc::station_cmd_apply_ack(c, env, ack, fop, 2400U));
    EXPECT_FALSE(c.pending.pending);
    EXPECT_EQ(mock.retarget_calls, 1);
    EXPECT_EQ(mock.last_retarget_sod, 43500U);
    EXPECT_EQ(mock.latency_calls, 1);
    EXPECT_TRUE(mock.last_latency_valid);
    EXPECT_EQ(mock.last_latency_s, 5);

    rc::StationCmdRetryRow rows[rc::kCmdClassCount] = {};
    rc::station_cmd_get_retry_stats(c, rows, rc::kCmdClassCount);
    EXPECT_EQ(rows[rc::kCmdClassOther].retry_rescued, 1U);
    EXPECT_EQ(rows[rc::kCmdClassOther].total_retries_used, 2U);
}

TEST(StationCmdCoordinator, TimeoutClampAndReleaseUnsent) {
    rc::StationCmdCoordinator c{};
    rc::station_cmd_set_ack_retry_timeout_ms(c, 50U);
    EXPECT_EQ(c.ack_retry_timeout_ms, 100U);
    rc::station_cmd_set_ack_retry_timeout_ms(c, 9999U);
    EXPECT_EQ(c.ack_retry_timeout_ms, 5000U);

    rc::CmdLatchFopView fop{0, 0, 0};
    ASSERT_TRUE(rc::station_cmd_begin_send(c, 185U, {}, fop, 100U, nullptr));
    rc::station_cmd_release_unsent(c, 120U);
    EXPECT_FALSE(c.pending.pending);
    EXPECT_TRUE(c.last_result.valid);
    EXPECT_FALSE(c.last_result.ok);
    EXPECT_EQ(c.last_result.cmd_id, 185U);
    EXPECT_EQ(c.last_result.at_ms, 120U);
}

}  // namespace
