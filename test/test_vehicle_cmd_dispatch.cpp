// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Host unit tests for telemetry/vehicle_cmd_dispatch (Item 4 Step 4.3).

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <span>

#include "rocketchip/radio_config_table.h"
#include "rocketchip/time_sync.h"
#include "telemetry/vehicle_cmd_dispatch.h"

namespace {

struct MockVehicleEnv {
    rc::VehicleFdCmd last_fd_cmd = rc::VehicleFdCmd::kDisarm;
    int fd_calls = 0;
    bool fd_accept = true;
    int prearm_fail_calls = 0;
    int beacon_calls = 0;
    bool ground_state = true;
    bool high_power = false;
    bool fsk_modem = false;
    rc::RadioConfig cur_cfg = {
        rc::RadioRole::kTx,
        rc::EncoderType::kCcsds,
        10,   // nav_rate_hz
        2,    // power_dbm
        7,    // sf
        250,  // bw_khz
        5,    // cr
    };
    bool has_cur_cfg = true;
    int radio_req_calls = 0;
    rc::RadioConfig last_radio_req = {};
    bool gps_valid = true;
    uint32_t gps_sod = 43200U;  // 12:00:00

    rc::VehicleCmdEnv env() {
        rc::VehicleCmdEnv e{};
        e.ctx = this;
        e.process_fd_command = [](rc::VehicleFdCmd cmd, void* ctx) {
            auto* m = static_cast<MockVehicleEnv*>(ctx);
            m->last_fd_cmd = cmd;
            m->fd_calls++;
            return m->fd_accept;
        };
        e.notify_prearm_fail = [](void* ctx) {
            auto* m = static_cast<MockVehicleEnv*>(ctx);
            m->prearm_fail_calls++;
        };
        e.publish_beacon_manual = [](void* ctx) {
            auto* m = static_cast<MockVehicleEnv*>(ctx);
            m->beacon_calls++;
        };
        e.is_ground_state = [](void* ctx) {
            return static_cast<MockVehicleEnv*>(ctx)->ground_state;
        };
        e.tx_high_power_enabled = [](void* ctx) {
            return static_cast<MockVehicleEnv*>(ctx)->high_power;
        };
        e.is_fsk_modem = [](void* ctx) {
            return static_cast<MockVehicleEnv*>(ctx)->fsk_modem;
        };
        e.get_runtime_config = [](void* ctx) -> const rc::RadioConfig* {
            auto* m = static_cast<MockVehicleEnv*>(ctx);
            return m->has_cur_cfg ? &m->cur_cfg : nullptr;
        };
        e.request_radio_config = [](const rc::RadioConfig& cfg, void* ctx) {
            auto* m = static_cast<MockVehicleEnv*>(ctx);
            m->last_radio_req = cfg;
            m->radio_req_calls++;
        };
        e.get_gps_sod = [](uint32_t* sod, void* ctx) {
            auto* m = static_cast<MockVehicleEnv*>(ctx);
            if (!m->gps_valid) {
                return false;
            }
            *sod = m->gps_sod;
            return true;
        };
        return e;
    }
};

TEST(VehicleCmdDispatch, ArmDisarmAbortBeaconAndUnknown) {
    MockVehicleEnv mock;
    rc::VehicleCmdState st{};
    const auto env = mock.env();

    rc::CmdSduFields arm{rc::kVehicleCmdArmDisarm, 1, {1.0F, 0, 0, 0, 0}};
    EXPECT_EQ(rc::vehicle_dispatch_command(st, env, arm),
              static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted));
    EXPECT_EQ(mock.fd_calls, 1);
    EXPECT_EQ(mock.last_fd_cmd, rc::VehicleFdCmd::kArm);

    rc::CmdSduFields disarm{rc::kVehicleCmdArmDisarm, 2, {0.0F, 0, 0, 0, 0}};
    EXPECT_EQ(rc::vehicle_dispatch_command(st, env, disarm),
              static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted));
    EXPECT_EQ(mock.fd_calls, 2);
    EXPECT_EQ(mock.last_fd_cmd, rc::VehicleFdCmd::kDisarm);

    rc::CmdSduFields abort_cmd{rc::kVehicleCmdFlightTermination, 3, {0, 0, 0, 0, 0}};
    EXPECT_EQ(rc::vehicle_dispatch_command(st, env, abort_cmd),
              static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted));
    EXPECT_EQ(mock.fd_calls, 3);
    EXPECT_EQ(mock.last_fd_cmd, rc::VehicleFdCmd::kAbort);

    // Rejected ARM notifies prearm-fail and returns kDenied; rejected
    // DISARM / ABORT return kDenied without prearm-fail.
    mock.fd_accept = false;
    EXPECT_EQ(rc::vehicle_dispatch_command(st, env, arm),
              static_cast<uint8_t>(rc::ccsds::CmdAckResult::kDenied));
    EXPECT_EQ(mock.prearm_fail_calls, 1);
    EXPECT_EQ(rc::vehicle_dispatch_command(st, env, disarm),
              static_cast<uint8_t>(rc::ccsds::CmdAckResult::kDenied));
    EXPECT_EQ(mock.prearm_fail_calls, 1);
    EXPECT_EQ(rc::vehicle_dispatch_command(st, env, abort_cmd),
              static_cast<uint8_t>(rc::ccsds::CmdAckResult::kDenied));
    mock.fd_accept = true;

    rc::CmdSduFields beacon{rc::kVehicleCmdManualBeacon, 4, {0, 0, 0, 0, 0}};
    EXPECT_EQ(rc::vehicle_dispatch_command(st, env, beacon),
              static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted));
    EXPECT_EQ(mock.beacon_calls, 1);

    rc::CmdSduFields unknown{9999U, 5, {0, 0, 0, 0, 0}};
    EXPECT_EQ(rc::vehicle_dispatch_command(st, env, unknown),
              static_cast<uint8_t>(rc::ccsds::CmdAckResult::kDenied));
}

TEST(VehicleCmdDispatch, SetRadioConfigGatesAndPowerOnlyApply) {
    MockVehicleEnv mock;
    rc::VehicleCmdState st{};
    const auto env = mock.env();

    // Gate 1: not ground state -> denied
    mock.ground_state = false;
    rc::CmdSduFields set_phy{rc::kVehicleCmdSetRadioConfig, 10,
                             {500.0F, 10.0F, 7.0F, 5.0F, 2.0F}};
    EXPECT_EQ(rc::vehicle_dispatch_command(st, env, set_phy),
              static_cast<uint8_t>(rc::ccsds::CmdAckResult::kDenied));
    mock.ground_state = true;

    // Gate 2: 20 dBm denied when opt-in disabled -> sets reject_reason copied to ACK
    rc::CmdSduFields set_hp{rc::kVehicleCmdSetRadioConfig, 11,
                            {250.0F, 10.0F, 7.0F, 5.0F, 20.0F}};
    const uint8_t res_hp = rc::vehicle_dispatch_command(st, env, set_hp);
    EXPECT_EQ(res_hp, static_cast<uint8_t>(rc::ccsds::CmdAckResult::kDenied));
    EXPECT_EQ(st.reject_reason,
              static_cast<uint8_t>(rc::RadioPowerReject::kOptInRequired));
    rc::vehicle_stage_cmd_ack(st, env, set_hp, res_hp);
    EXPECT_TRUE(st.pending_ack_valid);
    EXPECT_EQ(st.pending_ack.reserved,
              static_cast<uint8_t>(rc::RadioPowerReject::kOptInRequired));
    EXPECT_EQ(st.reject_reason, 0U);

    // Gate 3: catalog PHY change accepted, does NOT apply PHY immediately (COMM_CHANGE owns it)
    const uint8_t res_phy = rc::vehicle_dispatch_command(st, env, set_phy);
    EXPECT_EQ(res_phy, static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted));
    EXPECT_EQ(mock.radio_req_calls, 0);

    // Gate 4: power-only change with high power enabled applies locally immediately
    mock.high_power = true;
    const uint8_t res_pwr = rc::vehicle_dispatch_command(st, env, set_hp);
    EXPECT_EQ(res_pwr, static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted));
    EXPECT_EQ(mock.radio_req_calls, 1);
    EXPECT_EQ(mock.last_radio_req.power_dbm, 20U);
}

TEST(VehicleCmdDispatch, SetRadioConfigPowerRejectCodesAndSingleStepJump) {
    MockVehicleEnv mock;
    rc::VehicleCmdState st{};
    const auto env = mock.env();

    auto send_pwr = [&](float pwr_dbm, uint8_t seq) {
        rc::CmdSduFields cmd{rc::kVehicleCmdSetRadioConfig, seq,
                             {250.0F, 10.0F, 7.0F, 5.0F, pwr_dbm}};
        const uint8_t res = rc::vehicle_dispatch_command(st, env, cmd);
        rc::vehicle_stage_cmd_ack(st, env, cmd, res);
        return res;
    };

    // Single-step 2 -> 17 dBm LoRa SET accepted without high-power opt-in
    EXPECT_EQ(send_pwr(17.0F, 40U),
              static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted));
    EXPECT_EQ(mock.radio_req_calls, 1);
    EXPECT_EQ(mock.last_radio_req.power_dbm, 17U);
    EXPECT_EQ(st.pending_ack.reserved, 0U);

    // 18 and 19 dBm rejected even with high-power opt-in enabled
    mock.high_power = true;
    for (float bad : {18.0F, 19.0F}) {
        EXPECT_EQ(send_pwr(bad, 41U),
                  static_cast<uint8_t>(rc::ccsds::CmdAckResult::kDenied));
        EXPECT_EQ(st.pending_ack.reserved,
                  static_cast<uint8_t>(rc::RadioPowerReject::kNoRegisterCode));
    }
    EXPECT_EQ(mock.radio_req_calls, 1);

    // Out-of-range values (< 2 dBm or > 20 dBm) rejected with kOutOfRange
    for (float bad : {0.0F, 1.0F, 21.0F}) {
        EXPECT_EQ(send_pwr(bad, 42U),
                  static_cast<uint8_t>(rc::ccsds::CmdAckResult::kDenied));
        EXPECT_EQ(st.pending_ack.reserved,
                  static_cast<uint8_t>(rc::RadioPowerReject::kOutOfRange));
    }
    EXPECT_EQ(mock.radio_req_calls, 1);

    // FSK modem: 2 dBm accepted; > 2 dBm locked by Part 15 guard even with opt-in
    mock.fsk_modem = true;
    mock.cur_cfg.power_dbm = 10U;
    EXPECT_EQ(send_pwr(2.0F, 43U),
              static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted));
    EXPECT_EQ(mock.radio_req_calls, 2);
    EXPECT_EQ(mock.last_radio_req.power_dbm, 2U);
    EXPECT_EQ(st.pending_ack.reserved, 0U);

    for (float bad : {3.0F, 17.0F, 20.0F}) {
        EXPECT_EQ(send_pwr(bad, 44U),
                  static_cast<uint8_t>(rc::ccsds::CmdAckResult::kDenied));
        EXPECT_EQ(st.pending_ack.reserved,
                  static_cast<uint8_t>(rc::RadioPowerReject::kRegulatoryLocked));
    }
    EXPECT_EQ(mock.radio_req_calls, 2);
}

TEST(VehicleCmdDispatch, QueryRadioConfigEchoesActiveConfig) {
    MockVehicleEnv mock;
    rc::VehicleCmdState st{};
    const auto env = mock.env();

    rc::CmdSduFields qry{rc::kVehicleCmdQueryRadioConfig, 22, {0, 0, 0, 0, 0}};
    const uint8_t res = rc::vehicle_dispatch_command(st, env, qry);
    EXPECT_EQ(res, static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted));
    rc::vehicle_stage_cmd_ack(st, env, qry, res);
    EXPECT_TRUE(st.pending_ack_valid);
    EXPECT_EQ(st.pending_ack.cmd_seq, 22U);
    EXPECT_EQ(st.pending_ack.cmd_id, rc::kVehicleCmdQueryRadioConfig);
    EXPECT_EQ(st.pending_ack.payload_kind, rc::ccsds::AckPayloadKind::kRadioConfig);
    EXPECT_EQ(st.pending_ack.radio_cfg.bw_khz, 250U);
    EXPECT_EQ(st.pending_ack.radio_cfg.nav_hz, 10U);
    EXPECT_EQ(st.pending_ack.radio_cfg.sf, 7U);
    EXPECT_EQ(st.pending_ack.radio_cfg.cr, 5U);
    EXPECT_EQ(st.pending_ack.radio_cfg.power_dbm, 2U);
}

TEST(VehicleCmdDispatch, TMinusRequiresGpsAndPacksEcho) {
    MockVehicleEnv mock;
    rc::VehicleCmdState st{};
    const auto env = mock.env();

    mock.gps_valid = false;
    rc::CmdSduFields rel{rc::kVehicleCmdTMinus, 30, {0.0F, 5.0F, 0, 0, 0}};
    EXPECT_EQ(rc::vehicle_dispatch_command(st, env, rel),
              static_cast<uint8_t>(rc::ccsds::CmdAckResult::kDenied));

    mock.gps_valid = true;
    mock.gps_sod = 43200U;
    const uint8_t res = rc::vehicle_dispatch_command(st, env, rel);
    EXPECT_EQ(res, static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted));
    rc::vehicle_stage_cmd_ack(st, env, rel, res);
    EXPECT_EQ(st.pending_ack.payload_kind, rc::ccsds::AckPayloadKind::kTMinusEcho);
    EXPECT_EQ(st.pending_ack.tminus.accepted_sod, 43500U);
    EXPECT_EQ(st.pending_ack.tminus.vehicle_now_sod, 43200U);
}

TEST(VehicleCmdDispatch, HandleCmdSduUnpacksDispatchesAndStagesAck) {
    MockVehicleEnv mock;
    rc::VehicleCmdState st{};
    const auto env = mock.env();

    const rc::CmdSduFields in{rc::kVehicleCmdArmDisarm, 7, {0.0F, 0, 0, 0, 0}};
    uint8_t raw[rc::kCmdSduUserBytes] = {};
    ASSERT_EQ(rc::pack_cmd_sdu_user(raw, sizeof(raw), in), rc::kCmdSduUserBytes);
    std::byte bytes[rc::kCmdSduUserBytes] = {};
    for (std::size_t i = 0; i < rc::kCmdSduUserBytes; ++i) {
        bytes[i] = std::byte{raw[i]};
    }

    EXPECT_FALSE(rc::vehicle_handle_cmd_sdu(st, env, std::span<const std::byte>(bytes, 4)));
    EXPECT_TRUE(rc::vehicle_handle_cmd_sdu(st, env, bytes));
    EXPECT_EQ(mock.last_fd_cmd, rc::VehicleFdCmd::kDisarm);
    EXPECT_TRUE(st.pending_ack_valid);
    EXPECT_EQ(st.pending_ack.cmd_seq, 7U);
    EXPECT_EQ(st.pending_ack.cmd_id, rc::kVehicleCmdArmDisarm);
    EXPECT_EQ(st.pending_ack.result, static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted));
}

TEST(VehicleCmdDispatch, DuplicateCmdSduSuppressedAndReAcked) {
    MockVehicleEnv mock;
    rc::VehicleCmdState st{};
    const auto env = mock.env();

    auto to_span = [](const rc::CmdSduFields& in, std::byte (&bytes)[rc::kCmdSduUserBytes]) {
        uint8_t raw[rc::kCmdSduUserBytes] = {};
        ASSERT_EQ(rc::pack_cmd_sdu_user(raw, sizeof(raw), in), rc::kCmdSduUserBytes);
        for (std::size_t i = 0; i < rc::kCmdSduUserBytes; ++i) {
            bytes[i] = std::byte{raw[i]};
        }
    };

    std::byte arm7[rc::kCmdSduUserBytes] = {};
    to_span({rc::kVehicleCmdArmDisarm, 7, {1.0F, 0, 0, 0, 0}}, arm7);
    ASSERT_TRUE(rc::vehicle_handle_cmd_sdu(st, env, arm7));
    EXPECT_EQ(mock.fd_calls, 1);
    EXPECT_EQ(st.pending_ack.result,
              static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted));

    // Exact redelivery (e.g., COP-P resync) must not re-execute, even if
    // validation state changed since the first delivery; it re-stages ACK.
    mock.fd_accept = false;
    st.pending_ack_valid = false;
    ASSERT_TRUE(rc::vehicle_handle_cmd_sdu(st, env, arm7));
    EXPECT_EQ(mock.fd_calls, 1);
    EXPECT_TRUE(st.pending_ack_valid);
    EXPECT_EQ(st.pending_ack.cmd_seq, 7U);
    EXPECT_EQ(st.pending_ack.result,
              static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted));

    // Same seq=7 but different command (e.g., station rebooted) must execute.
    mock.fd_accept = true;
    std::byte disarm7[rc::kCmdSduUserBytes] = {};
    to_span({rc::kVehicleCmdArmDisarm, 7, {0.0F, 0, 0, 0, 0}}, disarm7);
    ASSERT_TRUE(rc::vehicle_handle_cmd_sdu(st, env, disarm7));
    EXPECT_EQ(mock.fd_calls, 2);
    EXPECT_EQ(mock.last_fd_cmd, rc::VehicleFdCmd::kDisarm);

    // New seq=8 executes normally.
    std::byte arm8[rc::kCmdSduUserBytes] = {};
    to_span({rc::kVehicleCmdArmDisarm, 8, {1.0F, 0, 0, 0, 0}}, arm8);
    ASSERT_TRUE(rc::vehicle_handle_cmd_sdu(st, env, arm8));
    EXPECT_EQ(mock.fd_calls, 3);
    EXPECT_EQ(mock.last_fd_cmd, rc::VehicleFdCmd::kArm);
}

}  // namespace
