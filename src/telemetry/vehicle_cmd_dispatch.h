// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Vehicle-side telecommand validation, dispatch, and ACK staging.
// Extracted from ao_telemetry.cpp (Item 4 Step 4.3); validated FD dispatch and
// cmd_seq duplicate guard added in Post-Item-4 Safety PR 1 (C-M4).

#ifndef ROCKETCHIP_TELEMETRY_VEHICLE_CMD_DISPATCH_H
#define ROCKETCHIP_TELEMETRY_VEHICLE_CMD_DISPATCH_H

#include <cstddef>
#include <cstdint>
#include <span>

#include "rocketchip/command_ack.h"
#include "rocketchip/radio_config.h"
#include "rocketchip/time_sync.h"
#include "starcom_adapt/rc_sdu_codecs.h"

namespace rc {

// MAVLink command IDs handled on the Starcom command SDU uplink.
inline constexpr uint16_t kVehicleCmdFlightTermination = 185U;   // MAV_CMD_DO_FLIGHTTERMINATION
inline constexpr uint16_t kVehicleCmdArmDisarm         = 400U;   // MAV_CMD_COMPONENT_ARM_DISARM
inline constexpr uint16_t kVehicleCmdManualBeacon      = 31010U; // MAV_CMD_USER_1
inline constexpr uint16_t kVehicleCmdSetRadioConfig    = 31011U; // MAV_CMD_USER_2
inline constexpr uint16_t kVehicleCmdQueryRadioConfig  = 31012U; // MAV_CMD_USER_3
inline constexpr uint16_t kVehicleCmdTMinus            = kCmdTMinus;  // 31013U (MAV_CMD_USER_4)

enum class VehicleFdCmd : uint8_t {
    kArm    = 0,
    kDisarm = 1,
    kAbort  = 2,
};

struct SetRadioConfigRequest {
    uint16_t bw_khz;
    uint8_t  nav_hz;
    uint8_t  sf;
    uint8_t  cr;
    uint8_t  power_dbm;
};

struct VehicleCmdEnv {
    void* ctx = nullptr;
    bool (*process_fd_command)(VehicleFdCmd cmd, void* ctx) = nullptr;
    void (*notify_prearm_fail)(void* ctx) = nullptr;
    void (*publish_beacon_manual)(void* ctx) = nullptr;
    bool (*is_ground_state)(void* ctx) = nullptr;
    bool (*tx_high_power_enabled)(void* ctx) = nullptr;
    bool (*is_fsk_modem)(void* ctx) = nullptr;
    const RadioConfig* (*get_runtime_config)(void* ctx) = nullptr;
    void (*request_radio_config)(const RadioConfig& cfg, void* ctx) = nullptr;
    bool (*get_gps_sod)(uint32_t* sod_out, void* ctx) = nullptr;
};

struct VehicleCmdState {
    ccsds::CommandAckPayload pending_ack = {};
    bool                     pending_ack_valid = false;
    uint8_t                  reject_reason = 0;
    bool                     tminus_echo_valid = false;
    ccsds::TMinusAckData     tminus_echo = {};
    bool                     has_last_cmd = false;
    uint8_t                  last_cmd_raw[kCmdSduUserBytes] = {};
    uint8_t                  last_ack_result = 0;
    uint8_t                  last_reject_reason = 0;
    bool                     last_tminus_echo_valid = false;
    ccsds::TMinusAckData     last_tminus_echo = {};
};

bool vehicle_set_radio_power_ok(VehicleCmdState& st, const VehicleCmdEnv& env,
                                uint8_t new_pwr);

bool vehicle_validate_set_radio_config(VehicleCmdState& st,
                                       const VehicleCmdEnv& env,
                                       const RadioConfig& cur,
                                       const SetRadioConfigRequest& req);

uint8_t vehicle_dispatch_set_radio_config(VehicleCmdState& st,
                                          const VehicleCmdEnv& env,
                                          const CmdSduFields& cmd);

uint8_t vehicle_dispatch_tminus(VehicleCmdState& st, const VehicleCmdEnv& env,
                                const CmdSduFields& cmd);

uint8_t vehicle_dispatch_command(VehicleCmdState& st, const VehicleCmdEnv& env,
                                 const CmdSduFields& cmd);

void vehicle_stage_cmd_ack(VehicleCmdState& st, const VehicleCmdEnv& env,
                           const CmdSduFields& cmd, uint8_t ack_result);

// Unpacks a command SDU, dispatches the command, and stages pending_ack.
// Returns true if the SDU unpacked and an ACK was staged for transmission.
bool vehicle_handle_cmd_sdu(VehicleCmdState& st, const VehicleCmdEnv& env,
                            std::span<const std::byte> data);

}  // namespace rc

#endif  // ROCKETCHIP_TELEMETRY_VEHICLE_CMD_DISPATCH_H
