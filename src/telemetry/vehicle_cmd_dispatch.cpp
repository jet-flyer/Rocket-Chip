// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Vehicle-side telecommand validation, dispatch, and ACK staging.
// Extracted from ao_telemetry.cpp (Item 4 Step 4.3).

#include "telemetry/vehicle_cmd_dispatch.h"

#include <math.h>
#include <string.h>

#include "rocketchip/radio_config_table.h"
#include "rocketchip/rc_log.h"

namespace rc {

namespace {

bool dispatch_fd_cmd(const VehicleCmdEnv& env, VehicleFdCmd fd_cmd,
                     const char* label) {
    const bool ok = (env.process_fd_command != nullptr) &&
                    env.process_fd_command(fd_cmd, env.ctx);
    if (!ok && (fd_cmd == VehicleFdCmd::kArm) &&
        (env.notify_prearm_fail != nullptr)) {
        env.notify_prearm_fail(env.ctx);
    }
    rc_log("[FD] radio %s %s\n", label, ok ? "accepted" : "denied");
    return ok;
}

void cache_cmd_outcome(VehicleCmdState& st, const uint8_t* user,
                       uint8_t ack_result) {
    st.has_last_cmd = true;
    memcpy(st.last_cmd_raw, user, kCmdSduUserBytes);
    st.last_ack_result        = ack_result;
    st.last_reject_reason     = st.reject_reason;
    st.last_tminus_echo_valid = st.tminus_echo_valid;
    st.last_tminus_echo       = st.tminus_echo;
}

void restore_cached_ack_state(VehicleCmdState& st) {
    st.reject_reason     = st.last_reject_reason;
    st.tminus_echo_valid = st.last_tminus_echo_valid;
    st.tminus_echo       = st.last_tminus_echo;
}

}  // namespace

bool vehicle_set_radio_power_ok(VehicleCmdState& st, const VehicleCmdEnv& env,
                                uint8_t new_pwr) {
    const bool allow = (env.tx_high_power_enabled != nullptr) &&
                       env.tx_high_power_enabled(env.ctx);
    const bool is_fsk = (env.is_fsk_modem != nullptr) &&
                        env.is_fsk_modem(env.ctx);
    const RadioPowerReject why = radio_power_reject_for_modem(new_pwr, allow, is_fsk);
    if (why == RadioPowerReject::kOk) {
        st.reject_reason = 0;
        return true;
    }
    st.reject_reason = static_cast<uint8_t>(why);
    rc_log("[CMD] SET denied — pwr=%u reason=%u %s\n",
           static_cast<unsigned>(new_pwr),
           static_cast<unsigned>(st.reject_reason),
           radio_power_reject_text(why));
    return false;
}

bool vehicle_validate_set_radio_config(VehicleCmdState& st,
                                       const VehicleCmdEnv& env,
                                       const RadioConfig& cur,
                                       const SetRadioConfigRequest& req) {
    const bool ground = (env.is_ground_state != nullptr) &&
                        env.is_ground_state(env.ctx);
    if (!ground) {
        rc_log("[CMD] SET denied — not ground state\n");
        return false;
    }
    if (!vehicle_set_radio_power_ok(st, env, req.power_dbm)) {
        return false;
    }
    if (!radio_config_sx1276_legal(req.bw_khz, req.nav_hz, req.sf, req.cr,
                                   req.power_dbm)) {
        rc_log("[CMD] SET denied — illegal BW=%u nav=%u SF=%u CR=%u pwr=%u\n",
               static_cast<unsigned>(req.bw_khz),
               static_cast<unsigned>(req.nav_hz),
               static_cast<unsigned>(req.sf),
               static_cast<unsigned>(req.cr),
               static_cast<unsigned>(req.power_dbm));
        return false;
    }
    if (!radio_config_nav_fits_hz(req.bw_khz, req.nav_hz, req.sf,
                                  kRadioConfigNavPltuBytes)) {
        rc_log("[CMD] SET denied — nav ToA does not fit %u Hz (BW=%u SF=%u)\n",
               static_cast<unsigned>(req.nav_hz),
               static_cast<unsigned>(req.bw_khz),
               static_cast<unsigned>(req.sf));
        return false;
    }
    const bool phy_changed =
        (req.bw_khz != cur.bandwidth_khz) || (req.nav_hz != cur.nav_rate_hz) ||
        (req.sf != cur.spreading_factor) || (req.cr != cur.coding_rate);
    if (phy_changed &&
        (radio_config_phy_catalog_index(req.bw_khz, req.nav_hz, req.sf, req.cr) ==
         kRadioConfigNoIndex)) {
        rc_log("[CMD] SET denied — PHY tuple not in COMM_CHANGE catalog "
               "BW=%u nav=%u SF=%u CR=%u\n",
               static_cast<unsigned>(req.bw_khz),
               static_cast<unsigned>(req.nav_hz),
               static_cast<unsigned>(req.sf),
               static_cast<unsigned>(req.cr));
        return false;
    }
    return true;
}

uint8_t vehicle_dispatch_set_radio_config(VehicleCmdState& st,
                                          const VehicleCmdEnv& env,
                                          const CmdSduFields& cmd) {
    st.reject_reason = 0;
    const SetRadioConfigRequest req{
        static_cast<uint16_t>(lroundf(cmd.p[0])),
        static_cast<uint8_t>(lroundf(cmd.p[1])),
        static_cast<uint8_t>(lroundf(cmd.p[2])),
        static_cast<uint8_t>(lroundf(cmd.p[3])),
        static_cast<uint8_t>(lroundf(cmd.p[4])),
    };
    const RadioConfig* cur = (env.get_runtime_config != nullptr)
        ? env.get_runtime_config(env.ctx)
        : nullptr;
    if ((cur == nullptr) ||
        !vehicle_validate_set_radio_config(st, env, *cur, req)) {
        return static_cast<uint8_t>(ccsds::CmdAckResult::kDenied);
    }
    // 211.0-B-6 §6.3.3.1.3: station initiates COMM_CHANGE after receiving kAccepted;
    // TX power-only updates apply locally without altering link PHY state.
    if ((req.power_dbm != cur->power_dbm) && (env.request_radio_config != nullptr)) {
        RadioConfig pwr_cfg = *cur;
        pwr_cfg.power_dbm = req.power_dbm;
        env.request_radio_config(pwr_cfg, env.ctx);
    }
    rc_log("[CMD] SET accepted BW=%u nav=%u SF=%u CR=%u pwr=%u\n",
           static_cast<unsigned>(req.bw_khz),
           static_cast<unsigned>(req.nav_hz),
           static_cast<unsigned>(req.sf),
           static_cast<unsigned>(req.cr),
           static_cast<unsigned>(req.power_dbm));
    return static_cast<uint8_t>(ccsds::CmdAckResult::kAccepted);
}

uint8_t vehicle_dispatch_tminus(VehicleCmdState& st, const VehicleCmdEnv& env,
                                const CmdSduFields& cmd) {
    st.tminus_echo_valid = false;
    uint32_t now_sod = 0;
    if ((env.get_gps_sod == nullptr) || !env.get_gps_sod(&now_sod, env.ctx)) {
        rc_log("[CMD] T- denied — vehicle has no GPS time\n");
        return static_cast<uint8_t>(ccsds::CmdAckResult::kDenied);
    }
    uint32_t accepted = 0;
    if (cmd.p[0] < 0.5F) {
        const int minutes = static_cast<int>(lroundf(cmd.p[1]));
        if (minutes < 1 || minutes > 1440) {
            return static_cast<uint8_t>(ccsds::CmdAckResult::kDenied);
        }
        accepted = (now_sod + (static_cast<uint32_t>(minutes) * 60U)) %
                   kSodPerDay;
    } else {
        const int sod = static_cast<int>(lroundf(cmd.p[1]));
        if (sod < 0 || sod >= static_cast<int>(kSodPerDay)) {
            return static_cast<uint8_t>(ccsds::CmdAckResult::kDenied);
        }
        accepted = static_cast<uint32_t>(sod);
    }
    st.tminus_echo.accepted_sod = accepted;
    st.tminus_echo.vehicle_now_sod = now_sod;
    st.tminus_echo_valid = true;
    rc_log("[CMD] T- accepted sod=%lu\n", static_cast<unsigned long>(accepted));
    return static_cast<uint8_t>(ccsds::CmdAckResult::kAccepted);
}

uint8_t vehicle_dispatch_command(VehicleCmdState& st, const VehicleCmdEnv& env,
                                 const CmdSduFields& cmd) {
    uint8_t ack_result = static_cast<uint8_t>(ccsds::CmdAckResult::kAccepted);
    switch (cmd.cmd_id) {
    case kVehicleCmdArmDisarm: {
        const VehicleFdCmd fd_cmd = (cmd.p[0] > 0.5F)
            ? VehicleFdCmd::kArm
            : VehicleFdCmd::kDisarm;
        const char* label = (fd_cmd == VehicleFdCmd::kArm) ? "ARM" : "DISARM";
        if (!dispatch_fd_cmd(env, fd_cmd, label)) {
            ack_result = static_cast<uint8_t>(ccsds::CmdAckResult::kDenied);
        }
        break;
    }
    case kVehicleCmdFlightTermination:
        if (!dispatch_fd_cmd(env, VehicleFdCmd::kAbort, "ABORT")) {
            ack_result = static_cast<uint8_t>(ccsds::CmdAckResult::kDenied);
        }
        break;
    case kVehicleCmdManualBeacon:
        if (env.publish_beacon_manual != nullptr) {
            env.publish_beacon_manual(env.ctx);
        }
        break;
    case kVehicleCmdSetRadioConfig:
        ack_result = vehicle_dispatch_set_radio_config(st, env, cmd);
        break;
    case kVehicleCmdQueryRadioConfig:
        // Read-only; echo fields populated in vehicle_stage_cmd_ack.
        break;
    case kVehicleCmdTMinus:
        ack_result = vehicle_dispatch_tminus(st, env, cmd);
        break;
    default:
        ack_result = static_cast<uint8_t>(ccsds::CmdAckResult::kDenied);
        break;
    }
    return ack_result;
}

void vehicle_stage_cmd_ack(VehicleCmdState& st, const VehicleCmdEnv& env,
                           const CmdSduFields& cmd, uint8_t ack_result) {
    st.pending_ack = {};
    st.pending_ack.cmd_seq  = cmd.seq;
    st.pending_ack.cmd_id   = cmd.cmd_id;
    st.pending_ack.result   = ack_result;
    st.pending_ack.reserved = st.reject_reason;
    st.reject_reason = 0;
    if (cmd.cmd_id == kVehicleCmdQueryRadioConfig) {
        const RadioConfig* cur = (env.get_runtime_config != nullptr)
            ? env.get_runtime_config(env.ctx)
            : nullptr;
        if (cur != nullptr) {
            st.pending_ack.payload_kind        = ccsds::AckPayloadKind::kRadioConfig;
            st.pending_ack.radio_cfg.bw_khz    = cur->bandwidth_khz;
            st.pending_ack.radio_cfg.nav_hz    = cur->nav_rate_hz;
            st.pending_ack.radio_cfg.sf        = cur->spreading_factor;
            st.pending_ack.radio_cfg.cr        = cur->coding_rate;
            st.pending_ack.radio_cfg.power_dbm = cur->power_dbm;
        } else {
            st.pending_ack.payload_kind = ccsds::AckPayloadKind::kNone;
        }
    } else if ((cmd.cmd_id == kVehicleCmdTMinus) && st.tminus_echo_valid) {
        st.pending_ack.payload_kind = ccsds::AckPayloadKind::kTMinusEcho;
        st.pending_ack.tminus       = st.tminus_echo;
    } else {
        st.pending_ack.payload_kind = ccsds::AckPayloadKind::kNone;
    }
    st.pending_ack_valid = true;
}

bool vehicle_handle_cmd_sdu(VehicleCmdState& st, const VehicleCmdEnv& env,
                            std::span<const std::byte> data) {
    CmdSduFields fields{};
    uint8_t user[kCmdSduUserBytes];
    if (data.size() != kCmdSduUserBytes) {
        return false;
    }
    for (std::size_t i = 0; i < kCmdSduUserBytes; ++i) {
        user[i] = static_cast<uint8_t>(data[i]);
    }
    if (!unpack_cmd_sdu_user(user, kCmdSduUserBytes, fields)) {
        return false;
    }
    rc_log("[SC] cmd SDU id=%u seq=%u\n",
           static_cast<unsigned>(fields.cmd_id),
           static_cast<unsigned>(fields.seq));
    if (st.has_last_cmd &&
        (memcmp(st.last_cmd_raw, user, kCmdSduUserBytes) == 0)) {
        rc_log("[CMD] dup seq=%u id=%u (re-ACK)\n",
               static_cast<unsigned>(fields.seq),
               static_cast<unsigned>(fields.cmd_id));
        restore_cached_ack_state(st);
        vehicle_stage_cmd_ack(st, env, fields, st.last_ack_result);
        return true;
    }
    const uint8_t ack_result = vehicle_dispatch_command(st, env, fields);
    cache_cmd_outcome(st, user, ack_result);
    vehicle_stage_cmd_ack(st, env, fields, ack_result);
    return true;
}

}  // namespace rc
