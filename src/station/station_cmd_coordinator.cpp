// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Station-side tracked telecommand coordinator.
// Extracted from ao_telemetry.cpp (Item 4 Step 4.3).

#include "station/station_cmd_coordinator.h"

#include <math.h>

#include "rocketchip/radio_config_table.h"
#include "rocketchip/rc_log.h"
#include "rocketchip/time_sync.h"

namespace rc {

namespace {

constexpr uint16_t kMavCmdFlightTermination = 185U;   // MAV_CMD_DO_FLIGHTTERMINATION
constexpr uint16_t kMavCmdArmDisarm         = 400U;   // MAV_CMD_COMPONENT_ARM_DISARM
constexpr uint16_t kMavCmdSetRadioConfig    = 31011U; // MAV_CMD_USER_2
constexpr uint16_t kMavCmdQueryRadioConfig  = 31012U; // MAV_CMD_USER_3

void sync_resends(StationCmdCoordinator& c,
                  const CmdLatchFopView& fop) noexcept {
    if (!c.pending.pending) {
        return;
    }
    const uint32_t resends = fop.retransmit_n - c.cmd_latch.retransmit_base;
    c.pending.resends = (resends > 255U) ? static_cast<uint8_t>(255)
                                         : static_cast<uint8_t>(resends);
}

struct AckOutcome {
    uint16_t cmd_id;
    float    p1;
    uint8_t  resends_at_ack;
    uint32_t rtt_ms;
    uint32_t now_ms;
    bool     accepted;
    bool     link_only;
};

void record_ack_outcome(StationCmdCoordinator& c,
                        const AckOutcome& o) noexcept {
    c.last_result.valid     = true;
    c.last_result.ok        = o.accepted;
    c.last_result.link_only = o.link_only;
    c.last_result.cmd_id    = o.cmd_id;
    c.last_result.rtt_ms    = (o.rtt_ms > 0xFFFFU)
        ? static_cast<uint16_t>(0xFFFFU)
        : static_cast<uint16_t>(o.rtt_ms);
    c.last_result.at_ms     = o.now_ms;

    const CmdClass cls = classify_tracked_cmd(o.cmd_id, o.p1);
    c.retry_stats[cls].total_retries_used += o.resends_at_ack;
    if (o.resends_at_ack == 0U) {
        c.retry_stats[cls].first_try_ack_count++;
    } else {
        c.retry_stats[cls].retry_ack_count++;
    }
}

void log_cmd_ack_result(uint8_t seq, bool accepted, uint8_t reason) {
    if (accepted) {
        rc_log("[CMD] ACK'd (seq=%u)\n", static_cast<unsigned>(seq));
        return;
    }
    if (reason == 0U) {
        rc_log("[CMD] DENIED (seq=%u)\n", static_cast<unsigned>(seq));
        return;
    }
    const auto why = static_cast<RadioPowerReject>(reason);
    rc_log("[CMD] DENIED (seq=%u) reason=%u %s\n",
           static_cast<unsigned>(seq), static_cast<unsigned>(reason),
           radio_power_reject_text(why));
}

void on_set_radio_ack(const StationCmdEnv& env,
                      const StationCmdParams& params) {
    const RadioConfig* cur = (env.get_runtime_config != nullptr)
        ? env.get_runtime_config(env.ctx)
        : nullptr;
    if (cur == nullptr) {
        return;
    }
    const uint16_t new_bw  = static_cast<uint16_t>(lroundf(params.p1));
    const uint8_t  new_nav = static_cast<uint8_t>(lroundf(params.p2));
    const uint8_t  new_sf  = static_cast<uint8_t>(lroundf(params.p3));
    const uint8_t  new_cr  = static_cast<uint8_t>(lroundf(params.p4));
    const uint8_t  new_pwr = static_cast<uint8_t>(lroundf(params.p5));
    if ((new_pwr != cur->power_dbm) && (env.request_radio_config != nullptr)) {
        RadioConfig pwr_cfg = *cur;
        pwr_cfg.power_dbm = new_pwr;
        env.request_radio_config(pwr_cfg, env.ctx);
        rc_log("[CMD] station TX power -> %u dBm\n",
               static_cast<unsigned>(new_pwr));
    }
    const bool phy_changed =
        (new_bw != cur->bandwidth_khz) || (new_nav != cur->nav_rate_hz) ||
        (new_sf != cur->spreading_factor) || (new_cr != cur->coding_rate);
    if (!phy_changed) {
        return;
    }
    const uint8_t idx =
        radio_config_phy_catalog_index(new_bw, new_nav, new_sf, new_cr);
    if (idx == kRadioConfigNoIndex) {
        rc_log("[CMD] SET_RADIO_CONFIG COMM_CHANGE refused "
               "BW=%u nav=%u SF=%u CR=%u\n",
               static_cast<unsigned>(new_bw),
               static_cast<unsigned>(new_nav),
               static_cast<unsigned>(new_sf),
               static_cast<unsigned>(new_cr));
        return;
    }
    if ((env.request_comm_change == nullptr) ||
        !env.request_comm_change(idx, env.ctx)) {
        rc_log("[CMD] SET_RADIO_CONFIG COMM_CHANGE refused idx=%u\n",
               static_cast<unsigned>(idx));
        return;
    }
    rc_log("[CMD] SET_RADIO_CONFIG COMM_CHANGE queued idx=%u "
           "BW=%u nav=%u SF=%u CR=%u\n",
           static_cast<unsigned>(idx),
           static_cast<unsigned>(new_bw),
           static_cast<unsigned>(new_nav),
           static_cast<unsigned>(new_sf),
           static_cast<unsigned>(new_cr));
}

void on_query_ack(const ccsds::CommandAckPayload& ack) {
    if (ack.cfg_bw_khz == 0U) {
        return;
    }
    rc_log("[CMD] vehicle config: BW=%u nav=%u SF=%u CR=%u\n",
           static_cast<unsigned>(ack.cfg_bw_khz),
           static_cast<unsigned>(ack.cfg_nav_hz),
           static_cast<unsigned>(ack.cfg_sf),
           static_cast<unsigned>(ack.cfg_cr));
}

void on_tminus_ack(const StationCmdEnv& env,
                   const ccsds::CommandAckPayload& ack, uint32_t now_ms) {
    const uint64_t packed = static_cast<uint64_t>(ack.cfg_bw_khz) |
        (static_cast<uint64_t>(ack.cfg_nav_hz) << 16) |
        (static_cast<uint64_t>(ack.cfg_sf) << 24) |
        (static_cast<uint64_t>(ack.cfg_cr) << 32);
    uint32_t accepted_sod = 0;
    uint32_t vehicle_now = 0;
    tminus_unpack_echo(packed, &accepted_sod, &vehicle_now);
    const bool retargeted = (env.retarget_tminus_sod != nullptr) &&
                            env.retarget_tminus_sod(accepted_sod, now_ms, env.ctx);
    uint32_t station_sod = 0;
    const bool station_gps = (env.get_station_gps_sod != nullptr) &&
                             env.get_station_gps_sod(&station_sod, env.ctx);
    if (env.note_tminus_latency != nullptr) {
        if (station_gps) {
            env.note_tminus_latency(true, link_latency_s(station_sod, vehicle_now),
                                    env.ctx);
        } else {
            env.note_tminus_latency(false, 0, env.ctx);
        }
    }
    rc_log("[CMD] T- vehicle sod=%lu%s\n",
           static_cast<unsigned long>(accepted_sod),
           retargeted ? "" : " (station has no GPS time)");
}

void dispatch_side_effects(const StationCmdEnv& env,
                           const ccsds::CommandAckPayload& ack,
                           uint16_t cmd_id, const StationCmdParams& params,
                           uint32_t now_ms) {
    if (!env.enable_side_effects) {
        return;
    }
    if (cmd_id == kMavCmdSetRadioConfig) {
        on_set_radio_ack(env, params);
    } else if (cmd_id == kMavCmdQueryRadioConfig) {
        on_query_ack(ack);
    } else if (cmd_id == kCmdTMinus) {
        on_tminus_ack(env, ack, now_ms);
    }
}

}  // namespace

CmdClass classify_tracked_cmd(uint16_t cmd_id, float p1) noexcept {
    if (cmd_id == kMavCmdArmDisarm) {
        return (p1 > 0.5F) ? kCmdClassArm : kCmdClassDisarm;
    }
    if (cmd_id == kMavCmdFlightTermination) {
        return kCmdClassAbort;
    }
    if (cmd_id == kMavCmdSetRadioConfig) {
        return kCmdClassSetConfig;
    }
    if (cmd_id == kMavCmdQueryRadioConfig) {
        return kCmdClassQueryConfig;
    }
    return kCmdClassOther;
}

const char* cmd_class_name(CmdClass c) noexcept {
    switch (c) {
    case kCmdClassArm:         return "ARM";
    case kCmdClassDisarm:      return "DISARM";
    case kCmdClassAbort:       return "ABORT";
    case kCmdClassSetConfig:   return "SET_CFG";
    case kCmdClassQueryConfig: return "QRY_CFG";
    case kCmdClassOther:       return "OTHER";
    case kCmdClassCount:       return "?";
    }
    return "?";
}

void station_cmd_set_ack_retry_timeout_ms(StationCmdCoordinator& c,
                                          uint32_t timeout_ms) noexcept {
    if (timeout_ms < 100U) {
        timeout_ms = 100U;
    }
    if (timeout_ms > 5000U) {
        timeout_ms = 5000U;
    }
    c.ack_retry_timeout_ms = timeout_ms;
}

void station_cmd_note_new_seq(StationCmdCoordinator& c, uint8_t fsn) noexcept {
    if (c.cmd_latch.active && !c.cmd_latch.ns_known) {
        cmd_latch_note_new_seq(c.cmd_latch, fsn);
    }
}

bool station_cmd_presend_ok(StationCmdCoordinator& c, const StationCmdEnv& env,
                            uint16_t command, float p5, uint32_t now_ms) {
    if (command != kMavCmdSetRadioConfig) {
        return true;
    }
    const long rounded = lroundf(p5);
    const uint8_t pwr = ((rounded < 0) || (rounded > 255))
        ? static_cast<uint8_t>(0)
        : static_cast<uint8_t>(rounded);
    const bool allow = (env.tx_high_power_enabled != nullptr) &&
                       env.tx_high_power_enabled(env.ctx);
    const RadioPowerReject why = radio_power_reject(pwr, allow);
    if (why == RadioPowerReject::kOk) {
        return true;
    }
    rc_log("[CMD] SET rejected pre-send pwr=%u reason=%u %s\n",
           static_cast<unsigned>(pwr),
           static_cast<unsigned>(static_cast<uint8_t>(why)),
           radio_power_reject_text(why));
    c.last_result.valid  = true;
    c.last_result.ok     = false;
    c.last_result.cmd_id = command;
    c.last_result.rtt_ms = 0;
    c.last_result.at_ms  = now_ms;
    return false;
}

bool station_cmd_begin_send(StationCmdCoordinator& c, uint16_t command,
                            const StationCmdParams& params,
                            const CmdLatchFopView& fop, uint32_t now_ms,
                            uint8_t* seq_out) {
    // 211.0 7.2.3 SE1: resend the Sent-queue; do not mint a new N(S).
    if (c.pending.pending) {
        rc_log("[CMD] skip submit, FOP resends pending %u\n",
               static_cast<unsigned>(c.pending.cmd_id));
        return false;
    }
    const uint8_t seq = c.cmd_seq++;
    c.pending.pending               = true;
    c.pending.seq                   = seq;
    c.pending.cmd_id                = command;
    c.pending.sent_ms               = now_ms;
    c.pending.resends               = 0U;
    c.pending.awaiting_confirmation = false;
    c.pending.params                = params;

    cmd_latch_arm(c.cmd_latch, fop, now_ms);
    c.awaiting_exec_ack.clear();

    const CmdClass cls = classify_tracked_cmd(command, params.p1);
    c.retry_stats[cls].sent_count++;

    c.last_result.valid         = false;
    c.last_result.not_confirmed = false;
    c.last_result.link_only     = false;

    if (seq_out != nullptr) {
        *seq_out = seq;
    }
    return true;
}

void station_cmd_release_unsent(StationCmdCoordinator& c,
                                uint32_t now_ms) noexcept {
    c.last_result.valid  = true;
    c.last_result.ok     = false;
    c.last_result.cmd_id = c.pending.cmd_id;
    c.last_result.rtt_ms = 0;
    c.last_result.at_ms  = now_ms;
    c.pending.pending    = false;
    c.cmd_latch.active   = false;
}

bool station_cmd_apply_ack(StationCmdCoordinator& c, const StationCmdEnv& env,
                           const ccsds::CommandAckPayload& ack,
                           const CmdLatchFopView& fop, uint32_t now_ms) {
    if ((env.consume_ack_suppress_fault != nullptr) &&
        env.consume_ack_suppress_fault(env.ctx)) {
        return true;
    }
    const bool match_pending = c.pending.pending &&
        (ack.cmd_seq == c.pending.seq) && (ack.cmd_id == c.pending.cmd_id);
    const bool match_delivered = !match_pending &&
        c.awaiting_exec_ack.match_and_consume(ack.cmd_seq, ack.cmd_id);
    if (!match_pending && !match_delivered) {
        rc_log("[CMD] ack ignore seq=%u id=%u pend=%u\n",
               static_cast<unsigned>(ack.cmd_seq),
               static_cast<unsigned>(ack.cmd_id),
               c.pending.pending ? 1U : 0U);
        return true;
    }
    const uint16_t matched_cmd = match_pending
        ? c.pending.cmd_id : c.awaiting_exec_ack.cmd_id;
    const uint32_t sent_ms = match_pending
        ? c.pending.sent_ms : c.awaiting_exec_ack.sent_ms;
    const StationCmdParams params = match_pending
        ? c.pending.params
        : StationCmdParams{c.awaiting_exec_ack.p[0], c.awaiting_exec_ack.p[1],
                           c.awaiting_exec_ack.p[2], c.awaiting_exec_ack.p[3],
                           c.awaiting_exec_ack.p[4]};
    const uint32_t rtt_ms = static_cast<uint32_t>(now_ms - sent_ms);
    const bool accepted =
        (ack.result == static_cast<uint8_t>(ccsds::CmdAckResult::kAccepted));
    if (match_pending) {
        sync_resends(c, fop);
        const uint8_t resends_at_ack = c.pending.resends;
        c.pending.pending  = false;
        c.cmd_latch.active = false;
        c.awaiting_exec_ack.clear();
        record_ack_outcome(c, AckOutcome{
            matched_cmd, params.p1, resends_at_ack, rtt_ms, now_ms, accepted, false});
    } else {
        c.last_result.valid     = true;
        c.last_result.ok        = accepted;
        c.last_result.link_only = false;
        c.last_result.cmd_id    = matched_cmd;
        c.last_result.rtt_ms    = (rtt_ms > 0xFFFFU)
            ? static_cast<uint16_t>(0xFFFFU)
            : static_cast<uint16_t>(rtt_ms);
        c.last_result.at_ms     = now_ms;
    }
    log_cmd_ack_result(ack.cmd_seq, accepted, ack.reserved);
    if (accepted) {
        dispatch_side_effects(env, ack, matched_cmd, params, now_ms);
    }
    return true;
}

void station_cmd_step_delivery(StationCmdCoordinator& c,
                               const CmdLatchFopView& fop, uint32_t now_ms) {
    if (!c.pending.pending || !c.cmd_latch.active) {
        return;
    }
    const uint32_t display_timeout_ms =
        static_cast<uint32_t>(kCmdDisplayTimeoutSteps) * c.ack_retry_timeout_ms;
    const CmdLatchStep step = cmd_latch_step(
        c.cmd_latch, fop, now_ms, display_timeout_ms);
    sync_resends(c, fop);
    c.pending.awaiting_confirmation = step.awaiting_confirmation;
    if (step.event == CmdLatchEvent::kNotConfirmed) {
        rc_log("[CMD] seq=%u not confirmed: FOP-P Initialize emptied the Sent queue\n",
               static_cast<unsigned>(c.pending.seq));
        c.last_result.valid         = true;
        c.last_result.ok            = false;
        c.last_result.not_confirmed = true;
        c.last_result.cmd_id        = c.pending.cmd_id;
        c.last_result.rtt_ms        = 0;
        c.last_result.at_ms         = now_ms;
        c.retry_stats[classify_tracked_cmd(c.pending.cmd_id, c.pending.params.p1)]
            .fail_count++;
        c.pending.pending               = false;
        c.pending.awaiting_confirmation = false;
        c.awaiting_exec_ack.clear();
        return;
    }
    if (step.event == CmdLatchEvent::kNone) {
        return;
    }
    if (step.event == CmdLatchEvent::kDeliveredLinkLate) {
        rc_log("[CMD] seq=%u delivered late (link, PLCW)\n",
               static_cast<unsigned>(c.pending.seq));
    }
    const uint32_t rtt_ms = static_cast<uint32_t>(now_ms - c.pending.sent_ms);
    rc_log("[CMD] delivered (link, PLCW) seq=%u; the vehicle ACK says if it ran\n",
           static_cast<unsigned>(c.pending.seq));
    record_ack_outcome(c, AckOutcome{
        c.pending.cmd_id, c.pending.params.p1, c.pending.resends, rtt_ms,
        now_ms, true, true});
    const float raw_params[5] = {
        c.pending.params.p1, c.pending.params.p2, c.pending.params.p3,
        c.pending.params.p4, c.pending.params.p5};
    c.awaiting_exec_ack.arm(c.pending.seq, c.pending.cmd_id,
                            c.pending.sent_ms, raw_params);
    c.pending.pending               = false;
    c.pending.awaiting_confirmation = false;
    c.cmd_latch.active              = false;
}

void station_cmd_get_pending_status(StationCmdCoordinator& c,
                                    const CmdLatchFopView& fop,
                                    StationPendingCmdSnapshot* out) noexcept {
    if (out == nullptr) {
        return;
    }
    out->pending = c.pending.pending;
    out->cmd_id  = c.pending.cmd_id;
    sync_resends(c, fop);
    out->resends = c.pending.resends;
    out->awaiting_confirmation = c.pending.pending &&
                                 c.pending.awaiting_confirmation;
    out->last_result_not_confirmed = c.last_result.not_confirmed;
    out->last_result_link_only     = c.last_result.link_only;
    out->last_result_valid         = c.last_result.valid;
    out->last_result_ok            = c.last_result.ok;
    out->last_cmd_id               = c.last_result.cmd_id;
    out->last_rtt_ms               = c.last_result.rtt_ms;
    out->last_result_ms            = c.last_result.at_ms;
}

uint8_t station_cmd_get_retry_stats(const StationCmdCoordinator& c,
                                    StationCmdRetryRow* rows,
                                    uint8_t max_rows) noexcept {
    uint8_t n = 0;
    for (uint8_t i = 0;
         (i < static_cast<uint8_t>(kCmdClassCount)) && (n < max_rows); ++i) {
        rows[n].name               = cmd_class_name(static_cast<CmdClass>(i));
        rows[n].sent               = c.retry_stats[i].sent_count;
        rows[n].first_try          = c.retry_stats[i].first_try_ack_count;
        rows[n].retry_rescued      = c.retry_stats[i].retry_ack_count;
        rows[n].failed             = c.retry_stats[i].fail_count;
        rows[n].total_retries_used = c.retry_stats[i].total_retries_used;
        n++;
    }
    return n;
}

}  // namespace rc
