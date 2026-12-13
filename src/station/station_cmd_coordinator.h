// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Station-side tracked telecommand coordinator: pending state, FOP-P PLCW
// delivery latch (R-61), ExecAckLatch (R-68), retry stats, and ACK side
// effects (SET_RADIO_CONFIG, QUERY_RADIO_CONFIG, T-minus).
// Extracted from ao_telemetry.cpp (Item 4 Step 4.3).

#ifndef ROCKETCHIP_STATION_STATION_CMD_COORDINATOR_H
#define ROCKETCHIP_STATION_STATION_CMD_COORDINATOR_H

#include <cstdint>

#include "rocketchip/command_ack.h"
#include "rocketchip/radio_config.h"
#include "station/cmd_latch.h"

namespace rc {

// Retry counters (cumulative since boot). Indexed by CmdClass, not raw
// MAV_CMD, so the table stays bounded. "Other" is the long tail.
enum CmdClass : uint8_t {
    kCmdClassArm          = 0,   // MAV_CMD_COMPONENT_ARM_DISARM param1>0.5
    kCmdClassDisarm       = 1,   // MAV_CMD_COMPONENT_ARM_DISARM param1<0.5
    kCmdClassAbort        = 2,   // MAV_CMD_DO_FLIGHTTERMINATION
    kCmdClassSetConfig    = 3,   // MAV_CMD_USER_2
    kCmdClassQueryConfig  = 4,   // MAV_CMD_USER_3
    kCmdClassOther        = 5,   // fallthrough bucket
    kCmdClassCount        = 6,
};

struct StationCmdParams {
    float p1 = 0.0F;
    float p2 = 0.0F;
    float p3 = 0.0F;
    float p4 = 0.0F;
    float p5 = 0.0F;
};

struct StationRetryStats {
    uint32_t sent_count = 0;
    uint32_t first_try_ack_count = 0;  // delivered or ACK'd with no SE1 resend
    uint32_t retry_ack_count = 0;      // ACK after >=1 retry
    uint32_t fail_count = 0;           // not confirmed: FOP-P Initialize emptied Sent queue (R-61)
    uint32_t total_retries_used = 0;   // sum of SE1 resends over all deliveries and ACKs
};

struct StationPendingCmd {
    bool     pending = false;
    uint8_t  seq = 0;
    uint16_t cmd_id = 0;
    uint32_t sent_ms = 0;
    // SE1 resends of the Sent queue since this command was sent. Statistic only,
    // never a cap (211.0-B-6 7.2.3: FOP-P has no retry limit). Saturates at 255.
    uint8_t  resends = 0;
    bool     awaiting_confirmation = false;  // display timeout passed; FOP-P still holds frame
    StationCmdParams params = {};
};

struct StationLastCmdResult {
    bool     valid = false;
    bool     ok = false;
    uint16_t cmd_id = 0;
    uint16_t rtt_ms = 0;
    uint32_t at_ms = 0;
    bool     not_confirmed = false;  // ok==false because FOP-P Initialize emptied Sent queue
    bool     link_only = false;      // ok==true from PLCW: delivered over link, not "ran"
};

struct StationPendingCmdSnapshot {
    bool     pending = false;
    uint16_t cmd_id = 0;
    uint8_t  resends = 0;
    bool     awaiting_confirmation = false;
    bool     last_result_valid = false;
    bool     last_result_ok = false;
    bool     last_result_link_only = false;
    bool     last_result_not_confirmed = false;
    uint16_t last_cmd_id = 0;
    uint16_t last_rtt_ms = 0;
    uint32_t last_result_ms = 0;
};

struct StationCmdRetryRow {
    const char* name = nullptr;
    uint32_t    sent = 0;
    uint32_t    first_try = 0;
    uint32_t    retry_rescued = 0;
    uint32_t    failed = 0;
    uint32_t    total_retries_used = 0;
};

struct StationCmdEnv {
    void* ctx = nullptr;
    const RadioConfig* (*get_runtime_config)(void* ctx) = nullptr;
    bool (*tx_high_power_enabled)(void* ctx) = nullptr;
    void (*request_radio_config)(const RadioConfig& cfg, void* ctx) = nullptr;
    bool (*request_comm_change)(uint8_t catalog_idx, void* ctx) = nullptr;
    bool (*retarget_tminus_sod)(uint32_t sod, uint32_t now_ms, void* ctx) = nullptr;
    void (*note_tminus_latency)(bool valid, int32_t latency_s, void* ctx) = nullptr;
    bool (*get_station_gps_sod)(uint32_t* sod_out, void* ctx) = nullptr;
    bool (*consume_ack_suppress_fault)(void* ctx) = nullptr;
    bool enable_side_effects = false;
};

// Display timeout multiplier: 8 * ack_retry_timeout_ms before "awaiting confirmation".
inline constexpr uint8_t kCmdDisplayTimeoutSteps = 8U;

struct StationCmdCoordinator {
    StationPendingCmd    pending = {};
    CmdLatch             cmd_latch = {};
    ExecAckLatch         awaiting_exec_ack = {};
    StationLastCmdResult last_result = {};
    StationRetryStats    retry_stats[kCmdClassCount] = {};
    uint32_t             ack_retry_timeout_ms = 250U;
    uint8_t              cmd_seq = 0;
};

CmdClass classify_tracked_cmd(uint16_t cmd_id, float p1) noexcept;

const char* cmd_class_name(CmdClass c) noexcept;

void station_cmd_set_ack_retry_timeout_ms(StationCmdCoordinator& c,
                                          uint32_t timeout_ms) noexcept;

// Called when FOP-P builds a new SEQ frame (211.0-B-6 7.2.3.1.8 f).
void station_cmd_note_new_seq(StationCmdCoordinator& c, uint8_t fsn) noexcept;

// Station pre-send check before SET_RADIO_CONFIG leaves the radio.
bool station_cmd_presend_ok(StationCmdCoordinator& c, const StationCmdEnv& env,
                            uint16_t command, float p5, uint32_t now_ms);

// Arms pending state + CmdLatch for a new tracked command.
// Returns false (and leaves state untouched) if a command is already pending.
bool station_cmd_begin_send(StationCmdCoordinator& c, uint16_t command,
                            const StationCmdParams& params,
                            const CmdLatchFopView& fop, uint32_t now_ms,
                            uint8_t* seq_out);

// Called when packet build or COP-P submit fails before any frame left the station.
void station_cmd_release_unsent(StationCmdCoordinator& c,
                                uint32_t now_ms) noexcept;

// Vehicle execution ACK SDU (4.1.3.3 c). Matches either active pending cmd or
// post-PLCW ExecAckLatch (R-68).
bool station_cmd_apply_ack(StationCmdCoordinator& c, const StationCmdEnv& env,
                           const ccsds::CommandAckPayload& ack,
                           const CmdLatchFopView& fop, uint32_t now_ms);

// Advances FOP-P PLCW delivery / Initialize latch (R-61).
void station_cmd_step_delivery(StationCmdCoordinator& c,
                               const CmdLatchFopView& fop, uint32_t now_ms);

void station_cmd_get_pending_status(StationCmdCoordinator& c,
                                    const CmdLatchFopView& fop,
                                    StationPendingCmdSnapshot* out) noexcept;

uint8_t station_cmd_get_retry_stats(const StationCmdCoordinator& c,
                                    StationCmdRetryRow* rows,
                                    uint8_t max_rows) noexcept;

}  // namespace rc

#endif  // ROCKETCHIP_STATION_STATION_CMD_COORDINATOR_H
