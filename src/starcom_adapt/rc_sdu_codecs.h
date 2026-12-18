// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Explicit big-endian C++20 SDU codecs for Rocket-Chip Starcom Space Packets
// (Item 4 Step 4.4a). Replaces little-endian memcpy nav_sdu.{h,cpp} and
// cmd_sdu.{h,cpp}.
//
// Directional APIDs (CCSDS 133.0-B-2 §3.3.2.2, §4.1.3.3.4.2):
//   0x001 Nav TM    (secondary_header = true,  51 B: 6 B CUC L2 + 40 B nav + 1 B flags + 4 B CUC L1 TAI)
//   0x002 Diag TM   (secondary_header = true,  37 B: 6 B CUC L2 + 31 B link/time correlation)
//   0x003 Cmd TC    (secondary_header = false, 24 B: cmd_id BE + seq + pad + 5x float32 BE)
//   0x006 CmdAck TM (secondary_header = false, 6/12/14 B: 6 B base + typed sub-payload)
//
// Time codes (CCSDS 301.0-B-4 §3.2):
//   - CUC Level 2 (implicit P-field 0x2E): 4 coarse s + 2 fine (1/65536 s) monotonic/MET
//   - CUC Level 1 (implicit P-field 0x1C): 4 coarse s TAI since 1958-01-01 (0 when uncorrelated)

#ifndef ROCKETCHIP_STARCOM_ADAPT_RC_SDU_CODECS_H
#define ROCKETCHIP_STARCOM_ADAPT_RC_SDU_CODECS_H

#include <array>
#include <cstddef>
#include <cstdint>

#include "rocketchip/command_ack.h"
#include "rocketchip/telemetry_state.h"

namespace rc {

// ============================================================================
// CCSDS 301.0-B-4 §3.2 CUC Time Code Constants & Helpers
// ============================================================================

// Implicit P-field octets (301.0-B-4 §3.2.2):
//   0x2E = 0_010_11_10: no ext, Level 2 agency epoch, 4 coarse octets, 2 fine octets
//   0x1C = 0_001_11_00: no ext, Level 1 1958-01-01 TAI, 4 coarse octets, 0 fine octets
inline constexpr uint8_t kCucL2PField = 0x2EU;
inline constexpr uint8_t kCucL1PField = 0x1CU;

// Seconds between 1958-01-01T00:00:00 and 1970-01-01T00:00:00 (4,383 days).
inline constexpr uint32_t kTaiUnixEpochOffsetS = 378691200U;
// Seconds between 1958-01-01T00:00:00 TAI and 1980-01-06T00:00:00 GPS (8,040 d + 19 s).
inline constexpr uint32_t kTaiGpsEpochOffsetS  = 694656019U;
// Current TAI - UTC offset (2017-01-01 through 2026+: 19 s TAI-GPS + 18 s GPS-UTC).
inline constexpr uint32_t kTaiMinusUtcS        = 37U;
// Minimum correlated CUC L1 TAI value corresponding to 1970-01-01T00:00:00 UTC.
inline constexpr uint32_t kTaiMinValidUtcS     = kTaiUnixEpochOffsetS + kTaiMinusUtcS;

struct CucLevel2Time {
    uint32_t coarse_s = 0;     // Whole seconds since agency epoch (boot or MET T0)
    uint16_t fine_subsec = 0;  // Fractional second in units of 1/65536 s
};

struct CucLevel1Tai {
    uint32_t tai_seconds = 0;  // Whole TAI seconds since 1958-01-01 (0 if uncorrelated)
    bool     correlated = false;
};

struct CivilUtcFields {
    uint16_t year = 0;    // Full calendar year (e.g., 2026)
    uint8_t  month = 0;   // 1..12
    uint8_t  day = 0;     // 1..31
    uint8_t  hour = 0;    // 0..23
    uint8_t  minute = 0;  // 0..59
    uint8_t  second = 0;  // 0..59
};

CucLevel2Time cuc_l2_from_ms(uint32_t ms) noexcept;
uint32_t cuc_l2_to_ms(CucLevel2Time t) noexcept;

// Converts GPS/UTC civil date+time (2000..2093) into CUC Level 1 TAI seconds.
// Returns correlated=false (tai_seconds=0) if date/time is invalid or out of range.
CucLevel1Tai cuc_l1_from_utc(const CivilUtcFields& utc) noexcept;
bool cuc_l1_to_utc(uint32_t tai_seconds, CivilUtcFields* out) noexcept;

// Exact integer CUC (5,3) 40b coarse s + 24b fine (1/2^24 s) and CUC (1,2)
// 8b coarse s + 16b fine (1/65536 s) helpers for Type 2 TIME DISTRIBUTION SPDU.
void cuc53_from_tai_us(uint64_t tai_us, uint64_t* coarse_s,
                       uint32_t* fine_24) noexcept;
uint64_t cuc53_to_tai_us(uint64_t coarse_s, uint32_t fine_24) noexcept;
void cuc12_from_us(uint32_t delay_us, uint8_t* coarse_s,
                   uint16_t* fine_16) noexcept;
uint32_t cuc12_to_us(uint8_t coarse_s, uint16_t fine_16) noexcept;

// Helper to convert monotonic TAI microseconds into CUC Level 1 (4,2) pair.
void cuc42_from_tai_us(uint64_t tai_us, uint32_t* coarse_s,
                       uint16_t* fine_16) noexcept;
uint64_t cuc42_to_tai_us(uint32_t coarse_s, uint16_t fine_16) noexcept;

// ============================================================================
// Wire SDU Sizes
// ============================================================================

inline constexpr uint8_t kNavSduCucL2Bytes      = 6U;   // Secondary header: CUC L2 (4,2)
inline constexpr uint8_t kNavSduUserBytes       = 51U;  // 6 CUC L2 + 40 nav + 1 flags + 4 CUC L1 TAI
inline constexpr uint8_t kCmdSduUserBytes       = 24U;  // u16 cmd_id + u8 seq + u8 pad + 5x f32 BE
inline constexpr uint8_t kCmdSduP2Offset        = 12U;  // Byte offset of p[2] in Cmd SDU
inline constexpr uint8_t kCmdSduP4Offset        = 20U;  // Byte offset of p[4] in Cmd SDU

inline constexpr uint8_t kAckSduBaseBytes        = 6U;   // seq + cmd_id(2) + result + reject + kind
inline constexpr uint8_t kAckSduNoneBytes        = 6U;
inline constexpr uint8_t kAckSduRadioConfigBytes = 12U;  // base(6) + bw(2)+nav+sf+cr+pwr
inline constexpr uint8_t kAckSduTMinusBytes      = 14U;  // base(6) + accepted_sod(4)+veh_now(4)
inline constexpr uint8_t kAckSduMaxUserBytes     = 14U;
inline constexpr uint8_t kDiagSduUserBytes       = 37U;  // 6 CUC L2 + 31 B link/time diag

inline constexpr uint8_t kDiagFlagFskActive      = 0x01U;
inline constexpr uint8_t kDiagFlagTaiCorrelated  = 0x02U;
inline constexpr uint8_t kDiagFlagTimeDistSynced = 0x04U;
inline constexpr uint8_t kDiagFlagTxTagValid     = 0x08U;
inline constexpr uint8_t kDiagFlagRxTagValid     = 0x10U;

struct DiagTmFields {
    uint32_t met_ms = 0U;
    uint8_t  flags = 0U;
    uint8_t  tx_rate_idx = 0U;
    uint8_t  rx_rate_idx = 0U;
    uint8_t  last_tx_fsn = 0U;
    uint8_t  last_rx_fsn = 0U;
    int16_t  last_rssi_dbm = 0;
    int32_t  last_fei_hz = 0;
    uint32_t tx_tag_coarse_s = 0U;
    uint16_t tx_tag_fine = 0U;
    uint32_t rx_tag_coarse_s = 0U;
    uint16_t rx_tag_fine = 0U;
    int32_t  corr_err_us = 0;
    uint16_t time_dist_rx_count = 0U;
    uint16_t rx_crc_errors = 0U;
};

// ============================================================================
// Telecommand SDU Fields (APID 0x003, TC)
// ============================================================================

struct CmdSduFields {
    uint16_t cmd_id;
    uint8_t  seq;  // Preserved for C-M4 duplicate guard
    std::array<float, 5> p;
};

// ============================================================================
// Big-Endian Pack / Unpack API
// ============================================================================

// Nav TM (APID 0x001): encodes 6 B CUC L2 secondary header + 45 B big-endian body.
uint8_t pack_nav_sdu_user(uint8_t* out, uint8_t out_len,
                          const TelemetryState& telem) noexcept;

bool unpack_nav_sdu_user(const uint8_t* in, uint8_t in_len,
                         TelemetryState* telem) noexcept;

// Cmd TC (APID 0x003): explicit big-endian cmd_id, seq, and 5 IEEE-754 float32 params.
uint8_t pack_cmd_sdu_user(uint8_t* out, uint8_t out_len,
                          const CmdSduFields& f) noexcept;

bool unpack_cmd_sdu_user(const uint8_t* in, uint8_t in_len,
                         CmdSduFields& f) noexcept;

// CmdAck TM (APID 0x006): explicit big-endian base header + typed sub-payload.
// Returns 6 (kNone), 12 (kRadioConfig), or 14 (kTMinusEcho); 0 on error/short buffer.
uint8_t ack_sdu_encoded_size(ccsds::AckPayloadKind kind) noexcept;

uint8_t pack_ack_sdu_user(uint8_t* out, uint8_t out_len,
                          const ccsds::CommandAckPayload& ack) noexcept;

bool unpack_ack_sdu_user(const uint8_t* in, uint8_t in_len,
                         ccsds::CommandAckPayload* ack) noexcept;

// Diag TM (APID 0x002): 6 B CUC L2 secondary header + 31 B link/time correlation.
uint8_t pack_diag_sdu_user(uint8_t* out, uint8_t out_len,
                           const DiagTmFields& diag) noexcept;

bool unpack_diag_sdu_user(const uint8_t* in, uint8_t in_len,
                          DiagTmFields* diag) noexcept;

}  // namespace rc

#endif  // ROCKETCHIP_STARCOM_ADAPT_RC_SDU_CODECS_H
