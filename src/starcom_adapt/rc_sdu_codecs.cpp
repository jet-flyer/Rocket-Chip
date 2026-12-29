// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Explicit big-endian C++20 SDU codecs for Rocket-Chip Starcom Space Packets
// (Item 4 Step 4.4a). Wire field serialization delegates to SEDS-generated
// rc::rf_ccsds codecs (rf_ccsds_codecs_gen.{h,cpp}); CCSDS 301.0-B-4 §3.2
// CUC time conversion math lives here.

#include "starcom_adapt/rc_sdu_codecs.h"

#include "starcom_adapt/rf_ccsds_codecs_gen.h"

namespace rc {

static_assert(kNavSduUserBytes == rf_ccsds::kNavSduBytes);
static_assert(kDiagSduUserBytes == rf_ccsds::kDiagSduBytes);
static_assert(kCmdSduUserBytes == rf_ccsds::kCmdTcSduBytes);
static_assert(kAckSduBaseBytes == rf_ccsds::kCmdAckBaseBytes);
static_assert(kAckSduNoneBytes == rf_ccsds::kCmdAckNoneBytes);
static_assert(kAckSduRadioConfigBytes == rf_ccsds::kCmdAckRadioConfigBytes);
static_assert(kAckSduTMinusBytes == rf_ccsds::kCmdAckTMinusBytes);
static_assert(kAckSduMaxUserBytes == rf_ccsds::kCmdAckMaxSduBytes);

namespace {

// Howard Hinnant civil-from-days / days-from-civil (exact proleptic Gregorian,
// epoch 1970-01-01 = day 0). Zero heap, O(1) integer math.
constexpr int32_t days_from_civil(int32_t y, uint32_t m, uint32_t d) noexcept {
    y -= (m <= 2U) ? 1 : 0;
    const int32_t era = ((y >= 0) ? y : (y - 399)) / 400;
    const uint32_t yoe = static_cast<uint32_t>(y - era * 400);
    const uint32_t mp = m + ((m > 2U) ? static_cast<uint32_t>(-3) : 9U);
    const uint32_t doy = (153U * mp + 2U) / 5U + d - 1U;
    const uint32_t doe = yoe * 365U + yoe / 4U - yoe / 100U + doy;
    return era * 146097 + static_cast<int32_t>(doe) - 719468;
}

constexpr void civil_from_days(int32_t z, uint16_t* year_out,
                               uint8_t* month_out, uint8_t* day_out) noexcept {
    z += 719468;
    const int32_t era = ((z >= 0) ? z : (z - 146096)) / 146097;
    const uint32_t doe = static_cast<uint32_t>(z - era * 146097);
    const uint32_t yoe = (doe - doe / 1460U + doe / 36524U - doe / 146096U) / 365U;
    int32_t y = static_cast<int32_t>(yoe) + era * 400;
    const uint32_t doy = doe - (365U * yoe + yoe / 4U - yoe / 100U);
    const uint32_t mp = (5U * doy + 2U) / 153U;
    const uint32_t d = doy - (153U * mp + 2U) / 5U + 1U;
    const uint32_t m = (mp < 10U) ? (mp + 3U) : (mp - 9U);
    y += (m <= 2U) ? 1 : 0;
    *year_out  = static_cast<uint16_t>(y);
    *month_out = static_cast<uint8_t>(m);
    *day_out   = static_cast<uint8_t>(d);
}

constexpr bool civil_utc_valid(const CivilUtcFields& u) noexcept {
    return (u.year >= 1970U) && (u.year <= 2093U) &&
           (u.month >= 1U) && (u.month <= 12U) &&
           (u.day >= 1U) && (u.day <= 31U) &&
           (u.hour <= 23U) && (u.minute <= 59U) && (u.second <= 59U);
}

constexpr rf_ccsds::AckPayloadKindEnum to_seds_ack_kind(
    ccsds::AckPayloadKind kind) noexcept {
    switch (kind) {
    case ccsds::AckPayloadKind::kNone:
        return rf_ccsds::AckPayloadKindEnum::kNone;
    case ccsds::AckPayloadKind::kRadioConfig:
        return rf_ccsds::AckPayloadKindEnum::kRadioConfig;
    case ccsds::AckPayloadKind::kTMinusEcho:
        return rf_ccsds::AckPayloadKindEnum::kTminusEcho;
    }
    return static_cast<rf_ccsds::AckPayloadKindEnum>(static_cast<uint8_t>(kind));
}

constexpr ccsds::AckPayloadKind from_seds_ack_kind(
    rf_ccsds::AckPayloadKindEnum kind) noexcept {
    switch (kind) {
    case rf_ccsds::AckPayloadKindEnum::kNone:
        return ccsds::AckPayloadKind::kNone;
    case rf_ccsds::AckPayloadKindEnum::kRadioConfig:
        return ccsds::AckPayloadKind::kRadioConfig;
    case rf_ccsds::AckPayloadKindEnum::kTminusEcho:
        return ccsds::AckPayloadKind::kTMinusEcho;
    }
    return ccsds::AckPayloadKind::kNone;
}

constexpr uint64_t kUsPerSec = 1000000ULL;
constexpr uint64_t kFine24Scale = 1ULL << 24U;
constexpr uint64_t kFine16Scale = 1ULL << 16U;

}  // namespace

CucLevel2Time cuc_l2_from_ms(uint32_t ms) noexcept {
    CucLevel2Time t{};
    t.coarse_s = ms / 1000U;
    const uint32_t rem_ms = ms % 1000U;
    t.fine_subsec = static_cast<uint16_t>(((rem_ms * 65536U) + 500U) / 1000U);
    return t;
}

uint32_t cuc_l2_to_ms(CucLevel2Time t) noexcept {
    const uint32_t rem_ms =
        ((static_cast<uint32_t>(t.fine_subsec) * 1000U) + 32768U) / 65536U;
    return (t.coarse_s * 1000U) + rem_ms;
}

CucLevel1Tai cuc_l1_from_utc(const CivilUtcFields& utc) noexcept {
    CucLevel1Tai out{};
    if (!civil_utc_valid(utc)) {
        return out;
    }
    const int32_t days = days_from_civil(
        static_cast<int32_t>(utc.year), utc.month, utc.day);
    if (days < 0) {
        return out;
    }
    const uint64_t unix_s =
        (static_cast<uint64_t>(days) * 86400ULL) +
        (static_cast<uint64_t>(utc.hour) * 3600ULL) +
        (static_cast<uint64_t>(utc.minute) * 60ULL) +
        static_cast<uint64_t>(utc.second);
    const uint64_t tai_s = unix_s + kTaiUnixEpochOffsetS + kTaiMinusUtcS;
    if (tai_s > 0xFFFFFFFFULL) {
        return out;
    }
    out.tai_seconds = static_cast<uint32_t>(tai_s);
    out.correlated = true;
    return out;
}

bool cuc_l1_to_utc(uint32_t tai_seconds, CivilUtcFields* out) noexcept {
    if ((out == nullptr) || (tai_seconds < kTaiMinValidUtcS)) {
        return false;
    }
    const uint32_t unix_s = tai_seconds - kTaiMinValidUtcS;
    const uint32_t days = unix_s / 86400U;
    const uint32_t sod = unix_s % 86400U;
    civil_from_days(static_cast<int32_t>(days),
                    &out->year, &out->month, &out->day);
    out->hour   = static_cast<uint8_t>(sod / 3600U);
    out->minute = static_cast<uint8_t>((sod % 3600U) / 60U);
    out->second = static_cast<uint8_t>(sod % 60U);
    return true;
}

void cuc53_from_tai_us(uint64_t tai_us, uint64_t* coarse_s,
                       uint32_t* fine_24) noexcept {
    uint64_t s = tai_us / kUsPerSec;
    const uint64_t rem = tai_us % kUsPerSec;
    uint64_t fine = ((rem << 24U) + (kUsPerSec / 2ULL)) / kUsPerSec;
    if (fine >= kFine24Scale) {
        fine -= kFine24Scale;
        ++s;
    }
    if (coarse_s != nullptr) {
        *coarse_s = s & 0xFFFFFFFFFFULL;
    }
    if (fine_24 != nullptr) {
        *fine_24 = static_cast<uint32_t>(fine);
    }
}

uint64_t cuc53_to_tai_us(uint64_t coarse_s, uint32_t fine_24) noexcept {
    const uint64_t rem =
        ((static_cast<uint64_t>(fine_24 & 0xFFFFFFU) * kUsPerSec) +
         (kFine24Scale / 2ULL)) >>
        24U;
    return ((coarse_s & 0xFFFFFFFFFFULL) * kUsPerSec) + rem;
}

void cuc12_from_us(uint32_t delay_us, uint8_t* coarse_s,
                   uint16_t* fine_16) noexcept {
    uint32_t s = delay_us / static_cast<uint32_t>(kUsPerSec);
    if (s > 255U) {
        s = 255U;
    }
    const uint32_t rem = delay_us % static_cast<uint32_t>(kUsPerSec);
    uint64_t fine = ((static_cast<uint64_t>(rem) << 16U) + (kUsPerSec / 2ULL)) / kUsPerSec;
    if (fine >= kFine16Scale) {
        if (s < 255U) {
            ++s;
            fine = 0ULL;
        } else {
            fine = kFine16Scale - 1ULL;
        }
    }
    if (coarse_s != nullptr) {
        *coarse_s = static_cast<uint8_t>(s);
    }
    if (fine_16 != nullptr) {
        *fine_16 = static_cast<uint16_t>(fine);
    }
}

uint32_t cuc12_to_us(uint8_t coarse_s, uint16_t fine_16) noexcept {
    const uint64_t rem =
        ((static_cast<uint64_t>(fine_16) * kUsPerSec) + (kFine16Scale / 2ULL)) >>
        16U;
    return (static_cast<uint32_t>(coarse_s) * static_cast<uint32_t>(kUsPerSec)) +
           static_cast<uint32_t>(rem);
}

void cuc42_from_tai_us(uint64_t tai_us, uint32_t* coarse_s,
                       uint16_t* fine_16) noexcept {
    uint64_t s = tai_us / kUsPerSec;
    const uint64_t rem = tai_us % kUsPerSec;
    uint64_t fine = ((rem << 16U) + (kUsPerSec / 2ULL)) / kUsPerSec;
    if (fine >= kFine16Scale) {
        fine -= kFine16Scale;
        ++s;
    }
    if (coarse_s != nullptr) {
        *coarse_s = static_cast<uint32_t>(s & 0xFFFFFFFFULL);
    }
    if (fine_16 != nullptr) {
        *fine_16 = static_cast<uint16_t>(fine);
    }
}

uint64_t cuc42_to_tai_us(uint32_t coarse_s, uint16_t fine_16) noexcept {
    const uint64_t rem =
        ((static_cast<uint64_t>(fine_16) * kUsPerSec) + (kFine16Scale / 2ULL)) >>
        16U;
    return (static_cast<uint64_t>(coarse_s) * kUsPerSec) + rem;
}

uint8_t pack_nav_sdu_user(uint8_t* out, uint8_t out_len,
                          const TelemetryState& telem) noexcept {
    const CucLevel2Time l2 = cuc_l2_from_ms(telem.met_ms);
    rf_ccsds::NavSdu s{};
    s.cuc_l2_coarse_s = l2.coarse_s;
    s.cuc_l2_fine     = l2.fine_subsec;
    s.q_w             = telem.q_w;
    s.q_x             = telem.q_x;
    s.q_y             = telem.q_y;
    s.q_z             = telem.q_z;
    s.lat_1e7         = telem.lat_1e7;
    s.lon_1e7         = telem.lon_1e7;
    s.alt_mm          = telem.alt_mm;
    s.vel_n_cms       = telem.vel_n_cms;
    s.vel_e_cms       = telem.vel_e_cms;
    s.vel_d_cms       = telem.vel_d_cms;
    s.baro_alt_mm     = telem.baro_alt_mm;
    s.baro_vvel_cms   = telem.baro_vvel_cms;
    s.gps_speed_cms   = telem.gps_speed_cms;
    s.gps_fix_sats    = telem.gps_fix_sats;
    s.flight_state    = telem.flight_state;
    s.health          = telem.health;
    s.temperature_c   = telem.temperature_c;
    s.battery_mv      = telem.battery_mv;

    uint8_t wire_flags = static_cast<uint8_t>(telem.flags & ~kFlagsUtcValid);
    uint32_t tai_s = 0U;
    if ((telem.flags & kFlagsUtcValid) != 0U) {
        const CivilUtcFields utc{
            static_cast<uint16_t>(2000U + telem.utc_year),
            telem.utc_month, telem.utc_day,
            telem.utc_hour, telem.utc_minute, telem.utc_second};
        const CucLevel1Tai l1 = cuc_l1_from_utc(utc);
        if (l1.correlated) {
            wire_flags = static_cast<uint8_t>(wire_flags | kFlagsUtcValid);
            tai_s = l1.tai_seconds;
        }
    }
    s.flags        = wire_flags;
    s.cuc_l1_tai_s = tai_s;
    return static_cast<uint8_t>(rf_ccsds::pack_nav_sdu(out, out_len, s));
}

bool unpack_nav_sdu_user(const uint8_t* in, uint8_t in_len,
                         TelemetryState* telem) noexcept {
    if (telem == nullptr) {
        return false;
    }
    rf_ccsds::NavSdu s{};
    if (!rf_ccsds::unpack_nav_sdu(in, in_len, &s)) {
        return false;
    }
    const CucLevel2Time l2{s.cuc_l2_coarse_s, s.cuc_l2_fine};
    telem->met_ms        = cuc_l2_to_ms(l2);
    telem->q_w           = s.q_w;
    telem->q_x           = s.q_x;
    telem->q_y           = s.q_y;
    telem->q_z           = s.q_z;
    telem->lat_1e7       = s.lat_1e7;
    telem->lon_1e7       = s.lon_1e7;
    telem->alt_mm        = s.alt_mm;
    telem->vel_n_cms     = s.vel_n_cms;
    telem->vel_e_cms     = s.vel_e_cms;
    telem->vel_d_cms     = s.vel_d_cms;
    telem->baro_alt_mm   = s.baro_alt_mm;
    telem->baro_vvel_cms = s.baro_vvel_cms;
    telem->gps_speed_cms = s.gps_speed_cms;
    telem->gps_fix_sats  = s.gps_fix_sats;
    telem->flight_state  = s.flight_state;
    telem->health        = s.health;
    telem->temperature_c = s.temperature_c;
    telem->battery_mv    = s.battery_mv;

    CivilUtcFields utc{};
    if (((s.flags & kFlagsUtcValid) != 0U) &&
        cuc_l1_to_utc(s.cuc_l1_tai_s, &utc) &&
        (utc.year >= 2000U) && (utc.year <= 2255U)) {
        telem->flags      = s.flags;
        telem->utc_year   = static_cast<uint8_t>(utc.year - 2000U);
        telem->utc_month  = utc.month;
        telem->utc_day    = utc.day;
        telem->utc_hour   = utc.hour;
        telem->utc_minute = utc.minute;
        telem->utc_second = utc.second;
    } else {
        telem->flags      = static_cast<uint8_t>(s.flags & ~kFlagsUtcValid);
        telem->utc_year   = 0;
        telem->utc_month  = 0;
        telem->utc_day    = 0;
        telem->utc_hour   = 0;
        telem->utc_minute = 0;
        telem->utc_second = 0;
    }
    return true;
}

uint8_t pack_cmd_sdu_user(uint8_t* out, uint8_t out_len,
                          const CmdSduFields& f) noexcept {
    rf_ccsds::CmdTcSdu s{};
    s.tc_cmd_id   = f.cmd_id;
    s.tc_cmd_seq  = f.seq;
    s.tc_reserved = 0U;
    s.tc_p1       = f.p[0U];
    s.tc_p2       = f.p[1U];
    s.tc_p3       = f.p[2U];
    s.tc_p4       = f.p[3U];
    s.tc_p5       = f.p[4U];
    return static_cast<uint8_t>(rf_ccsds::pack_cmd_tc_sdu(out, out_len, s));
}

bool unpack_cmd_sdu_user(const uint8_t* in, uint8_t in_len,
                         CmdSduFields& f) noexcept {
    rf_ccsds::CmdTcSdu s{};
    if (!rf_ccsds::unpack_cmd_tc_sdu(in, in_len, &s)) {
        return false;
    }
    f.cmd_id = s.tc_cmd_id;
    f.seq    = s.tc_cmd_seq;
    f.p[0U]  = s.tc_p1;
    f.p[1U]  = s.tc_p2;
    f.p[2U]  = s.tc_p3;
    f.p[3U]  = s.tc_p4;
    f.p[4U]  = s.tc_p5;
    return true;
}

uint8_t ack_sdu_encoded_size(ccsds::AckPayloadKind kind) noexcept {
    return static_cast<uint8_t>(
        rf_ccsds::cmd_ack_sdu_encoded_size(to_seds_ack_kind(kind)));
}

uint8_t pack_ack_sdu_user(uint8_t* out, uint8_t out_len,
                          const ccsds::CommandAckPayload& ack) noexcept {
    rf_ccsds::CmdAckSdu s{};
    s.ack_cmd_seq       = ack.cmd_seq;
    s.ack_cmd_id        = ack.cmd_id;
    s.ack_result        = static_cast<rf_ccsds::AckResultEnum>(ack.result);
    s.ack_reject_reason = ack.reserved;
    s.ack_payload_kind  = to_seds_ack_kind(ack.payload_kind);
    if (ack.payload_kind == ccsds::AckPayloadKind::kRadioConfig) {
        s.radio_config.ack_bw_khz    = ack.radio_cfg.bw_khz;
        s.radio_config.ack_nav_hz    = ack.radio_cfg.nav_hz;
        s.radio_config.ack_sf        = ack.radio_cfg.sf;
        s.radio_config.ack_cr        = ack.radio_cfg.cr;
        s.radio_config.ack_power_dbm = ack.radio_cfg.power_dbm;
    } else if (ack.payload_kind == ccsds::AckPayloadKind::kTMinusEcho) {
        s.tminus.ack_tminus_accepted_sod    = ack.tminus.accepted_sod;
        s.tminus.ack_tminus_vehicle_now_sod = ack.tminus.vehicle_now_sod;
    }
    return static_cast<uint8_t>(rf_ccsds::pack_cmd_ack_sdu(out, out_len, s));
}

bool unpack_ack_sdu_user(const uint8_t* in, uint8_t in_len,
                         ccsds::CommandAckPayload* ack) noexcept {
    if (ack == nullptr) {
        return false;
    }
    rf_ccsds::CmdAckSdu s{};
    if (!rf_ccsds::unpack_cmd_ack_sdu(in, in_len, &s)) {
        return false;
    }
    ccsds::CommandAckPayload out{};
    out.cmd_seq      = s.ack_cmd_seq;
    out.cmd_id       = s.ack_cmd_id;
    out.result       = static_cast<uint8_t>(s.ack_result);
    out.reserved     = s.ack_reject_reason;
    out.payload_kind = from_seds_ack_kind(s.ack_payload_kind);
    if (out.payload_kind == ccsds::AckPayloadKind::kRadioConfig) {
        out.radio_cfg.bw_khz    = s.radio_config.ack_bw_khz;
        out.radio_cfg.nav_hz    = s.radio_config.ack_nav_hz;
        out.radio_cfg.sf        = s.radio_config.ack_sf;
        out.radio_cfg.cr        = s.radio_config.ack_cr;
        out.radio_cfg.power_dbm = s.radio_config.ack_power_dbm;
    } else if (out.payload_kind == ccsds::AckPayloadKind::kTMinusEcho) {
        out.tminus.accepted_sod    = s.tminus.ack_tminus_accepted_sod;
        out.tminus.vehicle_now_sod = s.tminus.ack_tminus_vehicle_now_sod;
    }
    *ack = out;
    return true;
}

uint8_t pack_diag_sdu_user(uint8_t* out, uint8_t out_len,
                           const DiagTmFields& diag) noexcept {
    const CucLevel2Time l2 = cuc_l2_from_ms(diag.met_ms);
    rf_ccsds::DiagSdu s{};
    s.cuc_l2_coarse_s         = l2.coarse_s;
    s.cuc_l2_fine             = l2.fine_subsec;
    s.diag_flags              = diag.flags;
    s.diag_tx_rate_idx        = diag.tx_rate_idx;
    s.diag_rx_rate_idx        = diag.rx_rate_idx;
    s.diag_last_tx_fsn        = diag.last_tx_fsn;
    s.diag_last_rx_fsn        = diag.last_rx_fsn;
    s.diag_last_rssi_dbm      = diag.last_rssi_dbm;
    s.diag_last_fei_hz        = diag.last_fei_hz;
    s.diag_tx_tag_coarse_s    = diag.tx_tag_coarse_s;
    s.diag_tx_tag_fine        = diag.tx_tag_fine;
    s.diag_rx_tag_coarse_s    = diag.rx_tag_coarse_s;
    s.diag_rx_tag_fine        = diag.rx_tag_fine;
    s.diag_corr_err_us        = diag.corr_err_us;
    s.diag_time_dist_rx_count = diag.time_dist_rx_count;
    s.diag_rx_crc_errors      = diag.rx_crc_errors;
    return static_cast<uint8_t>(rf_ccsds::pack_diag_sdu(out, out_len, s));
}

bool unpack_diag_sdu_user(const uint8_t* in, uint8_t in_len,
                          DiagTmFields* diag) noexcept {
    if (diag == nullptr) {
        return false;
    }
    rf_ccsds::DiagSdu s{};
    if (!rf_ccsds::unpack_diag_sdu(in, in_len, &s)) {
        return false;
    }
    DiagTmFields out{};
    const CucLevel2Time l2{s.cuc_l2_coarse_s, s.cuc_l2_fine};
    out.met_ms             = cuc_l2_to_ms(l2);
    out.flags              = s.diag_flags;
    out.tx_rate_idx        = s.diag_tx_rate_idx;
    out.rx_rate_idx        = s.diag_rx_rate_idx;
    out.last_tx_fsn        = s.diag_last_tx_fsn;
    out.last_rx_fsn        = s.diag_last_rx_fsn;
    out.last_rssi_dbm      = s.diag_last_rssi_dbm;
    out.last_fei_hz        = s.diag_last_fei_hz;
    out.tx_tag_coarse_s    = s.diag_tx_tag_coarse_s;
    out.tx_tag_fine        = s.diag_tx_tag_fine;
    out.rx_tag_coarse_s    = s.diag_rx_tag_coarse_s;
    out.rx_tag_fine        = s.diag_rx_tag_fine;
    out.corr_err_us        = s.diag_corr_err_us;
    out.time_dist_rx_count = s.diag_time_dist_rx_count;
    out.rx_crc_errors      = s.diag_rx_crc_errors;
    *diag = out;
    return true;
}

}  // namespace rc
