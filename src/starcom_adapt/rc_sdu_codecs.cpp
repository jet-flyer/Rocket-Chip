// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Explicit big-endian C++20 SDU codecs for Rocket-Chip Starcom Space Packets
// (Item 4 Step 4.4a). Zero memcpy wire dumps; explicit network byte order.

#include "starcom_adapt/rc_sdu_codecs.h"

#include <bit>

namespace rc {

namespace {

constexpr void put_u16_be(uint8_t* p, uint16_t v) noexcept {
    p[0] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
    p[1] = static_cast<uint8_t>(v & 0xFFU);
}

constexpr void put_i16_be(uint8_t* p, int16_t v) noexcept {
    put_u16_be(p, static_cast<uint16_t>(v));
}

constexpr void put_u32_be(uint8_t* p, uint32_t v) noexcept {
    p[0] = static_cast<uint8_t>((v >> 24U) & 0xFFU);
    p[1] = static_cast<uint8_t>((v >> 16U) & 0xFFU);
    p[2] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
    p[3] = static_cast<uint8_t>(v & 0xFFU);
}

constexpr void put_i32_be(uint8_t* p, int32_t v) noexcept {
    put_u32_be(p, static_cast<uint32_t>(v));
}

void put_f32_be(uint8_t* p, float v) noexcept {
    put_u32_be(p, std::bit_cast<uint32_t>(v));
}

constexpr uint16_t get_u16_be(const uint8_t* p) noexcept {
    return static_cast<uint16_t>(
        (static_cast<uint16_t>(p[0]) << 8U) | static_cast<uint16_t>(p[1]));
}

constexpr int16_t get_i16_be(const uint8_t* p) noexcept {
    return static_cast<int16_t>(get_u16_be(p));
}

constexpr uint32_t get_u32_be(const uint8_t* p) noexcept {
    return (static_cast<uint32_t>(p[0]) << 24U) |
           (static_cast<uint32_t>(p[1]) << 16U) |
           (static_cast<uint32_t>(p[2]) << 8U) |
           static_cast<uint32_t>(p[3]);
}

constexpr int32_t get_i32_be(const uint8_t* p) noexcept {
    return static_cast<int32_t>(get_u32_be(p));
}

float get_f32_be(const uint8_t* p) noexcept {
    return std::bit_cast<float>(get_u32_be(p));
}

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

// Nav wire byte offsets (51 B total).
constexpr uint8_t kOffCucL2Coarse = 0U;
constexpr uint8_t kOffCucL2Fine   = 4U;
constexpr uint8_t kOffQw          = 6U;
constexpr uint8_t kOffQx          = 8U;
constexpr uint8_t kOffQy          = 10U;
constexpr uint8_t kOffQz          = 12U;
constexpr uint8_t kOffLat         = 14U;
constexpr uint8_t kOffLon         = 18U;
constexpr uint8_t kOffAlt         = 22U;
constexpr uint8_t kOffVelN        = 26U;
constexpr uint8_t kOffVelE        = 28U;
constexpr uint8_t kOffVelD        = 30U;
constexpr uint8_t kOffBaroAlt     = 32U;
constexpr uint8_t kOffBaroVvel    = 36U;
constexpr uint8_t kOffGpsSpd      = 38U;
constexpr uint8_t kOffGpsFixSats  = 40U;
constexpr uint8_t kOffFlightState = 41U;
constexpr uint8_t kOffHealth      = 42U;
constexpr uint8_t kOffTempC       = 43U;
constexpr uint8_t kOffBattMv      = 44U;
constexpr uint8_t kOffFlags       = 46U;
constexpr uint8_t kOffCucL1Tai    = 47U;

// Diag wire byte offsets (37 B total).
constexpr uint8_t kDiagOffFlags       = 6U;
constexpr uint8_t kDiagOffTxRate      = 7U;
constexpr uint8_t kDiagOffRxRate      = 8U;
constexpr uint8_t kDiagOffTxFsn       = 9U;
constexpr uint8_t kDiagOffRxFsn       = 10U;
constexpr uint8_t kDiagOffRssi        = 11U;
constexpr uint8_t kDiagOffFei         = 13U;
constexpr uint8_t kDiagOffTxTagCoarse = 17U;
constexpr uint8_t kDiagOffTxTagFine   = 21U;
constexpr uint8_t kDiagOffRxTagCoarse = 23U;
constexpr uint8_t kDiagOffRxTagFine   = 27U;
constexpr uint8_t kDiagOffCorrErr     = 29U;
constexpr uint8_t kDiagOffTdCount     = 33U;
constexpr uint8_t kDiagOffCrcErr      = 35U;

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
    if ((out == nullptr) || (out_len < kNavSduUserBytes)) {
        return 0;
    }
    const CucLevel2Time l2 = cuc_l2_from_ms(telem.met_ms);
    put_u32_be(out + kOffCucL2Coarse, l2.coarse_s);
    put_u16_be(out + kOffCucL2Fine, l2.fine_subsec);

    put_i16_be(out + kOffQw, telem.q_w);
    put_i16_be(out + kOffQx, telem.q_x);
    put_i16_be(out + kOffQy, telem.q_y);
    put_i16_be(out + kOffQz, telem.q_z);
    put_i32_be(out + kOffLat, telem.lat_1e7);
    put_i32_be(out + kOffLon, telem.lon_1e7);
    put_i32_be(out + kOffAlt, telem.alt_mm);
    put_i16_be(out + kOffVelN, telem.vel_n_cms);
    put_i16_be(out + kOffVelE, telem.vel_e_cms);
    put_i16_be(out + kOffVelD, telem.vel_d_cms);
    put_i32_be(out + kOffBaroAlt, telem.baro_alt_mm);
    put_i16_be(out + kOffBaroVvel, telem.baro_vvel_cms);
    put_u16_be(out + kOffGpsSpd, telem.gps_speed_cms);
    out[kOffGpsFixSats]  = telem.gps_fix_sats;
    out[kOffFlightState] = telem.flight_state;
    out[kOffHealth]      = telem.health;
    out[kOffTempC]       = static_cast<uint8_t>(telem.temperature_c);
    put_u16_be(out + kOffBattMv, telem.battery_mv);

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
    out[kOffFlags] = wire_flags;
    put_u32_be(out + kOffCucL1Tai, tai_s);
    return kNavSduUserBytes;
}

bool unpack_nav_sdu_user(const uint8_t* in, uint8_t in_len,
                         TelemetryState* telem) noexcept {
    if ((in == nullptr) || (telem == nullptr) || (in_len != kNavSduUserBytes)) {
        return false;
    }
    const CucLevel2Time l2{
        get_u32_be(in + kOffCucL2Coarse), get_u16_be(in + kOffCucL2Fine)};
    telem->met_ms        = cuc_l2_to_ms(l2);
    telem->q_w           = get_i16_be(in + kOffQw);
    telem->q_x           = get_i16_be(in + kOffQx);
    telem->q_y           = get_i16_be(in + kOffQy);
    telem->q_z           = get_i16_be(in + kOffQz);
    telem->lat_1e7       = get_i32_be(in + kOffLat);
    telem->lon_1e7       = get_i32_be(in + kOffLon);
    telem->alt_mm        = get_i32_be(in + kOffAlt);
    telem->vel_n_cms     = get_i16_be(in + kOffVelN);
    telem->vel_e_cms     = get_i16_be(in + kOffVelE);
    telem->vel_d_cms     = get_i16_be(in + kOffVelD);
    telem->baro_alt_mm   = get_i32_be(in + kOffBaroAlt);
    telem->baro_vvel_cms = get_i16_be(in + kOffBaroVvel);
    telem->gps_speed_cms = get_u16_be(in + kOffGpsSpd);
    telem->gps_fix_sats  = in[kOffGpsFixSats];
    telem->flight_state  = in[kOffFlightState];
    telem->health        = in[kOffHealth];
    telem->temperature_c = static_cast<int8_t>(in[kOffTempC]);
    telem->battery_mv    = get_u16_be(in + kOffBattMv);

    const uint8_t flags = in[kOffFlags];
    const uint32_t tai_s = get_u32_be(in + kOffCucL1Tai);
    CivilUtcFields utc{};
    if (((flags & kFlagsUtcValid) != 0U) && cuc_l1_to_utc(tai_s, &utc) &&
        (utc.year >= 2000U) && (utc.year <= 2255U)) {
        telem->flags      = flags;
        telem->utc_year   = static_cast<uint8_t>(utc.year - 2000U);
        telem->utc_month  = utc.month;
        telem->utc_day    = utc.day;
        telem->utc_hour   = utc.hour;
        telem->utc_minute = utc.minute;
        telem->utc_second = utc.second;
    } else {
        telem->flags      = static_cast<uint8_t>(flags & ~kFlagsUtcValid);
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
    if ((out == nullptr) || (out_len < kCmdSduUserBytes)) {
        return 0;
    }
    put_u16_be(out + 0U, f.cmd_id);
    out[2U] = f.seq;
    out[3U] = 0U;
    for (uint8_t i = 0U; i < 5U; ++i) {
        put_f32_be(out + 4U + (static_cast<uint8_t>(i * 4U)), f.p[i]);
    }
    return kCmdSduUserBytes;
}

bool unpack_cmd_sdu_user(const uint8_t* in, uint8_t in_len,
                         CmdSduFields& f) noexcept {
    if ((in == nullptr) || (in_len != kCmdSduUserBytes)) {
        return false;
    }
    f.cmd_id = get_u16_be(in + 0U);
    f.seq    = in[2U];
    for (uint8_t i = 0U; i < 5U; ++i) {
        f.p[i] = get_f32_be(in + 4U + (static_cast<uint8_t>(i * 4U)));
    }
    return true;
}

uint8_t ack_sdu_encoded_size(ccsds::AckPayloadKind kind) noexcept {
    switch (kind) {
    case ccsds::AckPayloadKind::kNone:
        return kAckSduNoneBytes;
    case ccsds::AckPayloadKind::kRadioConfig:
        return kAckSduRadioConfigBytes;
    case ccsds::AckPayloadKind::kTMinusEcho:
        return kAckSduTMinusBytes;
    }
    return 0U;
}

uint8_t pack_ack_sdu_user(uint8_t* out, uint8_t out_len,
                          const ccsds::CommandAckPayload& ack) noexcept {
    const uint8_t need = ack_sdu_encoded_size(ack.payload_kind);
    if ((out == nullptr) || (need == 0U) || (out_len < need)) {
        return 0U;
    }
    out[0U] = ack.cmd_seq;
    put_u16_be(out + 1U, ack.cmd_id);
    out[3U] = ack.result;
    out[4U] = ack.reserved;
    out[5U] = static_cast<uint8_t>(ack.payload_kind);
    if (ack.payload_kind == ccsds::AckPayloadKind::kRadioConfig) {
        put_u16_be(out + 6U, ack.radio_cfg.bw_khz);
        out[8U]  = ack.radio_cfg.nav_hz;
        out[9U]  = ack.radio_cfg.sf;
        out[10U] = ack.radio_cfg.cr;
        out[11U] = ack.radio_cfg.power_dbm;
    } else if (ack.payload_kind == ccsds::AckPayloadKind::kTMinusEcho) {
        put_u32_be(out + 6U, ack.tminus.accepted_sod);
        put_u32_be(out + 10U, ack.tminus.vehicle_now_sod);
    }
    return need;
}

bool unpack_ack_sdu_user(const uint8_t* in, uint8_t in_len,
                         ccsds::CommandAckPayload* ack) noexcept {
    if ((in == nullptr) || (ack == nullptr) || (in_len < kAckSduBaseBytes)) {
        return false;
    }
    const uint8_t raw_kind = in[5U];
    if (raw_kind > static_cast<uint8_t>(ccsds::AckPayloadKind::kTMinusEcho)) {
        return false;
    }
    const auto kind = static_cast<ccsds::AckPayloadKind>(raw_kind);
    if (in_len != ack_sdu_encoded_size(kind)) {
        return false;
    }
    ccsds::CommandAckPayload out{};
    out.cmd_seq      = in[0U];
    out.cmd_id       = get_u16_be(in + 1U);
    out.result       = in[3U];
    out.reserved     = in[4U];
    out.payload_kind = kind;
    if (kind == ccsds::AckPayloadKind::kRadioConfig) {
        out.radio_cfg.bw_khz    = get_u16_be(in + 6U);
        out.radio_cfg.nav_hz    = in[8U];
        out.radio_cfg.sf        = in[9U];
        out.radio_cfg.cr        = in[10U];
        out.radio_cfg.power_dbm = in[11U];
    } else if (kind == ccsds::AckPayloadKind::kTMinusEcho) {
        out.tminus.accepted_sod    = get_u32_be(in + 6U);
        out.tminus.vehicle_now_sod = get_u32_be(in + 10U);
    }
    *ack = out;
    return true;
}

uint8_t pack_diag_sdu_user(uint8_t* out, uint8_t out_len,
                           const DiagTmFields& diag) noexcept {
    if ((out == nullptr) || (out_len < kDiagSduUserBytes)) {
        return 0U;
    }
    const CucLevel2Time l2 = cuc_l2_from_ms(diag.met_ms);
    put_u32_be(out + kOffCucL2Coarse, l2.coarse_s);
    put_u16_be(out + kOffCucL2Fine, l2.fine_subsec);
    out[kDiagOffFlags] = diag.flags;
    out[kDiagOffTxRate] = diag.tx_rate_idx;
    out[kDiagOffRxRate] = diag.rx_rate_idx;
    out[kDiagOffTxFsn] = diag.last_tx_fsn;
    out[kDiagOffRxFsn] = diag.last_rx_fsn;
    put_i16_be(out + kDiagOffRssi, diag.last_rssi_dbm);
    put_i32_be(out + kDiagOffFei, diag.last_fei_hz);
    put_u32_be(out + kDiagOffTxTagCoarse, diag.tx_tag_coarse_s);
    put_u16_be(out + kDiagOffTxTagFine, diag.tx_tag_fine);
    put_u32_be(out + kDiagOffRxTagCoarse, diag.rx_tag_coarse_s);
    put_u16_be(out + kDiagOffRxTagFine, diag.rx_tag_fine);
    put_i32_be(out + kDiagOffCorrErr, diag.corr_err_us);
    put_u16_be(out + kDiagOffTdCount, diag.time_dist_rx_count);
    put_u16_be(out + kDiagOffCrcErr, diag.rx_crc_errors);
    return kDiagSduUserBytes;
}

bool unpack_diag_sdu_user(const uint8_t* in, uint8_t in_len,
                          DiagTmFields* diag) noexcept {
    if ((in == nullptr) || (diag == nullptr) || (in_len != kDiagSduUserBytes)) {
        return false;
    }
    DiagTmFields out{};
    const CucLevel2Time l2{
        get_u32_be(in + kOffCucL2Coarse), get_u16_be(in + kOffCucL2Fine)};
    out.met_ms = cuc_l2_to_ms(l2);
    out.flags = in[kDiagOffFlags];
    out.tx_rate_idx = in[kDiagOffTxRate];
    out.rx_rate_idx = in[kDiagOffRxRate];
    out.last_tx_fsn = in[kDiagOffTxFsn];
    out.last_rx_fsn = in[kDiagOffRxFsn];
    out.last_rssi_dbm = get_i16_be(in + kDiagOffRssi);
    out.last_fei_hz = get_i32_be(in + kDiagOffFei);
    out.tx_tag_coarse_s = get_u32_be(in + kDiagOffTxTagCoarse);
    out.tx_tag_fine = get_u16_be(in + kDiagOffTxTagFine);
    out.rx_tag_coarse_s = get_u32_be(in + kDiagOffRxTagCoarse);
    out.rx_tag_fine = get_u16_be(in + kDiagOffRxTagFine);
    out.corr_err_us = get_i32_be(in + kDiagOffCorrErr);
    out.time_dist_rx_count = get_u16_be(in + kDiagOffTdCount);
    out.rx_crc_errors = get_u16_be(in + kDiagOffCrcErr);
    *diag = out;
    return true;
}

}  // namespace rc
