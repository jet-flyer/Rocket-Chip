// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Raw sensor page log: fixed 256-byte pages of packed little-endian records,
// one CRC-32 per page. Board-independent; no SDK. Host decoder:
// tools/scratch/tiny2350_bringup/decode_log.py (reads format 1 and 2).

#ifndef ROCKETCHIP_SENSOR_PAGE_LOG_H
#define ROCKETCHIP_SENSOR_PAGE_LOG_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "logging/crc32.h"

namespace rc::spl {

// Page = header | payload (records) | trailer. 256 = NOR flash program page.
inline constexpr uint32_t kPageBytes    = 256U;
inline constexpr uint32_t kPageMagic    = 0x31475053U;  // "SPG1" little-endian
inline constexpr uint8_t  kFormatVersion    = 3U;       // v3: CCSDS Space Packets inside SPG1
inline constexpr uint8_t  kFormatVersionMin = 1U;       // same page frame since v1
inline constexpr uint32_t kHeaderBytes  = 12U;  // magic u32, version u8, flags u8, session u16, seq u32
inline constexpr uint32_t kTrailerBytes = 8U;   // payload_len u16, record_count u16, crc32 u32
inline constexpr uint32_t kPayloadBytes = kPageBytes - kHeaderBytes - kTrailerBytes;
inline constexpr uint32_t kCrcOffset    = kPageBytes - 4U;

// Format 3 page flags byte (page_[5], previously reserved 0 in v1/v2).
inline constexpr uint8_t kPageFlagRecovery = 0x01U;  // Written after unclean mid-flight reboot recovery
inline constexpr uint8_t kPageFlagOverflow = 0x02U;  // Dropped records occurred before/during this page

// Format 2 record bodies (after the 1-byte tag), little-endian.
enum class RecordType : uint8_t {
    kSession = 1,  // t_us u32, boot_flags u8, sensors u8, accel_fs u8, gyro_fs u8,
                   // gyro_smplrt_div u8, gyro_config1 u8, accel_smplrt_div1 u8,
                   // accel_smplrt_div2 u8, accel_config u8, baro_hz u16, reset_reason u32
    kImu     = 2,  // t_us u32, sample u16, accel xyz i16, gyro xyz i16, temp raw i16
    kBaro    = 3,  // t_us u32, pressure_pa f32, temp_c f32
    kMag     = 4,  // t_us u32, mag xyz i16 (raw counts)
    kStatus  = 5,  // t_us u32, i2c_errors u32, dropped u32, imu_gaps u32,
                   // accel_overrange u32, gyro_overrange u32, i2c_recoveries u16, faults u8,
                   // baro_range_rejects u16, baro_settle_discards u16
    kTrigger = 6,  // t_us u32 (trigger time), reason u8, pretrigger_records u16, above_since_us u32
};

// Record sizes include the 1-byte type tag.
inline constexpr uint32_t kSessionRecordBytes = 20U;
inline constexpr uint32_t kImuRecordBytes     = 21U;
inline constexpr uint32_t kBaroRecordBytes    = 13U;
inline constexpr uint32_t kMagRecordBytes     = 11U;
inline constexpr uint32_t kStatusRecordBytes  = 32U;
inline constexpr uint32_t kTriggerRecordBytes = 12U;
inline constexpr uint32_t kMaxRecordBytes     = kStatusRecordBytes;

inline constexpr uint8_t kSensorImu  = 0x01U;
inline constexpr uint8_t kSensorBaro = 0x02U;
inline constexpr uint8_t kSensorMag  = 0x04U;

inline constexpr uint8_t kBootWatchdog = 0x01U;  // watchdog_caused_reboot()

// Status fault flags, latched between status records.
inline constexpr uint8_t kFaultImuRead    = 0x01U;
inline constexpr uint8_t kFaultBaroRead   = 0x02U;
inline constexpr uint8_t kFaultBusRecover = 0x04U;
inline constexpr uint8_t kFaultImuDown    = 0x08U;
inline constexpr uint8_t kFaultBaroDown   = 0x10U;
inline constexpr uint8_t kFaultDropped    = 0x20U;
inline constexpr uint8_t kFaultBaroReject = 0x40U;  // implausible baro sample discarded

inline constexpr uint8_t kTriggerAccel  = 1U;
inline constexpr uint8_t kTriggerManual = 2U;

struct SessionInfo {
    uint32_t t_us;
    uint8_t  boot_flags;
    uint8_t  sensors;
    uint8_t  accel_fs;
    uint8_t  gyro_fs;
    uint8_t  gyro_smplrt_div;
    uint8_t  gyro_config1;
    uint8_t  accel_smplrt_div1;
    uint8_t  accel_smplrt_div2;
    uint8_t  accel_config;
    uint16_t baro_hz;
    uint32_t reset_reason;
};

struct ImuRaw {
    uint32_t t_us;
    uint16_t sample;
    int16_t  accel[3];
    int16_t  gyro[3];
    int16_t  temp_raw;
};

struct BaroSample {
    uint32_t t_us;
    float    pressure_pa;
    float    temp_c;
};

struct MagRaw {
    uint32_t t_us;
    int16_t  mag[3];
};

struct LogStatus {
    uint32_t t_us;
    uint32_t i2c_errors;
    uint32_t dropped_records;
    uint32_t imu_gaps;
    uint32_t accel_overrange;
    uint32_t gyro_overrange;
    uint16_t i2c_recoveries;
    uint8_t  faults;
    uint16_t baro_range_rejects;    // outside the DPS310 operating range
    uint16_t baro_settle_discards;  // before the first conversion after (re)config
};

struct TriggerInfo {
    uint32_t t_us;
    uint8_t  reason;
    uint16_t pretrigger_records;
    uint32_t above_since_us;
};

inline void put_u16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
}

inline void put_u32(uint8_t* p, uint32_t v) {
    for (uint32_t i = 0; i < 4U; ++i) {
        p[i] = static_cast<uint8_t>(v >> (8U * i));
    }
}

inline void put_f32(uint8_t* p, float v) {
    uint32_t bits = 0;
    memcpy(&bits, &v, sizeof(bits));
    put_u32(p, bits);
}

inline uint16_t get_u16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0] | (p[1] << 8));
}

inline uint32_t get_u32(const uint8_t* p) {
    uint32_t v = 0;
    for (uint32_t i = 0; i < 4U; ++i) {
        v |= static_cast<uint32_t>(p[i]) << (8U * i);
    }
    return v;
}

// Encoders write tag + body into out (>= kMaxRecordBytes) and return the size.
inline uint32_t encode_session(const SessionInfo& s, uint8_t* out) {
    out[0] = static_cast<uint8_t>(RecordType::kSession);
    put_u32(&out[1], s.t_us);
    out[5] = s.boot_flags;
    out[6] = s.sensors;
    out[7] = s.accel_fs;
    out[8] = s.gyro_fs;
    out[9] = s.gyro_smplrt_div;
    out[10] = s.gyro_config1;
    out[11] = s.accel_smplrt_div1;
    out[12] = s.accel_smplrt_div2;
    out[13] = s.accel_config;
    put_u16(&out[14], s.baro_hz);
    put_u32(&out[16], s.reset_reason);
    return kSessionRecordBytes;
}

inline uint32_t encode_imu(const ImuRaw& s, uint8_t* out) {
    out[0] = static_cast<uint8_t>(RecordType::kImu);
    put_u32(&out[1], s.t_us);
    put_u16(&out[5], s.sample);
    for (uint32_t i = 0; i < 3U; ++i) {
        put_u16(&out[7U + 2U * i], static_cast<uint16_t>(s.accel[i]));
        put_u16(&out[13U + 2U * i], static_cast<uint16_t>(s.gyro[i]));
    }
    put_u16(&out[19], static_cast<uint16_t>(s.temp_raw));
    return kImuRecordBytes;
}

inline uint32_t encode_baro(const BaroSample& s, uint8_t* out) {
    out[0] = static_cast<uint8_t>(RecordType::kBaro);
    put_u32(&out[1], s.t_us);
    put_f32(&out[5], s.pressure_pa);
    put_f32(&out[9], s.temp_c);
    return kBaroRecordBytes;
}

inline uint32_t encode_mag(const MagRaw& s, uint8_t* out) {
    out[0] = static_cast<uint8_t>(RecordType::kMag);
    put_u32(&out[1], s.t_us);
    for (uint32_t i = 0; i < 3U; ++i) {
        put_u16(&out[5U + 2U * i], static_cast<uint16_t>(s.mag[i]));
    }
    return kMagRecordBytes;
}

inline uint32_t encode_status(const LogStatus& s, uint8_t* out) {
    out[0] = static_cast<uint8_t>(RecordType::kStatus);
    put_u32(&out[1], s.t_us);
    put_u32(&out[5], s.i2c_errors);
    put_u32(&out[9], s.dropped_records);
    put_u32(&out[13], s.imu_gaps);
    put_u32(&out[17], s.accel_overrange);
    put_u32(&out[21], s.gyro_overrange);
    put_u16(&out[25], s.i2c_recoveries);
    out[27] = s.faults;
    put_u16(&out[28], s.baro_range_rejects);
    put_u16(&out[30], s.baro_settle_discards);
    return kStatusRecordBytes;
}

inline uint32_t encode_trigger(const TriggerInfo& s, uint8_t* out) {
    out[0] = static_cast<uint8_t>(RecordType::kTrigger);
    put_u32(&out[1], s.t_us);
    out[5] = s.reason;
    put_u16(&out[6], s.pretrigger_records);
    put_u32(&out[8], s.above_since_us);
    return kTriggerRecordBytes;
}

// Builds one page in caller RAM. Records / packets never span pages.
class PageBuilder {
public:
    void begin(uint16_t session, uint32_t seq, uint8_t flags = 0U,
               uint8_t version = kFormatVersion) {
        memset(page_, 0xFF, sizeof(page_));
        put_u32(&page_[0], kPageMagic);
        page_[4] = version;
        page_[5] = flags;
        put_u16(&page_[6], session);
        put_u32(&page_[8], seq);
        used_ = 0;
        count_ = 0;
    }

    void set_flags(uint8_t flags) { page_[5] |= flags; }
    uint8_t flags() const { return page_[5]; }
    bool empty() const { return count_ == 0U; }
    uint16_t count() const { return count_; }
    uint32_t used_bytes() const { return used_; }
    uint32_t free_bytes() const { return kPayloadBytes - used_; }
    bool fits(uint32_t bytes) const { return bytes <= free_bytes(); }

    // Appends one encoded record (tag included); false if it does not fit.
    bool add(const uint8_t* record, uint32_t bytes) {
        if (bytes == 0U || !fits(bytes)) {
            return false;
        }
        memcpy(&page_[kHeaderBytes + used_], record, bytes);
        used_ += bytes;
        ++count_;
        return true;
    }

    // Writes the trailer and CRC; the returned page is ready to program.
    const uint8_t* finalize() {
        uint8_t* t = &page_[kHeaderBytes + kPayloadBytes];
        put_u16(&t[0], static_cast<uint16_t>(used_));
        put_u16(&t[2], count_);
        put_u32(&page_[kCrcOffset], crc32(page_, kCrcOffset));
        return page_;
    }

private:
    uint8_t  page_[kPageBytes] = {};
    uint32_t used_ = 0;
    uint16_t count_ = 0;
};

enum class PageStatus : uint8_t {
    kValid,
    kErased,
    kBadMagic,
    kBadVersion,
    kBadLength,
    kBadCrc,
};

// True only when every byte reads 0xFF; a partial program or a partial
// erase leaves some other byte, so such a page counts as used.
inline bool page_is_erased(const uint8_t* page) {
    for (uint32_t i = 0; i < kPageBytes; ++i) {
        if (page[i] != 0xFFU) {
            return false;
        }
    }
    return true;
}

inline PageStatus page_check(const uint8_t* page) {
    if (page_is_erased(page)) {
        return PageStatus::kErased;
    }
    if (get_u32(&page[0]) != kPageMagic) {
        return PageStatus::kBadMagic;
    }
    if (page[4] < kFormatVersionMin || page[4] > kFormatVersion) {
        return PageStatus::kBadVersion;
    }
    if (get_u16(&page[kHeaderBytes + kPayloadBytes]) > kPayloadBytes) {
        return PageStatus::kBadLength;
    }
    if (get_u32(&page[kCrcOffset]) != crc32(page, kCrcOffset)) {
        return PageStatus::kBadCrc;
    }
    return PageStatus::kValid;
}

inline uint8_t  page_version(const uint8_t* page) { return page[4]; }
inline uint8_t  page_flags(const uint8_t* page) { return page[5]; }
inline uint16_t page_session(const uint8_t* page) { return get_u16(&page[6]); }
inline uint32_t page_seq(const uint8_t* page) { return get_u32(&page[8]); }
inline uint16_t page_payload_len(const uint8_t* page) {
    return get_u16(&page[kHeaderBytes + kPayloadBytes]);
}
inline uint16_t page_record_count(const uint8_t* page) {
    return get_u16(&page[kHeaderBytes + kPayloadBytes + 2U]);
}

} // namespace rc::spl

#endif // ROCKETCHIP_SENSOR_PAGE_LOG_H
