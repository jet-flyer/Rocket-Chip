// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Format 3 CCSDS Space Packet flight-log wrapper (133.0-B-2 + 301.0-B-4).
// Wraps SEDS-generated big-endian SDU codecs (log_ccsds_codecs_gen.{h,cpp})
// and RF SDU codecs (rc_sdu_codecs.{h,cpp}) with starcom::ccsds Space Packet
// headers, per-APID 14-bit sequence counters, IMU batch accumulation, and
// zero-copy Format 3 SPG1 page iteration.
//
// Zero heap, zero vtables, no Pico SDK dependencies.

#ifndef ROCKETCHIP_LOGGING_LOG_CCSDS_CODECS_H
#define ROCKETCHIP_LOGGING_LOG_CCSDS_CODECS_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "logging/log_ccsds_codecs_gen.h"
#include "logging/sensor_page_log.h"
#include "starcom/ccsds/space_packet.h"
#include "starcom_adapt/rc_sdu_codecs.h"

namespace rc::log_ccsds {

inline constexpr size_t kMaxLogPacketBytes = rc::spl::kPayloadBytes;  // 236 B

// Per-APID continuous modulo-16384 sequence counter bank (133.0-B-2 §4.1.3.4.3.4).
// Covers APIDs 0x001, 0x002, and 0x010..0x016 (9 slots, zero heap).
class LogSeqCounters {
public:
    void reset() noexcept { counters_.fill(0U); }
    uint16_t next(uint16_t apid) noexcept;
    uint16_t peek(uint16_t apid) const noexcept;

private:
    static constexpr size_t kNumSlots = 9U;
    static size_t slot_for(uint16_t apid) noexcept;
    std::array<uint16_t, kNumSlots> counters_{};
};

// Space Packet encoders (return total encoded bytes 6 + sdu_len, or 0 on error).
size_t encode_nav_log_packet(uint8_t* out, size_t out_len, LogSeqCounters& seq,
                             const TelemetryState& telem) noexcept;
size_t encode_diag_log_packet(uint8_t* out, size_t out_len, LogSeqCounters& seq,
                              const DiagTmFields& diag) noexcept;
size_t encode_log_session_packet(uint8_t* out, size_t out_len, LogSeqCounters& seq,
                                 const LogSessionSdu& sdu) noexcept;
size_t encode_log_imu_batch_packet(uint8_t* out, size_t out_len, LogSeqCounters& seq,
                                   const LogImuBatchSdu& sdu) noexcept;
size_t encode_log_baro_packet(uint8_t* out, size_t out_len, LogSeqCounters& seq,
                              const LogBaroSdu& sdu) noexcept;
size_t encode_log_mag_packet(uint8_t* out, size_t out_len, LogSeqCounters& seq,
                             const LogMagSdu& sdu) noexcept;
size_t encode_log_status_packet(uint8_t* out, size_t out_len, LogSeqCounters& seq,
                                const LogStatusSdu& sdu) noexcept;
size_t encode_log_event_packet(uint8_t* out, size_t out_len, LogSeqCounters& seq,
                               const LogEventSdu& sdu) noexcept;
size_t encode_log_diag_tier2_packet(uint8_t* out, size_t out_len, LogSeqCounters& seq,
                                    const LogDiagTier2Sdu& sdu) noexcept;

// Helper to stamp CUC Level 2 (coarse_s, fine_16) from monotonic microseconds.
void stamp_cuc_l2_us(uint64_t time_us, uint32_t* coarse_s, uint16_t* fine_16) noexcept;

// Accumulates up to kLogImuBatchMaxSamples (14) raw int16 IMU samples into one
// APID 0x011 LogImuBatchSdu (max 200 B Space Packet -> fits inside 236 B SPG1 page).
class ImuBatchAccumulator {
public:
    void reset(uint16_t period_us) noexcept;
    bool empty() const noexcept { return batch_.imu_sample_count == 0U; }
    bool full() const noexcept { return batch_.imu_sample_count >= kLogImuBatchMaxSamples; }
    uint8_t count() const noexcept { return batch_.imu_sample_count; }

    // Appends one raw IMU sample. Returns true if the batch is now full and
    // ready to flush. Caller should flush before appending again when full().
    bool push(uint64_t sample_time_us, uint16_t sample_seq,
              const ImuRawSample& sample, uint8_t quality_bits = 0U) noexcept;

    // Copies out the accumulated batch SDU and resets for the next batch.
    // Returns false if empty.
    bool take(LogImuBatchSdu* out) noexcept;

private:
    LogImuBatchSdu batch_{};
    uint16_t period_us_ = 0U;
};

// Zero-copy iterator over Space Packets packed inside a validated Format 3 SPG1 page.
class PagePacketIter {
public:
    explicit PagePacketIter(const uint8_t* page) noexcept;

    struct DecodedPacket {
        starcom::ccsds::SpacePacketFields header{};
        const uint8_t* sdu = nullptr;
        size_t sdu_len = 0U;
        const uint8_t* raw_packet = nullptr;
        size_t raw_len = 0U;
    };

    bool valid_page() const noexcept { return valid_; }
    bool has_error() const noexcept { return error_; }
    uint16_t expected_count() const noexcept { return expected_count_; }
    uint16_t visited_count() const noexcept { return visited_; }

    // Advances to the next Space Packet in the page. Returns false at end or error.
    bool next(DecodedPacket* out) noexcept;

private:
    const uint8_t* payload_ = nullptr;
    size_t payload_len_ = 0U;
    size_t pos_ = 0U;
    uint16_t expected_count_ = 0U;
    uint16_t visited_ = 0U;
    bool valid_ = false;
    bool error_ = false;
};

}  // namespace rc::log_ccsds

#endif  // ROCKETCHIP_LOGGING_LOG_CCSDS_CODECS_H
