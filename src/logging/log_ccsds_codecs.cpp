// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Format 3 CCSDS Space Packet flight-log wrapper (133.0-B-2 + 301.0-B-4).

#include "logging/log_ccsds_codecs.h"

#include "starcom/ccsds/types.h"

namespace rc::log_ccsds {

namespace {

constexpr uint16_t kSeqMask = 0x3FFFU;

size_t wrap_space_packet(uint8_t* out, size_t out_len, uint16_t apid,
                         LogSeqCounters& seq, const uint8_t* sdu,
                         size_t sdu_len) noexcept {
    if ((out == nullptr) || (sdu == nullptr) || (sdu_len == 0U)) {
        return 0U;
    }
    starcom::ccsds::SpacePacketFields hdr{};
    hdr.telecommand = false;
    hdr.secondary_header = true;
    hdr.apid = starcom::ccsds::Apid{apid};
    hdr.seq_flags = 0b11U;
    hdr.seq_count = seq.peek(apid);

    auto out_span = std::span<std::byte>(
        reinterpret_cast<std::byte*>(out), out_len);
    auto sdu_span = std::span<const std::byte>(
        reinterpret_cast<const std::byte*>(sdu), sdu_len);

    const auto res = starcom::ccsds::encodeSpacePacket(out_span, hdr, sdu_span);
    if (!res.has_value()) {
        return 0U;
    }
    (void)seq.next(apid);
    return *res;
}

}  // namespace

size_t LogSeqCounters::slot_for(uint16_t apid) noexcept {
    if (apid == kApidNav) {
        return 0U;
    }
    if (apid == kApidDiag) {
        return 1U;
    }
    if ((apid >= kApidLogSession) && (apid <= kApidLogDiagTier2)) {
        return 2U + static_cast<size_t>(apid - kApidLogSession);
    }
    return kNumSlots;
}

uint16_t LogSeqCounters::next(uint16_t apid) noexcept {
    const size_t idx = slot_for(apid);
    if (idx >= kNumSlots) {
        return 0U;
    }
    const uint16_t cur = counters_[idx];
    counters_[idx] = static_cast<uint16_t>((cur + 1U) & kSeqMask);
    return cur;
}

uint16_t LogSeqCounters::peek(uint16_t apid) const noexcept {
    const size_t idx = slot_for(apid);
    return (idx < kNumSlots) ? counters_[idx] : 0U;
}

void stamp_cuc_l2_us(uint64_t time_us, uint32_t* coarse_s,
                     uint16_t* fine_16) noexcept {
    rc::cuc42_from_tai_us(time_us, coarse_s, fine_16);
}

size_t encode_nav_log_packet(uint8_t* out, size_t out_len, LogSeqCounters& seq,
                             const TelemetryState& telem) noexcept {
    std::array<uint8_t, rc::kNavSduUserBytes> sdu{};
    const uint8_t n = rc::pack_nav_sdu_user(sdu.data(), static_cast<uint8_t>(sdu.size()), telem);
    return (n > 0U) ? wrap_space_packet(out, out_len, kApidNav, seq, sdu.data(), n) : 0U;
}

size_t encode_diag_log_packet(uint8_t* out, size_t out_len, LogSeqCounters& seq,
                              const DiagTmFields& diag) noexcept {
    std::array<uint8_t, rc::kDiagSduUserBytes> sdu{};
    const uint8_t n = rc::pack_diag_sdu_user(sdu.data(), static_cast<uint8_t>(sdu.size()), diag);
    return (n > 0U) ? wrap_space_packet(out, out_len, kApidDiag, seq, sdu.data(), n) : 0U;
}

size_t encode_log_session_packet(uint8_t* out, size_t out_len, LogSeqCounters& seq,
                                 const LogSessionSdu& sdu) noexcept {
    std::array<uint8_t, kLogSessionSduBytes> buf{};
    const size_t n = pack_log_session_sdu(buf.data(), buf.size(), sdu);
    return (n > 0U) ? wrap_space_packet(out, out_len, kApidLogSession, seq, buf.data(), n) : 0U;
}

size_t encode_log_imu_batch_packet(uint8_t* out, size_t out_len, LogSeqCounters& seq,
                                   const LogImuBatchSdu& sdu) noexcept {
    std::array<uint8_t, kLogImuBatchMaxSduBytes> buf{};
    const size_t n = pack_log_imu_batch_sdu(buf.data(), buf.size(), sdu);
    return (n > 0U) ? wrap_space_packet(out, out_len, kApidLogImuBatch, seq, buf.data(), n) : 0U;
}

size_t encode_log_baro_packet(uint8_t* out, size_t out_len, LogSeqCounters& seq,
                              const LogBaroSdu& sdu) noexcept {
    std::array<uint8_t, kLogBaroSduBytes> buf{};
    const size_t n = pack_log_baro_sdu(buf.data(), buf.size(), sdu);
    return (n > 0U) ? wrap_space_packet(out, out_len, kApidLogBaro, seq, buf.data(), n) : 0U;
}

size_t encode_log_mag_packet(uint8_t* out, size_t out_len, LogSeqCounters& seq,
                             const LogMagSdu& sdu) noexcept {
    std::array<uint8_t, kLogMagSduBytes> buf{};
    const size_t n = pack_log_mag_sdu(buf.data(), buf.size(), sdu);
    return (n > 0U) ? wrap_space_packet(out, out_len, kApidLogMag, seq, buf.data(), n) : 0U;
}

size_t encode_log_status_packet(uint8_t* out, size_t out_len, LogSeqCounters& seq,
                                const LogStatusSdu& sdu) noexcept {
    std::array<uint8_t, kLogStatusSduBytes> buf{};
    const size_t n = pack_log_status_sdu(buf.data(), buf.size(), sdu);
    return (n > 0U) ? wrap_space_packet(out, out_len, kApidLogStatus, seq, buf.data(), n) : 0U;
}

size_t encode_log_event_packet(uint8_t* out, size_t out_len, LogSeqCounters& seq,
                               const LogEventSdu& sdu) noexcept {
    std::array<uint8_t, kLogEventSduBytes> buf{};
    const size_t n = pack_log_event_sdu(buf.data(), buf.size(), sdu);
    return (n > 0U) ? wrap_space_packet(out, out_len, kApidLogEvent, seq, buf.data(), n) : 0U;
}

size_t encode_log_diag_tier2_packet(uint8_t* out, size_t out_len, LogSeqCounters& seq,
                                    const LogDiagTier2Sdu& sdu) noexcept {
    std::array<uint8_t, kLogDiagTier2SduBytes> buf{};
    const size_t n = pack_log_diag_tier2_sdu(buf.data(), buf.size(), sdu);
    return (n > 0U) ? wrap_space_packet(out, out_len, kApidLogDiagTier2, seq, buf.data(), n) : 0U;
}

void ImuBatchAccumulator::reset(uint16_t period_us) noexcept {
    batch_ = LogImuBatchSdu{};
    period_us_ = period_us;
    batch_.imu_period_us = period_us;
}

bool ImuBatchAccumulator::push(uint64_t sample_time_us, uint16_t sample_seq,
                               const ImuRawSample& sample,
                               uint8_t quality_bits) noexcept {
    if (full()) {
        return true;
    }
    if (batch_.imu_sample_count == 0U) {
        stamp_cuc_l2_us(sample_time_us, &batch_.cuc_l2_coarse_s, &batch_.cuc_l2_fine);
        batch_.imu_first_sample_seq = sample_seq;
        batch_.imu_period_us = period_us_;
        batch_.imu_quality = 0U;
    }
    batch_.imu_samples[batch_.imu_sample_count] = sample;
    ++batch_.imu_sample_count;
    batch_.imu_quality = static_cast<uint8_t>(batch_.imu_quality | quality_bits);
    return full();
}

bool ImuBatchAccumulator::take(LogImuBatchSdu* out) noexcept {
    if ((out == nullptr) || empty()) {
        return false;
    }
    *out = batch_;
    reset(period_us_);
    return true;
}

PagePacketIter::PagePacketIter(const uint8_t* page) noexcept {
    if (page == nullptr) {
        return;
    }
    if ((rc::spl::page_check(page) != rc::spl::PageStatus::kValid) ||
        (rc::spl::page_version(page) != rc::spl::kFormatVersion)) {
        return;
    }
    payload_ = page + rc::spl::kHeaderBytes;
    payload_len_ = rc::spl::page_payload_len(page);
    expected_count_ = rc::spl::page_record_count(page);
    valid_ = true;
}

bool PagePacketIter::next(DecodedPacket* out) noexcept {
    if (!valid_ || error_ || (out == nullptr)) {
        return false;
    }
    if (pos_ >= payload_len_) {
        if (visited_ != expected_count_) {
            error_ = true;
        }
        return false;
    }
    if (visited_ >= expected_count_) {
        error_ = true;
        return false;
    }
    const size_t remaining = payload_len_ - pos_;
    if (remaining < starcom::ccsds::kSpacePacketMinSize) {
        error_ = true;
        return false;
    }
    const uint8_t* pkt_ptr = payload_ + pos_;
    const size_t data_len =
        (static_cast<size_t>(pkt_ptr[4]) << 8U) | static_cast<size_t>(pkt_ptr[5]);
    const size_t pkt_total = starcom::ccsds::kSpacePacketHeaderSize + data_len + 1U;
    if (pkt_total > remaining) {
        error_ = true;
        return false;
    }

    auto pkt_span = std::span<const std::byte>(
        reinterpret_cast<const std::byte*>(pkt_ptr), pkt_total);
    const auto decoded = starcom::ccsds::decodeSpacePacket(pkt_span);
    if (!decoded.has_value()) {
        error_ = true;
        return false;
    }

    out->header = decoded->fields;
    out->sdu = reinterpret_cast<const uint8_t*>(decoded->data.data());
    out->sdu_len = decoded->data.size();
    out->raw_packet = pkt_ptr;
    out->raw_len = pkt_total;

    pos_ += pkt_total;
    ++visited_;
    return true;
}

}  // namespace rc::log_ccsds
