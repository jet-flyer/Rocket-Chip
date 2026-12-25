// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// USB UT adapter for CCSDS 727.0-B-5 CFDP Class 1 + Transaction Closure.

#include "logging/cfdp_usb_offload.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <string_view>

namespace rc::logging {
namespace {

constexpr uint16_t kSpSeqMask = 0x3FFFU;
constexpr uint32_t kShift8 = 8U;
constexpr uint32_t kByteMask = 0xFFU;
constexpr uint32_t kDefaultClosureTimeoutMs = 5000U;
constexpr size_t kNameBufBytes = 24U;

size_t format_session_name(uint16_t sid, char* out, size_t cap) noexcept {
    // Format "FLT_NNNN.RCLOG" without stdio (JSF AV 22).
    static constexpr char kPrefix[] = "FLT_";
    static constexpr char kSuffix[] = ".RCLOG";
    if (cap < 15U) {
        return 0U;
    }
    std::memcpy(out, kPrefix, 4U);
    uint16_t v = sid;
    out[7] = static_cast<char>('0' + (v % 10U));
    v = static_cast<uint16_t>(v / 10U);
    out[6] = static_cast<char>('0' + (v % 10U));
    v = static_cast<uint16_t>(v / 10U);
    out[5] = static_cast<char>('0' + (v % 10U));
    v = static_cast<uint16_t>(v / 10U);
    out[4] = static_cast<char>('0' + (v % 10U));
    std::memcpy(out + 8U, kSuffix, 6U);
    out[14] = '\0';
    return 14U;
}

}  // namespace

void CfdpUsbOffload::reset() noexcept {
    sender_.reset();
    session_id_ = 0U;
    total_bytes_ = 0U;
    sp_seq_ = 0U;
    request_auto_delete_ = false;
}

bool CfdpUsbOffload::begin(const rc::log_store::SessionSpan& span,
                           uint64_t tx_seq_num,
                           bool request_auto_delete,
                           uint32_t now_ms) noexcept {
    if ((span.session_id == 0U) || (span.total_bytes == 0U)) {
        return false;
    }
    std::array<char, kNameBufBytes> name_buf{};
    const size_t nlen = format_session_name(span.session_id, name_buf.data(), name_buf.size());
    const std::string_view fname(name_buf.data(), nlen);

    starcom::cfdp::SenderConfig cfg{};
    cfg.src_entity_id = kCfdpVehicleEntityId;
    cfg.dst_entity_id = kCfdpGroundEntityId;
    cfg.tx_seq_num = tx_seq_num;
    cfg.entity_id_len = 2U;
    cfg.seq_num_len = 2U;
    cfg.crc_flag = true;
    cfg.closure_requested = true;
    cfg.checksum_type = starcom::cfdp::ChecksumType::kModular;
    cfg.closure_timeout_ms = kDefaultClosureTimeoutMs;
    cfg.request_delete_on_finish = request_auto_delete;

    if (!sender_.begin(cfg, span.total_bytes, fname, fname, now_ms)) {
        return false;
    }
    session_id_ = span.session_id;
    total_bytes_ = span.total_bytes;
    request_auto_delete_ = request_auto_delete;
    return true;
}

bool CfdpUsbOffload::active() const noexcept {
    const auto st = sender_.state();
    return (st != starcom::cfdp::SenderState::kIdle) &&
           (st != starcom::cfdp::SenderState::kComplete) &&
           (st != starcom::cfdp::SenderState::kFailed);
}

size_t CfdpUsbOffload::poll_tx_frame(uint8_t* out_frame, size_t out_cap,
                                     const uint8_t* file_chunk,
                                     size_t chunk_len,
                                     uint32_t now_ms) noexcept {
    if ((out_frame == nullptr) || (out_cap < (kCfdpUsbFrameHeaderBytes + 16U))) {
        return 0U;
    }
    std::array<std::byte, kCfdpUsbMaxFrameBytes> pdu_buf{};
    std::span<const std::byte> chunk_span{};
    if ((file_chunk != nullptr) && (chunk_len > 0U)) {
        chunk_span = std::as_bytes(std::span<const uint8_t>(file_chunk, chunk_len));
    }

    const auto pdu_res = sender_.pollEmit(pdu_buf, chunk_span, now_ms);
    if (!pdu_res.has_value() || (*pdu_res == 0U)) {
        return 0U;
    }

    starcom::ccsds::SpacePacketFields spf{};
    spf.telecommand = false;
    spf.secondary_header = false;
    spf.apid = static_cast<starcom::ccsds::Apid>(rc::log_ccsds::kApidCfdp);
    spf.seq_flags = 0b11U;
    spf.seq_count = sp_seq_;
    sp_seq_ = static_cast<uint16_t>((sp_seq_ + 1U) & kSpSeqMask);

    const std::span<std::byte> sp_out(
        reinterpret_cast<std::byte*>(out_frame + kCfdpUsbFrameHeaderBytes),
        out_cap - kCfdpUsbFrameHeaderBytes);
    const auto sp_res = starcom::ccsds::encodeSpacePacket(
        sp_out, spf, std::span<const std::byte>(pdu_buf.data(), *pdu_res));
    if (!sp_res.has_value()) {
        return 0U;
    }

    const auto sp_len = static_cast<uint16_t>(*sp_res);
    out_frame[0] = kCfdpUsbSync0;
    out_frame[1] = kCfdpUsbSync1;
    out_frame[2] = static_cast<uint8_t>((sp_len >> kShift8) & kByteMask);
    out_frame[3] = static_cast<uint8_t>(sp_len & kByteMask);
    return kCfdpUsbFrameHeaderBytes + *sp_res;
}

bool CfdpUsbOffload::on_rx_frame(const uint8_t* frame, size_t frame_len) noexcept {
    if ((frame == nullptr) || (frame_len < (kCfdpUsbFrameHeaderBytes + 7U))) {
        return false;
    }
    if ((frame[0] != kCfdpUsbSync0) || (frame[1] != kCfdpUsbSync1)) {
        return false;
    }
    const uint16_t sp_len = static_cast<uint16_t>(
        (static_cast<uint16_t>(frame[2]) << kShift8) | frame[3]);
    if (frame_len < (kCfdpUsbFrameHeaderBytes + sp_len)) {
        return false;
    }
    const std::span<const std::byte> sp_bytes(
        reinterpret_cast<const std::byte*>(frame + kCfdpUsbFrameHeaderBytes),
        sp_len);
    const auto sp = starcom::ccsds::decodeSpacePacket(sp_bytes);
    if (!sp.has_value()) {
        return false;
    }
    if (static_cast<uint16_t>(sp->fields.apid) != rc::log_ccsds::kApidCfdp) {
        return false;
    }
    return sender_.onRxPdu(sp->data);
}

bool CfdpUsbOffload::auto_erase_permitted(bool logger_is_idle,
                                          bool ground_state) const noexcept {
    return request_auto_delete_ && sender_.closureVerifiedOk() &&
           logger_is_idle && ground_state;
}

}  // namespace rc::logging
