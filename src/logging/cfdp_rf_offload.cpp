// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Proximity-1 RF UT adapter for CCSDS 727.0-B-5 CFDP Class 2 offload.

#include "logging/cfdp_rf_offload.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <string_view>

namespace rc::logging {
namespace {

constexpr uint16_t kSpSeqMask = 0x3FFFU;
constexpr size_t kNameBufBytes = 24U;
constexpr size_t kMaxListedSessions = 12U;
constexpr uint32_t kDefaultRfAckTimeoutMs = 2000U;
constexpr uint8_t kDefaultRfAckLimit = 6U;
constexpr uint32_t kDefaultRfInactivityMs = 20000U;

size_t format_rf_session_name(uint16_t sid, char* out, size_t cap) noexcept {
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

size_t wrap_cfdp_tm_space_packet(uint8_t* out_sp, size_t out_cap,
                                 uint16_t sp_seq,
                                 std::span<const std::byte> user_data) noexcept {
    if ((out_sp == nullptr) || (user_data.empty()) ||
        (out_cap < (6U + user_data.size()))) {
        return 0U;
    }
    starcom::ccsds::SpacePacketFields spf{};
    spf.telecommand = false;
    spf.secondary_header = false;
    spf.apid = static_cast<starcom::ccsds::Apid>(rc::log_ccsds::kApidCfdp);
    spf.seq_flags = 0b11U;
    spf.seq_count = static_cast<uint16_t>(sp_seq & kSpSeqMask);

    const std::span<std::byte> dst(reinterpret_cast<std::byte*>(out_sp), out_cap);
    const auto res = starcom::ccsds::encodeSpacePacket(dst, spf, user_data);
    return res.has_value() ? *res : 0U;
}

}  // namespace

bool cfdp_rf_read_permitted(const CfdpRfGateInput& gate) noexcept {
    const bool logger_ok = (gate.logger_state == LOGGER_HSM_IDLE) ||
                           (gate.logger_state == LOGGER_HSM_STOPPED) ||
                           (gate.logger_state == LOGGER_HSM_FULL);
    if (!logger_ok) {
        return false;
    }
    if ((gate.phase == rc::FlightPhase::kIdle) ||
        (gate.phase == rc::FlightPhase::kLanded)) {
        return true;
    }
    return (gate.phase == rc::FlightPhase::kAbort) && gate.abort_quiescent;
}

bool cfdp_rf_explicit_erase_permitted(const CfdpRfGateInput& gate,
                                      bool erase_magic_ok,
                                      bool offload_active) noexcept {
    return erase_magic_ok && !offload_active &&
           (gate.phase == rc::FlightPhase::kIdle) &&
           (gate.logger_state == LOGGER_HSM_IDLE);
}

size_t cfdp_rf_max_chunk_bytes(bool is_fsk) noexcept {
    return is_fsk ? kCfdpRfFskChunkBytes : kCfdpRfLoRaChunkBytes;
}

bool cfdp_rf_is_ctrl_payload(std::span<const std::byte> user_data) noexcept {
    return (user_data.size() >= 3U) &&
           (std::to_integer<uint8_t>(user_data[0]) == kCfdpCtrlMagic0) &&
           (std::to_integer<uint8_t>(user_data[1]) == kCfdpCtrlMagic1);
}

bool cfdp_rf_decode_ctrl_request(std::span<const std::byte> user_data,
                                 CfdpRfCtrlRequest* out) noexcept {
    if ((out == nullptr) || !cfdp_rf_is_ctrl_payload(user_data) ||
        (user_data.size() < 8U)) {
        return false;
    }
    const uint8_t op_u8 = std::to_integer<uint8_t>(user_data[2]);
    if ((op_u8 != static_cast<uint8_t>(CfdpRfCtrlOp::kStartSession)) &&
        (op_u8 != static_cast<uint8_t>(CfdpRfCtrlOp::kListSessions)) &&
        (op_u8 != static_cast<uint8_t>(CfdpRfCtrlOp::kAbortOffload)) &&
        (op_u8 != static_cast<uint8_t>(CfdpRfCtrlOp::kEraseAll))) {
        return false;
    }
    out->op = static_cast<CfdpRfCtrlOp>(op_u8);
    out->erase_magic_ok =
        (std::to_integer<uint8_t>(user_data[4]) == kCfdpEraseMagic[0]) &&
        (std::to_integer<uint8_t>(user_data[5]) == kCfdpEraseMagic[1]) &&
        (std::to_integer<uint8_t>(user_data[6]) == kCfdpEraseMagic[2]) &&
        (std::to_integer<uint8_t>(user_data[7]) == kCfdpEraseMagic[3]);
    out->session_id = static_cast<uint16_t>(
        (static_cast<uint16_t>(std::to_integer<uint8_t>(user_data[4])) << 8U) |
        static_cast<uint16_t>(std::to_integer<uint8_t>(user_data[5])));
    out->tx_seq_num = static_cast<uint16_t>(
        (static_cast<uint16_t>(std::to_integer<uint8_t>(user_data[6])) << 8U) |
        static_cast<uint16_t>(std::to_integer<uint8_t>(user_data[7])));
    if (out->tx_seq_num == 0U) {
        out->tx_seq_num = 1U;
    }
    return true;
}

size_t cfdp_rf_encode_refusal_sp(uint8_t* out_sp, size_t out_cap,
                                 uint16_t sp_seq,
                                 CfdpRfRefusalReason reason,
                                 uint16_t session_id) noexcept {
    std::array<std::byte, 6U> payload{};
    payload[0] = std::byte{kCfdpCtrlMagic0};
    payload[1] = std::byte{kCfdpCtrlMagic1};
    payload[2] = std::byte{static_cast<uint8_t>(CfdpRfCtrlOp::kStartRefused)};
    payload[3] = std::byte{static_cast<uint8_t>(reason)};
    payload[4] = std::byte{static_cast<uint8_t>((session_id >> 8U) & 0xFFU)};
    payload[5] = std::byte{static_cast<uint8_t>(session_id & 0xFFU)};
    return wrap_cfdp_tm_space_packet(out_sp, out_cap, sp_seq, payload);
}

size_t cfdp_rf_encode_session_list_sp(
    uint8_t* out_sp, size_t out_cap, uint16_t sp_seq,
    const rc::log_store::SessionSpan* spans, size_t span_count,
    uint32_t used_pages, uint32_t total_pages) noexcept {
    const size_t n = (spans != nullptr)
        ? ((span_count < kMaxListedSessions) ? span_count : kMaxListedSessions)
        : 0U;
    std::array<std::byte, 12U + (kMaxListedSessions * 6U)> payload{};
    payload[0] = std::byte{kCfdpCtrlMagic0};
    payload[1] = std::byte{kCfdpCtrlMagic1};
    payload[2] = std::byte{static_cast<uint8_t>(CfdpRfCtrlOp::kSessionList)};
    payload[3] = std::byte{static_cast<uint8_t>(n)};
    payload[4] = std::byte{static_cast<uint8_t>((used_pages >> 24U) & 0xFFU)};
    payload[5] = std::byte{static_cast<uint8_t>((used_pages >> 16U) & 0xFFU)};
    payload[6] = std::byte{static_cast<uint8_t>((used_pages >> 8U) & 0xFFU)};
    payload[7] = std::byte{static_cast<uint8_t>(used_pages & 0xFFU)};
    payload[8] = std::byte{static_cast<uint8_t>((total_pages >> 24U) & 0xFFU)};
    payload[9] = std::byte{static_cast<uint8_t>((total_pages >> 16U) & 0xFFU)};
    payload[10] = std::byte{static_cast<uint8_t>((total_pages >> 8U) & 0xFFU)};
    payload[11] = std::byte{static_cast<uint8_t>(total_pages & 0xFFU)};
    size_t pos = 12U;
    for (size_t i = 0U; i < n; ++i) {
        const uint16_t sid = spans[i].session_id;
        const uint32_t bytes = spans[i].total_bytes;
        payload[pos++] = std::byte{static_cast<uint8_t>((sid >> 8U) & 0xFFU)};
        payload[pos++] = std::byte{static_cast<uint8_t>(sid & 0xFFU)};
        payload[pos++] = std::byte{static_cast<uint8_t>((bytes >> 24U) & 0xFFU)};
        payload[pos++] = std::byte{static_cast<uint8_t>((bytes >> 16U) & 0xFFU)};
        payload[pos++] = std::byte{static_cast<uint8_t>((bytes >> 8U) & 0xFFU)};
        payload[pos++] = std::byte{static_cast<uint8_t>(bytes & 0xFFU)};
    }
    return wrap_cfdp_tm_space_packet(
        out_sp, out_cap, sp_seq, std::span<const std::byte>(payload.data(), pos));
}

size_t cfdp_rf_encode_erase_reply_sp(
    uint8_t* out_sp, size_t out_cap, uint16_t sp_seq,
    CfdpRfEraseStatus status) noexcept {
    std::array<std::byte, 4U> payload{};
    payload[0] = std::byte{kCfdpCtrlMagic0};
    payload[1] = std::byte{kCfdpCtrlMagic1};
    payload[2] = std::byte{static_cast<uint8_t>(CfdpRfCtrlOp::kEraseReply)};
    payload[3] = std::byte{static_cast<uint8_t>(status)};
    return wrap_cfdp_tm_space_packet(out_sp, out_cap, sp_seq, payload);
}

// ============================================================================
// CfdpUsbFrameParser
// ============================================================================

void CfdpUsbFrameParser::reset() noexcept {
    state_ = ParseState::kWaitSync0;
    expected_len_ = 0U;
    pos_ = 0U;
}

bool CfdpUsbFrameParser::feed(uint8_t byte, bool* frame_ready_out) noexcept {
    if (frame_ready_out != nullptr) {
        *frame_ready_out = false;
    }
    switch (state_) {
    case ParseState::kWaitSync0:
        if (byte == kCfdpUsbSync0) {
            state_ = ParseState::kWaitSync1;
            return true;
        }
        return false;
    case ParseState::kWaitSync1:
        if (byte == kCfdpUsbSync1) {
            state_ = ParseState::kWaitLenHi;
            return true;
        }
        state_ = (byte == kCfdpUsbSync0) ? ParseState::kWaitSync1
                                         : ParseState::kWaitSync0;
        return (state_ == ParseState::kWaitSync1);
    case ParseState::kWaitLenHi:
        expected_len_ = static_cast<uint16_t>(static_cast<uint16_t>(byte) << 8U);
        state_ = ParseState::kWaitLenLo;
        return true;
    case ParseState::kWaitLenLo:
        expected_len_ = static_cast<uint16_t>(expected_len_ | byte);
        pos_ = 0U;
        if ((expected_len_ < 7U) || (expected_len_ > kCfdpRfMaxSpacePacketBytes)) {
            reset();
            return true;
        }
        state_ = ParseState::kPayload;
        return true;
    case ParseState::kPayload:
        buf_[pos_++] = byte;
        if (pos_ >= expected_len_) {
            state_ = ParseState::kWaitSync0;
            if (frame_ready_out != nullptr) {
                *frame_ready_out = true;
            }
        }
        return true;
    default:
        reset();
        return false;
    }
}

// ============================================================================
// CfdpRfOffload
// ============================================================================

void CfdpRfOffload::reset() noexcept {
    sender_.reset();
    session_id_ = 0U;
    total_bytes_ = 0U;
}

uint16_t CfdpRfOffload::next_sp_seq() noexcept {
    const uint16_t cur = sp_seq_;
    sp_seq_ = static_cast<uint16_t>((sp_seq_ + 1U) & kSpSeqMask);
    return cur;
}

CfdpRfRefusalReason CfdpRfOffload::begin(
    const CfdpRfGateInput& gate,
    const rc::log_store::SessionSpan& span,
    uint64_t tx_seq_num,
    uint32_t now_ms) noexcept {
    if (!cfdp_rf_read_permitted(gate)) {
        return CfdpRfRefusalReason::kStateGateRefused;
    }
    if (sender_.active()) {
        return CfdpRfRefusalReason::kBusy;
    }
    if ((span.session_id == 0U) || (span.total_bytes == 0U)) {
        return CfdpRfRefusalReason::kSessionNotFound;
    }
    std::array<char, kNameBufBytes> name_buf{};
    const size_t nlen =
        format_rf_session_name(span.session_id, name_buf.data(), name_buf.size());
    const std::string_view fname(name_buf.data(), nlen);

    starcom::cfdp::Class2SenderConfig cfg{};
    cfg.src_entity_id = kCfdpVehicleEntityId;
    cfg.dst_entity_id = kCfdpGroundEntityId;
    cfg.tx_seq_num = tx_seq_num;
    cfg.entity_id_len = 2U;
    cfg.seq_num_len = 2U;
    cfg.crc_flag = true;
    cfg.checksum_type = starcom::cfdp::ChecksumType::kModular;
    cfg.request_delete_on_finish = false;  // Downloads are strictly read-only.
    cfg.ack_timeout_ms = kDefaultRfAckTimeoutMs;
    cfg.ack_limit = kDefaultRfAckLimit;
    cfg.inactivity_timeout_ms = kDefaultRfInactivityMs;

    if (!sender_.begin(cfg, span.total_bytes, fname, fname, now_ms)) {
        return CfdpRfRefusalReason::kSessionNotFound;
    }
    session_id_ = span.session_id;
    total_bytes_ = span.total_bytes;
    return CfdpRfRefusalReason::kNone;
}

void CfdpRfOffload::tick(const CfdpRfGateInput& gate, uint32_t now_ms) noexcept {
    if (sender_.active() && !cfdp_rf_read_permitted(gate)) {
        // Immediate abort if vehicle arms, launches, or starts recording.
        reset();
        return;
    }
    sender_.tick(now_ms);
}

size_t CfdpRfOffload::poll_tx_space_packet(
    const CfdpRfGateInput& gate,
    uint8_t* out_sp, size_t out_cap,
    const uint8_t* file_chunk, size_t chunk_len,
    uint32_t now_ms) noexcept {
    if (!cfdp_rf_read_permitted(gate)) {
        if (sender_.active()) {
            reset();
        }
        return 0U;
    }
    if ((out_sp == nullptr) || (out_cap < 24U)) {
        return 0U;
    }
    std::array<std::byte, kCfdpRfMaxSpacePacketBytes> pdu_buf{};
    std::span<const std::byte> chunk_span{};
    if ((file_chunk != nullptr) && (chunk_len > 0U)) {
        chunk_span = std::as_bytes(std::span<const uint8_t>(file_chunk, chunk_len));
    }
    const auto pdu_res = sender_.pollEmit(pdu_buf, chunk_span, now_ms);
    if (!pdu_res.has_value() || (*pdu_res == 0U)) {
        return 0U;
    }
    return wrap_cfdp_tm_space_packet(
        out_sp, out_cap, next_sp_seq(),
        std::span<const std::byte>(pdu_buf.data(), *pdu_res));
}

bool CfdpRfOffload::on_rx_pdu(std::span<const std::byte> pdu_bytes,
                              uint32_t now_ms) noexcept {
    return sender_.onRxPdu(pdu_bytes, now_ms);
}

}  // namespace rc::logging
