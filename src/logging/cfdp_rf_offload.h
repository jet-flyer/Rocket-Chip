// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Proximity-1 RF UT adapter for CCSDS 727.0-B-5 CFDP Class 2 (Acknowledged)
// flight-log offload over APID 0x01F Space Packets.
//
// Zero heap, zero vtables, no Pico SDK dependencies (host-testable + target).
//
// Two-input safety gate (POST_LOGGING_3PHASE_PLAN §2 #5 / §6.3):
//   - Read-only RF offload permitted ONLY when:
//       (a) LoggerHsmState is NOT recording (IDLE / STOPPED / FULL), AND
//       (b) FlightPhase is kIdle, kLanded, or quiescent ground kAbort
//           (abort_quiescent == true, i.e., post-abort_timeout_ms).
//     Airborne kAbort and kFault are strictly refused.
//   - Downloads NEVER bundle auto-erase (IRREVERSIBLE_ACTIONS.md Class B).
//   - Explicit two-step RF erase (CfdpRfCtrlOp::kEraseAll with 4-byte "ERAS"
//     confirmation magic) is permitted ONLY when:
//       FlightPhase == kIdle AND LoggerHsmState == LOGGER_HSM_IDLE
//       AND no CFDP offload is active.
//     Never erases in kLanded or kAbort.
//
// Modem MTU reconciliation (C-m2):
//   - LoRa driver cap is sx1276::kLoRaMaxPayload = 128 B PLTU -> 88 B FileData
//     chunk (total PLTU = 122 B <= 128 B, 4-byte aligned for modular checksum).
//   - FSK event buffer cap is RadioTxEvt::buf[256] (255 B PLTU) -> 200 B
//     FileData chunk (total PLTU = 234 B <= 255 B, 4-byte aligned).

#ifndef ROCKETCHIP_LOGGING_CFDP_RF_OFFLOAD_H
#define ROCKETCHIP_LOGGING_CFDP_RF_OFFLOAD_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "flight_director/flight_state.h"
#include "logging/cfdp_usb_offload.h"
#include "logging/flight_logger.h"
#include "logging/log_ccsds_codecs_gen.h"
#include "logging/log_store.h"
#include "starcom/ccsds/space_packet.h"
#include "starcom/cfdp/entity.h"

namespace rc::logging {

inline constexpr size_t kCfdpRfLoRaChunkBytes = 88U;   // 122 B PLTU <= 128 B LoRa cap
inline constexpr size_t kCfdpRfFskChunkBytes = 200U;   // 234 B PLTU <= 255 B RadioTxEvt cap
inline constexpr size_t kCfdpRfMaxSpacePacketBytes = 240U;

// APID 0x01F control sub-protocol magic ("RC", top 3 bits 0b010 != CFDP v1 0b001).
inline constexpr uint8_t kCfdpCtrlMagic0 = 0x52U;  // 'R'
inline constexpr uint8_t kCfdpCtrlMagic1 = 0x43U;  // 'C'

// 4-byte confirmation magic ("ERAS") required on kEraseAll TC packets.
inline constexpr std::array<uint8_t, 4U> kCfdpEraseMagic = {
    0x45U, 0x52U, 0x41U, 0x53U,
};

enum class CfdpRfCtrlOp : uint8_t {
    kNone         = 0x00U,
    kStartSession = 0x01U,  // TC: [0x52,0x43,0x01,0,sid_hi,sid_lo,seq_hi,seq_lo] (always read-only)
    kListSessions = 0x02U,  // TC: [0x52,0x43,0x02,0,0,0,0,0]
    kAbortOffload = 0x03U,  // TC: [0x52,0x43,0x03,0,0,0,0,0]
    kEraseAll     = 0x04U,  // TC: [0x52,0x43,0x04,0,'E','R','A','S'] (explicit 2-step erase)
    kStartRefused = 0x81U,  // TM: [0x52,0x43,0x81,reason,sid_hi,sid_lo]
    kSessionList  = 0x82U,  // TM: [0x52,0x43,0x82,count,used_be32,total_be32,(sid_be16,bytes_be32)*N]
    kEraseReply   = 0x83U,  // TM: [0x52,0x43,0x83,status]
};

enum class CfdpRfRefusalReason : uint8_t {
    kNone             = 0x00U,
    kStateGateRefused = 0x01U,
    kSessionNotFound  = 0x02U,
    kBusy             = 0x03U,
    kLoggerNotInit    = 0x04U,
};

enum class CfdpRfEraseStatus : uint8_t {
    kStarted          = 0x00U,
    kStateGateRefused = 0x01U,
    kBusy             = 0x02U,
    kNothingToErase   = 0x03U,
    kBadMagic         = 0x04U,
    kLoggerNotInit    = 0x05U,
};

struct CfdpRfGateInput {
    rc::FlightPhase phase = rc::FlightPhase::kFault;
    bool abort_quiescent = false;  // true only when kAbort && markers.landing_ms != 0
    LoggerHsmState logger_state = LOGGER_HSM_IDLE;
};

struct CfdpRfCtrlRequest {
    CfdpRfCtrlOp op = CfdpRfCtrlOp::kNone;
    bool erase_magic_ok = false;
    uint16_t session_id = 0U;   // 0 = latest session
    uint16_t tx_seq_num = 1U;
};

// Two-input state gate helpers.
[[nodiscard]] bool cfdp_rf_read_permitted(const CfdpRfGateInput& gate) noexcept;
[[nodiscard]] bool cfdp_rf_explicit_erase_permitted(
    const CfdpRfGateInput& gate,
    bool erase_magic_ok,
    bool offload_active) noexcept;
[[nodiscard]] size_t cfdp_rf_max_chunk_bytes(bool is_fsk) noexcept;

// Control message helpers over APID 0x01F user data.
[[nodiscard]] bool cfdp_rf_is_ctrl_payload(std::span<const std::byte> user_data) noexcept;
[[nodiscard]] bool cfdp_rf_decode_ctrl_request(std::span<const std::byte> user_data,
                                               CfdpRfCtrlRequest* out) noexcept;
[[nodiscard]] size_t cfdp_rf_encode_refusal_sp(uint8_t* out_sp, size_t out_cap,
                                               uint16_t sp_seq,
                                               CfdpRfRefusalReason reason,
                                               uint16_t session_id) noexcept;
struct CfdpRfStorageUsage {
    uint32_t used_pages = 0U;
    uint32_t total_pages = 0U;
};

[[nodiscard]] size_t cfdp_rf_encode_session_list_sp(
    uint8_t* out_sp, size_t out_cap, uint16_t sp_seq,
    const rc::log_store::SessionSpan* spans, size_t span_count,
    CfdpRfStorageUsage storage) noexcept;
[[nodiscard]] size_t cfdp_rf_encode_erase_reply_sp(
    uint8_t* out_sp, size_t out_cap, uint16_t sp_seq,
    CfdpRfEraseStatus status) noexcept;

// Incremental [0xCF, 0xDF, len_hi, len_lo][SpacePacket] USB frame parser
// used on Station USB to transparently relay APID 0x01F uplink frames without
// interfering with ASCII CLI keys or MAVLink STX (0xFD/0xFE).
class CfdpUsbFrameParser {
public:
    void reset() noexcept;

    // Feed one USB byte. Returns true if consumed by the CFDP frame parser.
    // Sets `frame_ready_out = true` when a complete Space Packet is ready in frame().
    bool feed(uint8_t byte, bool* frame_ready_out) noexcept;

    [[nodiscard]] std::span<const uint8_t> frame() const noexcept {
        return std::span<const uint8_t>(buf_.data(), expected_len_);
    }

private:
    enum class ParseState : uint8_t {
        kWaitSync0 = 0U,
        kWaitSync1,
        kWaitLenHi,
        kWaitLenLo,
        kPayload,
    };

    ParseState state_ = ParseState::kWaitSync0;
    uint16_t expected_len_ = 0U;
    uint16_t pos_ = 0U;
    std::array<uint8_t, kCfdpRfMaxSpacePacketBytes> buf_{};
};

// Vehicle-side CFDP Class 2 Proximity-1 RF offload engine (strictly read-only).
class CfdpRfOffload {
public:
    void reset() noexcept;

    CfdpRfRefusalReason begin(const CfdpRfGateInput& gate,
                              const rc::log_store::SessionSpan& span,
                              uint64_t tx_seq_num,
                              uint32_t now_ms) noexcept;

    [[nodiscard]] bool active() const noexcept { return sender_.active(); }
    [[nodiscard]] bool needs_file_chunk() const noexcept {
        return sender_.needsFileChunk();
    }
    [[nodiscard]] uint16_t session_id() const noexcept { return session_id_; }
    [[nodiscard]] uint32_t next_file_offset() const noexcept {
        return sender_.nextFileOffset();
    }
    [[nodiscard]] uint32_t next_chunk_max_bytes() const noexcept {
        return sender_.nextChunkMaxBytes();
    }
    [[nodiscard]] starcom::cfdp::Class2SenderState state() const noexcept {
        return sender_.state();
    }
    [[nodiscard]] uint16_t next_sp_seq() noexcept;

    // Advance timers and enforce the two-input state gate (aborts immediately
    // if vehicle arms or starts logging mid-transfer).
    void tick(const CfdpRfGateInput& gate, uint32_t now_ms) noexcept;

    // Emit next APID 0x01F Space Packet (Metadata, FileData, EOF, or ACK(Finished)).
    // Returns encoded Space Packet length (0 if none ready or gate refused).
    [[nodiscard]] size_t poll_tx_space_packet(
        const CfdpRfGateInput& gate,
        uint8_t* out_sp, size_t out_cap,
        const uint8_t* file_chunk, size_t chunk_len,
        uint32_t now_ms) noexcept;

    // Feed inbound CFDP PDU (user data of an APID 0x01F TC Space Packet).
    bool on_rx_pdu(std::span<const std::byte> pdu_bytes, uint32_t now_ms) noexcept;

    [[nodiscard]] bool closure_verified_ok() const noexcept {
        return sender_.closureVerifiedOk();
    }

private:
    starcom::cfdp::Class2Sender sender_{};
    uint16_t session_id_ = 0U;
    uint32_t total_bytes_ = 0U;
    uint16_t sp_seq_ = 0U;
};

}  // namespace rc::logging

#endif  // ROCKETCHIP_LOGGING_CFDP_RF_OFFLOAD_H
