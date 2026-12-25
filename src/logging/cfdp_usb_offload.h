// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// USB UT adapter for CCSDS 727.0-B-5 CFDP Class 1 + Transaction Closure
// offload of Format 3 SPG1 flight log sessions over APID 0x01F Space Packets.
//
// Zero heap, zero vtables, no Pico SDK dependencies (host-testable + target).
// Auto-erase gate: auto_erase_permitted() returns true ONLY when a CRC-valid
// Table 5-7 Finished PDU confirmed NoError + DataComplete + RetainedSuccessfully
// AND the logger is in IDLE on the ground.

#ifndef ROCKETCHIP_LOGGING_CFDP_USB_OFFLOAD_H
#define ROCKETCHIP_LOGGING_CFDP_USB_OFFLOAD_H

#include <cstddef>
#include <cstdint>
#include <span>

#include "logging/log_ccsds_codecs_gen.h"
#include "logging/log_store.h"
#include "starcom/ccsds/space_packet.h"
#include "starcom/cfdp/entity.h"

namespace rc::logging {

inline constexpr uint8_t kCfdpUsbSync0 = 0xCFU;
inline constexpr uint8_t kCfdpUsbSync1 = 0xDFU;
inline constexpr size_t kCfdpUsbFrameHeaderBytes = 4U;  // [0xCF, 0xDF, len_hi, len_lo]
inline constexpr size_t kCfdpUsbMaxChunkBytes = 256U;   // 1 SPG1 page per File Data PDU
inline constexpr size_t kCfdpUsbMaxFrameBytes = 320U;
inline constexpr uint64_t kCfdpVehicleEntityId = 1U;
inline constexpr uint64_t kCfdpGroundEntityId = 2U;

class CfdpUsbOffload {
public:
    void reset() noexcept;

    bool begin(const rc::log_store::SessionSpan& span,
               uint64_t tx_seq_num,
               bool request_auto_delete,
               uint32_t now_ms) noexcept;

    [[nodiscard]] bool active() const noexcept;
    [[nodiscard]] bool needs_file_chunk() const noexcept {
        return sender_.needsFileChunk();
    }
    [[nodiscard]] uint16_t session_id() const noexcept { return session_id_; }
    [[nodiscard]] uint32_t next_file_offset() const noexcept {
        return sender_.nextFileOffset();
    }
    [[nodiscard]] uint32_t total_bytes() const noexcept { return total_bytes_; }
    [[nodiscard]] starcom::cfdp::SenderState state() const noexcept {
        return sender_.state();
    }

    // Emit next framed APID 0x01F Space Packet ([0xCF 0xDF len_be16][SP(PDU)]).
    // Returns total frame bytes written to `out_frame` (0 if none ready).
    [[nodiscard]] size_t poll_tx_frame(uint8_t* out_frame, size_t out_cap,
                                       const uint8_t* file_chunk,
                                       size_t chunk_len,
                                       uint32_t now_ms) noexcept;

    // Consume an inbound framed APID 0x01F Space Packet (Finished PDU).
    // Returns true if a matching Finished PDU was processed.
    bool on_rx_frame(const uint8_t* frame, size_t frame_len) noexcept;

    void tick(uint32_t now_ms) noexcept { sender_.tick(now_ms); }

    // Safety gate for post-offload erase: true ONLY on Table 5-7 Finished OK
    // when auto-delete was requested AND vehicle is IDLE on the ground.
    [[nodiscard]] bool auto_erase_permitted(bool logger_is_idle,
                                            bool ground_state) const noexcept;

    [[nodiscard]] bool closure_verified_ok() const noexcept {
        return sender_.closureVerifiedOk();
    }

private:
    starcom::cfdp::Class1Sender sender_{};
    uint16_t session_id_ = 0U;
    uint32_t total_bytes_ = 0U;
    uint16_t sp_seq_ = 0U;
    bool request_auto_delete_ = false;
};

}  // namespace rc::logging

#endif  // ROCKETCHIP_LOGGING_CFDP_USB_OFFLOAD_H
