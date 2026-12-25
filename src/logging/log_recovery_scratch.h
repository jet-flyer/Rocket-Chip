// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Watchdog scratch register recovery token for mid-flight reset log append.
//
// Stores active session_id (16-bit) and next_page_seq (24-bit) with a magic
// tag and 8-bit XOR/complement check across two 32-bit scratch registers
// (RP2350 watchdog_hw->scratch[0..1], which survive non-POR watchdog/AIRCR
// resets while remaining untouched by Pico SDK reboot magic in scratch[4..7]).
//
// Pure header: host-testable without Pico SDK.

#ifndef ROCKETCHIP_LOGGING_LOG_RECOVERY_SCRATCH_H
#define ROCKETCHIP_LOGGING_LOG_RECOVERY_SCRATCH_H

#include <cstdint>

namespace rc::logging {

inline constexpr uint32_t kLogRecoveryMagicMask = 0xFFFF0000U;
inline constexpr uint32_t kLogRecoveryMagic     = 0x524C0000U;  // "RL"
inline constexpr uint32_t kLogRecoverySeqMask   = 0x00FFFFFFU;
inline constexpr uint32_t kLogRecoveryShift16   = 16U;
inline constexpr uint32_t kLogRecoveryShift24   = 24U;
inline constexpr uint32_t kLogRecoveryShift8    = 8U;
inline constexpr uint32_t kLogRecoveryByteMask  = 0xFFU;
inline constexpr uint32_t kLogRecoverySeed      = 0xA5U;

struct LogRecoveryToken {
    uint16_t session_id = 0U;
    uint32_t next_page_seq = 0U;
    bool valid = false;
};

inline uint8_t recovery_token_check(uint16_t sid, uint32_t next_seq) noexcept {
    const uint32_t seq24 = next_seq & kLogRecoverySeqMask;
    uint32_t acc = kLogRecoverySeed;
    acc ^= (static_cast<uint32_t>(sid) & kLogRecoveryByteMask);
    acc ^= ((static_cast<uint32_t>(sid) >> kLogRecoveryShift8) & kLogRecoveryByteMask);
    acc ^= (seq24 & kLogRecoveryByteMask);
    acc ^= ((seq24 >> kLogRecoveryShift8) & kLogRecoveryByteMask);
    acc ^= ((seq24 >> kLogRecoveryShift16) & kLogRecoveryByteMask);
    return static_cast<uint8_t>(acc & kLogRecoveryByteMask);
}

inline void pack_recovery_scratch(uint16_t sid, uint32_t next_seq,
                                  uint32_t* s0, uint32_t* s1) noexcept {
    if ((s0 == nullptr) || (s1 == nullptr)) {
        return;
    }
    const uint32_t seq24 = next_seq & kLogRecoverySeqMask;
    const uint8_t chk = recovery_token_check(sid, seq24);
    *s0 = kLogRecoveryMagic | static_cast<uint32_t>(sid);
    *s1 = (static_cast<uint32_t>(chk) << kLogRecoveryShift24) | seq24;
}

inline void clear_recovery_scratch(uint32_t* s0, uint32_t* s1) noexcept {
    if (s0 != nullptr) {
        *s0 = 0U;
    }
    if (s1 != nullptr) {
        *s1 = 0U;
    }
}

inline LogRecoveryToken unpack_recovery_scratch(uint32_t s0, uint32_t s1) noexcept {
    LogRecoveryToken out{};
    if ((s0 & kLogRecoveryMagicMask) != kLogRecoveryMagic) {
        return out;
    }
    const uint16_t sid = static_cast<uint16_t>(s0 & 0xFFFFU);
    if (sid == 0U) {
        return out;
    }
    const uint32_t seq24 = s1 & kLogRecoverySeqMask;
    const uint8_t got_chk =
        static_cast<uint8_t>((s1 >> kLogRecoveryShift24) & kLogRecoveryByteMask);
    if (got_chk != recovery_token_check(sid, seq24)) {
        return out;
    }
    out.session_id = sid;
    out.next_page_seq = seq24;
    out.valid = true;
    return out;
}

}  // namespace rc::logging

#endif  // ROCKETCHIP_LOGGING_LOG_RECOVERY_SCRATCH_H
