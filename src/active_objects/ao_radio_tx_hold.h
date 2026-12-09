// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// R-70 (C2b) AO_Radio one-deep hold buffer with start-retry accounting.
// Keeps the held frame intact if radio_start_tx() fails and preserves FIFO
// order across TX timeouts (R-70 paths (i) and (ii)).
#ifndef ROCKETCHIP_AO_RADIO_TX_HOLD_H
#define ROCKETCHIP_AO_RADIO_TX_HOLD_H

#include <cstdint>
#include <cstring>

#include "rocketchip/ao_signals.h"

namespace rc {

// Matches kTxFailReinitThresh = 3 in ao_radio.cpp; 30 ms at 100 Hz.
inline constexpr std::uint8_t kHeldTxMaxStartFails = 3U;

struct RadioTxHold {
    std::uint8_t buf[sizeof(RadioTxEvt::buf)] = {};
    std::uint8_t len = 0U;
    std::uint8_t start_fails = 0U;

    bool empty() const noexcept { return len == 0U; }

    bool has_frame() const noexcept { return len > 0U; }

    static_assert(sizeof(RadioTxEvt::buf) >= 255U,
                  "RadioTxEvt::buf must fit max uint8_t payload");

    bool store(const std::uint8_t* data,
               std::uint8_t n,
               std::uint8_t initial_fails = 0U) noexcept {
        if (len != 0U || data == nullptr || n == 0U) {
            return false;
        }
        std::memcpy(buf, data, n);
        len = n;
        start_fails = initial_fails;
        return true;
    }

    void commit_started() noexcept {
        len = 0U;
        start_fails = 0U;
    }

    // Returns true when the retry limit is reached and the frame is dropped.
    bool note_start_failed() noexcept {
        if (len == 0U) {
            return false;
        }
        if (start_fails < kHeldTxMaxStartFails) {
            ++start_fails;
        }
        if (start_fails >= kHeldTxMaxStartFails) {
            len = 0U;
            start_fails = 0U;
            return true;
        }
        return false;
    }
};

}  // namespace rc

#endif  // ROCKETCHIP_AO_RADIO_TX_HOLD_H
