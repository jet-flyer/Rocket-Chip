// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// R-70 (C2b): per-post SIG_RADIO_TX ring buffer and drain cap for AO_Telemetry.
// QP posts pointers without copying, so each frame posted before AO_Radio runs
// must hold its own RadioTxEvt slot until AO_Radio takes it.
#ifndef ROCKETCHIP_AO_TELEMETRY_TX_H
#define ROCKETCHIP_AO_TELEMETRY_TX_H

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <type_traits>

#include "rocketchip/ao_signals.h"
#include "starcom_adapt/prox_link_session.h"

namespace rc {

// Matches AO_Radio capacity: one frame on the air and one in RadioTxHold.
inline constexpr std::uint8_t kScTxPostCap = 2U;
inline constexpr std::uint8_t kScTxSlots = 2U;

static_assert(starcom_adapt::kAirMtu <= sizeof(RadioTxEvt::buf),
              "kAirMtu must fit in RadioTxEvt::buf");

class ScTxRing {
public:
    bool room() const noexcept { return pending_ < kScTxPostCap; }

    std::uint8_t pending() const noexcept { return pending_; }

    RadioTxEvt* stage(std::span<const std::byte> octets) noexcept {
        if (octets.empty() || octets.size() > sizeof(RadioTxEvt::buf) ||
            !room()) {
            return nullptr;
        }
        const std::uint8_t idx = next_;
        RadioTxEvt& evt = slot_[idx];
        evt.super.sig = SIG_RADIO_TX;
        evt.super.refCtr_ = 0U;
        std::memcpy(evt.buf, octets.data(), octets.size());
        evt.len = static_cast<std::uint8_t>(octets.size());
        next_ = static_cast<std::uint8_t>((idx + 1U) % kScTxSlots);
        ++pending_;
        return &evt;
    }

    void note_taken() noexcept {
        if (pending_ > 0U) {
            --pending_;
        }
    }

private:
    RadioTxEvt slot_[kScTxSlots] = {};
    std::uint8_t next_ = 0U;
    std::uint8_t pending_ = 0U;
};

// Check ring.room() before selection so COP-P state never advances without an
// accepted post slot (R-70 / 6f.4).
template <class Post, class Sel>
inline bool drain_frames(starcom_adapt::BytePump& pump,
                         ScTxRing& ring,
                         std::uint8_t cap,
                         Post&& post,
                         Sel&& on_selected) {
    static_assert(std::is_invocable_v<Post, RadioTxEvt*>,
                  "Post must be callable with RadioTxEvt*");
    static_assert(std::is_invocable_v<Sel>,
                  "Sel must be callable with no arguments");
    bool posted = false;
    for (std::uint8_t i = 0U; i < cap; ++i) {
        if (!ring.room()) {
            return posted;
        }
        std::byte buf[starcom_adapt::kAirMtu];
        const auto n = starcom_adapt::pump_air_to_send(
            pump, std::span<std::byte>(buf, sizeof(buf)));
        on_selected();
        if (!n.has_value() || *n == 0U) {
            return posted;
        }
        RadioTxEvt* evt = ring.stage(std::span<const std::byte>(buf, *n));
        if (evt == nullptr) {
            return posted;
        }
        post(evt);
        posted = true;
        if (pump.copp.seq_n == 0U && !pump.copp.exp_full) {
            return posted;
        }
    }
    return posted;
}

}  // namespace rc

#endif  // ROCKETCHIP_AO_TELEMETRY_TX_H
