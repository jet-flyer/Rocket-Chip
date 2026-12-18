// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Fixed-slot FIFO of encoded log records. Armed: keeps the newest N
// (pre-trigger history). Logging: the write backlog, refusing when full.
// Board-independent; no SDK, no heap.

#ifndef ROCKETCHIP_RECORD_RING_H
#define ROCKETCHIP_RECORD_RING_H

#include <cstdint>
#include <cstring>

namespace rc::spl {

template <uint32_t Slots, uint32_t SlotBytes>
class RecordRing {
public:
    static_assert(Slots > 0U, "Ring needs at least one slot");
    static_assert(SlotBytes > 0U, "SlotBytes must be > 0");
    static_assert(SlotBytes <= 0xFFU, "Slot length is stored in a byte");

    uint32_t size() const { return count_; }
    bool empty() const { return count_ == 0U; }
    bool full() const { return count_ == Slots; }
    void clear() { head_ = 0; count_ = 0; }

    // Logging: false (record not stored) when null, full, or oversized.
    bool push(const uint8_t* rec, uint32_t len) {
        if (rec == nullptr || len == 0U || len > SlotBytes || full()) {
            return false;
        }
        Slot& s = slots_[(head_ + count_) % Slots];
        s.len = static_cast<uint8_t>(len);
        std::memcpy(s.bytes, rec, len);
        ++count_;
        return true;
    }

    // Armed: drops the oldest so at most limit records remain after the push.
    bool push_keep_newest(const uint8_t* rec, uint32_t len, uint32_t limit) {
        if (rec == nullptr || len == 0U || len > SlotBytes || limit == 0U) {
            return false;
        }
        if (limit > Slots) {
            limit = Slots;
        }
        while (count_ >= limit) {
            pop();
        }
        return push(rec, len);
    }

    // Oldest record; len 0 when empty (if len is non-null).
    const uint8_t* front(uint32_t* len) const {
        if (empty()) {
            if (len != nullptr) {
                *len = 0U;
            }
            return nullptr;
        }
        if (len != nullptr) {
            *len = slots_[head_].len;
        }
        return slots_[head_].bytes;
    }

    void pop() {
        if (!empty()) {
            head_ = (head_ + 1U) % Slots;
            --count_;
        }
    }

private:
    struct Slot {
        uint8_t len;
        uint8_t bytes[SlotBytes];
    };
    Slot     slots_[Slots] = {};
    uint32_t head_ = 0;
    uint32_t count_ = 0;
};

} // namespace rc::spl

#endif // ROCKETCHIP_RECORD_RING_H
