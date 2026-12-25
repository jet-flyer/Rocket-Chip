// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Compile-time, vtable-free (P10 Rule 9) flight-log storage backend seam.
//
// Supports:
//   - NorFlashLogStore<Backend>: append-only 256 B SPG1 v3 pages on QSPI NOR
//     flash (now, both 4 MB Tiny 2350 and 8 MB Feather RP2350) with O(1)
//     random-access read_session(id, byte_offset, span) for CFDP Class 1 now
//     and CFDP Class 2 NAK retransmission (§4.6.4) next.
//   - SdFatLogStore (future drop-in via board::kSdCardAvailable compile-time
//     dispatch): packs 2 x 256 B SPG1 v3 pages into each 512 B SD sector in
//     FLT_NNNN.RCLOG files, supporting per-file f_unlink on CFDP DeleteFile
//     without changing FlightLogger, codecs, or CFDP.
//
// Zero heap, zero vtables, zero function pointers, no Pico SDK dependencies.

#ifndef ROCKETCHIP_LOGGING_LOG_STORE_H
#define ROCKETCHIP_LOGGING_LOG_STORE_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "logging/log_region.h"
#include "logging/sensor_page_log.h"
#include "rocketchip/log_policy.h"

namespace rc::log_store {

inline constexpr uint32_t kPageBytes = rc::spl::kPageBytes;        // 256 B
inline constexpr uint32_t kSdSectorBytes = 512U;                   // Future SD sector size
inline constexpr uint32_t kPagesPerSdSector = kSdSectorBytes / kPageBytes;
static_assert(kPagesPerSdSector == 2U, "Two 256 B SPG1 pages must fill one 512 B SD sector");

inline constexpr size_t kMaxSessions = 32U;

using LogFullPolicy = rc::LogFullPolicy;

struct SessionSpan {
    uint16_t session_id = 0U;
    uint32_t start_page = 0U;
    uint32_t page_count = 0U;
    uint32_t total_bytes = 0U;
    uint8_t  format_version = 0U;
    bool     has_recovery_flag = false;
};

struct LogStoreStats {
    uint32_t total_pages = 0U;
    uint32_t used_pages = 0U;
    uint32_t free_pages = 0U;
    uint32_t torn_pages = 0U;
    uint16_t session_count = 0U;
    uint16_t last_session_id = 0U;
};

// Host-test in-memory NOR flash backend enforcing real NOR rules:
//   - Program only transitions 1 -> 0 bits (and refuses already-programmed pages)
//   - Erase resets a whole sector (PagesPerSector * 256 B) back to 0xFF
//   - Optional torn-write injection for power-cut recovery testing
template <uint32_t NumPages, uint32_t PagesPerSector = 16U>
class MemoryFlashBackend {
public:
    static_assert(NumPages > 0U, "NumPages must be positive");
    static_assert(PagesPerSector > 0U, "PagesPerSector must be positive");
    static_assert((NumPages % PagesPerSector) == 0U,
                  "NumPages must be a multiple of PagesPerSector");

    MemoryFlashBackend() noexcept { reset_erased(); }

    void reset_erased() noexcept {
        mem_.fill(0xFFU);
        program_count_ = 0U;
        erase_count_ = 0U;
        fail_next_program_ = false;
        fail_next_erase_ = false;
    }

    static constexpr uint32_t total_pages() noexcept { return NumPages; }
    static constexpr uint32_t pages_per_sector() noexcept { return PagesPerSector; }
    static constexpr uint32_t total_sectors() noexcept { return NumPages / PagesPerSector; }

    bool read_page(uint32_t page_idx, uint8_t* out) const noexcept {
        if ((page_idx >= NumPages) || (out == nullptr)) {
            return false;
        }
        std::memcpy(out, &mem_[static_cast<size_t>(page_idx) * kPageBytes], kPageBytes);
        return true;
    }

    bool program_page(uint32_t page_idx, const uint8_t* page) noexcept {
        if (fail_next_program_) {
            fail_next_program_ = false;
            return false;
        }
        if ((page_idx >= NumPages) || (page == nullptr)) {
            return false;
        }
        uint8_t* dst = &mem_[static_cast<size_t>(page_idx) * kPageBytes];
        if (!rc::spl::page_is_erased(dst)) {
            return false;
        }
        std::memcpy(dst, page, kPageBytes);
        ++program_count_;
        return true;
    }

    bool erase_sector(uint32_t sector_idx) noexcept {
        if (fail_next_erase_) {
            fail_next_erase_ = false;
            return false;
        }
        if (sector_idx >= total_sectors()) {
            return false;
        }
        const size_t start = static_cast<size_t>(sector_idx) * PagesPerSector * kPageBytes;
        const size_t len = static_cast<size_t>(PagesPerSector) * kPageBytes;
        std::memset(&mem_[start], 0xFF, len);
        ++erase_count_;
        return true;
    }

    // Test helpers: corrupt a page to simulate mid-program power loss.
    void inject_torn_page(uint32_t page_idx, uint32_t valid_prefix_bytes) noexcept {
        if (page_idx >= NumPages) {
            return;
        }
        const size_t base = static_cast<size_t>(page_idx) * kPageBytes;
        const uint32_t prefix = (valid_prefix_bytes < kPageBytes) ? valid_prefix_bytes : kPageBytes;
        for (uint32_t i = 0U; i < prefix; ++i) {
            mem_[base + i] = static_cast<uint8_t>(i & 0xFEU);
        }
    }

    void fail_next_program() noexcept { fail_next_program_ = true; }
    void fail_next_erase() noexcept { fail_next_erase_ = true; }
    uint32_t program_count() const noexcept { return program_count_; }
    uint32_t erase_count() const noexcept { return erase_count_; }
    const uint8_t* raw_data() const noexcept { return mem_.data(); }

private:
    std::array<uint8_t, static_cast<size_t>(NumPages) * kPageBytes> mem_{};
    uint32_t program_count_ = 0U;
    uint32_t erase_count_ = 0U;
    bool fail_next_program_ = false;
    bool fail_next_erase_ = false;
};

// Append-only NOR flash store over any compile-time Backend matching the
// MemoryFlashBackend / TargetNorFlashBackend interface (zero vtable, zero heap).
template <typename Backend>
class NorFlashLogStore {
public:
    explicit NorFlashLogStore(Backend& backend) noexcept : backend_(backend) {}

    // Full media scan at boot or after erase. Rebuilds cursor & SessionSpan table.
    void scan() noexcept {
        sessions_.fill(SessionSpan{});
        session_count_ = 0U;
        torn_pages_ = 0U;
        cursor_ = {0U, 0U};

        const uint32_t total = backend_.total_pages();
        std::array<uint8_t, kPageBytes> buf{};
        uint32_t highest_non_erased = 0U;

        for (uint32_t idx = 0U; idx < total; ++idx) {
            if (!backend_.read_page(idx, buf.data())) {
                break;
            }
            const rc::spl::PageStatus st = rc::spl::page_check(buf.data());
            if (st == rc::spl::PageStatus::kErased) {
                continue;
            }
            highest_non_erased = idx + 1U;
            if (st != rc::spl::PageStatus::kValid) {
                ++torn_pages_;
                continue;
            }
            const uint16_t sid = rc::spl::page_session(buf.data());
            const uint8_t ver = rc::spl::page_version(buf.data());
            const bool rec = (rc::spl::page_flags(buf.data()) & rc::spl::kPageFlagRecovery) != 0U;
            cursor_.lastSession = sid;
            record_valid_page(idx, sid, ver, rec);
        }
        cursor_.endPage = highest_non_erased;
    }

    bool is_full() const noexcept { return cursor_.endPage >= backend_.total_pages(); }
    uint32_t free_pages() const noexcept {
        const uint32_t total = backend_.total_pages();
        return (cursor_.endPage < total) ? (total - cursor_.endPage) : 0U;
    }
    uint32_t total_pages() const noexcept { return backend_.total_pages(); }
    uint32_t pages_per_sector() const noexcept { return backend_.pages_per_sector(); }
    uint32_t total_sectors() const noexcept {
        return backend_.total_pages() / backend_.pages_per_sector();
    }
    uint32_t used_sectors() const noexcept {
        const uint32_t pps = backend_.pages_per_sector();
        return (cursor_.endPage + pps - 1U) / pps;
    }
    uint16_t last_session_id() const noexcept { return cursor_.lastSession; }
    uint16_t next_session_id() const noexcept {
        return static_cast<uint16_t>(cursor_.lastSession + 1U);
    }

    LogStoreStats stats() const noexcept {
        LogStoreStats s{};
        s.total_pages = backend_.total_pages();
        s.used_pages = cursor_.endPage;
        s.free_pages = free_pages();
        s.torn_pages = torn_pages_;
        s.session_count = session_count_;
        s.last_session_id = cursor_.lastSession;
        return s;
    }

    // Appends one finalized, CRC-valid 256 B SPG1 page at cursor_.endPage.
    bool append_page(const uint8_t* page) noexcept {
        if ((page == nullptr) || is_full()) {
            return false;
        }
        if (rc::spl::page_check(page) != rc::spl::PageStatus::kValid) {
            return false;
        }
        const uint32_t idx = cursor_.endPage;
        if (!backend_.program_page(idx, page)) {
            return false;
        }
        const uint16_t sid = rc::spl::page_session(page);
        const uint8_t ver = rc::spl::page_version(page);
        const bool rec = (rc::spl::page_flags(page) & rc::spl::kPageFlagRecovery) != 0U;
        cursor_ = rc::spl::cursor_after_page(cursor_, sid);
        record_valid_page(idx, sid, ver, rec);
        return true;
    }

    // Erase one sector at `sector_idx` (supports top-down non-blocking erase).
    // Caller calls mark_erased() after sector 0 completes, or scan() on abort.
    bool erase_single_sector(uint32_t sector_idx) noexcept {
        if (sector_idx >= total_sectors()) {
            return false;
        }
        return backend_.erase_sector(sector_idx);
    }

    void mark_erased() noexcept {
        sessions_.fill(SessionSpan{});
        session_count_ = 0U;
        torn_pages_ = 0U;
        cursor_ = {0U, 0U};
    }

    // Step-by-step non-blocking sector erase (called once per QV idle turn in Idle).
    // Returns true while sectors remain, false when erase completes or fails.
    bool erase_sector_step(uint32_t sector_idx) noexcept {
        if (sector_idx >= total_sectors()) {
            return false;
        }
        const bool ok = backend_.erase_sector(sector_idx);
        if (ok && (sector_idx + 1U == total_sectors())) {
            mark_erased();
        }
        return ok;
    }

    bool erase_all() noexcept {
        const uint32_t sectors = total_sectors();
        for (uint32_t s = 0U; s < sectors; ++s) {
            if (!backend_.erase_sector(s)) {
                scan();
                return false;
            }
        }
        sessions_.fill(SessionSpan{});
        session_count_ = 0U;
        torn_pages_ = 0U;
        cursor_ = {0U, 0U};
        return true;
    }

    bool find_session(uint16_t session_id, SessionSpan* out) const noexcept {
        if (out == nullptr) {
            return false;
        }
        for (uint16_t i = 0U; i < session_count_; ++i) {
            if (sessions_[i].session_id == session_id) {
                *out = sessions_[i];
                return true;
            }
        }
        return false;
    }

    uint16_t list_sessions(SessionSpan* out, size_t max_out) const noexcept {
        if ((out == nullptr) || (max_out == 0U)) {
            return 0U;
        }
        const size_t n = (session_count_ < max_out) ? session_count_ : max_out;
        for (size_t i = 0U; i < n; ++i) {
            out[i] = sessions_[i];
        }
        return static_cast<uint16_t>(n);
    }

    // O(1) random-access read for CFDP Class 1 File Data PDUs AND future
    // CFDP Class 2 NAK retransmission (CCSDS 727.0-B-5 §4.6.4).
    // Returns bytes copied into `out` (0 on invalid session, EOF, or read error).
    size_t read_session(uint16_t session_id, uint32_t byte_offset,
                        uint8_t* out, size_t max_len) const noexcept {
        if ((out == nullptr) || (max_len == 0U)) {
            return 0U;
        }
        SessionSpan span{};
        if (!find_session(session_id, &span) || (byte_offset >= span.total_bytes)) {
            return 0U;
        }
        const uint32_t avail = span.total_bytes - byte_offset;
        const size_t to_copy = (max_len < avail) ? max_len : static_cast<size_t>(avail);
        size_t copied = 0U;
        std::array<uint8_t, kPageBytes> page_buf{};

        while (copied < to_copy) {
            const uint32_t cur_off = byte_offset + static_cast<uint32_t>(copied);
            const uint32_t rel_page = cur_off / kPageBytes;
            const uint32_t in_page = cur_off % kPageBytes;
            const uint32_t chunk_cap = kPageBytes - in_page;
            const size_t rem = to_copy - copied;
            const size_t chunk = (rem < chunk_cap) ? rem : static_cast<size_t>(chunk_cap);

            if (!backend_.read_page(span.start_page + rel_page, page_buf.data())) {
                return copied;
            }
            std::memcpy(out + copied, page_buf.data() + in_page, chunk);
            copied += chunk;
        }
        return copied;
    }

private:
    void record_valid_page(uint32_t page_idx, uint16_t sid, uint8_t ver,
                           bool has_recovery) noexcept {
        if ((session_count_ > 0U) && (sessions_[session_count_ - 1U].session_id == sid)) {
            SessionSpan& cur = sessions_[session_count_ - 1U];
            cur.page_count = (page_idx - cur.start_page) + 1U;
            cur.total_bytes = cur.page_count * kPageBytes;
            cur.has_recovery_flag = cur.has_recovery_flag || has_recovery;
            return;
        }
        if (session_count_ >= kMaxSessions) {
            return;
        }
        SessionSpan s{};
        s.session_id = sid;
        s.start_page = page_idx;
        s.page_count = 1U;
        s.total_bytes = kPageBytes;
        s.format_version = ver;
        s.has_recovery_flag = has_recovery;
        sessions_[session_count_] = s;
        ++session_count_;
    }

    Backend& backend_;
    rc::spl::LogCursor cursor_{0U, 0U};
    std::array<SessionSpan, kMaxSessions> sessions_{};
    uint16_t session_count_ = 0U;
    uint32_t torn_pages_ = 0U;
};

}  // namespace rc::log_store

#endif  // ROCKETCHIP_LOGGING_LOG_STORE_H
