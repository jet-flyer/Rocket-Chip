// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Pure counters for false receiver evidence right after our own transmit
// (W2b (d), bench tooling). No SPI. DEV_MODE images only: ao_radio.cpp
// includes this file under ROCKETCHIP_DEV_MODE and field images do not build it.
//
// What is counted: the FIRST receiver status poll after our own TxDone, when
// it happens within kPostTxWindowMs of that TxDone. The radio drops to
// Standby at TxDone, so a receiver that polls that soon should see no signal
// of its own. Any evidence at that poll (RegModemStat bit 0 or bit 1, or
// RegIrqFlags ValidHeader) counts as a "false" hit. A peer that starts a
// frame within the same few milliseconds also counts. The count is a
// measurement for W4 (before and after), not a limit.
// A first poll that comes later than the window (the receiver was held off
// by TRANSMIT on) is counted in `late` and is not checked.
#ifndef ROCKETCHIP_RADIO_POST_TX_LOCK_H
#define ROCKETCHIP_RADIO_POST_TX_LOCK_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

inline constexpr uint32_t kPostTxWindowMs = 50U;
// The AO prints a line on each false hit and on every kPostTxPrintEvery-th
// checked poll. The flag counts change only on a false hit, so they are exact
// at every printed line. Only `polls` can lag by up to kPostTxPrintEvery - 1.
inline constexpr uint32_t kPostTxPrintEvery = 16U;

struct PostTxLockStats {
    bool pending;       // a TxDone is waiting for its first receiver poll
    uint32_t done_ms;   // device time of that TxDone
    uint32_t polls;     // checked polls (first poll within the window)
    uint32_t false_n;   // checked polls with any evidence
    uint32_t carrier;   // checked polls with RegModemStat bit 0
    uint32_t lock;      // checked polls with RegModemStat bit 1
    uint32_t hdr;       // checked polls with RegIrqFlags ValidHeader
    uint32_t last_dt;   // ms from TxDone to the last checked poll
    uint32_t late;      // first polls after TxDone that came too late
};

inline void post_tx_lock_note_tx_done(PostTxLockStats& st, uint32_t now_ms) {
    st.pending = true;
    st.done_ms = now_ms;
}

// One receiver status poll. Returns true when the caller should print a line.
inline bool post_tx_lock_note_poll(PostTxLockStats& st, bool carrier,
                                   bool lock, bool hdr, uint32_t now_ms) {
    if (!st.pending) {
        return false;
    }
    st.pending = false;
    const uint32_t dt = now_ms - st.done_ms;  // wraps correctly
    if (dt > kPostTxWindowMs) {
        st.late++;
        return false;
    }
    st.polls++;
    st.last_dt = dt;
    const bool any = carrier || lock || hdr;
    if (any) {
        st.false_n++;
    }
    if (carrier) {
        st.carrier++;
    }
    if (lock) {
        st.lock++;
    }
    if (hdr) {
        st.hdr++;
    }
    return any || (st.polls % kPostTxPrintEvery) == 0U;
}

// The line scripts/radio_link_bench.py parses (POST_TX_RE). The word order and
// the names are a contract with that script.
inline int post_tx_lock_format(char* buf, size_t size,
                               const PostTxLockStats& st) {
    return snprintf(buf, size,
                    "RADIO: post-TX lock polls=%lu false=%lu carrier=%lu "
                    "lock=%lu hdr=%lu last_dt=%lu\n",
                    static_cast<unsigned long>(st.polls),
                    static_cast<unsigned long>(st.false_n),
                    static_cast<unsigned long>(st.carrier),
                    static_cast<unsigned long>(st.lock),
                    static_cast<unsigned long>(st.hdr),
                    static_cast<unsigned long>(st.last_dt));
}

#endif